"""rbxchar CLI: `run` a scene (optionally at several fps) and `jump` quick check."""
import argparse
import csv
import json
import os
import sys

from .scene import load_json, load_scene
from .sim import Sim, Timeline
from .world import Part, World

SIM_KEYS = ("physics_hz", "max_substeps")


def _parse_sets(items):
    out = {}
    for it in items or []:
        if "=" not in it:
            sys.exit(f"--set expects key=value, got {it!r}")
        k, v = it.split("=", 1)
        try:
            v = json.loads(v)
        except ValueError:
            pass
        out[k] = v
    return out


def _write_trace(trace, path):
    if path.lower().endswith(".csv"):
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "yaw", "state", "grounded", "floor"])
            for r in trace:
                w.writerow([f"{r['t']:.6f}", *r["pos"], *r["vel"], r["yaw"], r["state"], int(r["grounded"]),
                            r["floor"] or ""])
    else:
        with open(path, "w") as f:
            json.dump(trace, f)


def _fmt(p):
    return "(" + ", ".join(f"{v:.3f}" for v in p) + ")"


def _one(args, fps, sets, timeline, duration):
    simkw = {k: sets.pop(k) for k in SIM_KEYS if k in sets}
    sim = Sim.from_scene(args.scene, fps=fps, overrides=sets, **simkw)
    trace = sim.run(timeline if timeline is not None else sim.scene.timeline,
                    duration if duration is not None else sim.scene.duration)
    return sim, trace


def cmd_run(args):
    fpss = [float(x) if "." in x else int(x) for x in args.fps.split(",")]
    sets = _parse_sets(args.set)
    tl = None
    if args.input:
        d = load_json(args.input)
        tl = d["timeline"] if isinstance(d, dict) else d
    rows = []
    for fps in fpss:
        sim, trace = _one(args, fps, dict(sets), tl, args.duration)
        ev = sim.char.events
        maxy = max(r["pos"][1] for r in trace)
        jumps = sum(1 for e in ev if e[2] == "Jumping")
        lands = sum(1 for e in ev if e[2] == "Landed")
        grabs = sum(1 for e in ev if e[2] == "LedgeGrab")
        rows.append((fps, jumps, lands, grabs, maxy, trace[-1]["pos"], trace[-1]["state"]))
        if len(fpss) == 1:
            print(f"fps {fps}: {len(trace)} frames")
            for t, old, new in ev:
                print(f"  {t:8.4f}s  {old} -> {new}")
            print(f"max height (root y): {maxy:.3f}")
            print(f"final position: {_fmt(trace[-1]['pos'])}  state {trace[-1]['state']}")
            print(f"grounded events (Landed): {lands}   jumps: {jumps}   ledge grabs: {grabs}")
        if args.out:
            out = args.out
            if len(fpss) > 1:
                stem, ext = os.path.splitext(out)
                out = f"{stem}_{fps}{ext}"
            _write_trace(trace[::max(1, args.every)], out)
            print(f"wrote {out}")
    if len(fpss) > 1:
        print(f"{'fps':>6} {'jumps':>5} {'lands':>5} {'grabs':>5} {'max y':>8}  {'final pos':<30} state")
        for fps, j, l, g, m, p, s in rows:
            print(f"{fps:>6} {j:>5} {l:>5} {g:>5} {m:>8.3f}  {_fmt(p):<30} {s}")


def cmd_jump(args):
    world = World([Part("Baseplate", (400, 1, 400), (0, -0.5, 0))])
    for fps in [int(x) for x in args.fps.split(",")]:
        sim = Sim(world, {"position": (0, 3, 0)}, fps=fps)
        got = {}
        sim.on_state(lambda t, o, n: got.setdefault("jump", (t, sim.char.position)) if n == "Jumping" and "jump" not in got
                     else (got.setdefault("land", (t, sim.char.position)) if n == "Landed" and "jump" in got else None))
        tl = [{"t": 0, "keys": "w" if args.run else ""}, {"t": 0.5, "jump": True}, {"t": 0.6, "jump": False}]
        tr = sim.run(tl, 1.5)
        apex = max(r["pos"][1] for r in tr) - 3
        (t0, p0), (t1, p1) = got["jump"], got["land"]
        dist = ((p1[0] - p0[0]) ** 2 + (p1[2] - p0[2]) ** 2) ** 0.5
        print(f"fps {fps:>4} {'running' if args.run else 'standing'}: apex {apex:.3f}  air time {t1 - t0:.3f}s  "
              f"horizontal travel {dist:.3f}")


def cmd_ui(args):
    from .uiserver import ApiError, serve
    try:
        serve(args.scene, int(args.fps) if args.fps == int(args.fps) else args.fps, args.port, not args.no_open)
    except ApiError as e:
        sys.exit(f"error: {e}")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="rbxchar", description="Headless Roblox character simulator")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="simulate a scene")
    r.add_argument("scene")
    r.add_argument("--input", help="timeline JSON (default: scene's own 'timeline')")
    r.add_argument("--fps", default="60", help="e.g. 60 or 30,60,144,240 for a comparison table")
    r.add_argument("--duration", type=float, default=None)
    r.add_argument("--out", help="trace file (.json or .csv)")
    r.add_argument("--every", type=int, default=1, help="write every Nth frame")
    r.add_argument("--set", action="append", help="character config override key=value (repeatable)")
    r.set_defaults(fn=cmd_run)
    j = sub.add_parser("jump", help="flat jump check on a baseplate")
    j.add_argument("--fps", default="60")
    j.add_argument("--run", action="store_true", help="running jump instead of standing")
    j.set_defaults(fn=cmd_jump)
    u = sub.add_parser("ui", help="open the browser UI (local server on 127.0.0.1)")
    u.add_argument("scene", nargs="?", help="scene JSON to open first")
    u.add_argument("--fps", type=float, default=60)
    u.add_argument("--port", type=int, default=8790)
    u.add_argument("--no-open", action="store_true", help="do not open a browser")
    u.set_defaults(fn=cmd_ui)
    b = sub.add_parser("studio-build", help="write studio/build.luau (Studio objects + bot) from scenarios.json")
    b.set_defaults(fn=lambda a: __import__("rbxchar.studio", fromlist=["x"]).cmd_build(a))
    k = sub.add_parser("studio-sink", help="HTTP sink on 127.0.0.1 that stores Studio recordings")
    k.add_argument("--port", type=int, default=8799)
    k.set_defaults(fn=lambda a: __import__("rbxchar.studio", fromlist=["x"]).cmd_sink(a))
    c = sub.add_parser("studio-compare", help="replay recorded Studio inputs in the sim and print errors")
    c.add_argument("names", nargs="*")
    c.add_argument("--frames", action="store_true", help="per-frame table")
    c.add_argument("--every", type=int, default=1, help="with --frames, every Nth frame")
    c.set_defaults(fn=lambda a: __import__("rbxchar.studio", fromlist=["x"]).cmd_compare(a))
    args = ap.parse_args(argv)
    try:
        args.fn(args)
    except (ValueError, KeyError, OSError) as e:
        sys.exit(f"error: {e}")
