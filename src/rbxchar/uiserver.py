"""Local web UI server for rbxchar: stdlib ThreadingHTTPServer on 127.0.0.1, JSON API + static page.

The engine does not depend on this module. Endpoints (all JSON): GET /api/examples, GET /api/init,
POST /api/load, /api/frames, /api/reset, /api/config, /api/run.
"""
import dataclasses
import json
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from .humanoid import RIG_BOXES, CharacterConfig
from .scene import load_scene
from .sim import Input, Sim, Timeline

STATIC = Path(__file__).parent / "ui"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8"}
SIM_KEYS = {"physics_hz": 60, "max_substeps": 8}
CHOICES = {"rig": sorted(RIG_BOXES), "hip_mode": ["snap", "spring"]}
MAX_FRAMES_PER_CALL = 4000
MAX_RUN_FRAMES = 200000


class ApiError(Exception):
    pass


def examples_dir():
    for d in (Path.cwd() / "examples", Path(__file__).resolve().parents[2] / "examples"):
        if d.is_dir():
            return d
    return None


def resolve_scene(src):
    """A path string (must exist, .json file) or an inline scene object."""
    if isinstance(src, dict):
        return src
    if not isinstance(src, str) or not src:
        raise ApiError("scene must be a path string or a scene object")
    p = Path(src).expanduser()
    if p.suffix.lower() != ".json":
        raise ApiError(f"scene path must be a .json file: {src}")
    if not p.is_file():
        raise ApiError(f"scene file not found: {src}")
    return str(p.resolve())


def split_overrides(ov):
    ov = dict(ov or {})
    if not isinstance(ov, dict):
        raise ApiError("overrides must be an object")
    simkw = {k: ov.pop(k) for k in SIM_KEYS if k in ov}
    return ov, simkw


def make_sim(scene, fps, overrides):
    ov, simkw = split_overrides(overrides)
    if not isinstance(fps, (int, float)) or isinstance(fps, bool) or not 1 <= fps <= 2000:
        raise ApiError("fps must be a number between 1 and 2000")
    if "physics_hz" in simkw and not (isinstance(simkw["physics_hz"], (int, float)) and simkw["physics_hz"] > 0):
        raise ApiError("physics_hz must be > 0")
    sim = Sim.from_scene(scene, fps=fps, overrides=ov, **simkw)
    if sim.scene.timeline is None:
        sim.scene.timeline = []
    return sim


def r4(v):
    return [round(x, 4) for x in v]


def inside_part(world, p):
    for part in world.parts:
        if not part.can_collide:
            continue
        o = part.obb
        d = (p[0] - o.c[0], p[1] - o.c[1], p[2] - o.c[2])
        if all(abs(d[0] * o.ax[i][0] + d[1] * o.ax[i][1] + d[2] * o.ax[i][2]) < o.h[i] for i in range(3)):
            return part.name
    return None


def debug_of(sim):
    ch = sim.char
    floor = [{"o": r4(o), "e": r4(e), "hit": r4(h) if h else None, "part": n, "walk": w,
              "inside": inside_part(sim.world, o)} for o, e, h, n, w in ch.debug_floor]
    climb = [{"o": r4(o), "e": r4(e), "hit": r4(h) if h else None, "part": n,
              "inside": inside_part(sim.world, o)} for o, e, h, n in ch.debug_climb]
    return {"floor": floor, "climb": climb}


def record_of(sim, t=None, substeps=0):
    r = sim.record(sim.frame_index / sim.fps if t is None else t)
    r.update(frame=sim.frame_index, sim_time=sim.time, substeps=substeps, camera_yaw=sim.camera_yaw)
    return r


def parse_input(d):
    if not isinstance(d, dict):
        raise ApiError("each input must be an object")
    mv = d.get("move")
    cy = d.get("camera_yaw")
    return Input(tuple(float(x) for x in mv) if mv is not None else None, str(d.get("keys", "")),
                 bool(d.get("jump", False)), float(cy) if cy is not None else None,
                 bool(d.get("shift_lock", False)))


def step_frame(sim, inp):
    before = sim._substeps
    t = sim.frame_index / sim.fps
    sim.frame(inp)
    return record_of(sim, t, sim._substeps - before)


def part_json(p):
    return {"name": p.name, "size": list(p.size), "position": list(p.position), "rotation": list(p.rotation),
            "axes": [list(a) for a in p.obb.ax], "class": p.class_name, "can_collide": p.can_collide}


class Session:
    initial_scene = None

    def __init__(self):
        self.lock = threading.Lock()
        self.scene = None
        self.fps = 60
        self.overrides = {}
        self.sim = None
        self.cursor = 0

    def build(self):
        self.sim = make_sim(self.scene, self.fps, self.overrides)
        self.cursor = 0

    def describe(self):
        sim, sc = self.sim, self.sim.scene
        cfg = dataclasses.asdict(sim.char.cfg)
        cfg.update(physics_hz=sim.physics_hz, max_substeps=sim.max_substeps)
        defaults = dataclasses.asdict(CharacterConfig())
        defaults.update(SIM_KEYS)
        desc = self.scene.get("description") if isinstance(self.scene, dict) else None
        if desc is None and isinstance(self.scene, str):
            try:
                desc = json.load(open(self.scene)).get("description")
            except (OSError, ValueError, AttributeError):
                desc = None
        return {"parts": [part_json(p) for p in sim.world.parts],
                "char_boxes": [{"name": n, "size": list(s), "offset": list(o)} for n, s, o in RIG_BOXES[sim.char.cfg.rig]],
                "config": cfg, "defaults": defaults, "choices": CHOICES, "fps": self.fps,
                "record": record_of(sim), "debug": debug_of(sim), "timeline": sc.timeline,
                "duration": sc.duration, "gravity": sim.world.gravity, "description": desc,
                "scene": self.scene if isinstance(self.scene, str) else None}

    # -- endpoints
    def load(self, body):
        scene = resolve_scene(body.get("scene"))
        fps = body.get("fps", self.fps)
        ov = body.get("overrides") or {}
        if not isinstance(ov, dict):
            raise ApiError("overrides must be an object")
        sim = make_sim(scene, fps, ov)   # validate before replacing the live session
        self.scene, self.fps, self.overrides, self.sim, self.cursor = scene, fps, dict(ov), sim, 0
        return self.describe()

    def need(self):
        if self.sim is None:
            raise ApiError("no scene loaded")

    def frames(self, body):
        self.need()
        inputs = body.get("inputs")
        if not isinstance(inputs, list) or len(inputs) > MAX_FRAMES_PER_CALL:
            raise ApiError(f"inputs must be a list of at most {MAX_FRAMES_PER_CALL} items")
        recs = [step_frame(self.sim, parse_input(i)) for i in inputs]
        ev = self.sim.char.events[self.cursor:]
        self.cursor = len(self.sim.char.events)
        return {"records": recs, "events": [list(e) for e in ev], "debug": debug_of(self.sim)}

    def reset(self, body):
        self.need()
        self.build()
        return self.describe()

    def config(self, body):
        self.need()
        ov = body.get("overrides")
        if not isinstance(ov, dict):
            raise ApiError("overrides must be an object")
        merged = {**self.overrides, **ov}
        sim = make_sim(self.scene, self.fps, merged)
        self.overrides, self.sim, self.cursor = merged, sim, 0
        return self.describe()


def run_scene(body):
    scene = resolve_scene(body.get("scene"))
    ov = body.get("overrides") or {}
    fps = body.get("fps", 60)
    fpss = fps if isinstance(fps, list) else [fps]
    if not fpss or len(fpss) > 12:
        raise ApiError("fps must be a number or a list of 1..12 numbers")
    runs = []
    for f in fpss:
        sim = make_sim(scene, f, ov)
        tl = body.get("timeline")
        if tl is None:
            tl = sim.scene.timeline
        if isinstance(tl, dict):
            tl = tl.get("timeline", [])
        if not isinstance(tl, list):
            raise ApiError("timeline must be a list of keyframes")
        dur = body.get("duration")
        dur = sim.scene.duration if dur is None else float(dur)
        n = int(round(dur * f))
        if n > MAX_RUN_FRAMES or n < 0:
            raise ApiError("duration too long")
        tline = Timeline(tl)
        frames = []
        for _ in range(n):
            t = sim.frame_index / sim.fps
            rec = step_frame(sim, tline.sample(t))
            rec["debug"] = debug_of(sim)
            frames.append(rec)
        ev = [list(e) for e in sim.char.events]
        pos = [fr["pos"] for fr in frames] or [list(sim.char.position)]
        runs.append({"fps": f, "frames": frames, "events": ev,
                     "summary": {"jumps": sum(1 for e in ev if e[2] == "Jumping"),
                                 "lands": sum(1 for e in ev if e[2] == "Landed"),
                                 "grabs": sum(1 for e in ev if e[2] == "LedgeGrab"),
                                 "max_y": max(p[1] for p in pos), "final_pos": list(pos[-1]),
                                 "final_state": frames[-1]["state"] if frames else sim.char.state}})
    return {"runs": runs, "duration": dur}


def make_handler(session, port):
    allowed_hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class Handler(BaseHTTPRequestHandler):
        server_version = "rbxchar-ui"

        def log_message(self, fmt, *args):
            pass

        def _send(self, code, payload, ctype="application/json"):
            data = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _guard(self):
            # localhost-only service: reject DNS-rebinding / cross-site requests
            if self.headers.get("Host", "") not in allowed_hosts:
                self._send(403, {"error": "bad Host header"})
                return False
            origin = self.headers.get("Origin")
            if origin and origin not in (f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
                self._send(403, {"error": "bad Origin"})
                return False
            return True

        def do_GET(self):
            if not self._guard():
                return
            path = urlparse(self.path).path
            try:
                if path == "/api/examples":
                    d = examples_dir()
                    out = [{"name": p.stem, "path": str(p.resolve())} for p in sorted(d.glob("*.json"))] if d else []
                    return self._send(200, out)
                if path == "/api/init":
                    return self._send(200, {"scene": session.initial_scene, "fps": session.fps})
                name = "index.html" if path == "/" else path.lstrip("/")
                f = (STATIC / name).resolve()
                if f.parent != STATIC.resolve() or not f.is_file() or f.suffix not in TYPES:
                    return self._send(404, {"error": "not found"})
                return self._send(200, f.read_bytes(), TYPES[f.suffix])
            except Exception as e:  # noqa: BLE001 - never crash the server
                return self._send(500, {"error": str(e)})

        def do_POST(self):
            if not self._guard():
                return
            path = urlparse(self.path).path
            routes = {"/api/load": session.load, "/api/frames": session.frames, "/api/reset": session.reset,
                      "/api/config": session.config, "/api/run": lambda b: run_scene(b)}
            fn = routes.get(path)
            if fn is None:
                return self._send(404, {"error": "not found"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if n > 50_000_000:
                    raise ApiError("request too large")
                body = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(body, dict):
                    raise ApiError("body must be a JSON object")
                with session.lock:
                    return self._send(200, fn(body))
            except (ApiError, ValueError, KeyError, TypeError, OSError, AttributeError, IndexError) as e:
                return self._send(400, {"error": f"{type(e).__name__}: {e}" if not isinstance(e, ApiError) else str(e)})
            except Exception as e:  # noqa: BLE001
                return self._send(500, {"error": f"{type(e).__name__}: {e}"})

    return Handler


def serve(scene=None, fps=60, port=8790, open_browser=True):
    session = Session()
    session.fps = fps
    session.initial_scene = resolve_scene(scene) if scene else None
    srv = ThreadingHTTPServer(("127.0.0.1", port), make_handler(session, port))
    url = f"http://127.0.0.1:{port}/"
    print(f"rbxchar ui: {url}  (Ctrl+C to stop)", flush=True)
    if open_browser:
        threading.Timer(0.3, webbrowser.open, args=(url,)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
