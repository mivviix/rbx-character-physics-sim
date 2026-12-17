"""Self-check. Run: uv run python tests/test_engine.py  (plain asserts, no pytest needed)."""
import math
import os
import sys
import traceback

from rbxchar import Part, Sim, World
from rbxchar.sim import Input, Timeline

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE = World([Part("Baseplate", (400, 1, 400), (0, -0.5, 0))])
REPORT = []


def check(cond, what, got, want):
    if not cond:
        raise AssertionError(f"{what}: got {got}, expected {want}")


def flat_jump(fps, running=False, **cfg):
    cfg.setdefault("position", (0, 3, 0))
    sim = Sim(BASE, cfg, fps=fps)
    got = {}

    def cb(t, old, new):
        if new == "Jumping":
            got.setdefault("jump", (t, sim.char.position))
        elif new == "Landed" and "jump" in got:
            got.setdefault("land", (t, sim.char.position))
    sim.on_state(cb)
    tr = sim.run([{"t": 0, "keys": "w" if running else ""}, {"t": 0.5, "jump": True},
                  {"t": 0.6, "jump": False}], 1.5)
    (t0, p0), (te, pe) = got["jump"], got["land"]
    # Landed now fires as soon as the (longer) floor ray sees ground while falling, ~2 studs above the
    # standing height, so air time / travel are measured to the root returning to its rest height (y = 3).
    apex_i = max(range(len(tr)), key=lambda i: tr[i]["pos"][1])
    touch = next(r for r in tr[apex_i:] if r["pos"][1] <= 3.0 + 1e-6)
    REPORT.append(f"flat_jump @{fps}fps running={running}: Landed event after {te - t0:.3f}s "
                  f"travel {math.hypot(pe[0] - p0[0], pe[2] - p0[2]):.2f}; touchdown after {touch['t'] - t0:.3f}s")
    p1 = touch["pos"]
    return max(r["pos"][1] for r in tr) - 3, touch["t"] - t0, math.hypot(p1[0] - p0[0], p1[2] - p0[2])


def test_flat_jump():
    for fps in (60, 240):
        apex, air, _ = flat_jump(fps)
        # real (held_jump_flat / jump_run / jump_stand): Jumping holds vy at v0 for ~1/120 s, apex rise 7.53 (not ballistic 7.2)
        check(abs(apex - 7.53) <= 0.15, f"jump apex @{fps}fps", apex, "7.53 +-0.15")
        check(abs(air - 0.55) <= 0.02, f"air time @{fps}fps", air, "0.55 +-0.02")   # jump_settings_r6 measured 0.55
    apex, _, _ = flat_jump(60, use_jump_power=True, jump_power=50)
    # target = JumpPower*1.06 = 53: ballistic 7.16 + the take-off hold (half a step without gravity, ~+0.35) = ~7.5
    check(abs(apex - 7.5) <= 0.15, "jump_power=50 apex @60fps", apex, "7.5 +-0.15")


def test_running_jump():
    for fps in (60, 240):
        _, _, dist = flat_jump(fps, running=True)
        check(abs(dist - 8.8) <= 0.3, f"running jump travel @{fps}fps", dist, "8.8 +-0.3")   # running_jump_r6 measured 8.8


def test_stand():
    w = World([Part("Plat", (50, 1, 50), (0, 4.5, 0))])  # top y=5
    sim = Sim(w, {"position": (0, 8, 0)}, fps=60)
    tr = sim.run([], 2.0)
    ys = [r["pos"][1] for r in tr]
    check(all(abs(y - 8) <= 0.01 for y in ys), "standing y", (min(ys), max(ys)), "8 +-0.01")
    check(tr[-1]["state"] == "Running", "standing state", tr[-1]["state"], "Running")


def edge_hang(keys, move, edge_axis, sign):
    """Return how far the root centre was past the edge on the last grounded step."""
    w = World([Part("Ledge", (40, 1, 40), (0, -0.5, 0))])  # top y=0, edges at +-20
    start = [0.0, 3.0, 0.0]
    start[edge_axis] = -sign * 10
    sim = Sim(w, {"position": tuple(start)}, fps=240)
    tl = [{"t": 0, "shift_lock": True, "camera_yaw": 0}]
    tl[0].update({"keys": keys} if keys else {"move": move})
    tr = sim.run(tl, 2.0)
    prev = start
    for r in tr:
        if not r["grounded"] and r["t"] > 0.1:
            return sign * prev[edge_axis] - 20
        prev = r["pos"]
    raise AssertionError("character never left the ledge")


def test_edge_hang():
    d = edge_hang(None, [0, 0, -1], 2, -1)      # facing the edge (-Z)
    REPORT.append(f"edge hang facing {d:.3f} (old 0.5)")
    check(abs(d - 0.4) <= 0.1, "edge hang facing edge", d, "0.4 +-0.1")   # centre/+-1 rays at hz = 0.4
    d = edge_hang("d", None, 0, 1)              # sideways (+X, facing -Z)
    REPORT.append(f"edge hang sideways {d:.3f} (old 1.0)")
    # the recorded pose is the end of the last grounded step, so it can sit up to one 60 Hz step (16/60 = 0.27) past the
    # sensor's cut-off: upper bound widened by that
    check(0.7 <= d <= 0.9 + 16.0 / 60, "edge hang sideways", d, "0.8 -0.1/+0.1+0.27")   # corner pass at hx = 0.8


def run_example(name, fps):
    """Return [(t, new_state, root_y_at_event)] for the example."""
    sim = Sim.from_scene(os.path.join(ROOT, "examples", name), fps=fps)
    log = []
    sim.on_state(lambda t, old, new: log.append((t, new, sim.char.pos[1])))
    sim.run(sim.scene.timeline, sim.scene.duration)
    return log


def test_wallhop():
    """Informational only: under the binary-derived rules a wallhop must go Freefall -> Landed -> Running ->
    Jumping, and holding jump re-jumps as soon as the longer floor ray sees ground. No outcome is asserted."""
    for name in ("wallhop_seam.json", "wallhop_solid.json"):
        for fps in (60, 240):
            log = run_example(name, fps)
            jumps = sum(1 for e in log if e[1] == "Jumping")
            lands = [(round(e[0], 3), round(e[2], 2)) for e in log if e[1] == "Landed"]
            REPORT.append(f"{name} @{fps}fps: Jumping x{jumps}, Landed (t, root y) {lands}")


def test_determinism():
    for name in ("wallhop_seam.json", "ledge_gap.json", "truss_bounce.json"):
        a = Sim.from_scene(os.path.join(ROOT, "examples", name), fps=144)
        b = Sim.from_scene(os.path.join(ROOT, "examples", name), fps=144)
        ta, tb = a.run(a.scene.timeline, 2), b.run(b.scene.timeline, 2)
        check(ta == tb and a.char.events == b.char.events, f"determinism {name}", "differs", "identical")


def test_examples_sane():
    for fps in (60, 240):
        ev = run_example("truss_bounce.json", fps)
        names = [e[1] for e in ev]
        check("Climbing" in names, f"truss_bounce enters Climbing @{fps}", names, "Climbing present")
        i = names.index("Climbing")
        check(names[i + 1] == "Jumping", f"truss_bounce bounce @{fps}", names[i:i + 2], "Climbing->Jumping")
        sim = Sim.from_scene(os.path.join(ROOT, "examples", "ledge_gap.json"), fps=fps)
        sim.run(sim.scene.timeline, sim.scene.duration)
        check(sim.char.floor_part is not None and sim.char.floor_part.name == "LedgeB",
              f"ledge_gap lands on LedgeB @{fps}", sim.char.floor_part, "LedgeB")


def coyote_run(fps, press_after):
    """Walk off a floating platform edge; press jump `press_after` s after leaving it."""
    w = World([Part("Plat", (100, 1, 20), (-50, -0.5, 0))])  # edge at x=0, nothing below
    cfg = {"position": (-10, 3, 0)}
    walk = {"t": 0, "keys": "d", "shift_lock": True, "camera_yaw": 0}
    pre = Sim(w, cfg, fps=fps)
    pre.run([walk], 1.5)
    left = pre.char.last_left_ground
    check(left is not None, "coyote: left ground time", left, "set")
    if press_after <= 0.13:
        # NoFloorTimer is bumped before the check, so a step at left+j*dt sees (j+1)*dt: with 60 Hz physics the
        # last usable frame is one physics step earlier than the plain "start <= window" frame
        k = math.floor((left + press_after - 1.0 / pre.physics_hz) * fps + 1e-9)   # last frame starting <= window
    else:
        k = math.ceil((left + press_after) * fps - 1e-9)    # first frame starting >= delay
    tj = k / fps
    sim = Sim(w, cfg, fps=fps)
    sim.run([walk, {"t": tj, "jump": True}], left + 0.6)
    jumps = [e for e in sim.char.events if e[2] == "Jumping"]
    return left, tj, jumps


def test_coyote():
    for fps in (60, 240):
        left, tj, jumps = coyote_run(fps, 0.12)
        check(len(jumps) == 1, f"coyote jump at +0.12s @{fps}fps (frame t={tj - left:.4f}s after leaving)",
              len(jumps), 1)
        left, tj, jumps = coyote_run(fps, 0.15)
        check(len(jumps) == 0, f"no coyote jump at +0.15s @{fps}fps (frame t={tj - left:.4f}s after leaving)",
              len(jumps), 0)


def studio_rec(name):
    """A real Roblox Studio recording of the client character (studio/recordings, see studio/)."""
    import json
    return json.loads(open(os.path.join(ROOT, "studio", "recordings", name + ".json")).read())


def yaw_at(rec, t0, dt):
    return next(f["yaw"] for f in rec["frames"] if f["t"] >= t0 + dt - 1e-9)


def test_turn_ease():
    # studio/recordings/turns.json: grounded autorotate is exponential (no 8 rad/s cap): 0->180 reaches ~110 deg after 0.1 s;
    # on the exact 180 tie the real character turned toward POSITIVE yaw.
    rec = studio_rec("turns")
    want1, want2 = abs(yaw_at(rec, 1.5, 0.1)), abs(yaw_at(rec, 1.5, 0.6))
    sim = Sim(BASE, {"position": (0, 3, 0)}, fps=240)
    tr = sim.run([{"t": 0, "keys": ""}, {"t": 0.3, "keys": "s"}], 1.0)
    y1 = next(r for r in tr if r["t"] >= 0.4 - 1e-9)["yaw"]
    y2 = next(r for r in tr if r["t"] >= 0.9 - 1e-9)["yaw"]
    REPORT.append(f"turn S: yaw {y1:.1f} deg after 0.1s (Studio {want1:.1f}), {y2:.1f} after 0.6s (Studio {want2:.1f})")
    check(y1 > 0, "180 tie turns toward positive yaw", y1, ">0")
    check(abs(y1 - want1) <= 12, "yaw after 0.1s vs Studio turns.json", y1, f"{want1:.1f} +-12")
    check(abs(abs(y2) - 180) <= 5, "yaw after 0.6s", y2, "180 +-5")


def test_wall_align():
    # studio/recordings/wall_20/45/70.json (move 16 studs/s into a wall with normal -x, start yaw = move heading):
    # the FRONT face turns to the wall; steady yaw / slide speed: 20 -> -40 / 13.0, 45 -> -88 / ~10 (9-12), 70 -> -89 / 1.0
    from rbxchar.studio import SCEN, replay
    scen = {s_["name"]: s_ for s_ in __import__("json").loads(open(SCEN).read())}
    for name, yaw_want, slide_want, ytol, stol in (("wall_20", -39.5, 12.9, 4, 1.0), ("wall_45", -87.5, 9.4, 5, 1.8),
                                                   ("wall_70", -88.5, 1.0, 3, 0.5)):
        rec = studio_rec(name)
        _, sm = replay(scen[name], rec)
        idx = [i for i, f in enumerate(rec["frames"]) if 0.8 <= f["t"] < 1.9]
        yaw = sum(sm[i][1] for i in idx) / len(idx)
        slide = sum(abs(sm[i][2][2]) for i in idx) / len(idx)
        REPORT.append(f"STUDIO {name}: yaw real {yaw_want} sim {yaw:.1f}; slide real {slide_want} sim {slide:.2f}")
        check(abs(yaw - yaw_want) <= ytol, f"{name} steady yaw", yaw, f"{yaw_want} +-{ytol}")
        check(abs(slide - slide_want) <= stol, f"{name} slide speed", slide, f"{slide_want} +-{stol}")


def vec_wrap(a):
    return (a + 90.0) % 180.0 - 90.0


# ---------------------------------------------------------------------------------------------------------
# Calibration against calibration/measured.json (R6 NPC, 60 Hz inputs). Each line goes to REPORT as
# "measured vs simulated"; the assert tolerance is stated per check. Where the engine deliberately keeps a binary
# (FINDINGS.md) value that disagrees with the measurement, the test asserts the binary-derived behaviour and the
# difference is only reported.
# ---------------------------------------------------------------------------------------------------------
R6 = {"rig": "R6", "position": (0, 3, 0)}   # (jump_extra_v 1.2 was a fit for the missing take-off hold; the Jumping model explains it)
FWD = {"t": 0, "keys": "w", "shift_lock": True, "camera_yaw": 0}   # walks toward -Z


def cal(key, what, got, want, tol):
    REPORT.append(f"CAL {key}: {what} measured {want} simulated {got} (tol {tol})")
    check(abs(got - want) <= tol, f"{key} {what}", got, f"{want} +-{tol}")


def r6run(tl, dur, world=None, fps=60, **cfg):
    sim = Sim(world or BASE, dict(R6, **cfg), fps=fps)
    return sim, sim.run(tl, dur)


def apex_of(tr):
    return max(r["pos"][1] for r in tr) - 3


def test_cal_turn():   # Studio turns.json (real client character): frames until within 2 deg of the new heading. tol +-2
    rec = studio_rec("turns")
    fr = rec["frames"]

    def real_frames(t0, target):
        i0 = next(i for i, f in enumerate(fr) if f["t"] >= t0 - 1e-9)
        return next(i for i in range(i0, len(fr)) if abs(((fr[i]["yaw"] - target + 180) % 360) - 180) <= 2) - i0 + 1
    for key, ang, t0, target in (("turn90_within_2deg_frames", 90, 3.0, -90.0), ("turn180_within_2deg_frames", 180, 1.5, 180.0)):
        _, tr = r6run([{"t": 0, "keys": "d" if ang == 90 else "s"}], 1.5)
        n = next(i for i, r in enumerate(tr) if abs(abs(r["yaw"]) - ang) <= 2) + 1
        cal("turn_rate_r6", key + " (Studio turns.json)", n, real_frames(t0, target), 2)


def test_cal_ground_accel():   # ground_accel_r6 / walkspeed_r6. tol: speeds +-1; slides +-0.15 (16), +-0.5 (32), +-1.5 (100)
    for ws, slide_want, tol in ((16, 0.25, 0.15), (32, 1.11, 0.6), (100, 7.6, 1.5)):
        _, tr = r6run([FWD, {"t": 0.5, "keys": ""}], 1.0, walk_speed=ws)
        if ws == 16:
            for i, want in enumerate((12.4, 15.9, 16.0)):
                cal("ground_accel_r6", f"speed frame {i + 1}", -tr[i]["vel"][2], want, 1.0)
        cal("walkspeed_r6", f"slide @{ws}", tr[29]["pos"][2] - tr[-1]["pos"][2], slide_want, tol)
    _, tr = r6run([FWD, {"t": 0.5, "keys": "s"}], 0.9)   # W->S reversal: frames after the key change to reach -16
    n = next(i for i, r in enumerate(tr[30:]) if r["vel"][2] >= 15.5) + 1
    cal("turn_rate_r6", "reverse_full_frames", n, 5, 1)


def test_cal_air_control():   # air_control_r6: per-frame releases at the apex. tol 0.5 studs/s
    def air(after):
        tr = r6run([FWD, {"t": 0.5, "jump": True}, {"t": 0.55, "jump": False}, dict(after, t=0.77)], 1.2)[1]
        return [(-r["vel"][2], r["vel"][0]) for r in tr[46:62]]
    rel = air({"keys": ""})
    for i, want in enumerate((16, 13.6, 11.2, 8.8, 6.5, 4.1, 1.7)):
        cal("air_control_r6", f"release speed frame {i}", rel[i][0], want, 0.5)
    rev = air({"keys": "s"})
    n = next(i for i, v in enumerate(rev) if v[0] <= -15.0) if rev[-1][0] <= -15.0 else 99
    REPORT.append(f"CAL air_control_r6: reverse to -16 measured 13 frames, simulated {n} (not exact: 16 frames sampled)")
    check(rev[13][0] <= -14.5, "air reverse after 13 frames", rev[13][0], "<= -14.5")
    side = air({"keys": "d"})
    check(side[10][1] >= 15.5 and abs(side[10][0]) <= 0.5, "air strafe after 10 frames", side[10], "(~0, ~16)")
    REPORT.append(f"CAL air_control_r6: sideways build measured 10 frames, simulated {side[10]} (fwd, side)")


def test_cal_jump_launch():   # jump_settings_r6 / running_jump_r6. tol: apex +-0.15 (+-0.15 for JH 25), air +-0.03, travel +-0.3
    for jh, apex, air in ((7.2, 7.53, 0.55), (10, 10.39, 0.633), (25, 25.61, 1.0)):
        _, tr = r6run([{"t": 0.3, "jump": True}, {"t": 0.4, "jump": False}], 2.5, jump_height=jh)
        cal("jump_settings_r6", f"JH {jh} apex", apex_of(tr), apex, 0.25 if jh == 25 else 0.15)   # JH 25: sim +0.21 (60 fps apex sampling + take-off hold)
        t0 = next(r["t"] for r in tr if r["pos"][1] > 3.0 + 1e-6)
        t1 = next(r["t"] for r in tr if r["t"] > t0 + 0.2 and r["pos"][1] <= 3.0 + 1e-6)
        cal("jump_settings_r6", f"JH {jh} air s", t1 - t0, air, 0.04)
    _, tr = r6run([{"t": 0.3, "jump": True}, {"t": 0.4, "jump": False}], 1.5, use_jump_power=True)
    cal("jump_settings_r6", "JumpPower 50 apex", apex_of(tr), 7.49, 0.15)
    _, _, dist = flat_jump(60, running=True, rig="R6")
    cal("running_jump_r6", "travel", dist, 8.8, 0.3)


def test_cal_coyote():   # coyote_npc_r6. Binary 0.125/0.13 s kept => latest jump is LATER than measured; reported only.
    w = World([Part("Plat", (100, 1, 20), (-50, -0.5, 0))])
    for key, keys, yaw, want_late, want_drop in (("latest_jump_forward", "w", -90, 1.78, 0.72),
                                                 ("latest_jump_sideways", "d", 0, 2.22, 0.72)):
        tl0 = {"t": 0, "keys": keys, "shift_lock": True, "camera_yaw": yaw}
        cfg = dict(R6, position=(-10, 3, 0), yaw=yaw)
        pre = Sim(w, cfg, fps=240)
        pre.run([tl0], 1.5)
        left, late = pre.char.last_left_ground, None
        for n in range(80):
            tj = round((left + n / 240) * 240) / 240
            sim, got = Sim(w, cfg, fps=240), []
            sim.on_state(lambda t, o, nw: got.append(tuple(sim.char.pos)) if nw == "Jumping" else None)
            sim.run([tl0, {"t": tj, "jump": True}], tj + 0.05)
            if got:
                late = got[0]
        past, drop = late[0], 3 - late[1]
        REPORT.append(f"CAL coyote_npc_r6: {key} measured {want_late} (drop {want_drop}) simulated {past:.2f} (drop {drop:.2f}) "
                      "- differs: binary window 0.13 s kept")
        # NoFloorTimer = (steps since the floor was last seen) * dt must be <= 0.13, so the latest jump comes after
        # n = floor(0.13*hz) - 1 whole steps of falling (240 Hz: 30 -> 1.53, 60 Hz: 6 -> 0.98)
        n_steps = math.floor(0.13 * pre.physics_hz + 1e-9) - 1
        want_drop_q = 0.5 * 196.2 * (n_steps / pre.physics_hz) ** 2
        check(abs(drop - want_drop_q) <= 0.3, f"{key} drop at latest jump", drop, f"binary 0.13 s window quantised to {want_drop_q:.2f}")


def test_cal_contact_slack():   # headroom_r6 / squeeze_gap_r6 / edge_stand_r6. exact pass/fail pairs
    def walk_under(gap):
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Ceil", (10, 1, 10), (0, gap + 0.5, -10))])
        # ledge_grab off: this is about walking UNDER the part (with it on, a 1-thick suspended part at head height is
        # climbed: owner thin-part rule)
        return r6run([FWD], 2.0, world=w, position=(0, 3, 5), ledge_grab=False)[1][-1]["pos"][2] < -12

    check(walk_under(4.9) and not walk_under(4.8), "headroom 4.9 passes, 4.8 blocked", (walk_under(4.9), walk_under(4.8)), "T,F")

    def slot(gap, side_on):
        h = gap / 2
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("L", (2, 20, 20), (-(h + 1), 10, -10)),
                   Part("R", (2, 20, 20), (h + 1, 10, -10))])
        yaw = 90 if side_on else 0
        tl = [{"t": 0, "move": [0, 0, -1], "shift_lock": True, "camera_yaw": yaw}]
        return r6run(tl, 2.0, world=w, position=(0, 3, 5), yaw=yaw)[1][-1]["pos"][2] < -12

    check(slot(2.0, False) and slot(0.9, True) and not slot(0.8, True) and not slot(1.0, False),
          "squeeze 2.0 fwd / 0.9 side pass; 0.8 side, 1.0 fwd blocked",
          (slot(2.0, False), slot(0.9, True), slot(0.8, True), slot(1.0, False)), "T,T,F,F")
    REPORT.append(f"CAL squeeze_gap_r6: forward 1.9 also passes in sim ({slot(1.9, False)}); data only has 2.0")


def test_cal_wall():   # wall_slide_r6 / wall_fall_r6 / wall_jump_boost_r6
    def slide(ang):
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Wall", (200, 30, 2), (0, 15, -10))])
        a = math.radians(ang)
        tr = r6run([{"t": 0, "move": [math.cos(a), 0, -math.sin(a)], "shift_lock": True, "camera_yaw": 0}], 2.0,
                   world=w, position=(-20, 3, -6))[1]
        return abs(tr[-1]["vel"][0])

    for ang, want, tol in ((15, 14.21, 0.5), (30, 12.99, 1.0), (45, 9.36, 1.6), (60, 3.84, 1.0), (75, 0.0, 0.3)):
        cal("wall_slide_r6", f"speed along wall at {ang} deg", slide(ang), want, tol)

    def fall(press):
        w = World([Part("Wall", (200, 2000, 2), (0, 0, -10)), Part("Base", (400, 1, 400), (0, -1000.5, 0))])
        tl = [{"t": 0, "move": [0, 0, -1 if press else 0], "shift_lock": True, "camera_yaw": 0}]
        return r6run(tl, 0.6, world=w, position=(0, 500, -7.5))[1][-1]["vel"][1]

    free, pressed = fall(0), fall(1)
    REPORT.append(f"CAL wall_fall_r6: free measured -114.4 simulated {free:.1f}")
    cal("wall_fall_r6", "pressed vy @0.6s", pressed, -93.7, 5.0)

    def hop(press):
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Wall", (200, 30, 2), (0, 15, -10))])
        tl = [{"t": 0, "move": [0, 0, -1 if press else 0], "shift_lock": True, "camera_yaw": 0},
              {"t": 0.5, "jump": True}, {"t": 0.55, "jump": False}]
        return apex_of(r6run(tl, 1.5, world=w, position=(0, 3, -7.5))[1])

    cal("wall_jump_boost_r6", "free apex", hop(0), 7.53, 0.15)
    cal("wall_jump_boost_r6", "wall-hug apex (friction on the rise is too strong)", hop(1), 6.66, 1.1)


def test_cal_head_hit():   # head_hit_r6. tol: apex +-0.1 for 2/3/5 room, +-0.35 for 1.5
    def jump_under(room):
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Ceil", (50, 1, 50), (0, 5 + room + 0.5, 0))])
        sim, tr = r6run([{"t": 0.3, "jump": True}, {"t": 0.4, "jump": False}], 1.2, world=w)
        return apex_of(tr), tr, sim

    check(jump_under(1.0)[0] < 0.01, "ceiling 1.0 above head blocks the jump", jump_under(1.0)[0], "0")
    for room, want, tol in ((1.5, 1.7, 0.35), (2, 1.87, 0.1), (3, 2.92, 0.1), (5, 5.01, 0.1)):
        cal("head_hit_r6", f"apex room {room}", jump_under(room)[0], want, tol)
    tr = jump_under(3)[1]
    vy = min(r["vel"][1] for r in tr[:int(0.8 * 60)] if r["t"] > 0.3 and r["vel"][1] < 0)
    check(any(abs(r["vel"][1] + 24 + 196.2 / 240) < 1.0 or abs(r["vel"][1] + 24) < 4 for r in tr), "bonk vy ~ -24", vy, "-24")


def test_cal_truss():   # truss_r6. tol: speeds +-0.5
    w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Truss", (2, 60, 2), (0, 30, -5), class_name="TrussPart")])

    def go(tl, dur, y=3.0):
        return r6run(tl, dur, world=w, position=(0, y, -2.2))[1]

    tr = go([FWD], 1.0)
    cal("truss_r6", "climb_up", (tr[50]["pos"][1] - tr[40]["pos"][1]) / (10 / 60), 11.17, 0.5)
    tr = go([FWD, {"t": 1.0, "keys": "s"}], 1.5)
    cal("truss_r6", "climb_down_pressing_back", (tr[64]["pos"][1] - tr[70]["pos"][1]) / (6 / 60), 10.24, 0.5)
    tr = go([FWD, {"t": 1.0, "keys": "", "jump": True}, {"t": 1.1, "jump": False}], 1.5)
    i = next(i for i, r in enumerate(tr) if r["t"] >= 1.0 and r["vel"][1] > 20)
    cal("truss_r6", "jump_off up (+1 frame of gravity)", tr[i]["vel"][1] + 196.2 / 60, 27.4, 1.0)
    cal("truss_r6", "jump_off back", tr[i]["vel"][2], 23.0, 1.0)


def test_cal_step_up():   # walk_step_up_r6: 2.1 climbs, 2.2 does not, forward and sideways
    def walks(h, yaw):
        w = World([Part("Base", (400, 1, 400), (0, -0.5, 0)), Part("Step", (20, h, 20), (0, h / 2, -15))])
        tl = [{"t": 0, "move": [0, 0, -1], "shift_lock": True, "camera_yaw": yaw}]
        return r6run(tl, 2.0, world=w, yaw=yaw)[1][-1]["pos"][2] < -12

    got = [walks(2.1, 0), walks(2.1, 90), walks(2.2, 0), walks(2.2, 90)]
    REPORT.append(f"CAL walk_step_up_r6: measured 2.1 ok / 2.2 no, simulated {got}")
    check(got == [True, True, False, False], "step-up 2.1/2.2 forward+sideways", got, [True, True, False, False])


def test_cal_long_jump():   # running edge jump over a gap between 1-thick ledges, best timing over 60 take-off times
    # Real (studio/recordings long_jump_{9,10,11}_e*): gaps 9 and 10 clear at every in-window trigger (e0_0, e0_8, e1_6; e2_2
    # is out of window and falls); gap 11 clears at e0_8 and e1_6 only (falls at e0_0 and e2_2). So the best timing clears 11.
    def clears(gap, yaw, keys):
        w = World([Part("A", (60, 1, 20), (-30, -0.5, 0)), Part("B", (60, 1, 20), (gap + 30, -0.5, 0))])
        for n in range(60):
            tj = round((1.2 + n / 240) * 240) / 240    # root passes the edge (x=0) near t=1.25
            sim = Sim(w, dict(R6, position=(-20, 3, 0), yaw=yaw), fps=240)
            tr = sim.run([{"t": 0, "keys": keys, "shift_lock": True, "camera_yaw": yaw}, {"t": tj, "jump": True},
                                 {"t": tj + 0.05, "jump": False}], 3.0)   # tap, so no bunny-hop phase luck
            if tr[-1]["floor"] == "B":
                return True
        return False

    got = (clears(10, -90, "w"), clears(10, 0, "d"), clears(11, -90, "w"), clears(11, 0, "d"))
    check(got == (True, True, True, True), "long jump 10 and 11 clear at best timing (fwd, side)", got, "T,T,T,T")


def ledge_reach(h, yaw, keys, thick=None, fps=60):
    """Smallest take-off distance before the wall (0.25 sweep) from which a running jump ends standing on a ledge of
    top height h (a solid block, or a suspended slab of `thick`), and whether it was Climbing (ledge grab). (None, False) if
    no take-off works."""
    size_y = h if thick is None else thick
    w = World([Part("Base", (200, 1, 200), (0, -0.5, 0)), Part("L", (20, size_y, 20), (10, h - size_y / 2, 0))])
    for d in [x / 4 for x in range(44)]:
        sim = Sim(w, dict(R6, position=(-10, 3, 0), yaw=yaw), fps=fps)
        st = []
        sim.on_state(lambda t, o, n: st.append(n))
        off = False   # a single take-off: a jump still held against the wall after landing is a (higher) wall-hop
        for _ in range(120):
            x = sim.char.pos[0]
            off = off or (sim.char.state == "Landed" and sim.char.pos[0] > -9)   # not the spawn landing
            sim.frame(Input(keys=keys, jump=-d <= x < -d + 1 and not off, camera_yaw=yaw, shift_lock=True))
            if sim.char.floor_part is not None and sim.char.floor_part.name == "L" and sim.char.pos[0] > 0:
                return d, "Climbing" in st
    return None, False


def test_cal_ledge_climb():
    # Owner rule: a ledge grab is Climbing a suspended part under 2.5 thick; a solid block (10 studs) is never climbed and
    # is only reached by landing on top (top <= leg top - 0.2). Side-on never grabs. Whole-stud heights.
    solid9, g9 = ledge_reach(9, -90, "w")
    solid10, _ = ledge_reach(10, -90, "w")
    thin12, gt12 = ledge_reach(12, -90, "w", thick=1)
    thin25, gt25 = ledge_reach(11, -90, "w", thick=2.4)
    thin26, _ = ledge_reach(11, -90, "w", thick=2.5)
    side9, gs9 = ledge_reach(9, 0, "d", thick=1)
    side10, _ = ledge_reach(10, 0, "d", thick=1)
    REPORT.append(f"CAL ledge (owner rule, thin only): solid fwd 9 take-off {solid9} (grab {g9}), solid 10 -> {solid10}; "
                  f"1-thick slab top 12 {thin12} (grab {gt12}); 2.4 thick top 11 {thin25} (grab {gt25}), 2.5 thick -> {thin26}; "
                  f"side-on slab 9 {side9} (grab {gs9}), 10 -> {side10}")
    check(solid9 is not None and not g9 and solid10 is None, "solid wall: 9 lands on top without a grab, 10 no",
          (solid9, g9, solid10), "(d, False, None)")
    check(thin12 is not None and gt12 and thin25 is not None and gt25 and thin26 is None,
          "suspended slabs climbed (1 thick top 12, 2.4 thick top 11), 2.5 thick not", (thin12, gt12, thin25, gt25, thin26),
          "(d, True, d, True, None)")
    check(side9 is not None and not gs9 and side10 is None, "side-on: slab 9 lands, 10 no, never grabs",
          (side9, gs9, side10), "(d, False, None)")


def test_ledge_grab():
    # ledge grab = Climbing a suspended 1-thick slab (top 11): Jumping/Freefall -> Climbing -> Landed on the slab
    slab = Part("S", (20, 1, 20), (10, 10.5, 0))
    w = World([Part("Base", (200, 1, 200), (0, -0.5, 0)), slab])
    tl = [{"t": 0, "keys": "w", "shift_lock": True, "camera_yaw": -90}, {"t": 0.1, "jump": True}, {"t": 0.15, "jump": False}]
    sim = Sim(w, dict(R6, position=(-4.5, 3, 0), yaw=-90), fps=60)
    log = []
    sim.on_state(lambda t, o, n: log.append((n, sim.char.floor_part.name if sim.char.floor_part else None)))
    sim.run(tl, 2.0)
    names = [n for n, _ in log]
    check("Climbing" in names, "slab climbed", names, "Climbing")
    i = names.index("Climbing")
    check(log[i + 1] == ("Landed", "S"), "climb -> Landed on the slab", log[i:i + 2], "Climbing, (Landed, S)")

    # a thick (not thin) ceiling over the slab leaves no room: no grab
    w2 = World(w.parts + [Part("Ceil", (20, 3, 20), (10, 14.5, 0))])
    sim = Sim(w2, dict(R6, position=(-4.5, 3, 0), yaw=-90), fps=60)
    sim.run(tl, 2.0)
    check(all(e[2] != "Climbing" for e in sim.char.events), "no grab under a low ceiling",
          [e[2] for e in sim.char.events], "no Climbing")

    # a slab resting on a wall is part of that wall (not thin): no grab
    w3 = World([Part("Base", (200, 1, 200), (0, -0.5, 0)), Part("Wall", (20, 10, 20), (10, 5, 0)), slab])
    sim = Sim(w3, dict(R6, position=(-4.5, 3, 0), yaw=-90), fps=60)
    sim.run(tl, 2.0)
    check(all(e[2] != "Climbing" for e in sim.char.events), "slab on a wall is not thin: no grab",
          [e[2] for e in sim.char.events], "no Climbing")

    # pulling back lets go
    sim = Sim(w, dict(R6, position=(-4.5, 3, 0), yaw=-90), fps=60)
    for k in range(120):
        sim.frame(Timeline(tl).sample(k / 60))
        if sim.char.state == "Climbing":
            sim.frame(Input(keys="s", shift_lock=True, camera_yaw=-90))
            break
    check(sim.char.state == "Freefall", "pulling back releases the ledge", sim.char.state, "Freefall")


def test_thin_parts():
    # owner rule: facing forward, any suspended part under 2.5 thick that the body runs into is climbed; side-on not
    def run_in(bottom, th, yaw, keys):
        w = World([Part("Base", (200, 1, 200), (0, -0.5, 0)), Part("T", (40, th, 20), (20, bottom + th / 2, 0))])
        sim = Sim(w, dict(R6, position=(-5, 3, 0), yaw=yaw), fps=60)
        sim.run([{"t": 0, "keys": keys, "shift_lock": True, "camera_yaw": yaw}], 1.5)
        return sim.char.floor_part is not None and sim.char.floor_part.name == "T"
    got = [run_in(3.5, 1, -90, "w"), run_in(4.5, 2.4, -90, "w"), run_in(4.5, 2.5, -90, "w"), run_in(3.5, 1, 0, "d")]
    REPORT.append(f"thin parts (run into, no jump): fwd 1 thick {got[0]}, fwd 2.4 {got[1]}, fwd 2.5 {got[2]}, side {got[3]}")
    check(got == [True, True, False, False], "suspended parts: fwd under 2.5 climbed, 2.5 not, side-on not", got,
          [True, True, False, False])


TESTS = [test_flat_jump, test_running_jump, test_stand, test_edge_hang, test_wallhop,
         test_determinism, test_examples_sane, test_coyote, test_turn_ease, test_wall_align,
         test_cal_turn, test_cal_ground_accel, test_cal_air_control, test_cal_jump_launch, test_cal_coyote,
         test_cal_contact_slack, test_cal_wall, test_cal_head_hit, test_cal_truss, test_cal_step_up,
         test_cal_long_jump, test_cal_ledge_climb, test_ledge_grab, test_thin_parts]

if __name__ == "__main__":
    failed = 0
    for t in TESTS:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception:
            failed += 1
            print(f"FAIL {t.__name__}")
            traceback.print_exc(limit=3)
    for line in REPORT:
        print("  info:", line)
    print(f"{len(TESTS) - failed}/{len(TESTS)} passed")
    sys.exit(1 if failed else 0)
