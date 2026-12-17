"""Regenerate studio/scenarios.json (run: uv run python studio/make_scenarios.py).
Zones are 300 studs apart along X. Floors have their top at y=0. Timelines hold keyframe values until the next one.
Take-off times for ledge / gap scenarios are estimated with the sim itself (open loop on the real side)."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from rbxchar import Sim, World, Part  # noqa: E402
from rbxchar import vec  # noqa: E402

ZONE = 300
HRP_Y = 3.1          # R15 default HipHeight 2: root centre = floor + 3 (+0.1 drop)
S = []


def floor(sx=240, sz=240, y=-40.0, x=0, z=0):
    return {"name": "Floor", "size": [sx, 1, sz], "position": [x, y - 0.5, z]}


def part(name, size, pos, rot=(0, 0, 0)):
    return {"name": name, "size": size, "position": pos, "rotation": list(rot)}


def mv(x=0.0, z=0.0):
    n = math.hypot(x, z)
    return [x / n, 0, z / n] if n > 1e-9 else [0, 0, 0]


def key(t, move=(0, 0), jump=False):
    return {"t": round(t, 3), "move": mv(*move) if len(move) == 2 else list(move), "jump": jump}


def add(name, parts, start, tl, duration, yaw=None):
    sx, sy, sz = start
    if yaw is None:
        m = next((k["move"] for k in tl if any(k["move"])), [0, 0, -1])
        yaw = round(vec.wrap180(vec.heading_yaw(m[0], m[2])), 3)
    S.append({"name": name, "parts": json.loads(json.dumps(parts)), "start": {"position": [sx, sy, sz], "yaw": yaw},
              "timeline": tl, "duration": duration})


def probe(parts, start, tl, until, test):
    """Sim-estimated first time test(pos) is true (to place jump keys)."""
    sim = Sim(World(parts), {"position": start, "yaw": 0.0}, fps=60)
    for i in range(int(until * 60)):
        t = i / 60
        sim.frame(__import__("rbxchar").Timeline(tl).sample(t))
        if test(sim.char.position):
            return t
    return None


FWD = (0, -1)
add("flat_walk", [floor(y=0)], (0, HRP_Y, 0), [key(0, FWD), key(2.0)], 3.5)
add("turns", [floor(y=0)], (0, HRP_Y, 0),
    [key(0, FWD), key(1.5, (0, 1)), key(3.0, (1, 0)), key(4.5)], 5.5)
for ang in (20, 45, 70):   # angle between walk direction and the wall surface
    a = math.radians(ang)
    m = (math.sin(a), -math.cos(a))
    add(f"wall_{ang}", [floor(y=0), part("Wall", [4, 20, 200], [10, 10, 0])], (6, HRP_Y, 40),
        [key(0, m), key(2.0)], 2.6)
add("jump_stand", [floor(y=0)], (0, HRP_Y, 0), [key(0), key(0.3, jump=True), key(0.4)], 2.0)
add("jump_run", [floor(y=0)], (0, HRP_Y, 0),
    [key(0, FWD), key(1.0, FWD, True), key(1.15, FWD)], 3.0)
add("wall_jump_hug", [floor(y=0), part("Wall", [4, 40, 100], [10, 20, 0])], (0, HRP_Y, 0),
    [key(0, (1, 0)), key(1.0, (1, 0), True), key(1.2, (1, 0))], 3.0)
add("seam_wall_jump", [floor(y=0), part("WallLower", [4, 6, 100], [10, 3, 0]),
                       part("WallUpper", [4, 30, 100], [10, 21, 0])], (0, HRP_Y, 0),
    [key(0, (1, 0)), key(1.0, (1, 0), True)], 4.0)

led = [part("Ledge", [60, 1, 60], [0, -0.5, 0]), floor(y=-40)]
st = (0, HRP_Y, -20)
te = probe(led, st, [key(0, FWD)], 3, lambda p: p[2] < -30.2) or 1.0
add("ledge_walk_off", led, st, [key(0, FWD)], 2.5)
for tag, d in (("a", 0.06), ("b", 0.14)):
    tj = round(te + d, 3)
    add(f"ledge_jump_{tag}", led, st, [key(0, FWD), key(tj, FWD, True), key(tj + 0.15, FWD)], 2.5)

for h, tag in ((2.0, "2_0"), (2.3, "2_3")):
    add(f"step_{tag}", [floor(y=0), part("Step", [40, h, 20], [0, h / 2, -20])], (0, HRP_Y, 0),
        [key(0, FWD)], 2.5)
add("ceiling_jump", [floor(y=0), part("Ceiling", [20, 1, 20], [0, 7.4, 0])], (0, HRP_Y, 0),
    [key(0), key(0.3, jump=True), key(0.6)], 2.0)

# Held-jump controls for seam_wall_jump: same walk (+x from 0, jump held from t=1 s), no seam.
add("held_jump_flat", [floor(y=0)], (0, HRP_Y, 0), [key(0, (1, 0)), key(1.0, (1, 0), True)], 4.0)
add("held_jump_wall", [floor(y=0), part("Wall", [4, 36, 100], [10, 18, 0])], (0, HRP_Y, 0),
    [key(0, (1, 0)), key(1.0, (1, 0), True)], 4.0)

# Gap sweep: the jump is triggered by position (bot.luau: jump_when_x = first frame HRP x is past X, held `hold` s).
# Ledge A ends at x=0; E is how far past the edge the root is when jump is pressed (>= ~2.1 studs = coyote window at 16 studs/s).
for gap in (9, 10, 11):
    for e in (0.0, 0.8, 1.6, 2.2):
        pa = part("LedgeA", [30, 1, 10], [-15, -0.5, 0])
        pb = part("LedgeB", [30, 1, 10], [gap + 15, -0.5, 0])
        ps = [pa, pb, floor(y=-40)]
        trig = {"t": 0.0, "move": [1.0, 0, 0.0], "jump": False, "jump_when_x": e, "hold": 0.2}
        add(f"long_jump_{gap}_e{e:.1f}", ps, (-25, HRP_Y, 0), [trig], 3.0)

for i, s in enumerate(S):
    o = ZONE * i
    s["zone_x"] = o
    for p in s["parts"]:
        p["position"][0] += o
        p["name"] = f"{s['name']}_{p['name']}"
    s["start"]["position"][0] += o
    for k in s["timeline"]:
        if "jump_when_x" in k:
            k["jump_when_x"] += o

out = os.path.join(os.path.dirname(__file__), "scenarios.json")
with open(out, "w") as f:
    f.write("[\n" + ",\n".join(json.dumps(s, separators=(",", ":")) for s in S) + "\n]\n")
print(f"{len(S)} scenarios -> {out}")
