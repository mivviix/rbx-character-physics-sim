"""Fit the ground autorotate gain and the wall torque / friction parameters to the Studio recordings.
Run: uv run python studio/fit_wall.py   (prints the best parameters; copy them into CharacterConfig defaults)
Data: studio/recordings/turns.json (ground turn gain) and wall_20/45/70.json (wall torque gain + friction mu).
Objective for the walls: yaw error and slide speed (|vz|, mean over t in 0.7..2.0 s) against the real steady states,
plus the whole-run yaw RMS so the approach speed matches too."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from rbxchar import vec  # noqa: E402
from rbxchar.studio import REC, SCEN, replay  # noqa: E402

SCEN_BY = {s["name"]: s for s in json.loads(SCEN.read_text())}
RECS = {n: json.loads((REC / f"{n}.json").read_text()) for n in ("turns", "wall_20", "wall_45", "wall_70")}


def run(name, **ov):
    _, sm = replay(SCEN_BY[name], RECS[name], overrides=ov)
    return sm


def turn_cost(gain):
    sm = run("turns", turn_gain_ground=gain)
    e = [vec.wrap180(f["yaw"] - s[1]) for f, s in zip(RECS["turns"]["frames"], sm)]
    return math.sqrt(sum(x * x for x in e) / len(e))


def wall_cost(kw, mu, cp, verbose=False):
    cost = 0.0
    for name in ("wall_20", "wall_45", "wall_70"):
        fr = RECS[name]["frames"]
        sm = run(name, wall_torque_gain=kw, wall_friction=mu, wall_pull_slide=cp, turn_gain_ground=GAIN)
        yaw_e = [vec.wrap180(f["yaw"] - s[1]) for f, s in zip(fr, sm) if f["t"] < 2.0]
        rms = math.sqrt(sum(x * x for x in yaw_e) / len(yaw_e))
        idx = [i for i, f in enumerate(fr) if 0.7 <= f["t"] < 2.0]
        slide_r = sum(abs(fr[i]["vel"][2]) for i in idx) / len(idx)
        slide_s = sum(abs(sm[i][2][2]) for i in idx) / len(idx)
        yaw_end = sum(sm[i][1] for i in idx) / len(idx)
        if verbose:
            print(f"  {name}: yaw rms {rms:5.1f}  end yaw real {sum(fr[i]['yaw'] for i in idx) / len(idx):6.1f} "
                  f"sim {yaw_end:6.1f}  slide real {slide_r:5.2f} sim {slide_s:5.2f}")
        cost += rms / 5.0 + abs(slide_r - slide_s)
    return cost


GAIN = 9.5
MU_FIXED = 0.3   # held: the NPC shift-lock wall_slide_r6 data (tests) fixes mu where autorotate pull is zero; `--free-mu` fits it too

if __name__ == "__main__":
    best = min(((turn_cost(g / 10), g / 10) for g in range(60, 121)))
    GAIN = best[1]
    print(f"ground turn gain: {GAIN:.1f} 1/s (yaw rms {best[0]:.2f} deg on turns.json)")
    FREE = "--free-mu" in sys.argv
    p = [30.0, 0.5 if FREE else MU_FIXED, 0.5]                      # wall_torque_gain, wall_friction, wall_pull_slide
    steps = [10.0, 0.2 if FREE else 0.0, 0.5]
    c0 = wall_cost(*p)
    while max(steps[i] / max(abs(p[i]), 1) for i in (0, 2)) > 1e-3:   # coordinate descent
        moved = False
        for i in range(3):
            for sgn in (1, -1):
                q = list(p)
                q[i] = max(0.0, q[i] + sgn * steps[i])
                c1 = wall_cost(*q)
                if c1 < c0 - 1e-9:
                    p, c0, moved = q, c1, True
        if not moved:
            steps = [x / 2 for x in steps]
    print(f"wall: wall_torque_gain={p[0]:.2f} wall_friction={p[1]:.3f} wall_pull_slide={p[2]:.3f} cost {c0:.3f}")
    wall_cost(*p, verbose=True)
