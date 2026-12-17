"""Score Jumping-state exit candidates against the Studio recordings.
Run: uv run python studio/score_jump_exit.py
For each candidate "stay in Jumping (vy held at v0, no gravity)" predicate it replays the jump recordings and compares,
per jump, the Jumping frame count and the apex rise (real vs sim). Lower score is better:
score = sum over jumps of |frames real - sim| + |apex real - sim| (missing sim jump counts as 3 frames + 3 studs).
The predicate is evaluated at take-off and after every step (while Jumping); the shipped one is `e_held_wall`
(Character._jump_stays). Candidates: (a) floor ray still hits, (b) wall/any contact, (c) min time + (a)/(b),
(d) rise above the floor point below a height, (e) jump already held + pressed on a wall (shipped)."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from rbxchar import humanoid as H  # noqa: E402
from rbxchar.studio import REC, SCEN, jumps, replay  # noqa: E402

SCEN_BY = {s["name"].replace(".", "_"): s for s in json.loads(SCEN.read_text())}
NAMES = ("held_jump_flat", "jump_stand", "jump_run", "held_jump_wall", "seam_wall_jump")
MIN_T = 0.045


def floor_hit(c):
    return any(d[2] is not None for d in c.debug_floor)


def contact(c):
    return c._wall_n is not None or floor_hit(c)


CANDS = {
    "none (1 step)": lambda c, held, wall, t: False,
    "a floor ray hits": lambda c, held, wall, t: floor_hit(c),
    "b wall contact": lambda c, held, wall, t: wall,   # unbounded: never exits while pressed on the wall
    "b' any contact": lambda c, held, wall, t: contact(c) or wall,
    "c min time + a": lambda c, held, wall, t: t < MIN_T and floor_hit(c),
    "c min time + b": lambda c, held, wall, t: t < MIN_T and wall,
    "c' min time only": lambda c, held, wall, t: t < MIN_T,
    "d rise < 0.5 over rest": lambda c, held, wall, t: c.pos[1] - (c.floor_y or 0.0) - c._rest_offset() < 0.5,
    "e held + wall + min time (shipped)": lambda c, held, wall, t: held and wall and t < MIN_T,
}


def run(name, pred):
    state = {"t0": None}
    orig_step, orig_stays = H.Character.step, H.Character._jump_stays

    def stays(self, held, wall):
        state["t0"] = self._cur_t
        state["on"] = pred(self, held, wall, 0.0)   # later steps only extend a hold the take-off decision started
        return state["on"]

    def step(self, dt, t, move, jump, shift_lock):
        self._cur_t = t
        orig_step(self, dt, t, move, jump, shift_lock)
        if self.state == H.JUMPING and state.get("on"):   # decide the NEXT step's hold
            state["on"] = pred(self, True, self._wall_n is not None, t + dt - state["t0"])
            self._hold_until = t + dt + 1e-6 if state["on"] else -1.0

    H.Character.step, H.Character._jump_stays = step, stays
    try:
        rec = json.loads((REC / f"{name}.json").read_text())
        _, sm = replay(SCEN_BY[name], rec)
    finally:
        H.Character.step, H.Character._jump_stays = orig_step, orig_stays
    return rec, sm


def frames(states):
    out, i = [], 0
    while i < len(states):
        if states[i] == "Jumping" and (i == 0 or states[i - 1] != "Jumping"):
            j = i
            while j < len(states) and states[j] == "Jumping":
                j += 1
            out.append(j - i)
            i = j
        else:
            i += 1
    return out


def score(pred, verbose=False):
    total = 0.0
    for name in NAMES:
        rec, sm = run(name, pred)
        rest = rec["start"]["pos"][1]
        rs, ss = [f["state"] for f in rec["frames"]], [x[3] for x in sm]
        jr = jumps([f["pos"][1] for f in rec["frames"]], rs)
        js = jumps([x[0][1] for x in sm], ss)
        fr, fs = frames(rs), frames(ss)
        line = []
        for k in range(len(jr)):
            ar = jr[k][2] - rest
            if k < len(js):
                a_s, f_s = js[k][2] - rest, fs[k]
            else:
                a_s, f_s = ar - 3.0, fr[k] + 3
            total += abs(fr[k] - f_s) + abs(ar - a_s)
            line.append(f"{fr[k]}/{f_s}f {ar:.2f}/{a_s:.2f}")
        if verbose:
            print(f"   {name:15s} (real/sim frames, apex): " + " | ".join(line))
    return total


if __name__ == "__main__":
    res = []
    for label, pred in CANDS.items():
        res.append((score(pred), label))
    for s, label in sorted(res):
        print(f"{s:7.2f}  {label}")
        score(CANDS[label], verbose=True)
