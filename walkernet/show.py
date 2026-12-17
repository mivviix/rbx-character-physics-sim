"""Write a 60 fps run of the net (or expert/baseline) on an eval course as a scene JSON the rbxchar UI replays.
uv run --extra train python walkernet/show.py [net|expert|baseline]"""
import json, sys
import courses, simenv
from episode import run_episode
from nn import Net, read_wnet

mode = sys.argv[1] if len(sys.argv) > 1 else "net"
net = Net(read_wnet("out/walker-net.bin")) if mode == "net" else None
log = []
orig = simenv.Env._frame
def rec(self, keys, jump):
    if not log or log[0][0] is not self:
        c = self.sim.char
        log.clear(), log.append((self, [p for p in self.parts], list(c.pos), c.yaw))
    log.append({"t": round(self.fi / self.fps, 4), "keys": keys, "jump": jump, "camera_yaw": self.cam, "shift_lock": True})
    orig(self, keys, jump)
simenv.Env._frame = rec
best = (0, None)
for ci, c in enumerate(courses.load()):
    if not c["eval"]:
        continue
    for seed in range(20):
        log.clear()
        r = run_episode(c, seed, mode, net=net, collect=False, label=(mode == "expert"))
        if r["fps"] == 60 and r["success"]:
            _, parts, pos, yaw = log[0]
            scene = {"description": f"{mode} on {c.get('name', ci)} seed {seed}, {r['time']:.1f} s",
                     "duration": r["time"] + 1.0, "character": {"rig": "R6", "position": pos, "yaw": yaw},
                     "parts": [{"name": p.name, "size": p.size, "position": p.position, "rotation": p.rotation} for p in parts],
                     "timeline": log[1:]}
            if r["time"] > best[0]:
                best = (r["time"], scene)
            break
if not best[1]:
    sys.exit(print("no 60 fps success found"))
out = f"out/show-{mode}.json"
json.dump(best[1], open(out, "w"))
print(out, best[1]["description"])
