"""Success rate + mean time on the held-out set for expert / net / scripted baseline.
python walkernet/eval.py [--net out/walker-net.bin] [--modes baseline,net,expert] [--n 40] [--seeds 2]"""
import argparse, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import courses, workers, nn

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def evaluate(pool, mode, cis, seeds, weights=None):
    tasks = [(ci, 7000 + s * 131 + ci, mode, weights, 0.0, 0.0, False, mode == "expert") for ci in cis for s in range(seeds)]
    t0 = time.time()
    rs = workers.run(pool, tasks)
    ok = [r for r in rs if r["success"]]
    return dict(mode=mode, n=len(rs), success=len(ok) / len(rs), mean_time=float(np.mean([r["time"] for r in ok])) if ok else float("nan"),
                wall=time.time() - t0, rs=rs)


def fmt(e):
    return "%-8s episodes %3d  success %5.1f%%  mean time (successes) %5.1fs  wall %.0fs" % (e["mode"], e["n"], 100 * e["success"], e["mean_time"], e["wall"])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--net", default=os.path.join(OUT, "walker-net.bin"))
    ap.add_argument("--modes", default="baseline,net,expert")
    ap.add_argument("--n", type=int, default=40, help="eval courses")
    ap.add_argument("--seeds", type=int, default=2)
    a = ap.parse_args()
    cs = courses.load()
    ev = [i for i, c in enumerate(cs) if c["eval"]]
    ev = ev[::max(1, len(ev) // a.n)][:a.n]
    pool = workers.make_pool(5)
    res = {}
    for m in a.modes.split(","):
        w = nn.read_wnet(a.net) if m == "net" else None
        res[m] = evaluate(pool, m, ev, a.seeds, w)
        print(fmt(res[m]), flush=True)
    if "baseline" in res and "net" in res:
        print("net %s the baseline (success %.1f%% vs %.1f%%)" % ("BEATS" if res["net"]["success"] > res["baseline"]["success"] else "does NOT beat",
              100 * res["net"]["success"], 100 * res["baseline"]["success"]))
    if "baseline" in res and "expert" in res:
        print("expert %s the baseline (success %.1f%% vs %.1f%%)" % ("beats" if res["expert"]["success"] > res["baseline"]["success"] else "does NOT beat",
              100 * res["expert"]["success"], 100 * res["baseline"]["success"]))
    pool.close()
