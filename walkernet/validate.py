"""Keep only the courses the privileged expert can solve once in the sim (planner plans can use tricks the sim does not reproduce).
python walkernet/validate.py   (reads SCRATCH/courses.pkl = raw build, keeps a copy as courses_raw.pkl, writes the filtered courses.pkl)"""
import os, pickle, shutil, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import courses, workers

if __name__ == "__main__":
    raw = courses.SCRATCH + "/courses_raw.pkl"
    if not os.path.exists(raw):
        shutil.copy(courses.SCRATCH + "/courses.pkl", raw)
    shutil.copy(raw, courses.SCRATCH + "/courses.pkl")
    cs = pickle.load(open(raw, "rb"))
    pool = workers.make_pool(5)
    rs = workers.run(pool, [(i, 99, "expert", None, 0.0, 0.0, False, True) for i in range(len(cs))])
    good = []
    for r in rs:
        if r["success"]:
            c = dict(cs[r["ci"]]); c["expert_time"] = r["time"]; good.append(c)
    print("validated %d of %d courses (eval %d, fixtures %d)" % (len(good), len(cs), sum(c["eval"] for c in good), sum(c["kind"] == "fixture" for c in good)))
    pickle.dump(good, open(courses.SCRATCH + "/courses.pkl", "wb"))
