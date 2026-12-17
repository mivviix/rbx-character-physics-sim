"""Courses: fixtures (via plan-gen --dump) and procedural obbies, each with a planner path from plan-gen.
Course = dict(id, kind, parts=np.float64 (N,16): pos3 size3 rot9 kill, start (feet xyz), goal (feet xyz), path list of 8-tuples).
Usage: python walkernet/courses.py build [--procedural N] [--jobs 3]   (writes SCRATCH/courses.pkl)"""
import math, os, pickle, subprocess, sys, glob, random, time
import numpy as np

SCRATCH = "/tmp/claude-1000/s/346347502344/scratchpad/walkernet"
PATCHES = os.path.expanduser("~/.config/vkBasalt-overlay/patches")
PLANGEN = os.path.join(PATCHES, "plan-gen")
HEAD = 5.9
EVAL_FIXTURES = ("gym-S03", "gym-S08", "gym-S13", "gym-S18", "replay-wrap-block", "replay-ring-edge")
EVAL_SEEDS = range(100000, 100100)


class Planner:
    """One persistent plan-gen process."""
    def __init__(self):
        self.p = subprocess.Popen([PLANGEN], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def plan(self, parts, start_feet, goal_feet):
        L = ["start %.4f %.4f %.4f" % (start_feet[0], start_feet[1] + HEAD, start_feet[2]), "goal %.4f %.4f %.4f" % tuple(goal_feet)]
        for r in parts:
            L.append("part " + " ".join("%.5f" % v for v in r[:15]) + " %d" % int(r[15]))
        L.append("end")
        self.p.stdin.write("\n".join(L) + "\n"); self.p.stdin.flush()
        wps = []
        while True:
            ln = self.p.stdout.readline()
            if not ln:
                raise RuntimeError("plan-gen died")
            f = ln.split()
            if f[0] == "wp":
                wps.append((float(f[1]), float(f[2]), float(f[3]), float(f[4]), float(f[5]), float(f[6]), float(f[7]), float(f[8])))
            elif f[0] == "done":
                return wps, float(f[2])
            elif f[0] == "fail":
                return None, ln

    def close(self):
        self.p.stdin.close(); self.p.wait()


def read_dump(path):
    out = subprocess.run([PLANGEN, "--dump", path], capture_output=True, text=True, check=True).stdout
    start = goal = None; parts = []; nshaped = 0
    for ln in out.splitlines():
        f = ln.split()
        if f[0] == "start": start = tuple(map(float, f[1:4]))
        elif f[0] == "goal": goal = tuple(map(float, f[1:4]))
        elif f[0] == "part":
            if f[-1] == "shaped": nshaped += 1; continue      # wedges, trusses, ...: skipped (planner and sim see the same world)
            parts.append([float(v) for v in f[1:17]])
    return start, goal, np.array(parts, dtype=np.float64).reshape(-1, 16), nshaped


def crop_parts(parts, path, radius=30.0):
    """Keep the parts within `radius` studs (xz box distance) of the path polyline; always keep nearby kill parts."""
    if len(parts) <= 80:
        return parts
    pts = []
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[2] - a[2]) / 3))
        for k in range(n):
            pts.append((a[0] + (b[0] - a[0]) * k / n, a[2] + (b[2] - a[2]) * k / n))
    pts.append((path[-1][0], path[-1][2]))
    pts = np.array(pts)
    ext = np.abs(parts[:, 6:15]).reshape(-1, 3, 3)   # rot rows
    half = (np.abs(parts[:, None, 6:15].reshape(-1, 3, 3)) * parts[:, 3:6][:, None, :]).sum(2) / 2   # AABB half extent
    keep = np.zeros(len(parts), bool)
    for i, (c, h) in enumerate(zip(parts[:, :3], half)):
        d = np.maximum(np.abs(pts - c[[0, 2]]) - h[[0, 2]], 0)
        keep[i] = (np.hypot(d[:, 0], d[:, 1]).min() < radius)
    return parts[keep]


def top_points(parts, rng, n, min_size=2.5):
    """random points (x, top y, z) on upward-facing tops of unrotated-ish, non-kill parts."""
    cand = [p for p in parts if p[15] == 0 and p[10] > 0.99 and p[3] >= min_size and p[5] >= min_size and p[4] <= 40]
    out = []
    for _ in range(n):
        if not cand: break
        p = cand[rng.randrange(len(cand))]
        # rot is near-identity or a yaw rotation: sample in local xz
        lx, lz = rng.uniform(-0.5, 0.5) * (p[3] - 2.0), rng.uniform(-0.5, 0.5) * (p[5] - 2.0)
        x = p[0] + p[6] * lx + p[8] * lz; z = p[2] + p[12] * lx + p[14] * lz
        out.append((x, p[1] + p[4] / 2, z))
    return out


def static_ok(path):
    """Drop plans that use wallhops (not reproduced by the sim)."""
    for a, b in zip(path[:-1], path[1:]):
        if b[6] != 0:
            return False
    return True


def build_fixtures(planner, rng, per_fixture=6):
    files = sorted(glob.glob(PATCHES + "/gym/gym-S*.bin")) + sorted(glob.glob(PATCHES + "/replay-*.bin")) + sorted(glob.glob(PATCHES + "/tower/*.bin"))
    out = []
    for f in files:
        name = os.path.basename(f)[:-4]
        if name.startswith("mocktail-auto-plan"):
            name = "tower-" + name[-1]
        try:
            start, goal, parts, nsh = read_dump(f)
        except Exception as e:
            print("skip", f, e); continue
        if len(parts) == 0:
            continue
        sfeet = (start[0], start[1] - HEAD, start[2])
        pairs = [(sfeet, goal)]
        # jittered starts near the original (on the same part), original goal; plus random pairs
        for s in top_points(parts, rng, 0):
            pass
        near = [p for p in top_points(parts, rng, 60, 2.0) if math.hypot(p[0] - sfeet[0], p[2] - sfeet[2]) < 6 and abs(p[1] - sfeet[1]) < 1.0]
        for p in near[:2]:
            pairs.append((p, goal))
        tp = top_points(parts, rng, 40, 2.0)
        for _ in range(per_fixture):
            if len(tp) < 2: break
            a, b = rng.sample(tp, 2)
            d = math.hypot(a[0] - b[0], a[2] - b[2])
            if 10 < d < 70:
                pairs.append((a, b))
        for k, (s, g) in enumerate(pairs):
            t0 = time.time()
            wps, info = planner.plan(parts, s, g)
            if wps and not static_ok(wps):
                print("  %s #%d: dropped (unwalkable rise)" % (name, k)); continue
            if not wps or len(wps) < 2:
                print("  %s #%d: no path (%s)" % (name, k, str(info).strip()[:70])); continue
            out.append(dict(id="%s#%d" % (name, k), kind="fixture", eval=name in EVAL_FIXTURES, parts=crop_parts(parts, wps), start=s, goal=g, path=wps))
            print("  %s #%d: %d wp, %d parts kept, %.1fs" % (name, k, len(wps), len(out[-1]["parts"]), time.time() - t0))
    return out


# ------------------------------------------------------------------ procedural
def _rot_y(phi):
    c, s = math.cos(phi), math.sin(phi)
    return [c, 0, s, 0, 1, 0, -s, 0, c]


def box(parts, cx, top, cz, sx, sz, thick, phi, kill=0, hy=None):
    """a box with its top at `top`, footprint sx (local x) by sz (local z), rotated by phi about y."""
    parts.append([cx, top - thick / 2, cz, sx, thick, sz] + _rot_y(phi) + [kill])


def gen_course(seed):
    r = random.Random(seed)
    parts = []
    phi = r.uniform(0, 2 * math.pi)        # heading as an angle: dir = (sin phi, cos phi) in xz, box local z along dir
    x, z, y = r.uniform(-200, 200), r.uniform(-200, 200), r.uniform(60, 140)
    d = lambda ph: (math.sin(ph), math.cos(ph))
    sw = r.uniform(6, 12)
    box(parts, x, y, z, sw, sw, 2, phi)
    start = (x, y, z)
    dx, dz = d(phi)
    cx, cz = x + dx * sw / 2, z + dz * sw / 2    # cursor at the far edge of the current piece
    low = y
    nseg = r.randint(5, 13)
    last_w = sw
    for _ in range(nseg):
        kind = r.choices(["plat", "beam", "pillars", "stairs", "turn"], [5, 2, 1.5, 1.5, 1.5])[0]
        if kind == "turn":
            phi += r.choice([-1, 1]) * r.uniform(0.4, 1.5)
            kind = "plat"
        dx, dz = d(phi)
        gap = r.choice([0, 0, 1, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10, 12]) if r.random() < 0.8 else 0
        rise = 0.0
        u = r.random()
        if u < 0.25: rise = r.uniform(0.2, 1.4)
        elif u < 0.45: rise = r.uniform(1.5, 6.0)
        elif u < 0.52: rise = r.uniform(6.0, 8.2)     # ledge catch
        elif u < 0.70: rise = -r.uniform(0.3, 15.0)
        if rise > 1.5: gap = min(gap, 6)
        if rise > 3: gap = min(gap, 4)
        if rise > 6: gap = min(gap, 2)
        if rise < -8: gap = min(gap, 6)
        side = r.uniform(-2, 2) if gap > 0 and r.random() < 0.5 else 0.0
        nxz = (-dz, dx)
        if kind == "plat":
            w = math.exp(r.uniform(math.log(0.6), math.log(12))); ln = r.uniform(2, 14)
        elif kind == "beam":
            w = r.uniform(0.6, 1.6); ln = r.uniform(6, 20)
        elif kind == "stairs":
            w = r.uniform(4, 8); ln = 0; gap = min(gap, 2)
        else:
            w = 1.0; ln = 0
        if kind in ("plat", "beam"):
            ny = y + rise
            c0 = (cx + dx * gap + nxz[0] * side, cz + dz * gap + nxz[1] * side)
            c = (c0[0] + dx * ln / 2, c0[1] + dz * ln / 2)
            box(parts, c[0], ny, c[1], w, ln, r.choice([1, 1, 2, 4]), phi)
            if r.random() < 0.25 and ln > 4:           # walls beside the path
                off = w / 2 + 0.5 + r.uniform(0, 1.5); sgn = r.choice([-1, 1])
                box(parts, c[0] + nxz[0] * off * sgn, ny + r.uniform(3, 10), c[1] + nxz[1] * off * sgn, 1.0, ln * r.uniform(0.4, 1), 12, phi)
            cx, cz = c0[0] + dx * ln, c0[1] + dz * ln
            y = ny; last_w = w
        elif kind == "stairs":
            n = r.randint(3, 8); run = r.uniform(2, 3.2); step = r.uniform(0.6, 1.4) * r.choice([1, 1, -1])
            px, pz = cx + dx * gap, cz + dz * gap
            for k in range(n):
                y += step
                box(parts, px + dx * run / 2, y, pz + dz * run / 2, w, run, 4, phi)
                px += dx * run; pz += dz * run
            cx, cz = px, pz; last_w = w
        else:   # pillars
            n = r.randint(3, 6)
            px, pz = cx + dx * gap, cz + dz * gap
            for k in range(n):
                y += r.uniform(-1.2, 1.2) if r.random() < 0.5 else 0
                jx = r.uniform(-0.6, 0.6)
                box(parts, px + nxz[0] * jx + dx * 0.5, y, pz + nxz[1] * jx + dz * 0.5, 1, 1, 8, phi)
                s = r.uniform(3, 8); px += dx * (1 + s); pz += dz * (1 + s)
            cx, cz = px - dx * (s - 0.0), pz - dz * (s - 0.0)
            # last pillar centre is now (cx, cz) minus half
            cx, cz = cx + dx * 0.5, cz + dz * 0.5
            last_w = 1
        low = min(low, y)
    # final goal pad
    dx, dz = d(phi)
    gsz = r.uniform(4, 8)
    gc = (cx + dx * r.choice([0, 1, 2, 3]), cz + dz * r.choice([0, 1, 2, 3]))
    box(parts, gc[0] + dx * gsz / 2, y, gc[1] + dz * gsz / 2, gsz, gsz, 2, phi)
    goal = (gc[0] + dx * gsz / 2, y, gc[1] + dz * gsz / 2)
    if r.random() < 0.55:       # kill floor under everything
        box(parts, x, low - r.uniform(6, 14), z, 1000, 1000, 2, 0.0, kill=1)
        parts[-1][1] += 0
    if r.random() < 0.2:        # kill cubes beside the path
        for _ in range(r.randint(1, 3)):
            p = r.choice(parts[:-1]) if len(parts) > 1 else parts[0]
            box(parts, p[0] + r.uniform(-8, 8), p[1] + p[4] / 2 + r.uniform(-1, 1), p[2] + r.uniform(-8, 8), 2, 2, 2, 0.0, kill=1)
    return start, goal, np.array(parts, dtype=np.float64)


def build_procedural(seeds, planner):
    out = []
    for sd in seeds:
        start, goal, parts = gen_course(sd)
        wps, info = planner.plan(parts, start, goal)
        if not wps or len(wps) < 3 or not static_ok(wps):
            continue
        out.append(dict(id="proc%d" % sd, kind="proc", eval=sd in EVAL_SEEDS, parts=parts, start=start, goal=goal, path=wps))
    return out


def _proc_job(args):
    os.nice(5)
    seeds = args
    pl = Planner()
    try:
        return build_procedural(seeds, pl)
    finally:
        pl.close()


def load(eval_only=None):
    with open(SCRATCH + "/courses.pkl", "rb") as f:
        cs = pickle.load(f)
    if eval_only is None:
        return cs
    return [c for c in cs if c["eval"] == eval_only]


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["build"])
    ap.add_argument("--procedural", type=int, default=800)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--no-fixtures", action="store_true")
    a = ap.parse_args()
    os.makedirs(SCRATCH, exist_ok=True)
    from multiprocessing import Pool
    cs = []
    if not a.no_fixtures:
        pl = Planner(); cs += build_fixtures(pl, random.Random(1)); pl.close()
    seeds = list(range(a.procedural)) + list(EVAL_SEEDS)
    chunks = [seeds[i::a.jobs * 4] for i in range(a.jobs * 4)]
    with Pool(a.jobs) as pool:
        for res in pool.imap_unordered(_proc_job, chunks):
            cs += res
    n_ev = sum(c["eval"] for c in cs)
    print("courses: %d (eval %d), procedural %d of %d seeds planned" % (len(cs), n_ev, sum(c["kind"] == "proc" for c in cs), len(seeds)))
    with open(SCRATCH + "/courses.pkl", "wb") as f:
        pickle.dump(cs, f)
