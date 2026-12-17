"""rbxchar episode environment: sim + camera + tracker (domain randomisation) + `next` bookkeeping."""
import copy, math, os, random, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from rbxchar import Sim, Input, World, Part, CharacterConfig
from rbxchar.geometry import OBB
from rbxchar.humanoid import DEAD
import contract as C

# --- hot-path patches (sim repo untouched): unrolled raycast broadphase, cached character boxes
import rbxchar.world as _w, rbxchar.humanoid as _h
from rbxchar.geometry import ray_obb as _ray_obb
from rbxchar.world import Hit as _Hit


def _fast_raycast(self, origin, direction, max_t):
    ox, oy, oz = origin
    ex, ey, ez = ox + direction[0] * max_t, oy + direction[1] * max_t, oz + direction[2] * max_t
    lx, hx = (ox, ex) if ox < ex else (ex, ox)
    ly, hy = (oy, ey) if oy < ey else (ey, oy)
    lz, hz = (oz, ez) if oz < ez else (ez, oz)
    best = None
    for p in self.parts:
        if not p.can_collide:
            continue
        b = p.obb
        bl, bh = b.lo, b.hi
        if bl[0] > hx or bh[0] < lx or bl[1] > hy or bh[1] < ly or bl[2] > hz or bh[2] < lz:
            continue
        r = _ray_obb(origin, direction, max_t, b)
        if r and (best is None or r[0] < best.t):
            t, n = r
            best = _Hit(p, t, (ox + direction[0] * t, oy + direction[1] * t, oz + direction[2] * t), n)
    return best


_orig_boxes = _h.Character._boxes


def _cached_boxes(self):
    key = (self.pos[0], self.pos[1], self.pos[2], self.yaw)
    c = getattr(self, "_bx", None)
    if c is not None and c[0] == key:
        return c[1]
    out = _orig_boxes(self)
    self._bx = (key, out)
    return out


_w.World.raycast = _fast_raycast
_h.Character._boxes = _cached_boxes

ROOT_OFF = 3.0     # R6: root centre above the feet
_world_cache = {}


def make_parts(course):
    """(list of sim Parts, lo (N,3), hi (N,3), kill mask) for a course, cached per process."""
    key = course["id"]
    if key in _world_cache:
        return _world_cache[key]
    parts, lo, hi, kill = [], [], [], []
    for i, r in enumerate(course["parts"]):
        p = Part(name="p%d" % i, size=tuple(r[3:6]), position=tuple(r[0:3]))
        rot = r[6:15]    # row-major; local axes = columns
        axes = ((rot[0], rot[3], rot[6]), (rot[1], rot[4], rot[7]), (rot[2], rot[5], rot[8]))
        p.obb = OBB(tuple(r[0:3]), axes, tuple(s / 2 for s in r[3:6]))
        parts.append(p); lo.append(p.obb.lo); hi.append(p.obb.hi); kill.append(r[15] != 0)
    if len(_world_cache) > 400:
        _world_cache.clear()
    res = (parts, np.array(lo), np.array(hi), np.array(kill, bool))
    _world_cache[key] = res
    return res


class Env:
    def __init__(self, course, fps, cam_deg=None):
        self.course = course
        self.parts, self.lo, self.hi, self.kill = make_parts(course)
        self.path = course["path"]
        self.n = len(self.path)
        self.fps = fps
        s = course["start"]
        self.sim = Sim(World(self.parts), CharacterConfig(rig="R6", position=(s[0], s[1] + ROOT_OFF + 0.05, s[2]), yaw=cam_deg or 0.0), fps=fps)
        self.sim.char.world = self.sim.world
        self.cam = cam_deg if cam_deg is not None else 0.0   # degrees, rbxchar convention
        self.sim.camera_yaw = self.cam
        self.local = len(self.parts) > 3
        self.k = 0
        self.fi = 0
        self.nxt = 0
        self.dead_kill = False
        self.low_y = min(w[1] for w in self.path)
        # settle (not counted)
        for _ in range(max(2, int(0.25 * fps))):
            self._frame("", False)
        self.fi = 0
        self.sim.frame_index = 0
        self._refresh()
        self.sim._substeps_base = self.sim._substeps

    # -- stepping
    def _refresh(self):
        if not self.local:
            return
        x, y, z = self.sim.char.pos
        m = (self.hi[:, 0] >= x - 5) & (self.lo[:, 0] <= x + 5) & (self.hi[:, 2] >= z - 5) & (self.lo[:, 2] <= z + 5) & (self.hi[:, 1] >= y - 12) & (self.lo[:, 1] <= y + 10)
        self.sim.world.parts = [self.parts[i] for i in np.nonzero(m)[0]]

    def _frame(self, keys, jump):
        self.sim.frame(Input(keys=keys, jump=jump, camera_yaw=self.cam, shift_lock=True))

    def feet(self):
        p = self.sim.char.pos
        return (p[0], p[1] - ROOT_OFF, p[2])

    def tick(self, yaw_delta, move, jump):
        """yaw_delta rad (+ = turn right), move 0..8, jump bool. One 20 ms tick."""
        self.cam = (self.cam - math.degrees(yaw_delta) + 180.0) % 360.0 - 180.0
        keys = C.MOVE_KEYS[move]
        t_end = (self.k + 1) * C.TICK - 1e-9
        self._refresh()
        while self.fi / self.fps < t_end:
            self._frame(keys, bool(jump))
            self.fi += 1
        self.k += 1
        if self.kill.any():
            x, y, z = self.sim.char.pos
            m = self.kill & (self.hi[:, 0] >= x - 1.1) & (self.lo[:, 0] <= x + 1.1) & (self.hi[:, 2] >= z - 1.1) & (self.lo[:, 2] <= z + 1.1) & \
                (self.hi[:, 1] >= y - ROOT_OFF - 0.1) & (self.lo[:, 1] <= y + 2.9)
            if m.any():
                self.dead_kill = True

    def clone(self):
        e = copy.copy(self)
        sim = copy.copy(self.sim)
        ch = copy.copy(self.sim.char)
        ch.pos, ch.vel, ch.events, ch.listeners = list(ch.pos), list(ch.vel), [], []
        w = copy.copy(self.sim.world)
        sim.world = ch.world = w
        sim.char = ch
        e.sim = sim
        return e

    # -- state queries (privileged: true feet)
    def advance_true(self):
        self.nxt = C.advance(self.path, self.nxt, self.feet())
        return self.nxt

    def failed(self):
        if self.dead_kill or self.sim.char.state == DEAD:
            return True
        f = self.feet()
        i = min(self.nxt, self.n - 1)
        lo = min(self.path[i][1], self.path[max(i - 1, 0)][1])
        return f[1] < lo - 4.0

    def done(self):
        return self.nxt >= self.n


class Tracker:
    """Tracked feet history with per-episode domain randomisation (noise, latency, rate, drops)."""
    def __init__(self, rng, strong=None):
        z = rng.random() < 0.3 if strong is None else not strong
        self.sigma = 0.0 if z else rng.uniform(0, 0.3)
        self.lat = rng.uniform(0, 0.06)
        self.rate = rng.uniform(20, 60)
        self.drop = 0.0 if rng.random() < 0.4 else rng.uniform(0.02, 0.15)
        self.rng = rng
        self.trace = []            # (t, x, y, z) true, per tick end
        self.next_s = 0.0
        self.hist = []

    def seed(self, feet):
        self.trace = [(-1.0, *feet), (0.0, *feet)]
        self.hist = [(-0.3 + 0.02 * i, *feet) for i in range(15)] if True else []
        self.next_s = 0.0

    def update(self, t, feet):
        """call at each tick end time t with the true feet; adds the samples that have arrived by t."""
        self.trace.append((t, *feet))
        if len(self.trace) > 40:
            self.trace = self.trace[-30:]
        added = False
        while self.next_s + self.lat <= t + 1e-9:
            ts = self.next_s
            self.next_s += 1.0 / self.rate
            if self.rng.random() < self.drop:
                continue
            # interpolate the true trace at ts
            tr = self.trace
            j = len(tr) - 1
            while j > 0 and tr[j][0] > ts:
                j -= 1
            a = tr[j]; b = tr[min(j + 1, len(tr) - 1)]
            u = 0.0 if b[0] == a[0] else min(1.0, max(0.0, (ts - a[0]) / (b[0] - a[0])))
            g = self.rng.gauss
            s = self.sigma
            self.hist.append((ts, a[1] + (b[1] - a[1]) * u + g(0, s), a[2] + (b[2] - a[2]) * u + g(0, s), a[3] + (b[3] - a[3]) * u + g(0, s)))
            added = True
        if added:
            tl = self.hist[-1][0] - C.HIST_KEEP
            k = 0
            while k < len(self.hist) - 2 and self.hist[k][0] < tl:
                k += 1
            self.hist = self.hist[k:]
