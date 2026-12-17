"""Oriented boxes, SAT overlap and ray-vs-OBB."""
from .vec import dot, cross, length

EPS = 1e-5        # ray: points within EPS of a face count as ON the face (outside)
SAT_SKIP = 1e-6   # penetrations shallower than this are ignored (resting contact)


class OBB:
    __slots__ = ("c", "ax", "h", "lo", "hi")

    def __init__(self, center, axes, half):
        self.c = center
        self.ax = axes      # 3 world-space unit vectors (local X, Y, Z)
        self.h = half       # half extents
        ext = [sum(abs(axes[j][i]) * half[j] for j in range(3)) for i in range(3)]
        self.lo = tuple(center[i] - ext[i] for i in range(3))
        self.hi = tuple(center[i] + ext[i] for i in range(3))


def aabb_overlap(a, b):
    return all(a.lo[i] <= b.hi[i] and a.hi[i] >= b.lo[i] for i in range(3))


def sat(a, b, ok=None):
    """Return (depth, normal) or None. Normal points from b towards a (push a along it).
    ok(normal, depth) -> False rejects that axis (internal faces); the next shallowest is used."""
    d = (a.c[0] - b.c[0], a.c[1] - b.c[1], a.c[2] - b.c[2])
    best, bn = 1e30, None
    cands = []

    def test(L, edge):
        nonlocal best, bn
        ra = a.h[0] * abs(dot(a.ax[0], L)) + a.h[1] * abs(dot(a.ax[1], L)) + a.h[2] * abs(dot(a.ax[2], L))
        rb = b.h[0] * abs(dot(b.ax[0], L)) + b.h[1] * abs(dot(b.ax[1], L)) + b.h[2] * abs(dot(b.ax[2], L))
        dist = dot(d, L)
        ov = ra + rb - abs(dist)
        if ov <= 0:
            return False
        cands.append((ov + (1e-4 if edge else 0.0), ov, L if dist >= 0 else (-L[0], -L[1], -L[2])))
        # prefer face axes over edge axes unless clearly shallower (avoids odd pushes)
        if ov < best - (1e-4 if edge else 0.0):
            best = ov
            bn = L if dist >= 0 else (-L[0], -L[1], -L[2])
        return True

    for L in a.ax + b.ax:
        if not test(L, False):
            return None
    for i in range(3):
        for j in range(3):
            c = cross(a.ax[i], b.ax[j])
            ln = length(c)
            if ln < 1e-6:
                continue
            if not test((c[0] / ln, c[1] / ln, c[2] / ln), True):
                return None
    if ok is not None:
        cands.sort(key=lambda c: c[0])
        best, bn = next(((ov, n) for _, ov, n in cands if ok(n, ov)), (best, bn))
    if best <= SAT_SKIP or bn is None:
        return None
    return best, bn


def point_in(p, box, eps=1e-4):
    r = (p[0] - box.c[0], p[1] - box.c[1], p[2] - box.c[2])
    return all(abs(dot(r, box.ax[i])) < box.h[i] - eps for i in range(3))


def ray_obb(o, d, max_t, box):
    """Ray vs OBB. Returns (t, normal) or None.

    Roblox rule kept exact: a ray whose ORIGIN is inside the box does not hit it.
    Origins within EPS of a face count as outside; a ray running parallel to a face
    plane within EPS of it misses (so rays grazing a flush seam never hit).
    """
    rel = (o[0] - box.c[0], o[1] - box.c[1], o[2] - box.c[2])
    tnear, tfar, nrm = -1e30, 1e30, None
    inside = True
    for i in range(3):
        a = box.ax[i]
        lo = rel[0] * a[0] + rel[1] * a[1] + rel[2] * a[2]
        ld = d[0] * a[0] + d[1] * a[1] + d[2] * a[2]
        h = box.h[i]
        if abs(lo) >= h - EPS:
            inside = False
        if abs(ld) < 1e-12:
            if abs(lo) >= h - EPS:
                return None
            continue
        t1, t2 = (-h - lo) / ld, (h - lo) / ld
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tnear:
            tnear = t1
            s = -1.0 if ld > 0 else 1.0
            nrm = (a[0] * s, a[1] * s, a[2] * s)
        if t2 < tfar:
            tfar = t2
    if inside or nrm is None:
        return None
    if tnear > tfar or tfar < 0 or tnear > max_t:
        return None
    return max(tnear, 0.0), nrm
