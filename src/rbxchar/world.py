"""Static anchored parts + raycasts."""
from dataclasses import dataclass
from typing import NamedTuple

from . import vec
from .geometry import OBB, ray_obb

PART_CLASSES = ("Part", "TrussPart", "WedgePart")


class Hit(NamedTuple):
    part: "Part"
    t: float
    point: tuple
    normal: tuple


@dataclass
class Part:
    """Oriented box. rotation = euler degrees (rx, ry, rz) applied Roblox-style: R = Rx*Ry*Rz."""
    name: str
    size: tuple
    position: tuple
    rotation: tuple = (0.0, 0.0, 0.0)
    can_collide: bool = True
    class_name: str = "Part"

    def __post_init__(self):
        if self.class_name == "WedgePart":
            raise ValueError(f"part {self.name!r}: WedgePart is not supported (no proper wedge SAT shape "
                             "implemented); use Part boxes instead")
        if self.class_name not in PART_CLASSES:
            raise ValueError(f"part {self.name!r}: unknown class {self.class_name!r}")
        self.size = tuple(float(v) for v in self.size)
        self.position = tuple(float(v) for v in self.position)
        self.rotation = tuple(float(v) for v in self.rotation)
        axes = vec.columns(vec.euler_xyz(*self.rotation))
        self.obb = OBB(self.position, axes, tuple(s / 2 for s in self.size))

    @classmethod
    def from_dict(cls, d):
        d = dict(d)
        cn = d.pop("class", d.pop("class_name", "Part"))
        return cls(name=d.pop("name", "Part"), size=d.pop("size"), position=d.pop("position"),
                   rotation=d.pop("rotation", (0, 0, 0)), can_collide=d.pop("can_collide", True),
                   class_name=cn)


class World:
    def __init__(self, parts=(), gravity=196.2):
        self.parts = [p if isinstance(p, Part) else Part.from_dict(p) for p in parts]
        self.gravity = gravity

    @classmethod
    def from_dicts(cls, parts, gravity=196.2):
        return cls(parts, gravity)

    def add(self, part):
        self.parts.append(part if isinstance(part, Part) else Part.from_dict(part))

    def raycast(self, origin, direction, max_t):
        """Nearest hit among CanCollide parts, or None. direction must be unit length."""
        end = (origin[0] + direction[0] * max_t, origin[1] + direction[1] * max_t,
               origin[2] + direction[2] * max_t)
        lo = tuple(min(origin[i], end[i]) for i in range(3))
        hi = tuple(max(origin[i], end[i]) for i in range(3))
        best = None
        for p in self.parts:
            if not p.can_collide:
                continue
            b = p.obb
            if b.lo[0] > hi[0] or b.hi[0] < lo[0] or b.lo[1] > hi[1] or b.hi[1] < lo[1] \
                    or b.lo[2] > hi[2] or b.hi[2] < lo[2]:
                continue   # AABB broadphase
            r = ray_obb(origin, direction, max_t, b)
            if r and (best is None or r[0] < best.t):
                t, n = r
                best = Hit(p, t, (origin[0] + direction[0] * t, origin[1] + direction[1] * t,
                                  origin[2] + direction[2] * t), n)
        return best
