"""Humanoid controller: config, floor sensor, state machine, climbing, collision push-out.

Per physics step the order is (the order is what makes wallhops emerge):
  1. rotation (autorotate), floor sensor + state/jump logic on the CURRENT (possibly penetrating) pose
  2. integrate velocity / gravity
  3. depenetrate character boxes against parts (SAT min-axis push-out, drop velocity into normal)
"""
import math
from dataclasses import dataclass, fields

from . import vec
from .geometry import OBB, aabb_overlap, point_in, sat

RUNNING, JUMPING, FREEFALL, LANDED, CLIMBING, DEAD = \
    "Running", "Jumping", "Freefall", "Landed", "Climbing", "Dead"

# Collision boxes relative to the root centre: (name, size, offset). Edit here.
# Legs/arms do not collide in Roblox. Root centre sits at floor + hip_height + 1.
RIG_BOXES = {
    "R15": [
        ("HumanoidRootPart", (2.0, 2.0, 1.0), (0.0, 0.0, 0.0)),
        ("LowerTorso", (2.0, 0.4, 1.0), (0.0, -0.8, 0.0)),
        ("UpperTorso", (2.0, 1.6, 1.0), (0.0, 0.4, 0.0)),
        ("Head", (1.2, 1.2, 1.2), (0.0, 1.8, 0.0)),
    ],
    "R6": [
        ("Torso", (2.0, 2.0, 1.0), (0.0, 0.0, 0.0)),
        ("Head", (1.2, 1.0, 1.0), (0.0, 1.5, 0.0)),
    ],
}

# Root part size (X, Y, Z) per rig; the floor sensor and hip support are derived from it.
ROOT_SIZE = (2.0, 2.0, 1.0)
R6_LEG_HEIGHT = 2.0   # UNKNOWN in binary, guess: binary reads max leg size Y (FINDINGS Q1 extraLen); stock R6 legs are 2 tall
FLOOR_K = 0.4         # 0x149e4f458: hx/hy/hz = 0.4 * root size
MIN_SIZE = 0.05       # 0x149e4de68: size clamp
RAY_T = (0.0, 1.0, -1.0, 2.0, -2.0)   # 0x149e579a0: pass-1 local-Z multipliers
CORNERS = ((-1, -1), (-1, 1), (1, -1), (1, 1))   # 0x149e57a00: pass-2 (x, z) multipliers
JUMP_SCALE = 1.06     # 0x14a6f1034
VEL_RATIO_LIMIT = 100.0   # 0x149e52fb0
ACCEL_HZ = 240.0     # accel law sub-step rate (the rate its gain/cap were fitted at)
MAX_SUBMOVE = 0.07   # studs; collision sub-move cap (one 240 Hz step of walking, 16/240 = 0.067)
RAY_INSET = 1e-4      # floor-ray origin exactly on a part's top counts as inside it; measured: walk_step_up_r6 (2.1 ok, 2.2 not)


@dataclass
class CharacterConfig:
    rig: str = "R15"
    position: tuple = (0.0, 3.0, 0.0)   # root centre
    yaw: float = 0.0
    gravity: float = 196.2
    walk_speed: float = 16.0
    use_jump_power: bool = False
    jump_height: float = 7.2
    jump_power: float = 50.0
    hip_height: float = 2.0
    max_slope_angle: float = 89.0
    ground_accel: float = 750.0         # studs/s^2 cap; measured: ground_accel_r6, walkspeed_r6 (was instant)
    air_accel: float = 143.0            # studs/s^2 cap; 0x1460c8350 / 0x14a73d764 constant; measured: air_control_r6
    accel_gain: float = 90.0            # 1/s, accel = clamp(gain*(v_target - v), cap); measured fit: ground_accel_r6
    jump_extra_v: float = 0.0           # studs/s added to take-off; binary says exact. Was fitted at 1.2 before the Jumping hold model (jump_entry_gravity), which now explains it
    contact_slack: float = 0.1          # total overlap tolerated before push-out; measured: headroom_r6, squeeze_gap_r6
    wall_pull_slide: float = 0.066       # accel (studs/s^2) along the wall per deg/s of autorotate pull while pressed; measured: Studio wall_45
    wall_friction: float = 0.3          # Coulomb mu (Plastic) on wall-tangent velocity; measured: wall_slide_r6, wall_fall_r6, Studio wall_*
    head_bonk_v: float = 24.0           # vy set (downwards) when a rising body hits a ceiling; measured: head_hit_r6
    head_jump_clearance: float = 1.0    # ceiling this close above the head blocks the jump; measured: head_hit_r6
    jump_cooldown: float = 0.0
    jump_entry_gravity: float = 0.5     # fraction of one step of gravity on the take-off step; measured: every 1-frame jump records vy = v0 - g*dt/2 (51.52)
    jump_hold_time: float = 0.045       # s Jumping holds vy at v0 (no gravity) when _jump_stays; measured: held_jump_wall / seam_wall_jump jumps 2+ (3 frames)
    # floor sensor / state machine (FINDINGS Q1, Q2)
    extra_floor_pct: float = 30.0       # 0x14e008cc0 (ExtraFloorRaycastDistanceHipHeightPercent)
    floor_m_grounded: float = 1.5       # 0x149e4f1f8, m when a floor was found last step
    floor_m_air: float = 1.1            # 0x149e4f468, m otherwise
    nofloor_freefall: float = 0.125     # 0x149e54228, NoFloorTimer -> Freefall
    nofloor_jump: float = 0.13          # 0x14a6f1ff0, NoFloorTimer limit for jumping
    floor_count_tol: float = 0.5        # UNKNOWN in binary, guess: floor counts only within this of rest height
    landed_time: float = 0.0            # UNKNOWN in binary, guess: Landed countdown start (state+0xc)
    hip_mode: str = "snap"              # "snap" | "spring"; UNKNOWN in binary, guess: real hip PD gains not decoded
    hip_spring_k: float = 3000.0        # UNKNOWN in binary, guess: critically damped spring stiffness (spring mode)
    # collision
    contact_resolution: float = 1.0     # fraction of penetration removed per pass
    contact_iterations: int = 4
    # rotation
    autorotate: bool = True
    turn_gain: float = 8.0              # 1/s, Freefall turn fn 0x1460c8860: angular speed = clamp(8*err, -8, 8) rad/s (air only)
    turn_max: float = 8.0               # rad/s, same function
    turn_gain_ground: float = 9.5       # 1/s, grounded: err *= exp(-gain*dt), no cap; measured: Studio turns.json (studio/fit_wall.py)
    wall_torque_gain: float = 32.4      # deg/s of yaw per stud/s of move pressed into the wall; measured: Studio wall_20/45/70 (studio/fit_wall.py)
    fallen_parts_destroy_height: float = -500.0
    # climbing -- ALL ESTIMATES
    climb_reach: float = 0.6
    climb_ray_bottom: float = -1.0      # relative to root centre
    climb_ray_top: float = 1.5
    climb_ray_step: float = 0.25
    climb_max_gap: float = 1.5          # max gap between rung runs (studs)
    climb_speed_factor: float = 0.7     # of walk_speed
    climb_stick_speed: float = 2.0
    climb_down_factor: float = 0.64     # of walk_speed when pressing back; measured: truss_r6 (10.24)
    climb_bounce_speed: float = 23.0    # measured: truss_r6 jump_off_velocity back
    climb_bounce_speed_back: float = 46.0   # GUESS: S-held bigger bounce, not in the data (old 2x ratio)
    climb_bounce_up: float = 27.4       # measured: truss_r6 jump_off_velocity up
    climb_bounce_lock: float = 0.2      # s with no horizontal air control after a bounce
    climb_reenter_delay: float = 0.35   # s before re-grabbing after a bounce
    # landing (owner rule): an airborne body lands on a part only if its top is at least 0.2 below the top of the
    # legs, i.e. at most this far above the feet (R6/R15: leg top = feet + 2, so 1.8). Grounded step-up is separate.
    air_land_height: float = 1.8
    # ledge grab = Climbing a suspended platform instead of a truss (owner rules, see README "Ledge grabbing")
    ledge_grab: bool = True
    ledge_reach: float = 0.35           # studs past the torso front the wall probe reaches
    ledge_face_dot: float = 0.7         # facing: look . wall normal < -this (side-on / shift-lock sideways never grabs)
    ledge_push_min: float = 0.3         # move . look must exceed this (pushing into the wall)
    ledge_thin_max: float = 2.5         # owner rule: only a suspended part UNDER this thickness can be climbed (a block never)
    ledge_clear: float = 1.25           # root ends this far above the ledge top before going over (>= 3 - air_land_height)
    ledge_over_speed: float = 16.0      # studs/s over the lip (Studio: the body keeps ~15.4 forward speed at the max height)
    ledge_regrab_delay: float = 0.2     # s after letting go before another grab

    @classmethod
    def from_dict(cls, d=None, base=None):
        cfg = base if base is not None else cls()
        names = {f.name for f in fields(cls)}
        for k, v in (d or {}).items():
            if k not in names:
                raise ValueError(f"unknown character config key {k!r}; valid: {sorted(names)}")
            setattr(cfg, k, v)
        cfg.position = tuple(float(x) for x in cfg.position)
        if cfg.rig not in RIG_BOXES:
            raise ValueError(f"rig must be one of {sorted(RIG_BOXES)}, got {cfg.rig!r}")
        if cfg.hip_mode not in ("snap", "spring"):
            raise ValueError("hip_mode must be 'snap' or 'spring'")
        return cfg

    @property
    def jump_v0(self):
        # FUN_145cde850 / FUN_1460c9c70: the /1.06 on the JumpHeight path and the *1.06 target cancel
        if self.use_jump_power:
            return self.jump_power * JUMP_SCALE
        return math.sqrt(2 * self.gravity * self.jump_height)


class Character:
    def __init__(self, world, config=None):
        if not isinstance(config, CharacterConfig):
            config = CharacterConfig.from_dict(config)
        self.world, self.cfg = world, config
        self.pos = list(config.position)
        self.vel = [0.0, 0.0, 0.0]
        self.yaw = config.yaw
        self.state = FREEFALL
        self.grounded = False
        self.floor_part = None
        self.floor_y = None
        self.events = []        # (t, old, new)
        self.listeners = []
        self.last_left_ground = None   # diagnostic: time the floor was last lost
        self.no_floor_timer = 0.0      # state+0x10, survives state changes
        self.landed_countdown = 0.0    # state+0xc
        self.floor_normal = (0.0, 1.0, 0.0)       # previous floor result normal (sensor ny); (0,1,0) when no hit
        self.last_floor_normal = (0.0, 1.0, 0.0)  # last normal seen while a floor part existed (jump check)
        self.had_floor = False
        self._jump_ready = 0.0
        self._jump_prev = False     # jump input of the previous step
        self._hold_until = -1.0     # Jumping holds vy at v0 while t < this
        self._climb_block_until = -1.0
        self._wall_n = None   # horizontal contact normal from last step's push-out
        self._bounce_lock_until = -1.0
        self._ledge = None      # active mantle: dict(part, top, n, t0, phase)
        self._ledge_block_until = -1.0
        self._supported_by = None   # part that pushed the body UP in the last depenetration (torso resting on it)
        self.debug_ledge = None     # last ledge probe result (read-only)
        self._pull_dps = 0.0   # deg/s of the last autorotate step (while pressed on a wall it also loads the contact)
        # debug capture of the last sensor results (read-only; never feeds back into physics)
        self.debug_floor = []   # [(origin, end, hit_point|None, part_name|None, walkable)]
        self.debug_floor_info = []   # parallel to debug_floor: (pass 1|2, t or (cx, cz), is_floor_part)
        self.debug_climb = []   # [(origin, end, hit_point|None, part_name|None)]

    # -- public read-only views
    @property
    def position(self): return tuple(self.pos)
    @property
    def velocity(self): return tuple(self.vel)

    def on_state(self, cb):
        self.listeners.append(cb)

    def _set_state(self, new, t, force=False):
        if new == self.state and not force:
            return
        ev = (t, self.state, new)
        self.state = new
        self.events.append(ev)
        for cb in self.listeners:
            cb(*ev)

    # -- floor sensor (FUN_140b18260, extraLen FUN_145ce0240)
    def _hip(self):
        """HipHeight used by the sensor/support; R6 root sits at floor + leg height instead (HipHeight = 0)."""
        return 0.0 if self.cfg.rig == "R6" else self.cfg.hip_height

    def _rest_offset(self):
        """Root centre above floor point: 0.5*sY + HipHeight (R6: + leg height) (FUN_145d14f40)."""
        sy = max(ROOT_SIZE[1], MIN_SIZE)
        return 0.5 * sy + (R6_LEG_HEIGHT if self.cfg.rig == "R6" else self.cfg.hip_height)

    def _floor_sensor(self):
        """Returns (floor_part|None, floor_point|None, floor_normal). Updates floor_normal / had_floor."""
        c = self.cfg
        sx, sy, sz = (max(v, MIN_SIZE) for v in ROOT_SIZE)
        hx, hy, hz = FLOOR_K * sx, FLOOR_K * sy, FLOOR_K * sz
        ny = self.floor_normal[1]
        # extraLen (FUN_145ce0240)
        m = c.floor_m_grounded if self.had_floor else c.floor_m_air
        ratio = abs(self.vel[1]) / (0.5 * sy)
        if ratio > VEL_RATIO_LIMIT:
            m += ratio / VEL_RATIO_LIMIT
        hip = self._hip()
        if c.rig == "R6":
            extra = 0.1 * sy + m * R6_LEG_HEIGHT + m * hip
        else:
            extra = 0.75 * sy + m * hip
        length = c.extra_floor_pct * 0.01 * hip + abs((1.0 - ny) * hy) + extra
        a = math.radians(self.yaw)
        cs, sn = math.cos(a), math.sin(a)
        x, y, z = self.pos
        dbg = self.debug_floor = []
        info = self.debug_floor_info = []
        sp, sn_ = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        count = 0
        floor = None

        def cast(lx, lz, tag, can_be_floor):
            nonlocal count, floor
            o = (x + lx * cs + lz * sn, y - hy * ny - RAY_INSET, z - lx * sn + lz * cs)
            h = self.world.raycast(o, (0.0, -1.0, 0.0), length)   # starting inside a part ignores it (unverified in binary)
            is_floor = False
            if h:
                for i in range(3):
                    sp[i] += h.point[i]
                    sn_[i] += h.normal[i]
                count += 1
                if floor is None and can_be_floor:
                    floor, is_floor = h, True
            dbg.append((o, (o[0], o[1] - length, o[2]), h.point if h else None, h.part.name if h else None,
                        bool(h and h.normal[1] >= min_ny)))
            info.append((tag[0], tag[1], is_floor))

        min_ny = math.cos(math.radians(c.max_slope_angle)) - 1e-9
        for t in RAY_T:   # pass 1: only |t| < 2 (0x149e3da00 / 0x149e579fc) can supply the floor part
            cast(0.0, hz * t, (1, t), abs(t) < 2.0)
        if floor is None:   # pass 2: corners; sums are not reset (0x140b17e30)
            for cx, cz in CORNERS:
                cast(hx * cx, hz * cz, (2, (cx, cz)), True)
        if count:
            pt = tuple(v / count for v in sp)
            l2 = sum(v * v for v in sn_)
            nrm = tuple(v / math.sqrt(l2) for v in sn_) if l2 >= 1e-6 else (0.0, 1.0, 0.0)
        else:
            pt, nrm = None, (0.0, 1.0, 0.0)
        self.floor_normal = nrm
        self.had_floor = floor is not None
        if floor is not None:
            self.last_floor_normal = nrm
            return floor.part, pt, nrm
        return None, pt, nrm

    # -- climbing
    def _climbable(self, fwd):
        c = self.cfg
        n = int(round((c.climb_ray_top - c.climb_ray_bottom) / c.climb_ray_step)) + 1
        d = 0.5 - c.contact_slack   # torso half-depth minus slack: the body may sit slack deep, an origin inside the part hits nothing
        ox, oz = self.pos[0] + fwd[0] * d, self.pos[2] + fwd[2] * d
        idx, truss = [], False
        dbg = self.debug_climb = []
        for i in range(n):
            o = (ox, self.pos[1] + c.climb_ray_bottom + i * c.climb_ray_step, oz)
            h = self.world.raycast(o, fwd, c.climb_reach)
            dbg.append((o, (o[0] + fwd[0] * c.climb_reach, o[1], o[2] + fwd[2] * c.climb_reach),
                        h.point if h else None, h.part.name if h else None))
            if h:
                idx.append(i)
                truss = truss or h.part.class_name == "TrussPart"
        if not idx:
            return False
        if truss:
            return True
        # ladder: >=2 separate runs of hits with small gaps between them
        gaps = [(b - a) * c.climb_ray_step for a, b in zip(idx, idx[1:]) if b - a > 1]
        return bool(gaps) and all(g <= c.climb_max_gap for g in gaps)

    # -- collision
    def _boxes(self):
        a = math.radians(self.yaw)
        cs, sn = math.cos(a), math.sin(a)
        axes = ((cs, 0.0, -sn), (0.0, 1.0, 0.0), (sn, 0.0, cs))
        out = []
        for _, size, off in RIG_BOXES[self.cfg.rig]:
            wx = off[0] * cs + off[2] * sn
            wz = -off[0] * sn + off[2] * cs
            out.append(OBB((self.pos[0] + wx, self.pos[1] + off[1], self.pos[2] + wz), axes,
                           tuple(s / 2 for s in size)))
        return out

    def _turn_toward(self, err_deg, dt):
        """Autorotate toward a heading. Grounded: the error decays exponentially (no cap), measured in Studio
        (turns.json). Airborne: binary Freefall turn, yaw rate = clamp(gain*err, +-turn_max). On an exact 180 tie
        the real character turned toward positive yaw."""
        c = self.cfg
        if err_deg <= -180.0 + 1e-6:
            err_deg = 180.0
        err = math.radians(err_deg)
        self._pull_dps = abs(err_deg) * (1.0 - math.exp(-c.turn_gain_ground * dt)) / dt if self.grounded else 0.0
        if self.grounded:
            step = err * (1.0 - math.exp(-c.turn_gain_ground * dt))
        else:
            step = max(-c.turn_max, min(c.turn_max, c.turn_gain * err)) * dt
            if abs(step) > abs(err):
                step = err
        self.yaw = vec.wrap180(self.yaw + math.degrees(step))

    def _wall_torque(self, move, dt):
        """Yaw turn from the wall pressing on the body (Studio wall_20/45/70). The body turns its FRONT face to
        the wall (not the nearest face) at a rate proportional to how hard the move input presses into the wall,
        and autorotate's pull toward the move heading balances it: shallow angles only turn part way (wall_20
        settles at -40), steep ones go flush (wall_45, wall_70). Phenomenological, 1 parameter (wall_torque_gain)."""
        c = self.cfg
        n = self._wall_n
        push = max(0.0, -(move[0] * n[0] + move[1] * n[2])) * c.walk_speed   # stud/s of move target into the wall
        if push <= 0.0 or c.wall_torque_gain <= 0.0:
            return
        phi = vec.wrap180(self.yaw - vec.heading_yaw(-n[0], -n[2]))   # front-face angle away from flush
        step = min(abs(phi), c.wall_torque_gain * push * dt)          # never past flush
        self.yaw = vec.wrap180(self.yaw - math.copysign(step, phi))

    def _ceiling_close(self):
        """Ceiling within head_jump_clearance above the highest box top (head_hit_r6)."""
        a = math.radians(self.yaw)
        cs, sn = math.cos(a), math.sin(a)
        _, size, off = max(RIG_BOXES[self.cfg.rig], key=lambda b: b[2][1] + b[1][1] / 2)
        top = self.pos[1] + off[1] + size[1] / 2 - 0.2   # start inside the head so a 0.1 overlap still reads
        for lx in (0.0, size[0] * 0.4, -size[0] * 0.4):
            if self.world.raycast((self.pos[0] + lx * cs, top, self.pos[2] - lx * sn), (0.0, 1.0, 0.0),
                                  0.2 + self.cfg.head_jump_clearance + 1e-6):
                return True
        return False

    def _face_ok(self, box, part):
        """sat() axis filter: reject a push-out face that is flush against another part (a seam between
        stacked parts is not an edge to catch on; Roblox's contacts don't snag there)."""
        others = [q for q in self.world.parts if q is not part and q.can_collide]

        def ok(n, depth):
            if n[1] > 0.7 and self.state in (FREEFALL, JUMPING):
                # owner rule (no corner climbing in the air; the grounded 2.1 step-up still uses this push): the contact solver only pushes the body UP onto a part when the
                # root is over that part's top face; a torso clipping a top corner is pushed out sideways instead
                # (ledges are climbed by the ledge grab, landings need air_land_height)
                b = part.obb
                rel = [self.pos[i] - b.c[i] for i in range(3)]
                for j in range(3):
                    if abs(sum(b.ax[j][i] * n[i] for i in range(3))) < 0.9 and \
                            abs(sum(rel[i] * b.ax[j][i] for i in range(3))) > b.h[j]:
                        return False
            lo = [max(box.lo[i], part.obb.lo[i]) for i in range(3)]
            hi = [min(box.hi[i], part.obb.hi[i]) for i in range(3)]
            m = [(lo[i] + hi[i]) / 2 for i in range(3)]   # middle of the overlap region
            b = part.obb
            face = sum(b.c[i] * n[i] for i in range(3)) + sum(b.h[j] * abs(sum(b.ax[j][i] * n[i] for i in range(3)))
                                                             for j in range(3))
            k = face - sum(m[i] * n[i] for i in range(3)) + 0.01   # just past the face
            p = tuple(m[i] + n[i] * k for i in range(3))
            return not any(point_in(p, q.obb) for q in others)
        return ok

    def _depenetrate(self):
        c = self.cfg
        for _ in range(max(1, c.contact_iterations)):
            hits = [(i, part, sat(box, part.obb, self._face_ok(box, part))) for part in self.world.parts if part.can_collide
                    for i, box in enumerate(self._boxes()) if aabb_overlap(box, part.obb)]
            hits = [h for h in hits if h[2]]
            # slack is a budget on each box's TOTAL overlap (the two walls of a 0.9 slot share it)
            total = {}
            for i, _, r in hits:
                total[i] = total.get(i, 0.0) + r[0]
            moved = False
            for i, part, _ in hits:
                f = max(0.0, 1.0 - c.contact_slack / total[i])
                box = self._boxes()[i]
                r = sat(box, part.obb, self._face_ok(box, part))   # re-test: earlier pushes change the overlap
                if r is None:
                    continue
                depth, n = r
                if n[1] < -0.7 and self.vel[1] > 0:   # head bonk: flips at once, even inside the slack
                    self.vel[1] = -c.head_bonk_v
                if abs(n[1]) < 0.3:
                    self._wall_n = n
                elif n[1] > 0.7:
                    self._supported_by = part
                k = depth * f * c.contact_resolution
                if k <= 0:
                    continue
                for j in range(3):
                    self.pos[j] += n[j] * k
                vn = sum(self.vel[j] * n[j] for j in range(3))
                if vn < 0:
                    for j in range(3):
                        self.vel[j] -= vn * n[j]
                    if abs(n[1]) < 0.3:   # wall: Coulomb friction on the tangential velocity
                        vt = [self.vel[j] for j in range(3)]
                        tl = math.sqrt(sum(v * v for v in vt))
                        if tl > 1e-12:
                            s = max(0.0, tl - c.wall_friction * -vn) / tl
                            self.vel = [v * s for v in vt]
                moved = True
            if not moved:
                break

    def _fall(self, dt, gscale=1.0):
        g = self.cfg.gravity * gscale
        self.pos[1] += self.vel[1] * dt - 0.5 * g * dt * dt   # exact ballistic step
        self.vel[1] -= g * dt
        self.pos[0] += self.vel[0] * dt
        self.pos[2] += self.vel[2] * dt

    def _jump_stays(self, held, wall):
        """Take-off exit condition: True keeps the state in Jumping with vy held at v0 for jump_hold_time (no gravity).
        Empirical (studio/score_jump_exit.py): only 'jump input already held on the previous step AND pressed on a wall'
        fits all recordings (held_jump_wall / seam_wall_jump jumps 2+: 3 Jumping frames, vs 1 everywhere else)."""
        return held and wall

    # -- the step
    def step(self, dt, t, move, jump, shift_lock):
        c = self.cfg
        if self.state == DEAD:
            return
        if self.pos[1] < c.fallen_parts_destroy_height:
            self.vel = [0.0, 0.0, 0.0]
            self._set_state(DEAD, t)
            return
        mx, mz = move
        held_prev, self._jump_prev = self._jump_prev, jump
        moving = mx * mx + mz * mz > 1e-12
        self.no_floor_timer += dt        # state+0x10 (FUN_145d16430)
        self.landed_countdown -= dt      # state+0xc

        # (1a) autorotate, per substep
        if c.autorotate and not shift_lock and moving and self.state != CLIMBING:
            # binary's Freefall turns toward velocity; move direction used here (GUESS)
            self._turn_toward(vec.wrap180(vec.heading_yaw(mx, mz) - self.yaw), dt)
        fwd = vec.yaw_forward(self.yaw)

        # (1a') ledge grab in progress (Climbing a suspended platform): it owns the whole step
        if self.state == CLIMBING and self._ledge is not None:
            self._ledge_step(dt, t, move, jump, fwd)
            return

        # (1b) climbing
        if self.state != DEAD and t >= self._climb_block_until:
            climbable = self._climbable(fwd)
            if self.state == CLIMBING and not climbable:
                self._set_state(FREEFALL, t)
            elif self.state != CLIMBING and climbable and mx * fwd[0] + mz * fwd[2] > 0.3:
                self._set_state(CLIMBING, t)
                self.vel = [0.0, 0.0, 0.0]
                self.grounded = False
                self.floor_part = None
        elif self.state == CLIMBING:
            self._set_state(FREEFALL, t)
        if self.state == CLIMBING:
            self._climb_step(dt, t, move, jump, fwd)
            return

        # (1b') ledge grab: facing and pushing into a suspended part under 2.5 thick -> Climbing it (like a truss)
        if c.ledge_grab and t >= self._ledge_block_until and t >= self._climb_block_until:
            g = self._ledge_probe(fwd, move)
            if g is not None:
                g["phase"] = "up"
                self._ledge = g
                self._set_state(CLIMBING, t)
                self.vel = [0.0, 0.0, 0.0]
                self._ledge_step(dt, t, move, jump, fwd)
                return

        # (1c) floor sensor + state machine (FUN_145d13f00: one transition per step)
        part, pt, nrm = self._floor_sensor()
        # GUESS: the binary must gate "floor present" further (literal rays land ~2 studs early and make held-jump
        # bunny-hops climb, which Roblox doesn't do); the real condition was not found. Count it only near rest height.
        if part is not None and self.pos[1] - (pt[1] + self._rest_offset()) > c.floor_count_tol:
            part = None
        # owner rule (land 0.2 under the top of the leg): airborne, a part whose top is higher than air_land_height above
        # the feet is not landed on, unless the body already rests on it (pushed up onto it by the contact solver)
        if (part is not None and self.state in (FREEFALL, JUMPING)
                and pt[1] > self.pos[1] - self._rest_offset() + c.air_land_height + 1e-6
                and self._supported_by is not part):
            part = None
        floor = part is not None
        if floor:
            self.no_floor_timer = 0.0    # INFERRED reset (0x145d129ea, not verified)
        st = self.state
        jumped = False
        if st == RUNNING:
            # event 2 (FUN_145d131d0): timer <= 0.13, normal.y > cos(MaxSlope), Jump held, v > 0
            if (jump and t >= self._jump_ready and self.no_floor_timer <= c.nofloor_jump
                    and self.last_floor_normal[1] > math.cos(math.radians(c.max_slope_angle))
                    and c.jump_v0 > 0 and not self._ceiling_close()):
                jumped = True
                self._set_state(JUMPING, t, force=True)
                self._jump_ready = t + c.jump_cooldown
                self._hold_until = (t + c.jump_hold_time
                                    if self._jump_stays(held_prev, self._wall_n is not None) else -1.0)
            elif self.no_floor_timer > c.nofloor_freefall:      # event 12
                self._set_state(FREEFALL, t)
        elif st == LANDED:
            if self.no_floor_timer > c.nofloor_freefall:        # event 12
                self._set_state(FREEFALL, t)
            elif self.landed_countdown <= 0:                    # event 15
                self._set_state(RUNNING, t)
        elif st == JUMPING:
            if t < self._hold_until:        # held: vy stays pinned at the jump target, gravity does not act
                self.vel[1] = max(self.vel[1], c.jump_v0 + c.jump_extra_v)
            else:
                self._set_state(FREEFALL, t)    # events 11/12/14: jump-done flag is set the step after the impulse
        elif st == FREEFALL:
            if floor and self.vel[1] <= 0:  # event 13 (floor parts are static: relative vy = vy)
                self._set_state(LANDED, t)
                self.landed_countdown = c.landed_time
        if jumped:
            self.vel[1] = max(self.vel[1], c.jump_v0 + c.jump_extra_v)   # impulse up to the target (FUN_1460c9c70)
        hold = self.state == JUMPING and t < self._hold_until   # no gravity while held
        gscale = 0.0 if hold else (c.jump_entry_gravity if jumped else 1.0)
        jumped = jumped or hold

        if floor:
            self.floor_part, self.floor_y = part, pt[1]
        else:
            self.floor_part, self.floor_y = None, None
            if self.grounded:
                self.last_left_ground = t
        grounded = floor

        # (2) integrate
        # Sensor/state logic ran once for this step. Motion + contact run in internal sub-steps of at most
        # 1/ACCEL_HZ s: the accel law (cap + gain) and the contact response (slack, friction, bonk) were fitted
        # at that rate and are not stable with one big step (gain*dt > 1 overshoots; SAT picks the wrong axis when
        # travel exceeds the overlap). Each sub-step's travel is further split into pieces of <= MAX_SUBMOVE.
        accel = c.ground_accel if grounded and not jumped else c.air_accel   # a jump step leaves the ground
        free = t >= self._bounce_lock_until
        tx, tz = mx * c.walk_speed, mz * c.walk_speed
        ns = max(1, math.ceil(dt * ACCEL_HZ - 1e-9))
        h = dt / ns
        wall_prev, self._wall_n = self._wall_n, None
        self._supported_by = None
        assist = None
        if wall_prev is not None and c.wall_pull_slide and self._pull_dps > 0.0:
            # reaction of autorotate's pull on the wall contact: an extra push along the wall, in the drive direction
            d = tx * wall_prev[0] + tz * wall_prev[2]
            ax, az = tx - d * wall_prev[0], tz - d * wall_prev[2]
            al = math.hypot(ax, az)
            if al > 1e-9:
                assist = (ax / al * c.wall_pull_slide * self._pull_dps, az / al * c.wall_pull_slide * self._pull_dps)
        for _ in range(ns):
            if assist is not None and free:
                self.vel[0] += assist[0] * h
                self.vel[2] += assist[1] * h
            if free:
                dvx, dvz = tx - self.vel[0], tz - self.vel[2]
                dl = math.hypot(dvx, dvz) * c.accel_gain   # one capped vector, not per axis
                dvl = dl / c.accel_gain
                lim = min(min(accel, dl) * h, dvl)   # never move past the target velocity
                if dl > 1e-9:
                    self.vel[0] += dvx / dvl * lim
                    self.vel[2] += dvz / dvl * lim
            p0 = tuple(self.pos)
            self._fall(h, gscale)   # gravity applies (also in the Running coyote window) except while Jumping holds
            disp = [self.pos[i] - p0[i] for i in range(3)]
            n = max(1, math.ceil(max(abs(v) for v in disp) / MAX_SUBMOVE - 1e-9))
            self.pos[:] = p0
            for i in range(n):
                for j in range(3):
                    self.pos[j] += disp[j] / n
                if i == n - 1 and floor and not jumped:
                    self._hip_support(pt[1], h)
                v0 = tuple(self.vel)
                self._depenetrate()
                if i < n - 1:   # a contact response (bonk, wall) changes the velocity for the rest of the sub-step
                    rem = h * (n - 1 - i) / n
                    for j in range(3):
                        disp[j] += (self.vel[j] - v0[j]) * rem * n / (n - 1 - i)
        self.grounded = grounded

        # (3) wall torque on the body, balanced against autorotate's pull toward the move heading
        if self._wall_n is not None and not shift_lock and self.state != CLIMBING:
            self._wall_torque(move, dt)

    def _hip_support(self, floor_y, dt):
        """Hip support only pushes UP. Real PD gains are UNKNOWN in binary (MaxAltitudePDHipHeightPercent
        not decoded), guess: instant snap (or critically damped spring)."""
        c = self.cfg
        rest = floor_y + self._rest_offset()
        if self.pos[1] < rest:
            if c.hip_mode == "snap":
                self.pos[1] = rest
                self.vel[1] = max(self.vel[1], 0.0)
            else:
                kk = c.hip_spring_k
                acc = -kk * (self.pos[1] - rest) - 2.0 * math.sqrt(kk) * self.vel[1]
                self.vel[1] += acc * dt
                self.pos[1] += self.vel[1] * dt
        elif self.vel[1] <= 0 and self.pos[1] - rest <= 0.05 and self.state in (RUNNING, LANDED):
            # 0.05: UNKNOWN in binary, guess: hold band when standing
            self.pos[1] = rest
            self.vel[1] = 0.0

    # -- ledge grab = Climbing a suspended platform under 2.5 thick (owner rules; no sideways climbing)
    def _body_span(self):
        """(lowest, highest) y of the colliding boxes relative to the root (R6: -1 torso bottom, +2 head top)."""
        bx = RIG_BOXES[self.cfg.rig]
        return min(o[1] - s[1] / 2 for _, s, o in bx), max(o[1] + s[1] / 2 for _, s, o in bx)

    def _blocked_at(self, pos):
        """True if the body at `pos` would overlap any collidable part deeper than the contact slack."""
        old = self.pos
        self.pos = list(pos)
        try:
            for box in self._boxes():
                for part in self.world.parts:
                    if part.can_collide and aabb_overlap(box, part.obb):
                        r = sat(box, part.obb)
                        if r is not None and r[0] > self.cfg.contact_slack:
                            return True
            return False
        finally:
            self.pos = old

    def _ledge_probe(self, fwd, move):
        """Look for a grabbable ledge in front of the body. Returns dict(part, top, n, thin) or None.

        1. Forward rays from the root's vertical line at 0.25 steps over the colliding body (torso bottom to head
           top), length = torso half depth + ledge_reach. Every hit on a wall face (|n.y| < 0.3) that the body
           FACES (look . n < -ledge_face_dot) is a candidate, one per part, nearest then lowest first.
        2. A down ray just behind that face, starting above anything reachable, finds the ledge top. A ray that
           starts inside a part ignores it, so a wall taller than the probe start gives no top (not a ledge).
        3. Owner rule (a ledge grab is climbing a platform instead of a truss): only a suspended part (nothing
           directly under it) under ledge_thin_max (2.5) thick can be climbed, in any state (running or jumping into
           it), at any height the body touches. Blocks above 2.5 (a 10-stud wall) are never climbed: they are only
           reached by landing on top.
           The top must be above the torso bottom (lower tops are a normal landing / walk-on).
        4. The body must fit at the lift end pose and over the lip (no ceiling in the way)."""
        c = self.cfg
        push = move[0] * fwd[0] + move[1] * fwd[2]
        dbg = self.debug_climb
        if push < c.ledge_push_min or self.state not in (FREEFALL, JUMPING, RUNNING, LANDED):
            return None
        x, y, z = self.pos
        lo, hi = self._body_span()
        half_d = max(s[2] / 2 for _, s, _o in RIG_BOXES[c.rig])
        reach = half_d + c.ledge_reach
        walls = []
        k = 0
        while True:
            h = y + lo + 0.05 + 0.25 * k
            if h > y + hi + 0.3 + 1e-9:   # a little above the head: catch a slab before the head bonks under it
                break
            k += 1
            o = (x, h, z)
            r = self.world.raycast(o, fwd, reach)
            dbg.append((o, (x + fwd[0] * reach, h, z + fwd[2] * reach), r.point if r else None, r.part.name if r else None))
            if r and abs(r.normal[1]) < 0.3 and r.normal[0] * fwd[0] + r.normal[2] * fwd[2] < -c.ledge_face_dot:
                walls.append(r)
        seen = set()
        for wall in sorted(walls, key=lambda r: (round(r.t, 3), r.point[1])):   # nearest face first, lowest first
            if id(wall.part) in seen:
                continue
            seen.add(id(wall.part))
            g = self._ledge_candidate(wall, fwd, half_d)
            if g is not None:
                return g
        return None

    def _ledge_candidate(self, wall, fwd, half_d):
        c = self.cfg
        x, y, z = self.pos
        lo, hi = self._body_span()
        dbg = self.debug_climb
        n = wall.normal
        nl = math.hypot(n[0], n[2])
        n = (n[0] / nl, 0.0, n[2] / nl)
        px, pz = wall.point[0] - n[0] * 0.25, wall.point[2] - n[2] * 0.25
        start = y + hi + c.ledge_thin_max + 0.1
        o = (px, start, pz)
        top_hit = self.world.raycast(o, (0.0, -1.0, 0.0), start - (y + lo))
        dbg.append((o, (px, y + lo, pz), top_hit.point if top_hit else None, top_hit.part.name if top_hit else None))
        if top_hit is None or top_hit.normal[1] < 0.7:
            return None
        top, q = top_hit.point[1], top_hit.part
        if top < wall.point[1] - 1e-6 or top <= y + lo:
            return None
        below = (px, q.obb.lo[1] - 0.05, pz)
        # owner rule: only a suspended part under 2.5 studs thick can be climbed. "Thick" is the solid column under the
        # top: a thin slab sitting on a wall or on the floor is part of that wall/step, so it does not count.
        thin = (q.obb.hi[1] - q.obb.lo[1] < c.ledge_thin_max - 1e-9
                and not any(p is not q and p.can_collide and point_in(below, p.obb) for p in self.world.parts))
        if not thin or top > y + hi + c.ledge_thin_max:
            return None
        end_y = top + c.ledge_clear
        over = wall.t + half_d + 0.6   # torso fully past the face
        if self._blocked_at((x, max(y, end_y), z)) or \
                self._blocked_at((x - n[0] * over, end_y, z - n[2] * over)):
            return None
        self.debug_ledge = {"part": q.name, "top": top, "normal": n, "thin": thin, "edge": wall.point}
        return {"part": q, "top": top, "n": n, "thin": thin}

    def _ledge_release(self, t):
        self._ledge = None
        self._ledge_block_until = t + self.cfg.ledge_regrab_delay
        self._set_state(FREEFALL, t)

    def _ledge_step(self, dt, t, move, jump, fwd):
        """Climbing a suspended platform, the same as a truss climb: (up) pushing into it climbs at
        climb_speed_factor * walk_speed (11.2), no push holds still, pulling back lets go (Freefall), jump bounces off
        like a truss (climb_bounce_*). Once the root is ledge_clear above the top, (over) the body moves over the lip
        at ledge_over_speed until the floor sensor sees the top, then Landed on it."""
        c, L = self.cfg, self._ledge
        self.grounded, self.floor_part, self.floor_y = False, None, None
        n = L["n"]
        into = (-n[0], -n[2])
        push = move[0] * into[0] + move[1] * into[1]
        if L["phase"] == "up":
            if jump and t >= self._jump_ready:   # bounce off, exactly like a truss
                self._ledge = None
                self._ledge_block_until = t + c.climb_reenter_delay
                self._climb_step(dt, t, move, jump, fwd)
                return
            if push < -0.1:
                self._ledge_release(t)
                return
            target = L["top"] + c.ledge_clear
            vy = c.walk_speed * c.climb_speed_factor if push > 0.1 else 0.0
            left = 0.0
            if vy > 0 and target - self.pos[1] <= vy * dt:
                left = dt - max(0.0, target - self.pos[1]) / vy
                self.pos[1] = max(self.pos[1], target)
                L["phase"] = "over"
            else:
                self.pos[1] += vy * dt
            self.vel = [into[0] * c.climb_stick_speed, vy, into[1] * c.climb_stick_speed]
            self._depenetrate()
            if L["phase"] != "over":
                return
        else:
            left = dt
        sp = c.ledge_over_speed
        self.vel = [into[0] * sp, 0.0, into[1] * sp]
        dist = sp * left
        m = max(1, math.ceil(dist / MAX_SUBMOVE - 1e-9))
        for _ in range(m):
            self.pos[0] += into[0] * dist / m
            self.pos[2] += into[1] * dist / m
            self._depenetrate()
        self.vel[1] = 0.0
        part, pt, _ = self._floor_sensor()
        if part is not None and abs(pt[1] - L["top"]) <= 0.3:
            self.pos[1] = pt[1] + self._rest_offset()
            self.no_floor_timer = 0.0
            self.grounded, self.floor_part, self.floor_y = True, part, pt[1]
            self._ledge = None
            self._ledge_block_until = t + c.ledge_regrab_delay
            self._set_state(LANDED, t)
            self.landed_countdown = c.landed_time

    def _climb_step(self, dt, t, move, jump, fwd):
        # ESTIMATES throughout: climb speed/stick/bounce numbers are not measured.
        c = self.cfg
        mx, mz = move
        push = mx * fwd[0] + mz * fwd[2]
        self.grounded = False
        if jump and t >= self._jump_ready:
            sp = c.climb_bounce_speed_back if push < -0.3 else c.climb_bounce_speed
            self.vel = [-fwd[0] * sp, c.climb_bounce_up, -fwd[2] * sp]
            self._set_state(JUMPING, t, force=True)
            self._jump_ready = t + c.jump_cooldown
            self._climb_block_until = t + c.climb_reenter_delay
            self._bounce_lock_until = t + c.climb_bounce_lock
            self._fall(dt)
            self._depenetrate()
            return
        vy = c.walk_speed * (c.climb_speed_factor if push > 0.1 else -c.climb_down_factor if push < -0.1 else 0.0)
        if vy < 0:
            part, pt, _ = self._floor_sensor()
            if part is not None:
                self.no_floor_timer = 0.0
                self.pos[1] = pt[1] + self._rest_offset()
                self.vel = [0.0, 0.0, 0.0]
                self.grounded, self.floor_part, self.floor_y = True, part, pt[1]
                self._set_state(LANDED, t)
                self.landed_countdown = c.landed_time
                self._climb_block_until = t + c.climb_reenter_delay
                return
        self.vel = [fwd[0] * c.climb_stick_speed, vy, fwd[2] * c.climb_stick_speed]
        self.pos[0] += self.vel[0] * dt
        self.pos[1] += self.vel[1] * dt
        self.pos[2] += self.vel[2] * dt
        self._depenetrate()
