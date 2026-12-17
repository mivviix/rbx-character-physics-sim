"""Privileged search expert + scripted baseline pursuit. Sim-only (not part of the contract)."""
import math
import contract as C
from contract import X, Y, Z, LEAP, AIR, SIDE

LOOKAHEAD = 2.0
HORIZON = 35             # ticks (0.7 s)
REPLAN = 4               # ticks
JUMP_TICKS = (0, 3, 6, 10, -1)   # +300 ms dropped: 0.7 s horizon   # press now, +60, +120, +200, +300 ms, never
JUMP_HOLD = 2            # ticks Space is held
FALL_PEN = -100.0


def cum_lengths(path):
    c = [0.0]
    for a, b in zip(path[:-1], path[1:]):
        c.append(c[-1] + math.hypot(b[X] - a[X], b[Z] - a[Z]))
    return c


def path_s(path, cum, i, p):
    """arclength progress coordinate of feet p with `next` = i."""
    n = len(path)
    if i >= n:
        return cum[-1] + 1.0
    if i == 0:
        return -math.hypot(p[0] - path[0][X], p[2] - path[0][Z])
    q, w = path[i - 1], path[i]
    ux, uz = w[X] - q[X], w[Z] - q[Z]
    L = math.hypot(ux, uz)
    if L < 1e-6:
        return cum[i - 1]
    return cum[i - 1] + min(L, max(0.0, ((p[0] - q[X]) * ux + (p[2] - q[Z]) * uz) / L))


def pursuit_heading(path, i, p, look=LOOKAHEAD):
    """rbxchar yaw (rad) toward the point `look` studs ahead along the path polyline from p's projection. Works from any feet estimate."""
    n = len(path)
    if i >= n:
        i = n - 1
    w = path[i]
    if i == 0:
        ax, az = w[X], w[Z]
    else:
        q = path[i - 1]
        ux, uz = w[X] - q[X], w[Z] - q[Z]
        L = math.hypot(ux, uz)
        if L < 1e-6:
            ax, az = w[X], w[Z]
        else:
            ux, uz = ux / L, uz / L
            s = (p[0] - q[X]) * ux + (p[2] - q[Z]) * uz
            lat = abs((p[0] - q[X]) * uz - (p[2] - q[Z]) * ux)
            if lat > 3.0 or s < 0:
                ax, az = w[X], w[Z]
            else:
                t = s + look
                if t <= L or i + 1 >= n or w[AIR]:
                    t = min(t, L)
                    ax, az = q[X] + ux * t, q[Z] + uz * t
                else:
                    v = path[i + 1]
                    vx, vz = v[X] - w[X], v[Z] - w[Z]
                    M = math.hypot(vx, vz)
                    r = min(t - L, M)
                    ax, az = (w[X] + vx / M * r, w[Z] + vz / M * r) if M > 1e-6 else (w[X], w[Z])
    dx, dz = ax - p[0], az - p[2]
    if math.hypot(dx, dz) < 1e-6:
        return None
    return math.atan2(-dx, -dz)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_action(cam_deg, target):
    """clamped yaw delta (rad, + = right) turning camera (deg) toward rbxchar yaw target (rad)."""
    if target is None:
        return 0.0
    err = wrap(target - math.radians(cam_deg))     # + = target is to the left
    return max(-C.YAW_MAX, min(C.YAW_MAX, -err))


def macro_action(path, i, p, cam_deg, macro, tick):
    """macro = (side: 0/1, go: bool, jt: ticks to press or -1) -> (yaw_delta, move, jump)."""
    side, go, jt = macro
    h = pursuit_heading(path, i, p)
    if h is not None and side:
        h += math.pi / 2
    yaw = yaw_action(cam_deg, h)
    mv = (C.M_D if side else C.M_W) if go else C.M_NONE
    jump = jt >= 0 and jt <= tick < jt + JUMP_HOLD
    return yaw, mv, jump


def rollout(env, cum, macro, s0):
    """score of macro from env (a clone is consumed)."""
    path, n = env.path, env.n
    jumped = macro[2] >= 0
    for t in range(HORIZON):
        yaw, mv, jump = macro_action(path, env.nxt, env.feet(), env.cam, macro, t)
        env.tick(yaw, mv, jump)
        env.advance_true()
        if env.failed():
            return FALL_PEN + t * 0.1
        if env.nxt >= n:
            return cum[-1] - s0 + (HORIZON - t) * 0.2
    return path_s(path, cum, env.nxt, env.feet()) - s0 - (0.3 if jumped else 0.0)


def needs_search(env, stuck):
    """Only decisions that matter get a search: near a press/edge point of the next two waypoints, or airborne with one ahead."""
    if stuck:
        return True
    path, i, n = env.path, env.nxt, env.n
    p = env.feet()
    air = not env.sim.char.grounded
    for idx in (i, i + 1):
        if idx >= n:
            break
        w = path[idx]
        if not (w[LEAP] != 0 or w[AIR] != 0 or w[C.JUMPAT] <= -3.0):
            continue
        if air:
            return True
        q = path[idx - 1] if idx > 0 else w
        a = max(w[C.JUMPAT], 0.0) if w[AIR] == 0 else 0.0
        L = math.hypot(w[X] - q[X], w[Z] - q[Z])
        u = ((w[X] - q[X]) / L, (w[Z] - q[Z]) / L) if L > 1e-6 else (0.0, 0.0)
        if math.hypot(p[0] - (q[X] + u[0] * a), p[2] - (q[Z] + u[1] * a)) < 3.5:
            return True
    return False


DEFAULT_MACRO = (0, True, -1)


def candidates(env, stuck):
    path, i, n = env.path, env.nxt, env.n
    near = path[i:i + 2]
    leapy = any(w[LEAP] != 0 or w[C.JUMPAT] <= -3.0 for w in near) or stuck
    sideways = any(w[SIDE] != 0 and w[LEAP] != 0 for w in near)
    out = []
    jts = (JUMP_TICKS if env.sim.char.grounded else (-1,)) if leapy else (-1,)
    for jt in jts:
        out.append((0, True, jt))
        if sideways:
            out.append((1, True, jt))
    out.append((0, False, -1))
    return out


def search(env, cum, stuck=False):
    """best macro for the current state of env (true state). Returns (macro, score)."""
    s0 = path_s(env.path, cum, env.nxt, env.feet())
    best, bs = None, -1e18
    for m in candidates(env, stuck):
        sc = rollout(env.clone(), cum, m, s0)
        if sc > bs + 1e-9:
            best, bs = m, sc
    return best, bs


def shift_macro(m, k):
    side, go, jt = m
    return (side, go, jt - k if jt >= 0 else -1) if jt - k > -JUMP_HOLD else (side, go, -1)


def baseline_action(path, nxt, hist, cam_deg, prev_jump):
    """scripted: pure pursuit + W (D on sideways leaps) + Space at the planner's press point. Uses tracked inputs only."""
    p = hist[-1][1:4]
    n = len(path)
    i = min(nxt, n - 1)
    w = path[i]
    side = 1 if (w[SIDE] != 0 and (w[LEAP] != 0)) else 0
    h = pursuit_heading(path, i, p)
    if h is not None and side:
        h += math.pi / 2
    yaw = yaw_action(cam_deg, h)
    jump = False
    pd = C.press_dist(path, i, p)
    if C.is_leap(w) and w[AIR] == 0 and i > 0 and pd <= 0.0 and pd > -3.0:
        jump = True
    return yaw, (C.M_D if side else C.M_W), jump
