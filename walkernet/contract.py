"""The contract (see SPEC.md): constants, `next` advance rule, featurizer, action decode.
Pure python, no sim imports: this is what the C++ side ports. Floats are python doubles."""
import math

TICK = 0.02            # s
YAW_MAX = 0.35         # rad per tick (tanh * YAW_MAX)
FEET_OFF = 5.9         # head = feet + FEET_OFF (planner start)
FPS_CHOICES = (30, 60, 60, 60, 120, 144, 240)

# move classes: (forward, right) camera-relative
MOVES = ((0, 0), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
MOVE_KEYS = ("", "w", "wd", "d", "sd", "s", "sa", "a", "wa")
M_NONE, M_W, M_D = 0, 1, 3

N_SLOTS = 4
SLOT_N = 9
N_IN = N_SLOTS * SLOT_N + 7        # 43
N_H1 = N_H2 = 32
N_OUT = 11

# path row: x, y(feet), z, leap, air, sideways, wallhop, jumpAt
X, Y, Z, LEAP, AIR, SIDE, WALL, JUMPAT = range(8)

# `next` advance rule constants
ADV_H = 1.0          # ground point: horizontal distance
ADV_H_LAST = 1.5     # same for the final point
ADV_DY = 1.5         # ground point: |feet y - point y|
ADV_AIR_H = 1.5      # air point: horizontal distance only
ADV_PAST_LAT = 1.5   # "past it along the next leg": max lateral distance to the next leg line
ADV_PAST_H = 3.0     # ... and max horizontal distance to the point

HIST_KEEP = 0.4      # s of history the game side needs to keep
VEL_WINDOW = 0.10    # s
GROUND_WINDOW = 0.12 # s
GROUND_RANGE = 0.25  # studs


def advance(path, i, p):
    """path: list of 8-tuples; i: current next index; p: latest tracked feet (x, y, z). Returns the new index (len(path) = done)."""
    n = len(path)
    while i < n:
        w = path[i]
        dx, dz, dy = p[0] - w[X], p[2] - w[Z], p[1] - w[Y]
        dh = math.hypot(dx, dz)
        ok = False
        if w[AIR] != 0:
            ok = dh < ADV_AIR_H
        else:
            if dh < (ADV_H_LAST if i == n - 1 else ADV_H) and abs(dy) < ADV_DY:
                ok = True
            elif i + 1 < n:
                nx = path[i + 1]
                ux, uz = nx[X] - w[X], nx[Z] - w[Z]
                L = math.hypot(ux, uz)
                if L > 1e-6 and abs(dy) < ADV_DY and dh < ADV_PAST_H:
                    s = (dx * ux + dz * uz) / L
                    lat = abs(dx * uz - dz * ux) / L
                    ok = s > 0 and lat < ADV_PAST_LAT
        if not ok:
            break
        i += 1
    return i


def is_leap(w):
    """leap flag as the features see it: planner leap, or any trick encoding (jumpAt <= -3, not an air point)."""
    return 1.0 if (w[LEAP] != 0 or (w[JUMPAT] <= -3.0 and w[AIR] == 0)) else 0.0


def is_ladder(w):
    return 1.0 if (w[LEAP] == 0 and w[JUMPAT] == -2.0) else 0.0


def press_dist(path, idx, p):
    """Signed distance (studs) along the leg into path[idx] from p to its press point; + = press point still ahead. 0 unless leap & !air."""
    w = path[idx]
    if not is_leap(w) or w[AIR] != 0 or idx == 0:
        return 0.0
    q = path[idx - 1]
    ux, uz = w[X] - q[X], w[Z] - q[Z]
    L = math.hypot(ux, uz)
    if L < 1e-6:
        return 0.0
    ux, uz = ux / L, uz / L
    a = max(w[JUMPAT], 0.0) if w[JUMPAT] >= 0 else 0.0
    px, pz = q[X] + ux * a, q[Z] + uz * a
    return (px - p[0]) * ux + (pz - p[2]) * uz


def _clip(v, lim):
    return -lim if v < -lim else (lim if v > lim else v)


def velocity(hist):
    """hist: list of (t, x, y, z), oldest first, newest last. Finite difference over ~VEL_WINDOW."""
    if len(hist) < 2:
        return (0.0, 0.0, 0.0)
    t1 = hist[-1][0]
    j = 0
    for k in range(len(hist) - 1, -1, -1):
        if hist[k][0] <= t1 - VEL_WINDOW + 1e-9:
            j = k
            break
    dt = t1 - hist[j][0]
    if dt < 1e-6:
        return (0.0, 0.0, 0.0)
    return ((hist[-1][1] - hist[j][1]) / dt, (hist[-1][2] - hist[j][2]) / dt, (hist[-1][3] - hist[j][3]) / dt)


def grounded(hist):
    t1 = hist[-1][0]
    lo = hi = hist[-1][2]
    for h in reversed(hist):
        if h[0] < t1 - GROUND_WINDOW - 1e-9:
            break
        lo, hi = min(lo, h[2]), max(hi, h[2])
    return 1.0 if hi - lo < GROUND_RANGE else 0.0


def features(hist, cam_yaw, path, nxt, prev_yaw, prev_jump):
    """hist: [(t, x, y, z)] tracked feet, newest last (>= 1 sample). cam_yaw: rad, rbxchar convention (forward = (-sin a, -cos a)).
    nxt: already advanced. prev_yaw: previous yaw delta (rad, + = right). Returns a list of N_IN floats."""
    n = len(path)
    P = hist[-1][1:4]
    fx, fz = -math.sin(cam_yaw), -math.cos(cam_yaw)
    rx, rz = -fz, fx
    out = []
    for k in range(N_SLOTS):
        idx = min(nxt + k, n - 1)
        w = path[idx]
        dx, dy, dz = w[X] - P[0], w[Y] - P[1], w[Z] - P[2]
        out += [_clip((dx * rx + dz * rz) / 10.0, 4.0), _clip(dy / 10.0, 4.0), _clip((dx * fx + dz * fz) / 10.0, 4.0),
                is_leap(w), 1.0 if w[AIR] != 0 else 0.0, is_ladder(w), 1.0 if w[SIDE] != 0 else 0.0,
                1.0 if nxt + k >= n - 1 else 0.0, _clip(press_dist(path, idx, P) / 10.0, 3.0)]
    v = velocity(hist)
    out += [_clip((v[0] * rx + v[2] * rz) / 16.0, 3.0), _clip(v[1] / 30.0, 3.0), _clip((v[0] * fx + v[2] * fz) / 16.0, 3.0)]
    out.append(grounded(hist))
    out.append(prev_yaw / YAW_MAX)
    out.append(1.0 if prev_jump else 0.0)
    lat = 0.0
    if 0 < nxt < n:
        q, w = path[nxt - 1], path[nxt]
        ux, uz = w[X] - q[X], w[Z] - q[Z]
        L = math.hypot(ux, uz)
        if L > 1e-6:
            lat = ((P[0] - q[X]) * (-uz) + (P[2] - q[Z]) * ux) / L   # right normal of the leg = (-uz, ux)
    out.append(_clip(lat / 3.0, 3.0))
    return out


def decode(out):
    """raw network outputs (11) -> (yaw_delta rad, move index, jump bool)."""
    yaw = math.tanh(out[0]) * YAW_MAX
    mv = max(range(9), key=lambda i: out[1 + i])   # first max wins
    return yaw, mv, out[10] > 0.0
