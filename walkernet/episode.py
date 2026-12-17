"""Run one episode with the expert / a network / the baseline, collecting (features, expert labels)."""
import math, random, time
import numpy as np
import contract as C
import expert as E
from simenv import Env, Tracker


def time_limit(course):
    cum = E.cum_lengths(course["path"])
    return min(120.0, 12.0 + cum[-1] / 16.0 * 2.5)


def run_episode(course, seed, mode, net=None, beta=0.0, noise=0.0, collect=True, label=True, parity=None):
    """mode: 'expert' | 'net' | 'baseline'. Returns dict(success, fail, time, ticks, F, Y, M, J, n_search, t_search, substeps)."""
    rng = random.Random(seed)
    fps = rng.choice(C.FPS_CHOICES)
    path = course["path"]
    cum = E.cum_lengths(path)
    w0 = path[1] if len(path) > 1 else path[0]
    cam = None
    if rng.random() < 0.5:
        cam = math.degrees(math.atan2(-(w0[0] - course["start"][0]), -(w0[2] - course["start"][2]))) + rng.uniform(-40, 40)
    else:
        cam = rng.uniform(-180, 180)
    env = Env(course, fps, cam)
    trk = Tracker(rng)
    trk.seed(env.feet())
    limit = time_limit(course)
    max_ticks = int(limit / C.TICK)
    nxt_trk = 0
    prev_yaw, prev_jump = 0.0, False
    F, Yl, Ml, Jl = [], [], [], []
    macro = None
    since = 0
    last_adv_tick = 0
    n_search = 0
    t_search = 0.0
    sub0 = env.sim._substeps
    noise_left = 0
    noise_move = 0
    ok = False
    fail = False
    for k in range(max_ticks):
        hist = trk.hist
        nxt_before = nxt_trk
        nxt_trk = C.advance(path, nxt_trk, hist[-1][1:4])
        cam_rad = math.radians(env.cam)
        # expert label (true state)
        lab = None
        if label or mode == "expert":
            if macro is None or since >= E.REPLAN:
                t0 = time.perf_counter()
                stuck = (k - last_adv_tick) > 75
                if E.needs_search(env, stuck):
                    macro, _ = E.search(env, cum, stuck=stuck)
                    n_search += 1
                else:
                    macro = E.DEFAULT_MACRO
                t_search += time.perf_counter() - t0
                since = 0
            lab = E.macro_action(path, env.nxt, env.feet(), env.cam, macro, since)
            since += 1
        feat = None
        if mode == "net" or collect or parity is not None:
            feat = C.features(hist, cam_rad, path, nxt_trk, prev_yaw, prev_jump)
        if collect and lab is not None:
            F.append(feat); Yl.append(lab[0]); Ml.append(lab[1]); Jl.append(1 if lab[2] else 0)
        # executed action
        if mode == "expert":
            act = lab
            if noise > 0:
                if noise_left > 0:
                    noise_left -= 1
                    act = (act[0], noise_move, act[2])
                elif rng.random() < 0.03 * noise:
                    noise_left, noise_move = rng.randint(3, 10), rng.randrange(9)
                act = (max(-C.YAW_MAX, min(C.YAW_MAX, act[0] + rng.gauss(0, 0.1 * noise))), act[1], act[2] or (rng.random() < 0.01 * noise))
        elif mode == "net":
            if beta > 0 and rng.random() < beta:
                act = lab
            else:
                out = net.forward(np.asarray(feat, np.float32))
                act = C.decode(out)
                if noise > 0:
                    act = (max(-C.YAW_MAX, min(C.YAW_MAX, act[0] + rng.gauss(0, 0.05 * noise))), act[1], act[2])
            if parity is not None and rng.random() < parity["p"]:
                parity["cases"].append((list(hist), cam_rad, nxt_before, nxt_trk, prev_yaw, prev_jump, path, feat, out))
        else:
            act = E.baseline_action(path, nxt_trk, hist, env.cam, prev_jump)
        before = env.nxt
        env.tick(act[0], act[1], act[2])
        env.advance_true()
        if env.nxt != before:
            last_adv_tick = k
        prev_yaw, prev_jump = act[0], bool(act[2])
        trk.update((k + 1) * C.TICK, env.feet())
        if env.done():
            ok = True
            break
        if env.failed():
            fail = True
            break
        if k - last_adv_tick > 400:     # no progress for 8 s: stuck
            fail = True
            break
    res = dict(success=ok, fail=fail, time=(k + 1) * C.TICK, ticks=k + 1, n_search=n_search, t_search=t_search,
               substeps=env.sim._substeps - sub0, fps=fps)
    if collect and F:
        res.update(F=np.asarray(F, np.float32), Y=np.asarray(Yl, np.float32), M=np.asarray(Ml, np.int8), J=np.asarray(Jl, np.int8))
    return res
