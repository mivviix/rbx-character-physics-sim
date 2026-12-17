# Walker net contract (version 1)

Reference implementation: `contract.py` (python doubles). The C++ port must match it; `out/parity.bin` checks it (tolerance ~1e-4 on features/outputs, float32).
This is a proof-of-concept contract: tiny net (in 43, h 32, 32, out 11), trained on the rbxchar sim.

## Loop
* Tick = 20 ms. The net runs once per tick; the action is held until the next tick.
* Shift lock always on (character yaw = camera yaw). Sim fps per episode is random from {30,60,60,60,120,144,240}.
* Per tick: update `next` (below) with the newest tracked feet sample, build features, run the net, apply the action:
  camera yaw += yaw action; hold the 9-way move keys; hold Space iff jump.

## Inputs (only these)
* History: tracked FEET positions with timestamps `(t, x, y, z)`, oldest first, newest last. feet = head - 5.9 (game feet = planner Waypoint.p.y level).
  Keep >= 0.4 s of samples. In training the history is the true feet position with per-episode noise sigma 0..0.3 studs, latency 0..60 ms,
  sample rate 20..60 Hz, 0-15% dropped samples. Timestamps are the sample times (only differences are used).
* Camera yaw `a` in radians, rbxchar convention: forward (horizontal) = `(-sin a, -cos a)` in (x, z); right = `(-fz, fx)` = `(cos a, -sin a)`.
  Yaw increases when turning LEFT (counter-clockwise from above). Port: compute forward (fx, fz) from the game camera and use
  `right = (-fz, fx)`; the featurizer only needs (fx, fz), so `a` can be recovered as `atan2(-fx, -fz)`.
* Path: list of Waypoints `(x, y(feet), z, leap, air, sideways, wallhop, jumpAt)` as `nav::plan` returns (tricks = 0), `next` index, previous action (yaw delta rad, jump).

## `next` advance rule (contract.advance)
`next` starts at 0 and only increases. Each tick, with P = newest tracked feet sample, loop while next < n:
let w = path[next], dh = horizontal distance P-w, dy = P.y - w.y.
* w.air: advance iff dh < 1.5 (horizontal only).
* else advance iff (dh < 1.0 [1.5 for the last waypoint] and |dy| < 1.5), or, if a following waypoint v exists,
  (|dy| < 1.5 and dh < 3.0 and s > 0 and lat < 1.5) where u = (v - w) horizontal, s = (P-w).u/|u| (past w along the next leg), lat = |(P-w) x u|/|u|.
After the loop `next == n` means the path is done.

## Features (43 floats, contract.features), camera-yaw frame (right, up, forward)
For slot k = 0..3, idx = min(next+k, n-1), w = path[idx], d = w - P (3D):
`[clip(d.right/10, 4), clip(d.up/10, 4), clip(d.forward/10, 4), leap, air, ladder, sideways, last, press]` (9 floats), where
* leap = 1 if w.leap or (w.jumpAt <= -3 and not w.air) (other trick encodings are plain leaps); air = w.air; ladder = (!w.leap and w.jumpAt == -2); sideways = w.sideways;
  last = 1 if next+k >= n-1 (slots past the end repeat the last waypoint);
* press (only if leap and !air and idx > 0, else 0): q = path[idx-1], u = unit horizontal (w - q), a = jumpAt if jumpAt >= 0 else 0,
  press point = q + u*a, press = clip(((press point - P).u)/10, 3) (positive = still ahead; the net presses Space when it reaches ~0).
Then: velocity in frame `clip(v.right/16, 3), clip(v.up/30, 3), clip(v.forward/16, 3)`, grounded, prev yaw delta / 0.35, prev jump (0/1), lateral
`clip(((P-q).(-uz, ux))/3, 3)` for the current leg q = path[next-1] -> path[next] (0 when next == 0 or done; + = right of the leg).
Velocity: v = (newest - s_j)/(t_newest - t_j) with s_j the newest sample with t <= t_newest - 0.100 (the oldest sample if none; 0 if < 2 samples).
grounded = 1 iff max-min of feet y over samples with t >= t_newest - 0.120 is < 0.25.

## Actions (contract.decode)
Outputs o[0..10]: yaw = tanh(o0) * 0.35 rad per tick (+ = turn RIGHT: rbxchar camera yaw -= yaw, i.e. a positive `mouse rel` x in game);
move = argmax(o1..o9) (first max wins) over {none, W, WD, D, SD, S, SA, A, WA} (camera-relative keys); jump = o10 > 0 (Space held).

## Network (nn.py)
`x = (f - mean)/std; h1 = relu(W1 x + b1); h2 = relu(W2 h1 + b2); o = W3 h2 + b3`. Sizes in the file header (currently 43, 32, 32, 11).

## Weights file `walker-net.bin` (little-endian)
`"WNET"`, u32 version (=1), u32 n_in, n_h1, n_h2, n_out, float32 mean[n_in], std[n_in], W1 (n_h1 x n_in row-major), b1, W2 (n_h2 x n_h1), b2, W3 (n_out x n_h2), b3.

## Parity file `out/parity.bin` (little-endian)
`"WPAR"`, u32 version (=1), u32 n_cases, u32 n_in; then per case:
`u32 n_hist, u32 n_path, u32 next_before, u32 next_after, f32 cam_yaw (rad), f32 prev_yaw_delta (rad), f32 prev_jump (0/1)`,
`f32 hist[n_hist][4]` (t, x, y, z), `f32 path[n_path][8]`, `f32 features[n_in]`, `f32 outputs[11]`, `f32 yaw_delta, u32 move, u32 jump`.
Check: advance(path, next_before, newest feet) == next_after; features(...) == features; net(features) == outputs; decode(outputs) == action.
(Cases are float32-rounded inputs of real net rollouts; times are absolute sim seconds, so a float32 rounding of t is expected in the python reference too.)
