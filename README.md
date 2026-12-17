# rbxchar

Headless, pure-stdlib Python (3.12) simulator of a LOCAL Roblox player character (Humanoid) against
static anchored parts. It is built to be faithful enough that Roblox's character-controller glitches
(wallhops above all) emerge from the model instead of being scripted, with FPS-relative stepping.
No GUI. Units: studs, seconds, Y up, yaw in degrees (yaw 0 looks down -Z).

## Physics model

- World: oriented boxes (`Part`, `TrussPart`; `WedgePart` is rejected). Euler rotation is degrees
  applied Roblox-style, R = Rx * Ry * Rz. Rays use a slab test; **a ray whose origin is inside a part
  does not hit it** (the wallhop depends on this). AABB broadphase, plain list scan.
- Character: kinematic box set (rig table `RIG_BOXES` in `humanoid.py`, R15/R6), position/velocity/yaw only.
  Root centre = floor + hip_height + 1. Legs and arms do not collide.
- Floor sensor (reverse-engineered, `re/FINDINGS.md` Q1): pass 1 = 5 down rays along the root's local Z at
  hz*{0,+1,-1,+2,-2} (hz = 0.4*sZ); pass 2 (only if no floor part yet) = 4 corner rays at (+-0.4*sX, +-0.4*sZ).
  Origins sit 0.4*sY*ny below the root centre (ny = previous floor normal y), direction is world-down, length
  = 0.30*HipHeight + |(1-ny)*hy| + extraLen (R15: 0.75*sY + m*HipHeight, m = 1.5 had floor / 1.1 not). Floor
  part = first hit with |t| < 2 (or first corner hit); floor point/normal = mean of all hits. A ray whose origin
  is inside a part ignores it (standard Roblox behaviour, unverified in the binary). Characters hang ~0.4 studs
  off an edge facing it and ~0.8 sideways.
- Hip support only pushes up: rest height = floor y + 0.5*sY + HipHeight (R6: + leg height 2). Above it the
  character falls under gravity and is clamped at rest. Real hip PD gains are not decoded (`hip_mode`).
- Step order: (1) rotation, floor sensor, state/jump logic on the current, possibly penetrating pose;
  (2) integrate; (3) SAT min-axis push-out and velocity-into-normal removal.
- States (Q2): NoFloorTimer += dt each step, reset when a floor part is found. Running -> Jumping (Jump held,
  timer <= 0.13, floor normal y > cos(MaxSlope)) else -> Freefall when timer > 0.125. Jumping lasts one step
  (impulse to JumpPower*1.06 or sqrt(2*g*JumpHeight)), then Freefall. Freefall -> Landed when a floor part is
  found and vy <= 0. Landed -> Running when its countdown (`landed_time`, UNKNOWN, default 0) is <= 0.
  Landed/Freefall cannot jump, so re-jumps go Freefall -> Landed -> Running -> Jumping. Landed fires as soon as
  the floor ray sees ground while falling (about 2 studs above standing height).
- Effective coyote window is ~0.125-0.13 s from `nofloor_freefall` / `nofloor_jump` (binary values).
- Climbing: forward rays at several heights; TrussPart hit, or hit runs separated by small gaps
  (ladder) -> Climbing. Jump = bounce away from the wall.

### FPS model
Physics is fixed at 60 Hz (`physics_hz`). Per render frame (dt = 1/fps): sample input at the frame start, apply
camera yaw (shift lock snaps the character yaw = the flick), then run floor(accumulator * physics_hz) substeps
(0 for some frames above 60 fps) with that input held, capped at 8 per frame (backlog dropped). Camera yaw
can be lerped between keyframes, so a flick is a few big steps at 30-60 fps but only one 60 Hz step per frame at 60 fps and below.

### Sources of error
Roblox's controller is closed source. **Unknown in the binary / estimates**: Landed countdown (`landed_time`), hip PD gains, autorotate target and wall-align gain (`wall_align_gain`), and every `climb_*` number
(speed factor, rays, gap, stick, bounce speeds, bounce lock/re-enter delays). Also simplified: box
collision shapes, instant horizontal acceleration, no slope/step physics beyond the ray snap.

### Calibrating against real Roblox
Measure in-game and edit `CharacterConfig` (or `--set key=value`): jump apex / air time (jump_height),
landed delay (landed_time), floor ray tuning (extra_floor_pct, floor_m_*), coyote window (nofloor_*), truss climb speed / bounce distance
(climb_*). Compare with `rbxchar jump` and `rbxchar run ... --fps 60,240`.

## CLI
```
rbxchar run examples/wallhop_seam.json --fps 60 --duration 2 [--input timeline.json] \
    [--out trace.json|trace.csv] [--every N] [--set landed_time=0.05 --set rig=R6]
rbxchar run examples/wallhop_seam.json --fps 30,60,144,240     # comparison table
rbxchar jump --fps 60,240 [--run]                               # flat jump check
```
Scene JSON: `{"gravity", "parts":[{name,size,position,rotation,can_collide,class}], "character":{rig,position,yaw,...config},
"timeline":[...], "duration"}`. Timeline keys: `{"t","keys":"wd","move":[x,y,z],"jump","camera_yaw","shift_lock","lerp_yaw"}`;
values hold until changed; `lerp_yaw` interpolates camera yaw to the next key that sets `camera_yaw`.
`bin/rbxchar` is a wrapper (symlink it into `~/.local/bin`).

## UI
```
rbxchar ui [SCENE.json] [--fps 60] [--port 8790] [--no-open]
```
Optional browser add-on (stdlib server on 127.0.0.1, three.js from the jsdelivr CDN, so the page needs internet
once; no build step, no extra Python deps). The engine does not depend on it. Parts are boxes (TrussPart orange with
rungs, CanCollide=false translucent), the character is its collision boxes + facing arrow, floor rays are green (hit) /
red (miss) / yellow (origin inside a part: the wallhop case), plus a fading root trail.
- Play: WASD (camera-relative), Space jump (held), right-drag or Shift (shift lock + pointer lock) to turn the camera,
  wheel zoom, R reset, P pause, `.` step one frame while paused. The sim runs at the FPS field, independent of monitor
  refresh; due frames go to the server in one call per animation frame, mouse yaw split evenly across them.
  "Save timeline" downloads the recorded inputs as `{"timeline": [...]}` for `rbxchar run scene.json --input timeline.json`.
- Replay: runs the scene's timeline (or a recorded / dropped one) with scrub, speed 0.1x-2x, frame step; "Compare FPS"
  (e.g. `30,60,144,240`) draws coloured root paths per fps and a jumps/lands/max y/final pos table.
- Settings: every `CharacterConfig` field (+ physics_hz, max_substeps) editable, Apply rebuilds the sim.
- Drop a scene `.json` (has `parts`) or a timeline `.json` onto the page. HUD + state-event log on the left.

API: `GET /api/examples`, `POST /api/load|frames|reset|config|run` (JSON; errors come back as `{"error": ...}`).

## API
```python
from rbxchar import World, Part, Sim, Input
world = World([Part("Floor", (100, 1, 100), (0, -0.5, 0))])
sim = Sim(world, {"position": (0, 3, 0)}, fps=60)       # or Sim.from_scene("scene.json", fps=60)
sim.on_state(lambda t, old, new: print(t, old, new))
sim.frame(Input(keys="w", jump=True, camera_yaw=90, shift_lock=True))
trace = sim.run([{"t": 0, "keys": "w"}, {"t": 0.5, "jump": True}], duration=2)
sim.char.state, sim.char.position, sim.char.grounded, sim.char.floor_part
```

## Tests
`uv run python tests/test_engine.py`
