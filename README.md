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
- Landing (owner rule "land is 0.2 studs under the top of the leg"): while airborne (Freefall/Jumping) a floor hit
  only counts if its top is at most `air_land_height` (1.8) above the feet, i.e. 0.2 below the top of the legs. The
  exception is a part the body already rests on (the contact solver pushed it up onto it). Grounded walking keeps the
  2.1 step-up. In the air the contact solver no longer pushes the body UP onto a part unless the root is over that
  part's top face, so a torso clipping a top corner is pushed out sideways instead of popping onto it (the old
  "corner climb" let jumps reach 9.75 blocks).

### Ledge grabbing
A ledge grab is the same thing as climbing, just on a platform instead of a truss (owner rule). It uses the normal
`Climbing` state. Only a SUSPENDED part (nothing directly under it) that is UNDER 2.5 studs thick can be climbed;
a block thicker than that, such as a 10-stud wall, can never be grabbed and is only reached by landing on top.
A thin slab resting on a wall or on the floor is part of that wall/step, so it does not count as thin.

| Owner rule | What the sim does |
|---|---|
| Ledge grab = climbing a platform instead of a truss | `Climbing` state, same climb speed (0.7 x WalkSpeed = 11.2) and jump-off bounce as a truss |
| Only suspended parts under 2.5 thick; a block above 2.5 can't be climbed | the topped part must be thinner than `ledge_thin_max` (2.5) with no part directly under it |
| A character facing forward climbs any such part it runs or jumps into | grabbed in any state (running into it at head height, or jumping into it), at any height the body touches |
| Sideways (shift lock) can't climb; it has to get on top like a normal landing | must face the part (look . wall normal < -`ledge_face_dot` 0.7) and push into it (move . look > `ledge_push_min` 0.3) |

Detection (`Character._ledge_probe`, every step outside Climbing): forward rays from the root's vertical line every
0.25 studs from the torso bottom to just above the head top (so a slab is caught before the head bonks under it),
length = torso half depth + `ledge_reach`. Each wall face hit is a candidate (one per part, nearest then lowest
first). A down ray just behind the face finds the part's top; the part must be suspended and under 2.5 thick, its
top above the torso bottom, and the body must fit both at the top of the climb and over the lip (a ceiling there
blocks it). The rays are drawn with the climb rays in the UI (`debug_climb`); the last grab is in
`Character.debug_ledge`.

Climb (`Character._ledge_step`): pushing into the part climbs at `climb_speed_factor` x WalkSpeed, no input holds
still, pulling back lets go (Freefall), jump bounces off exactly like a truss. When the root is `ledge_clear`
(1.25) above the top, the body moves over the lip at `ledge_over_speed` (16) until the floor sensor sees the top,
then `Landed` on it. `ledge_regrab_delay` (0.2 s) blocks the next grab; `ledge_grab=false` turns it all off.

Results (R6, JumpHeight 7.2, running jump, whole-stud heights; `tests/test_engine.py`): solid block 9 is reached by
landing on top, 10 not (never climbed); a suspended 1-thick slab with its top at 12 is climbed, a 2.4-thick one at 11
is climbed, a 2.5-thick one is not; side-on never climbs (slab 9 lands on top, 10 not). Running (no jump) into a
suspended 1 or 2.4 thick part at head height climbs it; 2.5 thick or side-on does not.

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
rbxchar run examples/ledge_grab.json --fps 60                   # running jump -> Climbing a suspended slab -> Landed on top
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
`uv run python tests/test_engine.py` (or without uv: `PYTHONPATH=src python tests/test_engine.py`)
