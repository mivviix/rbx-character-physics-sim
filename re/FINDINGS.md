# Humanoid controller RE findings (RobloxStudioBeta.exe, Studio build in ~/.local/share/bloxite)

Tags: [observed] = read directly in decompiled code / binary data; [inferred] = reasoning from observed code; [unknown] = not determined.

## Q1 Floor detection

Floor finder: FUN_140b18260 (args: floorResult*, ignore/filter arg, rootPart, extraLen, optional flags). Called from the
humanoid state tick FUN_145d15d70 with extraLen = FUN_145ce0240(humanoid, rootPart) [observed]. Identified because it reads
the FFlag storage of `ExtraFloorRaycastDistanceHipHeightPercent` (name string 0x149e57930, flag table entry 0x14e008cc8 ->
value at 0x14e008cc0 = 30) [observed].

Definitions (all [observed] unless tagged):
- S = root part size (part+0x1c4/0x1c8/0x1cc = X/Y/Z), each component clamped to >= 0.05 (const 0x149e4de68 = 0.05).
- k = 0.4 (0x149e4f458). hx = k*S.x, hy = k*S.y, hz = k*S.z.
- ny = Y component of the PREVIOUS floor normal stored in the result object (+0x14..+0x1c); 1.0 if there was no previous floor.
- hip = HipHeight (result object +0x104) [inferred: it is the value scaled by the "HipHeightPercent" flag].
- L (cast length) = ExtraPct*0.01*hip + |(1 - ny)*hy| + extraLen, ExtraPct = 30 (0x14e008cc0, 0.01 = 0x149e4dfcc).
- Direction = world (0, -L, 0): always straight down in world space, NOT rotated with the root part.
- Origins are root CFrame * localOffset, so they DO rotate (incl. tilt) with the root part:
  localY = -hy*ny (origin lowered less on slopes, ray lengthened by the same amount).

Pass 1: 5 rays, local offset (0, -hy*ny, hz*t), t from table 0x149e579a0 = {0, +1, -1, +2, -2}
  i.e. a line along the root's local Z (front/back), outer rays at +-0.8*S.z (beyond the part's own half size).
  Hit handler 0x140b17e40: every hit adds position and normal to running sums and count; the floor PART is taken from the
  first hit whose t is strictly inside (-2, 2) (bounds 0x149e3da00 = 2, 0x149e579fc = -2), so only the centre and +-1 rays can
  supply the floor part; the +-2 rays only influence averaged position/normal.
Pass 2 (only if pass 1 produced no floor part): 4 rays at local (+-hx, -hy*ny, +-hz) corners, corner table 0x149e57a00..1f =
  (-1,-1), (-1,+1), (+1,-1), (+1,+1) (x,z). Handler 0x140b17e30 accepts any hit as floor part (first one wins).
  Sums/count are NOT reset between passes.
Result: floorPart = first accepted hit part (null -> no floor); floor position (result+0x4c) = mean of all hit points
  (default 1e15 = 0x149e579b8 when nothing hit); floor normal = normalize(sum of hit normals), fallback (0,1,0) if |sum|^2 < 1e-6.
  Material copied from accepted hit.
Cast type: rays, batched in FUN_140b32e20 (normalises dir, length = |dir|, per-ray result records of 0x30 bytes, then
  world raycast via FUN_140b44d10) [observed]; no shape/radius parameters seen -> ray cast, not shape cast [inferred].
Ignore list: built from root part's assembly/character (FUN_144c3f0d0/FUN_144c3f120) and root part byte +0x1bd copied into
  query params [observed]; exact semantics [unknown].
Starting inside a part: [unknown] from this code (decided inside the generic raycast FUN_140b44d10). Standard Roblox ray
  behaviour is that a ray starting inside a part does not hit that part [inferred, unverified here].

extraLen = FUN_145ce0240(humanoid, root) [observed]:
  sY = root size Y (min 0.05); m = 1.5 (0x149e4f1f8) if FUN_140b195d0(floorResult, root) != 0, else 1.1 (0x149e4f468)
  [inferred: probably "already had a floor last step" -> 1.5, otherwise 1.1].
  If |rootVel.y| / (0.5*sY) > 100 (0x149e52fb0) then m += that ratio / 100.
  R15 (RigType at hum+0x1d8 == 1): base = 0.75*sY (0.5*sY - sY*(-0.25), double 0x14a532e70), or 0.1*sY (0x149e18168) when hum+0x1ee is set.
  R6 (RigType 0): base = 0.1*sY + m*max(leg size Y of the two legs).
  extraLen = base + m*HipHeight (HipHeight at hum+0x1a8).
  Shortcut path (flag 0x14e0a1590 + some world condition): extraLen = base + HipHeight.
Worked example [inferred from the formulas]: R15, root 2x2x1, HipHeight 2, flat ground, m = 1.1:
  origin at 0.8 below root centre, L = 0.6 + 1.5 + 2.2 = 4.3, ray reaches 5.1 below centre. Whether a hit counts as
  "grounded" for the state machine is a separate check (spring / state events below).
Who reads the floor: FUN_145d155b0 returns the floor part (rejects a floor that belongs to the humanoid's own assembly)
  [observed]; floor height used by the hip spring = floorY + FUN_145d14f40 (= 0.5*root.Y + HipHeight (+ max leg Y on R6)) [observed].

## Q2 Jump + grounded timing

Jump velocity (FUN_145cde850) [observed]:
  if UseJumpPower (hum+0x1f9): v = JumpPower (hum+0x1bc)
  else: v = clamp( sqrt(2 * workspace.Gravity * JumpHeight(hum+0x1b8)) / 1.06, 0, 1000 )   (1.06 = 0x14a6f1034, 1000 = 0x149e4e058)
Jumping state physics (FUN_1460c9c70) [observed]: target = v * 1.06 along the up vector (state+0x120..0x128).
  deficit = target - dot(rootVelocity, up). If deficit > 1e-6 (0x149e28430) it applies an impulse of about mass*deficit along up
  (buoyancy/fluid correction optional), and a reaction impulse on the floor assembly scaled by 10% (flag 0x14e0a5790 = 10)
  or 100% (flag 0x14e0a5778 = 100), / 100. If the deficit is already <= 1e-6 it sets state+9 = 1 ("jump done").
  So the real take-off speed = JumpPower*1.06 (JumpPower 50 -> 53), or exactly sqrt(2*g*JumpHeight) [observed arithmetic].
  [inferred] the impulse happens on the first Jumping step; the next step sees deficit <= 0 and sets the done flag.

State machine [observed]: FUN_145d13f00 runs once per step. Transition table at 0x14a6f1350: 19 rows (current state) x 19 ints;
  column i = target state if event i is true (18 = none). Events are tested in index order 0..17; first true one wins,
  and the target must be enabled (SetStateEnabled table at hum+0xa4b). Event conditions are in FUN_145d12bb0.
  State ids = Enum.HumanoidStateType (0 FallingDown, 1 Ragdoll, 2 GettingUp, 3 Jumping, 4 Swimming, 5 Freefall, 6 Flying,
  7 Landed, 8 Running, 10 RunningNoPhysics, 11 StrafingNoPhysics, 12 Climbing, 13 Seated, 14 PlatformStanding, 15 Dead,
  16 Physics, 18 None; 9 is non-public). setState maps 10/11 -> 8.
  Events: 0,1 death; 2 jump (below); 3/4 Sit on/off (hum+0x1f7); 5/6 PlatformStand on/off (hum+0x1f5);
  7 root up.y < 0.7 (0x149e4f45c) -> FallingDown; 8 up.y > 0.9 (0x149e4e174); 9/10 climbable found/lost;
  11 no floor; 12 NoFloorTimer > 0.125 (0x149e54228); 13 floor present AND vertical velocity relative to floor
  (FUN_145d156e0().y) <= 0; 14 state+9 "jump done" flag; 15 countdown state+0xc <= 0; 16 swim; 17 leave swim.
  Relevant rows: Running(8): 2->Jumping, 7->FallingDown, 9->Climbing, 12->Freefall.
                 Landed(7): 7->FallingDown, 12->Freefall, 15->Running. (no jump column: cannot jump while Landed)
                 Jumping(3): 11->Freefall, 12->Freefall, 14->Freefall, 15->Freefall.
                 Freefall(5): 9->Climbing, 13->Landed, 16->Swimming. (cannot jump from Freefall)
  States that can take the jump event (column 2 = 3): Swimming 4, Running 8, 9, RunningNoPhysics 10, StrafingNoPhysics 11,
  Climbing 12, Seated 13, PlatformStanding 14. Ragdoll(1) uses the jump event to go to GettingUp. [observed]
Jump event condition (event 2, also FUN_145d131d0) [observed]:
  no if root part flag byte +0x1be bit0 set, or some network-ownership check fails; no if hum flag (+0xf1 of floor result) and Swimming;
  Seated: after NoFloorTimer > 0.13 and no seat weld, Jump pressed -> unseat and return false;
  if NoFloorTimer > 0.13 (0x14a6f1ff0) and state in {8,9,10,11,14} -> false  (this is the 0.13 s the user measured);
  Climbing needs a climbable; floor normal n = current floor normal (or a fallback vector if no floor);
  allowed if (n.y > cos(MaxSlopeAngle) OR state not in {Running, RunningNoPhysics}) AND Jump (hum+0x1f4) AND v > 0.
Timers [observed]: each step (FUN_145d16430, dt = param_2): state+0x10 += dt (NoFloorTimer), state+0xc -= dt (countdown).
  setState copies state+0x10, +0xa, +0xb from the old state object to the new one, so NoFloorTimer survives state changes.
  The only other store to +0x10 found is at 0x145d129ea [inferred: the reset to 0 when a floor is found, not checked].
Effective coyote time [inferred]: event 12 (timer > 0.125) puts Running/Landed into Freefall; jump is event 2 (tested
  first) and stays allowed up to 0.13, so the usable window is ~0.125 s: at 60 Hz the Freefall switch comes on the step after
  the timer passes 0.125. In-game ~0.13 s fits this.
Landed -> Running: when countdown state+0xc <= 0; the starting value of +0xc for Landed is [unknown] (set in the state
  constructor FUN_145d13620 / per-state init, not decompiled).
Running -> Freefall: NoFloorTimer > 0.125 s (not the instant no-floor event 11, which only Jumping uses) [observed].
Freefall -> Landed: floor present and relative vertical velocity <= 0 [observed].
Jumping -> Freefall: as soon as the jump-done flag is set, the floor is lost, or the timer is > 0.125 [observed].

## Next leads
- 0x145d129ea: confirm it resets NoFloorTimer when a floor is found (and what counts as "found": floorPart != null only,
  or also a distance check against hip height).
- FUN_145d13620 (state factory): initial state+0xc countdown for Landed (Landed->Running delay) and Jumping.
- FUN_140b44d10 (world raycast): check whether a ray that starts inside a part ignores it (wallhops).
- FUN_140b195d0: confirm what picks m = 1.5 vs 1.1.
- Order in which the batched ray callbacks fire (decides which of the centre/+-1 rays supplies the floor part).
