# Measured in Roblox Studio

> **Update 2026-12-16:** these older bench numbers were measured on the player's own character, which stutters when driven from the server. The full re-measurement on a plain R6 NPC is in `studio/physics_suite.lua`, `docs/roblox_foundations.txt` section 12b and the `_r6` keys of `data/measured.json` (for example the ledge climb is 9.50 forward / 9.25 sideways there, not 9.75).

`docs/roblox_foundations.txt` holds documented and calculated numbers. This file holds numbers a bot **measured** in a real Roblox Studio play session on 2026-12-15, using `studio/bot_bench.lua` and `studio/measure.lua`. The values are stored in `data/measured.json`, which entries cite.

## Method

- **Rigs:** R6 and R15 NPCs made with `Players:CreateHumanoidModelFromDescription` from a default `HumanoidDescription`.
- **Character settings:** the StarterPlayer defaults (UseJumpPower false, JumpHeight 7.2, WalkSpeed 16), with Workspace.Gravity 196.2.
- **Network:** each NPC is owned by the server (`SetNetworkOwner(nil)`), so there is no network delay.
- **Inputs:** `Humanoid:Move` and `Humanoid.Jump`, set once per Heartbeat (about 60 times a second). Physics runs at 240 Hz.
- **Stage:** plain anchored Plastic parts, far from anything else in the place.
- **Clear:** standing on the goal part.
- **Fail:** falling 25 studs below the start, touching a kill part, or running out of time.

The bot holds inputs perfectly, but it only changes them 60 times a second. It does not use shift lock, camera flicks, wallhops or glitches, and its in-air steering follows four headings. **Its limits are a floor for what skilled players do, not a ceiling.**

## Basic movement

| Measure | R6 | R15 | Calculated value (foundations file) |
|---|---|---|---|
| Root rise of a jump | 7.31 | 7.30 | JumpHeight 7.2 |
| Air time, flat jump | 0.534 s | 0.531 s | 0.54 s |
| Root travel, flat running jump | 8.50 | 8.50 | 8.7 |
| Time from standing to 15.5 studs/s | 0.069 s | 0.047 s | (not documented) |
| Slide after releasing forward | 0.12 | 0.09 | (not documented) |
| Latest take-off: root past the edge | 1.81 | 1.94 | (not documented) |
| Highest ledge reached by jumping into it | 9.75 | 9.0 | (not documented) |

**Notes on the table:**

- **Acceleration is almost instant.** Walking speed is reached within a few frames, and stopping is almost instant on plastic.
- **The latest take-off is past the edge.** You can still jump while the character's centre is nearly 2 studs past the edge, because the legs and body are still on the part. This is the "jump at the very edge" grace.
- **You can reach ledges higher than the jump rise.** Jumping into a ledge gets you onto ones 2 to 2.5 studs higher than the 7.3 stud rise, because the body is carried up the edge.

## Long jumps (straight, hold forward)

For each gap, the bot made 30 tries. The take-off point was random, between 0.75 and 2 studs past the edge (root position).

| Gap (studs, edge to edge) | 9 | 9.5 | 10 | 10.25 | 10.5 | 10.75 | 11 | 11.25 | 11.5 | 11.75 | 12 | 12.25 | 12.5 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| R6 clears / 30 | 29 | 29 | 29 | 29 | 28 | 23 | 16 | 9 | 6 | 0 | 0 | 0 | 0 |
| R15 clears / 30 | 29 | 28 | 28 | 30 | 28 | 23 | 19 | 8 | 4 | 2 | 4 | 2 | 0 |

**What the table shows:**

- **Reliable limit:** about 10.25 to 10.5 studs (9 clears in 10 or better).
- **Longest clears:** R6 11.5 and R15 12.25. They are rare.
- **Most long clears are climbs.** Above about 10.25 studs, most clears reach the landing below its top and are carried up its side.
- **The short-gap failures were walk-offs.** The few failures at 9 to 10 studs were take-offs drawn past the latest take-off point, so the bot walked off the edge.
- **Players do better than this bot.** Community difficulty lists rate gaps up to about 13 studs as possible (`obstacles.long_jump`).

## Wraparounds and stickouts

The bot searched controller settings with a cross-entropy method: 150 tries per size, keeping the successes and searching around them for the next size.

| Setup | Largest cleared | Success at that size | Next size |
|---|---|---|---|
| Wraparound, no stickout (wall thickness) | R6 8, R15 8 | 2 / 150 and 4 / 150 | 8.5: none |
| Stickout around a 1 stud wall | R6 3, R15 3 | 1 / 150 and 5 / 150 | 3.5: none |

**Compared with community ratings:**

- Community lists rate wraps up to about 12 and stickouts of 4 and more (`obstacles.wraparound`, `obstacles.stickout`).
- The gap comes from better steering by players, from techniques the bot does not use, and possibly from the community measuring "wrap size" differently. Which of these matters, and how much, is not known.

## Practice stages

`practice/stages` holds 79 generated stages (52 train, 27 test). The first Studio session (2026-12-15) finished all 27 test stages and 21 of the 52 train stages before Studio closed: the bot found solutions for 25 of 27 test stages (R15), and for 20 train stages with R15 and 19 with R6. The other 31 train stages have a plan but no bot solution yet; re-run the queue (see `studio/README.md`) to fill them in. The simulator's landing margin, fitted on 430 recorded R15 runs, is 0.625 studs and agrees with Studio on 366 of them (85%); most disagreements are on jumps down, corners and hurdles. `practice/runs` holds the recorded attempts. Run `python -I practice/evaluate.py --baseline` for the solved counts per obstacle, and `--sim-agreement` for how well `practice/sim.py` matches Studio.

## Reproducing

See `studio/README.md`. The measurement helpers in `studio/measure.lua` (`basics`, `latestJump`, `ledge`, `longJump`, `wrapLimit`) return the tables above. Results vary slightly from run to run, because take-off timing falls on 60 Hz frames.
