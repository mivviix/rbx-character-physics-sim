# Training plan: a net walker that does everything the Auto walker does, and more

Status 2026-12-16: proof of concept only. In sim, on 27 held-out courses: expert 89%, scripted walker stand-in 47%, net (2.8k params) 10%.

## Gates, in order (each one has to pass before the next starts)
1. **Sim fidelity, per move.** Every move the walker uses has to happen in rbxchar and match your recordings: gap jump, coyote, ledge catch, truss/ladder climb, wallhop, wraparound, headhitter, ledge-grab bounce. Ground truth = game-link logs (`runs/game-*.jsonl`, exact positions and velocities). Replay the recorded inputs in the sim and compare the tracks (budget: under 0.3 studs over a jump). Wallhop is the known blocker.
2. **A real baseline.** Run the actual C++ walker (`impl::walk`) against the sim through a fake AutoHost (hold/post -> sim inputs, myHead/camera <- sim). "Beats the walker" then means beating the real code, not a stand-in.
3. **An expert for every move.** For each trick, the search expert gets macro-actions (wallhop flick timing and angle, wrap turn rate, bounce delays) and searches their parameters. That also replaces today's guessed trick numbers with fitted ones. Gate: the expert beats the C++ walker on every move's course set.
4. **Close the imitation gap** (10% vs 89% now). First diagnose: net vs expert labels per situation (run-up, press window, airborne, landing). Likely fixes: a 64-128 wide net, time-since-press / jump-held features, class weights on jump, 300k-1M labelled ticks, 10+ DAgger rounds. Gate: net within 5 points of the expert.
5. **Go past the expert.** RL fine-tune (PPO) from the imitation net; reward = reach goal, minus time, minus falls. Domain randomisation: fps 30-240, tracking noise and latency, Roblox sensitivity error, small physics jitter. Gate: beats the C++ walker on success and time, per move.
6. **Into the game.** C++ port of SPEC.md behind the Auto-tab checkbox (auto.conf `net_walker`), parity test against `out/parity.bin`, then A/B against the walker on the gym tier course with game-link logging. Failures go back in as sim courses.

## Courses and metrics
- Tiered like the gym tier course (S01-S30) plus procedural sets per move. Validate that each course is doable, and keep a fixed held-out eval set.
- Report per move: success %, mean time, falls. Overall numbers hide which move is weak.

## Speed (needed before gate 5)
The sim runs 1.5-3k substeps/s in pure Python; RL needs ~100x more. Options: a vectorised numpy batch sim, or a C++ port of humanoid.py checked against the Python one (rbxchar's tests as the oracle).
