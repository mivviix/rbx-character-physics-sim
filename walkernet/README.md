# walkernet: imitation-learning walker for the rbxchar sim (proof of concept)

Contract: `SPEC.md`. Pipeline (all CPU work in <= 5 niced processes, training on the GPU):
1. Planner: `~/.config/vkBasalt-overlay/patches/plan-gen` (source `plan-gen.cpp` beside it; g++ line in its header).
   `plan-gen --dump f.bin` prints a fixture as text; `plan-gen` reads scenes on stdin (start/goal/part/end) and prints waypoints.
2. Courses (scratch dir `/tmp/claude-1000/s/346347502344/scratchpad/walkernet`, tmpfs):
   `python3 walkernet/courses.py build --procedural 900 --jobs 4`  -> courses.pkl (fixtures + procedural obbies with planner paths; eval = 6 fixtures + seeds 100000..100099)
   `uv run --extra train python walkernet/validate.py`  -> keep only courses the expert can solve once (plans can use tricks the sim does not reproduce)
3. Train: `uv run --extra train python walkernet/train.py --hours 0.25` (DAgger, resumable, `--fresh` restarts; logs one line per iteration to the console and `run/log.txt`;
   exports `out/walker-net.bin`, copies it to `~/.config/vkBasalt-overlay/walker-net.bin`, writes `out/parity.bin`).
4. Eval: `uv run --extra train python walkernet/eval.py --modes baseline,net,expert` (held-out courses; success rate + mean time of successes).
Files: `contract.py` (the contract), `simenv.py` (sim env + tracker noise), `expert.py` (search expert + scripted baseline), `episode.py`, `nn.py` (WNET io, numpy forward, parity writer), `workers.py`.
