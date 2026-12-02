# Session summary: Phase 6, the WALL-E ROSA agent (2026-11-23 to 2026-11-29)

Paste this into a new session (or use it as the `/compact` instruction) to carry over what
this session did. The durable record is `LEDGER.md` (entries 2026-11-23 to 2026-11-29). This
is the short version.

---

You are continuing work on the WALL-E repository (`walle-litter-bot`). Read `CLAUDE.md`,
`ROADMAP.md` and the latest `LEDGER.md` entries first. What happened in the previous
session:

**Branch.**
- **Phase 6:** built on `walle-phase-6`, committed as **`16dc16d`**, and merged to `main` in
  **PR #14** (`a3e45eb`).
- **Phase 7:** no branch yet. Cut `walle-phase-7` from `origin/main`.
- **Still uncommitted, on purpose:**
  - this folder, `docs/handoff/phase6-to-phase-7/` (the Phase 7 prompt and this summary);
  - the `LEDGER.md` entry dated 2026-11-29;
  - `walle-app/data/photos/_props.jpg`;
  - the three 340 MB CLIP weight copies (`weights/`, `walle-app/weights/`,
    `walle-pilot/weights/`), which must never be committed;
  - `.DS_Store` and `.vscode/`.

  Ask the user before committing any of these.
- **Phase 6 is not closed.** The sim box is ticked. Two robot boxes are still open: each
  prompt works on the robot, and the history answers match the robot store
  (`agent/facts.py`). The user has been running the acceptance prompts and reports they're
  going well. Ask them before ticking.

**Decisions** (ROADMAP decision log, 2026-11-23; plan `docs/plans/phase-6-plan.md`):
- **LLM: `qwen3.5:4b`** on local Ollama. Model test (`agent/bench.py`: stubbed motion,
  fixture store, 6 prompts × 5):

  | Model | Tool + args | Facts | Median | Max |
  |---|---|---|---|---|
  | 4B | 30/30 | 30/30 | 13.8 s | 17.8 s |
  | `qwen3.5:9b` | 30/30 | 25/30 | 18.9 s | 31.6 s |

  The 9B gave an empty answer to every route prompt.
- **Approval:**
  - One `[APPROVAL NEEDED]` per motion tool call, covering the whole run.
  - Ctrl+C, the Pico watchdog and the follower's guards are all kept.
  - `--auto-approve` works only when `/sim/ground_truth` is published.
  - ROSA's ~50 built-in tools are removed (`WalleROSA._get_tools`). ROSA's `blacklist`
    filters ROS names, not tools, and `ros2_topic_pub` could have bypassed the follower.
- **The route:** the follower runs as a subprocess (`--no-measure`), the tool blocks until
  it ends, and the output is passed through prefixed `[route]`. The agent gets a digest of
  the run files.
- **"Check Bin N" is a partial route** (`--trip-bin N`): the shorter way to the bin and back
  the same way.
  - Bin 1: no driving.
  - Bin 4: side 4, driven clockwise.
  - Obstacle handling runs on every leg, and detours stay inside the square.
- **`look_ahead`** (`--look-only`): one photo tilted down, no driving. On the robot it
  assumes the robot is at the start pose.
- **Grounding:** history answers come only from store queries. The code adds the store's
  name, run count and last run, plus the limits. Item counts are passed as `{label: count}`,
  so the model copies them instead of counting.

**What was built:**
- **`walle-app/agent/`:**
  - `walle_agent.py`: the agent;
  - `walle_tools.py`: motion tools `run_route`, `check_bin`, `look_ahead`, `stop_robot`, and
    memory tools `most_seen_objects`, `bin_overflow_history`, `recycling_report`,
    `report_obstacles`, `last_bin_check`, `recent_runs`, `recall_memory`;
  - `runner.py`: the follower subprocess and the digests;
  - `fixture_store.py`, `bench.py` and `facts.py`;
  - settings in `config/agent.yaml`.
- **Follower and route code:**
  - `route_geometry.py`: `build_trip`, `build_look`;
  - `obstacle.py`: an `inside` sign for clockwise detours;
  - `route_follower.py`: `--trip-bin` and `--look-only`, run kinds `trip` and `look`.
- **Memory:**
  - `store.bin_check_items()`;
  - a per-run **`run_review.json` `{"leave_out": why}`**, which `import_runs.py` skips.
    Reviewed runs stay on disk as written.
- **Sim:**
  - `make sim-agent-check` (`walle-sim/harness/agent_trials.py`);
  - `make sim-trip-check BIN=n`, `make sim-look-check`;
  - 6 clockwise cases in `sim-obstacle-check` (`CW=0|only`).
- **Tests:** `test_agent.py`, `test_trip.py`, `test_stop_paths.py`. **170 tests** in
  `walle-pilot`.

**Robot work and fixes:**
- **The robot didn't move at first.** The 9 V batteries weren't seated properly; the user
  fixed them. The servo readback had already shown that the Pico was getting every command.
- **The camera tilt had slipped** about 7° low during the Phase 5 robot runs. Items on top
  of the bins were dropped as "floating".
  - The user's phone level wasn't sensitive enough, so `servo.yaml` was **recalibrated from
    the photos** in two fits. The second one is in use: level 1531 µs, −11.1 µs/deg (15° up
    = 1364 µs), min −17°, max 45°.
  - On the robot, the up look measured +13.9° from the photos.
  - The corner look's −15° is now 1698 µs. Phase 5 used 1725 µs, so watch the obstacle
    distances.
- **Two faulty runs are left out of the robot store:** `20261125_021609` (a lap) and
  `20261125_023758` (a trip). Their `run_review.json` files hold the user's truth.
  `robot.sqlite` now has 24 runs.
- **"Check Bin 1" is right on the robot** (`20261125_031458`): overflowing, 2 items on top.
  The grey plastic bag was labelled `paper_towel`, a known label limit.
- **A lap ran off the mat** (`20261125_200224`).
  - **Cause:** two `pilot.launch.py` were running, so two EKFs published different poses.
    The follower now **refuses to drive** when it sees more than one publisher on the
    odometry or EKF topics (it watches for 3 s).
  - **Ctrl+C reached the follower twice and crashed its stop.** Fixes:
    - the runner no longer repeats a terminal Ctrl+C;
    - the follower ignores further Ctrl+C presses while it stops the robot;
    - a backup zero command follows.

    Tested in the unit tests and twice in sim. Not yet tested on the robot.
- **Phase 6 sim result: `make sim-agent-check` passed 15/15** (2026-11-23). The history
  prompts passed 12/12 on the fixture store, and the route, Bin 1 and look cases all passed
  against the world.

**Phase 7, redefined (user, 2026-11-29):**
- The roadmap's "metrics and LLM judge" is **dropped**. Phase 7 now follows Aya's document,
  **"WALL-E Evaluation Framework and KPIs"**:
  `/Users/rohanchandra/Desktop/JHU Masters/Embodied_AI/Final Project/WALL-E Evaluation Framework and KPIs.docx.pdf`
  (outside the repository). It covers:
  - the RQ1–RQ3 component KPIs;
  - a 7-KPI park mission scorecard;
  - sim-to-real matched runs;
  - outcome codes, and the scenario, run and event records.
- New Python code and tests will collect and score experiments against it.
- The start prompt is in this folder: **`phase-7-prompt.md`**. It lists:
  - what today's run files cover;
  - the gaps: runs record no commit, firmware or operator; no contacts or interventions; no
    stop zones; no agent trace saved on robot runs; no litter IDs; sim detection uses
    ground truth;
  - eight open decisions for plan mode.
- `ROADMAP.md` hasn't been edited yet. The Phase 7 session rewrites Phase 7 with the user in
  plan mode.

**Run files, for evaluation** (each run: `walle-app/results/route/<run_id>/`):
- `summary.json`, `trajectory.csv`, `bin_checks.json`, `detections.json`, `obstacles.json`,
  `layout.json`, `photos/`, and `run_review.json` when reviewed;
- across runs, `results/route/robot_runs.csv`;
- scoring tools: `detect/replay_bin_checks.py --truth`, `detect/replay_obstacles.py --truth`,
  and `agent/facts.py`, which prints the history answers from the store.
- The ROSA conversation isn't saved: copy it from the terminal.

**Robot conditions to remember:**
- Run exactly one `make launch`. For a clean start, use `make down && make up`, which also
  clears stale `/pico_pilot` participants.
- Restart the agent after the store is rebuilt.
- Never recreate only the `walle-pilot` container.
- Don't run Ollama-heavy work while the user drives.
