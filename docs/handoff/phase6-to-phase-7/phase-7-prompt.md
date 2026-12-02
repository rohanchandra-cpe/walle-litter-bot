# Start prompt: Phase 7, evaluation against the KPI framework

Paste everything below the line into a new Claude Code session opened in the repository.

---

You are starting **Phase 7 (evaluation)** of the WALL-E project in this repository. Work with
me (the user, Rohan) as the project owner. I run the real robot. My project partner is Aya.

**Phase 7 has changed.** `ROADMAP.md` still describes it as "Stretch: metrics and LLM
judge": metrics we would invent ourselves, plus an LLM judge that scores the agent. **Drop
both.** Phase 7 is now:

- evaluating WALL-E against the metrics in the evaluation document my partner wrote;
- building the Python code and tests we need to collect and score those experiments.

The phase has to be redefined in `ROADMAP.md` before any code is written. You do that with
me in plan mode (below).

## The guide: the evaluation framework document

**`/Users/rohanchandra/Desktop/JHU Masters/Embodied_AI/Final Project/WALL-E Evaluation Framework and KPIs.docx.pdf`**
(5 pages, outside the repository). Read all of it before anything else. It is the authority
for this phase:
- what is measured, and how each KPI is computed;
- what the numerators and denominators are;
- how outcomes are coded, and which records must exist.

Where it disagrees with `ROADMAP.md`, the old Phase 7 text, or your own ideas, **the
document wins**. Where it is silent or ambiguous, ask me. Don't fill the gap with your own
metric. Don't add KPIs it doesn't define, and don't drop any that it does.

Ask me whether to copy it into the repository (for example `docs/eval/`) so later sessions
and the code can refer to it. Don't copy it without asking: it's my partner's document.

A summary, so you know what to look for. The document itself is the reference:

1. **Three evaluations.**
   - **Controlled components (RQ1–RQ3, `walle-pilot/`):** straight-motion endpoint error
     (timed vs encoder, paired blocks, ≤ 5 cm forward and lateral); heading error (wheel-only
     vs EKF on the same turn, ≤ 10°, wrapped error, unwrapped yaw kept); ranging (HC-SR04 vs
     monocular depth, within 15% of reference, descriptive only).
   - **Park inspection mission (`walle-app/`):** a scorecard of 7 KPIs:
     - route completion;
     - required stop coverage;
     - obstacle detection recall;
     - autonomous obstacle clearance;
     - false-alarm segment rate;
     - litter classification;
     - bin status accuracy.

     Each has a defined numerator and denominator. Blocked stops, contacts, interventions
     and unscorable events are reported separately.
   - **Sim-to-real:** matched scenarios (a match ID) run in Gazebo and on hardware. Report
     the hardware-minus-Gazebo gap in cm or degrees, and success differences in percentage
     points.
2. **Execution mode on every run:** fixed script, route follower or ROSA agent. Claims about
   natural-language execution need the actual prompt, the tool trace and the observed outcome.
3. **Outcome codes:** pass, fail, not reached, unscorable, not applicable.
   - Unreached stops, litter and bin checks stay in the denominators.
   - Obstacle measures count only approaches that were entered.
   - One final output per opportunity. Conflicting reports with no final one score as a
     failure, and the conflict is recorded.
   - Unmatched reports are logged separately.
4. **Three records** (section 5 lists their required fields): a **scenario manifest**
   (frozen before the runs), a **run record**, and **event records**.
5. **Freeze before collecting:** the scenario manifest, scoring rules, tolerances and
   software revisions. The pilot firmware (open loop) and today's firmware (closed-loop PI
   since 2026-11-18) are **distinct configurations**.
6. **Independent references:**
   - In sim: Gazebo world pose and scenario truth.
   - On hardware: tape, an angle reference, overhead video or ground-truth photos.
   - Simulator truth stays out of the decision path unless the condition says it is used.
7. **Statistics:**
   - RQ1/RQ2: paired mean differences, two-sided 95% intervals, d_z, and Holm if the
     one-sided tests are reported.
   - Missions: per-run scores and the number of runs alongside the pooled totals.
   - Small samples are reported descriptively.
8. **Scoring check:** Aya scores against the frozen manifest, and I independently review the
   ambiguous events, blocked stops and contacts.
   - Original scores are kept, and every reconciled decision is logged with its evidence.
   - Every numerator must be bounded by its denominator.
   - Rule revisions mean rescoring the affected runs.
9. **The worked example** on page 3 must come out exactly as the document says. Make it a
   unit test.

## First, orient yourself

1. **Read the project docs.** Follow the "Start of every session" steps in `CLAUDE.md`.
   - **`ROADMAP.md`:** all of it, especially Phase 7 and the decision log.
   - **The latest `LEDGER.md` entries:** the last ones, dated 2026-11-24 and 2026-11-25,
     cover the robot acceptance runs, the servo recalibration, run reviews and the
     two-launch / Ctrl+C fix.
   - **`walle-pilot/README.md`:** the RQ1–RQ3 study.
   - **`walle-sim/README.md`:** the sim harness, its RQ worlds and the park checks.
   - **`walle-app/README.md`:** the application.
2. **Branch.**
   - Phase 6 is merged to `main` (PR #14, `a3e45eb`).
   - Cut **`walle-phase-7`** from `origin/main`.
   - **Run `git status -sb` right before every commit.** I sometimes switch branches between
     your turns.
3. **Ask me about Phase 6's open robot boxes.** Two "Done when" boxes are still unticked:
   each prompt works on the robot, and the history answers match the store, checked with
   `agent/facts.py`. I've been running the acceptance prompts. Ask whether they're done
   before you build on Phase 6 as finished.
4. **Enter plan mode before writing any Phase 7 code** (`CLAUDE.md` working rule).
   - Read the code listed below, map each KPI and record onto it, and settle the open
     decisions with me.
   - Then **rewrite Phase 7 in `ROADMAP.md`**: its title, work, "Done when" and open
     decisions, following the document. Remove the LLM judge and the self-chosen metrics.
     The roadmap's header line ("Metrics and an LLM judge are stretch goals") and the status
     table change too.
   - The ledger entry recording this scope change comes first, per the working rules. I have
     already agreed to the change; quote this request in it.
   - When I approve the plan, copy it to `docs/plans/phase-7-plan.md`.

## The code and data you are building on

### Controlled components: `walle-pilot/` (FROZEN study)

- **Analysis:** `walle-pilot/pilot/analyze.py` already does much of section 2:
  - paired one-sided t-tests, two-sided 95% intervals, d_z, a sign-flip test and Holm;
  - RQ3 described descriptively;
  - the trial accounting: last attempt counts, external invalidations, failures kept.
  - Output: `walle-pilot/data/results/pilot_summary.{md,json}`.
  - Check it against the document. The baseline numbers on page 1 (−0.80 cm [−1.84, +0.24];
    +1.73° [−2.82, +6.29]) should come out of it.
- **Data:** `walle-pilot/data/logs/` (`motion_log.csv`, `session_log.csv`,
  `gt_repeatability.csv`, …), `data/bags/`, `data/manifests/session_1.json`,
  `data/schedule/`.
  - The document says there were **zero physical ranging placements**.
  - It flags two clockwise turns with questionable references, and only 2 of 5 turn bags
    with pre-command samples on all four streams.
- **Sim:** `walle-sim/harness/sim_trials.py` has `rq1`, `rq2`, `rq3`, `motion`, `range` and
  `analyze`. The worlds are `rq1_lane`, `rq2_protractor`, `rq3_ranging(_dim)` and
  `motion_area`, and the hardware profiles are in `walle-sim/README.md`.
- **Frozen, do not change:** `walle-pilot/config/pilot.yaml`, `walle-pilot/pilot/`,
  `walle-pilot/data/schedule/`, the logs under `walle-pilot/data/` (append-only), and the
  depth calibration.
  - New evaluation code goes in **new files** that import or read these, read-only.
  - If new component runs are needed, for example the 5-run sim-to-real straight-motion
    feasibility test or new ranging placements, ask me how they're recorded. They must not
    change the study's logs or its behavior.

### Park inspection mission: `walle-app/`

Each route run writes `walle-app/results/route/<run_id>/`:

| File | Holds | KPI use |
|---|---|---|
| `summary.json` | `status` (done / blocked / aborted / stopped), `reason`, `kind` (route / trip / look), `scenario`, `trip_bin`, `sides_done`, `bins`, `obstacles`, `distance_m`, start/end poses, guard events (`estimate_jumps`, `sensor_gaps`, `pico_restarts_s`, `holds`), and an `events` list (per bin: centering, photo, detections, `bin_check`) | route completion, stop coverage, the run record |
| `bin_checks.json` | per bin: `outcome` (overflowing / litter / clean), `overflow_level` 0–3, `on_top_count`, `litter_count`, `method` | bin status accuracy |
| `detections.json` | every detection per photo, dropped ones included | litter classification, unmatched reports |
| `obstacles.json` | corner looks per side (items, positions, distances), sonar triggers, detours, passed / `blocked` | obstacle recall, clearance, false-alarm segments |
| `trajectory.csv` | pose over time with state and corner | stop zones, segment times |
| `layout.json` | the layout the follower was told | expected positions |
| `photos/` | bin centering, level, up, side looks | evidence links |
| `run_review.json` | my truth per bin, plus `leave_out` (keeps a run out of the store) | hardware reference (partial) |

Also:
- `results/route/robot_runs.csv`: one row per robot run, with tape-measured end error when
  measured.
- **Scoring tools today:**
  - `detect/replay_bin_checks.py --truth` (bin verdicts against truth);
  - `detect/replay_obstacles.py --truth`;
  - `walle-sim/harness/sim_trials.py` `route-check` / `bin-check` / `trip-check` /
    `look-check`;
  - `obstacle_trials.py` (10 cases);
  - `agent_trials.py` (`make sim-agent-check`, which logs the agent's tool calls per turn).
- **Sim truth:** `/sim/ground_truth`, and `walle-sim/worlds/generated/park_info.yaml`
  written at launch.
- **Scenarios:** `walle-app/config/park.yaml` and `config/scenarios/`; `park.py` turns them
  into a layout.

**Gaps against the document. Confirm these and plan them; there may be more:**
- **Commit and firmware in the run record.** Runs don't record the git commit or the
  firmware / sim profile. The document requires both.
- **Operator and scorer.** Not recorded either. Neither are interventions, takeovers or
  contacts: no file says whether a person touched the robot or it hit something. On the
  robot, only a person can record these.
- **No defined stop zones.** "Marked-zone and stopping criteria" and approach/exit
  boundaries aren't defined anywhere. The manifest must define them, and the scorer must
  check them from `trajectory.csv` (sim truth pose in sim).
- **Agent evidence.** The ROSA agent's prompt, tool trace and final answer are **not
  saved** on robot runs: they only go to the terminal. `agent_trials.py` keeps a call log in
  sim. The document requires prompt, tool trace and outcome for natural-language claims.
- **Litter IDs.** Staged litter items don't have IDs, and there's no rule matching a
  detection to a physical item. `run_review.json` truth is free text.
- **Sim detection uses truth.** In sim the detector is a ground-truth stand-in
  (`detect/sim_truth.py`), because YOLO-World sees nothing in Gazebo. That puts simulator
  truth in the decision path. The document allows it only when the condition says so
  explicitly. Plan how sim results are labelled. This affects whether sim-to-real detection
  and classification comparisons mean anything.
- **Old runs.** Existing runs were never scored against a frozen manifest. Whether any of
  them count (probably as shakedown or pilot evidence, not evaluation runs) is my decision.
  Ask me.

## What to build (refine in plan mode)

New Python files for **collecting** and **scoring** experiments against the document,
following the repo conventions: settings in YAML under `config/`, results as CSV/JSON under
`results/` or `data/`. A layout to start from; propose your own if it's better:
- **Scenario manifests** (YAML), and a loader/validator that checks every section 5 field.
  The first one is the "mission comparison" of section 4: one fixed four-bin layout, a staged
  obstacle, a clear approach, labelled litter, labelled bin states.
- **A run record** written for every evaluation run (sim and robot):
  - the fields listed in section 5;
  - the commit, read from git;
  - the configuration (firmware or sim profile);
  - the execution mode;
  - the operator.
- **Event records:** the scorer turns a run folder plus its manifest into event records.
  Outcome codes come from the document.
- **Robot-only facts:** a small prompt or CLI where a person records contacts,
  interventions, takeovers and item truth after a robot run.
- **Agent trace.** The ROSA agent saves its prompt, tool calls and answer with the run it
  started. The route follower's guards and stop paths must not change.
- **The mission scorecard:** per run and pooled, Gazebo vs hardware in the section 5
  template, with failure reasons and evidence gaps.
- **Component tables:** RQ1–RQ3 by domain, plus the hardware-minus-Gazebo gap, reading
  `walle-pilot/` data **read-only**.
- **A pre-run check** (section 5): scene vs manifest, references readable, required topics
  publishing before motion.
- **A reconciliation log:** keeps Aya's original scores and every reconciled decision with
  its evidence. Rescoring after a rule revision is reproducible.
- **Unit tests in `walle-app/tests/`** (for example `test_eval_*.py`), covering:
  - every KPI's numerator and denominator;
  - the outcome codes, unreached items staying in the denominators, and duplicate or
    conflicting reports;
  - numerator ≤ denominator;
  - **the page 3 worked example, exactly**;
  - the paired statistics, checked against `analyze.py` on the pilot data.
- **One headless command in sim** that runs the frozen mission scenario N times and writes
  the scorecard, like `make sim-obstacle-check`.

## Open decisions to settle in plan mode

Recommend an option for each, and record the outcomes in the `ROADMAP.md` decision log.
1. **The new Phase 7 "Done when".** For example: scorer and tests done; sim scorecard from a
   one-command run; a frozen manifest; N robot mission runs scored by Aya and reviewed by
   me; the sim-to-real tables. How many runs per domain? The document suggests 5 straight
   runs per domain for the component feasibility test.
2. **Where the evaluation code lives:** `walle-app/eval/`, or a top-level `eval/` since it
   spans `walle-pilot/` and `walle-app/`.
3. **Stop zones and approach/exit boundaries:** how they're defined in the manifest, and how
   the scorer checks them, in sim and on the robot.
4. **Matching reports to physical items:** item IDs and positions, the association rule
   (ID, position tolerance, or image), and "final" output when a run reports an item more
   than once.
5. **The hardware reference method** for each KPI: tape, overhead video, ground-truth
   photos. What I have to do at each robot run, kept short enough that I'll actually do it.
6. **Sim detection with truth:** how the sim scorecard is labelled, and which
   sim-to-real comparisons are valid because of it.
7. **New component runs:** whether to run the 5+5 straight-motion feasibility test (sim and
   robot, current closed-loop firmware as its own configuration), and the physical RQ3
   placements the study never collected. How they're logged without touching the frozen
   logs.
8. **Which existing runs, if any, count:** the pilot session, the Phase 4–6 robot runs.

## How to work

- **Sim first,** with a headless one-command check that reports pass/fail or the scorecard.
  A phase is done only after I've run it on the real robot.
- **Robot safety:**
  - every motion still goes through the follower's `send()` (its guards) and keeps Ctrl+C;
  - the Pico stops 500 ms after the last `/pico/cmd_vel`; don't remove that watchdog;
  - an agent must never be the only way to stop the robot.
- **Robot conditions:**
  - Never recreate only the `walle-pilot` container; use `make down && make up`.
  - Run exactly one `make launch`: two launches gave two EKFs and the robot ran off the mat.
    The follower now refuses to drive when it sees that.
  - Ollama runs on the host. Don't run Ollama-heavy work (detector evals, the agent bench)
    while I drive.
- **Tests:** run them on the host (Python 3.13) and in the containers (3.10):
  `python3 -m unittest discover -s walle-app/tests`. There are 170 today; some skip on the
  host.
- **Ledger and roadmap:** add a `LEDGER.md` entry before ending any turn that changed files:
  what was verified and how, what wasn't, and any scope drift. Tick the `ROADMAP.md` boxes
  as they are met.
- **Git:**
  - Don't commit or push unless I ask, and check the branch right before committing. `gh`
    is not installed; I open PRs in the browser.
  - Ask me before committing `docs/handoff/phase6-to-phase-7/` (this prompt) or
    `walle-app/data/photos/_props.jpg`.
  - Never commit the 340 MB CLIP copies (`weights/`, `walle-app/weights/`,
    `walle-pilot/weights/`), `.DS_Store`, `.vscode/`, the `.sqlite` stores, or
    `wifi_config.h`.
