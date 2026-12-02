# WALL-E: a low-cost park inspection rover with a ROSA agent

WALL-E is a small differential-drive rover (Raspberry Pi Pico 2 W, ESP32-CAM, HC-SR04, BNO055,
a tilting camera servo) that patrols a 1 m model park. It drives a fixed square route, checks
each trash bin for overflow and litter, detects obstacles on the path, classifies them as trash
or recycling, drives around them, stores everything it sees in a memory store, and answers
plain-language requests through a ROSA (ROS Agent) agent running on a local LLM.

The repository also holds the controlled study run on the same rover: timed vs
encoder-targeted straight motion (RQ1) and wheel-only vs EKF heading (RQ2). A third question,
ultrasonic vs monocular depth ranging (RQ3), was designed and its code is in the repository,
but we did not have time to run it, so it has no results; we keep it as future work.

## AI disclaimer

Claude Opus 5.5 was used to write the code for all parts of this project: the ROSA agent and
tools, the ROS 2 nodes and launch files, the firmware, the simulation, and the analysis
scripts. Testing in simulation was also done by AI. People also verified the system in the real
world, on the physical robot.

## Goal

Inspect a park without a person walking the route:

1. **Drive the route** (corner 1 → 2 → 3 → 4 → 1) and return within 5 cm of the start.
2. **Check every bin**: center it in the camera, tilt up, and judge it clean, litter around it,
   or overflowing (level 1–3).
3. **Detect obstacles** on the route (camera look at each corner + ultrasonic trigger), name
   them, classify them as trash or recycling, and **drive around them** or stop if there is no
   way past.
4. **Remember** every run, bin check and sighting, and **answer questions** ("Which bins overflow
   most often?", "Check Bin 4.") through a ROSA agent, with a person approving every motion.

## Hardware

| Part | Role | Notes |
|---|---|---|
| Raspberry Pi Pico 2 W | motor control, encoders, IMU, ultrasonic, servo; micro-ROS over Wi-Fi (UDP 8888) | firmware `walle-pilot/firmware/pico_pilot/`; closed-loop wheel speed (PI) since 2026-11-18 |
| TB6612FNG motor driver + 2 geared DC motors with encoders | differential drive | 4320 encoder counts per wheel turn, 6 cm wheels, 14.5 cm track |
| BNO055 IMU | heading (fused with the wheels in an EKF) | I²C on GP0/GP1 |
| HC-SR04 ultrasonic sensor | forward range, obstacle trigger | TRIG GP17, ECHO GP16 through a voltage divider (ECHO is 5 V) |
| ESP32-CAM (OV3660) | photos over HTTP (`/capture`) | firmware `walle-pilot/firmware/esp32cam_camera/` |
| FITEC FS5106B servo | tilts the camera up at bins and down at the floor | signal GP22, 50 Hz; powered from a 5–6 V buck/UBEC off the 9 V supply (never 9 V directly), common ground |
| 9 V battery supply + 5 V buck converter | motors, servo, logic | |
| Host computer | runs Docker (ROS 2 Humble), the micro-ROS Agent and Ollama | developed on an Apple Silicon Mac |
| Model park | 1 m taped square, four 27.7 × 21.1 × 29.2 cm bins, household litter items | layout in `walle-app/config/park.yaml` |

## Repository structure

```
README.md, ROADMAP.md, LEDGER.md   this file; the phase plan; the work log (what was done and verified)
Dockerfile, docker-compose.yml     robot-side containers: ROS 2 Humble + ROSA + PyTorch/YOLO-World, micro-ROS Agent
docker-compose.sim.yml, Makefile   simulator container; shortcuts for everything (`make` lists them)
walle-pilot/                       the robot base and the RQ1–RQ3 study (README.md there)
  firmware/pico_pilot/             Pico 2 W firmware (C, micro-ROS): motors, PI speed loop, encoders, IMU, sonar, servo
  firmware/esp32cam_camera/        ESP32-CAM camera server (Arduino / PlatformIO)
  odometry/                        wheel odometry node, Mover, the Module 8 odometry ROSA agent
  vision/ depth/ range/            camera, vision and depth nodes; Module 8 ROSA agents and tools
  launch/                          pilot.launch.py (odometry + EKF), vision.launch.py, depth.launch.py
  config/                          pilot.yaml (frozen study settings), ekf.yaml
  pilot/                           RQ1–RQ3 trial scripts and analysis (analyze.py)
  data/                            study logs (CSV), bag metadata, manifests, results (tables, figures)
  tools/fake_pico.py               simulated Pico for rehearsals without hardware
walle-app/                         the WALL-E application (README.md there)
  agent/                           WALL-E ROSA agent: walle_agent.py, walle_tools.py (11 tools), runner.py, bench.py
  route/                           route follower (route_follower.py) and obstacle detour logic (obstacle.py)
  detect/                          YOLO-World + VLM detector, bin check, detect_node.py, photo-set scoring
  memory/                          SQLite memory store, queries, text recall, run import
  servo/                           camera tilt calibration and test
  config/                          park.yaml, scenarios/, route.yaml, detect.yaml, memory.yaml, agent.yaml, servo.yaml
  analysis/                        app_results.py (application results table), robot_truth.yaml
  data/photos/                     labeled ESP32-CAM photo sets for the detector
  results/                         robot route runs, detector scores, agent model test, app_results.md
  tests/                           unit tests (python3 -m unittest discover -s walle-app/tests)
walle-sim/                         Gazebo simulator (README.md there)
  worlds/, urdf/, launch/          worlds (park world built from walle-app/config at launch), robot model, launch file
  nodes/                           simulated Pico bridge (same topics as the real Pico), camera server, firmware models
  harness/                         one-command checks: sim_trials.py, obstacle_trials.py, agent_trials.py
  results/                         pass/fail JSON of the sim checks (exported from the git-ignored data/)
docs/plans/                        approved plan for each phase
docs/handoff/                      start prompts and session summaries between phases
docs/eval/                         evaluation framework and KPIs (reference document)
```

## Setup

### 1. Prerequisites (host)

- **Docker Desktop** (Compose v2). The robot image is built for `linux/arm64` (Apple Silicon);
  on an Intel Mac or Windows change `--platform=linux/arm64 arm64v8/ros:humble` in `Dockerfile`
  to `linux/amd64` / `ros:humble`.
- **Ollama** on the host (not in a container), listening on port 11434.
- **Python 3** with **PyYAML** on the host, for the tests and the analysis scripts
  (`pip install pyyaml`). Everything else runs in the containers.
- To flash firmware: the **Raspberry Pi Pico VS Code extension** (Pico SDK, CMake) and
  **PlatformIO** (or the Arduino IDE with the ESP32 core) for the ESP32-CAM.

### 2. Ollama models

```bash
ollama pull qwen3.5:4b          # WALL-E agent planner and the detector's item namer (required)
ollama pull nomic-embed-text    # memory store text recall (required)
```

Optional, only for the older Module 8 agents in `walle-pilot/` and the model comparison:

```bash
ollama pull gemma4              # vision_node.py photo reader (VISION_MODEL)
ollama pull llama3.2            # default planner of odom_agent.py and depth_agent.py (OLLAMA_MODEL)
ollama pull qwen3.5:9b          # the larger model in agent/bench.py's comparison
```

The containers reach Ollama at `http://host.docker.internal:11434` (override with `OLLAMA_URL`).

Other models download on first use and are git-ignored: YOLO-World `yolov8s-worldv2.pt` and
CLIP ViT-B/32 into `walle-app/models/`. Depth Anything V2 Metric Indoor Small (Hugging Face)
is only needed for the RQ3 depth node, which is future work
(`python3 walle-pilot/depth/download_model.py`).

### 3. Wi-Fi configuration and firmware

```bash
cp walle-pilot/firmware/pico_pilot/wifi_config.example.h walle-pilot/firmware/pico_pilot/wifi_config.h
cp walle-pilot/firmware/esp32cam_camera/wifi_config.example.h walle-pilot/firmware/esp32cam_camera/wifi_config.h
```

Fill in the 2.4 GHz network name and password, and set `ROS_AGENT_IP` to the host's IP. The
real `wifi_config.h` files are git-ignored. Build `firmware/pico_pilot` with the Pico VS Code
extension and flash `build/pico_pilot.uf2` (hold BOOTSEL, copy the file). Flash the ESP32-CAM
sketch with PlatformIO (`pio run -t upload` in `firmware/esp32cam_camera/`). Details:
[`walle-pilot/README.md`](walle-pilot/README.md).

Set the camera's address in `walle-app/config/agent.yaml` (`route.camera_url`).

### 4. Containers

```bash
make build      # build the robot image (first time: long; PyTorch, ultralytics, CLIP)
make up         # start the pilot container and the micro-ROS Agent (UDP 8888)
make sim-up     # build and start the Gazebo simulator container (separate ROS domain 42)
```

All Python dependencies (ROS 2 Humble, `jpl-rosa`, `langchain-ollama`, `robot_localization`,
PyTorch CPU, `ultralytics==8.4.215`, `opencv-python==5.1.0.95`, CLIP, `transformers`, SciPy,
Matplotlib) are pinned in `Dockerfile` and `walle-sim/docker/Dockerfile`.

### 5. Memory store

The agent's history answers come from a SQLite store, which is not in git. Rebuild the robot's
store from the committed runs in `walle-app/results/route/` (Ollama must be running; it embeds
the records with `nomic-embed-text`):

```bash
make shell
python3 /workspace/walle-app/memory/import_runs.py --rebuild
```

Expected last line: `.../robot.sqlite: 37 runs added, 2 skipped; {...}`. Without this step
the agent answers history questions with "no data yet". The simulator's store
(`sim.sqlite`) fills itself as sim runs finish.

## Running in simulation

The simulator runs the same application code against a simulated Pico that speaks the same
ROS topics, in Gazebo. Run checks headless (`GUI=false`), or open the Gazebo window at
http://localhost:6080/vnc.html.

```bash
make sim-launch WORLD=park SCENARIO=mixed GUI=false PROFILE=plastic_pid   # terminal 1: the park world
make sim-route-check                                                      # terminal 2: drive one lap
```

Expected output: the follower's progress per corner and bin, then a check list and a verdict
(numbers from a real run; yours will differ slightly):

```
  [OK] run finished: done
  [OK] ends within 5 cm of the start: 1.1 cm, heading +0.9 deg
  [OK] bin_2 whole bin in frame: bearing to bin +0.2 deg, ...
  [OK] bin_2 centered: true bearing +0.2 deg, 3 looks, ...
  ...
Results: /workspace/walle-sim/data/default/route/<run_id>
PASS
```

A lap takes about 2.5 minutes. Stop the world with Ctrl+C in terminal 1 (or `make sim-down`
to stop the container). An `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` line
from ROS 2 is harmless.

Other one-command checks (each prints `[OK]`/`[FAIL]` lines and `PASS` or `FAIL`):

```bash
make sim-bin-check                 # Phase 4: servo sweep + lap, every bin judged (launch SCENARIO=mixed)
make sim-obstacle-check            # Phase 5: 10 obstacle cases, each in its own headless world
                                   #   -> "===== Phase 5 obstacle check (laps): 9 of 10 passed (need 9; ...) ====="
make sim-agent-check               # Phase 6: the agent's acceptance prompts against Gazebo
                                   #   -> "===== Phase 6 agent check: 15 of 15 passed =====", then PASS
```

The agent itself in the simulator (motion is auto-approved only when Gazebo is detected):

```bash
make sim-shell
python3 /workspace/walle-app/agent/walle_agent.py --auto-approve
```

Expected: `WALL-E agent ready: planner qwen3.5:4b, memory 'sim', motion Gazebo. Type 'quit' to exit.`

## Running on the robot

1. Lay out the park: tape the 1 m square, place the bins where `python3 walle-app/park.py`
   prints (bin 1 at (−0.622, −0.622), the others mirrored), wide face toward the square.
2. Power the robot; the Pico and the camera join the Wi-Fi.
3. Start the containers and the odometry + EKF (exactly **one** launch):

   ```bash
   make up
   make launch
   ```

   Expected: the Pico connects (`make agent-logs` shows a session) and `/odometry/filtered`
   publishes (`ros2 topic hz /odometry/filtered` in `make shell`).
4. Put the robot on corner 1 facing corner 2. In another terminal, start the agent:

   ```bash
   make shell
   python3 /workspace/walle-app/agent/walle_agent.py
   ```

   Expected: `WALL-E agent ready: planner qwen3.5:4b, memory 'robot', motion REAL ROBOT. Type 'quit' to exit.`
5. Ask it something (the answer's wording varies with the run):

   ```
   You> Run your route and check the path for any obstructions.
   [APPROVAL NEEDED] Drive one lap of the route, looking for obstacles on every side and checking bins 1-4. Takes 5-8 min. Ctrl+C stops the robot at any time. Allow? [y/N] y
   [route] ...                      (the follower's progress: corners, bins, obstacles)
   WALL-E> (a summary of the lap: status, each bin's outcome and level, each obstacle and whether it got past)
   ```

   Other prompts: "Check Bin 1 to see if it is overflowing. If it is, estimate how much.",
   "Which bins overflow most often?", "Are people generally recycling the correct objects?",
   "Where are the obstacles on the route right now?", "Is anything in front of you right now?"

**Ctrl+C stops the robot at any time.** The Pico also stops on its own 500 ms after the last
`/pico/cmd_vel`.

The route follower can also be run without the agent:

```bash
python3 /workspace/walle-app/route/route_follower.py --scenario default --camera-url http://CAMERA_IP/capture
```

It stands still 10 s (gyro bias), drives the lap, and at the end asks for the tape-measured end
offset. Each run writes `walle-app/results/route/<run_id>/` (`summary.json`, `trajectory.csv`,
`bin_checks.json`, `detections.json`, `obstacles.json`, `photos/`) and a row of
`walle-app/results/route/robot_runs.csv`.

Without the robot, `make fake` runs the launch file with a simulated Pico (`tools/fake_pico.py`).

## ROSA tools

The WALL-E agent (`walle-app/agent/walle_agent.py`, LLM `qwen3.5:4b`) has exactly these 11
tools (`walle-app/agent/walle_tools.py`). ROSA's built-in ROS tools are blacklisted, so the
model cannot publish to `/pico/cmd_vel` or any other topic itself. Every tool returns a JSON
string; history answers carry the store's name, its run count, and the limits of the data.

| Tool | What it does | Inputs | Outputs | Safety checks |
|---|---|---|---|---|
| `run_route` | Drives one full lap (1→2→3→4→1); looks for obstacles on every side and drives around them; optionally checks all four bins | `check_bins`: `"yes"` (default) / `"no"` | Run digest: status (done / blocked / aborted / stopped) and reason, minutes, end error, each bin's outcome / level / items, each obstacle (what, where, passed or blocked), run id | Person approves once per call (`[APPROVAL NEEDED] … Allow? [y/N]`); runs the route follower as a subprocess, so all its guards apply (sensor gaps stop the robot, Pico restart and estimate-jump guards, refuses to drive with a tilted camera or with two EKFs running, 30 s per-side timeout, sonar stop, `blocked` when no detour fits); Ctrl+C stops; Pico 500 ms watchdog |
| `check_bin` | Drives the shorter way to one bin's corner, checks the bin, drives back (bin 1: turns in place) | `bin`: `"1"`–`"4"` | The bin's outcome (overflowing / litter / clean), overflow level 0–3, items on top, litter around it, the previous stored check, run status | Bin number validated before anything moves; approval; same follower guards; obstacle handling on every leg; Ctrl+C |
| `look_ahead` | Tilts the camera down, takes one photo of the floor ahead, tilts back; no driving | none | Obstacles in view: label, trash/recycling, distance ahead, left/right | Approval (the camera moves); follower `--look-only` (never drives) |
| `stop_robot` | Stops the robot now | none | Stop status | Never needs approval; sends Ctrl+C to a running follower (then kills it), else publishes a zero `/pico/cmd_vel` |
| `most_seen_objects` | Most often seen objects from the memory store | `place`: `any` / `on_bin` / `around_bin` / `obstacle` | Label, category, times seen, runs seen in, last seen | Read-only store query; no motion |
| `bin_overflow_history` | How often each bin has overflowed | none | Per bin: checks judged, times overflowing, overflow %, mean and max level, times with litter, times clean | Read-only |
| `recycling_report` | Whether items end up in the right bin (trash vs recycling) | none | Correct / wrong counts overall and per bin, wrong items, litter around bins | Read-only |
| `report_obstacles` | Obstacles on the route now, from the store | none | Each obstacle: label, side, position, first/last seen, hours ago; the last run that looked | Read-only; reports the data's age instead of claiming it is current |
| `last_bin_check` | The latest stored check of one bin (no driving) | `bin`: `"1"`–`"4"` | Time, outcome, level, items on top, litter | Bin number validated; read-only |
| `recent_runs` | The robot's latest runs | none | Run id, kind, time, status, reason | Read-only |
| `recall_memory` | Free-text search of stored records when no other tool fits | `question`: text | The closest stored sentences with their times | Read-only (embeddings via `nomic-embed-text`) |

Agent-level checks: one approval per motion tool call (`config/agent.yaml` `approval.required:
true`); `--auto-approve` is refused unless `/sim/ground_truth` is published (Gazebo only);
at most 12 tool calls per prompt; `--no-motion` runs history tools only.

The older Module 8 agents in `walle-pilot/` (odometry, vision, depth and range agents with
`get_pose`, `drive_distance`, `turn`, `go_to`, `look`, `measure_distance`,
`identify_and_range`, …) are listed in [`walle-pilot/ROSA_AGENT.md`](walle-pilot/ROSA_AGENT.md);
each of their motion tools also asks a person first.

## Experiments

Every number in the report's tables can be rebuilt from raw data in this repository.

### RQ1–RQ3 controlled study (`walle-pilot/`, report Table III and figures)

- **Raw data:** `walle-pilot/data/logs/motion_log.csv` (every motion trial: commanded and
  tape-measured endpoints, headings), `session_log.csv`, `shakedown_log.csv`,
  `gt_repeatability.csv`, `double_measure.csv`; `data/manifests/session_1.json` (frozen
  configuration); `data/schedule/` (randomized trial order); `data/bags/*/metadata.yaml`.
- **Analysis:** `walle-pilot/pilot/analyze.py`: paired differences with two-sided 95%
  intervals, d_z, one-sided t and sign-flip tests with Holm correction. Its RQ3 section
  is empty ("analyzed 0" of 64 planned placements): RQ3 was not run and is future work.
- **Rerun:**

  ```bash
  make up
  make pilot-analyze
  ```

  Writes `walle-pilot/data/results/pilot_summary.md`, `pilot_summary.json`,
  `rq1_endpoint_error.png` and `rq2_heading_error.png`. Rerunning on the committed logs gives
  identical files (checked 2026-12-02).
- How the trials themselves were run: [`walle-pilot/README.md`](walle-pilot/README.md).
  Simulated versions of the experiments: `walle-sim/harness/sim_trials.py rq1|rq2` (and
  `rq3`, the future-work ranging test)
  ([`walle-sim/README.md`](walle-sim/README.md)).

### WALL-E application (`walle-app/`, report Table IV)

| Result | Raw data | Produced by |
|---|---|---|
| Route lap end error (robot) | `walle-app/results/route/robot_runs.csv` (tape-measured) and each run's `summary.json`, `trajectory.csv` | `route/route_follower.py` (each run) |
| Route lap, centering, bin checks, obstacles (sim) | `walle-sim/results/` (`route_check.json`, `obstacle_check.json`, `agent_check.json`, `sim_runs.jsonl`) | `make sim-route-check`, `sim-bin-check`, `sim-obstacle-check`, `sim-agent-check` |
| Item detection and trash/recycling (52 labeled photos) | `walle-app/data/photos/phase3/` (`shots.yaml`, `labels.yaml`; photos), `walle-app/results/detect/20261121_154929/report.json`, `per_photo.csv` | `make detect-eval` (`detect/eval_photos.py`) |
| Bin outcome (robot) | runs `20261122_142402`, `20261122_145845`: `bin_checks.json`, `detections.json`, photos | `detect/replay_bin_checks.py` to re-judge; truth in `walle-app/analysis/robot_truth.yaml` |
| Obstacle position (robot) | runs `20261123_042112`, `_042752`, `_043408`: `obstacles.json`, `obstacle_replay.json` | `detect/replay_obstacles.py RUN --truth "SIDE,ALONG_M"` |
| Agent model choice | `walle-app/results/agent/bench/20261123_165252/` | `agent/bench.py --models qwen3.5:4b qwen3.5:9b` |

Rebuild the whole table (host or container; needs only Python 3 and PyYAML):

```bash
make app-results
```

It prints the table and writes `walle-app/results/app_results.md` and `app_results.json`,
with the source file of every number. Robot facts that only a person observed (contact with
an obstacle, the agent's answers on the robot) are marked as such; their values are in
`walle-app/analysis/robot_truth.yaml`, with the `LEDGER.md` entry each came from.

To refresh the sim part after new sim runs, `make sim-export` copies the checks' JSON from
the git-ignored `walle-sim/data/` into `walle-sim/results/`, then `make app-results`.

### Unit tests

```bash
python3 -m unittest discover -s walle-app/tests     # host (some tests skip without ROS) or `make shell`
```

## Configuration and secrets

- Settings live in YAML under each `config/` folder; results in CSV/JSON under `results/` or `data/`.
- `wifi_config.h` (both firmwares) holds the Wi-Fi password and is git-ignored; copy the
  `wifi_config.example.h` next to it.
- Model weights, memory stores (`*.sqlite`), editor files and `__pycache__/` are git-ignored
  (`.gitignore` here and in each project folder).

## More documentation

- [`ROADMAP.md`](ROADMAP.md): the phases, their "done when" criteria and the decision log.
- [`LEDGER.md`](LEDGER.md): what was done in each session, and how it was verified.
- [`walle-app/README.md`](walle-app/README.md), [`walle-pilot/README.md`](walle-pilot/README.md),
  [`walle-sim/README.md`](walle-sim/README.md), [`walle-app/memory/README.md`](walle-app/memory/README.md).
