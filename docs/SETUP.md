# Setup

Full install and run notes for ButlerBot. Moved here from the root README on 2026-12-04 so the front page stays short. The steps below are the old sections A–F. Three stale facts were corrected in place: the test count (1148, not 880), the world list (it now includes `camera_s` and `apartment`), and which robot the apartment world uses (`ButlerBotSkid`, not the caster). Nothing else was cut.

The short version is in the [README](../README.md#quick-start).

## Pick your setup

| I want to... | Go to | Install | Time |
|--------------|-------|---------|------|
| Understand the project without installing anything | [A](#a-just-look-around-no-install) | Nothing | 10 min |
| Run the offline robot simulator and tests | [B](#b-run-the-lightweight-simulator-and-tests-no-webots) | Git, Python 3.12 (Docker optional, for the database tests) | 20-30 min |
| See the robot drive and the dashboard live (Windows) | [C](#c-full-windows-setup-dashboard--webots-robot) | Git, Docker Desktop, Webots, Python | 45-60 min (mostly downloads) |
| Same on Linux or Mac (**untested**) | [D](#d-linux-or-macos-untested) | Git, Docker, Webots | 45-60 min |
| Change code and send it back | [E](#e-developer--contributor-workflow) | All of B | - |

Ports used: **5000** (dashboard) and **5432** (database), both only reachable from your own computer.

---

### A. Just look around (no install)

1. Read the [overview](../README.md#overview) and the [architecture diagrams](../README.md#architecture) in the README.
2. Open [`NORTH_STAR.md`](NORTH_STAR.md): the "why" and the build order.
3. Open [`CHEAT_SHEET.md`](CHEAT_SHEET.md): the latest state of the robot's driving brain.
4. Browse [`webots/README.md`](../webots/README.md) for the simulator side and [`TRACKS.md`](TRACKS.md) for the test tracks.
5. Want to read code? Start with these, in order:

| File | What it does |
|------|--------------|
| `run_dashboard.py` | Starts everything: database → power loop → web dashboard |
| `src/dashboard.py` | The web page, the `/api/twin/*` endpoints and the live push |
| `src/twin/bridge.py` | The "post office" between Webots and the dashboard |
| `src/hardware_ros2.py` | The main power loop: budget, safety, agent, database |
| `webots/controllers/butlerbot_controller/butlerbot_controller.py` | Webots entry point. `_run_loop` calls the step modules below |
| `webots/controllers/butlerbot_controller/controller_devices.py` | Device setup, BoM reload, wheel commands |
| `webots/controllers/butlerbot_controller/controller_sensing.py` | IMU, follow camera, GPS / encoder reads |
| `webots/controllers/butlerbot_controller/controller_mission.py` | Route, R-key phases, nadir harvest, mission end |
| `webots/controllers/butlerbot_controller/controller_energy.py` | Pack watt-hours and telemetry POST |
| `src/lane_vision.py`, `src/rowfit_control.py` | How the robot sees the lane and steers |
| `config/config.yaml` | Most settings |
| `webots/controllers/apartment_mapper/apartment_mapper.py` | Apartment mapping. Builds a map from the robot's sensors. Does not read the floor plan |
| `eval/score_apartment_map.py` | Scores a finished map against the tape. The robot does not run this |

---

### B. Run the lightweight simulator and tests (no Webots)

Good for checking the project works on your machine, or trying a driving change quickly.

**You need:** [Git](https://git-scm.com/downloads) and [Python 3.12](https://www.python.org/downloads/) (tested with 3.12.10 on Windows; CI uses 3.12; on Windows tick **"Add python.exe to PATH"** during install). Optional: a Postgres database for the 27 database tests; the easiest way is [Docker Desktop](https://www.docker.com/products/docker-desktop/).

**Step 1. Get the code**

```
git clone https://github.com/Daniel7505/robot-battery-monitor.git
cd robot-battery-monitor
```

**Step 2. Make a private Python environment and install the packages**

Windows (PowerShell):
```
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt pytest
```

Mac / Linux:
```
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt pytest
```

Your prompt now starts with `(.venv)`. Run the activate line again whenever you open a new terminal.

**Step 3. Run the offline lane-following simulator** (no database, no Webots)

```
python scripts/rowfit_sim.py --table
```

It takes about 15 seconds. ✅ **It worked if** the last lines look like this (numbers may differ slightly):

```
course          finish time_s worst_cm mean_cm min_v pivots  pivot_err_deg(imu/true) pivot_s  stop
s               yes      40.8      7.8     2.9  0.20      0                        -       -  finish
turn90          yes      15.7      7.4     3.0  0.20      0                        -       -  finish
```

`finish yes` means the robot completed the course; `worst_cm` is the furthest it drifted from the lane centre.

More to try:

```
python scripts/rowfit_sim.py corner90 --table --quiet       # a sharp 90° corner
python scripts/rowfit_sim.py --help                          # every option
python -m src.parts_db                                       # list the parts catalog
python -m src.design_agent --length 17                       # suggest cheapest parts list for a 17 m track
```

Any file in `tracks/` (for example `corner_mix`, `plus`, `t_end`, `widen`) can be used as a course name.

**Step 4. Run the automated tests**

```
python -m pytest
```

That works with or without a database:

- **No Postgres running:** the 27 tests marked `db` are **skipped**, and everything else runs. One more test skips when the `docker` command is not on PATH. ✅ **It worked if** the last line shows `passed` and `skipped`, with no `failed` or `error`.
- **With Postgres:** those 27 run. The only skip is `test_docker_compose_config_valid` when the docker CLI is absent. ✅ **It worked if** the last line shows `passed` (and `skipped` only for that docker check), with no `failed` or `error`. pytest collects 1148 tests (collected 2026-12-04 on commit `69f1931`).

The full run takes about 5 minutes. To run just one file: `python -m pytest tests/test_lane_keep.py`.

**Optional: run the database tests too**

1. Copy the settings file once (Windows: `copy .env.example .env`, Mac/Linux: `cp .env.example .env`).
2. Start just the database with Docker and create the tables (this also creates the test database `robot_battery_test`):

   ```
   docker compose up -d postgres
   ```
   Wait about 10 seconds, then:

   Windows (PowerShell):
   ```
   $env:PGPASSWORD="robot"
   python scripts/setup_postgres.py
   ```
   Mac / Linux:
   ```
   export PGPASSWORD=robot
   python scripts/setup_postgres.py
   ```
3. Run `python -m pytest` again.

The tests empty the tables of `robot_battery_test` only. Your dashboard history in `robot_battery` is not touched.

Already have Postgres installed without Docker? Create a `robot` user (password `robot`) with permission to create databases and run `scripts/setup_postgres.py` as above, or point the tests elsewhere with `TEST_DATABASE_URL=postgresql://user:pass@host:5432/robot_battery_test`.

---

### C. Full Windows setup: dashboard + Webots robot

This is the main demo: the robot drives in Webots and the dashboard shows its battery live.

**You need**

| Tool | Why | Link |
|------|-----|------|
| Git | Download the code | https://git-scm.com/downloads |
| Docker Desktop | Runs the dashboard and database for you (no Python needed for that part) | https://www.docker.com/products/docker-desktop/ |
| Webots R2025a (R2023b or newer) | The 3D robot simulator. Runs on Windows, **not** in Docker | https://cyberbotics.com/ |
| Python 3.12 (tested with 3.12.10 on Windows) | Webots runs the robot's controller code with the Python on your PC. After installing, check **Webots → Tools → Preferences → Python command** points at it | https://www.python.org/downloads/ (tick "Add python.exe to PATH") |
| A browser | To view the dashboard | Chrome, Edge, Firefox |

About 5-10 GB of downloads in total.

**Step 1. Install and start Docker Desktop.** Reboot if asked. Start it and wait until it says **Engine running** (the first start can take a few minutes; WSL2 is normal).

**Step 2. Get the code** (PowerShell):
```
git clone https://github.com/Daniel7505/robot-battery-monitor.git
cd robot-battery-monitor
```

**Step 3. Start the dashboard and database**
```
.\scripts\start.ps1
```
The first run builds the app and takes a few minutes. It copies `.env.example` to `.env` for you if you don't have one.

✅ **It worked if** it prints `Dashboard ready: http://127.0.0.1:5000`. Open that address: you should see **ButlerBot Live Monitor** with numbers changing on their own.

**Step 4. Start the robot in Webots** (with the dashboard still running)
```
.\scripts\launch_webots_twin.ps1
```
Other worlds:
```
.\scripts\launch_webots_twin.ps1 -World corner90      # sharp corner
.\scripts\launch_webots_twin.ps1 -World plus          # crossroads
.\scripts\launch_webots_twin.ps1 -World warehouse     # warehouse
```
Full list: `butlerbot` (the S, default), `camera_s`, `corner90`, `corner_mix`, `widen`, `plus`, `t_end`, `gap45`, `warehouse`, `warehouse_obstacles`, `radar_motion`, `apartment`. You can also open Webots yourself and use **File → Open World → `webots/worlds/butlerbot.wbt`**, then press Play. The lane and warehouse worlds instance the caster robot from [`webots/protos/ButlerBot.proto`](../webots/protos/ButlerBot.proto). `apartment` instances [`webots/protos/ButlerBotSkid.proto`](../webots/protos/ButlerBotSkid.proto) (four driven wheels, no casters). Do not edit the caster proto to change the apartment.

✅ **It worked if** the robot starts driving along the yellow lane and the dashboard badge says **TWIN LIVE**.

**Step 5. Stop everything**

1. Close Webots. When it asks to save the world, choose **No / Don't save** (saving writes the robot's position into the world file).
2. Stop the dashboard and database:
   ```
   .\scripts\stop.ps1
   ```

**Optional extras**
- One-click demo (starts the dashboard if needed, turns on demo highlighting, opens Webots): `.\scripts\launch_demo.ps1`
- Extra ROS 2 test container (not needed for the demo): `.\scripts\start.ps1 -Profile full`
- Run the dashboard without Docker: follow [B](#b-run-the-lightweight-simulator-and-tests-no-webots) steps 1-2 and "Optional: run the database tests too" steps 1-2, then:
  ```
  $env:DATABASE_URL="postgresql://robot:robot@localhost:5432/robot_battery"
  python run_dashboard.py
  ```
  Press Ctrl+C to stop it.
- Terminal summary of the latest readings (needs the database running and `DATABASE_URL` set as above): `python robot_battery_monitor.py --summary`

---

### D. Linux or macOS (untested)

> **Untested.** The project has only been run on Windows. These scripts exist and should work, but nobody has run this path end to end yet. If you try it, please open an issue with what happened.

Same as C, with these differences:

1. Install [Docker](https://docs.docker.com/get-docker/) (Docker Desktop on Mac), [Webots](https://cyberbotics.com/) and Python 3.12. On Linux the launcher looks for `webots` on your PATH or in `/usr/local/webots` (`WEBOTS_HOME` overrides it).
2. Use the `.sh` scripts:
   ```
   ./scripts/start.sh                    # dashboard + database
   ./scripts/launch_webots_twin.sh       # robot (default S world)
   ./scripts/launch_webots_twin.sh http://127.0.0.1:5000 corner90   # another world
   ./scripts/stop.sh                     # stop dashboard + database
   ```
3. `./scripts/start.sh full` adds the optional ROS 2 container.
4. Note: `launch_webots_twin.sh` closes any Webots window that is already open before starting a new one.

---

### E. Developer / contributor workflow

**Before you change anything** read [`LESSONS_LEARNED.md`](LESSONS_LEARNED.md) (apartment mapping failures and standing rules), [`DESIGN_DECISIONS.md`](DESIGN_DECISIONS.md) (hardware and decision choices, with the sim evidence), and [`REVIEW_CHECKLIST.md`](REVIEW_CHECKLIST.md) (stop/ABS and power core, and how credits are recorded).

1. **Set up** as in [B](#b-run-the-lightweight-simulator-and-tests-no-webots) (venv, `pip install -r requirements.txt pytest`, Postgres up).
2. **Branch** from `main` with a descriptive name, following the existing pattern:
   ```
   git checkout main && git pull
   git checkout -b feature/my-change
   ```
3. **Make one coherent change at a time.** Driving changes should be checked offline first:
   ```
   python scripts/rowfit_sim.py corner90 corner_mix --table --quiet
   ```
   then in Webots on the matching world.
4. **Run the tests** before pushing: `python -m pytest` (or one file: `python -m pytest tests/test_lane_keep.py`). New tests that need Postgres should use the `clean_database` fixture or `@pytest.mark.db` so they skip cleanly on machines without a database.
5. **Open a pull request into `main`.** GitHub Actions ([`.github/workflows/tests.yml`](../.github/workflows/tests.yml)) runs the full test suite on Python 3.12 against a Postgres 16 service for every push and pull request to `main`. In CI a missing database is an error, never a skip (`RBM_REQUIRE_DB=1`). Merge only when it is green.
6. **Restore points:** before and after a feature, the project tags `main` as `save-YYYY-MM-DD-<name>` (for example `save-2026-10-05-pre-cruise-v1` and `save-2026-10-05-cruise-v1`). To look at an old state: `git checkout save-2026-10-05-cruise-v1`. To list them: `git tag -l "save-*"`.
7. **Webots worlds are generated.** Track worlds come from `tracks/*.json` via `scripts/track_builder.py`, the S from `scripts/s_track.py --write-world`, and the warehouse from `scripts/warehouse_builder.py` (see [`TRACKS.md`](TRACKS.md), [`WAREHOUSE.md`](WAREHOUSE.md)). Regenerate instead of hand-editing, and never save a world from the Webots exit prompt.
8. **Never commit secrets.** Settings go in `.env` (ignored by git); `.env.example` is the template.
9. **Log the story.** When you finish a meaningful arc (or get stuck on one), add an entry to [`JOURNEY.md`](../JOURNEY.md).

---

### F. Overnight optimizer (Windows)

A script you can start before bed. It runs warehouse laps one after another, changes **one** allowlisted setting at a time, and leaves `optimizer/runs/morning.md` for the morning. Webots has to be on this PC. The cloud and Linux cannot launch it.

What the overnight loop tunes, in `config/config.yaml`. These are exactly `OPTIMIZER_TUNING_KEYS` in `src/controller_limits.py`:

| Key | What it does |
| --- | --- |
| `controller.cruise_m_s` | Rowfit curve / lane cruise |
| `controller.pivot_w_max_rad_s` | In-place turn rate |
| `controller.k_steer` | How hard the steer command is |
| `controller.coast_enabled` | Coast into a turn instead of braking to a stop |
| `controller.coast_margin_m` | How early that coast starts |

`bom_build` stays `light` for the whole run. `controller.straight_m_s` is still read by the controller and is not tuned. Heavy-build confirm is off: a heavy lap is not a held-out physics check (see [`optimizer/KNOWLEDGE.md`](../optimizer/KNOWLEDGE.md)). The loop does **not** edit the energy model or `config/bom/bom.json` to chase a better score. A change that looks good is checked with two fresh light laps (the value before the keep, and the kept value). Ideas for code changes are written in the report and are not committed. When the loop stops, those five tuning keys are put back to what they were at the start.

```
powershell -ExecutionPolicy Bypass -File scripts\start.ps1
powershell -ExecutionPolicy Bypass -File scripts\overnight_optimize.ps1
```

`overnight_optimize.ps1` starts the dashboard if it is down, then runs laps with `RBM_MISSION_LAPS=1` through `scripts\launch_webots_twin.ps1` (warehouse world). Defaults are 10 iterations, 8 hours, 40 minutes per lap. Shorter night:

```
powershell -ExecutionPolicy Bypass -File scripts\overnight_optimize.ps1 -MaxIterations 4 -MaxHours 6
```

In the morning open `optimizer/runs/morning.md`. The same tries are in `results.jsonl` and `results.csv`. Learnings are appended to `optimizer/KNOWLEDGE.md`. If you want a confirmed setting kept, copy it into `config.yaml` yourself.

A no-Webots smoke test (synthetic numbers, not a measurement):

```
python -m optimizer --dry-run --max-iterations 2
```

An optional later picker can shell out to a command you supply. Nothing in the repo holds an API key.

```
set OPTIMIZER_LLM_CMD=python my_picker.py
powershell -ExecutionPolicy Bypass -File scripts\overnight_optimize.ps1 -Picker llm
```

The command reads a JSON request on stdin and prints one JSON proposal (`param`, `value`, `hypothesis`, `expected_effect`). A proposal outside the allowlist is ignored and the rule picker is used instead.
