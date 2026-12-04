# ButlerBot

**A simulated warehouse robot that drives with cameras, logs every run, and is aimed at picking a cheaper build of itself from a real parts list.**

> **About the name.** The repository is still called `robot-battery-monitor`. That name is legacy. The project started as a battery and power monitor for a robot. The scope has grown into **ButlerBot**, a camera-first warehouse robot. This is not a battery tester, and it is not an oscilloscope-style tool. The battery page is one instrument on the robot.

![ButlerBot prototype warehouse, 70 m by 65 m, with shelf rows, taped lanes, and a dock](docs/warehouse_preview.png)

*The warehouse the robot drives in simulation: 70 m by 65 m, shelf rows, yellow taped lanes, a dock along the bottom. Drawn by `scripts/warehouse_builder.py`. It is a floor plan, not a photo. The repo has no picture of the robot itself.*

## Overview

**Start here.**

| | |
|---|---|
| **What it is** | A simulated robot for warehouse work. A person should be able to say "stock this" or "fetch that item." The robot moves with cameras. **Camera-first. No lidar** (lidar is a laser scanner; this project does not use one). Built by **Daniel Dew**, a CS student, with **Grok Build** and **Grok Bot**. |
| **What works today** | Painted-lane driving in [Webots](https://cyberbotics.com/) (corners, junctions, a warehouse shopping route), a live power dashboard, a parts catalog with real prices, and a first design agent that suggests a parts list. **1148** automated tests. It all runs on a normal PC. There is no physical robot. |
| **Working on now** | Free driving in a Webots copy of Dan's apartment, where the floor has no painted lanes. That apartment is a **test environment**, not the product. **It is stuck in doorways.** The robot can see the next room and still fail to drive through. |
| **How it was built** | Dan set the goals and judged the simulator with his own eyes. Grok Build and Grok Bot wrote most of the code. The dated story, including which AI tool did what, is [`JOURNEY.md`](JOURNEY.md). |
| **Read next** | [North star](docs/NORTH_STAR.md) · [How a run is scored](#how-the-robot-learns) · [Apartment](docs/APARTMENT_TWIN.md) · [Lessons](docs/LESSONS_LEARNED.md) · [Logbook](docs/LOGBOOK.md) · [Setup](docs/SETUP.md) |

Dan's picture of the finished robot is "Johnny 5 working in a warehouse." The loop he wants is: take a mission, drive and perceive, log the run and score pass or fail, learn from doing that job again, then read a **bill of materials** (a BoM: a catalog of real parts with real prices) and infer a better, cheaper robot for the same job. The wheeled robot and the dashboard here are the test bench. Today those pieces run separately. Joining them into one loop is the remaining product work. Standing goals: [`docs/NORTH_STAR.md`](docs/NORTH_STAR.md).

Two pull requests are open and **not merged**: [#45](https://github.com/Daniel7505/robot-battery-monitor/pull/45) and [#47](https://github.com/Daniel7505/robot-battery-monitor/pull/47). This page describes `main` only.

## Contents

1. [Overview](#overview)
2. [Features](#features)
3. [Demo](#demo)
4. [Quick start](#quick-start)
5. [Usage](#usage)
6. [Architecture](#architecture)
7. [How the robot learns](#how-the-robot-learns)
8. [Roadmap](#roadmap)
9. [Project structure](#project-structure)
10. [Development](#development)
11. [Troubleshooting](#troubleshooting)
12. [Credits and licenses](#credits-and-licenses)
13. [Project journey](#project-journey)

## Features

### Works today

- **Painted lanes.** Two downward cameras find the yellow tape. The robot follows a double-S, takes 90° corners, and handles T-junctions and crossroads. Steering is row-fit vision plus pure pursuit (follow a point ahead on the lane).
- **A warehouse route.** Aisles, a shopping list packed into trips, and a pretend pick. The pull-behind trolley prop was removed; it had no mass and did not change the energy numbers. See [`docs/SHOPPING_LIST.md`](docs/SHOPPING_LIST.md) and [`docs/INVENTORY_TROLLEY.md`](docs/INVENTORY_TROLLEY.md).
- **Obstacles, still without lidar.** In the obstacle worlds the robot uses stereo cameras, and a radar for moving objects.
- **A stop that holds.** The wheels do not keep spinning after Stop. See [`docs/STABILITY.md`](docs/STABILITY.md).
- **A live dashboard** at `http://127.0.0.1:5000`: battery, watts, time left, and the current lap. The page reads `GET /api/live` every 500 ms.
- **History and tests.** Postgres stores readings when the database is up. GitHub Actions runs the suite on every pull request. An offline lane simulator needs no Webots: `python scripts/rowfit_sim.py --table`.
- **A parts list with prices, and a first design agent.** The committed catalog (`data/parts.db`) has 10 example parts. [`config/bom/bom.json`](config/bom/bom.json) lists 31 purchasable parts. The agent suggests a list. It does not yet load that list into Webots and drive it. See [`docs/PARTS_CATALOG.md`](docs/PARTS_CATALOG.md) and [`docs/DESIGN_AGENT.md`](docs/DESIGN_AGENT.md).
- **An overnight lap loop on Windows.** It runs warehouse laps and changes one allowlisted setting at a time. The morning report stays on that PC (`optimizer/runs/` is not in git).

### In progress

- **Apartment mapping.** The robot builds an **occupancy grid** (a 2D picture of cells marked free, occupied, or not yet seen) from its own cameras, gyro, wheel encoders, and short-range sonars. A separate scorer grades the map afterward. The robot is not given the floor plan. The write-up is [`docs/APARTMENT_TWIN.md`](docs/APARTMENT_TWIN.md).
- **Doorways.** This is where the apartment work is stuck. The modeled openings are about 32 inches (0.81 m), wider than the body, and the robot still stalls on the threshold, presses a jamb, or turns away. What was tried is in [`docs/LOGBOOK.md`](docs/LOGBOOK.md) and [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md).
- **The design loop.** Suggesting parts and driving the suggested robot are not connected yet.
- **Real hardware.** Nothing here is wired to a physical robot or a physical battery.
- **Linux and macOS.** The scripts exist. They have not been run end to end. See [`docs/SETUP.md`](docs/SETUP.md).

### Limits worth knowing

- **Lane error is a simulator number.** The closed lap on 2026-09-02 peaked at 3.2 cm ([`docs/NORTH_STAR.md`](docs/NORTH_STAR.md)). On the current 16.5 m S, the first run with the cameras in the shoulder boxes peaked at 7.4 cm ([`docs/RUN_HISTORY.md`](docs/RUN_HISTORY.md)). Real cameras, lights, and floors will be worse.
- **"Legs" on the dashboard means the drive wheels.** A walking robot was the early plan. The trusted robot is wheeled. A biped profile exists and is not the baseline.
- **`HARDWARE_MODE=real` is a software path.** It means "use the realistic power code," not "a real battery is plugged in."
- **ROS 2 is mocked by default.** No ROS install is required for the demo.

## Demo

The repo has the warehouse plan above and no screenshot of the 3D robot or the dashboard. This is what a run looks like.

| Where | What you see |
|---|---|
| **Browser** at `http://127.0.0.1:5000` | **ButlerBot Live Monitor.** Cards for battery, system draw, runtime left, and energy left. A **This lap** panel (phase, speed, position, time, energy, distance) with buttons: Forward, Back, Left, Right, Stop, Lane keep. A **Proof** panel compares measured and modeled drive energy. The badge reads **TWIN LIVE** while the lane or warehouse robot is posting, and **AWAITING TWIN** otherwise. |
| **Webots, default world** | ButlerBot (wheels, a torso, two arms) driving a yellow double-S, about 17.4 m along the tape, ending at a red line near x = 16.5 m. Other worlds are corners, junctions, or the warehouse in the picture above. |
| **Webots, apartment** | The same project, a different robot body (four driven wheels, no casters), and no tape. It explores and writes a map. It does not update the dashboard. |
| **Terminal, no Webots** | `scripts/rowfit_sim.py` prints a small table: did the course finish, how far off the lane the robot drifted, and how long it took. |

File-level pictures of the power path are in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md). Those drawings are the October 2026 dashboard and lane-keep maps. The diagrams in [Architecture](#architecture) below are the current picture, including the apartment and the scoring split.

## Quick start

| I want to… | Do this |
|---|---|
| Read only | You are in the right place. Then [`docs/NORTH_STAR.md`](docs/NORTH_STAR.md) and [`JOURNEY.md`](JOURNEY.md). |
| Run tests, no Webots | The block below. About 20–30 minutes the first time, mostly installs. |
| See the robot and the dashboard (Windows) | Docker Desktop, Webots R2025a, Python 3.12, then the Windows block. First downloads are a few GB. |
| Linux, macOS, overnight laps, database tests | [`docs/SETUP.md`](docs/SETUP.md). Linux and macOS are untested. |

Ports **5000** (dashboard) and **5432** (database) listen on your own computer only.

**Tests, from a fresh clone.** Python 3.12. On Windows, tick "Add python.exe to PATH."

```bash
git clone https://github.com/Daniel7505/robot-battery-monitor.git
cd robot-battery-monitor
python -m venv .venv
```

Windows PowerShell: `.\.venv\Scripts\Activate.ps1`  
Mac / Linux: `source .venv/bin/activate`

```bash
pip install -r requirements.txt pytest
python scripts/rowfit_sim.py --table
python -m pytest
```

`rowfit_sim.py` takes about 15 seconds. `finish yes` means the course completed. `worst_cm` is the furthest drift from the lane center. The numbers move a little between machines.

`pytest` collects **1148** tests. With no Postgres running, the **27** tests marked `db` are skipped, and `test_docker_compose_config_valid` is skipped when the `docker` command is not on PATH. A good local run ends in `passed` and `skipped`, with no `failed`. The full run is on the order of 5 minutes. CI (Python 3.12, Postgres 16) treats a missing database as a failure.

**Windows demo.** Start Docker Desktop and wait until it says the engine is running.

```powershell
.\scripts\start.ps1
.\scripts\launch_webots_twin.ps1
```

The dashboard is ready when the script prints `http://127.0.0.1:5000` and the page shows numbers moving. The robot worked when it follows the yellow lane and the badge says **TWIN LIVE**. Close Webots and choose **don't save** (saving writes the robot's position into the world file). Then `.\scripts\stop.ps1`.

Other worlds: `.\scripts\launch_webots_twin.ps1 -World warehouse` or `-World apartment`. The full list, Linux notes, and the overnight optimizer are in [`docs/SETUP.md`](docs/SETUP.md).

## Usage

### Worlds

`scripts/launch_webots_twin.ps1 -World <name>` (or `RBM_WORLD`):

| Name | World file | What it is |
|---|---|---|
| `butlerbot` (default) | `webots/worlds/butlerbot.wbt` | Painted double-S |
| `camera_s` | `butlerbot_camera_s.wbt` | Camera-only S. The tape does not steer |
| `corner90`, `corner_mix`, `widen`, `plus`, `t_end`, `gap45` | `butlerbot_<name>.wbt` | Corners and junctions |
| `warehouse`, `warehouse_obstacles`, `radar_motion` | matching `butlerbot_*.wbt` | Warehouse, boxes, moving-object radar |
| `apartment` | `webots/worlds/apartment.wbt` | Dan's apartment. No tape. Skid-steer |

Lane and warehouse worlds use [`webots/protos/ButlerBot.proto`](webots/protos/ButlerBot.proto) (casters). The apartment uses [`webots/protos/ButlerBotSkid.proto`](webots/protos/ButlerBotSkid.proto). Leave the caster proto alone when you are working on the apartment.

### Dashboard

The page polls `GET /api/live` every 500 ms. It follows the lane and warehouse robot. An apartment mapping run does not post to it, so the badge stays **AWAITING TWIN** during mapping.

| On the page | Meaning |
|---|---|
| **Battery** | Pack percent |
| **System draw** | Sum of channel watts, and percent of the power budget |
| **Runtime left** | How long the pack lasts at the current draw |
| **Energy left** | Watt-hours still in the pack |
| **This lap** | Phase, speed, position, mission time, energy used, battery change, distance, average speed. Teleop buttons and a steer bar |
| **Proof** | Measured vs model drive watt-hours, steer source (camera / held / track), cross-track, width error, center error |

The previous engineering view is on branch `archive/engineering-dashboard`. See [`docs/ENGINEERING_DASHBOARD_ARCHIVE.md`](docs/ENGINEERING_DASHBOARD_ARCHIVE.md).

### Which battery pack?

`battery_capacity_wh()` in `src/hardware_profile.py` is the pack the teleop drain, the simulation driver, and the Webots fallback use.

| `bom_build` | Pack |
|---|---|
| blank (the default) | Wheeled YAML pack, **480 Wh** |
| `light` | BoM pack, **240 Wh** (Bioenno 24V 10Ah LiFePO4) |

The overnight optimizer and reference laps #8–#12 use `light`. A blank `bom_build` still means the wheeled 480 Wh YAML pack.

### Settings

Copy [`.env.example`](.env.example) to `.env`. Restart after an edit: `.\scripts\stop.ps1` then `.\scripts\start.ps1` (or the `.sh` scripts). `RBM_ROUTE` can also be set in the shell for one launch.

| Setting | Default | What it does |
|---|---|---|
| `HARDWARE_MODE` / `HARDWARE_TYPE` / `ROS2_MOCK` | `real` / `ros2` / `true` | The realistic power loop with mocked ROS 2. **Use this with Webots.** `HARDWARE_MODE=simulator` is random numbers for a dashboard check. Webots readings are not used |
| `DASHBOARD_PORT` | `5000` | Change if port 5000 is busy |
| `POSTGRES_PASSWORD` | `robot` | Dev-only password. Change it, and `DATABASE_URL`, before this leaves your laptop |
| `RBM_API_TOKEN` | empty | Optional lock on the buttons and API. If set, open `http://127.0.0.1:5000/?token=<value>` once. Webots and the scripts pick it up |
| `RBM_ROUTE` | unset | Which way to go at each junction, for example `L,S,R` |
| `RBM_LANE_MODE` | unset | Lane following is row-fit. A leftover `gap` is ignored |

Deeper knobs are in [`config/config.yaml`](config/config.yaml) and `config/hardware_profiles/`. The dashboard and database bind to `127.0.0.1` only.

### Apartment mapping, short version

From the repo root on Windows, with Webots R2025a:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\launch_webots_twin.ps1 -World apartment
```

The mapper reads the depth camera (`oak_depth`), the color camera (`oak_rgb`), the gyro, roll and pitch, the wheel encoders, a ring of short-range sonars, and a downward floor camera. It does not open `eval/apartment_ground_truth.json`. `tests/test_apartment_twin.py` fails the build if the controller code names that file.

Artifacts (`map.npy`, `map_meta.json`, `pose_log.csv`, and the logger's `gt_pose_log.csv`) go under `logs/mapping_runs/<timestamp>/`. That directory is gitignored. `logs/mapping_runs/CURRENT` points at the latest folder.

Score a run. The scorer is the only tool that reads the tape and the world:

```powershell
python eval\score_apartment_map.py (Get-Content logs\mapping_runs\CURRENT).Trim()
```

It prints occupancy IoU, free-space IoU, coverage, and mean wall error. **IoU** (intersection over union) is the overlap between the robot's picture and the real floor plan: 1 is a perfect overlap, 0 is none. Occupancy IoU scores the walls and furniture. Free-space IoU scores the open floor.

No Webots (this is what a kinematic check uses; it is not a Webots render):

```powershell
python eval\kinematic_apartment_map.py --steps 1600 --noise
python eval\score_apartment_map.py (Get-Content logs\mapping_runs\CURRENT).Trim()
```

The run-by-run numbers, the doorway failures, and the measured floor plan are in [`docs/APARTMENT_TWIN.md`](docs/APARTMENT_TWIN.md).

## Architecture

Three pictures. Each arrow is "sends something to."

### The loop we are building

```mermaid
flowchart LR
    mission["Mission"]
    see["Navigate and perceive"]
    logged["Log and score"]
    learn["Learn"]
    redesign["Redesign from the BoM"]
    mission --> see --> logged --> learn --> redesign --> mission
```

1. **Mission.** A job in plain language: stock this, fetch that item.
2. **Navigate and perceive.** Cameras first. No lidar. The warehouse tape is how we test driving today.
3. **Log and score.** Every run leaves a record. Pass or fail is decided by a check the robot does not get to see in advance.
4. **Learn.** Repeated jobs should show up as a change in time, energy, or success.
5. **Redesign from the BoM.** A cheaper parts list that can still do the job, tried in the simulator, later on hardware.

Step 5's catalog and the first design agent exist. They are not yet wired back into the simulator. That return arrow is the goal, not a feature you can run today.

### What actually runs

```mermaid
flowchart TB
    subgraph pc ["On this computer"]
        lanes["Lane and warehouse worlds"]
        apartment["Apartment world"]
        dash["Dashboard"]
        db[("Postgres")]
    end
    browser["Browser"]
    scorer["Scorer, after the run"]
    browser -->|"watch, drive, stop"| dash
    lanes -->|"battery, watts, position"| dash
    dash -->|"drive, stop, slow down"| lanes
    dash -->|"save readings"| db
    apartment -->|"map the robot built"| scorer
```

The apartment mapper does not post to the dashboard, and it does not read the scorer's tape. Offline tools (tests, `scripts/rowfit_sim.py`, the parts catalog) use the same Python ideas and do not need Webots.

### Who is allowed to know the answer

```mermaid
flowchart LR
    sensors["Cameras, gyro, encoders, short-range sonars"]
    mapper["Mapper"]
    tape["Ground-truth tape"]
    scorer["Scorer"]
    sensors --> mapper
    mapper -->|"occupancy grid"| scorer
    tape -->|"scoring only"| scorer
```

The pose logger is a separate Webots controller. It is the one allowed to read the simulator's true pose. The mapper's code is checked so it cannot import that logger or the ground-truth file. Standing rule: [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md).

Deeper maps (power tick, stop handshake, which file calls which) stay in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## How the robot learns

A run counts when it is logged and then scored. The robot does not grade itself with the answer key.

**Apartment maps.** `eval/score_apartment_map.py` compares the robot's grid with the measured floor plan after the run. It reports occupancy IoU, free-space IoU, coverage (share of the open floor the map has labeled), and mean wall error in centimeters. `tests/test_apartment_twin.py` walks the controller code and fails if any of it names `eval/apartment_ground_truth.json`. The numbers from each mapping round are in [`docs/APARTMENT_TWIN.md`](docs/APARTMENT_TWIN.md#run-by-run-record). What those rounds taught, including the dead ends, is the logbook: [`docs/LOGBOOK.md`](docs/LOGBOOK.md) and [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md).

**Warehouse laps.** A light-build lap writes a mission summary: time, distance, and watt-hours, measured against an energy model. The checked-in reference is [`docs/baselines/2026-10-13_light_warehouse.md`](docs/baselines/2026-10-13_light_warehouse.md). All four laps are one lap each, on Dan's PC, build `light`:

| Lap | Commit | What was logged |
|---|---|---|
| #8 | `faf98a6` | **7.577 Wh** measured, 901.7 s, 200.91 m. Electrical drive 5.107 Wh |
| #9 | `255e769` | **7.529 Wh**, 896.2 s, same distance. Electrical drive 5.075 Wh. Drive watts about 20 W |
| #11 | `fc55ab7` | `wh_measured` **6.381 Wh**, `wh_measured_soc` **7.224 Wh**, 764.8 s. Electrical drive 4.287 Wh. HUD paint was off. The file says the watt-hours fell with the shorter wall clock, not because the simulated torque dropped. Drive watts still about 20 W |
| #12 | `2040e34` | **5.556 Wh** over **662** simulation seconds, 200.91 m. Electrical drive **3.742 Wh** (about 20 W). Shaft 0.866 Wh. This is the sim-time reference |

An older power snapshot, from a short teleop drive on 2026-07-29, is in [`docs/V1_WHEELED_ENERGY_BASELINE.md`](docs/V1_WHEELED_ENERGY_BASELINE.md): idle drive channel about 4 W, about 18 W for the whole robot, and a manual-drive peak of 28 W (the channel cap).

**Dan's observation, not yet a table in the repo.** Over a few weeks of repeated warehouse runs (he has described them as 10-seed sets), peak watts and watt-hours per run started to drop. He reads most of that drop as an easy win from speed tuning, and as the seed of the idea above: repeated missions can teach a better behavior, and later a better parts list. A week-by-week table of those 10-seed peaks is **not in the repo**. The overnight optimizer can run warehouse laps in a row (default 10 iterations) and write `optimizer/runs/morning.md`, and that folder is gitignored. One speed change that did land on `main` is separate from those missing watt numbers: straightaway cruise went from 0.44 m/s to 0.50 m/s (PR #16, recorded in [`JOURNEY.md`](JOURNEY.md)). A before-and-after watt-hour for that change is not written down.

The honest reading of the table above is the one the baseline file already gives. Measured watt-hours fell from 7.577 Wh to 5.556 Wh while drive watts stayed about 20 W, and the notes attribute the drop to the clock (HUD paint off, then billing in simulation time). That is a log with a cause written next to it. It is not yet the robot redesigning itself.

## Roadmap

The build order in [`docs/NORTH_STAR.md`](docs/NORTH_STAR.md) still stands. Do these in order:

1. **Parts catalog.** First cut is in the repo. Grow it when the design agent needs a column.
2. **Design agent.** First cut suggests a parts list on paper. Next plug-in is to evaluate that list in the Webots twin.
3. **Only then** go back to squeezing the drive stack or raising cruise.

Alongside that, the apartment remains the place we learn free navigation. The open problem is doorways, not a new sensor. No lidar.

Not on the roadmap as a promise: a physical robot, a closed "the robot ordered its own parts" loop, or a claim that Linux has been tested. Those are future, and they are not done.

## Project structure

| Path | What it is |
|---|---|
| `run_dashboard.py` | Starts the dashboard: database, power loop, web page |
| `robot_battery_monitor.py` | Terminal reports from the database (`--summary`, `--history`, `--report`) |
| `src/` | Dashboard, power, safety, lane vision, steering, obstacles, parts catalog, design agent |
| `src/mapping/` | Apartment occupancy grid, odometry, frontiers, exploration. No ground truth |
| `src/twin/` | Webots ↔ dashboard bridge and the power model |
| `eval/` | Apartment scorer and the kinematic stand-in. This code may read the tape |
| `webots/` | Worlds, protos, controllers. Guide: [`webots/README.md`](webots/README.md) |
| `tracks/` | Test-track JSON |
| `scripts/` | Start, stop, Webots launch, offline simulator, world builders |
| `optimizer/` | Overnight lap loop. `runs/` is local and gitignored |
| `config/` | `config.yaml`, hardware profiles, `bom/bom.json` |
| `data/parts.db` | Parts catalog (SQLite), 10 seeded parts |
| `tests/` | 1148 tests. `tests/fake_webots/` stands in for Webots |
| `docs/` | Design notes, baselines, the apartment record, this setup guide |
| `docs/SETUP.md` | Full install: sections A–F, including the overnight optimizer |
| `docs/APARTMENT_TWIN.md` | Floor plan, how to score, and the moved run-by-run record |
| `JOURNEY.md` | How the project was built with AI tools |
| `docker-compose.yml`, `Dockerfile` | Dashboard plus Postgres. Optional ROS 2 profile |

## Development

Read [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md), [`docs/DESIGN_DECISIONS.md`](docs/DESIGN_DECISIONS.md), and [`docs/REVIEW_CHECKLIST.md`](docs/REVIEW_CHECKLIST.md) before changing mapping, the stop, or the power core. The checklist is the fence: do not silently rewrite the stop and power work that already took months.

1. Set up as in [Quick start](#quick-start). Postgres is optional locally and required in CI (`RBM_REQUIRE_DB=1`).
2. Branch from `main`. One coherent change.
3. Driving changes: `python scripts/rowfit_sim.py corner90 corner_mix --table --quiet`, then the matching Webots world.
4. `python -m pytest` before you push. New database tests should use the `clean_database` fixture or `@pytest.mark.db` so they skip on a machine with no database.
5. Open a pull request into `main`. [`.github/workflows/tests.yml`](.github/workflows/tests.yml) runs the suite on Python 3.12 against Postgres 16.
6. World files are generated (`scripts/track_builder.py`, `scripts/s_track.py`, `scripts/warehouse_builder.py`). Regenerate them. Do not save a world from the Webots exit prompt.
7. Secrets stay in `.env` (gitignored). `.env.example` is the template.
8. When an arc finishes, or gets stuck, add it to [`JOURNEY.md`](JOURNEY.md).

Restore tags look like `save-2026-10-05-cruise-v1`. List them with `git tag -l "save-*"`. The longer contributor notes, including the overnight optimizer, are in [`docs/SETUP.md`](docs/SETUP.md).

[#45](https://github.com/Daniel7505/robot-battery-monitor/pull/45) and [#47](https://github.com/Daniel7505/robot-battery-monitor/pull/47) are open. They are not part of `main`. Do not describe them as merged behavior.

## Troubleshooting

| Problem | What to do |
|---|---|
| `start.ps1 cannot be loaded because running scripts is disabled` | `powershell -ExecutionPolicy Bypass -File scripts\start.ps1` |
| `./scripts/start.sh: Permission denied` | `chmod +x scripts/*.sh` once, or `sh scripts/start.sh` |
| Docker command missing, or the daemon is down | Start Docker Desktop and wait for the engine |
| Port 5000 in use | Set `DASHBOARD_PORT=5001` in `.env` and open `http://127.0.0.1:5001` |
| `set POSTGRES_PASSWORD in .env` | You have no `.env`. `copy .env.example .env` or `cp .env.example .env` |
| Dashboard page does not load | Wait 30 seconds and refresh. `docker compose logs dashboard` |
| Many tests skipped, "Postgres test database not reachable" | Expected without a database. [`docs/SETUP.md`](docs/SETUP.md) has the database steps |
| Badge stays **AWAITING TWIN** during a lane or warehouse run | Start the dashboard before Webots. Check `http://127.0.0.1:5000/api/twin/schema`. `HARDWARE_MODE` should not be `simulator` |
| Badge stays **AWAITING TWIN** during apartment mapping | Expected. The mapper does not post telemetry |
| Webots: `Twin publish failed` | The dashboard is not reachable |
| Controller will not start, Python not found | Python 3.12, 64-bit, on PATH. In Webots: **Tools → Preferences → Python command** |
| Obstacle or warehouse world errors on `numpy` | `pip install numpy` for the Python Webots is using. `opencv-python` is optional |
| Robot falls through the floor | Reset the simulation (Ctrl+Shift+T) |
| `git status` shows a changed `.wbt` | The world was saved on exit. `git checkout -- webots/worlds/<file>.wbt` |
| Apartment run ends immediately | A leftover `mapping_done` in the run folder makes the pose logger quit. Delete that folder first. See [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) |

## Credits and licenses

This section lists third-party software and assets used by the project, what license applies, and what you must keep when you redistribute or ship binaries. It also records an **attribution audit** (Oct 2026): searched `requirements.txt`, Docker/CI manifests, Webots worlds, bundled images, and source comments/URLs for copied or adapted material.

There is **no** `package.json`, `pyproject.toml`, or ROS 2 `package.xml` in this repository.

### This repository

| Item | Link | License | Notes |
|------|------|---------|--------|
| **robot-battery-monitor** (this repo) | [GitHub](https://github.com/Daniel7505/robot-battery-monitor) | [MIT](LICENSE) | [`LICENSE`](LICENSE) is present (Copyright (c) 2026 Daniel). Keep the MIT notice in copies or substantial portions. |

### Python — pinned in `requirements.txt` (dashboard / Docker)

Installed by `pip install -r requirements.txt` and the [`Dockerfile`](Dockerfile). Matplotlib pulls in additional transitive packages (NumPy, Pillow, fonttools, etc.); run `pip install pip-licenses && pip-licenses --from=mixed` in your environment for the full tree.

| Package | Version (pinned) | Link | License | Redistribution notes |
|---------|------------------|------|---------|----------------------|
| [Flask](https://pypi.org/project/Flask/) | 3.1.0 | https://pypi.org/project/Flask/ | BSD-3-Clause | Retain copyright and license notices. |
| [PyYAML](https://pypi.org/project/PyYAML/) | 6.0.2 | https://pyyaml.org/ | MIT | Retain copyright and permission notice. |
| [matplotlib](https://pypi.org/project/matplotlib/) | 3.10.0 | https://matplotlib.org/ | [PSF / Matplotlib license](https://matplotlib.org/stable/project/license.html) (BSD-style) | Retain the Matplotlib Development Team copyright notice; brief change summary if you distribute a derivative of matplotlib itself. |
| [psycopg2-binary](https://pypi.org/project/psycopg2-binary/) | 2.9.10 | https://www.psycopg.org/ | **LGPL-3.0-or-later** (library) | **Copyleft (weak).** Shipping the prebuilt wheel (e.g. in a Docker image) triggers LGPL obligations: provide license text, allow relinking/replacement of the library, and document how users can substitute their own build. See the [psycopg2 license](https://www.psycopg.org/license/). |

### Python — CI and tests only

| Package | Where | Link | License | Notes |
|---------|-------|------|---------|--------|
| [pytest](https://pypi.org/project/pytest/) | [`.github/workflows/tests.yml`](.github/workflows/tests.yml) (`pip install pytest`) | https://docs.pytest.org/ | MIT | Not in `requirements.txt`; used only in CI/local test runs. |

### Python — optional on the host (Webots / scripts)

Not pinned in `requirements.txt`; install manually when using obstacle worlds, `scripts/warehouse_builder.py`, or host-side Webots controllers (see [`webots/README.md`](webots/README.md)).

| Package | Link | License | Notes |
|---------|------|---------|--------|
| [NumPy](https://pypi.org/project/numpy/) | https://numpy.org/ | BSD-3-Clause | Used by `src/stereo_depth.py`, `src/stereo_synth.py`, tests, and warehouse tooling. Also installed transitively via matplotlib in Docker. |
| [opencv-python](https://pypi.org/project/opencv-python/) | https://opencv.org/ | Apache-2.0 | Optional faster stereo backend (`StereoSGBM` in `src/stereo_depth.py`). Not required for CI (numpy fallback). |
| [Pillow](https://pypi.org/project/pillow/) | https://python-pillow.org/ | HPND (permissive) | Used only when regenerating textures/previews via `scripts/warehouse_builder.py` (`write_prop_texture`, `draw_preview`). |

### Docker images and base OS packages

| Component | Where | Link | License | Notes |
|-----------|-------|------|---------|--------|
| [python:3.12-slim](https://hub.docker.com/_/python) | [`Dockerfile`](Dockerfile) | https://www.python.org/psf/license/ | Python Software Foundation License | Base image for the dashboard container. |
| Debian packages (`libglib2.0-0`, `libsm6`, `libxext6`, `libxrender-dev`) | [`Dockerfile`](Dockerfile) `apt-get` | https://www.debian.org/legal/licenses/ | Mixed (mostly GPL/LGPL for libs) | Runtime deps for matplotlib; standard container practice is to ship with the image and honor Debian copyright files in `/usr/share/doc/`. |
| [postgres:16-alpine](https://hub.docker.com/_/postgres) | [`docker-compose.yml`](docker-compose.yml) | https://www.postgresql.org/about/licence/ | PostgreSQL License (permissive, BSD-like) | Database service; not linked into application Python code. |
| [postgres:16](https://hub.docker.com/_/postgres) | [`.github/workflows/tests.yml`](.github/workflows/tests.yml) CI service | same | same | CI-only Postgres instance. |
| [osrf/ros:rolling-ros-base](https://hub.docker.com/r/osrf/ros) | [`docker-compose.yml`](docker-compose.yml) (`profile: full`) | https://www.ros.org/ | Mostly Apache-2.0 and BSD-3-Clause per package | Optional ROS 2 peer; not used in default `docker compose up`. |

### GitHub Actions (CI)

| Action / image | Where | Link | License |
|----------------|-------|------|---------|
| [actions/checkout@v4](https://github.com/actions/checkout) | [`.github/workflows/tests.yml`](.github/workflows/tests.yml) | https://github.com/actions/checkout | MIT |
| [actions/setup-python@v5](https://github.com/actions/setup-python) | same | https://github.com/actions/setup-python | MIT |

### Webots simulator and PROTO assets

| Item | Link | License | Notes |
|------|------|---------|--------|
| [Webots](https://cyberbotics.com/) (host install, not in repo) | https://cyberbotics.com/ | [Apache-2.0](https://github.com/cyberbotics/webots/blob/master/LICENSE) (open-source distribution) | Worlds and controllers target Webots **R2023b+** (tested with **R2025a**). You install Webots separately; it is not vendored in git. |
| **Parquetry.proto** | `EXTERNPROTO` in all `webots/worlds/butlerbot*.wbt` → [Cyberbotics Webots R2025a](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/appearances/protos/Parquetry.proto) | Apache-2.0 (Webots project) | Loaded from GitHub at world load time; not copied into this repo. |
| **Floor.proto** | same pattern → [Floor.proto](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/Floor.proto) | Apache-2.0 (Webots project) | same |

Lane and warehouse worlds under [`webots/worlds/`](webots/worlds/) reference only these two external PROTOs, plus the local [`webots/protos/ButlerBot.proto`](webots/protos/ButlerBot.proto). [`webots/worlds/apartment.wbt`](webots/worlds/apartment.wbt) references only the local [`webots/protos/ButlerBotSkid.proto`](webots/protos/ButlerBotSkid.proto). Both robot PROTOs, the track paint, the warehouse layout, the apartment geometry, and the controllers in this repo are **original to this project** (generated or authored here).

### Bundled images and models (in git)

| Asset | Path | Origin | License |
|-------|------|--------|---------|
| Obstacle prop speckle texture | [`webots/worlds/textures/obstacle_speckle.png`](webots/worlds/textures/obstacle_speckle.png) | Generated by `scripts/warehouse_builder.py` (`write_prop_texture`, deterministic NumPy noise) | Same as this repo (**MIT**) |
| Warehouse layout preview | [`docs/warehouse_preview.png`](docs/warehouse_preview.png) | Generated by `scripts/warehouse_builder.py` (`draw_preview`) | Same as this repo (**MIT**) |
| Track calibration / paths | `webots/worlds/s_track_path.csv`, `webots/worlds/track_calibration.json`, [`tracks/*.json`](tracks/) | Project data | Same as this repo (**MIT**) |
| Parts catalog DB | [`data/parts.db`](data/parts.db) | SQLite BOM seeded from project config (`config/bom/`, `src/parts_db.py`); vendor **URLs** point to public product pages, not copied datasheets | Same as this repo (**MIT**); respect third-party site terms when visiting links |
| Apartment laminate texture | [`webots/worlds/textures/laminate_grain.png`](webots/worlds/textures/laminate_grain.png) | Used by `apartment.wbt`. No third-party credit is recorded in the repo | Treat as this repo (**MIT**) unless a later audit finds an outside source |
| Apartment carpet texture | [`webots/worlds/textures/carpet_pile.png`](webots/worlds/textures/carpet_pile.png) | Used by `apartment.wbt`. No third-party credit is recorded in the repo | Treat as this repo (**MIT**) unless a later audit finds an outside source |
| Skid visual meshes | [`webots/meshes/`](webots/meshes/) `butlerbot_skid_*.obj` | Written by the in-repo script [`webots/meshes/build_skid_mesh.py`](webots/meshes/build_skid_mesh.py) (run under Blender). Project geometry, not a downloaded model | Same as this repo (**MIT**) |

No third-party `.proto` files, font files, or external texture packs are committed. Local PROTOs are `ButlerBot.proto` and `ButlerBotSkid.proto`. The `.obj` files under `webots/meshes/` are the skid visuals from the row above. No `.dae` or `.stl` files are committed.

### Attribution audit — code, algorithms, and comments

Searched the tree for `EXTERNPROTO`, `Copyright`, `SPDX`, `adapted`, `copied`, `based on`, and `http(s)://` in source headers. **Findings:**

| Topic | Verdict |
|-------|---------|
| **Copied third-party source files** | None found. No vendored upstream modules besides Python packages installed via pip/Docker. |
| **`tests/fake_webots/controller.py`** | Original minimal stub for CI; not the Cyberbotics Webots `controller` module. |
| **`src/lane_vision.py`** | Original; stdlib-only by design. |
| **`src/rowfit_control.py` / pure pursuit** | Standard geometric path-following algorithm described in docs ([`docs/ROWFIT_LANE_VISION.md`](docs/ROWFIT_LANE_VISION.md)); **implemented in-repo**, not pasted from an external repo. |
| **`src/mapping/`** | Frontier exploration (Yamauchi, IEEE CIRA 1997), log-odds occupancy (Moravec and Elfes, ICRA 1985; Thrun, Burgard, Fox, *Probabilistic Robotics*, ch. 9), pure pursuit (Coulter, CMU-RI-TR-92-01, 1992), phase-correlation floor flow (Kuglin and Hines, 1975), a scalar-Kalman pose update, landmark-voting loop closure, and a correlative scan match used as a done-gate check (Olson, ICRA 2009). Implemented in-repo from those descriptions. |
| **`src/stereo_depth.py`** | Original pipeline; calls OpenCV `StereoSGBM` when available, else an **original** NumPy block matcher (documented in file header). |
| **Motor / battery constants** | Comments and YAML cite [Pololu](https://www.pololu.com/), [Adafruit](https://www.adafruit.com/), and similar **datasheet URLs** for engineering values — reference only, not copied code. |
| **Hardware BOM JSON** | `config/bom/bom.json` and profiles link to vendor product pages; no scraped proprietary text committed as code. |
| **Archived world snippet** | [`archives/butlerbot_track_boxes_2026-10-01.wbt`](archives/butlerbot_track_boxes_2026-10-01.wbt) is an in-repo archive of an older track representation, not third-party. |

**GPL / strong copyleft in application dependencies:** only **psycopg2-binary (LGPL-3.0)** among pinned Python wheels. No GPL-licensed application code was identified in the repo. **Unlicensed third-party material:** none identified. The carpet and laminate PNGs have no recorded outside source; they are listed above as project assets pending any later audit. Every other bundled asset above is project-authored or generated by a project script.

**ROS 2:** the live hardware path is [`src/hardware_ros2.py`](src/hardware_ros2.py) through [`src/ros2_bridge.py`](src/ros2_bridge.py). Default runs use `ROS2_MOCK=true` without installing ROS. Optional `osrf/ros` image noted above. The old standalone publisher `src/ros2_node.py` is gone; it duplicated the bridge and had no Cooling channel.

### People and AI tools

This repo is a **human + AI co-build** (credit where credit is due):

| Who | Role |
|-----|------|
| **Daniel Dew** ([Daniel7505](https://github.com/Daniel7505)) | Owner — goals, visual ground truth, pacing, final say. CS student |
| **Grok Build 4.5** (xAI) | Majority of the deep build — twin bridge, teleop/ABS/stop reliability, power feed, agent, Webots controller work, tests, architecture docs |
| **Grok Bot** | Repo review, tests and CI, security hardening, navigation features (junctions, radar, warehouse), the October 2026 documentation pass, and the December 2026 front-page refresh |
| **Grok Web ~4.4 → 4.5** (xAI) | Project kickoff and early product framing |

For future models (and humans doing a serious review), the standing fence is:

**[`docs/REVIEW_CHECKLIST.md`](docs/REVIEW_CHECKLIST.md)** — look here first; do not silently rewrite the stop/power core; append your lineage row when you ship a meaningful arc.

---


## Project journey

How this project got here, which AI tools were used, what failed, and what Dan kept: **[`JOURNEY.md`](JOURNEY.md)**. That file is the credit record for the build. It stays.
