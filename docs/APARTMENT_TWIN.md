# Apartment twin

This is a **test environment**: a Webots copy of Dan's apartment, with no painted lanes, for free navigation and mapping. It is one piece of the project, not the product. The product is a camera-first warehouse robot ([`NORTH_STAR.md`](NORTH_STAR.md)).

Dan's Halcyon Castle Hills plan A2 (1 bed, 1 bath, about 730–750 sq ft) is the next ButlerBot course after the warehouse. The warehouse world stays the regression course. This world has no lane paint. It is for vision and SLAM later.

Launch it from the repo root. The mapper does not post to the dashboard. The launch script only warns if the dashboard is down:

```bat
powershell -ExecutionPolicy Bypass -File scripts\launch_webots_twin.ps1 -World apartment
```

That opens `webots/worlds/apartment.wbt`. The same name works as `RBM_WORLD=apartment`.

## No foresight

The world is built from Dan's tape and photos. Those numbers are **ground truth for scoring a run after the fact**. They are not a map the robot is allowed to load.

`eval/apartment_ground_truth.json` holds the measured inches, the estimated rooms, the furniture boxes, and the floor-plan frame. The ButlerBot controller may not import or open that file. It has its onboard cameras, radar, IMU, and wheel encoders only, and it has to build its own map. `tests/test_apartment_twin.py` walks the controller package and every module those files import, and fails if any of them name the file.

The `.wbt` geometry is the apartment the sensors will see. It is not a lookup table. The inch table below is for people scoring a run, same as the JSON.

## Frame

Webots R2025a, ENU, Z up.

* +X runs from the bedroom's left wall toward the living room's right wall.
* +Y runs from the kitchen back wall toward the patio / window wall.
* The origin is the interior corner of the bedroom's left wall and the back wall.
* Clear sizes are wall face to wall face. `1 in = 0.0254 m`.

ButlerBot stands in the main room at about `(6.10, 4.70, 0)`, facing +Y toward the patio wall.

## Measured (Dan's tape, 2026-10-25)

Letters match `plan_measure.png`. The test checks A–F against the world within 1 cm, and checks that the G–J openings are at least these widths.

| letter | what | inches | metres |
|---|---|---:|---:|
| A | main living room width, wall to wall | 184 | 4.6736 |
| B | living plus kitchen length, patio wall to back wall | 328 | 8.3312 |
| C | bedroom width | 144 | 3.6576 |
| D | bedroom length | 146 | 3.7084 |
| E | entry hall width, left-block wall to the kitchen cabinets (the fridge). Open floor from the front door up to door G, open to the kitchen on the east | 44 | 1.1176 |
| F | kitchen aisle, island to counter | 38 | 0.9652 |
| G | bedroom doorway at the top of the entry hall (open; turn west into the bedroom; the leaf swings toward the kitchen) | 32 | 0.8128 |
| H | bathroom doorway from the west hallway into the bath (open; no leaf in the opening) | 32 | 0.8128 |
| I | front door (closed), at the bottom of the entry hall | 36 | 0.9144 |
| J | patio door opening (closed stop), shared-wall end of the patio wall | 32 | 0.8128 |
| K | no dining table | — | — |

There is no rug.

Interior floor area of the modeled rooms is about 731 sq ft, inside the stated 730–750 sq ft. That sum uses the estimated partitions below, so it is not itself a tape measurement.

## Estimates

These were read off the plan's proportions or assumed from the photos. They are marked `estimated` in the JSON. Wall thickness is 4 in, so the clear tape lengths above do not include the partitions.

| item | estimate |
|---|---|
| interior wall thickness | 4 in (0.102 m) |
| wall height | 96 in / 8 ft (2.438 m) |
| left block | the bedroom width (C). West column is the bath, full height down to the back wall, 72 in wide, with a closed linen nook in the top-left corner. Middle column, 68 in, holds the walk-in, two closets, the west hallway, and the laundry. East of that column is the entry hall (measured E), open floor, open to the kitchen |
| bathroom | 72 in wide × 178 in deep, the full-height west column. The bedroom walkway opens into its north end, just right of the linen nook. Door H is the open passage in its east wall, from the west hallway |
| linen nook | about 20 × 28 in, closed, top-left corner of the bath under the bedroom wall |
| walk-in closet | 68 in wide × 42 in deep, top of the middle column, under the bedroom wall. Open 32 in door on its bath side |
| pantry and storage | side by side under the walk-in, each 32 in wide × 38 in deep. Closed. The south wall is a solid door line, with no leaf in the hallway |
| west hallway | 68 in wide × 40 in deep, between the closets and the laundry. Opens east into the entry hall and west through door H into the bath. This hallway is not letter E |
| entry hall | measured E, 44 in, from the left-block wall to the fridge. Open floor from the front door north to door G, and open to the kitchen and living room on the east. No wall on that east side |
| laundry | 68 in wide × 46 in deep, bottom of the middle column, beside the lower bath. Open 36 in doorway off the west hallway |
| bedroom-to-bath walkway | 32 in, open, no door leaf, at the left end of the bedroom's inner wall (about 32 to 64 in from the outer wall), just right of the linen nook. Directly above the bath. Not letter H |
| back counter run | fridge, then stove, then cabinets, from the entry hall's east edge to the far exterior wall |
| closet, pantry, storage, and laundry floors | laminate, assumed. The tape names laminate for the main room, kitchen, bathroom, and hallway, and carpet for the bedroom |
| counter depth | 25 in. The fridge is 30 in deep, at the entry end of the run |
| fridge | about 30 in wide by 30 in deep by 70 in tall. Stainless |
| stove | 30 in wide, same depth as the counter |
| island | 132 × 36 in, 36 in high, from the entry hall's east edge to 8 in off the far wall, one measured aisle (F) north of the counter. Granite top, dark cabinets, sink. One stool at the right end |
| bath fixtures | along the outer wall, top to bottom: vanity 20 × 28 in with a sink, toilet 16 × 30 in, tub 60 × 32 in along the back wall. White. The walk from the bedroom to door H stays clear of them |
| carpet lip | 0.5 in (12.7 mm) step where the bedroom carpet meets laminate, at door G and at the bath walkway. Dan described it as slightly raised and roughly flush; the 0.5 in figure is the modeled estimate |

The front door opens into the entry hall. From the top of that hall, door G is an open 32 in passage west into the bedroom. The real leaf swings toward the kitchen and is not a solid in the opening. A hallway runs west from the entry hall, between the two closed closets and the laundry, through door H into the bath. The laundry door opens off that hallway. From the bath, the bedroom walkway leads north into the bedroom. The walk-in opens off the bath. The two small closets and the linen nook are closed. The front door and the patio stop are closed.

## Furniture

Every size and position is an estimate from Dan's photos and his marked-up plan. There is no dining table and no rug. The axis-aligned boxes below are the scoring geometry (`X, Y, Z` inches). Metre coordinates are in `eval/apartment_ground_truth.json`.

Main-room `u` runs from the shared wall to the far exterior wall. `v` runs from the patio wall to the kitchen back wall. Bedroom `x` runs from the outer side wall to the shared wall. Bedroom `y` runs from the patio-side wall to the inner wall.

| piece | size (in) | where |
|---|---|---|
| loveseat | 38 × 72 × 40 | dark brown leather, flush to the shared wall near the patio door, clear of door G |
| end table | 18 × 18 × 24 | loveseat's patio-end inner corner |
| 3-seat sofa | 36 × 80 × 40 | dark brown leather, flush to the far exterior wall near the patio |
| end table | 18 × 18 × 24 | 3-seat sofa's kitchen-side end |
| desk | 24 × 42 × 29 | compact, flush to the far exterior wall below the sofa |
| office chair | 8 × 16 × 40 | black mesh chair tucked to the desk, 8 in past the desk face |
| trash can | 11 × 11 × 15 | against the far wall, south of the desk, inside the desk's depth |
| monitor stand | 12 × 12 × 42 | in the gap between the desk and the sofa, flush to the far wall |
| fridge | 30 × 30 × 70 | stainless, at the entry hall's east edge, start of the back counter |
| stove | 30 × 25 × 36 | in the counter run, after the fridge |
| cabinets | 80 × 25 × 36 | from the stove to the far exterior wall. Uppers are visual only and stay inside the base footprint |
| island | 132 × 36 × 36 | from the entry hall's east edge to 8 in off the far wall, 38 in (F) north of the counter |
| island stool | 18 × 18 × 36 | one wooden stool at the island's right end, on the living-room side, out of the aisle |
| bed | 80 × 60 × 48 | queen, outer/patio corner, long side along the patio wall. 48 in is the headboard height |
| dresser | 19 × 25 × 28 | patio-side corner by the shared wall |
| coat stand | 14 × 23 × 65 | against the outer side wall, below the bed, clear of the bath walkway |
| tub | 60 × 32 × 20 | white, along the back wall at the bath's outer corner |
| toilet | 16 × 30 × 30 | white, on the outer wall between the tub and the vanity |
| vanity | 20 × 28 × 32 | white, with a sink, on the outer wall under the linen nook |

There are no pendant lights.

A 24 in (0.610 m) clear path must remain from the front door through the entry hall into the living room, from the entry hall west through door G into the bedroom, from the entry hall through the west hallway into the bath, from the bath north through the walkway into the bedroom, from the hallway into the laundry, and through the walk-in and the kitchen aisle. The two small closets and the linen nook stay closed, so the path does not enter them. The test inflates every non-floor solid by half of that width and checks those rooms still connect. G, H, F, the entry opening, and the walkway are all wider than 24 in.

## Floors

Each zone is its own floor solid with a `contactMaterial`.

| zone | material | top |
|---|---|---|
| living, kitchen, hallway, bathroom | `laminate` | z = 0 |
| closet, pantry, storage, laundry | `laminate` (assumed) | z = 0 |
| bedroom, and the lip at door G and the bath walkway | `carpet` | z = 0.5 in |

Walls are light greige, doors and trim white, laminate a grey-brown wood, carpet a medium pile.

Grip is the same on both floors (`coulombFriction` 8, `forceDependentSlip` 0.01). Rolling drag is Webots `rollingFriction`: linoleum Crr 0.0061, carpet 2.5× that (0.0153). Coast-down measured carpet 0.0143 versus linoleum 0.0061 (doi:10.1016/j.proeng.2010.04.113). A review of 17 papers puts carpet near 3× linoleum (PMC7863146). The skid-steer has no casters, so the apartment world has no caster contact pairs. The measured lip is about 10 mm and is not a collider. There is no ramp.

| pair | coulombFriction | forceDependentSlip | rollingFriction (y, z) |
|---|---:|---:|---:|
| `drive_wheel` / `laminate` | 8 | 0.01 | 0.0061 |
| `drive_wheel` / `carpet` | 8 | 0.01 | 0.0153 |

**Not wired into the energy model.** `src/twin_energy_cruise.py` still uses the warehouse `drive_wheel` / `default` pair and `DEFAULT_CRR` 0.015. The Crr numbers above are notes for a later hookup.

## Top-down sketch

+Y is up (patio). +X is to the right. Not to scale. Door letters are the tape; the service rooms are estimates.

```
patio wall                    J closed (shared-wall end)
+------------------------------+---------------------------------------+
| BEDROOM  carpet              | LIVING  laminate                      |
| bed               dresser    | loveseat                  sofa        |
| coat                         |                           desk flush  |
| walkway ^                 G >|                                       |
+----+-------------+-----------+                                       |
|nook| WALK-IN                 |                                       |
|van | (opens to the bath)     | entry hall (open to the kitchen, E)   |
|toi +-------------+-----------+                                       |
|    | closet | closet (closed)|                                       |
| H >| west hallway -----------+-->                                    |
|tub +-------------+-----------+ island ========================= stool|
|    | LAUNDRY (door off hall) | aisle 38 in (F)                       |
+----+-------------------------+ fridge | stove | cabinets to far wall-+
 back wall                          I closed, bottom of the entry hall
```

The entry hall is the open 44 in strip east of the laundry, closets, and walk-in. Its east side has no wall. Door G is the opening at the top of that hall. The lower opening in the same wall is the west hallway.

## Mapping run

`apartment.wbt` starts `apartment_mapper` on ButlerBotSkid and `apartment_pose_logger` on a supervisor node under the floor. The mapper builds the grid from `oak_depth`, `oak_gyro`, `oak_imu` roll/pitch, and the wheel encoders. The logger is the only controller that calls the supervisor. The short how-to is in the README under [Usage](../README.md#usage). The full run-by-run record that used to live in the README is [below](#run-by-run-record).

```powershell
powershell -ExecutionPolicy Bypass -File scripts\launch_webots_twin.ps1 -World apartment
python eval\score_apartment_map.py (Get-Content logs\mapping_runs\CURRENT).Trim()
```


## Run-by-run record

Moved here from the root README on 2026-12-04 so the front page stays short. The words below are that README section as it stood on `main` (commit `69f1931`). Later rounds are in [`LOGBOOK.md`](LOGBOOK.md) and [`LESSONS_LEARNED.md`](LESSONS_LEARNED.md). Open pull requests [#45](https://github.com/Daniel7505/robot-battery-monitor/pull/45) and [#47](https://github.com/Daniel7505/robot-battery-monitor/pull/47) are not merged, so they are not part of this record.

### Mapping the apartment

Stage 1 explores `webots/worlds/apartment.wbt` with no map and no true pose. `apartment_mapper` reads the depth camera (`oak_depth`), the color camera (`oak_rgb`), the gyro yaw rate (`oak_gyro`), roll and pitch from `oak_imu`, the two wheel encoders, a ring of short-range sonars, and a downward floor camera (`floor_cam`). It builds a 2D occupancy grid and drives to frontiers until none longer than 0.3 m is reachable. A second controller, `apartment_pose_logger`, is the only process allowed to read the simulator pose. The mapper does not open `eval/apartment_ground_truth.json` or the world file. `tests/test_apartment_twin.py` fails the build if it does.

Run artifacts (`map.npy`, `map_meta.json`, `pose_log.csv`, and the logger's `gt_pose_log.csv`) go under `logs/mapping_runs/<timestamp>/`. That directory is gitignored. `logs/mapping_runs/CURRENT` points at the latest folder.

**Windows (Webots).** From the repo root:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\launch_webots_twin.ps1 -World apartment
```

Optional caps, set in the same terminal before launch: `RBM_MAP_MAX_S` (stop after this many seconds), `RBM_MAP_STRIDE` (depth decimation, default 4), `RBM_MAP_DIR` (run folder). `RBM_FUSION`, `RBM_FLOOR`, and `RBM_LOOP` default on. Set any of them to `0` to turn that part off. `RBM_FLOOR=0` is the run without the downward floor sensor. `RBM_GYRO_CAL_S` (default 3.5) holds the hubs still at the start so the gyro bias can settle. `RBM_STRAIGHT_S` drives both hubs at 0.22 m/s for that many seconds and then stops. It is the open-floor contact check, not an exploration run.

**Score a run.** The scorer is the only tool that reads the tape and the world. It prints occupancy IoU, free-space IoU, coverage %, and mean wall error in cm, and writes `map_vs_ground_truth.png` next to the map.

```powershell
python eval\score_apartment_map.py (Get-Content logs\mapping_runs\CURRENT).Trim()
```

**No Webots.** The same mapper can be driven by a NumPy ray caster (not a Webots render). This is what CI runs:

```powershell
python eval\kinematic_apartment_map.py --steps 1600 --noise
python eval\score_apartment_map.py (Get-Content logs\mapping_runs\CURRENT).Trim()
```

One kinematic run (1600 steps, depth noise on, 64×40 rays) had not finished the frontier search. Honest scores against the tape: occupancy IoU 0.168, free-space IoU 0.673, coverage 91.8%, wall error 17.9 cm. Occupancy IoU stays low because walls are thin and furniture is only partly seen. That number is not a Webots run.

The first Webots run (R2025a, fast, no rendering) scored occupancy IoU 0.232, free-space IoU 0.641, coverage 90.5%, wall error 38.9 cm, and printed `MAPPING done` at 355 s. The robot was physically stuck by the bedroom doorway for most of that time. `oak_gyro` reads +0.001 rad/s at rest, and integrating that bias walked the heading about 14° while the hubs were still. Wheel slip after that added false travel, and the warped grid looked closed. The mapper now learns that rest bias and does not integrate it, drops encoder travel when a wall in view does not move, backs up and blacklists the frontier when the body is not progressing, and will not declare done in the few seconds after a slip. A correlative match of the depth scan against occupied cells (Olson, *Real-Time Correlative Scan Matching*, ICRA 2009) corrects translation and yaw when the match beats the current pose by a clear margin. The step is capped, and a scan into a contact is not used. The inertial unit's yaw is not fused: in Webots it is a world heading.

The second Webots run, with that bias fix, scored occupancy IoU 0.180, free-space IoU 0.657, coverage 93.8%, wall error 28.4 cm, and printed `MAPPING done` at 229 s. Heading error was about 9° at the end. From 140–200 s the body was pressed into the wall beside the bath opening, inside the depth camera's 0.35 m minimum, so the range image was empty and the old slip check never fired. The encoders counted about 6.5 m. An empty forward view is now contact: that wheel travel is dropped, the drive does not keep going forward, and `done` stays off while the pose is blind or the latest scan fits the map better somewhere else. Doorway goals are the centre of the opening. A bumper was not added to the shared robot; a new collision shape would change warehouse contact. Wheel-motor torque at a speed the hubs are already reaching is rolling friction, not a contact flag, so it is not used as one.

The third Webots run kept heading to about +3°, then printed `MAPPING done` at 88 s after the living room and a corner of the kitchen. Scores: occupancy IoU 0.162, free-space IoU 0.625, coverage 86.7%, wall error 24.9 cm. It stalled on the bedroom doorway, backed up, banned that opening, and finished while it was still driving. Bans now expire, a contact does not black out the whole doorway, and `done` waits for a final scan plus a few seconds stopped with no reachable frontier. Planning inflation is 0.20 m, the tire radius, because 0.26 m plus a smeared jamb leaves no path through the 0.81 m opening. A stall no longer paints a permanent cell 0.28 m ahead of the nose: that point is the opening, while the tire is the part that meets the jamb, and a latched cell there is what closed the door. Contact only reinforces a wall the depth camera has already seen, and a free ray can wear that mark back down. The mapper prints contact, backup, blacklist, goal, and the done reason. Encoder travel is dropped while a forward command is skidding or the view is blind. The reverse that leaves that wall is kept, and it lasts long enough to clear the camera's minimum range. A door jamb is a shoulder to steer past, not a wall to stop for: stopping on the jamb is what turned the robot away from the bedroom door and the hallway. The goal is placed in the room beyond the opening, so the robot drives through instead of spinning in the doorway. The pose logger quits the world when the mapper writes `mapping_done`.

A headless R2025a run of that code (`--mode=fast --no-rendering`) did not finish on its own. The time cap stopped it at 540 s. The true pose went through the west hallway and into the bath, and reached the north end of the bath (about 1.35, 4.40), short of the bedroom. It did not enter the bedroom, the walk-in, or the laundry. Scores: occupancy IoU 0.156, free-space IoU 0.631, coverage 94.8%, wall error 30.6 cm. Coverage is above run 2. The other three are not. The odometry pose at the cap was several metres off the true pose, and the scored map is rotated. `done` was the cap, not a stopped hold with no frontier left.

The scan match is now a search over x, y, and yaw, not a yaw trim. A step is applied only when it beats the current pose, a second scan agrees, and the move stays inside 5 cm and 0.02 rad. A wider search was tried and walked the pose onto the wrong wall, so the window is 16 cm and 0.08 rad. Three headless seeds of that code (the stock heading, and the same world with the start heading shifted by +0.40 rad and −0.35 rad) all stopped on the 600 s cap. None entered the bedroom, the bath, the walk-in, or the laundry. Door G was not crossed. The stock-heading true pose did reach the west hallway. Final position error was 0.53 m, 2.30 m, and 2.50 m. Scores did not beat run 2: the best occupancy IoU was 0.165, and only the stock heading's wall error (24.9 cm) was under 28 cm. `done` was the cap in every seed.

The pose update fuses wheel travel, gyro yaw, depth-corner visual odometry, and a downward floor camera. The floor camera sits 4 cm above the ground. Its frame-to-frame shift is phase correlation (Kuglin and Hines, 1975), scaled by the nominal height, with pixel noise, a scale error when the floor height changes, and a reject when the image has no texture. The gain is a scalar Kalman weight on x, y, and yaw (Thrun, Burgard, and Fox, *Probabilistic Robotics*). If the floor image, or a forward view that should have moved by several pixels, stays still while the hubs turn, that wheel step is dropped as slip. A fast yaw between frames is left to the gyro: the patch search cannot follow a spin, and applying it opened a false frontier. Loop closure recognizes a place when several landmark distances agree, allows one object to have moved, checks the correction against the distance travelled, and spreads it back along the keyframes. The same match has to agree twice, and the next closure waits for another 2.5 m of travel. One pass was not enough: about thirty wrong votes on `b833bf4` wiped the occupancy grid (IoU 0.055). The correlative scan match (Olson, ICRA 2009) is only the done-gate disagree check. The stop distance is the warehouse shape (`stop_distance_m`: standoff, lag, and `v² / 2a`) measured from the shell, with a few centimetres of standoff so an 0.81 m door still fits, plus a ring of short-range sonars for the depth camera's blind hole inside 0.35 m. Those sensors are an opt-in `mappingSensors` field. Warehouse instances leave it off, and the expanded warehouse robot is unchanged.

Headless scores of that stack on `cabddd3`, Webots R2025a, `--mode=fast --no-rendering`, stock spawn heading, cap 600 s. Every run printed `MAPPING time cap`. None was the stopped-hold finish. Door G was not crossed (true x stayed above 3.77). The bedroom, bath, walk-in, and laundry were not entered. The other two start headings were not run: the stock heading already missed the door and the finish. RTAB-Map is not installed in this environment and the apt cache has no `rtabmap` package, so it was not scored as a yardstick. It is BSD-licensed (Mathieu Labbé and François Michaud) and is not part of this pipeline.

Position error is the odometry pose, turned by the spawn heading, against `gt_pose_log.csv` at the cap. The baseline is the stock-heading seed on `5574389`: occupancy IoU 0.162, free IoU 0.537, coverage 77.8%, wall error 24.9 cm, position error 0.53 m.

| | Baseline `5574389` | Bubble only | Fusion, no floor | Fusion + floor | Loop, unguarded | Loop, two looks |
|---|---:|---:|---:|---:|---:|---:|
| Occupancy IoU | 0.162 | 0.200 | 0.182 | 0.167 | 0.055 | 0.211 |
| Free-space IoU | 0.537 | 0.576 | 0.608 | 0.603 | 0.554 | 0.632 |
| Coverage | 77.8% | 85.8% | 90.5% | 94.8% | 73.5% | 85.2% |
| Wall error | 24.9 cm | 35.8 cm | 33.2 cm | 36.2 cm | 30.0 cm | 22.9 cm |
| Final position error | 0.53 m | 0.93 m | 0.23 m | 1.80 m | 0.57 m | 0.37 m |
| Median position error | — | 0.39 m | 0.38 m | 0.21 m | 0.41 m | 0.22 m |
| Floor/visual slip lines | — | 0 | 0 | 75 | 145 | 2616 |
| Stopped | time cap | time cap | time cap | time cap | time cap | time cap |

The floor sensor is the pair in the middle, same code, `RBM_FLOOR` on or off, loop off. It did not cut the final position error: 1.80 m with the floor camera, 0.23 m without it. The median along the run did drop, from 0.38 m to 0.21 m. With the floor camera the error sat near 0.11–0.19 m from 200 s to 500 s, then the last minute drove back across the main room on a heading that was already about 30° off and the final error went to 1.80 m. Without it the final error was 0.23 m and the wall error was still 33 cm. The two-look loop run did not actually close a loop. Its wall error (22.9 cm) and occupancy IoU (0.211) are the best of these seeds, and the final position error (0.37 m) is under the 0.53 m baseline. It still hit the time cap, the floor sensor rejected a wheel step 2616 times, and the true pose never left the main room. No seed met the whole bar: cross door G, finish on the done gate, and beat both the wall error and the position error.

The 30–40° heading walk is the `oak_gyro` lookup. It adds about +0.001 rad/s at every rate, and 600 s of that is 0.6 rad, about 34°. The rest learner only updates while the hubs are still. Once exploration started they were not, so the bias stayed at 0 and the raw rate was integrated the whole run. Wheel yaw diverges from the gyro in a turn, and subtracting it pulled a good bias off (a half-second "straight" window walked 0.00094 rad/s down to 0.00045, and the heading was about 13° off at 600 s). That window is gone. Wheel yaw is logged and left out of the bias. The floor update writes no yaw: `floor_applied_yaw` is 0 on every step. Depth-corner visual odometry and a match of a depth wall line against occupied cells the robot already painted each moved the heading by a few degrees at most. The line match uses the angle between the two lines. It does not assume the walls sit on a compass direction.

The mapper now holds the motors at 0 for 3.5 s before the first move. The bias settles at 0.00094 rad/s and stays there unless the hubs are still again. Three headless seeds of fusion + floor + two-look loop on `83ba2be` (Webots R2025a, `--mode=fast --no-rendering`, cap 600 s, stock heading and the same world with the start heading shifted by +0.40 rad and −0.35 rad) all ended under 5°. Heading error in degrees, fused yaw against the pose logger, spawn heading removed:

| t (s) | Stock | +0.40 rad | −0.35 rad |
|---:|---:|---:|---:|
| 60 | −0.51 | −2.48 | +4.03 |
| 120 | +0.56 | −2.08 | +3.50 |
| 180 | +0.69 | −0.44 | +5.57 |
| 240 | +2.09 | −1.35 | +3.36 |
| 300 | +2.94 | +0.25 | +3.75 |
| 360 | +4.23 | +0.97 | +5.90 |
| 420 | +4.82 | +1.92 | +7.75 |
| 480 | +3.64 | +3.06 | +7.66 |
| 540 | +1.10 | +2.40 | +3.39 |
| 600 | +0.74 | −2.68 | +1.42 |

The −0.35 seed peaked at +7.8° in the middle. That is the gyro's rate noise (about 5% of the reading) during spins, on top of a bias that was already removed. On the +0.40 seed the robot sat against a wall with the encoders frozen and the body still turning, and the rest learner ran again: the bias went from 0.00094 to 0.00195 at 540 s and back to 0.00101 at 600 s. The end error was still −2.68°.

The same three seeds, scored the same way as the table above. Every one printed `MAPPING time cap` and then `MAPPING done` at 600 s. That is the cap, not a stopped hold. Door G is the west wall at about x = 3.71. Crossing means the true pose went below x = 3.70.

| | Stock | +0.40 rad | −0.35 rad |
|---|---:|---:|---:|
| Occupancy IoU | 0.170 | 0.170 | 0.081 |
| Free-space IoU | 0.639 | 0.509 | 0.579 |
| Coverage | 93.8% | 96.6% | 79.8% |
| Wall error | 24.8 cm | 31.4 cm | 29.3 cm |
| Final position error | 0.41 m | 11.00 m | 0.75 m |
| Median position error | 0.27 m | 1.02 m | 0.42 m |
| Floor slip lines | 54 | 16 | 52 |
| End heading error | +0.74° | −2.68° | +1.42° |
| Door G | stayed east (min x 3.89) | crossed at 267 s | stayed east (min x 3.84) |
| Stopped | time cap | time cap | time cap |

The stock seed beats the `5574389` baseline on occupancy IoU (0.170 vs 0.162), free-space IoU, coverage, wall error (24.8 cm vs 24.9 cm), and final position error (0.41 m vs 0.53 m). It does not beat the two-look wall error (22.9 cm) or the no-floor position error (0.23 m). The +0.40 seed is the one that crossed door G: first true pose below x = 3.70 at t = 266.7 s (x = 3.698, y = 1.619), then 41663 steps on the west side, ending at (2.95, 2.11). Its odometry ended at (9.17, 0.11). The largest single odometry step was 2.4 cm, so the 11 m is accumulated while the body was pressed into that wall. The bedroom, bath, walk-in, and laundry were not entered on any seed. RTAB-Map is not installed here and the apt cache has no `rtabmap` package, so it was not scored. It is BSD-licensed (Mathieu Labbé and François Michaud) and is not part of this pipeline.

End heading is under 5° on all three seeds. Door G was crossed on the +0.40 seed. None of the three finished through the done gate before the cap.

**Wheel contact.** The 2616 rejected steps on the two-look run are the floor-flow gate (`floor slip, wheel motion rejected`), not tires floating off the floor. A straight drive in the main room (`RBM_STRAIGHT_S`, both hubs 0.22 m/s, Webots R2025a, fast, no main-view rendering) was logged by the pose logger: per-wheel contact points, and true speed from the pose, against encoder speed. The laminate top is at z = 0. The drive-wheel cylinders have radius 0.08 m and their centres sit at z = 0.08 m, so they meet that face. Contact properties for `drive_wheel` on laminate are mu 8, force-dependent slip 0.01, soft CFM 1e-6, soft ERP 0.7. The body mass is 3.2 kg with the centre of mass at z = 0.12 m. `basicTimeStep` is 8 ms. The world and the proto were not changed: the settled contact was already right, and the warehouse robot hash is unchanged. The open-floor slip count is the same before and after the heading work.

Once the start-up pitch had settled (t > 0.52 s, hubs commanded, true speed above 0.15 m/s), 0 of 736 steps had |encoder − true| / encoder above 15%. Mean encoder speed 0.220 m/s, mean true speed 0.220 m/s, largest gap 0.015 m/s. Both tires had two floor contacts on 893 of 899 steps. Wheel centres stayed at z = 0.080 m and the body at z ≈ 0. Wall-contact steps: 0. The other six steps are a 24 ms unload at the start of the push (t = 0.464–0.480) and a 24 ms unload when the motors stop (t = 6.52–6.536). The catch casters are spheres of radius 0.04 m centred at z = 0.044 m, so their bottoms sit 4 mm above the tire contact, and the body leans about 2° (up component 0.9993) until two of them touch. That pitch unloads the tires for those three steps each way. It is the caster clearance already in the proto. Steady driving on open floor does not slip.

During the three exploration seeds, encoder axle speed against body speed along the true heading, with no wheel or caster wall contact, a hub command above 0.4 rad/s, true forward speed above 0.08 m/s, and t > 5 s: stock 1028 of 40182 steps (2.6%, mean encoder − true +0.003 m/s, both tires on the floor 98.8% of those steps), +0.40 rad 1891 of 31332 (6.0%, mean +0.000 m/s, 98.3% in contact), −0.35 rad 959 of 39599 (2.4%, mean +0.004 m/s, 99.0% in contact). The higher +0.40 rate is the long press against the west wall, where contact flickers on and off. Wall-contact rows, separate from that slip count: stock 843, all with x in 4.69–4.80 m and y in 0.73–0.92 m (south side of the main room); +0.40 rad 16415, all with x in 2.91–3.20 m and y in 2.07–2.14 m (the west side of door G); −0.35 rad 957, mostly x 4.7–5.3 m and y near 0.9–1.0 m, plus a smaller cluster near y = 2.5 m. A 4 s straight probe of the floor camera, sampled the way the fusion samples it, measured a shift of −0.34 m against about 0.88 m of true travel (29 frames, texture std 7.4). The disagreement gate drops that update. The same gate is what fired 54, 16, and 52 times on these seeds, down from 2616.

The +0.40 wedge was a side press on the door frame. The forward depth still saw the room, a slow hub command never tripped the one-step stall check, and odometry translation kept the progress timer alive. The mapper now freezes wheel translation when the depth scene, the floor flow, and visual odometry are all still while the hubs are commanded, and it backs away from a side that stays inside 9 cm until that sonar gap opens.

Before each pursuit segment it also sweeps the 0.39 m shell plus a 3 cm margin along the next 0.55 m of the commanded arc, including the swing of a turn, and checks those cells against occupied cells on the robot's own grid. Unknown cells are not walls. Cells the shell already covers are ignored. If the sweep clips, the command becomes a wider arc, a straight pass at 0.12 m/s, a spin toward the next path segment, or a stop. Outside a doorway the robot spins onto the centre-line heading and then drives straight. Once both side sonars see the frame, a small centering yaw remains and the sweep can still reject it. Side-escape reverses are not swept. The 2 s note and the `MAPPING done` line print the counts.

Three headless seeds of that stack on `0a2348b` (same worlds, cap, and sensor flags as the table above). Heading error in degrees, fused yaw against the pose logger, spawn heading removed:

| t (s) | Stock | +0.40 rad | −0.35 rad |
|---:|---:|---:|---:|
| 60 | +1.38 | −2.11 | +5.38 |
| 120 | +1.20 | −0.67 | +3.65 |
| 180 | +0.74 | +1.25 | +1.93 |
| 240 | −0.59 | +1.24 | +1.36 |
| 300 | −0.06 | +0.63 | +1.55 |
| 360 | −0.12 | −1.58 | +1.69 |
| 420 | +0.14 | −1.07 | +0.94 |
| 480 | +0.35 | −0.98 | +1.72 |
| 540 | +1.07 | −1.56 | +3.03 |
| 600 | +2.84 | −1.25 | −1.15 |

| | Stock | +0.40 rad | −0.35 rad |
|---|---:|---:|---:|
| Occupancy IoU | 0.198 | 0.163 | 0.239 |
| Free-space IoU | 0.600 | 0.625 | 0.556 |
| Coverage | 85.0% | 88.0% | 95.7% |
| Wall error | 23.7 cm | 18.1 cm | 39.0 cm |
| Final position error | 0.31 m | 0.30 m | 2.17 m |
| Median position error | 0.31 m | 0.25 m | 0.33 m |
| Floor slip lines | 17 | 1 | 270 |
| End heading error | +2.84° | −1.25° | −1.15° |
| Door G | stayed east (min x 3.90) | stayed east (min x 3.80) | crossed at 184 s, back by 191 s |
| Stopped | time cap | time cap | time cap |
| Sweep checks | 65369 | 65285 | 51839 |
| Sweep rejected | 14059 (21.5%) | 15659 (24.0%) | 15682 (30.3%) |
| Wider arc | 2051 | 1415 | 3807 |
| Lined up in place | 8577 | 8369 | 1772 |
| Straightened | 4049 | 4119 | 2128 |
| Stopped by the sweep | 6891 | 9717 | 8666 |

Door G wall-contact rows are 0, 0, and 0. On `83ba2be` those counts were 843, 16415, and 957, and the +0.40 odometry ended 11 m away while the body sat on the west jamb. On this run the +0.40 final position error is 0.30 m. The −0.35 seed is the one that crossed the opening: first true x below 3.70 at t = 184.1 s (x = 3.700, y = 1.962), 848 steps west of the wall, deepest x = 3.47, back on the east side by t = 190.9 s. It entered the hall and did not reach the bedroom, the bath, the walk-in, or the laundry. Neither did the other two seeds. Every seed printed `MAPPING time cap` at 600 s. That is the cap, not the stopped-hold finish.

The −0.35 seed still collected 11483 wall-contact rows, all at x 3.90–3.97 m and y 4.44–4.76 m, the east face of the north end of the shared wall. That is not the door opening (the opening is y 1.27–2.29). Its odometry ended at (−4.76, 2.83) against a true pose of (3.90, 1.78), which is the 2.17 m final error and the 39 cm wall error. End heading is under 5° on all three seeds. The lineup and straight counts include doorway approaches whose sweep was already clear, so those two plus the wider-arc and stop counts add up to more than the rejected count. A rejected move is one the sweep changed because the shell would have entered an occupied cell.

That cluster was the tail, not a frozen encoder and not door G. Heading stayed near 0, so the wall was behind the shell. The rear sonar origin sits inside the face and reads the 0.02 m lookup floor, the bubble called the gap blocked, and the pivot backup reversed, which drove the tail in further. About half the commands in that stretch were both wheels in reverse. True forward speed was about zero while the encoders kept integrating. Visual odometry returned no sample when the forward view had too few corners, so the three-sensor pin never closed. A sweep stop shorter than 0.25 s also wiped the still window. Depth of the room ahead does not change when the tail slides on a wall behind the camera, and the footprint sweep only tests cells the robot has already marked occupied.

The same seed turned around about 7 s after it entered the hall because a replan replaced the goal whenever the new frontier was more than 1.2 m away. A clear straight sweep in a doorway approach or mouth now commits that heading for 16 s, and frontiers behind it are scored at a quarter. An unchanged forward image is a still vote for the pin and does not write yaw. A commanded spin does not integrate encoder translation. The forward radar no longer counts as a shell block when the bubble is open: a return inside 0.45 m was spinning the robot in place and reversing every time the depth shoulders swapped. The footprint margin is 2 cm and the sweep horizon is 0.35 m. Three centimetres on a 5 cm cell, and a 0.55 m lookahead, were stopping straight passes the next step would recheck.

Three headless seeds of that stack on `146611c`. Heading error in degrees:

| t (s) | Stock | +0.40 rad | −0.35 rad |
|---:|---:|---:|---:|
| 60 | +1.97 | −1.84 | +6.58 |
| 120 | +1.13 | −2.64 | +6.91 |
| 180 | −0.13 | −1.75 | +6.56 |
| 240 | +0.78 | −2.49 | +7.48 |
| 300 | +0.07 | −3.45 | +9.05 |
| 360 | +1.71 | −3.15 | +7.99 |
| 420 | +3.32 | −4.13 | +8.15 |
| 480 | +4.07 | −5.84 | +7.70 |
| 540 | +4.27 | −5.04 | +5.34 |
| 600 | +6.44 | −5.96 | +5.02 |

| | Stock | +0.40 rad | −0.35 rad |
|---|---:|---:|---:|
| Occupancy IoU | 0.159 | 0.069 | 0.122 |
| Free-space IoU | 0.595 | 0.629 | 0.621 |
| Coverage | 89.4% | 84.4% | 89.3% |
| Wall error | 35.5 cm | 29.0 cm | 26.1 cm |
| Final position error | 1.39 m | 1.24 m | 0.51 m |
| Median position error | 1.07 m | 0.35 m | 0.52 m |
| Floor slip lines | 285 | 96 | 32 |
| End heading error | +6.44° | −5.96° | +5.02° |
| Door G | stayed east (min x 3.88) | crossed at 488 s, hall only | crossed at 167 s, back east |
| Stopped | time cap | time cap | time cap |
| Sweep checks | 60290 | 67590 | 68079 |
| Sweep rejected | 14556 (24.1%) | 8164 (12.1%) | 9396 (13.8%) |
| Wider arc | 6929 | 2615 | 2088 |
| Lined up in place | 2603 | 11086 | 15330 |
| Straightened | 4519 | 1000 | 2627 |
| Stopped by the sweep | 1804 (3.0%) | 3855 (5.7%) | 4690 (6.9%) |
| Wall-contact rows | 540 | 0 | 0 |
| Longest wall press | 3.69 s | 0 | 0 |

Door G wall-contact rows are again 0, 0, and 0. The stock contacts are 540 rows at x 3.90–3.96 m and y 5.48–5.54 m, the east face north of the shared wall, in three episodes, two of them longer than 2 s (longest 3.69 s at t = 123 s). The +0.40 seed crossed at t = 487.9 s (x = 3.700, y = 1.941) and spent 4518 steps west of the wall, in the hall. The −0.35 seed crossed at t = 167.3 s (x = 3.700, y = 1.793), spent 2709 steps west, and was back on the east side by the end (true pose 4.22, 1.17). No seed entered the bedroom, the bath, the walk-in, or the laundry. Every seed printed `MAPPING time cap`. Sweep stops fell from 10.6%, 14.9%, and 16.7% of checks on `0a2348b` to 3.0%, 5.7%, and 6.9%.

The success bar was not met. No seed reached the bedroom. The stock seed has wall-press episodes longer than 2 s. Final position error is 1.39 m, 1.24 m, and 0.51 m, all above 0.3 m. End heading is above 5° on the stock and +0.40 seeds. An intermediate revision (`5f5feb4`) had no wall-press episode longer than 2 s (13, 0, and 0 contact rows; longest 0.08 s) and final position error 0.68 m, 0.87 m, and 0.54 m, and the −0.35 seed reached the hall at t = 550 s. It also missed the bedroom and the 0.3 m position bar. The radar change on `146611c` is what brought the 3.69 s press back.

`python3 eval/run_mapping_scenarios.py` runs five headless checks (door crossing, tail escape, closed loop, head-on stop, backup). The robot is not given the spawn. On `c407498` the loop passed (heading +0.46°, position 1.2 cm) and the tail escaped with a 0.03 s press. The bubble quit while the body was still at 0.24 m/s, and the door run never entered the hall. The first tail judge failed at a 0.42 m walk by summing a pin-snap sawtooth; the net chord while the body stayed inside a 3 cm box was 2.3 cm. On `38444db` all five pass. The door run from a lined-up spawn reached x = 1.22 and finished at (1.51, 2.36) on the bedroom side, contacts 0. The closed loop finished at +0.15° and 1.1 cm, with visual yaw held at 0. The head-on stop and the backup both ended at 0 m/s short of the wall.

Heading on the open square was already under half a degree once still-image samples stopped writing yaw. The remaining long-run pull was a visual yaw gain of about 0.4, about +0.005 rad on that square. `38444db` leaves heading on the gyro. A rear depth camera covers reverse, the tail pin, and visual tracking when the forward view has no corners. Frontiers past a doorway the robot segmented itself score higher, and a crossing in front of the robot outranks a larger crossing behind it. The map is labelled `room_1`, `room_2`, … with no prior room count. A passage is named `hall` only when the robot's own grid shows one. The scorer is the only step that compares those labels with the four rooms and the hallway.

Three headless seeds of that stack on `38444db`. Heading error in degrees:

| t (s) | Stock | +0.40 rad | −0.35 rad |
|---:|---:|---:|---:|
| 60 | −1.40 | −4.97 | +3.37 |
| 120 | −1.63 | −4.82 | +4.06 |
| 180 | −0.23 | −3.88 | +3.81 |
| 240 | +0.52 | −4.13 | +3.16 |
| 300 | +0.45 | −4.31 | +3.85 |
| 360 | −0.12 | −4.17 | +5.86 |
| 420 | −0.13 | −4.89 | +4.58 |
| 480 | −1.71 | −4.32 | +5.18 |
| 540 | −0.30 | −4.10 | +4.12 |
| 600 | −0.53 | −6.00 | +4.30 |

| | Stock | +0.40 rad | −0.35 rad |
|---|---:|---:|---:|
| Occupancy IoU | 0.170 | 0.130 | 0.134 |
| Free-space IoU | 0.658 | 0.605 | 0.652 |
| Coverage | 94.4% | 88.1% | 94.6% |
| Wall error | 22.4 cm | 20.4 cm | 24.6 cm |
| Final position error | 0.43 m | 0.34 m | 0.60 m |
| Median position error | 0.34 m | 0.25 m | 0.38 m |
| Floor slip lines | 101 | 1 | 4 |
| End heading error | −0.53° | −6.00° | +4.30° |
| Visual yaw applied | 0 | 0 | 0 |
| Door G | hall at 568 s, ended in the hall (min x 2.88) | hall at 138 s, ended in the living room (min x 2.63) | hall at 37 s, bath at 122 s, ended in the bath (min x 0.57) |
| Bedroom | not entered | not entered | not entered |
| Stopped | time cap | time cap | time cap |
| Sweep checks | 66595 | 68159 | 53634 |
| Sweep rejected | 9983 (15.0%) | 3724 (5.5%) | 16643 (31.0%) |
| Wider arc | 3331 | 1232 | 7481 |
| Lined up in place | 4133 | 14623 | 2449 |
| Straightened | 2360 | 1661 | 854 |
| Stopped by the sweep | 3302 (5.0%) | 776 (1.1%) | 7550 (14.1%) |
| Wall-contact rows | 27 | 0 | 136 |
| Longest wall press | 0.39 s | 0 | 0.26 s |

The stock 27 contact rows are one 0.39 s episode at x 4.72–4.77 m, y 1.43–1.48 m. The −0.35 seed's 136 rows are 41 episodes, the longest 0.26 s, at x 1.63–1.64 m, y 2.12 m, inside the bath. No episode is longer than 2 s. The −0.35 seed is the first of these runs to enter the bath. No seed's body entered the bedroom. The success bar was not met: position error is above 0.3 m on every seed, and the +0.40 end heading is 6.0°.

Rooms the scorer matched at overlap 0.15 or better. The label is the robot's own name for the region that covered that floor. Living, kitchen, and the bedroom floor share `room_1` on every seed, and the body never stood in the bedroom, so that overlap is one segment warped across those floors.

| Floor | Stock | +0.40 rad | −0.35 rad |
|---|---|---|---|
| Living | room_1 (0.95) | room_1 (0.94) | room_1 (0.97) |
| Kitchen | room_1 (0.78) | room_1 (0.70) | room_1 (0.86) |
| Bedroom | room_1 (0.92) | room_1 (0.89) | room_1 (0.81) |
| Bath | room_5 (0.37) | room_3 (0.36) | room_2 (0.42) |
| Hall | room_2 (0.57) | room_3 (0.49) | room_1 (0.16) |

Distinct labels: stock `room_1`–`room_5`, +0.40 `room_1`–`room_3`, −0.35 `room_1` and `room_2`. None of the three maps used the name `hall`. The stock hall is its own region (`room_2`). On +0.40 the hall shares `room_3` with the bath. On −0.35 the hall's overlap is 0.16 with the main-room label.

Eight headless seeds on `69dcb93`, 600 s, fusion + floor + two-look loop. Spawns are in the living room with clearance of at least 0.69 m. The three historical headings are included. The carpet step the casters climb is a ramp; the bedroom floor height is unchanged. Saved room labels are only cells the shell covered.

Heading error in degrees. The +0.40 column is no longer −5° at t = 60 s. Wall yaw applied on that seed is 0 through t = 180 s.

| t (s) | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 60 | −1.41 | −0.24 | +1.59 | +0.63 | +0.37 | −1.16 | −0.14 | +0.24 |
| 120 | −1.14 | −0.40 | +1.41 | +1.58 | +1.91 | −0.32 | −0.46 | −0.00 |
| 180 | −0.58 | −4.24 | +2.94 | +0.71 | +3.87 | −0.28 | −2.42 | −0.00 |
| 240 | +1.26 | −3.85 | −18.54 | +0.47 | +5.25 | −0.54 | −4.08 | −1.07 |
| 300 | +1.71 | −3.21 | −33.37 | +0.98 | +5.23 | +1.18 | −5.72 | −0.05 |
| 360 | +2.83 | −3.64 | −42.82 | +1.71 | +4.73 | −1.47 | −5.10 | −1.08 |
| 420 | +5.06 | −1.23 | −42.87 | +1.58 | +5.80 | −3.61 | −2.38 | −2.26 |
| 480 | +6.67 | −2.38 | −33.72 | +1.03 | +4.95 | −3.29 | −3.10 | −2.98 |
| 540 | +7.70 | −1.45 | −30.21 | −0.33 | +5.82 | −2.87 | −4.43 | −2.27 |
| 600 | +10.15 | −0.39 | −25.49 | −0.26 | +3.83 | −3.17 | −5.10 | −3.43 |

| | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Spawn | (6.10, 4.70) +90° | (6.10, 4.70) +113° | (6.10, 4.70) +70° | (5.40, 3.80) 0° | (6.60, 3.90) 180° | (4.90, 4.50) +40° | (5.80, 5.60) +126° | (6.40, 6.30) −69° |
| Occupancy IoU | 0.155 | 0.146 | 0.104 | 0.264 | 0.196 | 0.177 | 0.163 | 0.159 |
| Free-space IoU | 0.652 | 0.625 | 0.575 | 0.686 | 0.625 | 0.610 | 0.629 | 0.628 |
| Coverage | 97.5% | 96.2% | 87.7% | 92.4% | 89.4% | 89.4% | 92.6% | 93.3% |
| Wall error | 20.9 cm | 33.6 cm | 39.0 cm | 15.4 cm | 30.2 cm | 27.8 cm | 30.4 cm | 26.9 cm |
| Final position error | 0.44 m | 1.08 m | 2.99 m | 0.21 m | 1.08 m | 0.84 m | 0.83 m | 0.70 m |
| Bedroom entry | no | 63 s | 66 s | 27 s | no | 35 s | 143 s | 126 s |
| Bath entry | 261 s | 261 s | 151 s | 480 s | no | no | no | 247 s |
| Hall entry | 148 s | no | no | 521 s | 567 s | 369 s | 597 s | 340 s |
| Longest wall press | 0.76 s | 0 | 2.17 s | 0.21 s | 0 | 2.27 s | 1.63 s | 1.71 s |
| Wall-contact rows | 131 | 0 | 1442 | 232 | 0 | 1575 | 427 | 338 |
| Floor slip lines | 30 | 5 | 69 | 2 | 7 | 202 | 1 | 7 |
| Stopped | time cap | time cap | time cap | time cap | time cap | time cap | time cap | time cap |

Six of the eight bodies entered the bedroom. The east seed is the one under the 0.3 m position bar (0.21 m) and under 2° of heading at the end. The +0.40 end heading is −0.39°. Its early offset is gone: −0.24° at t = 60 s, and the wall-yaw sum is still 0. The later −4.24° at t = 180 s is gyro walk while the body sat on the bedroom threshold, not a startup nudge. The −0.35 seed's heading leaves the band after t = 200 s (wall yaw only −1.4° by t = 240 s; the rest is gyro during a press). Position error above 0.3 m is concentrated in a few stretches, written up on the pull request. Room labels below count only space the shell covered. A doorway split shows up when the bedroom label differs from the living room.

| Floor | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---|---|---|---|---|---|---|---|---|
| Living | room_1 (0.09) | room_1 (0.16) | room_6 (0.16) | room_1 (0.04) | room_1 (0.07) | room_1 (0.30) | room_2 (0.20) | room_3 (0.09) |
| Kitchen | room_1 (0.03) | — | — | room_1 (0.05) | room_1 (0.17) | room_1 (0.02) | room_2 (0.01) | room_3 (0.08) |
| Bedroom | room_4 (0.00) | room_1 (0.37) | room_8 (0.19) | room_7 (0.26) | room_1 (0.03) | room_1 (0.19) | room_4 (0.20) | room_3 (0.25) |
| Bath | room_4 (0.09) | room_1 (0.04) | — | room_6 (0.08) | room_4 (0.02) | — | — | room_1 (0.20) |
| Hall | room_1 (0.63) | — | — | room_5 (0.41) | room_1 (0.47) | room_1 (0.69) | room_2 (0.46) | room_3 (0.35) |

Overlap under 0.15 is listed anyway so a seen-through cell is not mistaken for a visit. The bedroom is its own region on the −0.35 seed (`room_8`), the east seed (`room_7`), and the north seed (`room_4`). On +0.40, SW, and south it still shares the living-room label. The kitchen aisle is as wide as the kitchen, so a clearance neck does not split it from the living room on these maps. The west seed is the one that used the name `hall`.

Eight headless seeds on `828e01d`, same living-room spawns and the same 600 s cap. Door and bedroom scenarios passed on this commit before the seeds (bedroom body inside at 23 s, longest press 0). When depth, the downward floor image, and vision agree the shell is still, translation and gyro-integrated yaw freeze, including while the wheels spin. A commanded press that stays in that agreement backs off after 0.70 s. The carpet ramp stays in `f2ccd13` only.

Heading error in degrees, spawn yaw removed.

| t (s) | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 60 | −1.45 | −0.61 | +1.27 | −0.40 | −0.62 | −0.69 | +0.04 | +13.02 |
| 120 | −0.47 | −5.55 | +1.04 | −1.70 | +3.07 | +0.88 | −0.29 | −23.44 |
| 180 | −1.56 | −5.55 | +1.73 | +0.07 | +8.15 | +2.68 | −2.00 | −21.46 |
| 240 | −2.56 | −5.66 | +4.82 | +0.92 | +7.66 | +4.27 | −2.86 | −22.57 |
| 300 | −6.14 | +1.93 | +0.91 | +1.06 | +8.01 | +5.89 | −3.98 | −22.87 |
| 360 | −5.65 | +2.39 | −6.80 | +0.97 | +7.87 | +6.58 | −5.01 | −22.47 |
| 420 | −6.39 | +2.45 | −1.75 | +0.56 | +7.82 | +6.86 | −4.19 | −21.06 |
| 480 | −6.29 | +4.18 | −0.35 | +0.34 | +8.35 | +7.23 | +5.11 | −21.08 |
| 540 | −6.29 | +2.29 | −0.92 | +1.43 | +9.38 | +5.54 | +3.52 | −20.60 |
| 600 | −0.21 | +2.53 | −2.35 | +2.63 | +5.08 | +12.12 | +4.44 | −18.78 |

| | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Occupancy IoU | 0.085 | 0.184 | 0.170 | 0.167 | 0.103 | 0.176 | 0.178 | 0.135 |
| Free-space IoU | 0.580 | 0.645 | 0.638 | 0.629 | 0.628 | 0.618 | 0.650 | 0.657 |
| Coverage | 80.0% | 92.2% | 94.0% | 91.4% | 90.9% | 91.9% | 97.2% | 96.7% |
| Wall error | 30.3 cm | 18.9 cm | 20.5 cm | 24.3 cm | 31.9 cm | 26.4 cm | 21.1 cm | 33.1 cm |
| Final position error | 0.77 m | 0.42 m | 0.44 m | 0.53 m | 0.78 m | 2.06 m | 0.91 m | 1.00 m |
| Max position error | 0.77 m at 600 s | 0.46 m at 360 s | 0.44 m at 600 s | 0.53 m at 600 s | 0.79 m at 360 s | 2.30 m at 360 s | 0.91 m at 600 s | 1.35 m at 180 s |
| Bedroom entry | 172 s | no | 64 s | 27 s, still inside | 37 s | 67 s | 196 s | 171 s, still inside |
| Bath entry | 294 s | 278 s | 534 s | 97 s | 80 s | 145 s, ended there | 224 s | no |
| Hall entry | 275 s | 94 s, ended there | 563 s | no | no | no | 99 s | no |
| Longest wall press | 2.74 s | 0 | 1.71 s | 0 | 0 | 3.20 s | 0 | 0 |
| Wall-contact rows | 343 | 0 | 132 | 0 | 0 | 1705 | 0 | 0 |
| Floor slip lines | 20 | 1 | 11 | 1 | 4 | 119 | 5 | 0 |
| Zero-velocity updates | 7 | 7 | 23 | 0 | 6 | 13 | 13 | 25 |
| Stopped | time cap | time cap | time cap | time cap | time cap | time cap | time cap | time cap |

The −0.35 heading runaway is gone. On `69dcb93` that seed finished at −25.49° after the rest bias climbed to about 0.009 rad/s during a press. Here the bias dipped to 0.00012 at t = 180 s, returned to 0.00100, wall yaw stayed 0, and the end heading is −2.35°. The old +1.6 m odom walk at the bath walkway is gone with it: the largest mark-to-mark gain is +0.27 m in the first minute, and the end position error is 0.44 m (it was 2.99 m). The longest press is 1.71 s at t = 410–412 s, x 3.92–3.95 m, y 4.80–4.83 m, on the east face beside letter G.

The stock end heading is −0.21° (it was +10.15°). Bias stayed between 0.00090 and 0.00107 rad/s and wall yaw is 0. The trace still reaches −6.39° at t = 420 s, then comes back. The north end heading is +4.44° (it was −5.10°). Wall-line nudges on that seed sum to +0.048 rad, about +2.8°, applied while the shell was actually turning, so that remainder is the wall match and not a stationary gyro walk. The west end is +5.08°, with −0.072 rad of wall yaw by t = 600 s.

The south heading did not come out of the same fix. It finishes at −18.78° (it was −3.43°). Bias stays near 0.00105 and wall yaw is 0. Between about t = 50 s and t = 140 s the true yaw swings through more than half a turn while the fused yaw barely moves, and 25 zero-velocity updates fire in that window, plus three still backups. A pure yaw can leave the floor image's phase peak near zero, so the stationary check froze a real turn. The yaw hold is now limited to a gyro rate under 0.02 rad/s. The same South seed, run again on the caster robot, finishes at −1.54° and 0.21 m. That log freezes translation 48 times and does not freeze yaw. The table above is still the `828e01d` run.

Presses over 2 s are still present. The stock seed's longest is 2.74 s at t = 127–130 s, x 8.11–8.15 m, y 3.88–3.92 m, on the east living-room wall (the previous run's longest there was 0.76 s). The SW seed's longest is 3.20 s at t = 302–305 s, x 1.43–1.54 m, y 4.35–4.50 m, on the bath side of the walkway, and a second episode is 3.08 s a few seconds earlier at the same gap (the previous longest was 2.27 s). Across t = 240–300 s the true pose only creeps from about (1.32, 4.49) to (1.56, 4.36) while the odometry walks about 1.3 m and the body speed stays in the 4–12 cm/s band, so floor flow keeps reporting motion and the zero-velocity update does not freeze that stretch. That seed logs 119 floor-slip lines and finishes at 2.06 m. The wheels-lifted detector did not fire on any seed; the carpet ramp's pitch stays under its threshold.

No seed finished under 0.3 m. Every seed stopped on the 600 s cap. Seven of the eight bodies entered the bedroom. The +0.40 seed did not; it spends the second half of the run in the hall. The east and south seeds are still in the bedroom at the cap. The −0.35 seed ends in the kitchen. The kitchen aisle is still the same region as the living room wherever both were observed.

| Floor | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---|---|---|---|---|---|---|---|---|
| Living | room_1 (0.29) | room_1 (0.10) | room_1 (0.12) | room_2 (0.04) | room_1 (0.21) | room_1 (0.08) | room_2 (0.19) | room_1 (0.13) |
| Kitchen | room_1 (0.00) | room_1 (0.01) | room_1 (0.02) | — | — | — | room_2 (0.02) | — |
| Bedroom | room_1 (0.33) | — | room_6 (0.34) | room_5 (0.48) | room_2 (0.33) | room_4 (0.16) | room_3 (0.17) | room_1 (0.19) |
| Bath | room_1 (0.14) | room_4 (0.08) | room_8 (0.05) | room_3 (0.06) | room_4 (0.03) | room_4 (0.12) | room_2 (0.30) | — |
| Hall | room_2 (0.28) | room_4 (0.64) | room_5 (0.37) | — | — | — | room_2 (0.89) | — |

Overlap under 0.15 is listed anyway. The bedroom is its own region on −0.35 (`room_6`), east (`room_5`), west (`room_2`), SW (`room_4`, just over 0.15, and the bath shares that label), and north (`room_3`). On stock and south it shares the living-room label. The +0.40 and −0.35 label sets include the name `hall`. The east label set includes that name, and the hall floor itself has no overlap.

The downward camera is the translation-stuck signal on `d87fb1b`. It missed "wheels spinning, floor not moving" at the carpet lip for three reasons, and none of them is focus or range. The camera is a pinhole with no focus field and a near plane of 1 cm. The body rises onto the carpet, so the pile stays about 4 cm away. Laminate in this 32×32 view is about std 5–8. The pile, 4 cm up, lands around 3, and the shift used to reject std under 4, so every carpet frame was low-texture and never became a reading. The cutoff is now 2. The vertical face of the lip is a flat frame, std about 0.5, for a fraction of a second while the pitch is about 4.5°, and that frame stays rejected: a blank picture looks the same whether or not the shell is moving. A yaw abort used to drop the window before it was judged (about 1.1 m of encoder travel on the SW walkway scrub). A long correlation has a separate failure: 32 px is one period, about 3.9 cm of floor, and a shift of one period comes back as a high-quality zero. That false still reversed a real 0.12 m/s doorway crossing. The stall is now a run of short steps, each about 1.2 cm, and only a sharp match counts. The camera sits on the spin axis, so a real pivot also leaves the picture still. Rewinding the gyro to that anchor added 0.50 rad in one sample and left the door heading at +44.5°. A pure pivot keeps the gyro. Forward travel with the same still picture backs off immediately. On the walkway the caster was in contact, true speed was about 1 cm/s, and the drive hubs were off the laminate (left z = 0.093 m, right 0.087 m, seated contact 0.080 m) while the body lean was only about 2°, under the 0.12 rad wheels-lifted threshold.

Front casters are unchanged. Sphere radius 0.04 m, joint anchor and endpoint at z = 0.044, so the bottom of the ball is 4 mm above the drive-wheel contact plane. The carpet step is 12.7 mm. A later round will sweep caster and wheel size against lip heights.

On `d87fb1b` the door scenario crosses and stays (heading −0.72°, position error 0.26 m, final (1.73, 4.22)). It also logs a 2.33 s press at the walkway, x 1.48–1.50 m, y 4.37–4.39 m. The bedroom scenario does not enter: longest press 0.66 s, final (3.92, 4.84), on the living-room side of letter G, with the sweep refusing the opening. The eight-seed tables above are still `828e01d`. Those caster seeds were not re-run.

`ButlerBotSkid` is a separate proto. `ButlerBot.proto` is unchanged, including the 0.04 m front caster and its 4 mm clearance. The skid robot has four driven tires and no casters. Track stays 0.34 m and radius stays 0.08 m. The front axle is at x = ±0.11, and the rear hubs keep the names the mapper already reads. The front motors are slaved only when those devices exist. Each tire's bounding cylinder is rotated 90° about X together with the visual. A cylinder left on Z is a vertical puck and does not roll. The prototype carries no payload. The chassis is a flat deck, bottom z = 0.105 m and top z = 0.145 m, with a 0.14 m square pocket 2 mm deep left empty for a later tray. That pocket sits aft of the forward cameras and ahead of the rear camera, so it does not enter those views. The full visual width is 0.453 m and the length is 0.379 m, so the body fits a 0.813 m door with about 0.36 m to spare. The widest parts are the side-sonar faces at |y| = 0.227 m. The tire faces reach |x| = 0.19 m. The shoulder cameras are compact pods under the deck at y = ±0.05 m, z = 0.055 m, looking straight down. They are floor-flow cameras, not lane cameras. The four arms above the tires are the corner sonars. Their origins sit outside and above the tread, and each three-ray cone misses all four tires. Body collision is the deck box plus a box or an upright cylinder for every part that sticks past the deck: the floor pod, both floor-flow pods, the eight sonars, the rear camera, the radar dish, the stereo bar, and the oak body. None of those bounds is a mesh.

The mapper shell is that outline: nose and tail 0.19 m, half-width 0.227 m. The sweep still adds the 2 cm footprint margin. The planner disk stays 0.20 m, so one extra jamb cell does not seal the 0.81 m door. A test places the visual mesh, including the four rolled tires, inside that shell.

The downward frames are the cameras' own images on a lit beige floor. `floor_cam` is 32×32 and one color, (179, 175, 156). Each nadir frame is 128×128, the same color on 16220 pixels, and (180, 175, 156) on 164 pixels in one corner. No pixel is a tire, a chassis, or a bracket.

The physics check below is this narrowed body, headless, Webots R2025a, fast, no rendering. The floor is flat laminate. The lip is a vertical box, bottom at z = 0 and top at z = 0.0127, with no ramp. Hub depth is how far the centre sits below the seated height (0.080 m on the low floor, 0.0927 m on the lip). Contact depth is how far the contact point sits below that face. Positive would be sinking. At rest the body was level: roll 0.00°, pitch 0.00°, up component 1.00000. All four tires touched on every rest sample. Centre z = 0.08000 m, contact z = 0.00000 m, hub depth 0.00 mm, contact depth 0.00 mm. The straight run covered 2.000 m with 0.003 m of lateral drift and 0.08° of heading change. The spin turned 360.30° with 0.000 m of excursion. The climb seated all four centres at z = 0.09270 m, contact z = 0.01270 m, depth 0.00 mm, and the body was level again. It finished at x = 3.253 m, y = 0.007 m, in 4.07 s on the lip. The new colliders sit above the 12.7 mm step, so these numbers match the flat-deck check. That spin took 7.4 s. A no-scrub command at 0.22 m/s would have finished the same turn in about 4.9 s, so the hubs were sliding while the shell stayed on one spot.

The door scenario on this body crosses the lower shared-wall opening and stays. Heading is +0.15°, position error is 0.041 m, final pose is (1.31, 2.50), minimum x is 0.36 m, and the wall-press time is 0. The run is 90 s with `done` set. That opening is the west-hallway door, not letter G. One sweep at 86.3 s refused a footprint that would clip; it was already through the door.

The eight seeds below are this narrowed body at `383e22a` (frozen-turn fix included), same spawns as the `828e01d` caster baseline. The caster logs were not re-run. Every skid run slaved the front hubs, reached 600 s, and exited 0.

| | Stock | +0.40 | −0.35 | East | West | SW | North | South |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| End heading, skid | −0.50° | +0.63° | +2.27° | +10.43° | +12.94° | −4.20° | +8.39° | −15.89° |
| End heading, caster | −0.21° | +2.53° | −2.35° | +2.63° | +5.08° | +12.12° | +4.44° | −18.78° |
| End position, skid | 0.27 m | 0.02 m | 0.62 m | 1.40 m | 0.38 m | 0.44 m | 1.32 m | 0.19 m |
| End position, caster | 0.77 m | 0.42 m | 0.44 m | 0.53 m | 0.78 m | 2.06 m | 0.91 m | 1.00 m |
| Longest wall press, skid | 0 | 1.26 s | 0 | 0.10 s | 0 | 1.32 s | 0 | 0.01 s |
| Longest wall press, caster | 2.74 s | 0 | 1.71 s | 0 | 0 | 3.20 s | 0 | 0 |
| Bedroom, skid | yes | yes | yes | no | yes | yes | yes | no |
| Bedroom, caster | yes | no | yes | yes | yes | yes | yes | yes |
| Coverage, skid | 94.4% | 97.4% | 96.3% | 93.8% | 92.7% | 95.0% | 65.0% | 74.6% |
| Coverage, caster | 80.0% | 92.2% | 94.0% | 91.4% | 90.9% | 91.9% | 97.2% | 96.7% |

Averages: skid mean absolute heading 6.9°, position error 0.58 m, longest press 0.34 s, coverage 88.7%, bedroom 6/8. Caster: 6.0°, 0.86 m, 0.96 s, 91.8%, bedroom 7/8.

The skid finishes closer and presses less, and the old stock heading blow-up is gone. North and south look broken: north covers 65% of the floor, and south never enters the bedroom, ends at −15.89°, and covers 74.6%. East also stays out of the bedroom (1.40 m, +10.43°).

Borrowed methods, implemented here (not copied from another repo): frontier cells are free cells next to unknown space (Yamauchi, *A Frontier-Based Approach for Autonomous Exploration*, IEEE CIRA 1997); the grid is log-odds (Moravec and Elfes, *High Resolution Maps from Wide Angle Sonar*, ICRA 1985; Thrun, Burgard, and Fox, *Probabilistic Robotics*, ch. 9); the drive is pure pursuit (Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*, CMU-RI-TR-92-01, 1992). Depth noise matches a Webots `RangeFinder` fraction of max range: 0.002 × 8 m = 1.6 cm. Wheel angles are quantized to 0.0015 rad in the mapper only. The warehouse sensors and the warehouse worlds are unchanged.
