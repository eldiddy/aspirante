# Aspirante: a robot vacuum that cleans whole houses (ROS 2, Nav2, Gazebo)

*Resumen en español: [README.es.md](README.es.md) · ROS 1 version of the course project: branch [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1)*

<p align="center">
  <img src="docs/media/apartment.gif" width="760"
       alt="Overhead view of a TurtleBot3 sweeping a four-room apartment; the cleaned floor fills in green">
  <br>
  <em>Apartment, four rooms off a corridor: 84.4% of the reachable floor swept in 43 simulated minutes,
  measured where the robot really was (GIF at 32× speed)</em>
</p>

A TurtleBot3 plays robot vacuum in simulated homes. It plans back-and-forth lanes over the whole
reachable floor, drives them with Nav2, finishes with a pass along walls and furniture, and a
monitor measures how much floor it actually swept.

This started as my final project for **EL5206-2 Laboratorio de Inteligencia Computacional y
Robótica** (FCFM, Universidad de Chile, July 2025), in ROS 1. That version swept a single room
but never managed two rooms joined by a door (report: [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf)).
This branch ports it to ROS 2 Jazzy and takes it through five houses of increasing difficulty.

## Results

**v4: every house with 00e92a4, one run each.** Each run is
`ros2 launch aspirante coverage_sim.launch.py house:=<house>` (Gazebo Harmonic, Nav2 Jazzy,
TurtleBot3 waffle; the simulation runs at up to twice real time) with the configuration in this
branch, none repeated or left out. The numbers come from each run's `runs/<house>.json`, written by
the monitor node; nothing is estimated by hand.

| Level | House | Reachable floor | **Swept, true pose** | Swept, localized pose | Largest localization error | Lanes (failed) | Touch-up cells (failed) | Simulated time | Path |
|:-:|---|--:|--:|--:|--:|--:|--:|--:|--:|
| 1 | Studio | 18.8 m² | **86.8%** | 89.3% | 0.17 m | 78 (1) | 7 (1) | 15 min | 116 m |
| 2 | Two rooms, one door | 21.7 m² | **86.7%** | 90.5% | 0.20 m | 77 (5) | 9 (2) | 18 min | 142 m |
| 3 | Apartment, corridor + 4 rooms | 39.6 m² | **84.4%** | 86.7% | 0.24 m | 224 (11) | 13 (4) | 43 min | 284 m |
| 4 | Family house, hallway + 7 rooms | 70.4 m² | **81.2%** | 84.5% | 0.39 m | 333 (25) | 56 (26) | 73 min | 495 m |
| 5 | Dense loft, narrow aisles | 60.1 m² | **80.1%** | 82.9% | 0.24 m | 276 (16) | 35 (16) | 49 min | 340 m |

AMCL stayed within 0.4 m of the true pose in all five runs. In v3 it lost track in the family house
and the loft, which swept 39.8% and 78.7% (see [Why AMCL got lost](#why-amcl-got-lost)).

- **Swept, true pose**: the floor under a 0.30 m wide brush centred on the robot, painted at 10 Hz
  at the robot's pose in Gazebo (`/world/default/dynamic_pose/info`): where the robot really was.
- **Swept, localized pose**: the same brush painted at AMCL's estimate (map → base_footprint).
  Where the estimate is off, this paints floor the robot never touched, so it reads high.
- **Largest localization error**: the largest distance between the true and the localized pose
  during the run.
- **Reachable floor** is the fair denominator: free floor that the brush can reach while the robot
  centre stays 0.20 m from walls and furniture, in the part of the house connected to the start.
  The rest is floor under tables, behind chair legs or in corners that a round robot cannot reach.
- **Lanes (failed)**: lanes the robot could not finish even after retrying them through the global
  planner. **Touch-up cells**: cells still mostly unswept at the end, revisited one by one.

| | | |
|:-:|:-:|:-:|
| <img src="docs/media/studio_final.jpg" width="250"> | <img src="docs/media/two_rooms_final.jpg" width="250"> | <img src="docs/media/apartment_final.jpg" width="250"> |
| Studio | Two rooms, one door | Apartment |

Videos (MP4) of the v4 runs: [studio](docs/media/studio.mp4) · [two rooms](docs/media/two_rooms.mp4) ·
[apartment](docs/media/apartment.mp4). The v4 family-house and loft runs recorded a rosbag instead of
camera frames; the videos of those houses are the v3 runs, where AMCL got lost:
[family house, v3](docs/media/family_house.mp4) · [dense loft, v3](docs/media/dense_loft.mp4).

### Why AMCL got lost

In v3 AMCL lost track by the family-house office desk in three of four attempts and among chair legs
in both loft runs. To find out why, I recorded a family-house run (wheel odometry, AMCL, Gazebo's
true pose, scans and velocity commands) and compared them second by second with
[`tools/odom_vs_truth.py`](tools/odom_vs_truth.py):

- At (11.56, 0.90), 0.12 m from a desk leg, the robot turned −88° in one second while wheel
  odometry reported +22°. Two more contacts followed by the desk and the office chair. AMCL's error
  went 0.3 → 0.8 → 2.8 → 5.3 m and did not come back.
- In the v3 loft run, the true pose stood still 0.13 m from a chair leg while AMCL drifted 1.4 m
  away.
- The map was not the problem: the desk and chair legs are in the `.pgm`.

So the robot was hitting furniture legs, and a hit turned or pushed it in a way the wheels did not
measure. The reason it got that close: MPPI's `CostCritic` had `consider_footprint: false`, which only
keeps the robot's centre out of the costmap's inscribed zone. For the waffle footprint
(0.077 m in front of the wheel axis, 0.205 m behind it) that zone is 0.077 m, while the rear corners
reach 0.257 m. **00e92a4** sets `consider_footprint: true`, so MPPI checks the whole footprint. With
it, no second of the recorded family-house and loft runs had odometry and the true pose disagreeing
by more than 5 cm or 5°, and AMCL's error stayed under 0.4 m. The cost is a few more failed pieces
of the edge pass, which can no longer squeeze as close to furniture (33 in the family house, against
2 in v3).

<p align="center">
  <img src="docs/media/localization_error.png" width="760"
       alt="AMCL error against the true pose over each run: in v3 it jumps to several metres in the family house and the loft; in v4 it stays near zero">
</p>

The rosbag of the run with the desk hit was overwritten by the next recording; only the tool's
text output of it is left, so the figure shows the error of the localized trail that the monitor
saves for every run.

## The houses

[`src/aspirante/worlds.py`](src/aspirante/worlds.py) builds every house from one description:
the same list of boxes becomes the Gazebo world and the map. Furniture is made from simple shapes
(no downloaded models), and the map is what the robot's 2D lidar, 17 cm above the floor, would
see: walls, sofas, beds, wardrobes and the legs of tables and chairs, but not table tops.

| Level | House | Floor plan | What makes it hard |
|:-:|---|---|---|
| 1 | `studio` | 6 × 4.5 m, one room | a dining set and a coffee table to sweep around |
| 2 | `two_rooms` | 8 × 4.5 m, two rooms | the course's failure case: one 0.9 m door between the rooms |
| 3 | `apartment` | 10 × 7 m, corridor + four rooms | doors off a corridor, kitchen table and chairs, a study |
| 4 | `family_house` | 14 × 9 m, hallway + seven rooms | small rooms, a six-chair dining table, beds and wardrobes |
| 5 | `dense_loft` | 12 × 8 m, open loft + two rooms | 0.70 m aisles between bookshelves, a sofa 0.65 m from the coffee table, clusters of chair and stool legs |

## How it works

```mermaid
flowchart LR
  W[worlds.py] -- SDF --> GZ[Gazebo Harmonic<br/>TurtleBot3 waffle]
  W -- PGM/YAML --> MS[map_server]
  GZ -- /scan /odom TF --> AMCL[amcl]
  MS -- /map --> AMCL
  MS -- /map --> P[coverage_planner]
  P -- FollowPath lanes --> C[controller_server<br/>MPPI]
  P -- ComputePathToPose transits --> PL[planner_server]
  C -- /cmd_vel --> GZ
  MS -- /map --> M[coverage_monitor]
  AMCL -- TF map→base_footprint --> M
  GZ -- true pose --> M
  M -- /coverage_grid, runs/*.json --> OUT[(results)]
  GZ -- /overhead_cam /hero_cam --> R[recorder]
```

1. **Grid.** [`coverage.reduce_map`](src/aspirante/coverage.py) grows walls, furniture and unknown
   space by the robot radius (0.20 m) and samples the map every 0.25 m. A cell is free when its
   centre is a place the robot can stand, so every cell is a reachable goal, and a doorway stays
   open whatever its alignment with the grid.
2. **Order.** The course's planner, unchanged in spirit: a BFS from the robot's cell gives every
   cell its distance, and the path steps to the unvisited neighbour with the largest distance,
   which produces back-and-forth lanes. When it is boxed in, it moves to the nearest unvisited
   cell *by path length*, never through a wall (the course version jumped in a straight line).
3. **Lanes.** Each straight run of cells becomes one lane. A lane is sent to Nav2's controller
   as an explicit straight path (`FollowPath`), so the robot sweeps where the planner put the
   lane rather than wherever the global planner prefers. Lane spacing is 0.25 m for a 0.30 m
   brush, so neighbouring lanes overlap by 5 cm.
4. **Transits.** Moves that are not a straight line over free cells (to the next room, around
   furniture, after a lane that failed) go through the global planner (`ComputePathToPose`).
   A lane that fails is retried this way. When a transit cannot start because the robot sits
   inside a wall's inflated zone, the planner tries Nav2's back-up, then turns away from the
   nearest wall and drives 0.2 m, and tries again.
5. **Edges.** The grid leaves a strip along every wall. A final pass follows the boundary of the
   region where the robot fits, 0.27 m from walls and furniture
   ([`edges.py`](src/aspirante/edges.py)), in pieces of about 2 m.
6. **Touch-up.** Cells whose floor is still more than half unswept are revisited, nearest first,
   up to 150 of them ([`sweep.missed_cells`](src/aspirante/sweep.py)).
7. **Measurement.** [`monitor_node.py`](src/aspirante/monitor_node.py) paints the brush on the map
   grid at 10 Hz twice: at the robot's true pose from Gazebo (the headline figure) and at AMCL's
   estimate. It publishes `/coverage_grid` and writes the numbers above and both trails as CSV.

Nav2 runs with its Jazzy defaults ([`config/nav2_params.yaml`](config/nav2_params.yaml)) except for
the TurtleBot3 footprint instead of a circle, a 0.45 m inflation, a 0.08 m goal tolerance, and the
collision monitor's approach polygon, which is off, MPPI checking the whole footprint (see
[Why AMCL got lost](#why-amcl-got-lost)) (lanes run 0.2 m from walls and the polygon
froze the robot whenever its footprint turned near one), and AMCL with 180 beams, z_hit 0.8 and
updates every 0.1 m or 0.1 rad.

### What it took to get through a door

The two-room house was the course's failure case. In order, the Gazebo runs showed:

1. **The door did not exist on the grid.** The 0.9 m door leaves 0.78 m between the wall ends.
   After growing the walls by the robot radius, no 0.30 m block lined up with what was left, so
   the planner saw one room and planned 89 of 170 cells. Testing the cell centre instead of the
   whole block fixed it (`test_door_just_wider_than_robot_stays_open_whatever_the_alignment`).
2. **Goals inside the robot.** Cell centres 0.15 m from a wall are inside the TurtleBot3's
   footprint; Nav2 spent minutes failing on them. The planner's radius went to 0.20 m and Nav2 got
   the real footprint.
3. **Both rooms, half the floor.** With one Nav2 waypoint per lane end, the robot visited every
   waypoint in both rooms but swept about half of the reachable floor: between waypoints Nav2
   chose its own paths, which kept away from the walls and wandered between lanes.
4. **Frozen next to walls.** Driving lanes as explicit paths, the collision monitor stopped the
   robot whenever its footprint turned near a wall; its approach polygon is now off.
5. **Lanes, edges, overlap.** Explicit lanes swept 66% of the reachable floor, the edge pass and
   0.25 m lane spacing brought it to 87% (MPPI; Regulated Pure Pursuit on the same lanes reached
   84%).

## Run it

Requires ROS 2 Jazzy with Nav2, the Nav2 TurtleBot3 simulation and Gazebo Harmonic:

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim \
  ros-jazzy-ros-gz ros-jazzy-cv-bridge
mkdir -p ~/aspirante_ws/src && cd ~/aspirante_ws/src
git clone https://github.com/eldiddy/aspirante.git
cd ~/aspirante_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch aspirante coverage_sim.launch.py house:=two_rooms                 # headless
ros2 launch aspirante coverage_sim.launch.py house:=family_house rviz:=True   # with RViz
ros2 launch aspirante coverage_sim.launch.py house:=apartment record:=true    # save camera frames
```

Results go to `runs/` in the current directory. To turn a recorded run into a video:

```bash
python3 tools/make_video.py runs apartment --out docs/media   # needs ffmpeg and Pillow
```

To regenerate the houses after editing `worlds.py`: `ros2 run aspirante generate_worlds` from the
repository root.

### Tests (no ROS needed)

```bash
pip install numpy pillow pyyaml opencv-python-headless pytest
pytest -q tests
```

They cover the planner core (unknown space, map geometry, reachable jumps, doors at any grid
alignment, closed doors), the edge loops, and the houses (every room reachable on the planner's
grid; tables seen only by their legs). [`tools/compare_planners.py`](tools/compare_planners.py)
compares the course planner with this one on the course's two saved maps.

## Layout

```
src/aspirante/   coverage.py (planner core, numpy only), edges.py, sweep.py,
                 planner_node.py, monitor_node.py, recorder_node.py, worlds.py
launch/          coverage_sim.launch.py (Nav2's TurtleBot3 simulation + the nodes above)
config/          nav2_params.yaml, houses.yaml (start and camera poses, generated)
worlds/, maps/   generated houses
map/             the two maps saved with GMapping in the course (used by tests/ and tools/)
tools/           compare_planners.py, make_video.py
tests/           pytest
docs/media/      figures and videos
```

## Limitations

- The houses are known in advance: the robot localizes on the generated map with AMCL and does
  not map the house itself. The ROS 1 project's GMapping step is not part of this branch.
- Localization is AMCL on a known map. It held in all five v4 runs (largest error 0.39 m), but it
  has no way back once lost: adding AMCL recovery particles made the estimate jump out of the house
  (v3c). A hit the wheels do not measure is still possible wherever the controller has to cut close.
- Some lanes still fail, mostly at lane ends next to a wall or furniture: 1 to 25 per house (counts in the table and in each run's log line `Coverage run finished`).
- One run per house in the table. Nav2 and Gazebo are not deterministic, so a repeat gives somewhat
  different figures.
- The true pose is the first entry of Gazebo's pose message, because the ROS bridge drops the
  entity names; that is the robot only while it is the only moving model in the world.
- Brush and robot are idealized: a 0.30 m brush centred on the robot, no suction model, no
  carpets, no moving people or pets.

## History

### v2 → v3

The previous version of this README (v2) reported one run per house, **measured at the localized
pose**: studio 85.3%, two rooms 87.3%, apartment 78.1%, family house 80.6% (no loft). Those
figures are not comparable with the true-pose columns: in v3 the localized figure is about 2–4
points above the true one even in the houses where AMCL held, so the v2 figures were probably high
by about as much. What is comparable is the number of lanes Nav2 gave up on, which fell from 20 to 2
(studio), 20 to 4 (two rooms) and 59 to 12 (apartment). The changes:

- **7c9ef1f**: a lane that fails is retried through the global planner; a touch-up pass revisits
  cells that are still mostly unswept (`sweep.missed_cells`); adds the dense loft (level 5).
- **a6ad1c0**: when Nav2's back-up cannot free the robot, it turns so that its front or back points
  away from the nearest wall and drives 0.2 m.
- **0b100a4**: the monitor measures at the true pose and reports the localization error.

### Every run since v3, including the ones that were lost

| Run | House | What happened | Change made after it |
|---|---|---|---|
| v3a | family house | Stopped at lane 200 of 333: the robot was stuck 0.13 m from a wall beside it and backing straight up did not free it. | a6ad1c0 |
| v3b | family house | Stopped at lane 260: AMCL lost track in the office, about 1 m off by the desk; the scans, projected from the wrong pose, closed the office door on the costmap and 413 plans failed. | 64ede1d: AMCL recovery particles (`recovery_alpha_fast` 0.1, `recovery_alpha_slow` 0.001) |
| v3c | family house | Stopped at lane 160: with recovery particles the estimate jumped 2.9 m and 3.6 m within 0.2 s, from the office desk to outside the house. | Reverted in d0ed47c |
| v3d | dense loft | Completed, 81.6% measured at the localized pose, but AMCL jumped 1.9 m through a wall near the dining chairs at 40 simulated minutes and all 32 touch-up cells failed. | 0b100a4 |
| v3d | apartment | Stopped by me after 5 simulated minutes to apply 0b100a4. | — |
| v3 final | all five | The v3 table below. | 00e92a4 (see [Why AMCL got lost](#why-amcl-got-lost)) |
| probe | family house | Recorded with a rosbag to find the cause; stopped at lane 120. | 00e92a4 |
| v4 | all five | The table in [Results](#results). | — |

So the family house took four v3 attempts and the loft two before v4. AMCL lost track by the office
desk in three of the family-house attempts and among chair legs in both loft runs.

### v3 (before 00e92a4)

One run per house after 7c9ef1f, a6ad1c0 and 0b100a4, measured the same way:

| Level | House | Swept, true pose | Swept, localized pose | Largest localization error | Lanes (failed) |
|:-:|---|--:|--:|--:|--:|
| 1 | Studio | 87.5% | 89.4% | 0.54 m | 78 (2) |
| 2 | Two rooms, one door | 87.1% | 90.4% | 0.62 m | 77 (4) |
| 3 | Apartment | 83.9% | 87.6% | 5.84 m | 224 (12) |
| 4 | Family house | 39.8% | 52.9% | 5.91 m | 333 (213) |
| 5 | Dense loft | 78.7% | 84.2% | 7.91 m | 276 (13) |

## The course project (ROS 1)

The original catkin package (ROS Noetic, GMapping, AMCL, `move_base` with DWA, a single-room
and a two-room world) is on the [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1) branch,
with the report's results and the fixes made after submission. The planner core
([`src/aspirante/coverage.py`](src/aspirante/coverage.py)) is shared by both branches.

<p align="center">
  <img src="docs/media/coverage_comparison.png" width="700"
       alt="Course planner versus fixed planner on the two saved course maps">
  <br><em>On the course's saved maps, the submitted planner sent most goals into unknown space
  outside the walls; the fixed one stays on reachable floor (<code>tools/compare_planners.py</code>).</em>
</p>

## Credits

- **Author:** Sebastián Calderón.
- **Course:** EL5206-2 Laboratorio de Inteligencia Computacional y Robótica, Departamento de
  Ingeniería Eléctrica, FCFM, Universidad de Chile. Professors: Carlos Navarro, Martin Adams.
  Auxiliares: Ignacio Romero, Jorge Zambrano. Ayudante: Sebastián Herrera. Lab assistants:
  Francisco Soto, Matías Carvajal, Mattías Prieto.
- **Simulation:** the TurtleBot3 model, bridge and launch files come from Nav2's
  `nav2_minimal_tb3_sim` and `nav2_bringup` (Apache 2.0); the houses are generated by this
  repository.

## License

The license for my own code **has not been chosen yet** (`package.xml` says `TODO`). Until one
is added, all rights are reserved by default.
