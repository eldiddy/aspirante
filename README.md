# Aspirante: a robot vacuum that cleans whole houses (ROS 2, Nav2, Gazebo)

*Resumen en español: [README.es.md](README.es.md) · ROS 1 version of the course project: branch [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1)*

<p align="center">
  <img src="docs/media/family_house.gif" width="760"
       alt="Overhead view of a TurtleBot3 sweeping a seven-room house; the cleaned floor fills in green">
  <br>
  <em>Family house, seven rooms off a hallway: 80.6% of the reachable floor swept in 52 simulated minutes (GIF at 40× speed)</em>
</p>

A TurtleBot3 plays robot vacuum in simulated homes. It plans back-and-forth lanes over the whole
reachable floor, drives them with Nav2, finishes with a pass along walls and furniture, and a
monitor measures how much floor it actually swept.

This started as my final project for **EL5206-2 Laboratorio de Inteligencia Computacional y
Robótica** (FCFM, Universidad de Chile, July 2025), in ROS 1. That version swept a single room
but never managed two rooms joined by a door (report: [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf)).
This branch ports it to ROS 2 Jazzy and takes it through four houses of increasing difficulty.

## Results

Each row is one run of `ros2 launch aspirante coverage_sim.launch.py house:=<house> record:=true`
(Gazebo Harmonic, Nav2 Jazzy, TurtleBot3 waffle; the simulation runs at up to twice real time).
The numbers come from the run's `runs/<house>.json`, written by the monitor node; nothing is
estimated by hand.

| House | Free floor | Reachable floor | **Coverage of reachable floor** | Coverage of all free floor | Simulated time | Path | Lanes (failed) |
|---|--:|--:|--:|--:|--:|--:|--:|
| Studio | 22.8 m² | 18.8 m² | **85.3%** | 73.6% | 14 min | 111 m | 78 (20) |
| Two rooms, one door | 26.8 m² | 21.7 m² | **87.3%** | 73.7% | 16 min | 138 m | 77 (20) |
| Apartment, corridor + 4 rooms | 51.2 m² | 39.6 m² | **78.1%** | 63.6% | 30 min | 187 m | 224 (59) |
| Family house, hallway + 7 rooms | 93.4 m² | 70.4 m² | **80.6%** | 63.3% | 52 min | 408 m | 333 (126) |

Lanes in brackets are lanes Nav2 gave up on (see [Limitations](#limitations)). All four runs use the
configuration in this branch. The family house needed it: with the earlier AMCL settings (60
laser beams) AMCL lost track among the furniture and the robot swept 48.6% of the reachable floor;
with 180 beams and more frequent updates it stayed localized. The same change halved the failed
lanes in the apartment (119 to 59 of 224) at about the same coverage (77.9% to 78.1%).

- **Swept floor**: the floor under a 0.30 m wide brush centred on the robot, painted at 10 Hz
  from the localized pose (map → base_footprint).
- **Reachable floor** is the fair denominator: free floor that the brush can reach while the robot
  centre stays 0.20 m from walls and furniture, in the part of the house connected to the start.
  The rest is floor under tables, behind chair legs or in corners that a round robot cannot reach.
- **Free floor** is everything the map marks free, reachable or not.

| | | |
|:-:|:-:|:-:|
| <img src="docs/media/studio_final.jpg" width="250"> | <img src="docs/media/two_rooms_final.jpg" width="250"> | <img src="docs/media/apartment_final.jpg" width="250"> |
| Studio | Two rooms, one door | Apartment |

Videos (MP4): [studio](docs/media/studio.mp4) · [two rooms](docs/media/two_rooms.mp4) ·
[apartment](docs/media/apartment.mp4) · [family house](docs/media/family_house.mp4)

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
5. **Edges.** The grid leaves a strip along every wall. A final pass follows the boundary of the
   region where the robot fits, 0.27 m from walls and furniture
   ([`edges.py`](src/aspirante/edges.py)), in pieces of about 2 m.
6. **Measurement.** [`monitor_node.py`](src/aspirante/monitor_node.py) paints the brush on the map
   grid at 10 Hz, publishes `/coverage_grid` and writes the numbers above.

Nav2 runs with its Jazzy defaults ([`config/nav2_params.yaml`](config/nav2_params.yaml)) except for
the TurtleBot3 footprint instead of a circle, a 0.45 m inflation, a 0.08 m goal tolerance, and the
collision monitor's approach polygon, which is off (lanes run 0.2 m from walls and the polygon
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
- Some lanes fail (Nav2 reports no progress, mostly at lane ends next to a wall or furniture):
  between a quarter and two fifths of them, 126 of 333 in the family house (counts in the table
  and in each run's log line `Coverage run finished`). The planner moves on, and the edge pass
  covers part of what they missed. When a transit cannot start because the robot sits inside a
  wall's inflated zone, the planner backs up or steps forward and retries; Nav2's own back-up
  behaviour can refuse when the footprint already touches the obstacle.
- One run per house in the table. Nav2 and Gazebo are not deterministic: the studio and the
  two-room house, also run with the earlier AMCL settings, gave 85.3% and 86.3% there.
- Brush and robot are idealized: a 0.30 m brush centred on the robot, no suction model, no
  carpets, no moving people or pets.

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
