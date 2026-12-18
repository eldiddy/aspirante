# Aspirante: coverage path planning for a simulated robot vacuum (ROS 1)

*Resumen en español: [README.es.md](README.es.md)*

This repository holds my individual final project for **EL5206-2 Laboratorio de Inteligencia Computacional y Robótica** (Department of Electrical Engineering, FCFM, Universidad de Chile), submitted on 13 July 2025. It is a catkin package for ROS 1. A TurtleBot3 robot in Gazebo uses GMapping, AMCL and `move_base` (DWA) to navigate. My own coverage planner gives it waypoints so that it sweeps all of the free space in a room, the way a robot vacuum would.

The full report (in Spanish) is [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf). Section references below (§) point to it.

<p align="center">
  <img src="docs/media/coverage_rectangular_room_success.jpg" width="480"
       alt="RViz view of the robot path covering a rectangular room in a zig-zag pattern">
  <br>
  <em>Robot path (red) after tuning the grid resolution: a systematic zig-zag sweep of the rectangular room (report, Fig. 6, §5.2).</em>
</p>

## Problem

A cleaning robot has to visit all of the reachable free space, edges and corners included, without colliding with walls. The goal of the project (§3) was to build this in simulation:

1. Map an unknown environment.
2. Localize the robot on that map.
3. Generate coverage waypoints automatically and execute them with the standard ROS navigation stack.

The planner was tested first in a single rectangular room and then in two rooms connected by a passage.

## Approach

```
GMapping (offline)  →  static map (.pgm/.yaml)  →  map_server + AMCL
        ↓
coarse occupancy grid (block reduction)  →  BFS weights  →  greedy coverage order
        ↓
waypoints → move_base action goals (global planner + DWA local planner) → /cmd_vel
```

1. **Mapping (§4.1).** In a separate run beforehand, GMapping built an `OccupancyGrid` from `/scan` and odometry. The result was saved as `map/aspirante_test{1,2}.{pgm,yaml}` (0.05 m/cell, origin at (-10, -10) m).
2. **Localization and navigation (§4.2).** `map_server` serves the saved map. AMCL (the stock `turtlebot3_navigation/amcl.launch`) estimates the pose. `move_base` uses a global costmap and planner, and its local planner is `dwa_local_planner/DWAPlannerROS`.
3. **Grid reduction (§4.3.2, `process_map`).** The map is downsampled to cells of `GRID_RESOLUTION = 0.4` m. A coarse cell counts as occupied if any original cell in its block has a value above 0.
4. **Coverage ordering (§4.3.3, `plan_path`).**
   - A BFS starts at the start cell (`ORIGIN_X = ORIGIN_Y = 25`, which is world (0, 0) for these maps) and gives every free cell a weight equal to its BFS distance (in cells) from the start.
   - The path is built greedily. At each step the robot moves to the unvisited 4-neighbour with the **highest** weight.
   - When no unvisited neighbour is left, it jumps to the nearest unvisited cell.
   - In the rectangular room this produces the zig-zag sweep shown above.
5. **Execution (§4.3.4, `execute_path`).**
   - Each cell becomes a `MoveBaseGoal` in the `map` frame, oriented towards the goal from the current pose.
   - The goal goes to `move_base` through `actionlib`.
   - A waypoint counts as reached once the robot is within `THRESHOLD = 0.25` m of it.
   - A waypoint fails after 30 s or when the goal state is ABORTED, REJECTED or PREEMPTED. Each waypoint gets up to 3 attempts.

## Architecture

Nodes started by `launch/aspirante_test.launch` (rectangular room) and `launch/aspirante_test2.launch` (two rooms). The two files differ only in which world and map they load.

```mermaid
flowchart LR
  GZ[Gazebo<br/>worlds/aspirante_test*.world<br/>TurtleBot3 waffle] -- /scan, /odom, TF --> AMCL[amcl]
  MS[map_server<br/>map/aspirante_test*.yaml] -- /map --> AMCL
  MS -- /map --> CPP[coverage_path_planning_test.py]
  MS -- /map --> MB[move_base<br/>global planner + DWA]
  AMCL -- TF map→odom --> MB
  GZ -- /odom --> CPP
  CPP -- MoveBase action goals --> MB
  MB -- /cmd_vel --> GZ
  GZ -- /odom --> VIS[rviz_path_visualizer]
  VIS -- /visualization_marker --> RV[RViz<br/>rviz/rviz_config.rviz]
```

| Component | Source | Role |
|---|---|---|
| `coverage_path_planning_test` | [`scripts/coverage_path_planning_test.py`](scripts/coverage_path_planning_test.py) | Coverage planner (Python, `rospy`): map reduction, BFS weighting, path ordering and goal dispatch to `move_base` |
| `rviz_path_visualizer` | [`src/rviz_path_visualizer.cpp`](src/rviz_path_visualizer.cpp) | C++ node: builds a `LINE_STRIP` marker from `/odom` positions so RViz draws the path the robot drove |
| `move_base` | [`param/*.yaml`](param/) | Costmaps, DWA and `move_base` parameters |
| `amcl` | `turtlebot3_navigation/launch/amcl.launch` | Localization with the default TurtleBot3 parameters |
| `map_server`, `robot_state_publisher`, `spawn_model`, `static_transform_publisher` | launch files | Map, robot model and TF |
| `slam_gmapping` | [`launch/aspirante_gmapping.launch`](launch/aspirante_gmapping.launch) | Mapping run in `worlds/turtlebot3_house_el5206.world` |

Repository layout:

```
launch/   aspirante_test.launch, aspirante_test2.launch, aspirante_gmapping.launch
scripts/  coverage_path_planning_test.py
src/      rviz_path_visualizer.cpp
param/    move_base, costmap, DWA (and unused base_local_planner) parameters
map/      saved GMapping maps (.pgm/.yaml) for both test worlds
worlds/   Gazebo worlds (two test rooms + house world used for mapping)
urdf/, meshes/  TurtleBot3 model files (ROBOTIS, see Credits)
rviz/     RViz configuration
docs/media/     figures from the report and the version 2 comparison
test/           planner tests (pytest, no ROS needed)
```

## Build and run

> **Not verified here.** These steps come from the launch files, `CMakeLists.txt` and `package.xml` in this repository. I did not build or run them in a ROS environment while writing this README. The target platform is **Ubuntu 20.04 + ROS Noetic** with Gazebo 11 (the Python node targets Python 3).

### Dependencies

The launch files use these packages, but `package.xml` does not declare all of them, so `rosdep` may miss some:

`gazebo_ros`, `turtlebot3_description`, `turtlebot3_navigation`, `turtlebot3_gazebo` (only for the RViz config of the GMapping launch), `slam_gmapping`, `map_server`, `amcl`, `move_base`, `dwa_local_planner`, `robot_state_publisher`, `tf`, `xacro`, `rviz`, plus `python3-numpy` and `python3-opencv` (the script imports `cv2`).

On Noetic these are normally available as Debian packages, for example:

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gazebo-ros-pkgs ros-noetic-slam-gmapping ros-noetic-navigation \
  python3-numpy python3-opencv
```

### Build

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/eldiddy/aspirante.git
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make          # builds rviz_path_visualizer, installs the Python node
source devel/setup.bash
```

### Run coverage

```bash
# Single rectangular room (world aspirante_test1, map aspirante_test1)
roslaunch aspirante aspirante_test.launch

# Two rooms connected by a passage (world aspirante_test2, map aspirante_test2)
roslaunch aspirante aspirante_test2.launch
```

Gazebo, `map_server`, AMCL, `move_base`, the coverage planner, the path visualizer and RViz all start together. The planner waits for `/map` and for the `move_base` action server, and then sends goals one at a time.

- The `model` argument defaults to `waffle`. In the current repository, that is the only URDF whose includes resolve against public packages: `turtlebot3_burger.urdf.xacro` references `el5206_description` and `turtlebot3_waffle_pi.urdf.xacro` references `cleaner_bot`, and neither package is included.
- The Gazebo GUI is always on: `gui` and `headless` are hard-coded inside the `empty_world.launch` include, so passing those arguments has no effect.
- `open_rviz:=false` disables RViz.

### Re-create a map (optional)

```bash
roslaunch aspirante aspirante_gmapping.launch
# drive the robot around (e.g. turtlebot3_teleop), then:
rosrun map_server map_saver -f <map_name>
```

`aspirante_gmapping.launch` uses the house world. Its furniture comes from the Gazebo model database (`model://cafe_table`, `mailbox`, and so on), so the first run may need internet access to download it. The report does not say how the robot was driven or how the map was saved, so the last two commands are only the standard ROS way to do it. The test maps in `map/` came from the two test worlds, not from the house world (§5.1–5.2).

## Results

All results are qualitative and come from the report: screenshots of the robot's path in RViz. The report gives no quantitative coverage metrics.

- **GMapping (§5.1, Fig. 1).** Mapping was validated in a house-like world. That map was not used in the coverage tests. Two separate worlds were built and mapped for those tests (Fig. 2).
- **Rectangular room (§5.2, §6.1, Figs. 3–6).**
  - The early versions (Figs. 3–5) left the edges and corners uncovered and produced overlapping or disordered sweeps.
  - The report attributes this to two causes: the original weighting logic, and a grid resolution that was too coarse.
  - After the grid cell size was reduced, the robot covered the whole room in an ordered zig-zag without unnecessary overlap (Fig. 6, shown at the top of this page).
- **Two rooms (§5.2, §6.2, Figs. 7–8).** Coverage stayed incomplete.
  - In one run (Fig. 7), the next waypoint lay on the dividing wall, and the robot hit the wall repeatedly.
  - A larger goal-reached threshold let the robot back off and head towards the second room (Fig. 8). It still did not follow the path into that room and went back to the first one.

<p align="center">
  <img src="docs/media/coverage_two_rooms_failure.jpg" width="560"
       alt="RViz view of an incomplete coverage attempt in a two-room map">
  <br>
  <em>Two-room environment: the robot does not complete the transition to the second room (report, Fig. 8, §5.2).</em>
</p>

The report (Table 1) lists the key `move_base` parameters as `max_vel_x = 0.26 m/s`, `xy_goal_tolerance = 0.05 m` and `inflation_radius = 0.5 m`. In the committed `param/dwa_local_planner_params.yaml`, `xy_goal_tolerance` is set to `0.1`, with a comment noting the original value of 0.05.

## Version 2: reaching the second room

After the course I rewrote the planner so that the two-room case works at least at the planning
level. The search logic now lives in [`scripts/coverage_core.py`](scripts/coverage_core.py), with no ROS
dependency, and the node in `scripts/coverage_path_planning_test.py` only feeds it the map and the
robot pose and sends the goals.

- **Free space means known and safe.** A 0.4 m cell is free only if the robot, centred on it with
  a 0.2 m radius, touches no wall and **no unknown space**. Goals can no longer fall outside the map
  or on a wall.
- **Only reachable cells are planned.** A breadth-first search from the robot's cell keeps the
  cells it can actually reach; a room behind a closed door is reported, not jumped into.
- **Moving between rooms follows free space.** When the sweep gets boxed in, the robot goes to the
  nearest unvisited cell along a shortest path through free cells, so it goes through the door
  instead of heading for the closest cell across a wall. Every step of the plan moves to a
  neighbouring cell.
- **Fewer, longer goals.** Straight runs are merged into one `move_base` goal.
- **ROS fixes.** The map origin and resolution come from `/map`, the start pose comes from TF in the
  `map` frame, and a goal counts as reached when `move_base` reports success.

`python3 scripts/simulate_coverage.py --figure docs/media/coverage_comparison.png` plans on the two
saved maps with both planners and checks where every cell of the plan falls. It does not simulate
the robot's motion:

| Map | Planner | Cells in plan | In unknown space | Jumps between non-adjacent cells | Reachable cells covered |
|---|---|---:|---:|---:|---:|
| One room (`aspirante_test1`) | original | 2,218 | 2,050 | 11 | 100% |
| One room (`aspirante_test1`) | version 2 | 171 | 0 | 0 | 100% |
| Two rooms (`aspirante_test2`) | original | 2,225 | 2,018 | 8 | 100% |
| Two rooms (`aspirante_test2`) | version 2 | 196 | 0 | 0 | 100% |

The original plan does visit every room cell, but about nine in ten of its cells lie in unknown space
outside the walls and several steps jump across walls, which matches the stalls described in the
report. Version 2 needs 60 and 73 navigation goals on the two maps. The figure crops away the
original plan's excursions outside the map:

<p align="center">
  <img src="docs/media/coverage_comparison.png" width="760"
       alt="Coverage plans of the original planner and version 2 on both maps">
</p>

**Not yet verified in Gazebo.** These numbers describe the plans. The ROS node with version 2 has
only been checked for syntax here, because this machine has no ROS 1 installation; a run in both
test worlds is the next step. `pytest test/` runs the planner tests (two rooms through a door,
closed door, unknown space, robot radius, goal compression).

## Limitations

### From the report (§6, §7)

- The planner can place goals in unreachable spots, such as directly on interior walls. This causes collisions and stalls.
- The coarse grid does not represent doorways and passages correctly, so moving between rooms fails.
- Coverage quality depends heavily on the grid resolution and on `move_base` tuning: costmap size, goal tolerance and safety margins.
- Many consecutive nearby goals can make the global planner produce suboptimal, overly wide paths.
- Keeping RViz in sync with Gazebo took significant effort, in particular the LaserScan, odometry and TF configuration.

### Known issues in the current code

These come from my own review of the code after submission. They are not covered in the report.
Version 2 (see above) fixes the first two and the planner side of the third; the visualizer still
reads `/odom`.

- `process_map` marks a coarse cell as occupied only when a cell's value is `> 0`. **Unknown cells (`-1`) therefore count as free**, so the planner can generate waypoints outside the mapped area, beyond the walls.
- The start cell (`ORIGIN_X/Y = 25`) and the grid-to-world conversion are hard-coded for these maps' origin of (-10, -10) m and a cell size of 0.4 m. The code ignores `map.info.origin`.
- Both the planner and the visualizer read the robot pose from `/odom` (odometry frame), while goals and the marker use the `map` frame. Any AMCL correction shows up as an offset. Section 2.3.3 of the report says the planner uses `/amcl_pose`, but the code subscribes to `/odom`.
- The test launch files add a static `base_footprint → base_scan` transform. `robot_state_publisher` also publishes `base_scan` (under `base_link`), so `base_scan` ends up with two parents in the TF tree.
- `package.xml` does not declare several runtime dependencies (listed above), and `visualization_msgs` and `geometry_msgs` are missing from `find_package`. `cv2` is imported but never used.

## Future work (§7.1)

- An adaptive grid resolution, or a grid built to represent doors and passages explicitly.
- More structured global coverage strategies, such as wavefront or Voronoi graphs.
- Finer tuning of the global and local planners for moving between rooms and avoiding nearby obstacles.
- Failure handling and replanning when the robot gets blocked.
- Other coverage algorithms, such as Spanning Tree Coverage or Boustrophedon Cellular Decomposition.

## Credits

- **Author:** Sebastián Calderón.
- **Course:** EL5206-2 Laboratorio de Inteligencia Computacional y Robótica, Departamento de Ingeniería Eléctrica, Facultad de Ciencias Físicas y Matemáticas, Universidad de Chile. As listed in the report:
  - Professors: Carlos Navarro, Martin Adams.
  - Auxiliares: Ignacio Romero, Jorge Zambrano.
  - Ayudante: Sebastián Herrera.
  - Lab assistants: Francisco Soto, Matías Carvajal, Mattías Prieto.
- **TurtleBot3 model files.** `urdf/` and `meshes/` contain TurtleBot3 description files (URDF/xacro, STL/DAE meshes) by [ROBOTIS](https://github.com/ROBOTIS-GIT/turtlebot3), which are distributed under the Apache License 2.0. The files here carry no license headers. The waffle model also loads files from the installed `turtlebot3_description` package at runtime. `worlds/turtlebot3_house_el5206.world` appears to be based on the TurtleBot3 house world from [`turtlebot3_simulations`](https://github.com/ROBOTIS-GIT/turtlebot3_simulations), and its furniture comes from the Gazebo model database.
- **ROS packages:** GMapping, AMCL, `move_base`, `dwa_local_planner` and `map_server` from the ROS navigation and SLAM stacks.

## License

The license for my own code in this repository (`scripts/`, `src/`, and the launch, parameter, map and test-world files I wrote) **has not been chosen yet**. `package.xml` says `TODO` for now. Until a license is added, all rights are reserved by default. The third-party files listed above stay under their original licenses.
