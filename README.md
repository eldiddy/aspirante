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

Steps 3–5 below describe the planner as submitted, which produced the results in this README. Some details changed afterwards; see [Fixed after submission](#fixed-after-submission).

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
  AMCL -- /amcl_pose --> CPP
  CPP -- MoveBase action goals --> MB
  MB -- /cmd_vel --> GZ
  GZ -- /odom --> VIS[rviz_path_visualizer]
  VIS -- /visualization_marker --> RV[RViz<br/>rviz/rviz_config.rviz]
```

| Component | Source | Role |
|---|---|---|
| `coverage_path_planning_test` | [`scripts/coverage_path_planning_test.py`](scripts/coverage_path_planning_test.py) | Coverage planner node (Python, `rospy`): reads `/map` and `/amcl_pose`, plans with [`src/aspirante/coverage.py`](src/aspirante/coverage.py) (map reduction, BFS weighting, path ordering; no ROS imports) and sends the goals to `move_base` |
| `rviz_path_visualizer` | [`src/rviz_path_visualizer.cpp`](src/rviz_path_visualizer.cpp) | C++ node: builds a `LINE_STRIP` marker from `/odom` positions so RViz draws the path the robot drove |
| `move_base` | [`param/*.yaml`](param/) | Costmaps, DWA and `move_base` parameters |
| `amcl` | `turtlebot3_navigation/launch/amcl.launch` | Localization with the default TurtleBot3 parameters |
| `map_server`, `robot_state_publisher`, `spawn_model`, `static_transform_publisher` | launch files | Map, robot model and TF |
| `slam_gmapping` | [`launch/aspirante_gmapping.launch`](launch/aspirante_gmapping.launch) | Mapping run in `worlds/turtlebot3_house_el5206.world` |

Repository layout:

```
launch/   aspirante_test.launch, aspirante_test2.launch, aspirante_gmapping.launch
scripts/  coverage_path_planning_test.py (ROS node)
src/      rviz_path_visualizer.cpp, aspirante/coverage.py (planner core, installed via setup.py)
tests/    offline pytest tests of the planner core (no ROS needed)
param/    move_base, costmap, DWA (and unused base_local_planner) parameters
map/      saved GMapping maps (.pgm/.yaml) for both test worlds
worlds/   Gazebo worlds (two test rooms + house world used for mapping)
urdf/, meshes/  TurtleBot3 model files (ROBOTIS, see Credits)
rviz/     RViz configuration
docs/media/     figures taken from the report
```


## Build and run

> **Not verified here.** These steps come from the launch files, `CMakeLists.txt` and `package.xml` in this repository. I did not build or run them in a ROS environment while writing this README. The target platform is **Ubuntu 20.04 + ROS Noetic** with Gazebo 11 (the Python node targets Python 3).

### Dependencies

`package.xml` declares the packages the launch files use, so `rosdep` should find them:

`gazebo_ros`, `turtlebot3_description`, `turtlebot3_navigation`, `turtlebot3_gazebo` (only for the RViz config of the GMapping launch), `gmapping` (from `slam_gmapping`), `map_server`, `amcl`, `move_base`, `dwa_local_planner`, `robot_state_publisher`, `tf`, `xacro`, `rviz`, plus `python3-numpy`.

On Noetic these are normally available as Debian packages, for example:

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gazebo-ros-pkgs ros-noetic-slam-gmapping ros-noetic-navigation \
  python3-numpy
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

Gazebo, `map_server`, AMCL, `move_base`, the coverage planner, the path visualizer and RViz all start together. The planner waits for `/map`, for the `move_base` action server and (up to 5 s) for a first `/amcl_pose`, and then sends goals one at a time.

- The `model` argument defaults to `waffle`. In the current repository, that is the only URDF whose includes resolve against public packages: `turtlebot3_burger.urdf.xacro` references `el5206_description` and `turtlebot3_waffle_pi.urdf.xacro` references `cleaner_bot`, and neither package is included.
- The Gazebo GUI is always on: `gui` and `headless` are hard-coded inside the `empty_world.launch` include, so passing those arguments has no effect.
- `open_rviz:=false` disables RViz.

### Offline tests (no ROS)

The planner core has no ROS imports, so its tests run with plain Python. GitHub Actions runs them on every push ([`.github/workflows/tests.yml`](.github/workflows/tests.yml)).

```bash
python3 -m pip install numpy pillow pyyaml pytest
pytest -q tests
```

The tests load `map/aspirante_test{1,2}` the way `map_server` does (trinary thresholds from the `.yaml`) and also cover small synthetic maps.

### Re-create a map (optional)

```bash
roslaunch aspirante aspirante_gmapping.launch
# drive the robot around (e.g. turtlebot3_teleop), then:
rosrun map_server map_saver -f <map_name>
```

`aspirante_gmapping.launch` uses the house world. Its furniture comes from the Gazebo model database (`model://cafe_table`, `mailbox`, and so on), so the first run may need internet access to download it. The report does not say how the robot was driven or how the map was saved, so the last two commands are only the standard ROS way to do it. The test maps in `map/` came from the two test worlds, not from the house world (§5.1–5.2).

## Results

All results are qualitative and come from the report: screenshots of the robot's path in RViz. The report gives no quantitative coverage metrics. They were obtained with the code as submitted, not with the fixes described in [Fixed after submission](#fixed-after-submission).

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

## Limitations

### From the report (§6, §7)

- The planner can place goals in unreachable spots, such as directly on interior walls. This causes collisions and stalls.
- The coarse grid does not represent doorways and passages correctly, so moving between rooms fails.
- Coverage quality depends heavily on the grid resolution and on `move_base` tuning: costmap size, goal tolerance and safety margins.
- Many consecutive nearby goals can make the global planner produce suboptimal, overly wide paths.
- Keeping RViz in sync with Gazebo took significant effort, in particular the LaserScan, odometry and TF configuration.

### Known issues in the current code

These come from my own review of the code after submission. They are not covered in the report.

- The path visualizer still reads the robot pose from `/odom` (odometry frame) while its marker uses the `map` frame, so any AMCL correction shows up as an offset in the drawn path.
- The test launch files add a static `base_footprint → base_scan` transform. `robot_state_publisher` also publishes `base_scan` (under `base_link`), so `base_scan` ends up with two parents in the TF tree.

### Fixed after submission

These bugs were found in the same review and fixed after submission. The results above and in the report come from the code **before** these fixes. The fixed planner is covered by the offline tests in [`tests/test_coverage.py`](tests/test_coverage.py), but **it has not been run in ROS or Gazebo**.

- **Unknown cells counted as free.** `process_map` treated unknown cells (`-1`) as free, so the planner generated waypoints outside the mapped area, beyond the walls. A coarse cell is now free only if every map cell in its block is known and free. Tests: `test_unknown_cells_are_not_traversable`, `test_map_waypoints_only_on_known_free_map_cells`, `test_map_waypoints_inside_walls`.
- **Hard-coded map geometry.** The start cell (`ORIGIN_X/Y = 25`) and the grid-to-world conversion assumed these maps' origin of (-10, -10) m. Origin and resolution now come from `map.info`. The start cell comes from the robot pose, or from world (0, 0) if there is no pose yet, and moves to the nearest free cell if it is blocked. Goals are now the centres of the coarse cells instead of their corners. Maps whose size is not a multiple of the reduction factor are padded with non-traversable cells; before, an obstacle in the last partial block raised `IndexError`. Tests: `test_map_grid_geometry_comes_from_map_info`, `test_start_on_obstacle_uses_nearest_free_cell`, `test_start_from_world_pose_on_obstacle`, `test_map_size_not_multiple_of_factor_is_padded`, `test_cell_world_round_trip`.
- **Jumps by straight-line distance.** When the robot had no unvisited neighbour left, the planner jumped to the nearest unvisited cell in a straight line, which could be behind a wall or unreachable. It now jumps to the nearest unvisited cell by BFS distance over free cells and stops when no reachable cell is left. Tests: `test_jump_goes_to_nearest_cell_by_path_not_straight_line`, `test_jumps_are_to_nearest_reachable_unvisited_cell`, `test_unreachable_region_is_not_visited`.
- **Pose in the wrong frame.** The planner read the pose from `/odom` (odometry frame) while sending goals in the `map` frame. It now subscribes to `/amcl_pose` (map frame), as section 2.3.3 of the report describes. I chose `/amcl_pose` over a TF lookup of `map → base_footprint` because it needs no extra listener. AMCL publishes only after a filter update, so the pose can lag. For that reason a goal that `move_base` reports as `SUCCEEDED` now also counts as reached. This change cannot be tested offline.
- **Packaging.** The unused `cv2` import and the `opencv2`/`cv_bridge` dependencies were removed. `package.xml` now declares the runtime dependencies of the launch files and `python3-numpy`. The duplicated `catkin REQUIRED` in `find_package` was removed, and `geometry_msgs` and `visualization_msgs` were added. The package has not been built with catkin after these changes.

Effect on the saved maps, computed offline: the submitted `process_map`/`plan_path` (run unchanged with ROS stubbed out, committed parameters: 0.4 m cells, start cell (25, 25)) compared with the fixed planner, both starting at world (0, 0):

| Map | Submitted: waypoints | Submitted: waypoints on free cells reachable from the start | Fixed: waypoints (= all free cells reachable from the start) |
|---|---|---|---|
| `aspirante_test1` (one room) | 2218 | 168 | 168 |
| `aspirante_test2` (two rooms) | 2225 | 207 | 207 |

With the submitted code the remaining waypoints (2050 and 2018) fall in unknown space outside the walls. In both maps the path leaves the walled area through a straight-line jump: in `aspirante_test1` after all 168 room cells, in `aspirante_test2` already at the 67th waypoint, after only 66 of the 207 reachable cells.

- **Goals too close to walls, one goal per cell.** Obstacles and unknown space are now grown by the robot radius (`~robot_radius`, 0.2 m) before the map is reduced, so every goal is a pose the robot can occupy, and straight runs of cells are merged into one goal (`compress`). A coarse cell is then free when its centre is, so a doorway slightly wider than the robot stays open whatever its alignment with the grid. On the saved maps this gives 168 and 194 cells, sent as 32 and 46 goals. Tests: `test_two_rooms_through_a_door_are_both_covered`, `test_closed_door_leaves_the_second_room_alone`, `test_robot_radius_keeps_coarse_cells_off_walls`, `test_compress_keeps_turns_jumps_and_ends`, `test_door_just_wider_than_robot_stays_open_whatever_the_alignment`.

[`tools/compare_planners.py`](tools/compare_planners.py) draws both plans on the saved maps (the original plan's excursions outside the walls are cropped):

<p align="center">
  <img src="docs/media/coverage_comparison.png" width="760" alt="Submitted and fixed coverage plans on both saved maps">
</p>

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
