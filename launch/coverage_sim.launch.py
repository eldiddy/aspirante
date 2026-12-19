"""Clean one of the generated houses: Gazebo + TurtleBot3 + Nav2 (AMCL on the known map) + coverage nodes.

ros2 launch aspirante coverage_sim.launch.py house:=two_rooms
ros2 launch aspirante coverage_sim.launch.py house:=family_house record:=true headless:=false
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = get_package_share_directory("aspirante")
    house = LaunchConfiguration("house").perform(context)
    out = os.path.abspath(LaunchConfiguration("out_dir").perform(context))
    with open(os.path.join(share, "config", "houses.yaml")) as f:
        info = yaml.safe_load(f)[house]
    x, y = info["start"]
    sim = {"use_sim_time": True}
    # AMCL starts at the spawn pose, so Nav2 activates without waiting for an /initialpose message.
    with open(os.path.join(share, "config", "nav2_params.yaml")) as f:
        params = yaml.safe_load(f)
    amcl = params["amcl"]["ros__parameters"]
    amcl["set_initial_pose"] = True
    amcl["initial_pose"] = {"x": float(x), "y": float(y), "z": 0.0, "yaw": 0.0}
    params_file = tempfile.NamedTemporaryFile("w", prefix="aspirante_nav2_", suffix=".yaml", delete=False)
    yaml.safe_dump(params, params_file)
    params_file.close()
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"), "launch", "tb3_simulation_launch.py")
        ),
        launch_arguments={
            "world": os.path.join(share, "worlds", house + ".sdf"),
            "map": os.path.join(share, "maps", house + ".yaml"),
            "params_file": params_file.name,
            "x_pose": str(x),
            "y_pose": str(y),
            "headless": LaunchConfiguration("headless"),
            "use_rviz": LaunchConfiguration("rviz"),
        }.items(),
    )
    cams = ["overhead_cam", "hero_cam"]
    record = LaunchConfiguration("record")
    return [
        nav2,
        Node(
            package="aspirante",
            executable="coverage_planner",
            parameters=[
                sim,
                {
                    "lanes": LaunchConfiguration("lanes").perform(context) == "true",
                },
            ],
            output="screen",
        ),
        Node(
            package="aspirante",
            executable="coverage_monitor",
            parameters=[sim, {"out_dir": out, "run_name": house}],
            output="screen",
        ),
        Node(  # Gazebo's true poses, so the monitor can measure the floor actually swept
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="ground_truth_bridge",
            arguments=["/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"],
            remappings=[("/world/default/dynamic_pose/info", "/ground_truth/poses")],
            parameters=[sim],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[f"/{c}/image@sensor_msgs/msg/Image[gz.msgs.Image" for c in cams],
            parameters=[sim],
            condition=IfCondition(record),
        ),
        Node(
            package="aspirante",
            executable="recorder",
            parameters=[sim, {"out_dir": os.path.join(out, house + "_frames"), "cameras": cams}],
            condition=IfCondition(record),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "house", default_value="two_rooms", description="studio | two_rooms | apartment | family_house"
            ),
            DeclareLaunchArgument("out_dir", default_value="runs"),
            DeclareLaunchArgument("headless", default_value="True"),
            DeclareLaunchArgument("rviz", default_value="False"),
            DeclareLaunchArgument("record", default_value="false"),
            DeclareLaunchArgument("lanes", default_value="true", description="false: edge pass only"),
            OpaqueFunction(function=setup),
        ]
    )
