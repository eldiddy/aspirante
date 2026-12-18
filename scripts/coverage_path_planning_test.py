#!/usr/bin/env python3
"""ROS node: plan a coverage path on /map with coverage_core and drive it through move_base.

Changes from the course version: unknown cells are not treated as free, the map origin and
resolution come from the map message, the start is the robot pose in the map frame (TF), the robot
moves between rooms along free space, straight runs are merged into single goals, and arrival
is decided by move_base's result instead of comparing /odom with goals in the map frame.
"""

import os
import sys

import numpy as np
import rospy
import tf
from actionlib import SimpleActionClient
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from tf.transformations import quaternion_from_euler

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import coverage_core as cc  # noqa: E402


class CoveragePathPlanner:
    def __init__(self):
        rospy.init_node("coverage_path_planner")
        self.cell_size = rospy.get_param("~cell_size", 0.4)
        self.robot_radius = rospy.get_param("~robot_radius", 0.2)
        self.goal_timeout = rospy.get_param("~goal_timeout", 60.0)
        self.attempts = rospy.get_param("~attempts", 3)

        self.map = None
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.tf = tf.TransformListener()
        rospy.Subscriber("/map", OccupancyGrid, self.map_callback, queue_size=1, buff_size=2**24)
        self.move_base = SimpleActionClient("move_base", MoveBaseAction)

        while not rospy.is_shutdown() and self.map is None:
            rospy.loginfo_throttle(5, "Waiting for /map")
            rospy.sleep(0.1)
        self.tf.waitForTransform("map", self.base_frame, rospy.Time(0), rospy.Duration(30.0))
        self.move_base.wait_for_server()
        self.run()

    def run(self):
        info = self.map.info
        occupancy = np.array(self.map.data, dtype=int).reshape(info.height, info.width)
        free = cc.coarse_free(occupancy, info.resolution, self.cell_size, self.robot_radius)
        origin = (info.origin.position.x, info.origin.position.y)
        (rx, ry, _), _ = self.tf.lookupTransform("map", self.base_frame, rospy.Time(0))
        here = cc.world_to_cell((rx, ry), origin, self.cell_size)
        start = cc.nearest_free(free, here)
        path = cc.plan_coverage(free, start)
        stats = cc.coverage_stats(free, start, path)
        goals = cc.compress(path)
        rospy.loginfo(
            "Coverage plan: %d reachable cells of %d free, %d steps, %d goals",
            stats["reachable_cells"],
            stats["free_cells"],
            stats["steps"],
            len(goals),
        )

        reached = 0
        for i, cell in enumerate(goals[1:], 1):
            if rospy.is_shutdown():
                return
            x, y = cc.cell_to_world(cell, origin, self.cell_size)
            px, py = cc.cell_to_world(goals[i - 1], origin, self.cell_size)
            if any(self.navigate(x, y, np.arctan2(y - py, x - px)) for _ in range(self.attempts)):
                reached += 1
            else:
                rospy.logwarn("Skipping goal %d/%d at (%.2f, %.2f)", i, len(goals) - 1, x, y)
        rospy.loginfo("Coverage finished: %d of %d goals reached", reached, len(goals) - 1)

    def navigate(self, x, y, yaw):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation = Quaternion(*quaternion_from_euler(0, 0, yaw))
        self.move_base.send_goal(goal)
        if not self.move_base.wait_for_result(rospy.Duration(self.goal_timeout)):
            self.move_base.cancel_goal()
            rospy.logwarn("Goal timed out after %.0f s", self.goal_timeout)
            return False
        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    def map_callback(self, msg):
        self.map = msg


if __name__ == "__main__":
    try:
        CoveragePathPlanner()
    except rospy.ROSInterruptException:
        pass
