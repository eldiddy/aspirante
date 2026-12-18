#!/usr/bin/env python3
"""Coverage path planner node (report section 4.3).

The planning logic lives in the ROS-free module ``aspirante.coverage``
(src/aspirante/coverage.py), which is tested offline in tests/.

The robot pose is read from ``/amcl_pose`` (map frame), as the report
describes in section 2.3.3, instead of ``/odom`` (odom frame): goals are sent in
the ``map`` frame, so the pose must be in the same frame. AMCL only publishes
after a filter update (the robot has moved ``update_min_d``/``update_min_a``),
so the pose can lag; a goal that ``move_base`` reports as SUCCEEDED therefore
also counts as reached.
"""
import rospy
import numpy as np
from actionlib import SimpleActionClient
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Quaternion
from tf.transformations import quaternion_from_euler
from actionlib_msgs.msg import GoalStatus

from aspirante import coverage

class CoveragePathPlanner:
    def __init__(self):
        rospy.init_node('coverage_path_planner')
        
        # Configuration parameters
        self.THRESHOLD = rospy.get_param('~goal_threshold', 0.25)
        self.GRID_RESOLUTION = rospy.get_param('~grid_resolution', 0.4)
        self.POSE_TIMEOUT = rospy.get_param('~pose_timeout', 5.0)
        # Grow walls and unknown space by the robot radius before reducing the map
        self.ROBOT_RADIUS = rospy.get_param('~robot_radius', 0.2)
        self.grid = None  # coverage.CoarseGrid, set in process_map()
        
        # State variables
        self.current_map = None
        self.robot_pose = Pose()  # map frame, from /amcl_pose
        self.map_received = False
        self.pose_received = False
        
        # Setup ROS components
        self.map_sub = rospy.Subscriber('/map', OccupancyGrid, self.map_callback, queue_size=1, buff_size=2**24)
        self.pose_sub = rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.pose_callback, queue_size=10)
        self.move_base = SimpleActionClient('move_base', MoveBaseAction)

        # Wait for map
        while not rospy.is_shutdown() and self.current_map is None:
            rospy.sleep(0.1)
        
        # Wait for move_base
        self.move_base.wait_for_server()

        # Wait (bounded) for a first AMCL pose to choose the start cell
        deadline = rospy.Time.now() + rospy.Duration(self.POSE_TIMEOUT)
        while not rospy.is_shutdown() and not self.pose_received and rospy.Time.now() < deadline:
            rospy.sleep(0.1)
        if not self.pose_received:
            rospy.logwarn("No /amcl_pose yet: planning from the map-frame origin (0, 0)")

        # Launch coverage planner
        self.run_coverage_planner()

    
    def run_coverage_planner(self):
        """
        Main execution flow with proper error handling
        """
        # Process map and plan path
        reduced_map = self.process_map()
        coverage_path = self.plan_path(reduced_map)

        # Execute path
        self.execute_path(coverage_path)
        rospy.loginfo("Coverage complete!")
    

    def process_map(self):
        """
        Reduce the occupancy grid to coarse cells. A coarse cell is free only if
        all its map cells are known and free; origin and resolution come from
        map.info.
        """
        info = self.current_map.info
        q = info.origin.orientation
        if abs(q.z) > 1e-6 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
            rospy.logwarn("Map origin has a rotation; the planner assumes zero yaw")
        self.grid = coverage.reduce_map(
            self.current_map.data, info.width, info.height, info.resolution,
            info.origin.position.x, info.origin.position.y, self.GRID_RESOLUTION,
            robot_radius=self.ROBOT_RADIUS)
        rospy.loginfo(f"Coarse grid {self.grid.shape[0]}x{self.grid.shape[1]} cells of "
                      f"{self.grid.cell_size:.2f} m, {int(self.grid.free.sum())} free")
        return self.grid.free


    def plan_path(self, map_data):
        """
        Generate coverage path using BFS with weights (see aspirante.coverage)
        """
        if self.pose_received:
            x, y = self.robot_pose.position.x, self.robot_pose.position.y
        else:
            x, y = 0.0, 0.0
        # Start at the robot's cell, or at the nearest free cell if it is blocked
        start = coverage.start_cell(self.grid, x, y)
        if start is None:
            rospy.logerr("The reduced map has no free cell")
            return []
        cells = coverage.plan_coverage(map_data, start)
        # One goal per straight run instead of one per cell
        path = coverage.compress(cells)
        rospy.loginfo(f"Planned {len(cells)} cells as {len(path)} goals from cell {start}")
        return path
    

    def execute_path(self, path):
        """
        Execute the planned path with navigation
        """
        for i, waypoint in enumerate(path):
            if rospy.is_shutdown():
                break

            # Create navigation goal
            goal = self.create_nav_goal(waypoint)
            rospy.loginfo(f"Navigating to [{waypoint[0]},{waypoint[1]}] at ({goal.target_pose.pose.position.x:.2f},{goal.target_pose.pose.position.y:.2f})")
            
            # Reaching waypoint with retries
            for attempt in range(3):
                if self.navigate_to_goal(goal):
                    break

    
    def create_nav_goal(self, waypoint):
        """
        Create a navigation goal with proper orientation
        """
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        
        # Convert grid to world coordinates (centre of the coarse cell)
        x, y = self.grid.cell_to_world(waypoint)
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        
        # Calculate orientation towards goal
        dx = goal.target_pose.pose.position.x - self.robot_pose.position.x
        dy = goal.target_pose.pose.position.y - self.robot_pose.position.y
        yaw = np.arctan2(dy, dx)
        q = quaternion_from_euler(0, 0, yaw)
        goal.target_pose.pose.orientation = Quaternion(*q)
        
        return goal
    

    def navigate_to_goal(self, goal):
        """
        Execute navigation to a single waypoint
        """
        self.move_base.send_goal(goal)
        start_time = rospy.Time.now()
        
        while not rospy.is_shutdown():
            # Check if reached
            distance = np.hypot(
                self.robot_pose.position.x - goal.target_pose.pose.position.x,
                self.robot_pose.position.y - goal.target_pose.pose.position.y)
            
            state = self.move_base.get_state()
            if distance < self.THRESHOLD or state == GoalStatus.SUCCEEDED:
                rospy.loginfo("Waypoint reached")
                return True
            
            # Check timeout
            if (rospy.Time.now() - start_time).to_sec() > 30.0:
                rospy.logwarn("Navigation timeout")
                self.move_base.cancel_goal()
                return False
            
            # Check for failures
            if state in [GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.PREEMPTED]:
                rospy.logwarn(f"Navigation failed with state {GoalStatus.to_string(state)}")
                return False
            
            rospy.sleep(0.1)
        
        return False
    

    def map_callback(self, msg):
        self.current_map = msg
        self.map_received = True
        rospy.loginfo_once("Received first map")
    

    def pose_callback(self, msg):
        self.robot_pose = msg.pose.pose
        self.pose_received = True


if __name__ == '__main__':
    try:
        CoveragePathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Navigation stopped")
    except Exception as e:
        rospy.logerr(f"Fatal error: {str(e)}")
