"""ROS 2 coverage node: plan on /map with aspirante.coverage and drive the plan with Nav2.

Each straight run of cells is sent to Nav2's controller as an explicit straight path
(FollowPath), so the robot sweeps the lane itself instead of whatever line the global planner
prefers. Moves between runs that are not a straight line over free cells (jumps to the next
unvisited area, recovery after a failed lane) go through the global planner (ComputePathToPose).
After the lanes, the robot drives an edge pass along walls and furniture (aspirante.edges), then
revisits the cells the coverage monitor still sees unswept (touch-up).
The robot pose comes from TF (map -> base_footprint). When it finishes it publishes
/coverage_done so the monitor writes its numbers.
"""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from aspirante import coverage
from aspirante.edges import edge_loops
from aspirante.sweep import missed_cells


class CoveragePlanner(BasicNavigator):
    def __init__(self):
        super().__init__("coverage_planner")
        self.declare_parameter("cell_size", 0.25)  # lane spacing: 5 cm overlap with the 0.30 m cleaning width
        self.declare_parameter("robot_radius", 0.2)  # lane centres this far from walls (footprint half-width 0.155)
        self.declare_parameter("lanes", True)  # false: edge pass only (for tuning)
        self.declare_parameter("edge_clearance", 0.27)  # > 0.257, the footprint's turning radius; 0 disables it
        self.declare_parameter("touch_up", 150)  # most missed cells revisited after the edge pass; 0 disables it
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.plan_pub = self.create_publisher(Path, "/coverage_plan", latched)
        self.done_pub = self.create_publisher(Bool, "/coverage_done", latched)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.sweep = None
        self.create_subscription(OccupancyGrid, "/coverage_grid", self._on_sweep, latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def _on_map(self, msg):
        self.map = msg

    def _on_sweep(self, msg):
        self.sweep = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def wait_active(self, node):
        client = self.create_client(GetState, f"{node}/get_state")
        while rclpy.ok():
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
                if future.done() and future.result().current_state.label == "active":
                    break
            self.get_logger().info(f"Waiting for {node} to be active")
            rclpy.spin_once(self, timeout_sec=1.0)
        self.destroy_client(client)

    def _param(self, name):
        return self.get_parameter(name).value

    def robot_xy(self):
        return self.robot_pose()[:2]

    def robot_pose(self):
        while rclpy.ok():
            try:
                t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return t.transform.translation.x, t.transform.translation.y, yaw
            except Exception:  # noqa: BLE001 - TF not ready yet
                rclpy.spin_once(self, timeout_sec=0.2)

    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    @staticmethod
    def straight_ok(grid, a, b):
        """True if a and b share a row or column and every cell between them is free."""
        if a[0] != b[0] and a[1] != b[1]:
            return False
        rows = range(min(a[0], b[0]), max(a[0], b[0]) + 1)
        cols = range(min(a[1], b[1]), max(a[1], b[1]) + 1)
        return all(grid.free[r, c] for r in rows for c in cols)

    def straight(self, pa, pb, step=0.05):
        return self.polyline([pa, pb], step)

    def polyline(self, points, step=0.05):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        yaw = 0.0
        for pa, pb in zip(points, points[1:]):
            yaw = math.atan2(pb[1] - pa[1], pb[0] - pa[0])
            n = max(1, int(math.hypot(pb[0] - pa[0], pb[1] - pa[1]) / step))
            path.poses += [
                self.pose(pa[0] + (pb[0] - pa[0]) * k / n, pa[1] + (pb[1] - pa[1]) * k / n, yaw) for k in range(n)
            ]
        path.poses.append(self.pose(*points[-1], yaw))
        return path

    def edge_pass(self, start_xy):
        info = self.map.info
        occ = np.asarray(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        loops = edge_loops(
            occ,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            start_xy,
            self._param("edge_clearance"),
        )
        self.get_logger().info(
            f"Edge pass: {len(loops)} loops, "
            f"{sum(np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in loops):.1f} m"
        )
        failed = 0
        while loops:
            x, y = self.robot_xy()
            # next loop: the one with the closest point, entered at that point
            dist = [np.hypot(p[:, 0] - x, p[:, 1] - y) for p in loops]
            k = int(np.argmin([d.min() for d in dist]))
            i = int(np.argmin(dist[k]))
            loop = loops.pop(k)[:-1]
            loop = np.vstack([loop[i:], loop[: i + 1]])
            if dist[k][i] > 0.3 and not self.transit(tuple(loop[0])):
                failed += 1
                continue
            # in pieces of about 2 m: a closed path ends where it starts (the goal checker would stop at
            # once), and a piece blocked at a tight corner only skips that piece
            dense = self.polyline([tuple(p) for p in loop]).poses
            for k in range(0, len(dense) - 1, 40):
                piece = Path(header=dense[0].header, poses=dense[k : k + 41])
                x, y = self.robot_xy()
                start = piece.poses[0].pose.position
                if math.hypot(start.x - x, start.y - y) > 0.3 and not self.transit((start.x, start.y)):
                    failed += 1
                    continue
                ok = self.drive(piece)
                failed += not ok
                end = piece.poses[-1].pose.position
                x, y = self.robot_xy()
                self.get_logger().info(
                    f"Edge piece to ({end.x:.2f}, {end.y:.2f}): {'ok' if ok else 'failed'}, robot at ({x:.2f}, {y:.2f})"
                )
        return failed

    def drive(self, path):
        """Follow a path with the controller server (MPPI); True on success."""
        if not self.followPath(path):
            return False
        while not self.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.getResult() == TaskResult.SUCCEEDED

    def transit(self, goal):
        """Global-planner path from the robot to goal, then follow it. If no path starts at the
        robot (it ended a lane inside a wall's inflated core), back away or step forward and retry."""
        for attempt in range(3):
            x, y = self.robot_xy()
            target = self.pose(goal[0], goal[1], math.atan2(goal[1] - y, goal[0] - x))
            path = self.getPath(self.pose(x, y, 0.0), target, use_start=True)
            if path is not None and len(path.poses) > 0:
                return self.drive(path)
            if attempt < 2:
                self.unstick(attempt)
        return False

    def unstick(self, attempt):
        """Nav2's back-up first; if it refuses (it does when the footprint already touches the
        obstacle), drive straight away from the nearest wall pixel with raw velocity commands."""
        if attempt == 0:
            if self.backup(backup_dist=0.2, backup_speed=0.05):
                while not self.isTaskComplete():
                    rclpy.spin_once(self, timeout_sec=0.1)
            if self.getResult() == TaskResult.SUCCEEDED:
                self.get_logger().info("Unstick: backed up")
                return
        info = self.map.info
        occ = np.asarray(self.map.data, dtype=np.int16).reshape(info.height, info.width) == 100
        x, y, yaw = self.robot_pose()
        rows, cols = np.nonzero(occ)
        wx = info.origin.position.x + (cols + 0.5) * info.resolution
        wy = info.origin.position.y + (rows + 0.5) * info.resolution
        k = int(np.argmin(np.hypot(wx - x, wy - y)))
        # turn until the robot's front or back points away from the wall (whichever is closer), then drive
        away = math.atan2(y - wy[k], x - wx[k])
        err = (away - yaw + math.pi) % (2 * math.pi) - math.pi
        sign = 1.0
        if abs(err) > math.pi / 2:  # back away instead: the rear points within 90 degrees of "away"
            sign = -1.0
            err = (away + math.pi - yaw + math.pi) % (2 * math.pi) - math.pi
        self.raw(angular=0.4 if err > 0 else -0.4, seconds=abs(err) / 0.4)
        self.raw(linear=0.08 * sign, seconds=2.5)
        x2, y2 = self.robot_xy()
        self.get_logger().info(
            f"Unstick: turned {math.degrees(err):.0f} deg and drove {'forward' if sign > 0 else 'back'} "
            f"from ({x:.2f}, {y:.2f}) to ({x2:.2f}, {y2:.2f})"
        )

    def raw(self, linear=0.0, angular=0.0, seconds=1.0):
        twist = Twist()
        twist.linear.x, twist.angular.z = linear, angular
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            self.cmd_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd_pub.publish(Twist())

    def touch_up(self, grid, budget):
        """Revisit cells the monitor still sees mostly unswept, nearest first, until none are left
        or the budget of goals is spent. Each cell is tried once."""
        tried, visited, failed = set(), 0, 0
        while visited < budget:
            end = self.get_clock().now() + Duration(seconds=1.5)  # let /coverage_grid catch up
            while self.get_clock().now() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self.sweep is None:
                break
            todo = [c for c in missed_cells(grid.free, grid.factor, self.sweep) if c not in tried]
            if not todo:
                break
            x, y = self.robot_xy()
            cell = min(todo, key=lambda c: math.dist(grid.cell_to_world(c), (x, y)))
            tried.add(cell)
            visited += 1
            failed += not self.transit(grid.cell_to_world(cell))
        self.get_logger().info(f"Touch-up: {visited} missed cells revisited ({failed} failed)")
        return visited, failed

    def run(self):
        # AMCL gets the start pose from its parameters (see the launch file), so only the servers this
        # node calls need to be active. BasicNavigator.waitUntilNav2Active waits for each lifecycle
        # response without a timeout and hung for good when one was lost.
        for server in ("controller_server", "planner_server"):
            self.wait_active(server)
        while self.map is None:
            rclpy.spin_once(self, timeout_sec=0.2)
        info = self.map.info
        grid = coverage.reduce_map(
            self.map.data,
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            self._param("cell_size"),
            occupied_thresh=50,
            robot_radius=self._param("robot_radius"),
        )
        start = coverage.start_cell(grid, *self.robot_xy())
        cells = coverage.plan_coverage(grid.free, start)
        goals = coverage.compress(cells)
        self.get_logger().info(
            f"Coverage plan: {len(cells)} cells of {grid.cell_size:.2f} m "
            f"({int(grid.free.sum())} free), {len(goals) - 1} lanes"
        )
        path = Path()
        path.header.frame_id = "map"
        path.poses = [self.pose(*grid.cell_to_world(c), 0.0) for c in cells]
        self.plan_pub.publish(path)

        t0 = time.monotonic()
        failed = 0
        for i, (a, b) in enumerate(zip(goals, goals[1:]) if self._param("lanes") else []):
            if i % 10 == 0:
                self.get_logger().info(f"Lane {i}/{len(goals) - 1}")
            pa, pb = grid.cell_to_world(a), grid.cell_to_world(b)
            if self.straight_ok(grid, a, b):
                x, y = self.robot_xy()
                if math.hypot(x - pa[0], y - pa[1]) > 0.3 and not self.transit(pa):
                    failed += 1
                    continue
                ok = self.drive(self.straight(pa, pb))
                if not ok:  # the controller gave up partway: finish the lane through the global planner
                    ok = self.transit(pb)
            else:
                ok = self.transit(pb)
            failed += not ok
        edge_failed = self.edge_pass(grid.cell_to_world(start)) if self._param("edge_clearance") > 0 else 0
        touched, touch_failed = self.touch_up(grid, self._param("touch_up")) if self._param("touch_up") > 0 else (0, 0)
        self.get_logger().info(
            f"Coverage run finished: {len(goals) - 1} lanes ({failed} failed), edge loops failed {edge_failed}, "
            f"touch-up {touched} cells ({touch_failed} failed), "
            f"{time.monotonic() - t0:.0f} s wall time"
        )
        self.done_pub.publish(Bool(data=True))
        # Give the monitor time to receive /coverage_done before shutting down.
        end = self.get_clock().now() + Duration(seconds=2.0)
        while self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.2)


def main():
    rclpy.init()
    node = CoveragePlanner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
