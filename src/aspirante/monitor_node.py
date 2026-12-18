"""Measure the floor a vacuum actually swept: paint a disc of the cleaning width at every TF pose.

Coverage is reported two ways, both on the /map grid:
  * of all free floor (cells the map marks free), and
  * of the floor the robot can reach with its body: free cells within cleaning reach of a pose
    the robot centre can occupy (robot_radius away from walls) that is connected to the start.
The second is the fair score: no round robot can clean the last centimetres of a corner.

On /coverage_done (or shutdown) it writes <out>/<run>.json with the numbers and <out>/<run>_trail.csv
with the sampled poses.
"""

import csv
import json
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from aspirante.sweep import disc, paint, reachable_floor


class CoverageMonitor(Node):
    def __init__(self):
        super().__init__("coverage_monitor")
        self.declare_parameter("clean_width", 0.30)  # swept width of the vacuum under the robot
        self.declare_parameter("robot_radius", 0.2)
        self.declare_parameter("out_dir", "runs")
        self.declare_parameter("run_name", "run")
        self.declare_parameter("rate", 10.0)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.create_subscription(Bool, "/coverage_done", self._on_done, latched)
        self.pub = self.create_publisher(OccupancyGrid, "/coverage_grid", latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.map = None
        self.trail = []
        self.written = False
        self.create_timer(1.0 / self.get_parameter("rate").value, self._sample)
        self.create_timer(1.0, self._publish)

    def _on_map(self, msg):
        if self.map is not None:
            return
        self.map = msg
        info = msg.info
        occ = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.free = occ == 0
        self.swept = np.zeros_like(self.free)
        self.res = info.resolution
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        self.brush = disc(self.get_parameter("clean_width").value / 2 / self.res)
        self.get_logger().info(f"Map {info.width}x{info.height}, {self.free.sum() * self.res**2:.1f} m² free")

    def _sample(self):
        if self.map is None:
            return
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - not localized yet
            return
        x, y = t.transform.translation.x, t.transform.translation.y
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        if self.trail and stamp == self.trail[-1][0]:
            return
        self.trail.append((stamp, x, y))
        paint(self.swept, int((y - self.oy) / self.res), int((x - self.ox) / self.res), self.brush)

    def _publish(self):
        if self.map is None:
            return
        g = OccupancyGrid()
        g.header = self.map.header
        g.header.stamp = self.get_clock().now().to_msg()
        g.info = self.map.info
        data = np.full(self.free.shape, -1, np.int8)
        data[self.free] = 0
        data[self.free & self.swept] = 100
        g.data = data.ravel().tolist()
        self.pub.publish(g)

    def results(self):
        p = self.get_parameter
        start = self.trail[0]
        sr, sc = int((start[2] - self.oy) / self.res), int((start[1] - self.ox) / self.res)
        reach = reachable_floor(
            self.free, (sr, sc), int(np.ceil(p("robot_radius").value / self.res)), p("clean_width").value / 2 / self.res
        )
        xy = np.array([(x, y) for _, x, y in self.trail])
        a = self.res**2
        return {
            "run": p("run_name").value,
            "clean_width_m": p("clean_width").value,
            "robot_radius_m": p("robot_radius").value,
            "free_floor_m2": round(float(self.free.sum() * a), 2),
            "reachable_floor_m2": round(float(reach.sum() * a), 2),
            "swept_floor_m2": round(float((self.swept & self.free).sum() * a), 2),
            "coverage_of_free": round(float((self.swept & self.free).sum() / self.free.sum()), 4),
            "coverage_of_reachable": round(float((self.swept & reach).sum() / max(1, reach.sum())), 4),
            "sim_time_s": round(self.trail[-1][0] - self.trail[0][0], 1),
            "path_length_m": round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 1),
        }

    def write(self):
        if self.written or self.map is None or len(self.trail) < 2:
            return
        self.written = True
        out = self.get_parameter("out_dir").value
        name = self.get_parameter("run_name").value
        os.makedirs(out, exist_ok=True)
        res = self.results()
        with open(os.path.join(out, name + ".json"), "w") as f:
            json.dump(res, f, indent=2)
        with open(os.path.join(out, name + "_trail.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y"])
            w.writerows((f"{t:.2f}", f"{x:.3f}", f"{y:.3f}") for t, x, y in self.trail)
        np.save(os.path.join(out, name + "_swept.npy"), self.swept)
        self.get_logger().info("Coverage result: " + json.dumps(res))

    def _on_done(self, msg):
        if msg.data:
            self.write()


def main():
    rclpy.init()
    node = CoverageMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
