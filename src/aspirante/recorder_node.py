"""Save frames of the world cameras (bridged from Gazebo) as JPEGs named by sim time, for tools/make_video.py."""

import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class Recorder(Node):
    def __init__(self):
        super().__init__("recorder")
        self.declare_parameter("out_dir", "runs/frames")
        self.declare_parameter("cameras", ["overhead_cam", "hero_cam"])
        self.declare_parameter("period", 0.5)  # sim seconds between saved frames
        self.out = self.get_parameter("out_dir").value
        self.period = self.get_parameter("period").value
        self.bridge = CvBridge()
        self.last = {}
        for cam in self.get_parameter("cameras").value:
            os.makedirs(os.path.join(self.out, cam), exist_ok=True)
            self.create_subscription(Image, f"/{cam}/image", lambda m, c=cam: self._on_image(c, m), 2)

    def _on_image(self, cam, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.last.get(cam, -1e9) < self.period:
            return
        self.last[cam] = t
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        cv2.imwrite(os.path.join(self.out, cam, f"{t:09.2f}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
