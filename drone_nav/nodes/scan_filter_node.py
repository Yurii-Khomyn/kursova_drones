"""Вузол фільтрації скану: /scan -> /scan_filtered без променів, що влучили в підлогу."""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from drone_nav.core.scan_filter import remove_floor_hits

SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class ScanFilter(Node):
    def __init__(self):
        super().__init__("scan_filter")
        self.floor_margin = self.declare_parameter("floor_margin", 0.4).value
        self.pose = None
        self.create_subscription(PoseStamped, "/ap/v1/pose/filtered", self.on_pose, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.pub = self.create_publisher(LaserScan, "/scan_filtered", 10)

    def on_pose(self, msg):
        self.pose = msg.pose

    def on_scan(self, msg):
        if self.pose is not None:
            q = self.pose.orientation
            msg.ranges = remove_floor_hits(msg.ranges, msg.angle_min, msg.angle_increment,
                                           (q.x, q.y, q.z, q.w), self.pose.position.z,
                                           self.floor_margin)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
