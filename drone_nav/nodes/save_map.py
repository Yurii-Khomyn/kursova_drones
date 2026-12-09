"""Зберігає карту SLAM, поточний шлях, контрольні точки й дрон у PNG (для звіту й діагностики).

    ros2 run drone_nav save_map            # під час або після польоту
"""
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from drone_nav.core.mission import targets_from_offsets
from drone_nav.nodes.map_pose import MapPose

POSE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class MapSaver(Node):
    def __init__(self):
        super().__init__("save_map")
        flat = list(self.declare_parameter(
            "route_offsets", [4.6, 0.5, 6.4, -1.4, 8.2, -0.4, 7.0, 0.8, 4.6, 1.4]).value)
        self.offsets = list(zip(flat[0::2], flat[1::2]))
        self.out_dir = os.path.expanduser(self.declare_parameter("out_dir", "~/kursova_results").value)
        self.map = None
        self.path = []
        self.ekf_xy = None
        self.map_pose = MapPose(self)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, 1)
        self.planning_map = None
        self.create_subscription(OccupancyGrid, "/planning_map", self.on_planning_map, 1)
        self.create_subscription(Path, "/planned_path", self.on_path, 10)
        self.create_subscription(PoseStamped, "/ap/v1/pose/filtered", self.on_pose, POSE_QOS)

    def on_map(self, msg):
        self.map = msg

    def on_planning_map(self, msg):
        self.planning_map = msg

    def on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_pose(self, msg):
        self.ekf_xy = (msg.pose.position.x, msg.pose.position.y)

    def save(self):
        import matplotlib  # pylint: disable=import-outside-toplevel
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt  # pylint: disable=import-outside-toplevel

        source = self.planning_map or self.map
        info = source.info
        data = np.array(source.data, dtype=np.int16).reshape(info.height, info.width)
        image = np.full(data.shape, 0.75)           # невідомо - сіре
        image[(data >= 0) & (data < 50)] = 1.0      # вільно - біле
        image[data >= 50] = 0.0                     # зайнято - чорне
        x0, y0 = info.origin.position.x, info.origin.position.y
        extent = [x0, x0 + info.width * info.resolution, y0, y0 + info.height * info.resolution]

        fig, ax = plt.subplots(figsize=(9, 9))
        ax.imshow(image, cmap="gray", origin="lower", extent=extent, vmin=0, vmax=1)
        targets = targets_from_offsets((0.0, 0.0), self.offsets)
        ax.plot(*zip(*targets), "bo", markersize=8, label="Контрольні точки P1-P5")
        for i, (x, y) in enumerate(targets, 1):
            ax.annotate(f"P{i}", (x, y), xytext=(5, 5), textcoords="offset points", color="blue")
        if len(self.path) > 1:
            ax.plot(*zip(*self.path), "r-", linewidth=2, label="Поточний шлях (Dijkstra)")
        drone = self.map_pose.xy()
        if drone:
            ax.plot(*drone, "g^", markersize=12, label="Дрон (карта SLAM)")
        if self.ekf_xy:
            ax.plot(*self.ekf_xy, "mx", markersize=10, label="Дрон (ArduPilot)")
        ax.set_xlabel("x, м")
        ax.set_ylabel("y, м")
        kind = "для планування (SLAM + живий скан)" if self.planning_map else "SLAM"
        ax.set_title(f"Карта {kind}, роздільність {info.resolution:.2f} м")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)
        os.makedirs(self.out_dir, exist_ok=True)
        out = os.path.join(self.out_dir, time.strftime("map_%H%M%S.png"))
        fig.savefig(out, dpi=150, bbox_inches="tight")
        self.get_logger().info(f"Saved {out}")


def main():
    rclpy.init()
    node = MapSaver()
    deadline = time.monotonic() + 15.0
    try:
        while rclpy.ok() and time.monotonic() < deadline and node.map is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        for _ in range(10):  # ще трохи, щоб підтягнулися шлях і TF
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.map is None:
            node.get_logger().error("No /map received in 15 s (is Cartographer running?)")
        else:
            node.save()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
