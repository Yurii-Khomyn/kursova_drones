"""Вузол перешкод: випадкові статичні перешкоди до зльоту і динамічна під час польоту."""
import math
import os
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32

from drone_nav.core.mission import targets_from_offsets
from drone_nav.core.obstacle_placement import place_dynamic, place_static
from drone_nav.core.obstacles import to_sdf
from drone_nav.core.world_walls import load_walls

POSE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__("obstacle_spawner")
        p = self.declare_parameter
        flat = list(p("route_offsets", [4.6, 0.5, 6.4, -1.4, 8.2, -0.4, 7.0, 0.8, 4.6, 1.4]).value)
        self.offsets = list(zip(flat[0::2], flat[1::2]))
        self.world = p("world_name", "maze").value
        sdf_path = p("world_sdf", "").value or os.path.join(
            get_package_share_directory("ardupilot_gz_gazebo"), "worlds", "maze.sdf")
        seed = p("seed", -1).value
        self.seed = seed if seed >= 0 else int(time.time()) % 100000
        self.static_count = p("static_obstacles", 2).value
        self.dynamic_left = p("dynamic_obstacles", 1).value
        self.dynamic_leg = p("dynamic_on_leg", 1).value
        self.trigger_m = p("dynamic_trigger_m", 2.0).value
        # Перешкоди перевіряються з більшим відступом, ніж планує дрон: стіни на карті SLAM
        # товстіші за справжні, і прохід, вільний на «ідеальній» карті, там може закритися.
        self.check_margin = p("safety_margin", 0.5).value + p("obstacle_check_extra_m", 0.3).value
        self.max_goal_shift = p("max_goal_shift", 1.0).value

        with open(sdf_path, encoding="utf-8") as f:
            self.walls = load_walls(f.read())
        self.placed = []
        self.targets = None
        self.position = None
        self.leg = 0
        self.leg_start = None
        self.static_done = False

        self.create_subscription(PoseStamped, "/ap/v1/pose/filtered", self.on_pose, POSE_QOS)
        self.create_subscription(Int32, "/mission/leg", self.on_leg, LATCHED_QOS)
        self.ready_pub = self.create_publisher(Bool, "/obstacles/ready", LATCHED_QOS)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(f"Obstacle seed = {self.seed} (repeat a run with seed:={self.seed}), "
                               f"{len(self.walls)} walls loaded from {sdf_path}")

    def on_pose(self, msg):
        self.position = (msg.pose.position.x, msg.pose.position.y)

    def on_leg(self, msg):
        self.leg = msg.data
        self.leg_start = self.position

    def on_timer(self):
        if not self.static_done:
            if self.position is not None and self.world_ready():
                self.spawn_static()
            return
        if (self.dynamic_left > 0 and self.leg >= self.dynamic_leg and self.leg_start is not None
                and math.dist(self.position, self.leg_start) >= self.trigger_m):
            self.spawn_dynamic()

    def world_ready(self):
        try:
            out = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=10, check=False)
        except (OSError, subprocess.TimeoutExpired):
            return False
        return f"/world/{self.world}/create" in out.stdout

    def spawn_static(self):
        self.targets = targets_from_offsets(self.position, self.offsets)
        started = time.monotonic()
        obstacles = place_static(self.walls, self.position, self.targets, self.static_count,
                                 self.seed, self.check_margin, max_goal_shift=self.max_goal_shift)
        if len(obstacles) < self.static_count:
            self.get_logger().warn(f"Placed only {len(obstacles)} of {self.static_count} static obstacles")
        for o in obstacles:
            self.spawn(o, f"static_obstacle_{len(self.placed)}")
        self.get_logger().info(f"Static obstacles ready in {time.monotonic() - started:.1f} s")
        self.static_done = True
        self.ready_pub.publish(Bool(data=True))

    def spawn_dynamic(self):
        self.dynamic_left -= 1
        target = self.targets[self.leg - 1]
        o = place_dynamic(self.walls, self.placed, self.position, target, self.targets,
                          self.seed + 1000 + self.leg, self.check_margin,
                          max_goal_shift=self.max_goal_shift)
        if o is None:
            self.get_logger().warn(f"No place for a dynamic obstacle on leg {self.leg}, trying the next leg")
            self.dynamic_left += 1
            self.dynamic_leg = self.leg + 1
            return
        self.spawn(o, f"dynamic_obstacle_{len(self.placed)}")

    def spawn(self, obstacle, name):
        request = 'sdf: "' + to_sdf(obstacle, name).replace('"', '\\"') + '"'
        cmd = ["gz", "service", "-s", f"/world/{self.world}/create",
               "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
               "--timeout", "5000", "--req", request]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=10, check=False)
            ok = "data: true" in out.stdout
        except (OSError, subprocess.TimeoutExpired) as error:
            ok, out = False, error
        if not ok:
            self.get_logger().error(f"Failed to spawn {name}: {out}")
            return
        self.placed.append(obstacle)
        self.get_logger().info(f"Spawned {name} at ({obstacle.x:.2f}, {obstacle.y:.2f}), "
                               f"size {obstacle.size_x:.2f} x {obstacle.size_y:.2f} m")


def main():
    rclpy.init()
    node = ObstacleSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
