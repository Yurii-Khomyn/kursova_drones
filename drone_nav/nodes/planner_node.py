"""Вузол планування: карта SLAM + поточна ціль -> шлях (nav_msgs/Path)."""
import json

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from drone_nav.core.grid_map import GridMap, UNKNOWN
from drone_nav.core.live_scan import LiveScanLayer
from drone_nav.core.obstacles import subpath
from drone_nav.core.planning import plan_leg
from drone_nav.core.safety import path_blocked
from drone_nav.nodes.map_pose import MapPose

POSE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        p = self.declare_parameter
        self.algorithm = p("algorithm", "dijkstra").value
        self.margin = p("safety_margin", 0.5).value
        self.smoothing = p("smoothing", "until_stable").value
        self.max_goal_shift = p("max_goal_shift", 1.0).value
        self.unknown_blocked = p("unknown_blocked", False).value
        self.bounds = list(p("plan_bounds", [-11.0, -11.0, 11.0, 11.0]).value)
        self.resolution = p("plan_resolution", 0.1).value
        self.lookahead = p("replan_lookahead_m", 4.0).value
        self.allow_partial = p("allow_partial_path", True).value
        self.map_pose = MapPose(self, p("map_frame", "map").value, p("base_frame", "base_link").value)

        self.slam_map = None
        self.map_changed = False
        self.position = None
        self.goal_msg = None
        self.path_points = None
        self.goal_planned = False

        self.create_subscription(OccupancyGrid, "/map", self.on_map, 1)
        self.create_subscription(PoseStamped, "/ap/v1/pose/filtered", self.on_pose, POSE_QOS)
        self.create_subscription(PoseArray, "/mission/goal", self.on_goal, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, POSE_QOS)
        self.live = LiveScanLayer(self.empty_grid(), confirm=p("live_scan_confirm", 3).value)
        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.stats_pub = self.create_publisher(String, "/planner/stats", 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/planning_map", 1)
        self.create_timer(p("replan_period_s", 1.0).value, self.on_timer)
        self.get_logger().info(f"Planner ready: {self.algorithm}, margin {self.margin} m")

    def on_map(self, msg):
        info = msg.info
        self.slam_map = GridMap.from_flat(info.width, info.height, info.resolution,
                                          info.origin.position.x, info.origin.position.y, msg.data)
        self.map_changed = True

    def on_scan(self, msg):
        """Живий скан поверх карти SLAM: розчищає хибні стіни, додає нові перешкоди одразу."""
        pose = self.map_pose.pose2d()
        if pose is None:
            return
        self.live.update(*pose, msg.ranges, msg.angle_min, msg.angle_increment, msg.range_max)
        self.map_changed = True

    def on_pose(self, msg):
        self.position = self.map_pose.position((msg.pose.position.x, msg.pose.position.y))

    def on_goal(self, msg):
        if not msg.poses:  # порожня ціль = місію завершено, планувати більше нічого
            self.goal_msg = None
            self.path_points = None
            return
        old = self.goal_msg
        if old is None or old.poses[0].position != msg.poses[0].position:
            self.goal_planned = False  # нова ціль; повторний запит тієї ж цілі = перебудова
        self.goal_msg = msg
        self.path_points = None
        self.plan()

    def on_timer(self):
        if self.goal_msg is None:
            return
        if self.path_points is None:
            self.plan()  # попередня спроба не вдалася (ще немає карти або шляху)
        elif self.map_changed:
            self.map_changed = False
            grid = self.planning_grid()
            ahead = subpath(self.remaining_path(), 0.0, self.lookahead)
            if grid is not None and len(ahead) > 1 and path_blocked(grid.inflated(self.margin * 0.9), ahead):
                self.get_logger().warn("Path blocked on updated map, replanning")
                self.plan()

    def planning_grid(self):
        if self.slam_map is None:
            return None
        grid = self.empty_grid()
        grid.data[:] = UNKNOWN
        grid.overlay(self.slam_map)
        self.live.apply(grid)
        return grid

    def publish_grid(self, grid):
        """Карта, на якій реально планується шлях (SLAM + живий скан) - для RViz і save_map."""
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(grid.resolution)
        msg.info.width, msg.info.height = grid.width, grid.height
        msg.info.origin.position.x, msg.info.origin.position.y = float(grid.origin_x), float(grid.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.data.astype(np.int8).ravel().tolist()
        self.grid_pub.publish(msg)

    def empty_grid(self):
        x0, y0, x1, y1 = self.bounds
        return GridMap.empty(int((x1 - x0) / self.resolution), int((y1 - y0) / self.resolution),
                             self.resolution, x0, y0)

    def remaining_path(self):
        pts = self.path_points
        nearest = int(np.argmin([np.hypot(x - self.position[0], y - self.position[1]) for x, y in pts]))
        return [self.position] + pts[nearest + 1:]

    def plan(self):
        grid = self.planning_grid()
        if grid is None or self.position is None or self.goal_msg is None:
            return
        self.publish_grid(grid)
        goal = self.goal_msg.poses[0].position
        nxt = self.goal_msg.poses[1].position if len(self.goal_msg.poses) > 1 else None
        leg = plan_leg(grid, self.position, (goal.x, goal.y), margin=self.margin,
                       smoothing=self.smoothing, max_goal_shift=self.max_goal_shift,
                       next_xy=(nxt.x, nxt.y) if nxt else None,
                       unknown_blocked=self.unknown_blocked, algorithm=self.algorithm,
                       allow_partial=self.allow_partial)
        self.path_points = leg.points if leg.found else None
        self.publish(leg, is_replan=self.goal_planned)
        self.goal_planned = self.goal_planned or leg.found

    def publish(self, leg, is_replan):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.goal_msg.header.stamp  # ідентифікатор запиту цілі
        for x, y in leg.points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)
        stats = {
            "replan": is_replan, "found": leg.found, "reason": leg.reason,
            "length": round(leg.length, 3), "planning_ms": round(leg.planning_ms, 1),
            "expanded": leg.expanded, "straight": leg.straight_moves,
            "diagonal": leg.diagonal_moves, "turns": leg.turns,
            "goal": leg.goal, "goal_shift": leg.goal_shift, "partial": leg.partial,
        }
        self.stats_pub.publish(String(data=json.dumps(stats)))
        if not leg.found:
            self.get_logger().warn(f"No path: {leg.reason}", throttle_duration_sec=5.0)
            return
        if leg.partial:
            self.get_logger().warn(f"No path to the waypoint on the current map yet, flying to the "
                                   f"closest reachable point ({leg.goal[0]:.2f}, {leg.goal[1]:.2f})")
        elif leg.goal_shift > 0:
            self.get_logger().warn(f"Waypoint is unreachable (wall or safety zone), shifted by "
                                   f"{leg.goal_shift:.2f} m to ({leg.goal[0]:.2f}, {leg.goal[1]:.2f})")
        self.get_logger().info(f"{'Replanned' if is_replan else 'Planned'}: {leg.length:.2f} m, "
                               f"{leg.planning_ms:.0f} ms, expanded {leg.expanded}, turns {leg.turns}")


def main():
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
