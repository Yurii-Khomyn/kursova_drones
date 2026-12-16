"""Вузол місії: зліт, проходження контрольних точок за шляхом планувальника, безпека, посадка."""
import json
import math
import os
import time
from enum import Enum, auto

import rclpy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

from drone_nav.core.follower import PathFollower
from drone_nav.core.frames import normalize_angle
from drone_nav.core.metrics import MetricsCollector, append_csv
from drone_nav.core.mission import reach_error, targets_from_offsets
from drone_nav.core.safety import min_range, min_range_in_sector, yaw_from_quaternion
from drone_nav.core.slam_guard import LagGuard, SlamGuard
from drone_nav.nodes.map_pose import MapPose

GUIDED_MODE = 4
LAND_MODE = 9
SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class State(Enum):
    WAIT_SYSTEM = auto()
    PREARM = auto()
    GUIDED = auto()
    ARM = auto()
    TAKEOFF = auto()
    CLIMB = auto()
    NAVIGATE = auto()
    HOLD = auto()
    LAND = auto()
    WAIT_LANDED = auto()
    DONE = auto()
    FAILED = auto()


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        p = self.declare_parameter
        flat = list(p("route_offsets", [4.6, 0.5, 6.4, -1.4, 8.2, -0.4, 7.0, 0.8, 4.6, 1.4]).value)
        self.offsets = list(zip(flat[0::2], flat[1::2]))
        self.altitude = p("takeoff_altitude", 2.0).value
        self.tolerance = p("point_tolerance", 0.2).value
        self.mission_timeout = p("mission_timeout_s", 420.0).value
        self.leg_timeout = p("leg_timeout_s", 150.0).value
        self.data_timeout = p("data_timeout_s", 2.0).value
        self.replan_timeout = p("replan_timeout_s", 15.0).value
        self.prearm_timeout = p("prearm_timeout_s", 120.0).value
        self.max_goal_shift = p("max_goal_shift", 1.0).value
        self.map_pose = MapPose(self, p("map_frame", "map").value, p("base_frame", "base_link").value)
        self.last_offset_log = 0.0
        self.slam_guard = SlamGuard(p("slam_max_jump_m", 0.7).value, p("slam_max_jump_deg", 25.0).value)
        self.slam_lost_since = None
        self.lag_guard = LagGuard(p("slam_max_lag_s", 3.0).value, p("slam_lag_abort_s", 15.0).value)
        self.pose_stamp_s = None
        self.critical_distance = p("critical_distance", 0.35).value
        self.stop_sector = math.radians(p("stop_sector_deg", 30.0).value)
        self.results_csv = os.path.expanduser(p("results_csv", "~/kursova_results/results.csv").value)
        self.require_obstacles = p("require_obstacles_ready", True).value
        max_speed = p("max_speed", 0.8).value
        self.follower = PathFollower(max_speed, p("slowdown_gain", 1.0).value)
        self.metrics = MetricsCollector(max_speed)

        self.state = State.WAIT_SYSTEM
        self.busy = False
        self.status = None
        self.pose = None
        self.pose_time = 0.0
        self.scan = None
        self.scan_time = 0.0
        self.obstacles_ready = not self.require_obstacles
        self.targets = []
        self.leg = 0
        self.goal_stamp = None
        self.path_goal = None
        self.wait_started = 0.0
        self.leg_started = 0.0
        self.mission_started = None
        self.last_goal_resend = 0.0
        self.prearm_started = None
        self.last_request = None
        self.next_prearm = 0.0

        self.create_subscription(Status, "/ap/v1/status", self.on_status, 10)
        self.create_subscription(PoseStamped, "/ap/v1/pose/filtered", self.on_pose, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(Path, "/planned_path", self.on_path, 10)
        self.create_subscription(String, "/planner/stats", self.on_stats, 10)
        self.create_subscription(Bool, "/obstacles/ready", self.on_obstacles_ready, LATCHED_QOS)
        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.goal_pub = self.create_publisher(PoseArray, "/mission/goal", 10)
        self.leg_pub = self.create_publisher(Int32, "/mission/leg", LATCHED_QOS)
        self.prearm = self.create_client(Trigger, "/ap/v1/prearm_check")
        self.mode = self.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self.arm = self.create_client(ArmMotors, "/ap/v1/arm_motors")
        self.takeoff = self.create_client(Takeoff, "/ap/v1/experimental/takeoff")
        self.create_timer(1.0 / p("command_rate_hz", 10.0).value, self.tick)
        self.handlers = {
            State.WAIT_SYSTEM: self.wait_system, State.PREARM: self.do_prearm,
            State.GUIDED: self.do_guided, State.ARM: self.do_arm, State.TAKEOFF: self.do_takeoff,
            State.CLIMB: self.climb, State.NAVIGATE: self.navigate, State.HOLD: self.hold,
            State.LAND: self.do_land, State.WAIT_LANDED: self.wait_landed,
        }

    # ---------- вхідні дані ----------
    def on_status(self, msg):
        self.status = msg

    def on_pose(self, msg):
        self.pose = msg.pose
        self.pose_time = time.monotonic()
        self.pose_stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.mission_started is not None and self.state not in (State.DONE, State.FAILED):
            self.metrics.add_position((msg.pose.position.x, msg.pose.position.y))  # фізична відстань
        self.log_map_offset()

    def log_map_offset(self):
        """Раз на 10 с: наскільки карта SLAM розійшлася з позицією ArduPilot (для звіту)."""
        now = time.monotonic()
        map_xy = self.map_pose.xy()
        if map_xy is None or now - self.last_offset_log < 10.0:
            return
        self.last_offset_log = now
        ekf_xy = (self.pose.position.x, self.pose.position.y)
        offset = MapPose.offset(map_xy, ekf_xy)
        yaw_offset = math.degrees(normalize_angle(self.autopilot_yaw - self.map_yaw))
        if offset > 0.15 or abs(yaw_offset) > 3.0:
            self.get_logger().info(f"SLAM map vs ArduPilot offset: {offset:.2f} m, {yaw_offset:.1f} deg "
                                   f"(navigating in map frame)")

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()
        if self.state in (State.NAVIGATE, State.HOLD):
            self.metrics.add_lidar_min(min_range(msg.ranges, msg.range_min, msg.range_max))

    def on_obstacles_ready(self, msg):
        self.obstacles_ready = msg.data

    def on_path(self, msg):
        if self.goal_stamp is None or msg.header.stamp != self.goal_stamp:
            return  # шлях до старої цілі
        points = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if not points:
            self.follower.set_path([])
            return
        self.follower.set_path(points)
        self.path_goal = points[-1]
        if self.state == State.HOLD:
            self.get_logger().info("New path received, continuing mission")
            self.state = State.NAVIGATE

    def on_stats(self, msg):
        s = json.loads(msg.data)
        if s["found"]:
            self.metrics.add_plan(s["length"], s["planning_ms"], s["expanded"], s["straight"],
                                  s["diagonal"], s["turns"], s["replan"])

    # ---------- допоміжне ----------
    @property
    def position(self):
        return self.map_pose.position((self.pose.position.x, self.pose.position.y))

    def send_velocity(self, vx, vy):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x, msg.twist.linear.y = float(vx), float(vy)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.send_velocity(0.0, 0.0)

    @property
    def autopilot_yaw(self):
        q = self.pose.orientation
        return yaw_from_quaternion(q.x, q.y, q.z, q.w)

    @property
    def map_yaw(self):
        pose = self.map_pose.pose2d()
        return self.autopilot_yaw if pose is None else pose[2]



    def call(self, client, request, on_done, what):
        self.busy = True

        def done(future):
            self.busy = False
            try:
                response = future.result()
            except Exception as error:  # noqa: BLE001 - будь-яка відмова сервісу = аварійне завершення
                self.abort(f"{what} failed: {error}")
                return
            on_done(response)

        client.call_async(request).add_done_callback(done)
        if what != self.last_request:  # повторні перевірки готовності не засмічують журнал
            self.get_logger().info(f"Requesting {what}")
            self.last_request = what

    def abort(self, reason):
        self.get_logger().error(f"ABORT: {reason}")
        self.stop()
        self.goal_pub.publish(PoseArray())  # планувальнику: більше не шукати шлях
        flying = self.status is not None and self.status.flying
        self.state = State.LAND if flying else State.FAILED
        if not flying:
            self.finish(success=False)

    def send_goal(self):
        target = self.targets[self.leg]
        nxt = self.targets[self.leg + 1] if self.leg + 1 < len(self.targets) else None
        msg = PoseArray()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in [target] + ([nxt] if nxt else []):
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.goal_stamp = msg.header.stamp
        self.last_goal_resend = time.monotonic()
        self.goal_pub.publish(msg)

    def start_leg(self):
        self.follower.set_path([])
        self.path_goal = None
        self.leg_started = self.wait_started = time.monotonic()
        self.leg_pub.publish(Int32(data=self.leg + 1))
        x, y = self.targets[self.leg]
        self.get_logger().info(f"Leg {self.leg + 1}/{len(self.targets)}: target ({x:.2f}, {y:.2f})")
        self.send_goal()

    def finish(self, success):
        self.goal_pub.publish(PoseArray())  # планувальнику: місія завершена
        if self.mission_started is None:
            return
        row = self.metrics.finish(time.monotonic() - self.mission_started, success)
        self.mission_started = None
        os.makedirs(os.path.dirname(self.results_csv), exist_ok=True)
        append_csv(self.results_csv, row)
        self.get_logger().info(f"Mission result: {row}")
        self.get_logger().info(f"Saved to {self.results_csv}")

    def data_stale(self):
        now = time.monotonic()
        if now - self.pose_time > self.data_timeout:
            return "pose (/ap/v1/pose/filtered)"
        if now - self.scan_time > self.data_timeout:
            return "LiDAR (/scan)"
        return None

    # ---------- стани ----------
    def tick(self):
        if not self.busy and self.state in self.handlers:
            self.handlers[self.state]()

    def wait_system(self):
        clients = (self.prearm, self.mode, self.arm, self.takeoff)
        if self.status is None or self.pose is None or self.scan is None:
            return
        if not all(c.service_is_ready() for c in clients) or not self.obstacles_ready:
            return
        start = self.position
        self.targets = targets_from_offsets(start, self.offsets)
        self.get_logger().info(f"System ready. Start ({start[0]:.2f}, {start[1]:.2f}), targets: "
                               + ", ".join(f"({x:.2f}, {y:.2f})" for x, y in self.targets))
        self.state = State.PREARM

    def do_prearm(self):
        """ArduPilot стає готовим не одразу (EKF, GPS): перевірку повторюємо до prearm_timeout_s."""
        now = time.monotonic()
        if self.prearm_started is None:
            self.prearm_started = now
        if now < self.next_prearm:
            return

        def done(r):
            if r.success:
                self.get_logger().info("Pre-arm check passed")
                self.state = State.GUIDED
            elif time.monotonic() - self.prearm_started > self.prearm_timeout:
                self.abort(f"Vehicle is not armable after {self.prearm_timeout:.0f} s: {r.message}")
            else:
                self.next_prearm = time.monotonic() + 2.0
                self.get_logger().info(f"Vehicle not ready yet ({r.message}), retrying in 2 s",
                                       throttle_duration_sec=10.0)
        self.call(self.prearm, Trigger.Request(), done, "pre-arm check")

    def do_guided(self):
        def done(r):
            if not r.status or r.curr_mode != GUIDED_MODE:
                self.abort(f"GUIDED mode rejected, current mode {r.curr_mode}")
                return
            self.state = State.ARM
        self.call(self.mode, ModeSwitch.Request(mode=GUIDED_MODE), done, "GUIDED mode")

    def do_arm(self):
        def done(r):
            if not r.result:
                self.abort("Arming rejected")
                return
            self.state = State.TAKEOFF
        self.call(self.arm, ArmMotors.Request(arm=True), done, "arming")

    def do_takeoff(self):
        def done(r):
            if not r.status:
                self.abort("Takeoff rejected")
                return
            self.mission_started = self.wait_started = time.monotonic()
            self.state = State.CLIMB
        self.call(self.takeoff, Takeoff.Request(alt=float(self.altitude)), done, "takeoff")

    def climb(self):
        if time.monotonic() - self.wait_started > 30.0:
            self.abort("Takeoff timeout")
        elif self.pose.position.z >= self.altitude - 0.15:
            self.get_logger().info(f"Altitude {self.pose.position.z:.2f} m reached")
            self.leg = 0
            self.start_leg()
            self.state = State.NAVIGATE

    def safety_check(self):
        """Спільні для NAVIGATE і HOLD перевірки; True, якщо місію перервано."""
        stale = self.data_stale()
        now = time.monotonic()
        if stale:
            self.abort(f"No data from {stale} for {self.data_timeout} s")
        elif self.status is not None and not self.status.armed:
            self.state = State.FAILED
            self.get_logger().error("ABORT: vehicle disarmed unexpectedly")
            self.finish(success=False)
        elif now - self.mission_started > self.mission_timeout:
            self.abort("Mission timeout")
        elif now - self.leg_started > self.leg_timeout:
            self.abort(f"Leg {self.leg + 1} timeout")
        else:
            return False
        return True

    def navigate(self):
        if self.safety_check():
            return
        if not self.follower.has_path:
            self.stop()
            if time.monotonic() - self.wait_started > self.replan_timeout:
                self.abort("No path to waypoint")
            return
        self.wait_started = time.monotonic()
        if reach_error(self.position, self.path_goal) <= self.tolerance:
            if self.path_is_partial():
                self.stop()
                self.get_logger().info("Intermediate point reached, requesting a path on the updated map")
                self.state = State.HOLD
                self.send_goal()
            else:
                self.waypoint_reached()
            return
        if self.obstacle_ahead():
            self.stop()
            self.get_logger().warn("Obstacle ahead (LiDAR), stopping and requesting a new path")
            self.state = State.HOLD
            self.send_goal()
            return
        if self.slam_lagging() or self.slam_orientation_lost():
            return
        self.send_velocity(*self.follower.command(self.position))

    def path_is_partial(self):
        """Шлях закінчується далі від цілі, ніж дозволений зсув: це проміжна точка, а не ціль."""
        target = self.targets[self.leg]
        return reach_error(self.path_goal, target) > self.max_goal_shift + 0.15

    def slam_lagging(self):
        """SLAM відстає від симуляції (перевантаження): позиція на карті застаріла, зависаємо."""
        tf_stamp = self.map_pose.stamp_s()
        if tf_stamp is None or self.pose_stamp_s is None:
            return False
        lag = self.pose_stamp_s - tf_stamp
        verdict = self.lag_guard.update(lag, time.monotonic())
        if verdict == LagGuard.OK:
            return False
        self.stop()
        if verdict == LagGuard.ABORT:
            self.abort(f"SLAM lags behind the simulation by {lag:.1f} s")
        else:
            self.get_logger().warn(f"SLAM lags behind the simulation by {lag:.1f} s, holding position",
                                   throttle_duration_sec=5.0)
        return True

    def slam_orientation_lost(self):
        """Карта SLAM різко стрибнула відносно ArduPilot (збій Cartographer): летіти за нею
        небезпечно. Зависаємо, поки карта не повернеться в норму; понад 8 с - аварійна посадка."""
        pose = self.map_pose.pose2d()
        if pose is None or self.slam_guard.consistent(
                pose[:2], pose[2], (self.pose.position.x, self.pose.position.y), self.autopilot_yaw):
            if self.slam_lost_since is not None:
                self.get_logger().info("SLAM map is consistent again, continuing")
            self.slam_lost_since = None
            return False
        self.stop()
        now = time.monotonic()
        if self.slam_lost_since is None:
            self.slam_lost_since = now
            self.get_logger().warn("SLAM map jumped relative to ArduPilot, holding position")
        elif now - self.slam_lost_since > 8.0:
            self.abort("SLAM map did not recover")
        return True

    def obstacle_ahead(self):
        heading = self.follower.heading(self.position)
        if heading is None:
            return False
        s = self.scan
        direction = heading - self.autopilot_yaw  # напрям руху в системі LiDAR (корпусу дрона)
        ahead = min_range_in_sector(s.ranges, s.angle_min, s.angle_increment, s.range_min,
                                    s.range_max, direction, self.stop_sector)
        return ahead < self.critical_distance

    def hold(self):
        if self.safety_check():
            return
        self.stop()
        now = time.monotonic()
        if now - self.wait_started > self.replan_timeout:
            self.abort("No new path after blocking")
        elif now - self.last_goal_resend > 2.0:
            self.send_goal()  # повторний запит: планувальник візьме найсвіжішу карту

    def waypoint_reached(self):
        self.stop()
        error = reach_error(self.position, self.path_goal)
        self.metrics.add_point_error(error)
        self.get_logger().info(f"Waypoint {self.leg + 1} reached, error {error:.3f} m")
        self.leg += 1
        if self.leg < len(self.targets):
            self.start_leg()
        else:
            self.get_logger().info("All waypoints reached, landing")
            self.state = State.LAND

    def do_land(self):
        def done(r):
            if not r.status or r.curr_mode != LAND_MODE:
                self.get_logger().error(f"LAND mode rejected, current mode {r.curr_mode}")
                self.state = State.FAILED
                self.finish(success=False)
                return
            self.wait_started = time.monotonic()
            self.state = State.WAIT_LANDED
        self.stop()
        self.call(self.mode, ModeSwitch.Request(mode=LAND_MODE), done, "LAND mode")

    def wait_landed(self):
        if self.status is not None and not self.status.flying:
            success = self.leg >= len(self.targets)
            self.get_logger().info("Landed" + (", mission completed" if success else " after abort"))
            self.state = State.DONE if success else State.FAILED
            self.finish(success)


def main():
    rclpy.init()
    node = MissionNode()
    try:
        while rclpy.ok() and node.state not in (State.DONE, State.FAILED):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
