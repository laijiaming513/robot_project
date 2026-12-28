"""Read C30D diagnostics and send stop requests through ROS 2."""

import asyncio
from collections import deque
import json
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from scan_guard import SCAN_MAX_AGE_S, ScanBlocked, ScanGuard

MAX_STATUS_AGE_S = 0.5
STOP_TIMEOUT_S = 2.0


class DiagnosticScanGuard(ScanGuard):
    """Observe the existing checks without changing their result or retrying TF."""

    def __init__(self, node):
        self.history = deque(maxlen=6)
        self.in_callback = False
        self.stamp_ok = None
        super().__init__(node)

    def fresh_stamp(self, stamp):
        valid = super().fresh_stamp(stamp)
        if self.in_callback:
            self.stamp_ok = valid
        return valid

    def update_scan(self, scan):
        start = time.monotonic()
        stamp = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
        age_ms = (self.node.get_clock().now().nanoseconds - stamp) / 1e6
        previous = self.history[-1] if self.history else None
        self.in_callback = True
        self.stamp_ok = None
        try:
            super().update_scan(scan)
        finally:
            self.in_callback = False

        # Only a successful transform and projection replace the stored stamp.
        if scan.header.frame_id != "laser_link":
            stage = "wrong_frame"
        elif not stamp:
            stage = "zero_stamp"
        elif not self.stamp_ok:
            stage = "future_stamp" if age_ms < 0 else "stale_at_callback"
        elif self.scan_stamp is None or self.scan_stamp.nanoseconds != stamp or self.received_at < start:
            stage = "tf_lookup_failed"
        else:
            stage = "ok" if self.points else "empty_points"
        self.history.append({
            "start": start, "stamp_ns": stamp, "frame": scan.header.frame_id, "stage": stage,
            "input": len(scan.ranges), "valid": len(self.points),
            "age_ms": round(age_ms, 1),
            "callback_gap_ms": round(1000 * (start - previous["start"]), 1) if previous else None,
            "stamp_gap_ms": round((stamp - previous["stamp_ns"]) / 1e6, 1) if previous else None,
            "processing_ms": round(1000 * (time.monotonic() - start), 1),
        })

    def limit(self, command, measured=(0.0, 0.0, 0.0)):
        try:
            return super().limit(command, measured)
        except ScanBlocked as exc:
            self.record_block(exc)
            raise

    def check(self, *velocities):
        try:
            return super().check(*velocities)
        except ScanBlocked as exc:
            self.record_block(exc)
            raise

    def record_block(self, exc):
        # limit() also calls check(). Log the first failure only.
        if getattr(exc, "_diag_queued", False):
            return
        exc._diag_queued = True
        now = time.monotonic()
        stamp = self.node.get_clock().now().nanoseconds
        details = (now, stamp, tuple(self.history), self.scan_stamp, self.received_at,
                   exc.side, str(exc))
        # Keep log formatting and I/O out of the stop path.
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            self.log_block(*details)
        else:
            loop.call_later(0.1, self.log_block, *details)

    def log_block(self, now, stamp, history, scan_stamp, received, side, reason):
        age = (stamp - scan_stamp.nanoseconds) / 1e6 if scan_stamp is not None else None
        since = (now - received) * 1000 if received is not None else None
        stage = history[-1]["stage"] if history else "no_scan"
        if side:
            stage = "obstacle"
        elif stage == "ok":
            if age is None or received is None:
                stage = "missing_scan"
            elif age < 0:
                stage = "future_at_check"
            elif age > SCAN_MAX_AGE_S * 1000:
                stage = "stale_at_check"
            else:
                stage = "callback_timeout"
        event = {
            "reason": reason, "stage": stage, "trigger_ns": stamp,
            "last_processed_age_ms": age, "last_processed_gap_ms": since,
            "latest_callback_ms_ago": round(1000 * (now - history[-1]["start"]), 1) if history else None,
            "history": [{k: v for k, v in row.items() if k != "start"} for row in history],
        }
        self.node.get_logger().warning("C1_DIAG " + json.dumps(event, ensure_ascii=False))


class RobotGateway(Node):
    def __init__(self, name="robot_status_gateway", *, monitor_scan=True):
        super().__init__(name)
        self.fields = {}
        self.sample_time = None
        self.pose = None
        self.pose_at = None
        self.yaw = None
        self.odom_stamp = None
        self.velocity = (0.0, 0.0, 0.0)
        self.scan_guard = DiagnosticScanGuard(self) if monitor_scan else None
        self.create_subscription(DiagnosticArray, "/c30d_base/status", self.update_status, 1)

        self.create_subscription(Odometry, "/odometry/filtered", self.update_odom, 1)
        self.stop_client = self.create_client(Trigger, "/c30d_base/stop")
        self.enable_client = self.create_client(SetBool, "/c30d_base/enable")
        self.map_session = None
        self.nav_command = None
        self.nav_command_since_ns = None
        self.navigation_hold_until = 0.0
        if monitor_scan:
            self.declare_parameter("nav_speed_limit_mps", 0.25)
            self.navigate_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
            self.plan_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
            self.retiring_navigation = None
            self.nav_timing = deque(maxlen=16)
            self.nav_subscription = self.create_subscription(
                Twist, "/k1_navigation/cmd_vel", self.update_nav_command, 1
            )
            self.install_nav_timing()
            self.create_subscription(
                String, "/k1_map_session", self.update_map_session,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

    def update_map_session(self, message):
        try:
            data = json.loads(message.data)
        except ValueError:
            self.map_session = None
            return
        self.map_session = (time.monotonic(), data) if isinstance(data, dict) else None

    def navigation_generation(self):
        if self.map_session is None:
            return None
        received, session = self.map_session
        now = time.monotonic()
        if (now < self.navigation_hold_until or now - received > 0.65
                or session.get("mode") != "navigation" or session.get("phase") != "tracking"
                or session.get("busy") or not isinstance(session.get("map"), dict)):
            return None
        return session.get("generation")

    def install_nav_timing(self):
        # This Humble executor drops rmw_message_info before invoking callbacks.
        # Preserve it for the existing Nav2 subscription only, with the same take and QoS.
        executor = rclpy.get_global_executor()
        self.nav_executor = executor
        self.original_take_subscription = executor._take_subscription
        self.original_execute_subscription = executor._execute_subscription

        def take(subscription):
            if subscription is not self.nav_subscription:
                return self.original_take_subscription(subscription)
            with subscription.handle:
                return subscription.handle.take_message(subscription.msg_type, subscription.raw)

        async def execute(subscription, data):
            if subscription is not self.nav_subscription:
                await self.original_execute_subscription(subscription, data)
            elif data is not None:
                message, info = data
                self.update_nav_command(message, info)

        executor._take_subscription = take
        executor._execute_subscription = execute

    def destroy_node(self):
        if hasattr(self, "nav_executor"):
            self.nav_executor._take_subscription = self.original_take_subscription
            self.nav_executor._execute_subscription = self.original_execute_subscription
        super().destroy_node()

    def update_nav_command(self, msg, info=None):
        callback_at = time.monotonic()
        source = info.get("source_timestamp") if info is not None else None
        if (self.nav_command_since_ns is not None
                and (not source or source >= self.nav_command_since_ns)):
            self.nav_command = (callback_at, (msg.linear.x, msg.linear.y, msg.angular.z))
        if info is not None:
            self.nav_timing.append((
                info.get("source_timestamp"), info.get("received_timestamp"),
                time.time_ns(), callback_at,
            ))

    def log_nav_timing(self, stop_ns, stop_at, samples):
        records = []
        for source, received, callback, monotonic in samples:
            records.append({
                "publish_ns": source, "gateway_receive_ns": received,
                "callback_ns": callback,
                "dds_ms": round((received - source) / 1e6, 2) if source and received else None,
                "queued_ms": round((callback - received) / 1e6, 2) if received else None,
                "callback_before_stop_ms": round((stop_at - monotonic) * 1000, 2),
            })
        self.get_logger().info("NAV_VEL_TIMING " + json.dumps({
            "stop_request_ns": stop_ns, "samples": records,
        }, separators=(",", ":")))

    def update_odom(self, message):
        if message.header.frame_id != "odom" or message.child_frame_id != "base_link":
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if not -0.12 <= age <= MAX_STATUS_AGE_S:
            return
        if self.odom_stamp is not None and stamp <= self.odom_stamp:
            return
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not all(math.isfinite(value) for value in (pose.position.x, pose.position.y, yaw)):
            return
        unwrapped = yaw if self.pose is None else self.pose[2] + math.remainder(yaw - self.yaw, math.tau)
        self.pose = (pose.position.x, pose.position.y, unwrapped)
        self.pose_at = time.monotonic()
        self.yaw = yaw
        self.odom_stamp = stamp
        twist = message.twist.twist
        self.velocity = (twist.linear.x, twist.linear.y, twist.angular.z)

    def motion_ready(self, *, armed):
        if (self.pose_at is None or time.monotonic() - self.pose_at >= MAX_STATUS_AGE_S
                or not all(math.isfinite(value) for value in self.velocity)):
            return False
        enabled = self.query("enabled")
        if not enabled or not enabled["pd3"] or enabled["motion"] != armed:
            return False
        if (self.fields.get("wheel_feedback_valid") != "True"
                or self.fields.get("local_control") != "False"
                or self.fields.get("estop") == "active"):
            return False
        if armed:
            return self.fields.get("host_armed") == "True" and self.fields.get("locked") == "False"
        return self.query("stopped") is True and self.fields.get("host_armed") == "False"

    async def enable_motion(self, enabled):
        if not self.enable_client.service_is_ready():
            return False
        pending = self.enable_client.call_async(SetBool.Request(data=enabled))
        try:
            async with asyncio.timeout(0.8):
                while not pending.done():
                    await asyncio.sleep(0.02)
                return pending.result().success
        except TimeoutError:
            return False
        finally:
            if not pending.done():
                self.enable_client.remove_pending_request(pending)
                pending.cancel()

    async def release_motion(self):
        if not await self.enable_motion(False):
            return False
        accepted_at = time.monotonic()
        try:
            async with asyncio.timeout(0.8):
                while True:
                    if (self.sample_time is not None and self.sample_time > accepted_at
                            and self.query("stopped") is True
                            and self.fields.get("motion_enabled") == "False"
                            and self.fields.get("host_armed") == "False"):
                        return True
                    await asyncio.sleep(0.02)
        except TimeoutError:
            return False

    def update_status(self, message):
        self.fields = {}
        self.sample_time = None
        for diagnostic in message.status:
            if diagnostic.hardware_id != "C30D":
                continue
            if diagnostic.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN):
                fields = {item.key: item.value for item in diagnostic.values}
                try:
                    self.sample_time = float(fields["status_sample_monotonic_s"])
                except (KeyError, ValueError):
                    return
                self.fields = fields
            return

    def query(self, item):
        if self.sample_time is None or not 0 <= time.monotonic() - self.sample_time < MAX_STATUS_AGE_S:
            return None
        if item == "voltage":
            try:
                voltage = float(self.fields["voltage"])
            except (KeyError, ValueError):
                return None
            return voltage if math.isfinite(voltage) and voltage >= 0 else None
        if item == "enabled":
            physical = self.fields.get("pd3_enable")
            motion = self.fields.get("motion_enabled")
            if physical in ("True", "False") and motion in ("True", "False"):
                return {"pd3": physical == "True", "motion": motion == "True"}
        if item == "stopped" and self.fields.get("wheel_feedback_valid") == "True":
            stopped = self.fields.get("stopped_confirmed")
            if stopped in ("True", "False"):
                return stopped == "True"
        return None

    async def stop_base(self):
        if not self.stop_client.service_is_ready():
            self.get_logger().warning("语音停车请求未下发：停车服务不可用")
            return "unavailable"

        self.get_logger().info("语音停车：调用 /c30d_base/stop")
        pending = self.stop_client.call_async(Trigger.Request())
        if self.nav_command is not None and self.nav_timing:
            asyncio.get_running_loop().call_later(
                0.1, self.log_nav_timing, time.time_ns(), time.monotonic(), tuple(self.nav_timing)
            )
        try:
            async with asyncio.timeout(STOP_TIMEOUT_S):
                while not pending.done():
                    await asyncio.sleep(0.02)
                response = pending.result()
                if not response.success:
                    self.get_logger().warning(f"语音停车：发送失败（{response.message}）")
                    return "send_failed"
                accepted_at = time.monotonic()
                self.get_logger().info("语音停车：指令已下发，等待新状态确认停稳")
                while True:
                    if (self.sample_time is not None and self.sample_time > accepted_at
                            and self.query("stopped") is True):
                        elapsed = time.monotonic() - accepted_at
                        self.get_logger().info(f"语音停车：底盘已确认停稳（下发回执后 {elapsed:.2f} 秒）")
                        return "stopped"
                    await asyncio.sleep(0.02)
        except TimeoutError:
            self.get_logger().warning("语音停车：2 秒内未确认底盘停稳")
            return "unconfirmed"
        finally:
            if not pending.done():
                self.stop_client.remove_pending_request(pending)
                pending.cancel()
