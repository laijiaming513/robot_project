"""Forward bounded Nav2 velocities and recover from blocked routes."""

import asyncio
from contextlib import asynccontextmanager
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.time import Time
from tf2_ros import TransformException

from motion import MotionError, PERIOD_S, VELOCITY_TOPIC
from scan_guard import ScanBlocked

NAV_LINEAR_LIMIT = 0.30
NAV_ANGULAR_LIMIT = 0.55
CMD_MAX_AGE_S = 0.22
START_TIMEOUT_S = 5.0
GOAL_TIMEOUT_S = 90.0
REVERSE_DISTANCE_M = 0.20
REVERSE_SPEED_MPS = 0.06
REPLAN_INTERVAL_S = 1.0
FRONT_SIDES = {"front", "front_left", "front_right"}
TERMINAL = {GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED}


class RouteBlocked(MotionError):
    pass


class Nav2Motion:
    def __init__(self, gateway, pose):
        self.gateway = gateway
        self.pose = pose
        self.enable_requested = False
        self.cancel = asyncio.Event()
        self.generation = gateway.navigation_generation()
        self.blocked_command = None
        self.reverse_attempted = False
        self.attempt_heading = None
        self.planned_heading = None

    def check_goal(self):
        gateway = self.gateway
        if self.cancel.is_set():
            raise MotionError("导航已取消")
        if self.generation is None or gateway.navigation_generation() != self.generation:
            raise MotionError("地图或 AMCL 定位失效")

    def check(self, *, armed):
        self.check_goal()
        gateway = self.gateway
        if not gateway.motion_ready(armed=armed):
            raise MotionError("底盘控制权或反馈失效")
        if gateway.count_publishers(VELOCITY_TOPIC) != 1:
            raise MotionError("检测到另一个底盘速度发布者")

    def command(self, values):
        vx, vy, wz = values
        if not all(math.isfinite(value) for value in values):
            raise MotionError("Nav2 速度无效")
        cap = float(self.gateway.get_parameter("nav_speed_limit_mps").value)
        if not math.isfinite(cap) or cap <= 0:
            raise MotionError("导航限速参数无效")
        cap = min(cap, NAV_LINEAR_LIMIT)
        speed = math.hypot(vx, vy)
        if speed > cap:
            vx, vy = vx * cap / speed, vy * cap / speed
        wz = min(NAV_ANGULAR_LIMIT, max(-NAV_ANGULAR_LIMIT, wz))
        return self.guarded_command((vx, vy, wz))

    def guarded_command(self, values):
        mx, my, mw = self.gateway.velocity
        if math.hypot(mx, my) < 0.01:
            mx, my = 0.0, 0.0
        if abs(mw) < 0.03:
            mw = 0.0
        command = Twist()
        try:
            command.linear.x, command.linear.y, command.angular.z = self.gateway.scan_guard.limit(
                values, (mx, my, mw)
            )
        except ScanBlocked:
            self.blocked_command = values
            raise
        return command

    def check_idle(self):
        self.check_goal()
        gateway = self.gateway
        if (not gateway.motion_ready(armed=False) or gateway.count_publishers(VELOCITY_TOPIC)
                or gateway.fields.get("locked") != "False"
                or gateway.count_subscribers(VELOCITY_TOPIC) != 1):
            raise MotionError("定位或底盘未准备好，或手柄/语音已占用底盘")
        gateway.scan_guard.check()

    async def retire_controller(self):
        gateway = self.gateway
        pending = gateway.retiring_navigation
        if pending is None:
            return True
        deadline = time.monotonic() + START_TIMEOUT_S
        while not pending.done():
            if time.monotonic() >= deadline:
                return False
            await asyncio.sleep(PERIOD_S)
        if pending.cancelled() or pending.exception() is not None or not pending.result():
            return False
        gateway.retiring_navigation = None
        gateway.nav_command = None
        return True

    def cancel_goal(self, reply, result):
        gateway = self.gateway
        retired = asyncio.get_running_loop().create_future()
        gateway.retiring_navigation = retired

        def finished(future):
            terminal = (not future.cancelled() and future.exception() is None
                        and future.result().status in TERMINAL)
            retired.set_result(terminal)

        def accepted(future):
            if future.cancelled() or future.exception() is not None:
                retired.set_result(False)
                return
            handle = future.result()
            if not handle.accepted:
                retired.set_result(True)
                return
            pending = result if result is not None else handle.get_result_async()
            pending.add_done_callback(finished)
            if not pending.done():
                handle.cancel_goal_async()

        reply.add_done_callback(accepted)

    async def plan(self):
        gateway = self.gateway
        self.check_idle()
        if not gateway.plan_client.server_is_ready():
            raise MotionError("Nav2 规划器未就绪")
        request = ComputePathToPose.Goal(goal=self.pose, planner_id="GridBased")
        request.goal.header.stamp = gateway.get_clock().now().to_msg()
        reply = gateway.plan_client.send_goal_async(request)
        result = None
        try:
            async with asyncio.timeout(START_TIMEOUT_S):
                while not reply.done():
                    self.check_idle()
                    await asyncio.sleep(PERIOD_S)
                handle = reply.result()
                if not handle.accepted:
                    raise MotionError("Nav2 规划器拒绝请求")
                result = handle.get_result_async()
                while not result.done():
                    self.check_idle()
                    await asyncio.sleep(PERIOD_S)
                self.check_idle()
                response = result.result()
                if response.status == GoalStatus.STATUS_ABORTED:
                    return None
                if response.status != GoalStatus.STATUS_SUCCEEDED:
                    raise MotionError("Nav2 规划被异常中止")
                path = response.result.path
                return path if path.poses and path.header.frame_id == "map" else None
        except TimeoutError as exc:
            raise MotionError("Nav2 规划器回执超时") from exc
        finally:
            if result is None or not result.done():
                self.cancel_goal(reply, result)

    def route_clear(self, path):
        # Nav2 finds the route. The C1 guard independently checks its first direction.
        guard = self.gateway.scan_guard
        try:
            tf = guard.transforms.lookup_transform("base_link", "map", Time()).transform
        except TransformException as exc:
            raise MotionError("导航路径缺少 map 到 base_link 外参") from exc
        q = tf.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        heading = None
        for pose in path.poses:
            p = pose.pose.position
            x = tf.translation.x + c * p.x - s * p.y
            y = tf.translation.y + s * p.x + c * p.y
            if math.hypot(x, y) >= 0.10:
                heading = math.atan2(y, x)
                candidate = (0.05 * math.cos(heading), 0.05 * math.sin(heading), 0.0)
                break
        else:
            candidate = (0.0, 0.0, 0.1)
        try:
            guard.limit(candidate)
            if self.blocked_command is not None:
                try:
                    guard.limit(self.blocked_command)
                except ScanBlocked as exc:
                    if not exc.side:
                        raise
                    # Retry a still-blocked scan only if the route now leaves in
                    # a different direction from the previous navigation attempt.
                    if (heading is None or self.attempt_heading is None
                            or abs(math.remainder(heading - self.attempt_heading, math.tau)) < math.pi / 4):
                        return False
        except ScanBlocked as exc:
            if not exc.side:
                raise
            return False
        self.planned_heading = heading
        return True

    async def rear_ready(self):
        guard = self.gateway.scan_guard
        previous = None
        scans = 0
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            self.check_idle()
            if not guard.rear_clear(REVERSE_DISTANCE_M):
                return False
            if previous is None or guard.scan_stamp > previous:
                previous = guard.scan_stamp
                scans += 1
                if scans == 3:
                    return True
            await asyncio.sleep(PERIOD_S)
        return False

    def front_blocked(self):
        try:
            self.gateway.scan_guard.limit((0.055, 0.0, 0.0))
        except ScanBlocked as exc:
            if not exc.side:
                raise
            return exc.side in FRONT_SIDES
        return False

    @asynccontextmanager
    async def armed_publisher(self):
        self.check_idle()
        gateway = self.gateway
        publisher = gateway.create_publisher(Twist, VELOCITY_TOPIC, 1)
        try:
            async with asyncio.timeout(1.2):
                while publisher.get_subscription_count() != 1 or gateway.count_publishers(VELOCITY_TOPIC) != 1:
                    self.check_goal()
                    await asyncio.sleep(PERIOD_S)
                self.check(armed=False)
                self.enable_requested = True
                if not await gateway.enable_motion(True):
                    raise MotionError("底盘拒绝使能")
                while not gateway.motion_ready(armed=True):
                    self.check_goal()
                    await asyncio.sleep(PERIOD_S)
                self.check(armed=True)
                while gateway.fields.get("velocity_neutral_required") != "False":
                    self.check(armed=True)
                    publisher.publish(Twist())
                    await asyncio.sleep(PERIOD_S)
                publisher.publish(Twist())
            yield publisher
        except TimeoutError as exc:
            raise MotionError("底盘使能或速度连接超时") from exc
        finally:
            gateway.destroy_publisher(publisher)

    async def reverse(self):
        self.reverse_attempted = True
        gateway = self.gateway
        guard = gateway.scan_guard
        async with self.armed_publisher() as publisher:
            x0, y0, yaw0 = gateway.pose
            c, s = math.cos(yaw0), math.sin(yaw0)
            best = 0.0
            deadline = time.monotonic() + 8.0
            stalled = time.monotonic() + 2.0
            while True:
                self.check(armed=True)
                x, y, yaw = gateway.pose
                dx, dy = x - x0, y - y0
                distance = -(dx * c + dy * s)
                remaining = REVERSE_DISTANCE_M - distance
                if abs(yaw - yaw0) > 0.08 or abs(-dx * s + dy * c) > 0.03 or distance < -0.01:
                    raise MotionError("直退偏离预期方向")
                if not guard.rear_clear(max(0.0, remaining)):
                    raise RouteBlocked("后方通道已不满足直退条件")
                if remaining <= 0.008:
                    self.guarded_command((0.0, 0.0, 0.0))
                    return
                now = time.monotonic()
                if distance > best + 0.003:
                    best, stalled = distance, now + 2.0
                if now >= min(deadline, stalled):
                    raise MotionError("直退未按里程计推进")
                cap = float(gateway.get_parameter("nav_speed_limit_mps").value)
                if not math.isfinite(cap) or cap <= 0:
                    raise MotionError("导航限速参数无效")
                speed = min(cap, REVERSE_SPEED_MPS, max(0.03, math.sqrt(0.2 * remaining)))
                publisher.publish(self.guarded_command((-speed, 0.0, 0.0)))
                await asyncio.sleep(PERIOD_S)

    async def drive(self):
        gateway = self.gateway
        if not gateway.navigate_client.server_is_ready():
            raise MotionError("Nav2 动作服务器未就绪")
        goal_reply = result = None
        self.blocked_command = None
        self.attempt_heading = self.planned_heading
        try:
            async with self.armed_publisher() as publisher:
                request = NavigateToPose.Goal(pose=self.pose)
                request.pose.header.stamp = gateway.get_clock().now().to_msg()
                gateway.nav_command = None
                gateway.nav_command_since_ns = time.time_ns()
                goal_reply = gateway.navigate_client.send_goal_async(request)
                async with asyncio.timeout(START_TIMEOUT_S):
                    while not goal_reply.done():
                        self.check(armed=True)
                        gateway.scan_guard.check()
                        await asyncio.sleep(PERIOD_S)
                    handle = goal_reply.result()
                    if not handle.accepted:
                        raise MotionError("Nav2 拒绝目标")
                result = handle.get_result_async()
                started = time.monotonic()
                while not result.done():
                    self.check(armed=True)
                    now = time.monotonic()
                    if now - started > GOAL_TIMEOUT_S:
                        raise MotionError("导航执行超时")
                    velocity = gateway.nav_command
                    if velocity is None or now - velocity[0] > CMD_MAX_AGE_S:
                        gateway.scan_guard.check()
                        if velocity is not None or now - started > START_TIMEOUT_S:
                            raise MotionError("Nav2 速度流超时")
                    else:
                        publisher.publish(self.command(velocity[1]))
                    await asyncio.sleep(PERIOD_S)
                self.check(armed=True)
                status = result.result().status
                if status == GoalStatus.STATUS_ABORTED:
                    raise RouteBlocked("Nav2 未找到可执行路线")
                if status != GoalStatus.STATUS_SUCCEEDED:
                    raise MotionError("Nav2 未到达目标")
        except TimeoutError as exc:
            raise MotionError("Nav2 目标响应超时") from exc
        finally:
            gateway.nav_command_since_ns = None
            if goal_reply is not None and (result is None or not result.done()):
                self.cancel_goal(goal_reply, result)
