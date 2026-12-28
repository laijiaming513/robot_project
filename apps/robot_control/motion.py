"""Execute a continuous sequence of relative chassis moves using EKF feedback."""

import asyncio
import math
import time

from geometry_msgs.msg import Twist

VELOCITY_TOPIC = "/cmd_vel_final"
AXES = {"forward": (1, 0), "backward": (-1, 0), "left": (0, 1), "right": (0, -1)}
TURNS = {"turn_left": 1, "turn_right": -1}
DIRECTIONS = AXES.keys() | TURNS.keys()
ANGULAR_LIMIT = 0.8
PERIOD_S = 0.04
PROGRESS_TIMEOUT_S = 2.0


class MotionError(RuntimeError):
    pass


class Motion:
    def __init__(self, gateway, segments, linear_speed):
        self.gateway = gateway
        self.segments = segments
        self.linear_speed = linear_speed
        self.cancel = asyncio.Event()
        self.enable_requested = False

    def check(self):
        if self.cancel.is_set():
            raise MotionError("已取消")
        if not self.gateway.motion_ready(armed=True):
            raise MotionError("底盘使能或定位反馈失效")
        if self.gateway.count_publishers(VELOCITY_TOPIC) != 1:
            raise MotionError("检测到另一个速度发布者")
        return self.gateway.pose

    async def drive(self):
        gateway = self.gateway
        if self.cancel.is_set():
            raise MotionError("已取消")
        if not gateway.motion_ready(armed=False):
            raise MotionError("底盘未停稳、未禁能或定位反馈不可用")
        if gateway.count_publishers(VELOCITY_TOPIC) or gateway.count_subscribers(VELOCITY_TOPIC) != 1:
            raise MotionError("速度话题已有控制源或底盘驱动未就绪")

        direction, _ = self.segments[0]
        if direction in TURNS:
            first = (0.0, 0.0, TURNS[direction] * ANGULAR_LIMIT)
        else:
            x, y = AXES[direction]
            first = (x * self.linear_speed, y * self.linear_speed, 0.0)
        gateway.scan_guard.limit(first)

        publisher = gateway.create_publisher(Twist, VELOCITY_TOPIC, 1)
        try:
            async with asyncio.timeout(0.8):
                while publisher.get_subscription_count() != 1:
                    if self.cancel.is_set():
                        raise MotionError("已取消")
                    await asyncio.sleep(PERIOD_S)

            if self.cancel.is_set():
                raise MotionError("已取消")
            gateway.scan_guard.limit(first)
            self.enable_requested = True
            if not await gateway.enable_motion(True):
                raise MotionError("底盘拒绝使能")
            async with asyncio.timeout(0.8):
                while not gateway.motion_ready(armed=True):
                    if self.cancel.is_set():
                        raise MotionError("已取消")
                    await asyncio.sleep(PERIOD_S)
            self.check()
            # The driver requires one neutral command at the start of a session.
            publisher.publish(Twist())
            await asyncio.sleep(PERIOD_S)

            for index, (direction, amount) in enumerate(self.segments, start=1):
                self.check()
                gateway.get_logger().info(
                    f"语音移动第 {index}/{len(self.segments)} 段：{direction} {amount:.4g}"
                )
                await self.segment(publisher, direction, amount)
            self.check()
        except TimeoutError as exc:
            raise MotionError("底盘使能或速度连接超时") from exc
        finally:
            gateway.destroy_publisher(publisher)

    def check_sweep(self, command=(0.0, 0.0, 0.0)):
        vx, vy, wz = self.gateway.velocity
        if math.hypot(vx, vy) < 0.01:
            vx, vy = 0.0, 0.0
        if abs(wz) < 0.03:
            wz = 0.0
        return self.gateway.scan_guard.limit(command, (vx, vy, wz))

    async def segment(self, publisher, direction, amount):
        x0, y0, yaw0 = self.check()
        turning = direction in TURNS
        if not turning:
            forward, leftward = AXES[direction]
            world_x = forward * math.cos(yaw0) - leftward * math.sin(yaw0)
            world_y = forward * math.sin(yaw0) + leftward * math.cos(yaw0)

        speed_limit = ANGULAR_LIMIT if turning else self.linear_speed
        tolerance = min(amount * 0.1, 0.025 if turning else 0.008)
        progress_mark = max(tolerance * 0.25, min(amount * 0.025, 0.003))
        no_progress_at = time.monotonic() + PROGRESS_TIMEOUT_S
        deadline = time.monotonic() + 5.0 + amount / speed_limit * 3.0
        best = 0.0

        while True:
            x, y, yaw = self.check()
            progress = (TURNS[direction] * (yaw - yaw0) if turning else
                        (x - x0) * world_x + (y - y0) * world_y)
            remaining = amount - progress
            if remaining <= tolerance:
                self.check_sweep()
                return
            now = time.monotonic()
            if progress >= best + progress_mark:
                best = progress
                no_progress_at = now + PROGRESS_TIMEOUT_S
            if now >= no_progress_at or now >= deadline:
                raise MotionError("运动没有按目标推进或执行超时")

            command = Twist()
            if turning:
                speed = min(ANGULAR_LIMIT, max(0.12, math.sqrt(2 * 0.55 * remaining)))
                command.angular.z = TURNS[direction] * speed
            else:
                speed = min(self.linear_speed, max(0.045, math.sqrt(2 * 0.25 * remaining)))
                command.linear.x = speed * (world_x * math.cos(yaw) + world_y * math.sin(yaw))
                command.linear.y = speed * (-world_x * math.sin(yaw) + world_y * math.cos(yaw))
                norm = math.hypot(command.linear.x, command.linear.y)
                if norm > self.linear_speed:
                    command.linear.x *= self.linear_speed / norm
                    command.linear.y *= self.linear_speed / norm
            command.linear.x, command.linear.y, command.angular.z = self.check_sweep(
                (command.linear.x, command.linear.y, command.angular.z)
            )
            publisher.publish(command)
            await asyncio.sleep(PERIOD_S)
