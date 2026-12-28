"""Route local chassis queries and coalesce concurrent stop requests."""

import asyncio
import json
import math
import os
import socket
import struct
import time

from geometry_msgs.msg import PoseStamped

from motion import DIRECTIONS, Motion, MotionError
from nav2_motion import FRONT_SIDES, REPLAN_INTERVAL_S, Nav2Motion, RouteBlocked
from scan_guard import ScanBlocked

# Linux abstract Unix socket. The kernel removes it when the server exits.
SOCKET = f"\0robot-project.c30d-status.{os.getuid()}"
ITEMS = ("voltage", "enabled", "stopped")
LINEAR_LIMIT_MPS = 0.3
DEFAULT_LINEAR_SPEED_MPS = LINEAR_LIMIT_MPS


class TaskManager:
    def __init__(self, gateway, linear_speed=DEFAULT_LINEAR_SPEED_MPS):
        self.gateway = gateway
        if not math.isfinite(linear_speed) or linear_speed <= 0:
            raise ValueError("平移速度必须为正数")
        self.linear_speed = min(linear_speed, LINEAR_LIMIT_MPS)
        self.stop_task = None
        self.motion = None
        self.motion_task = None
        self.navigation_serial = 0
        self.goal_sub = gateway.create_subscription(
            PoseStamped, "/k1_navigation/goal_pose", self.on_navigation_goal, 1
        )

    def on_navigation_goal(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.gateway.get_clock().now().nanoseconds / 1e9 - stamp
        if (msg.header.frame_id != "map" or not -3.0 <= age <= 3.0
                or not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w))
                or abs(q.x) > .01 or abs(q.y) > .01 or abs(math.hypot(q.z, q.w) - 1) > .01):
            self.gateway.get_logger().warning(
                f"导航目标的坐标系、时间或位姿无效：frame={msg.header.frame_id}, age={age:.2f}s"
            )
            return
        if self.motion_busy():
            self.gateway.get_logger().warning("底盘已有任务，拒绝导航目标")
            return
        if self.gateway.navigation_generation() is None:
            self.gateway.get_logger().warning("AMCL 定位未确认，拒绝导航目标")
            return
        self.navigation_serial += 1
        self.motion = Nav2Motion(self.gateway, msg)
        self.motion_task = asyncio.create_task(self.run_navigation(self.motion))

    def motion_busy(self):
        return ((self.motion_task is not None and not self.motion_task.done())
                or (self.stop_task is not None and not self.stop_task.done()))

    def active_navigation(self):
        if (isinstance(self.motion, Nav2Motion) and self.motion_task is not None
                and not self.motion_task.done() and not self.motion.cancel.is_set()):
            return self.navigation_serial
        return None

    async def run_navigation(self, motion):
        logger = self.gateway.get_logger()
        logger.info(f"导航目标 x={motion.pose.pose.position.x:.3f} y={motion.pose.pose.position.y:.3f}")
        try:
            outcome = await self.navigate_or_wait(motion)
        except (MotionError, ScanBlocked) as exc:
            logger.warning(f"导航结束：{exc}")
            outcome = "interrupted"
        logger.info(f"导航结果：{outcome}")
        return outcome

    async def navigate_or_wait(self, motion):
        logger = self.gateway.get_logger()
        waiting = False
        front_block = False
        while not motion.cancel.is_set():
            if not await motion.retire_controller():
                raise MotionError("旧 Nav2 动作未确认结束")
            motion.check_idle()
            path = await motion.plan()
            may_drive = path is not None and motion.route_clear(path)
            # A rear-clear retreat may resolve a front obstruction that blocks turning.
            if ((front_block or not may_drive) and not motion.reverse_attempted
                    and motion.front_blocked() and await motion.rear_ready()):
                logger.info("前方受阻且后方连续三帧确认可通行，低速直退后重规划")
                outcome = await self.run_motion(motion, label="导航直退", operation=motion.reverse)
                front_block = False
                if outcome == "completed":
                    motion.blocked_command = None
                    continue
                if isinstance(outcome, dict) and outcome["reason"] in ("obstacle", "route_blocked"):
                    if outcome["outcome"] != "interrupted":
                        return outcome
                    motion.blocked_command = None
                    may_drive = False
                else:
                    return outcome

            if may_drive:
                if waiting:
                    logger.info("已找到可执行路线，继续原导航目标")
                    waiting = False
                outcome = await self.run_motion(motion, label="导航")
                if (not isinstance(outcome, dict) or outcome["outcome"] != "interrupted"
                        or outcome["reason"] not in ("obstacle", "route_blocked")):
                    return outcome
                front_block = outcome["side"] in FRONT_SIDES
            if not waiting:
                logger.info("当前路线受阻，已停车并保留原目标，等待重规划")
                waiting = True
            deadline = time.monotonic() + REPLAN_INTERVAL_S
            # Keep checking that the stopped chassis, localization and laser are
            # still valid while waiting. A competing publisher ends this intent.
            while not motion.cancel.is_set() and time.monotonic() < deadline:
                motion.check_idle()
                await asyncio.sleep(0.10)
        return "interrupted"

    async def stop_navigation(self):
        self.gateway.navigation_hold_until = time.monotonic() + 1.0
        if not (isinstance(self.motion, Nav2Motion) and self.motion_task is not None
                and not self.motion_task.done()):
            return "idle"
        self.motion.cancel.set()
        if self.motion.enable_requested:
            self.request_stop()
        outcome = await asyncio.shield(self.motion_task)
        if isinstance(outcome, dict):
            outcome = outcome["outcome"]
        return outcome if outcome in ("unconfirmed", "release_failed") else "stopped"

    def request_stop(self):
        if self.stop_task is None or self.stop_task.done():
            self.stop_task = asyncio.create_task(self.gateway.stop_base())
        return self.stop_task

    async def run_motion(self, motion, label="语音移动", operation=None):
        outcome = "completed"
        blocked = None
        route_blocked = False
        try:
            await (operation or motion.drive)()
        except ScanBlocked as exc:
            blocked = exc
            outcome = "interrupted"
            self.gateway.get_logger().warning(f"雷达中止{label}：{exc}")
        except RouteBlocked as exc:
            route_blocked = True
            outcome = "interrupted"
            self.gateway.get_logger().info(f"{label}受阻：{exc}")
        except MotionError as exc:
            outcome = "interrupted"
            self.gateway.get_logger().warning(f"{label}结束：{exc}")
        finally:
            if motion.enable_requested:
                try:
                    stopped = await asyncio.shield(self.request_stop())
                finally:
                    released = await self.gateway.release_motion()
                    motion.enable_requested = False
                if stopped != "stopped":
                    outcome = "unconfirmed"
                elif not released:
                    outcome = "release_failed"
            elif outcome != "completed":
                outcome = "not_started"
        if blocked is not None:
            return {"reason": "obstacle" if blocked.side else "scan_unavailable",
                    "side": blocked.side, "outcome": outcome}
        if route_blocked:
            return {"reason": "route_blocked", "side": None, "outcome": outcome}
        if outcome == "completed" and motion.cancel.is_set():
            return "interrupted"
        return outcome

    async def handle_motion(self, raw_segments, reader):
        if not isinstance(raw_segments, list) or not raw_segments:
            return "invalid"
        segments = []
        for segment in raw_segments:
            if not isinstance(segment, dict) or segment.keys() != {"direction", "amount"}:
                return "invalid"
            direction, amount = segment["direction"], segment["amount"]
            if not isinstance(direction, str) or direction not in DIRECTIONS or type(amount) not in (float, int):
                return "invalid"
            try:
                amount = float(amount)
            except OverflowError:
                return "invalid"
            if not math.isfinite(amount) or amount <= 0:
                return "invalid"
            segments.append((direction, amount))

        if self.motion_busy():
            return "busy"
        self.motion = Motion(self.gateway, segments, self.linear_speed)
        motion_task = self.motion_task = asyncio.create_task(self.run_motion(self.motion))
        disconnected = asyncio.create_task(reader.read(1))
        try:
            await asyncio.wait((motion_task, disconnected), return_when=asyncio.FIRST_COMPLETED)
            if disconnected.done() and not motion_task.done():
                self.motion.cancel.set()
                if self.motion.enable_requested:
                    self.request_stop()
            return await asyncio.shield(motion_task)
        finally:
            disconnected.cancel()
            await asyncio.gather(disconnected, return_exceptions=True)

    async def close(self):
        if self.motion_task is not None and not self.motion_task.done():
            self.motion.cancel.set()
            if self.motion.enable_requested:
                self.request_stop()
            await asyncio.shield(self.motion_task)

    async def dispatch(self, request):
        if request == {"action": "navigation_active"}:
            return self.active_navigation()
        if (isinstance(request, dict) and request.keys() == {"action", "navigation"}
                and request["action"] == "stop_navigation_voice"):
            active = self.active_navigation()
            if active is None or active != request["navigation"]:
                return "idle"
            self.motion.cancel.set()
            return await asyncio.shield(self.request_stop())
        if request == {"action": "stop_navigation"}:
            return await self.stop_navigation()
        if request == {"action": "stop_base"}:
            if self.motion_task is not None and not self.motion_task.done():
                self.motion.cancel.set()
            return await asyncio.shield(self.request_stop())
        if isinstance(request, dict) and request.keys() == {"item"} and request["item"] in ITEMS:
            return self.gateway.query(request["item"])
        return None

    async def handle_request(self, reader, writer):
        try:
            peer = writer.get_extra_info("socket")
            _, uid, _ = struct.unpack("3i", peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
            if uid != os.getuid():
                return
            async with asyncio.timeout(0.5):
                request = json.loads(await reader.readuntil(b"\n"))
            if (isinstance(request, dict) and request.keys() == {"action", "segments"}
                    and request["action"] == "move_base"):
                value = await self.handle_motion(request["segments"], reader)
            else:
                value = await self.dispatch(request)
            async with asyncio.timeout(0.5):
                writer.write(json.dumps({"value": value}, allow_nan=False).encode() + b"\n")
                await writer.drain()
        except (OSError, ValueError, asyncio.IncompleteReadError, asyncio.LimitOverrunError):
            pass
        finally:
            writer.close()
