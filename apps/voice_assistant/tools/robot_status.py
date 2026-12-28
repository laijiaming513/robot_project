"""Nanobot tools for local chassis queries and stopping."""

import asyncio
from contextlib import asynccontextmanager
import json
import math
import os
import socket
import struct

from nanobot.agent.tools.base import Tool

SOCKET = f"\0robot-project.c30d-status.{os.getuid()}"
UNAVAILABLE = "暂时无法确认底盘状态"


@asynccontextmanager
async def robot_connection(request):
    async with asyncio.timeout(0.6):
        reader, writer = await asyncio.open_unix_connection(SOCKET, limit=256)
    try:
        async with asyncio.timeout(0.6):
            peer = writer.get_extra_info("socket")
            _, uid, _ = struct.unpack("3i", peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
            if uid != os.getuid():
                raise PermissionError("机器人服务的用户不匹配")
            writer.write(json.dumps(request).encode() + b"\n")
            await writer.drain()
        yield reader
    finally:
        writer.close()


async def request_robot(request, timeout):
    async with asyncio.timeout(timeout):
        async with robot_connection(request) as reader:
            return json.loads(await reader.readuntil(b"\n"))["value"]


ROBOT_REQUEST_ERRORS = (
    OSError, ValueError, TypeError, KeyError, asyncio.IncompleteReadError, asyncio.LimitOverrunError,
)


class RobotStatus(Tool):
    name = "get_robot_status"
    description = "读取底盘电压、运动使能或停稳状态。"
    parameters = {
        "type": "object",
        "properties": {"item": {"type": "string", "enum": ["voltage", "enabled", "stopped"]}},
        "required": ["item"],
        "additionalProperties": False,
    }

    async def execute(self, item):
        try:
            value = await request_robot({"item": item}, timeout=0.6)
        except ROBOT_REQUEST_ERRORS:
            return UNAVAILABLE

        if item == "voltage" and type(value) in (int, float) and math.isfinite(value) and value >= 0:
            return f"底盘电压是 {value:.2f} 伏。"
        if item == "enabled" and isinstance(value, dict):
            pd3, motion = value.get("pd3"), value.get("motion")
            if isinstance(pd3, bool) and isinstance(motion, bool):
                switch = "已打开" if pd3 else "已关闭"
                state = "已使能" if motion else "未使能"
                return f"底盘电机开关{switch}，运动{state}。"
        if item == "stopped" and isinstance(value, bool):
            return "底盘已停稳。" if value else "底盘还未达到停稳条件。"
        return UNAVAILABLE


class StopBase(Tool):
    name = "stop_base"
    description = "请求底盘停车，等待新的底盘状态确认停稳。"
    parameters = {"type": "object", "properties": {}, "additionalProperties": False}

    async def execute(self):
        try:
            result = await request_robot({"action": "stop_base"}, timeout=2.6)
        except (ConnectionRefusedError, FileNotFoundError):
            return "停车服务暂时不可用，无法确认底盘停稳。"
        except ROBOT_REQUEST_ERRORS:
            return "暂时无法确认底盘停车结果。"

        if result == "stopped":
            return "底盘已停稳。"
        if result == "unavailable":
            return "停车服务暂时不可用，无法确认底盘停稳。"
        if result == "send_failed":
            return "停车指令发送失败，暂时无法确认底盘停稳。"
        if result == "unconfirmed":
            return "已请求停车，暂时无法确认底盘停稳。"
        return "暂时无法确认底盘停车结果。"


class MoveBase(Tool):
    name = "move_base"
    description = "按顺序连续执行明确的底盘相对移动或转向。"
    parameters = {
        "type": "object",
        "properties": {
            "segments": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "direction": {"enum": ["forward", "backward", "left", "right", "turn_left", "turn_right"]},
                        "amount": {"type": "number", "exclusiveMinimum": 0},
                    },
                    "required": ["direction", "amount"],
                    "additionalProperties": False,
                },
            },
        },
        "required": ["segments"],
        "additionalProperties": False,
    }

    async def execute(self, segments):
        try:
            async with robot_connection({"action": "move_base", "segments": segments}) as reader:
                value = json.loads(await reader.readuntil(b"\n"))["value"]
        except ROBOT_REQUEST_ERRORS:
            return "底盘连接不可用，暂时无法确认移动结果。"
        if isinstance(value, dict):
            side = {
                "front": "前方", "front_left": "左前方", "left": "左侧",
                "rear_left": "左后方", "rear": "后方", "rear_right": "右后方",
                "right": "右侧", "front_right": "右前方",
            }.get(value.get("side"), "附近")
            reason = f"{side}有障碍物" if value.get("reason") == "obstacle" else "雷达扫描暂时不可用"
            outcome = value.get("outcome")
            if outcome == "not_started":
                return f"{reason}，本次移动未启动。"
            if outcome == "interrupted":
                return f"{reason}，底盘已停稳。"
            if outcome == "release_failed":
                return f"{reason}，底盘已停稳，暂时无法确认是否撤销使能。"
            return f"{reason}，暂时无法确认底盘停稳。"
        replies = {
            "completed": "移动完成，底盘已停稳。",
            "interrupted": "移动已中止，底盘已停稳。",
            "not_started": "底盘未就绪，无法开始移动。",
            "busy": "底盘正在处理另一个动作。",
            "invalid": "移动指令不完整。",
            "unconfirmed": "移动已中止，暂时无法确认底盘停稳。",
            "release_failed": "底盘已停稳，暂时无法确认是否撤销使能。",
        }
        return replies.get(value, "暂时无法确认移动结果。")
