"""Small, fixed system tools for the voice conversation."""
import asyncio
from datetime import datetime, timedelta
import json
from pathlib import Path
import re

from nanobot.agent.tools.base import Tool, ToolResult

VOLUME = re.compile(r"^Volume:\s+(\d+(?:\.\d+)?)(\s+\[MUTED\])?\s*$")


async def command(*args):
    proc = await asyncio.create_subprocess_exec(
        *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
    )
    try:
        async with asyncio.timeout(4):
            out, err = await proc.communicate()
    finally:
        if proc.returncode is None:
            try:
                proc.kill()
            except ProcessLookupError:
                pass
            await proc.communicate()
    if proc.returncode:
        raise ValueError(err.decode(errors="replace").strip() or f"{args[0]} 执行失败")
    return out.decode()


class ContinuousDialogue(Tool):
    name = "set_continuous_dialogue"
    description = "开启或关闭语音助手的六秒追问窗口。"
    parameters = {"type": "object", "properties": {"enabled": {"type": "boolean"}},
                  "required": ["enabled"], "additionalProperties": False}

    def __init__(self, control):
        self.control = control

    async def execute(self, enabled):
        if self.control is None:
            return ToolResult.error("连续对话需要硬件唤醒模式。")
        self.control.set_enabled(enabled)
        return f"连续对话已{'开启' if self.control.enabled else '关闭'}。"


class SystemTime(Tool):
    name = "get_system_time"
    description = "查询机器人本机当前日期和时间。"
    parameters = {"type": "object", "properties": {}, "additionalProperties": False}
    read_only = True

    async def execute(self):
        now = datetime.now().astimezone()
        if now.tzname() == "CST" and now.utcoffset() == timedelta(hours=8):
            return now.strftime("北京时间：%Y年%m月%d日 %H点%M分%S秒。")
        return now.strftime("本机时间：%Y年%m月%d日 %H点%M分%S秒，UTC%z。")


def cpu_sample():
    counts = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
    return sum(counts), counts[3] + counts[4]


class SystemStatus(Tool):
    name = "get_system_status"
    description = "查询机器人本机 CPU 使用率、内存、CPU 温度或 IPv4 地址。"
    parameters = {
        "type": "object",
        "properties": {
            "item": {"type": "string", "enum": ["temperature", "cpu", "memory", "ip", "all"],
                     "description": "要查询的项目，默认 all（全部）"} },
        "additionalProperties": False,
    }
    read_only = True

    async def execute(self, item="all"):
        result = []
        if item in ("temperature", "all"):
            temperatures = []
            for zone in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
                try:
                    label = (zone / "type").read_text().strip().lower()
                    if label.startswith(("cluster", "cpu")):
                        temperatures.append(int((zone / "temp").read_text()) / 1000)
                except (OSError, ValueError):
                    continue
            result.append(f"CPU 温度：{max(temperatures):.1f} 摄氏度" if temperatures else "CPU 温度不可用")
        if item in ("cpu", "all"):
            try:
                before, idle_before = cpu_sample()
                await asyncio.sleep(.2)
                after, idle_after = cpu_sample()
                percent = 100 * (1 - (idle_after - idle_before) / (after - before))
                result.append(f"CPU 使用率：{percent:.1f}%")
            except (OSError, ValueError, IndexError, ZeroDivisionError):
                result.append("CPU 使用率不可用")
        if item in ("memory", "all"):
            try:
                counters = dict((k, int(v.split()[0])) for k, v in
                                (row.split(":", 1) for row in Path("/proc/meminfo").read_text().splitlines()))
                total = counters["MemTotal"]
                used = total - counters["MemAvailable"]
                result.append(f"内存已用 {used / 1048576:.2f} GiB，总内存 {total / 1048576:.2f} GiB")
            except (OSError, ValueError, KeyError, IndexError):
                result.append("内存信息不可用")
        if item in ("ip", "all"):
            try:
                rows = json.loads(await command("ip", "-j", "-4", "address", "show", "up", "scope", "global"))
                addresses = [a["local"] for row in rows for a in row.get("addr_info", [])]
                result.append("IPv4：" + "、".join(addresses) if addresses else "没有全局 IPv4 地址")
            except (OSError, ValueError, TimeoutError, KeyError):
                result.append("IPv4 地址不可用")
        return "；".join(result)


class SpeakerVolume(Tool):
    name = "set_speaker_volume"
    description = "读取或调节扬声器音量，以读回的实际值为准。"
    parameters = {
        "type": "object",
        "properties": {
            "mode": {"type": "string", "enum": ["get", "set", "up", "down", "restore"],
                     "description": "get 查询，set 调到指定值，up 调大，down 调小，restore 恢复上次调整前的音量"},
            "percent": {"type": "integer", "minimum": 0, "maximum": 100,
                        "description": "set 的目标百分比，或 up/down 增减的百分点（默认 10）"},
        },
        "required": ["mode"],
        "additionalProperties": False,
    }

    def __init__(self, speaker):
        self.speaker = speaker
        self.lock = asyncio.Lock()
        self.previous = None

    async def target(self):
        if not self.speaker:
            info = await command("wpctl", "inspect", "@DEFAULT_AUDIO_SINK@")
            match = re.match(r"id (\d+), type PipeWire:Interface:Node", info)
            if not match:
                raise ValueError("找不到系统默认扬声器")
            return match[1]
        nodes = json.loads(await command("pw-dump"))
        sinks = [node["id"] for node in nodes
                 if node.get("type") == "PipeWire:Interface:Node"
                 and (props := (node.get("info") or {}).get("props", {})).get("media.class") == "Audio/Sink"
                 and props.get("node.name") == self.speaker]
        if len(sinks) != 1:
            raise ValueError("找不到语音助手指定的扬声器")
        return str(sinks[0])

    async def read(self, target):
        match = VOLUME.fullmatch(await command("wpctl", "get-volume", target))
        if not match:
            raise ValueError("无法读回扬声器音量")
        return round(float(match[1]) * 100), bool(match[2])

    async def execute(self, mode, percent=None):
        if mode == "set" and percent is None:
            return ToolResult.error("请指定目标音量百分比")
        try:
            async with self.lock:
                target = await self.target()
                current, muted = await self.read(target)
                if mode == "restore":
                    if self.previous is None or self.previous[0] != target:
                        return ToolResult.error("没有可以恢复的音量记录。你想调到多少？")
                    goal = self.previous[1]
                    if not 0 <= goal <= 100:
                        return ToolResult.error("上次音量超出可设置范围，请指定零到一百的百分比。")
                elif mode == "set":
                    goal = percent
                elif mode in ("up", "down"):
                    step = 10 if percent is None else percent
                    goal = max(0, min(100, current + (step if mode == "up" else -step)))
                else:
                    goal = current
                if goal != current:
                    before = current
                    await command("wpctl", "set-volume", target, f"{goal}%")
                    # A successful command without a readback has no verified undo state.
                    self.previous = None
                    current, muted = await self.read(target)
                    if mode != "restore" and current != before:
                        self.previous = target, before
                elif mode == "restore":
                    self.previous = None
            suffix = "（已静音）" if muted else ""
            return f"扬声器实际音量 {current}%{suffix}"
        except (OSError, ValueError, TimeoutError, KeyError) as exc:
            return ToolResult.error(f"扬声器操作失败：{exc}")
