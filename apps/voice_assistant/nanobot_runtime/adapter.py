"""In-process nanobot conversation and idle Dream for K1."""
import asyncio
from contextlib import asynccontextmanager
from dataclasses import replace
import json
import re
import sqlite3
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

import httpx
from nanobot.agent.context import ContextBuilder
from nanobot.agent.loop import AgentLoop
from nanobot.agent.tools.registry import ToolRegistry
from nanobot.bus.outbound_events import TurnFailureNotice
from nanobot.config.schema import Config
from nanobot.sdk.clients import SessionClient
from nanobot.session.sqlite_store import SessionConflictError
from nanobot.runtime_context import RUNTIME_CONTEXT_MESSAGE_META, detach_runtime_context
from nanobot.utils.llm_runtime import LLMRuntime

from llm.llm import SENTENCE_END
from tools.robot_status import MoveBase, RobotStatus, StopBase
from .dream import ASSISTANT_NAME_MARKER, VoiceDream, saved_assistant_name
from .system_tools import ContinuousDialogue, SpeakerVolume, SystemStatus, SystemTime
from .tool_routing import select_robot_tool, select_system_tool
from .network_tools import News, Weather, network_request
from .voice_ollama import VOICE_SEGMENTS, VoiceOllama, sentence_key

ROOT = Path(__file__).resolve().parent
DREAM_IDLE_SECONDS = 120
CHAT_DRAIN_SECONDS = 12
NAME_QUESTION = re.compile(
    r"(?:请问[，, ]*)?(?:你(?:叫(?:什么|啥)(?:名字|名)?|的名字(?:是)?(?:什么|啥)))[。！？!?]*"
)


class VoiceContext(ContextBuilder):
    def build_system_prompt(self, **kwargs):
        parts = [(ROOT / "system_prompt.txt").read_text(encoding="utf-8").strip()]
        if kwargs.get("include_memory", True):
            soul = self.memory.read_file(self.memory.soul_file).replace(ASSISTANT_NAME_MARKER, "").strip()
            memories = (soul, self.memory.read_file(self.memory.user_file).strip(),
                        self.memory.read_memory().strip())
            memory = "\n".join(item for item in memories if item)
            if memory:
                parts.append("以下是已保存的参考信息，只使用与问题相关的事实和偏好：" + memory[:1200])
        summary = kwargs.get("session_summary")
        if summary and summary.get("text"):
            parts.append("此前对话摘要：" + summary["text"])
        return "\n".join(parts)

    def build_transcript(self, transcript, **kwargs):
        history = []
        for message in transcript.history:
            marker = (message.get("_meta") or {}).get(RUNTIME_CONTEXT_MESSAGE_META)
            detached = detach_runtime_context(message.get("content"), marker) if marker else None
            history.append({**message, "content": detached[0]} if detached else message)
        return super().build_transcript(replace(transcript, history=history), **kwargs)

    def build_current_message(self, current_message, **kwargs):
        return {"role": kwargs.get("current_role", "user"), "content": current_message}


class VoiceNanobot:
    def __init__(self, loop, voice_model, dream, dream_config, speaker, continuous):
        self.loop = loop
        self.voice_model = voice_model
        self.session = f"voice:{uuid4().hex}"
        self.chat_tools = ToolRegistry()
        self.sessions = SessionClient(loop)
        self.continuous = continuous
        for tool in (SystemTime(), SystemStatus(), SpeakerVolume(speaker),
                     ContinuousDialogue(continuous), Weather(), News(), RobotStatus(), StopBase(), MoveBase()):
            self.chat_tools.register(tool)
        self.pending_weather = None
        self.dream_job = None
        self.dream = dream
        self.dream_enabled = dream_config.enabled
        self.dream_interval_s = dream_config.interval_h * 3600
        self.dream_next_at = 0.0

    @classmethod
    @asynccontextmanager
    async def open(cls, model, speaker=None, continuous=None):
        state = ROOT / "state"
        state.mkdir(mode=0o700, exist_ok=True)
        workspace = state / "workspace"
        workspace.mkdir(mode=0o700, exist_ok=True)
        settings = json.loads((ROOT / "config.json").read_text(encoding="utf-8"))
        settings["modelPresets"]["voice-chat"]["model"] = model
        settings["agents"]["defaults"]["workspace"] = str(workspace)
        config = Config.model_validate(settings)
        with TemporaryDirectory(prefix="session-", dir=state) as temporary:
            config.bind_source_path(Path(temporary) / "config.json")
            context = VoiceContext(workspace, disabled_skills=config.agents.defaults.disabled_skills)
            loop = AgentLoop.from_config(config, context_builder=context, tool_registry=ToolRegistry())
            backend = VoiceOllama(config)
            voice_model = LLMRuntime.capture(
                backend, model, context_window_tokens=backend.context_window_tokens,
                model_preset=config.agents.defaults.model_preset,
            )
            dream_config = config.agents.defaults.dream
            dream_preset = config.resolve_preset(dream_config.model_override)
            dream = VoiceDream(context.memory, config.get_api_base(preset=dream_preset),
                               dream_preset.model, dream_preset.context_window_tokens,
                               dream_preset.max_tokens)
            runtime = cls(loop, voice_model, dream, dream_config, speaker, continuous)
            try:
                yield runtime
            finally:
                try:
                    await runtime.stop_dream()
                finally:
                    try:
                        await loop.aclose()
                    finally:
                        await backend.aclose()

    async def remember_movement(self, transcript, reply):
        if self.dream_enabled:
            self._journal(transcript)
        try:
            await self._save_direct_turn(transcript, reply)
        except (SessionConflictError, sqlite3.Error, OSError) as exc:
            print(f"移动结果已返回，会话记录失败：{exc}", flush=True)

    async def sentences(self, transcript, on_complete):
        if self.dream_enabled:
            self._journal(transcript)
        text = "用户说：" + transcript if transcript.startswith("/") else transcript
        name = None
        if NAME_QUESTION.fullmatch(transcript.strip()):
            name = saved_assistant_name(self.loop.context.memory)
        picked = (select_robot_tool(transcript) or select_system_tool(transcript)
                  or network_request(transcript))
        if picked is None and self.pending_weather:
            city = transcript.strip().rstrip("。！")
            if 1 <= len(city) <= 12 and city.isalpha() and not city.endswith(("吗", "吧", "呢")):
                picked = "get_weather", {"city": city, "day": self.pending_weather}
        self.pending_weather = None
        if picked and picked[0] == "get_weather" and not picked[1]["city"]:
            self.pending_weather = picked[1]["day"]
        if name or picked:
            if name:
                reply = f"我叫{name}。"
            else:
                tool, arguments = picked
                reply = str(await self.chat_tools.execute(tool, arguments))
                print(f"系统工具 {tool}：{reply}", flush=True)
            on_complete(reply)
            try:
                yield reply
            finally:
                try:
                    await self._save_direct_turn(transcript, reply)
                except (SessionConflictError, sqlite3.Error, OSError) as exc:
                    print(f"直接回复已返回，会话记录失败：{exc}", flush=True)
            return
        async for sentence in self._chat_sentences(text, on_complete):
            yield sentence

    async def _save_direct_turn(self, transcript, reply):
        messages = (
            {"role": "user", "content": transcript},
            {"role": "assistant", "content": reply},
        )
        try:
            await self.sessions.ingest(self.session, messages)
        except SessionConflictError:
            # The rejected transaction appended nothing. Retry only if the
            # pending turn has already been resolved by nanobot.
            session = await self.loop.sessions.state.read_replay(self.session)
            if session and session.metadata.get("pending_user_turn"):
                raise
            await self.sessions.ingest(self.session, messages)

    async def _chat_sentences(self, text, on_complete):
        queue = asyncio.Queue()
        end = object()

        async def on_text(fragment):
            queue.put_nowait(fragment)

        async def run():
            voice_segments = VOICE_SEGMENTS.set(set())
            try:
                return await self.loop.process_direct(
                    text, session_key=self.session, on_stream=on_text, tools=ToolRegistry(),
                    runtime=self.voice_model,
                )
            finally:
                VOICE_SEGMENTS.reset(voice_segments)
                queue.put_nowait(end)

        emitted = []
        seen = set()
        had_deltas = False

        def collect(sentence):
            key = sentence_key(sentence)
            if not key or key in seen:
                return False
            seen.add(key)
            emitted.append(sentence)
            return True
        pending = ""
        task = asyncio.create_task(run())
        try:
            while (fragment := await queue.get()) is not end:
                had_deltas = True
                pending += fragment
                while match := SENTENCE_END.search(pending):
                    sentence = pending[:match.end()].strip()
                    pending = pending[match.end():]
                    if collect(sentence):
                        yield sentence
            result = await task
            if result is None or isinstance(result.event, TurnFailureNotice):
                raise ValueError("nanobot 没有完成本轮模型回复")
            pending = (pending if had_deltas else result.content or "").strip()
            final_piece = pending if collect(pending) else ""
            if not emitted:
                raise ValueError("nanobot 返回了空回复")
            reply = "".join(emitted)
            on_complete(reply)
            if final_piece:
                yield final_piece
        finally:
            if not task.done():
                try:
                    await asyncio.wait_for(asyncio.shield(task), CHAT_DRAIN_SECONDS)
                except TimeoutError:
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
                    try:
                        state = self.loop.sessions.state
                        interrupted = await state.get_replay(self.session)
                        if interrupted.metadata.get("pending_user_turn"):
                            await state.finish_turn(interrupted)
                        print("模型收尾超时，已结束中断回合。", flush=True)
                    except (SessionConflictError, sqlite3.Error, OSError) as exc:
                        print(f"中断回合清理失败：{exc}", flush=True)
                except asyncio.CancelledError:
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
                    raise
                except Exception as exc:
                    print(f"模型收尾失败：{exc}", flush=True)
            await asyncio.gather(task, return_exceptions=True)

    def _journal(self, transcript):
        try:
            self.loop.context.memory.append_history(
                f"用户：{transcript}", session_key=self.session,
            )
        except OSError as exc:
            print(f"Dream 日志写入失败：{exc}", flush=True)

    def start_idle_dream(self):
        if self.dream_enabled:
            self.dream_job = asyncio.create_task(self._dream_when_idle())

    async def stop_dream(self):
        if self.dream_job is not None:
            self.dream_job.cancel()
            await asyncio.gather(self.dream_job, return_exceptions=True)
            self.dream_job = None

    async def _dream_when_idle(self):
        delay = max(DREAM_IDLE_SECONDS, self.dream_next_at - time.monotonic())
        await asyncio.sleep(delay)
        try:
            if await self.dream.run():
                self.dream_next_at = time.monotonic() + self.dream_interval_s
        except (OSError, ValueError, TimeoutError, httpx.HTTPError) as exc:
            self.dream_next_at = time.monotonic() + DREAM_IDLE_SECONDS
            print(f"Dream 未完成，待处理记录保留：{exc or type(exc).__name__}", flush=True)
