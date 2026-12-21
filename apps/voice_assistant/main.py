"""K1 voice assistant with manual or hardware-triggered turns."""

import argparse
import asyncio
from contextlib import aclosing
from pathlib import Path
import sqlite3
import subprocess
import sys
import time
import wave

from asr.asr import FRAME_BYTES, recognize
from audio.microphone import DEFAULT_MIC, check_recording, microphone, pcm_frames, record_frames, wav_frames
from audio.speaker import play_pcm
from llm.llm import DEFAULT_MODEL, reply_sentences
from oled import OledDisplay
from session.archive import DEFAULT_DB, finish_turn, open_archive, record_question
from session.memory import apply_command, related_memories
from session.session_manager import ContinuousControl, Conversation
from tts.tts import SAMPLE_RATE, synthesize


ASR_AUDIO_LIMIT = 60 * 16000 * 2
ROUND_ERRORS = (OSError, EOFError, ValueError, KeyError, AttributeError, wave.Error,
                subprocess.SubprocessError, sqlite3.Error)


def show_partial(text):
    print(f"实时转写：{text}", flush=True)


async def speak_reply(transcript, model, speaker, final_at, display=None, history=(),
                      memories=(), confirmation=None):
    completed_reply = ""

    def show_reply(reply):
        nonlocal completed_reply
        completed_reply = reply
        elapsed = time.monotonic() - final_at
        print(f"模型回复完成（最终转写后 {elapsed:.2f} 秒）：{reply}", flush=True)

    async def sentences():
        if confirmation is not None:
            print(f"长期记忆：{confirmation}", flush=True)
            yield confirmation
            return
        async with aclosing(reply_sentences(transcript, model, show_reply, history, memories)) as reply:
            async for sentence in reply:
                elapsed = time.monotonic() - final_at
                print(f"分句就绪（最终转写后 {elapsed:.2f} 秒）：{sentence}", flush=True)
                yield sentence

    def show_playback():
        elapsed = time.monotonic() - final_at
        print(f"收到首段音频，开始播放（最终转写后 {elapsed:.2f} 秒）。", flush=True)
        if display:
            display.state("speak")

    await play_pcm(synthesize(sentences()), SAMPLE_RATE, speaker, show_playback,
                   on_audio=display.playback_audio if display else None)
    return confirmation if confirmation is not None else completed_reply


async def answer(transcript, args, archive, conversation, display=None):
    final_at = time.monotonic()
    print(f"最终转写：{transcript}", flush=True)
    turn_id = record_question(archive, conversation.id, transcript)
    command = apply_command(archive, transcript)
    confirmation, removed = command if command else (None, False)
    if removed:
        conversation.turns.clear()
    reply = await speak_reply(transcript, args.model, args.speaker, final_at,
                              display, conversation.messages(),
                              related_memories(archive, transcript) if not command else (),
                              confirmation)
    finish_turn(archive, turn_id, reply)
    if not command:
        conversation.turns.append((transcript, reply))
    print("本轮播放结束。", flush=True)


async def play_greeting(capture_ready, speaker, display=None):
    async def sentence():
        yield "我在。"

    async def audio():
        async with aclosing(synthesize(sentence())) as chunks:
            async for chunk in chunks:
                await capture_ready.wait()
                yield chunk

    def show_playback():
        print("正在播报「我在」…", flush=True)
        if display:
            display.state("speak")

    await play_pcm(audio(), SAMPLE_RATE, speaker, show_playback,
                   on_audio=display.playback_audio if display else None)
    return time.monotonic()


async def wake_frames(device, greeting, capture_ready, detector, display=None):
    from vad.vad import NoSpeech, SpeechWindow, START_TIMEOUT

    speech = SpeechWindow(detector)
    remaining = ASR_AUDIO_LIMIT
    waiting_since = None
    silence = bytes(FRAME_BYTES)
    async with microphone(device) as recorder:
        async for pcm in pcm_frames(recorder, FRAME_BYTES):
            capture_ready.set()
            if not greeting.done():
                yield silence
                remaining -= len(silence)
            else:
                finished_at = greeting.result()
                now = time.monotonic()
                if waiting_since is None and now - finished_at >= FRAME_BYTES / 32000:
                    waiting_since = finished_at
                    print(f"请说话（{START_TIMEOUT} 秒内未开口则返回待唤醒）…", flush=True)
                    if display:
                        display.state("listen")
                if waiting_since is None:
                    yield silence
                    remaining -= len(silence)
                else:
                    stopped = speech.finished(pcm)
                    if not speech.started and now - waiting_since >= START_TIMEOUT:
                        print("4 秒内没有检测到人声，正在关闭识别。", flush=True)
                        raise NoSpeech
                    if display:
                        display.listening_audio(pcm, speech.voiced > 0)
                    yield pcm
                    remaining -= len(pcm)
                    if stopped:
                        print("连续 2 秒无人声，录音结束，等待最终转写…", flush=True)
                        if display:
                            display.state("think")
                        return
            if remaining <= 0:
                if not speech.started:
                    raise NoSpeech
                print("达到 60 秒 ASR 音频上限，等待最终转写…", flush=True)
                if display:
                    display.state("think")
                return
        raise ValueError(f"录音设备提前结束（arecord 退出码 {await recorder.wait()}）")


async def listen_after_wake(args, detector, display=None):
    capture_ready = asyncio.Event()
    greeting = asyncio.create_task(play_greeting(capture_ready, args.speaker, display))
    try:
        return await recognize(
            wake_frames(args.mic, greeting, capture_ready, detector, display), show_partial,
            timeout=80, close_timeout=0.25,
        )
    finally:
        if not greeting.done():
            greeting.cancel()
        await asyncio.gather(greeting, return_exceptions=True)


async def run_hardware(args, archive):
    from kws.wake_word import DEFAULT_PORT, WAKE_WORD, HardwareWake
    from session.follow_up import listen
    from vad.vad import DEFAULT_MODEL as DEFAULT_VAD_MODEL
    from vad.vad import NoSpeech, Silero

    vad_model = args.vad_model or DEFAULT_VAD_MODEL
    if not vad_model.is_file():
        raise ValueError(f"找不到本地 Silero VAD 模型：{vad_model}")
    detector = Silero(vad_model)
    control = ContinuousControl(args.continuous)
    with HardwareWake(args.wake_port or DEFAULT_PORT) as wake, control.terminal():
        control.command("/status")
        display = OledDisplay() if args.oled else None
        try:
            while True:
                print(f"等待硬件唤醒，请说「{WAKE_WORD}」…", flush=True)
                await wake.wait()
                print(f"收到硬件唤醒「{WAKE_WORD}」。", flush=True)
                if display:
                    display.state("think")
                try:
                    conversation = Conversation()
                    transcript = await listen_after_wake(args, detector, display)
                    while transcript:
                        await answer(transcript, args, archive, conversation, display)
                        if not control.enabled:
                            break
                        transcript = await listen(args.mic, detector, control, show_partial, display)
                    if transcript == "":
                        print("没有识别到文字，返回待唤醒。", flush=True)
                except NoSpeech:
                    continue
                except ROUND_ERRORS as exc:
                    print(f"本轮失败，返回待唤醒：{exc}", file=sys.stderr, flush=True)
                finally:
                    if display:
                        display.state("idle")
        finally:
            if display:
                display.close()


def main():
    parser = argparse.ArgumentParser(description="K1 语音助手（回车单轮或硬件唤醒）")
    parser.add_argument("--mic", default=DEFAULT_MIC, help="ALSA 录音设备（默认讯飞 USB）")
    parser.add_argument("--speaker", help="PipeWire 输出节点名（默认跟随系统）")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="本机 Ollama 模型名")
    parser.add_argument("--input-wav", type=Path, help="用已有 16 kHz 单声道 PCM16 WAV 测试")
    parser.add_argument("--wake", choices=("manual", "hardware"), default="manual",
                        help="回车启动单轮（默认）或等待硬件唤醒")
    parser.add_argument("--wake-port", help="硬件模式使用的唤醒串口")
    parser.add_argument("--vad-model", type=Path, help="硬件模式使用的 Silero ONNX 文件")
    parser.add_argument("--oled", action="store_true", help="硬件唤醒模式启用 C 版 OLED 动画")
    parser.add_argument("--continuous", action="store_true", help="启动时开启连续追问")
    parser.add_argument("--chat-db", type=Path, default=DEFAULT_DB, help="本地 SQLite 聊天档案路径")
    args = parser.parse_args()
    if args.wake == "hardware" and args.input_wav is not None:
        parser.error("--input-wav 只用于手动单轮测试")
    if (args.oled or args.continuous) and args.wake != "hardware":
        parser.error("--oled 和 --continuous 需要 --wake hardware")

    stage = "录音"
    try:
        if args.wake == "hardware":
            stage = "硬件唤醒"
            with open_archive(args.chat_db.expanduser()) as archive:
                asyncio.run(run_hardware(args, archive))
            return 0
        if args.input_wav is None:
            input("按回车开始录音并发送至讯飞云端识别…")
            frames = record_frames(args.mic, FRAME_BYTES)
        else:
            audio_path = args.input_wav.resolve()
            check_recording(audio_path)
            frames = wav_frames(audio_path, FRAME_BYTES)
            print("正在向讯飞云端流式发送 WAV…", flush=True)

        stage = "ASR"
        transcript = asyncio.run(recognize(frames, show_partial))
        if not transcript:
            raise ValueError("没有识别到文字，请重新录音")
        stage = "LLM / 云端 TTS / 播放"
        with open_archive(args.chat_db.expanduser()) as archive:
            asyncio.run(answer(transcript, args, archive, Conversation()))
    except KeyboardInterrupt:
        print("\n本轮已取消。", file=sys.stderr)
        return 130
    except ROUND_ERRORS as exc:
        print(f"{stage}失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
