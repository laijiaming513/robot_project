"""K1 voice assistant with manual or hardware-triggered turns."""

import argparse
import asyncio
from contextlib import aclosing
from pathlib import Path
import subprocess
import sys
import time
import wave

from asr.asr import FRAME_BYTES, recognize
from audio.microphone import DEFAULT_MIC, check_recording, microphone, pcm_frames, record_frames, wav_frames
from audio.speaker import play_pcm
from llm.llm import DEFAULT_MODEL
from nanobot_runtime.adapter import VoiceNanobot
from nanobot_runtime.movement_routing import movement_from_text
from nanobot_runtime.tool_routing import select_robot_tool
from oled import OledDisplay
from tts.tts import SAMPLE_RATE, synthesize


ASR_AUDIO_LIMIT = 60 * 16000 * 2
ROUND_ERRORS = (OSError, EOFError, ValueError, KeyError, AttributeError, wave.Error,
                subprocess.SubprocessError)


def show_partial(text):
    print(f"实时转写：{text}", flush=True)


async def speak_reply(transcript, runtime, speaker, final_at, display=None, fixed_reply=None):
    def show_reply(reply):
        elapsed = time.monotonic() - final_at
        print(f"回复生成完成（最终转写后 {elapsed:.2f} 秒）：{reply}", flush=True)

    async def sentences():
        if fixed_reply is not None:
            show_reply(fixed_reply)
            yield fixed_reply
            return
        async with aclosing(runtime.sentences(transcript, show_reply)) as reply:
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


async def move_and_listen(segments, args, runtime, detector, display):
    from session.follow_up import listen_during_motion
    from vad.vad import NoSpeech

    move = asyncio.create_task(runtime.chat_tools.execute("move_base", {"segments": segments}))
    listen = None
    try:
        while not move.done():
            listen = asyncio.create_task(listen_during_motion(args.mic, detector, show_partial, display))
            await asyncio.wait((move, listen), return_when=asyncio.FIRST_COMPLETED)
            if move.done():
                break
            try:
                heard = listen.result()
            except NoSpeech:
                continue
            except ROUND_ERRORS as exc:
                print(f"运动期间聆听失败，正在请求停车：{exc}", flush=True)
                stopped = await runtime.chat_tools.execute("stop_base", {})
                await move
                return str(stopped)
            if select_robot_tool(heard) == ("stop_base", {}):
                print(f"运动期间停车口令：{heard}", flush=True)
                stopped = await runtime.chat_tools.execute("stop_base", {})
                await move
                return str(stopped)
        return str(move.result())
    finally:
        for task in (listen, move):
            if task is not None and not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)


async def answer(transcript, args, runtime, display=None, detector=None):
    final_at = time.monotonic()
    print(f"最终转写：{transcript}", flush=True)
    if display:
        display.state("think")
    segments = movement_from_text(transcript)
    reply = None
    if segments is not None:
        if segments:
            if detector is None:
                from vad.vad import DEFAULT_MODEL as DEFAULT_VAD_MODEL
                from vad.vad import Silero

                detector = Silero(args.vad_model or DEFAULT_VAD_MODEL)
            reply = await move_and_listen(segments, args, runtime, detector, display)
        else:
            reply = "请明确每一步的方向和距离，或者转向和角度。"
        await runtime.remember_movement(transcript, reply)
    await speak_reply(transcript, runtime, args.speaker, final_at, display, fixed_reply=reply)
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


async def watch_navigation(args, runtime, detector, display):
    from session.follow_up import listen_during_motion
    from tools.robot_status import ROBOT_REQUEST_ERRORS, request_robot
    from vad.vad import NoSpeech

    async def active():
        try:
            return await request_robot({"action": "navigation_active"}, timeout=0.3)
        except ROBOT_REQUEST_ERRORS:
            return None

    while True:
        navigation = await active()
        if navigation is None:
            await asyncio.sleep(0.2)
            continue
        await runtime.stop_dream()
        capture = asyncio.create_task(listen_during_motion(args.mic, detector, show_partial, display))
        try:
            while not capture.done() and await active() == navigation:
                await asyncio.wait((capture,), timeout=0.2)
            if not capture.done():
                continue
            heard = capture.result()
            if select_robot_tool(heard) != ("stop_base", {}):
                continue
            print(f"导航期间停车口令：{heard}", flush=True)
            try:
                status = await request_robot(
                    {"action": "stop_navigation_voice", "navigation": navigation}, timeout=2.6,
                )
            except ROBOT_REQUEST_ERRORS:
                status = None
            if status == "idle":
                continue
            reply = ("导航目标已取消，底盘已停稳。" if status == "stopped"
                     else "暂时无法确认底盘已停稳。")
            await speak_reply(heard, runtime, args.speaker, time.monotonic(), display, fixed_reply=reply)
        except NoSpeech:
            pass
        except ROUND_ERRORS as exc:
            print(f"导航期间停车监听失败：{exc}", file=sys.stderr, flush=True)
            await asyncio.sleep(0.5)
        finally:
            if not capture.done():
                capture.cancel()
            await asyncio.gather(capture, return_exceptions=True)
            if display:
                display.state("idle")


async def wait_for_wake(wake, args, runtime, detector, display):
    navigation = asyncio.create_task(watch_navigation(args, runtime, detector, display))
    try:
        await wake.wait()
    finally:
        navigation.cancel()
        await asyncio.gather(navigation, return_exceptions=True)


async def run_hardware(args, runtime):
    from kws.wake_word import DEFAULT_PORT, WAKE_WORD, HardwareWake
    from session.follow_up import listen
    from vad.vad import DEFAULT_MODEL as DEFAULT_VAD_MODEL
    from vad.vad import NoSpeech, Silero

    vad_model = args.vad_model or DEFAULT_VAD_MODEL
    if not vad_model.is_file():
        raise ValueError(f"找不到本地 Silero VAD 模型：{vad_model}")
    detector = Silero(vad_model)
    control = runtime.continuous
    with HardwareWake(args.wake_port or DEFAULT_PORT) as wake, control.terminal():
        control.command("/status")
        display = OledDisplay() if args.oled else None
        try:
            while True:
                print(f"等待硬件唤醒，请说「{WAKE_WORD}」…", flush=True)
                runtime.start_idle_dream()
                try:
                    await wait_for_wake(wake, args, runtime, detector, display)
                finally:
                    await runtime.stop_dream()
                print(f"收到硬件唤醒「{WAKE_WORD}」。", flush=True)
                if display:
                    display.state("think")
                try:
                    transcript = await listen_after_wake(args, detector, display)
                    while transcript:
                        await answer(transcript, args, runtime, display, detector)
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


async def run(args):
    from session.session_manager import ContinuousControl

    control = ContinuousControl(args.continuous) if args.wake == "hardware" else None
    async with VoiceNanobot.open(args.model, args.speaker, control) as runtime:
        if args.wake == "hardware":
            await run_hardware(args, runtime)
            return
        if args.input_wav is None:
            input("按回车开始录音并发送至讯飞云端识别…")
            frames = record_frames(args.mic, FRAME_BYTES)
        else:
            audio_path = args.input_wav.resolve()
            check_recording(audio_path)
            frames = wav_frames(audio_path, FRAME_BYTES)
            print("正在向讯飞云端流式发送 WAV…", flush=True)

        transcript = await recognize(frames, show_partial)
        if not transcript:
            raise ValueError("没有识别到文字，请重新录音")
        await answer(transcript, args, runtime)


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
    args = parser.parse_args()
    if args.wake == "hardware" and args.input_wav is not None:
        parser.error("--input-wav 只用于手动单轮测试")
    if (args.oled or args.continuous) and args.wake != "hardware":
        parser.error("--oled 和 --continuous 需要 --wake hardware")

    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\n本轮已取消。", file=sys.stderr)
        return 130
    except ROUND_ERRORS as exc:
        print(f"语音助手失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
