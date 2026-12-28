"""Wait locally for a follow-up and keep the beginning of the utterance."""

import asyncio
from collections import deque
from contextlib import aclosing

from asr.asr import FRAME_BYTES, recognize
from audio.microphone import microphone, pcm_frames
from vad.vad import NoSpeech, SpeechWindow


FOLLOW_UP_SECONDS = 6
PLAYBACK_TAIL_SECONDS = 0.55
PRE_ROLL_FRAMES = 8
AUDIO_LIMIT_BYTES = 60 * 32000


async def speech_start(frames, speech, deadline, display):
    recent = deque(maxlen=PRE_ROLL_FRAMES)
    try:
        async with asyncio.timeout_at(deadline):
            async for pcm in frames:
                recent.append(pcm)
                speech.finished(pcm)
                if display:
                    display.listening_audio(pcm, speech.voiced > 0)
                if speech.started:
                    return recent
    except TimeoutError:
        raise NoSpeech from None
    raise ValueError("等待追问时录音设备提前结束")


async def utterance(recent, frames, speech, display):
    remaining = AUDIO_LIMIT_BYTES
    for pcm in recent:
        yield pcm
        remaining -= len(pcm)
    async for pcm in frames:
        stopped = speech.finished(pcm)
        if display:
            display.listening_audio(pcm, speech.voiced > 0)
        yield pcm[:remaining]
        remaining -= len(pcm)
        if stopped or remaining <= 0:
            if display:
                display.state("think")
            if stopped:
                print(f"连续 {speech.end_silence:g} 秒无人声，录音结束。", flush=True)
            else:
                print("达到 60 秒 ASR 音频上限，追问录音结束。", flush=True)
            return
    raise ValueError("追问录音设备提前结束")


async def listen(device, detector, control, show_partial, display):
    # PipeWire may still have buffered audio after aplay exits.
    try:
        await asyncio.wait_for(control.disabled.wait(), timeout=PLAYBACK_TAIL_SECONDS)
        return None
    except TimeoutError:
        pass
    deadline = asyncio.get_running_loop().time() + FOLLOW_UP_SECONDS
    print(f"可直接追问（{FOLLOW_UP_SECONDS} 秒内开口）…", flush=True)
    if display:
        display.state("listen")
    speech = SpeechWindow(detector)
    async with microphone(device) as recorder:
        async with aclosing(pcm_frames(recorder, FRAME_BYTES)) as frames:
            onset = asyncio.create_task(speech_start(frames, speech, deadline, display))
            disabled = asyncio.create_task(control.disabled.wait())
            try:
                await asyncio.wait((onset, disabled), return_when=asyncio.FIRST_COMPLETED)
                if not control.enabled or disabled.done():
                    return None
                recent = onset.result()
            finally:
                for task in (onset, disabled):
                    task.cancel()
                await asyncio.gather(onset, disabled, return_exceptions=True)
            return await recognize(utterance(recent, frames, speech, display), show_partial,
                                   timeout=80, close_timeout=0.25)


async def listen_during_motion(device, detector, show_partial, display):
    deadline = asyncio.get_running_loop().time() + FOLLOW_UP_SECONDS
    print("运动监听已开启，可直接说「停车」。", flush=True)
    if display:
        display.state("listen")
    from nanobot_runtime.tool_routing import select_robot_tool

    exact_stop = None

    def partial(text):
        nonlocal exact_stop
        show_partial(text)
        if select_robot_tool(text) == ("stop_base", {}):
            exact_stop = text
        elif text.strip(" 。！？!?") not in ("", "停", "车"):
            exact_stop = None

    speech = SpeechWindow(detector, end_silence=0.8)
    async with microphone(device) as recorder:
        async with aclosing(pcm_frames(recorder, FRAME_BYTES)) as frames:
            recent = await speech_start(frames, speech, deadline, display)
            heard = await recognize(utterance(recent, frames, speech, display), partial,
                                    timeout=12, close_timeout=0.25)
    print(f"运动期间最终转写：{heard}", flush=True)
    if exact_stop and heard.strip(" 。！？!?") in ("", "停", "车"):
        print(f"最终转写丢字，采用本句完整的实时停车口令：{exact_stop}", flush=True)
        return exact_stop
    return heard
