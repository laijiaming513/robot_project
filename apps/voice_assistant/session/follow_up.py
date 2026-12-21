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
                print("连续 2 秒无人声，追问录音结束。", flush=True)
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
