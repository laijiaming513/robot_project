"""Bridge TTS and PipeWire with independently supervised tasks."""

import asyncio
from contextlib import aclosing
import os

PCM_QUEUE_SIZE = 12
PLAYBACK_DRAIN_TIMEOUT = 10
PLAYBACK_FINISH_TIMEOUT = 60
END_OF_AUDIO = object()


async def queue_audio(frames, queue):
    async with aclosing(frames):
        async for pcm in frames:
            await queue.put(pcm)
    await queue.put(END_OF_AUDIO)


async def playback(queue, rate, speaker, on_start, on_audio):
    player = None
    env = os.environ.copy()
    if speaker:
        env["PIPEWIRE_NODE"] = speaker
    try:
        while (pcm := await queue.get()) is not END_OF_AUDIO:
            starting = player is None
            if starting:
                player = await asyncio.create_subprocess_exec(
                    "aplay", "-q", "-D", "pipewire", "-t", "raw",
                    "-f", "S16_LE", "-c", "1", "-r", str(rate),
                    stdin=asyncio.subprocess.PIPE, env=env,
                )
            player.stdin.write(pcm)
            if starting:
                on_start()
            if on_audio is not None:
                on_audio(pcm, rate)
            try:
                async with asyncio.timeout(PLAYBACK_DRAIN_TIMEOUT):
                    await player.stdin.drain()
            except TimeoutError:
                raise ValueError("向扬声器发送音频超时") from None
        if player is None:
            raise ValueError("讯飞 TTS 没有返回音频")
        player.stdin.close()
        try:
            status = await asyncio.wait_for(player.wait(), timeout=PLAYBACK_FINISH_TIMEOUT)
        except TimeoutError:
            raise ValueError("等待扬声器播放结束超时") from None
        if status != 0:
            raise ValueError(f"PipeWire 播放失败，退出码 {status}")
    finally:
        if player is not None and player.returncode is None:
            try:
                player.kill()
            except ProcessLookupError:
                pass
            await player.wait()


async def play_pcm(frames, rate, speaker, on_start, *, on_audio=None):
    queue = asyncio.Queue(maxsize=PCM_QUEUE_SIZE)
    producer = asyncio.create_task(queue_audio(frames, queue))
    player = asyncio.create_task(playback(queue, rate, speaker, on_start, on_audio))
    tasks = (producer, player)
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_EXCEPTION)
        for task in tasks:
            if task.done():
                task.result()
    finally:
        for task in tasks:
            if not task.done():
                task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
