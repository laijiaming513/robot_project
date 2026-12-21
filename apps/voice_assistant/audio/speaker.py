"""Stream mono PCM16 audio to the selected PipeWire output."""

import asyncio
from contextlib import aclosing
import os


async def play_pcm(frames, rate, speaker, on_start, *, on_audio=None):
    player = None
    env = os.environ.copy()
    if speaker:
        env["PIPEWIRE_NODE"] = speaker
    try:
        async with aclosing(frames):
            async for pcm in frames:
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
                await player.stdin.drain()
        if player is None:
            raise ValueError("讯飞 TTS 没有返回音频")
        player.stdin.close()
        status = await asyncio.wait_for(player.wait(), timeout=60)
        if status != 0:
            raise ValueError(f"PipeWire 播放失败，退出码 {status}")
    except TimeoutError:
        raise ValueError("等待扬声器播放结束超时") from None
    finally:
        if player is not None and player.returncode is None:
            try:
                player.kill()
            except ProcessLookupError:
                pass
            await player.wait()

