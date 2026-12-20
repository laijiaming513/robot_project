"""Manual ALSA capture and fixture input as PCM frames."""

import asyncio
import os
import signal
import sys
import wave


DEFAULT_MIC = "plughw:CARD=XFMDPV0018,DEV=0"
RECORD_LIMIT = 30


async def record_frames(device, frame_bytes):
    loop = asyncio.get_running_loop()
    terminal = sys.stdin.fileno()
    recorder = await asyncio.create_subprocess_exec(
        "arecord", "-q", "-D", device, "-f", "S16_LE", "-r", "16000",
        "-c", "1", "-t", "raw", "-d", str(RECORD_LIMIT),
        stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
        start_new_session=True,
    )
    stopped_by_user = False
    terminal_closed = False

    def stop_on_input():
        nonlocal stopped_by_user, terminal_closed
        data = os.read(terminal, 4096)
        if data and b"\n" not in data and b"\r" not in data:
            return
        loop.remove_reader(terminal)
        stopped_by_user = bool(data)
        terminal_closed = not data
        if recorder.returncode is None:
            try:
                recorder.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass

    try:
        loop.add_reader(terminal, stop_on_input)
        print(f"录音中，按回车结束（最长 {RECORD_LIMIT} 秒）…", flush=True)
        while True:
            try:
                frame = await recorder.stdout.readexactly(frame_bytes)
            except asyncio.IncompleteReadError as exc:
                if exc.partial:
                    yield exc.partial
                break
            yield frame
        status = await recorder.wait()
        if terminal_closed:
            raise EOFError("终端输入已关闭")
        # ALSA arecord may exit 1 after our SIGINT.
        if status != 0 and not (stopped_by_user and status == 1):
            raise ValueError(f"录音失败，arecord 退出码 {status}")
        print("录音结束，等待最终转写…", flush=True)
    finally:
        loop.remove_reader(terminal)
        if recorder.returncode is None:
            try:
                recorder.kill()
            except ProcessLookupError:
                pass
            await recorder.communicate()


async def wav_frames(path, frame_bytes):
    with wave.open(str(path), "rb") as wav:
        while frame := wav.readframes(frame_bytes // 2):
            yield frame


def check_recording(path):
    if not path.is_file():
        raise ValueError(f"找不到录音文件：{path}")
    with wave.open(str(path), "rb") as audio:
        if (audio.getnchannels(), audio.getsampwidth(), audio.getframerate()) != (1, 2, 16000):
            raise ValueError("录音应为 16 kHz、单声道、PCM16 WAV")
        frames = audio.getnframes()
        if not 1600 <= frames <= 16000 * RECORD_LIMIT:
            raise ValueError("录音长度应在 0.1 至 30 秒之间")
        pcm = audio.readframes(frames)
        if len(pcm) != frames * 2:
            raise ValueError("WAV 数据不完整")
        if not any(pcm):
            raise ValueError("录音没有采到声音，请检查麦克风")
