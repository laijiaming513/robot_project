"""Stream PCM to XFYun IAT V2.0 and assemble its revised transcript."""

import asyncio
import base64
from contextlib import aclosing
import json

from websockets import connect
from websockets.exceptions import WebSocketException

from _inference import CREDENTIAL_NAMES, credentials, encode, signed_url


ENDPOINT = "wss://iat.cn-huabei-1.xf-yun.com/v1"
FRAME_BYTES = 1280  # 40 ms of 16 kHz, mono PCM16


def packet(app_id, sequence, status, pcm):
    request = {
        "header": {"app_id": app_id, "status": status},
        "payload": {"audio": {
            "encoding": "raw", "sample_rate": 16000, "channels": 1, "bit_depth": 16,
            "seq": sequence, "status": status, "audio": encode(pcm),
        }},
    }
    if status == 0:
        request["parameter"] = {"iat": {
            "domain": "spark_asr_v2", "language": "zh_cn", "accent": "mandarin",
            "dwa": "wpgs", "bos": 60000, "eos": 60000,
            "result": {"encoding": "utf8", "compress": "raw", "format": "json"},
        }}
    return json.dumps(request)


class Transcript:
    def __init__(self):
        self.parts = {}

    def update(self, result):
        if not result.get("text"):
            return
        segment = json.loads(base64.b64decode(result["text"], validate=True))
        if segment.get("ret", 0) != 0:
            raise ValueError(f'讯飞转写结果错误码 {int(segment["ret"])}')
        if segment.get("pgs", result.get("pgs")) == "rpl":
            first, last = segment.get("rg") or result["rg"]
            self.parts = {
                seq: text for seq, text in self.parts.items() if not first <= seq <= last
            }
        self.parts[segment["sn"]] = "".join(
            word["cw"][0]["w"] for word in segment.get("ws", []) if word["cw"]
        )

    def text(self):
        return "".join(self.parts[seq] for seq in sorted(self.parts)).strip()


async def send_audio(socket, app_id, frames, ending):
    loop = asyncio.get_running_loop()
    next_send = loop.time()
    sequence = 1
    async with aclosing(frames):
        async for pcm in frames:
            await asyncio.sleep(max(0, next_send - loop.time()))
            await socket.send(packet(app_id, sequence, 0 if sequence == 1 else 1, pcm))
            sequence += 1
            next_send = max(next_send + len(pcm) / 32000, loop.time())
    if sequence == 1:
        raise ValueError("录音太短，没有采到音频")
    await asyncio.sleep(max(0, next_send - loop.time()))
    ending.set()
    await socket.send(packet(app_id, sequence, 2, b""))


async def receive_text(socket, show_partial):
    transcript = Transcript()
    previous = ""
    while True:
        message = json.loads(await socket.recv())
        header = message["header"]
        if header["code"] != 0:
            raise ValueError(f'讯飞服务错误码 {int(header["code"])}')
        transcript.update(message.get("payload", {}).get("result", {}))
        current = transcript.text()
        if header["status"] == 2:
            return current
        if current and current != previous:
            show_partial(current)
            previous = current


async def exchange(socket, app_id, frames, show_partial):
    ending = asyncio.Event()
    sender = asyncio.create_task(send_audio(socket, app_id, frames, ending))
    receiver = asyncio.create_task(receive_text(socket, show_partial))
    try:
        done, _ = await asyncio.wait((sender, receiver), return_when=asyncio.FIRST_COMPLETED)
        if receiver in done:
            receiver.result()
            if not ending.is_set():
                raise ValueError("讯飞提前结束了识别，请重新录音")
        await sender
        return await asyncio.wait_for(receiver, timeout=10)
    finally:
        for task in (sender, receiver):
            if not task.done():
                task.cancel()
        await asyncio.gather(sender, receiver, return_exceptions=True)


async def recognize(frames, show_partial, *, timeout=48, close_timeout=1):
    app_id, key, secret = credentials(*CREDENTIAL_NAMES)
    try:
        async with asyncio.timeout(timeout):
            async with connect(
                signed_url(ENDPOINT, key, secret), open_timeout=6, close_timeout=close_timeout,
            ) as socket:
                return await exchange(socket, app_id, frames, show_partial)
    except TimeoutError:
        raise ValueError("讯飞流式识别超时，请检查网络或重试") from None
    except WebSocketException as exc:
        status = getattr(exc, "status_code", None)
        detail = f"HTTP {status}" if status is not None else type(exc).__name__
        raise ValueError(f"讯飞 WebSocket 连接失败或中断（{detail}）") from None
