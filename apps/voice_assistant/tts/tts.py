"""Stream raw speech audio from the configured XFYun TTS voice."""

import asyncio
import base64
from contextlib import aclosing
import json

from websockets import connect
from websockets.exceptions import WebSocketException

from _inference import CREDENTIAL_NAMES, credentials, encode, signed_url


ENDPOINT = "wss://cbm01.cn-huabei-1.xf-yun.com/v1/private/mcd9m97e6"
SAMPLE_RATE = 24000
RECEIVE_TIMEOUT = 45
SEND_TIMEOUT = 8
AUDIO_FORMAT = {"encoding": "raw", "sample_rate": SAMPLE_RATE, "channels": 1, "bit_depth": 16}


def request(app_id, voice, text, sequence, status):
    frame = {
        "header": {"app_id": app_id, "status": status},
        "payload": {"text": {
            "encoding": "utf8", "compress": "raw", "format": "plain",
            "seq": sequence, "status": status, "text": encode(text.encode("utf-8")),
        }},
    }
    if status == 0:
        frame["parameter"] = {"tts": {"vcn": voice, "audio": {**AUDIO_FORMAT, "frame_size": 0}}}
    return json.dumps(frame)


async def send_frame(socket, frame):
    async with asyncio.timeout(SEND_TIMEOUT):
        await socket.send(frame)


async def send_sentences(socket, app_id, voice, first, sentences, ending):
    sequence = 1
    await send_frame(socket, request(app_id, voice, first, 0, 0))
    async for sentence in sentences:
        await send_frame(socket, request(app_id, voice, sentence, sequence, 1))
        sequence += 1
    ending.set()
    await send_frame(socket, request(app_id, voice, "", sequence, 2))


async def receive_message(socket, sender, audio_started):
    if sender.done():
        sender.result()
        return await asyncio.wait_for(socket.recv(), timeout=RECEIVE_TIMEOUT)
    receiver = asyncio.create_task(socket.recv())
    try:
        # Once playback starts, a pause while the model is still writing
        # is not evidence that the speech service stopped responding.
        done, _ = await asyncio.wait(
            (sender, receiver), return_when=asyncio.FIRST_COMPLETED,
            timeout=None if audio_started else RECEIVE_TIMEOUT,
        )
        if not done:
            raise TimeoutError
        if sender.done():
            sender.result()
        return await asyncio.wait_for(receiver, timeout=RECEIVE_TIMEOUT)
    finally:
        if not receiver.done():
            receiver.cancel()
        await asyncio.gather(receiver, return_exceptions=True)


async def stream_audio(socket, app_id, voice, first, sentences):
    ending = asyncio.Event()
    sender = asyncio.create_task(send_sentences(socket, app_id, voice, first, sentences, ending))
    next_sequence = None
    try:
        while True:
            message = json.loads(await receive_message(socket, sender, next_sequence is not None))
            header = message["header"]
            if header["code"] != 0:
                raise ValueError(f'讯飞 TTS 服务错误码 {int(header["code"])}')
            audio = message.get("payload", {}).get("audio", {})
            if audio.get("audio"):
                pcm = base64.b64decode(audio["audio"], validate=True)
                if len(pcm) % 2 or any(audio.get(k) != v for k, v in AUDIO_FORMAT.items()):
                    raise ValueError("讯飞 TTS 返回的音频格式不符合约定")
                sequence = audio["seq"]
                if next_sequence is not None and sequence != next_sequence:
                    raise ValueError("讯飞 TTS 音频分段序号不连续")
                next_sequence = sequence + 1
                yield pcm
            if header.get("status") == 2 or audio.get("status") == 2:
                if not ending.is_set():
                    raise ValueError("讯飞 TTS 在回复发送完之前结束了合成")
                await sender
                return
    finally:
        if not sender.done():
            sender.cancel()
        await asyncio.gather(sender, return_exceptions=True)


async def synthesize(sentences):
    async with aclosing(sentences):
        first = await anext(sentences, None)
        if first is None:
            raise ValueError("没有可合成的回复文字")
        app_id, api_key, secret, voice = credentials(*CREDENTIAL_NAMES, "XFYUN_TTS_VOICE")
        try:
            async with connect(
                signed_url(ENDPOINT, api_key, secret), open_timeout=6, close_timeout=1,
            ) as socket:
                async with aclosing(stream_audio(socket, app_id, voice, first, sentences)) as audio:
                    async for pcm in audio:
                        yield pcm
        except TimeoutError:
            raise ValueError("讯飞 TTS 超时，请检查网络或重试") from None
        except WebSocketException as exc:
            status = getattr(exc, "status_code", None)
            detail = f"HTTP {status}" if status is not None else type(exc).__name__
            raise ValueError(f"讯飞 TTS WebSocket 失败（{detail}）") from None
