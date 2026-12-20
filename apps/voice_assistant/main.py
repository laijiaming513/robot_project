"""K1 single-turn voice assistant with streaming speech recognition."""

import argparse
import asyncio
from contextlib import aclosing
from pathlib import Path
import subprocess
import sys
import time
import wave

from asr.asr import FRAME_BYTES, recognize
from audio.microphone import DEFAULT_MIC, check_recording, record_frames, wav_frames
from audio.speaker import play_pcm
from llm.llm import DEFAULT_MODEL, reply_sentences
from tts.tts import SAMPLE_RATE, synthesize


async def speak_reply(transcript, model, speaker, final_at):
    def show_reply(reply):
        elapsed = time.monotonic() - final_at
        print(f"模型回复完成（最终转写后 {elapsed:.2f} 秒）：{reply}", flush=True)

    async def sentences():
        async with aclosing(reply_sentences(transcript, model, show_reply)) as reply:
            async for sentence in reply:
                elapsed = time.monotonic() - final_at
                print(f"分句就绪（最终转写后 {elapsed:.2f} 秒）：{sentence}", flush=True)
                yield sentence

    def show_playback():
        elapsed = time.monotonic() - final_at
        print(f"收到首段音频，开始播放（最终转写后 {elapsed:.2f} 秒）。", flush=True)

    await play_pcm(synthesize(sentences()), SAMPLE_RATE, speaker, show_playback)


def main():
    parser = argparse.ArgumentParser(description="K1 单轮语音助手（讯飞云端流式识别与播报）")
    parser.add_argument("--mic", default=DEFAULT_MIC, help="ALSA 录音设备（默认讯飞 USB）")
    parser.add_argument("--speaker", help="PipeWire 输出节点名（默认跟随系统）")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="本机 Ollama 模型名")
    parser.add_argument("--input-wav", type=Path, help="用已有 16 kHz 单声道 PCM16 WAV 测试")
    args = parser.parse_args()

    stage = "录音"
    try:
        if args.input_wav is None:
            input("按回车开始录音并发送至讯飞云端识别…")
            frames = record_frames(args.mic, FRAME_BYTES)
        else:
            audio_path = args.input_wav.resolve()
            check_recording(audio_path)
            frames = wav_frames(audio_path, FRAME_BYTES)
            print("正在向讯飞云端流式发送 WAV…", flush=True)

        stage = "ASR"
        transcript = asyncio.run(recognize(
            frames, lambda text: print(f"实时转写：{text}", flush=True),
        ))
        if not transcript:
            raise ValueError("没有识别到文字，请重新录音")
        final_at = time.monotonic()
        print(f"最终转写：{transcript}", flush=True)

        stage = "LLM / 云端 TTS / 播放"
        asyncio.run(speak_reply(transcript, args.model, args.speaker, final_at))
        print("本轮播放结束。", flush=True)
    except KeyboardInterrupt:
        print("\n本轮已取消。", file=sys.stderr)
        return 130
    except (OSError, EOFError, ValueError, KeyError, AttributeError, wave.Error,
            subprocess.SubprocessError) as exc:
        print(f"{stage}失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
