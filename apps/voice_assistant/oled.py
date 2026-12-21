"""Publish voice activity to the optional local OLED process."""

import asyncio
from collections import deque
import math
import os
import socket
import time


def audio_level(pcm):
    samples = memoryview(pcm).cast("h")
    if not samples:
        return 0
    rms = math.sqrt(sum(sample * sample for sample in samples) / len(samples))
    return min(100, round(rms / 80))


class OledDisplay:
    def __init__(self):
        self.loop = asyncio.get_running_loop()
        self.address = f"\0robot-project-oled-{os.getuid()}"
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.mode = "idle"
        self.level = 0
        self.audio = deque()
        self.audio_end = 0.0
        self.timer = self.loop.call_soon(self.tick)

    def send(self):
        try:
            self.socket.sendto(f"{self.mode} {self.level}".encode("ascii"), self.address)
        except OSError:
            # Display availability must never interrupt the voice pipeline.
            pass

    def state(self, mode):
        self.mode = mode
        self.level = 0
        self.audio.clear()
        self.audio_end = 0.0
        self.send()

    def listening_audio(self, pcm, voiced):
        self.level = audio_level(pcm) if voiced else 0

    def playback_audio(self, pcm, rate):
        offset = max(self.audio_end, time.monotonic())
        size = 2 * (rate // 12)
        for start in range(0, len(pcm), size):
            block = pcm[start:start + size]
            self.audio.append((offset, audio_level(block)))
            offset += len(block) / (2 * rate)
        self.audio_end = offset

    def tick(self):
        if self.mode == "speak":
            now = time.monotonic()
            while self.audio and self.audio[0][0] <= now:
                _, self.level = self.audio.popleft()
            if now >= self.audio_end:
                self.level = 0
        if self.mode != "idle":
            self.send()
        self.timer = self.loop.call_later(1 / 12, self.tick)

    def close(self):
        self.timer.cancel()
        self.state("idle")
        self.socket.close()
