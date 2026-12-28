"""Publish voice activity to the optional local OLED process."""

from collections import deque
import math
import os
import socket
from threading import Event, Lock, Thread
import time


def audio_level(pcm):
    samples = memoryview(pcm).cast("h")
    if not samples:
        return 0
    rms = math.sqrt(sum(sample * sample for sample in samples) / len(samples))
    return min(100, round(rms / 80))


class OledDisplay:
    def __init__(self):
        self.address = f"\0robot-project-oled-{os.getuid()}"
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.mode = "idle"
        self.level = 0
        self.audio = deque()
        self.audio_end = 0.0
        self.lock = Lock()
        self.stopped = Event()
        self.worker = Thread(target=self.heartbeat, name="oled-heartbeat", daemon=True)
        self.worker.start()

    def send(self):
        try:
            self.socket.sendto(f"{self.mode} {self.level}".encode("ascii"), self.address)
        except OSError:
            # Display availability must never interrupt the voice pipeline.
            pass

    def state(self, mode):
        with self.lock:
            self.mode = mode
            self.level = 0
            self.audio.clear()
            self.audio_end = 0.0
            self.send()

    def listening_audio(self, pcm, voiced):
        level = audio_level(pcm) if voiced else 0
        with self.lock:
            self.level = level

    def playback_audio(self, pcm, rate):
        size = 2 * (rate // 12)
        blocks = [(len(block), audio_level(block)) for start in range(0, len(pcm), size)
                  if (block := pcm[start:start + size])]
        with self.lock:
            offset = max(self.audio_end, time.monotonic())
            for length, level in blocks:
                self.audio.append((offset, level))
                offset += length / (2 * rate)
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


    def heartbeat(self):
        while not self.stopped.wait(1 / 12):
            with self.lock:
                self.tick()

    def close(self):
        self.stopped.set()
        self.worker.join()
        self.state("idle")
        self.socket.close()
