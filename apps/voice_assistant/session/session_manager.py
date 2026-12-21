"""Short-lived prompt context and terminal controls for hardware wake mode."""

import asyncio
from collections import deque
from contextlib import contextmanager
import os
import sys
from uuid import uuid4


class Conversation:
    def __init__(self):
        self.id = uuid4().hex
        self.turns = deque(maxlen=5)

    def messages(self):
        return [
            message
            for question, answer in self.turns
            for message in ({"role": "user", "content": question},
                            {"role": "assistant", "content": answer})
        ]


class ContinuousControl:
    def __init__(self, enabled):
        self.enabled = enabled
        self.disabled = asyncio.Event()
        if not enabled:
            self.disabled.set()

    def command(self, line):
        words = line.split()
        if words in (["/continuous", "on"], ["/continuous", "off"]):
            self.enabled = words[1] == "on"
            if self.enabled:
                self.disabled.clear()
            else:
                self.disabled.set()
        elif words != ["/status"]:
            if words:
                print("调试命令：/continuous on | /continuous off | /status", flush=True)
            return
        print(f"连续对话：{'开启' if self.enabled else '关闭'}", flush=True)

    @contextmanager
    def terminal(self):
        loop = asyncio.get_running_loop()
        fd = sys.stdin.fileno()
        pending = bytearray()

        def read():
            data = os.read(fd, 4096)
            if not data:
                loop.remove_reader(fd)
                return
            pending.extend(data)
            while b"\n" in pending:
                line, _, rest = pending.partition(b"\n")
                pending[:] = rest
                self.command(line.decode("utf-8", "replace"))
            if len(pending) > 4096:
                pending.clear()

        try:
            loop.add_reader(fd, read)
        except PermissionError:
            # Headless runs may have stdin redirected to /dev/null.
            yield
            return
        try:
            yield
        finally:
            loop.remove_reader(fd)
