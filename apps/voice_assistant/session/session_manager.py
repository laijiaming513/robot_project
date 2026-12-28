"""Terminal controls for continuous follow-up."""

import asyncio
from contextlib import contextmanager
import os
import sys


class ContinuousControl:
    def __init__(self, enabled):
        self.enabled = enabled
        self.disabled = asyncio.Event()
        if not enabled:
            self.disabled.set()

    def set_enabled(self, enabled):
        self.enabled = enabled
        if enabled:
            self.disabled.clear()
        else:
            self.disabled.set()

    def command(self, line):
        words = line.split()
        if words in (["/continuous", "on"], ["/continuous", "off"]):
            self.set_enabled(words[1] == "on")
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
