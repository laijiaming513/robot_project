"""Read framed wake events from the iFlytek module without sending commands."""

import asyncio
import fcntl
import json
import os
import termios
import tty


DEFAULT_PORT = "/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.3.1:1.0-port0"
WAKE_WORD = "你好米奇"
WAKE_PINYIN = "ni2 hao3 mi3 qi2"
MAGIC = b"\xa5\x01"


def wake_words(buffer):
    while True:
        start = buffer.find(MAGIC)
        if start < 0:
            buffer[:] = MAGIC[:1] if buffer.endswith(MAGIC[:1]) else b""
            return
        del buffer[:start]
        if len(buffer) < 7:
            return
        length = int.from_bytes(buffer[3:5], "little")
        if length > 8192:
            del buffer[0]
            continue
        total = length + 8
        if len(buffer) < total:
            return
        if sum(buffer[:total]) & 255:
            del buffer[0]
            continue
        kind, payload = buffer[2], bytes(buffer[7:total - 1])
        del buffer[:total]
        if kind != 4:
            continue
        try:
            message = json.loads(payload)
            content = message.get("content", {})
            if message.get("type") == "aiui_event" and content.get("eventType") == 4:
                yield content.get("result")
        except (ValueError, AttributeError):
            continue


class HardwareWake:
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()
        self.pending = None
        self.error = None

    def __enter__(self):
        self.loop = asyncio.get_running_loop()
        self.fd = os.open(self.port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        original = None
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            original = termios.tcgetattr(self.fd)
            tty.setraw(self.fd)
            config = termios.tcgetattr(self.fd)
            config[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS | termios.HUPCL)
            config[2] |= termios.CLOCAL | termios.CREAD
            config[4] = config[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, config)
            self.loop.add_reader(self.fd, self.read)
        except BaseException:
            try:
                if original is not None:
                    termios.tcsetattr(self.fd, termios.TCSANOW, original)
            finally:
                os.close(self.fd)
            raise
        self.original = original
        return self

    def read(self):
        try:
            while True:
                data = os.read(self.fd, 4096)
                if not data:
                    raise OSError("硬件唤醒串口已断开")
                self.buffer.extend(data)
                for word in wake_words(self.buffer):
                    if word in (WAKE_PINYIN, WAKE_WORD) and self.pending and not self.pending.done():
                        self.pending.set_result(word)
        except BlockingIOError:
            pass
        except OSError as exc:
            self.error = exc
            self.loop.remove_reader(self.fd)
            if self.pending and not self.pending.done():
                self.pending.set_exception(exc)

    async def wait(self):
        if self.error is None:
            self.read()
        if self.error is not None:
            raise self.error
        # Drop any partial frame left over from the preceding active turn.
        self.buffer.clear()
        self.pending = self.loop.create_future()
        try:
            return await self.pending
        finally:
            self.pending = None

    def __exit__(self, *exc):
        self.loop.remove_reader(self.fd)
        try:
            if self.error is None:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        finally:
            os.close(self.fd)
