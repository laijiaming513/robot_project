"""Read position replies from the JetArm controller over a fixed USB port."""

import fcntl
import os
import select
import stat
import struct
import termios
import time
from pathlib import Path

PORT = "/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.1.4:1.0-port0"
HEADER = b"\xaa\x55"
BUS_SERVO = 0x05
READ_POSITION = 0x05
TIMEOUT_S = 0.20


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


class PositionReader:
    def __enter__(self):
        path = Path(PORT)
        if not path.is_symlink() or not stat.S_ISCHR(path.stat().st_mode):
            raise OSError(f"JetArm serial device unavailable: {PORT}")
        self.fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            attrs = termios.tcgetattr(self.fd)
            speed = termios.B1000000
            attrs[:6] = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0, speed, speed]
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except BaseException:
            os.close(self.fd)
            raise
        return self

    def __exit__(self, *_):
        os.close(self.fd)

    def read_position(self, servo_id):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        body = bytes((BUS_SERVO, 2, READ_POSITION, servo_id))
        frame = HEADER + body + bytes((crc8(body),))
        if os.write(self.fd, frame) != len(frame):
            raise OSError("Incomplete JetArm position query")

        deadline = time.monotonic() + TIMEOUT_S
        pending = bytearray()
        while time.monotonic() < deadline:
            ready, _, _ = select.select([self.fd], [], [], max(0, deadline - time.monotonic()))
            if not ready:
                break
            chunk = os.read(self.fd, 256)
            if not chunk:
                raise OSError("JetArm serial device disconnected")
            pending.extend(chunk)
            while pending:
                start = pending.find(HEADER)
                if start == -1:
                    pending[:] = pending[-1:] if pending[-1] == HEADER[0] else b""
                    break
                del pending[:start]
                if len(pending) < 4:
                    break
                size = pending[3] + 5
                if len(pending) < size:
                    break
                reply = pending[2:size - 1]
                if crc8(reply) != pending[size - 1]:
                    del pending[0]
                    continue
                del pending[:size]
                if len(reply) >= 7 and reply[0] == BUS_SERVO and reply[2:5] == bytes((servo_id, READ_POSITION, 0)):
                    return struct.unpack_from("<h", reply, 5)[0]
        raise TimeoutError(f"No valid position reply from JetArm servo {servo_id}")
