"""C30D 串口帧协议：AA 55 | type | len | payload | crc16(LE)。

CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF），覆盖 type + len + payload。
"""

import struct

HEAD0 = 0xAA
HEAD1 = 0x55

CMD_VEL = 0x01      # 下行：vx, vy (m/s), wz (rad/s)，零值是普通速度目标
CMD_STOP = 0x02     # 下行：无 payload
CMD_ZERO = CMD_STOP
CMD_BUZZ = 0x03     # 下行：1 字节响几声
CMD_RESET_ODOM = 0x04   # 下行：无 payload
CMD_ENABLE = 0x05   # 下行：1 字节，1 使能，0 撤销使能
HEARTBEAT = 0x06    # 下行：无 payload

ODOM = 0x10         # 上行：tick, x, y, yaw, vx, vy, wz
IMU = 0x11          # 上行：tick, gx, gy, gz, ax, ay, az, reserved
STATUS = 0x12       # 上行：tick, vbat, status, overrun, crc_err, odom_reset_seq

FMT_CMD_VEL = '<fff'
FMT_CMD_BUZZ = '<B'
FMT_ODOM = '<I6f'
FMT_IMU = '<I6f4x'
FMT_STATUS = '<IfIII'
FMT_STATUS_V2 = '<IfIIIH'

PD3_ENABLE = 1 << 0
VELOCITY_VALID = 1 << 1
CALIBRATING = 1 << 2
POWER_FAULT = 1 << 4
IMU_OK = 1 << 5
ARMED = 1 << 7
BRAKING = 1 << 8
STOPPED = 1 << 9
WHEELS_OK = 1 << 10
WHEEL_FAULT_SHIFT = 11
STOP_REASON_SHIFT = 15
ESTOP_VALID = 1 << 18
ESTOP_ACTIVE = 1 << 19
LOCKED = 1 << 20
LOCAL_CONTROL = 1 << 21
ZERO_TARGET_SUPPORTED = 1 << 22

STOP_REASONS = (
    'none', 'command', 'velocity_timeout', 'heartbeat_timeout', 'pd3_off',
    'wheel_fault', 'power_fault', 'estop',
)

MAX_PAYLOAD = 32


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build(frame_type, payload=b''):
    body = bytes([frame_type, len(payload)]) + bytes(payload)
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([c & 0xFF, c >> 8])


def build_cmd_vel(vx, vy, wz):
    return build(CMD_VEL, struct.pack(FMT_CMD_VEL, float(vx), float(vy), float(wz)))


def build_buzz(times):
    return build(CMD_BUZZ, struct.pack(FMT_CMD_BUZZ, int(times) & 0xFF))


def build_zero():
    return build_stop()


def build_stop():
    return build(CMD_STOP)


def build_enable(enabled):
    return build(CMD_ENABLE, bytes([int(enabled)]))


def build_reset_odom():
    return build(CMD_RESET_ODOM)


def build_heartbeat():
    return build(HEARTBEAT)


def decode_odom(payload):
    tick, x, y, yaw, vx, vy, wz = struct.unpack(FMT_ODOM, payload)
    return dict(tick=tick, x=x, y=y, yaw=yaw, vx=vx, vy=vy, wz=wz)


def decode_imu(payload):
    tick, gx, gy, gz, ax, ay, az = struct.unpack(FMT_IMU, payload)
    return dict(tick=tick, gx=gx, gy=gy, gz=gz, ax=ax, ay=ay, az=az)


def decode_status(payload):
    if len(payload) == struct.calcsize(FMT_STATUS_V2):
        tick, vbat, status, overrun, crc_err, reset_seq = struct.unpack(FMT_STATUS_V2, payload)
    else:
        tick, vbat, status, overrun, crc_err = struct.unpack(FMT_STATUS, payload)
        reset_seq = None
    return dict(tick=tick, vbat=vbat, status=status,
                overrun=overrun, crc_err=crc_err, odom_reset_seq=reset_seq)


DECODERS = {ODOM: decode_odom, IMU: decode_imu, STATUS: decode_status}
PAYLOAD_SIZES = {
    ODOM: (struct.calcsize(FMT_ODOM),),
    IMU: (struct.calcsize(FMT_IMU),),
    STATUS: (struct.calcsize(FMT_STATUS), struct.calcsize(FMT_STATUS_V2)),
}


class Parser:
    """增量解析：喂字节，吐 (type, payload) 列表。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        buf = self.buf
        while True:
            # 找帧头
            start = buf.find(bytes([HEAD0, HEAD1]))
            if start < 0:
                # 保留最后一个字节，可能是半个帧头
                if len(buf) > 1:
                    del buf[:len(buf) - 1]
                break
            if start > 0:
                del buf[:start]
            if len(buf) < 4:
                break
            length = buf[3]
            if length > MAX_PAYLOAD:
                del buf[:1]
                self.bad += 1
                continue
            total = 6 + length
            if len(buf) < total:
                break
            body = bytes(buf[2:4 + length])
            crc = buf[4 + length] | (buf[5 + length] << 8)
            if crc16(body) == crc:
                out.append((buf[2], bytes(buf[4:4 + length])))
                del buf[:total]
            else:
                self.bad += 1
                del buf[:1]
        return out
