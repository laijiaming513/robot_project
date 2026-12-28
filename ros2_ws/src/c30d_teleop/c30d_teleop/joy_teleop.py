#!/usr/bin/env python3
"""Read the C30D gamepad through evdev and control a confirmed base session."""

import fcntl
import glob
import math
import os
import struct
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt8
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool, Trigger

EV_SYN = 0x00
EV_KEY = 0x01
EV_ABS = 0x03
SYN_DROPPED = 3

ABS_X = 0x00
ABS_Y = 0x01
ABS_Z = 0x02
ABS_RZ = 0x05

# Physical labels verified on the USB wireless gamepad.
BTN_X = 0x133
BTN_L1 = 0x134
BTN_R1 = 0x135
BTN_L2 = 0x136
BTN_START = 0x139

AXIS_CENTER = 127.5
AXIS_HALF = 127.5

# riscv64 上 struct input_event = timeval(16) + u16 + u16 + s32 = 24 字节
EVENT_FMT = 'llHHi'
EVENT_SIZE = struct.calcsize(EVENT_FMT)
KEY_BITMAP_BYTES = 96  # Linux KEY_CNT = 768
EVIOCGKEY = 0x80004518 | (KEY_BITMAP_BYTES << 16)
EVIOCGABS = 0x80184540  # _IOR('E', 0x40, struct input_absinfo)
STATUS_MAX_AGE = 0.5
CONFIRM_TIMEOUT = 2.0
ZERO = (0.0, 0.0, 0.0)

DEFAULT_DEVICE = '/dev/input/by-id/usb-2563_USB_WirelessGamepad-event-joystick'


def resolve_device(path):
    """优先用参数指定路径；不存在时退回到任意 gamepad 的 by-id 软链。"""
    if os.path.exists(path):
        return path
    candidates = sorted(glob.glob('/dev/input/by-id/*event-joystick'))
    return candidates[0] if candidates else None


def normalize(value, invert=False):
    v = (AXIS_CENTER - value) / AXIS_HALF
    v = -v if invert else v
    return max(-1.0, min(1.0, v))


def deadzone(v, dz):
    if abs(v) < dz:
        return 0.0
    return math.copysign((abs(v) - dz) / (1.0 - dz), v)


def probe(path, duration):
    """不启 ROS，只打印轴与按键变化，用于确认物理方向。"""
    dev = resolve_device(path)
    if dev is None:
        print('未找到手柄设备，请确认接收器已插入')
        return 1

    fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    names = {ABS_X: 'ABS_X', ABS_Y: 'ABS_Y', ABS_Z: 'ABS_Z', ABS_RZ: 'ABS_RZ'}
    keys = {BTN_START: 'START', BTN_L1: 'L1', BTN_R1: 'R1', BTN_L2: 'L2', BTN_X: 'X'}
    print('探测 %s，%.0f 秒，请依次推动摇杆' % (dev, duration))
    start = time.monotonic()
    try:
        while time.monotonic() - start < duration:
            try:
                data = os.read(fd, EVENT_SIZE * 32)
            except BlockingIOError:
                time.sleep(0.005)
                continue
            for off in range(0, len(data) - EVENT_SIZE + 1, EVENT_SIZE):
                _, _, etype, code, value = struct.unpack(EVENT_FMT, data[off:off + EVENT_SIZE])
                if etype == EV_ABS and code in names:
                    print('[%5.1fs] %-6s %3d  -> %+.2f'
                          % (time.monotonic() - start, names[code], value,
                             normalize(value)))
                elif etype == EV_KEY and code in keys:
                    print('[%5.1fs] %s %s' % (time.monotonic() - start, keys[code],
                                              '按下' if value else '松开'))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
    print('探测结束')
    return 0


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('joy_teleop')
        defaults = {
            'device': DEFAULT_DEVICE,
            'cmd_vel_topic': '/cmd_vel_final',
            'deadzone': 0.12,
            'rate_hz': 20.0,
            'max_linear': 0.40,
            'max_lateral': 0.40,
            'max_angular': 0.80,
            'scale_init': 0.5,
            'scale_step': 0.1,
            'scale_min': 0.2,
            'scale_max': 1.0,
            'ramp_linear': 1.0,
            'ramp_angular': 2.0,
            'invert_vx': False,
            'invert_vy': False,
            'invert_wz': False,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        def param(name):
            return self.get_parameter(name).value

        self.device_path = param('device')
        self.cmd_vel_topic = param('cmd_vel_topic')
        self.deadzone_v = param('deadzone')
        self.period = 1.0 / max(1.0, param('rate_hz'))
        self.max_vx = param('max_linear')
        self.max_vy = param('max_lateral')
        self.max_wz = param('max_angular')
        self.scale = param('scale_init')
        self.scale_step = param('scale_step')
        self.scale_min = param('scale_min')
        self.scale_max = param('scale_max')
        self.ramp_v = param('ramp_linear')
        self.ramp_w = param('ramp_angular')
        self.invert = (param('invert_vx'), param('invert_vy'), param('invert_wz'))

        self.pub = None
        self.buzz_pub = self.create_publisher(UInt8, '/buzz', 10)
        self.l2_pub = self.create_publisher(UInt8, '/c30d_teleop/l2_state', 10)
        self.l2_state = 2  # 0 released, 1 pressed, 2 unknown
        self.l2_report_at = 0.0
        self.enable_client = self.create_client(SetBool, '/c30d_base/enable')
        self.stop_client = self.create_client(Trigger, '/c30d_base/stop')
        self.reset_client = self.create_client(Trigger, '/c30d_base/reset_odom')
        self.create_subscription(DiagnosticArray, '/c30d_base/status', self.on_status, 5)
        self.fd = None
        self.raw = {ABS_X: AXIS_CENTER, ABS_Y: AXIS_CENTER, ABS_Z: AXIS_CENTER}
        self.last_open_attempt = 0.0
        self.status = {}
        self.stop_reason = ''
        self.recovering_timeout = False
        self.sample_at = 0.0
        self.phase = 'idle'
        self.request = None
        self.deadline = 0.0
        self.confirm_after = 0.0
        self.disable_ack = False
        self.l2_allowed = False
        self.velocity = ZERO
        self.stop_at = None
        self.stop_request = None
        self.stop_confirm_after = None
        self.reset_request = None
        self.reset_deadline = 0.0

        self.timer = self.create_timer(self.period, self.on_timer)
        self.get_logger().info('等待 START，先将摇杆回中')

    def open_device(self):
        dev = resolve_device(self.device_path)
        if dev is None:
            return
        try:
            self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
            # Read the current axis positions, including a stick held before opening.
            for axis in self.raw:
                info = fcntl.ioctl(self.fd, EVIOCGABS + axis, bytes(24))
                self.raw[axis] = struct.unpack('6i', info)[0]
            keys = fcntl.ioctl(self.fd, EVIOCGKEY, bytes(KEY_BITMAP_BYTES))
            self.report_l2(int(bool(keys[BTN_L2 // 8] & (1 << (BTN_L2 % 8)))))
        except OSError as error:
            self.close_device()
            self.get_logger().error(f'打开手柄失败：{error}', throttle_duration_sec=3.0)
            return
        self.get_logger().info(f'手柄已连接：{dev}')

    def report_l2(self, state):
        self.l2_state = state
        self.l2_report_at = time.monotonic()
        self.l2_pub.publish(UInt8(data=state))

    def close_device(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
            self.report_l2(2)

    def read_events(self):
        try:
            data = os.read(self.fd, EVENT_SIZE * 32)
            if not data:
                raise OSError('手柄设备已关闭')
        except BlockingIOError:
            return
        except OSError:
            self.close_device()
            self.disarm('手柄已断开')
            return

        keys = []
        for _, _, etype, key, value in struct.iter_unpack(EVENT_FMT, data):
            if etype == EV_SYN and key == SYN_DROPPED:
                self.close_device()
                self.disarm('手柄输入丢帧')
                return
            if etype == EV_ABS and key in self.raw:
                self.raw[key] = value
            elif etype == EV_KEY and value in (0, 1):
                keys.append((key, value))
                if key == BTN_L2 and value != self.l2_state:
                    self.report_l2(value)

        if (BTN_START, 1) in keys:
            if self.phase == 'idle':
                self.arm()
            elif self.phase in ('enabling', 'armed'):
                self.disarm('再次按下 START')
            return
        if (self.phase != 'armed' or not self.motion_safe()
                or not self.flag('motion_enabled') or not self.flag('host_armed')):
            return

        for key, value in keys:
            if key == BTN_L2:
                if value == 0 and self.l2_allowed:
                    self.l2_allowed = False
                    self.brake(time.monotonic(), '松开 L2，已请求电气刹车')
                elif value == 1 and not self.l2_allowed:
                    if self.reset_request is None:
                        self.l2_allowed = True
                        self.get_logger().info('L2 已按住，接收摇杆速度')
                    else:
                        self.get_logger().warning('请等待里程计清零完成，再按 L2')
            elif value == 1 and key in (BTN_L1, BTN_R1):
                step = self.scale_step if key == BTN_R1 else -self.scale_step
                self.scale = round(max(self.scale_min, min(self.scale_max, self.scale + step)), 2)
                self.buzz_pub.publish(UInt8(data=1))
                self.get_logger().info(f'速度系数 {self.scale:.1f}')
            elif value == 1 and key == BTN_X:
                self.buzz_pub.publish(UInt8(data=1))
                self.request_reset()

    def request_reset(self):
        if self.reset_request is not None:
            return
        if self.l2_allowed or self.stop_at is not None or not self.stopped():
            self.get_logger().warning('请松开 L2，并等底盘确认停稳后再按 X 清零')
        elif not self.reset_client.service_is_ready():
            self.get_logger().warning('里程计清零服务暂不可用')
        else:
            self.reset_request = self.reset_client.call_async(Trigger.Request())
            self.reset_deadline = time.monotonic() + CONFIRM_TIMEOUT

    def check_reset(self, now):
        if self.reset_request is None:
            return
        if self.reset_request.done():
            reply = self.reset_request.result()
            self.reset_request = None
            if reply.success:
                self.get_logger().info(f'X 清零成功：{reply.message}')
            else:
                self.get_logger().warning(f'X 清零失败：{reply.message}')
        elif now >= self.reset_deadline:
            self.reset_client.remove_pending_request(self.reset_request)
            self.reset_request = None
            self.get_logger().warning('X 清零未收到确认')

    def on_status(self, msg):
        if not msg.status:
            return
        diag = msg.status[0]
        self.stop_reason = diag.message
        self.status = {item.key: item.value for item in diag.values}
        self.sample_at = float(self.status.get('status_sample_monotonic_s', '0'))
        if diag.level == DiagnosticStatus.STALE:
            self.sample_at = 0.0

    def fresh(self):
        return 0.0 <= time.monotonic() - self.sample_at < STATUS_MAX_AGE

    def flag(self, name):
        return self.status.get(name) == 'True'

    def stopped(self):
        return self.flag('stopped_confirmed') and self.flag('wheel_feedback_valid')

    def can_recover_timeout(self):
        return (self.flag('locked')
                and self.stop_reason in ('heartbeat_timeout', 'velocity_timeout')
                and self.stopped() and not self.flag('motion_enabled')
                and not self.flag('host_armed'))

    def motion_safe(self, *, allow_timeout_recovery=False):
        return (self.fresh() and self.flag('pd3_enable') and self.flag('wheel_feedback_valid')
                and not self.flag('local_control') and self.status.get('estop') != 'active'
                and (not self.flag('locked')
                     or (allow_timeout_recovery and self.can_recover_timeout())))

    def arm(self):
        if self.reset_request is not None:
            self.get_logger().warning('请等待里程计清零完成')
            return
        if any(self.target()):
            self.get_logger().warning('请先将摇杆回中，再按 START')
            return
        recovering = self.can_recover_timeout()
        if recovering and self.stop_reason == 'velocity_timeout' and self.l2_state != 0:
            self.get_logger().warning('请松开 L2，再按 START 恢复速度超时锁定')
            return
        if (not self.motion_safe(allow_timeout_recovery=recovering) or not self.stopped()
                or self.flag('motion_enabled') or self.flag('host_armed')):
            self.get_logger().warning('底盘未停稳、未准备好或已有控制来源')
            return
        if not self.flag('zero_velocity_target'):
            self.get_logger().warning('当前底盘固件未上报普通零速支持')
            return
        if (self.count_publishers(self.cmd_vel_topic) or not self.enable_client.service_is_ready()
                or not self.stop_client.service_is_ready()):
            self.get_logger().warning('速度话题已有发布者，或底盘使能、停车服务不可用')
            return
        self.pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)
        self.l2_allowed = False
        self.phase = 'enabling'
        self.recovering_timeout = recovering
        self.confirm_after = time.monotonic()
        self.deadline = self.confirm_after + CONFIRM_TIMEOUT
        self.request = self.enable_client.call_async(SetBool.Request(data=True))
        self.get_logger().info('已请求底盘运动使能')

    def disarm(self, reason):
        if self.phase not in ('enabling', 'armed'):
            return
        self.l2_allowed = False
        self.velocity = ZERO
        self.stop_at = None
        self.stop_confirm_after = None
        if self.stop_request is not None:
            self.stop_client.remove_pending_request(self.stop_request)
            self.stop_request = None
        if self.request is not None:
            self.enable_client.remove_pending_request(self.request)
        self.phase = 'disabling'
        self.disable_ack = False
        self.disable_retry_at = 0.0
        self.confirm_after = time.monotonic()
        self.deadline = self.confirm_after + CONFIRM_TIMEOUT
        self.request = None
        self.get_logger().info(f'{reason}，请求停车和解除使能')
        self.send_disable()

    def send_disable(self):
        if not self.disable_ack and self.request is None and self.enable_client.service_is_ready():
            self.request = self.enable_client.call_async(SetBool.Request(data=False))

    def idle(self):
        if self.request is not None:
            self.enable_client.remove_pending_request(self.request)
            self.request = None
        if self.pub is not None:
            self.destroy_publisher(self.pub)
            self.pub = None
        self.phase = 'idle'

    def check_transition(self, now):
        if self.phase == 'disabling':
            if self.request is not None and self.request.done():
                self.disable_ack = self.request.result().success
                self.request = None
                if self.disable_ack:
                    self.confirm_after = now
                else:
                    self.disable_retry_at = now + 0.25
            if (self.disable_ack and self.fresh() and self.sample_at > self.confirm_after and self.stopped()
                    and not self.flag('motion_enabled') and not self.flag('host_armed')):
                self.idle()
                self.buzz_pub.publish(UInt8(data=2))
                self.get_logger().info('底盘已确认停稳并解除使能')
            elif now >= self.deadline:
                self.idle()
                self.get_logger().error('未收到停稳和解除使能确认')
            elif now >= self.disable_retry_at:
                self.send_disable()
            return

        if self.request is not None and self.request.done():
            response = self.request.result()
            self.request = None
            if not response.success:
                self.idle()
                self.get_logger().warning(f'底盘拒绝使能：{response.message}')
                return
        if now >= self.deadline or not self.motion_safe(allow_timeout_recovery=self.recovering_timeout):
            self.disarm('使能确认超时或底盘状态失效')
        elif (self.request is None and self.sample_at > self.confirm_after and self.motion_safe()
              and self.flag('motion_enabled') and self.flag('host_armed')):
            self.phase = 'armed'
            self.publish(ZERO)
            self.buzz_pub.publish(UInt8(data=1))
            self.get_logger().info('底盘已确认运动使能，按住 L2 可行驶')

    def target(self):
        vx, vy, wz = (
            deadzone(normalize(self.raw[axis], invert), self.deadzone_v) * limit
            for axis, invert, limit in zip(
                (ABS_Y, ABS_X, ABS_Z), self.invert, (self.max_vx, self.max_vy, self.max_wz))
        )
        return vx * self.scale, vy * self.scale, wz * self.scale

    def on_timer(self):
        now = time.monotonic()
        if self.fd is None:
            if now - self.last_open_attempt >= 1.0:
                self.last_open_attempt = now
                self.open_device()
        else:
            self.read_events()

        now = time.monotonic()
        if now - self.l2_report_at >= 0.1:
            self.report_l2(self.l2_state)
        self.check_reset(now)
        if self.phase in ('enabling', 'disabling'):
            if self.phase == 'enabling' and self.has_competing_publisher():
                self.disarm('检测到其他速度发布者')
            self.check_transition(now)
        elif self.phase == 'armed':
            self.drive(now)

    def has_competing_publisher(self):
        return self.count_publishers(self.cmd_vel_topic) > 1

    def drive(self, now):
        if (not self.motion_safe() or not self.flag('motion_enabled')
                or not self.flag('host_armed') or not self.flag('zero_velocity_target')
                or self.has_competing_publisher()):
            self.disarm('底盘使能、反馈或速度控制权已失效')
            return
        if self.stop_at is not None and not self.check_brake(now):
            return
        if self.flag('velocity_neutral_required'):
            self.publish(ZERO)
            return
        if not self.l2_allowed or self.reset_request is not None:
            return
        target = self.target()
        steps = (self.ramp_v * self.period, self.ramp_v * self.period, self.ramp_w * self.period)
        self.velocity = tuple(
            goal if abs(goal - value) <= step else value + math.copysign(step, goal - value)
            for value, goal, step in zip(self.velocity, target, steps)
        )
        self.publish(self.velocity)

    def brake(self, now, message):
        self.velocity = ZERO
        if self.stop_at is not None:
            return
        if not self.stop_client.service_is_ready():
            self.disarm('停车服务暂不可用')
            return
        self.stop_at = now
        self.stop_confirm_after = None
        self.stop_request = self.stop_client.call_async(Trigger.Request())
        self.get_logger().info(message)

    def check_brake(self, now):
        if self.stop_request is not None and self.stop_request.done():
            reply = self.stop_request.result()
            self.stop_request = None
            if not reply.success:
                self.disarm('刹车指令发送失败')
                return False
            self.stop_confirm_after = now
        if (self.stop_confirm_after is not None and self.sample_at > self.stop_confirm_after
                and self.flag('braking') and self.stopped()):
            self.stop_at = None
            self.stop_confirm_after = None
            self.get_logger().info('底盘已确认停稳')
            return True
        if now - self.stop_at >= CONFIRM_TIMEOUT:
            self.disarm('停稳确认超时')
        return False

    def publish(self, velocity):
        if self.pub is not None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = velocity
            self.pub.publish(msg)

    def stop(self):
        self.timer.cancel()
        self.close_device()
        self.disarm('手柄节点退出')
        while self.phase == 'disabling' and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=self.period)
            self.check_transition(time.monotonic())


def main():
    if '--probe' in sys.argv:
        duration = 15.0
        if '--duration' in sys.argv:
            duration = float(sys.argv[sys.argv.index('--duration') + 1])
        sys.exit(probe(DEFAULT_DEVICE, duration))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
