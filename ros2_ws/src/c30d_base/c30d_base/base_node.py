#!/usr/bin/env python3
"""C30D 底盘 ROS 2 节点：USART3 -> /odom /imu/data_raw /battery_state。

链路（460800 8N1，板上 CH9102F，主机侧通常是 /dev/ttyACM0）：
    收  ODOM   50 Hz  -> /odom + TF odom->base_link
    收  IMU   100 Hz  -> /imu/data_raw
    收  STATUS 20 Hz  -> 底盘状态和 /battery_state
    发  CMD_VEL       <- /cmd_vel_final（只发新速度）
    发  CMD_BUZZ      <- /buzz (std_msgs/UInt8，START 1 声 / STOP 2 声)

单位全部是 ROS 原生：m、m/s、rad、rad/s、m/s2。

ODOM 使用四轮编码器。IMU 发布 imu_link 坐标系中的三轴角速度和加速度。
"""

import glob
import math
import os
import select
import termios
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Float32, UInt8
from std_srvs.srv import SetBool, Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import protocol
from .gyro_bias import GyroBias

BAUD_TABLE = {460800: termios.B460800, 115200: termios.B115200}
HEARTBEAT_PERIOD = 0.050
RESET_ODOM_TIMEOUT = 0.5


class SerialPort:
    """最小串口封装：raw 8N1、非阻塞，零第三方依赖。"""

    def __init__(self, path, baud):
        if baud not in BAUD_TABLE:
            raise ValueError('unsupported baud %s' % baud)
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        attrs[3] = 0
        attrs[4] = BAUD_TABLE[baud]
        attrs[5] = BAUD_TABLE[baud]
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.disconnect_events = select.poll()
        self.disconnect_events.register(self.fd, select.POLLHUP | select.POLLERR)

    def read(self, size=1024):
        try:
            data = os.read(self.fd, size)
        except BlockingIOError:
            data = b''
        if not data and self.disconnect_events.poll(0):
            raise OSError('串口已断开')
        return data

    def write(self, data):
        try:
            return os.write(self.fd, data) == len(data)
        except OSError:
            return False

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


C30D_USB_IDS = ('1a86', '55d4')      # CH9102F on the C30D USART3 port


def usb_ids(path):
    """从 sysfs 读出该 tty 对应的 USB VID/PID，读不到返回 None。"""
    try:
        dev = os.path.realpath('/sys/class/tty/%s/device' % os.path.basename(path))
        parent = os.path.dirname(dev)
        with open(os.path.join(parent, 'idVendor')) as f:
            vid = f.read().strip().lower()
        with open(os.path.join(parent, 'idProduct')) as f:
            pid = f.read().strip().lower()
        return vid, pid
    except OSError:
        return None


def probe_port(path, baud, duration=0.25):
    """打开候选串口读一小段，确认里面有合法帧。"""
    try:
        port = SerialPort(path, baud)
    except OSError:
        return False
    parser = protocol.Parser()
    deadline = time.monotonic() + duration
    try:
        while time.monotonic() < deadline:
            data = port.read()
            if data:
                for frame_type, payload in parser.feed(data):
                    if len(payload) in protocol.PAYLOAD_SIZES.get(frame_type, ()):
                        return True
            time.sleep(0.005)
    except OSError:
        return False
    finally:
        port.close()
    return False


def yaw_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class C30DBase(Node):

    def __init__(self):
        super().__init__('c30d_base')

        self.declare_parameter('port', 'auto')
        self.declare_parameter('baud', 460800)
        self.declare_parameter('max_linear', 0.50)
        self.declare_parameter('max_angular', 0.80)
        self.declare_parameter('cmd_rate_hz', 50.0)
        self.declare_parameter('watchdog_ms', 250.0)
        self.declare_parameter('link_timeout_ms', 200.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('imu_x', -0.08)
        self.declare_parameter('imu_y', -0.025)
        self.declare_parameter('imu_z', 0.10)
        self.declare_parameter('imu_roll', 0.0)
        self.declare_parameter('imu_pitch', 0.0)
        self.declare_parameter('imu_yaw', -1.5708)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_final')
        self.declare_parameter('buzz_topic', '/buzz')

        self.port_name = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        cmd_rate = max(1.0, float(self.get_parameter('cmd_rate_hz').value))
        self.cmd_period = 1.0 / cmd_rate
        self.watchdog_s = max(0.05, float(self.get_parameter('watchdog_ms').value) / 1000.0)
        self.link_timeout = max(0.05, float(self.get_parameter('link_timeout_ms').value) / 1000.0)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.port = None
        self.parser = protocol.Parser()
        self.last_open_try = 0.0
        self.last_cmd_tx = 0.0
        self.last_diag = 0.0
        self.offline_logged = False

        self.status = None
        self.last_status_at = 0.0
        self.last_battery_at = 0.0
        self.enable_requested_at = None
        self.host_armed = False
        self.next_heartbeat_at = 0.0
        self.needs_neutral = True
        self.waiting_for_stop = False
        self.pending_velocity = None
        self.cmd_stamp = 0.0
        self.motion_stream = False
        self.reset_future = None
        self.reset_seq_before = None
        self.reset_deadline_at = 0.0

        self.frames = {protocol.ODOM: 0, protocol.IMU: 0, protocol.STATUS: 0}
        self.imu_wanted = False
        self.corrected_wanted = False
        self.gyro_bias = GyroBias()
        self.l2_state = 2
        self.l2_at = None
        self.wheel_still_at = None
        self.nonzero_cmd_at = None
        self.odom_skip = False
        self.prof_ticks = 0
        self.prof_parse = 0.0
        self.prof_total = 0.0
        self.bad_before = 0
        self.offset_samples = []

        self.pub_odom = self.create_publisher(Odometry, 'odom', 20)
        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 20)
        self.pub_imu_corrected = self.create_publisher(Imu, 'imu/data_corrected', 20)
        self.pub_batt = self.create_publisher(BatteryState, 'battery_state', 5)
        self.pub_status = self.create_publisher(DiagnosticArray, '~/status', 5)
        # 兼容旧网页面板（mecanum_nav/map_web_view 订阅 Float32 /battery_voltage）
        self.pub_batt_v = self.create_publisher(Float32, 'battery_voltage', 5)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_static_imu_tf()

        self.create_subscription(Twist, str(self.get_parameter('cmd_vel_topic').value),
                                 self.on_cmd_vel, 1)
        self.create_subscription(UInt8, str(self.get_parameter('buzz_topic').value),
                                 self.on_buzz, 10)
        self.create_subscription(UInt8, '/c30d_teleop/l2_state', self.on_l2_state, 10)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_service(Trigger, '~/stop', self.on_stop)
        self.reset_callback_group = ReentrantCallbackGroup()
        self.create_service(Trigger, '~/reset_odom', self.on_reset_odom,
                            callback_group=self.reset_callback_group)

        self.create_timer(0.02, self.on_timer)  # 50Hz：CMD_VEL 需要 50Hz，执行器开销减半
        self.create_timer(0.1, self.publish_status)
        self.get_logger().info('C30D 底盘节点启动：port=%s baud=%d' % (self.port_name, self.baud))

    # ---------- TF ----------

    def publish_static_imu_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = self.imu_frame
        t.transform.translation.x = float(self.get_parameter('imu_x').value)
        t.transform.translation.y = float(self.get_parameter('imu_y').value)
        t.transform.translation.z = float(self.get_parameter('imu_z').value)
        roll = float(self.get_parameter('imu_roll').value)
        pitch = float(self.get_parameter('imu_pitch').value)
        yaw = float(self.get_parameter('imu_yaw').value)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        t.transform.rotation.w = cr * cp * cy + sr * sp * sy
        t.transform.rotation.x = sr * cp * cy - cr * sp * sy
        t.transform.rotation.y = cr * sp * cy + sr * cp * sy
        t.transform.rotation.z = cr * cp * sy - sr * sp * cy
        self.static_tf.sendTransform(t)

    # ---------- 订阅 ----------

    def on_l2_state(self, msg):
        now = time.monotonic()
        if self.l2_at is None or now - self.l2_at >= .35 or msg.data != 0:
            self.gyro_bias.freeze()
        self.l2_state = msg.data
        self.l2_at = now

    def bias_input_still(self, now):
        return (self.l2_state == 0 and self.l2_at is not None and now - self.l2_at < .35
                and self.wheel_still_at is not None and now - self.wheel_still_at < .12
                and (self.nonzero_cmd_at is None or now - self.nonzero_cmd_at >= self.watchdog_s)
                and self.enable_requested_at is None and self.status_is_fresh(now))

    def on_cmd_vel(self, msg):
        now = time.monotonic()
        if any((msg.linear.x, msg.linear.y, msg.angular.z)):
            self.nonzero_cmd_at = now
            self.gyro_bias.freeze()
        if self.reset_future is not None or not self.host_armed or not self.status_is_fresh(now):
            return
        if ((self.motion_stream or self.pending_velocity is not None) and
                now - self.cmd_stamp >= self.watchdog_s):
            self.request_stop()
            return
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(value) for value in velocity):
            return
        limits = (self.max_linear, self.max_linear, self.max_angular)
        velocity = tuple(max(-limit, min(limit, value))
                         for value, limit in zip(velocity, limits))
        zero_target = not any(velocity)
        if self.needs_neutral:
            if zero_target:
                self.needs_neutral = False
            return
        if self.waiting_for_stop:
            return
        # A neutral handshake or an already idle controller needs no new stream.
        if zero_target and not self.motion_stream and self.pending_velocity is None:
            return
        self.pending_velocity = velocity
        self.cmd_stamp = now

    def on_buzz(self, msg):
        times = int(msg.data)
        if 1 <= times <= 5 and self.port is not None:
            self.write_frame(protocol.build_buzz(times))

    def on_enable(self, request, response):
        now = time.monotonic()
        if not request.data:
            response.success = self.end_session()
            response.message = '已发送停车和撤销使能' if response.success else '串口不可写'
        elif not self.status_is_fresh(now):
            response.success = False
            response.message = '等待新版 C30D STATUS'
        elif self.reset_future is not None:
            response.success = False
            response.message = '等待底盘完成里程计清零'
        elif self.host_armed or self.enable_requested_at is not None:
            response.success = False
            response.message = '已使能或正在等待底盘确认'
        else:
            flags = self.status['status']
            required = protocol.PD3_ENABLE | protocol.STOPPED | protocol.WHEELS_OK
            blocked = (protocol.ARMED | protocol.LOCAL_CONTROL |
                       protocol.CALIBRATING | protocol.POWER_FAULT)
            estop = protocol.ESTOP_VALID | protocol.ESTOP_ACTIVE
            if flags & required != required or flags & blocked or flags & estop == estop:
                response.success = False
                response.message = '底盘未停稳、使能条件未满足或已有控制来源'
            else:
                self.clear_command()
                self.needs_neutral = True
                response.success = self.write_frame(protocol.build_enable(True))
                if response.success:
                    self.enable_requested_at = now
                response.message = '使能请求已发送，等待底盘确认' if response.success else '串口不可写'
        return response

    def on_stop(self, request, response):
        response.success = self.request_stop()
        response.message = '已发送停车，等待底盘停稳' if response.success else '串口不可写'
        return response

    async def on_reset_odom(self, request, response):
        now = time.monotonic()
        required = protocol.STOPPED | protocol.WHEELS_OK
        if self.reset_future is not None:
            response.message = '已有清零请求正在等待确认'
        elif not self.status_is_fresh(now):
            response.message = '等待新版 C30D STATUS'
        elif (self.status['status'] & required != required or self.motion_stream or
              self.pending_velocity is not None or self.enable_requested_at is not None):
            response.message = '底盘停稳后才能清零'
        elif not self.write_frame(protocol.build_reset_odom()):
            response.message = '串口不可写'
        else:
            self.reset_seq_before = self.status['odom_reset_seq']
            self.reset_deadline_at = now + RESET_ODOM_TIMEOUT
            self.reset_future = Future(executor=self.executor)
            response.success, response.message = await self.reset_future
        return response

    def finish_odom_reset(self, success, message):
        future = self.reset_future
        if future is not None:
            self.reset_future = None
            future.set_result((success, message))

    def clear_command(self):
        self.pending_velocity = None
        self.motion_stream = False

    def request_stop(self):
        self.clear_command()
        self.needs_neutral = True
        self.waiting_for_stop = True
        return self.write_frame(protocol.build_stop())

    def forget_session(self):
        self.clear_command()
        self.enable_requested_at = None
        self.host_armed = False
        self.needs_neutral = True
        self.waiting_for_stop = False

    def end_session(self):
        self.forget_session()
        return self.write_frame(protocol.build_stop() + protocol.build_enable(False))

    def status_is_fresh(self, now):
        return (self.port is not None and self.status is not None and
                self.status['odom_reset_seq'] is not None and
                now - self.last_status_at < self.link_timeout)

    def write_frame(self, frame):
        if self.port is None:
            return False
        if self.port.write(frame):
            return True
        self.disconnect_port('串口写失败，撤销运动会话并重连')
        return False

    def disconnect_port(self, message):
        self.get_logger().warn(message)
        self.port.close()
        self.port = None
        self.status = None
        self.finish_odom_reset(False, '串口断开，无法确认清零')
        self.forget_session()

    # ---------- 串口 ----------

    def try_open(self):
        now = time.monotonic()
        if now - self.last_open_try < 2.0:
            return
        self.last_open_try = now

        candidates = []
        if self.port_name != 'auto':
            candidates.append(self.port_name)
        else:
            # 先按 USB VID:PID 精确命中，避免去读别的串口（IMU、雷达）
            for path in sorted(glob.glob('/dev/ttyACM*')) + sorted(glob.glob('/dev/ttyUSB*')):
                if usb_ids(path) == C30D_USB_IDS:
                    candidates.append(path)
            if not candidates:
                candidates = sorted(glob.glob('/dev/ttyACM*'))

        for path in candidates:
            if probe_port(path, self.baud):
                try:
                    self.port = SerialPort(path, self.baud)
                except OSError as exc:
                    self.get_logger().warn('打开 %s 失败: %s' % (path, exc))
                    continue
                self.parser = protocol.Parser()
                self.status = None
                self.wheel_still_at = None
                self.gyro_bias = GyroBias()
                self.last_battery_at = 0.0
                self.forget_session()
                self.offline_logged = False
                self.get_logger().info('已连接 %s @ %d' % (path, self.baud))
                return

        if not self.offline_logged:
            self.get_logger().warn('等待 C30D：没找到可用串口（会每秒重试）')
            self.offline_logged = True

    # ---------- 上行处理 ----------

    def handle_frame(self, frame_type, payload):
        if len(payload) not in protocol.PAYLOAD_SIZES.get(frame_type, ()):
            return
        now = self.get_clock().now().to_msg()
        now_s = time.monotonic()

        if frame_type == protocol.ODOM:
            d = protocol.decode_odom(payload)
            if math.hypot(d['vx'], d['vy']) <= .001 and abs(d['wz']) <= .001:
                self.wheel_still_at = now_s
            else:
                self.wheel_still_at = None
                self.gyro_bias.freeze()
            self.publish_odom(d, now)          # odom + TF 均为 50 Hz
            self.note_offset(d['tick'], now_s)
        elif frame_type == protocol.IMU:
            d = protocol.decode_imu(payload)
            if self.bias_input_still(now_s):
                self.gyro_bias.observe(d['tick'], d['gz'])
            else:
                self.gyro_bias.freeze()
            if self.imu_wanted or self.corrected_wanted:
                self.publish_imu(d, now)
        elif frame_type == protocol.STATUS:
            d = protocol.decode_status(payload)
            self.handle_status(d, now_s)
            if now_s - self.last_battery_at >= 0.5:
                self.last_battery_at = now_s
                self.publish_battery(d, now)
        self.frames[frame_type] = self.frames.get(frame_type, 0) + 1

    def handle_status(self, status, now):
        previous = self.status
        if previous is not None:
            elapsed = (status['tick'] - previous['tick']) & 0xffffffff
            if elapsed == 0:
                return
            if elapsed >= 0x80000000:
                self.get_logger().warn('检测到 C30D 重启，清除旧使能')
                self.gyro_bias = GyroBias()
                self.wheel_still_at = None
                self.finish_odom_reset(False, '底盘重启，无法确认清零')
                self.forget_session()
                previous = None
        self.status = status
        self.last_status_at = now
        self.gyro_bias.update_status(status['status'])

        if status['odom_reset_seq'] is None:
            self.finish_odom_reset(False, 'STATUS 无清零序号')
            if self.host_armed or self.enable_requested_at is not None:
                self.end_session()
            return

        reset_seq = status['odom_reset_seq']
        if previous is not None and previous['odom_reset_seq'] not in (None, reset_seq):
            self.get_logger().info(f'底盘里程计已清零，序号 {reset_seq}')
        if (self.reset_future is not None and now < self.reset_deadline_at and
                reset_seq != self.reset_seq_before):
            self.finish_odom_reset(True, f'底盘已确认清零，序号 {reset_seq}')

        flags = status['status']
        if flags & protocol.ARMED and not flags & protocol.LOCAL_CONTROL:
            if self.enable_requested_at is not None:
                self.enable_requested_at = None
                self.host_armed = True
                self.next_heartbeat_at = now
                self.get_logger().info('C30D 已使能，等待零速指令后接受新速度')
            elif not self.host_armed:
                # A new driver process must never inherit the previous session.
                self.write_frame(protocol.build_enable(False))
        elif self.host_armed:
            self.forget_session()
            self.get_logger().warn('C30D 运动使能已撤销')

        if (flags & protocol.BRAKING and flags & protocol.STOPPED and
                flags & protocol.WHEELS_OK):
            self.waiting_for_stop = False

    def note_offset(self, tick_ms, host_s):
        self.offset_samples.append(host_s - tick_ms / 1000.0)
        if len(self.offset_samples) > 50:
            self.offset_samples.pop(0)

    def publish_odom(self, d, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = d['x']
        msg.pose.pose.position.y = d['y']
        msg.pose.pose.orientation = yaw_quaternion(d['yaw'])
        msg.twist.twist.linear.x = d['vx']
        msg.twist.twist.linear.y = d['vy']
        msg.twist.twist.angular.z = d['wz']
        msg.pose.covariance[0] = 0.01
        msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.02
        msg.twist.covariance[0] = 0.01
        msg.twist.covariance[7] = 0.01
        msg.twist.covariance[35] = 0.02
        self.pub_odom.publish(msg)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = d['x']
            t.transform.translation.y = d['y']
            t.transform.translation.z = 0.0
            t.transform.rotation = yaw_quaternion(d['yaw'])
            self.tf_broadcaster.sendTransform(t)

    def publish_imu(self, d, stamp):
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = d['gx']
        msg.angular_velocity.y = d['gy']
        msg.angular_velocity.z = d['gz']
        msg.angular_velocity_covariance[0] = 1e-4
        msg.angular_velocity_covariance[4] = 1e-4
        msg.angular_velocity_covariance[8] = 1e-4
        msg.linear_acceleration.x = d['ax']
        msg.linear_acceleration.y = d['ay']
        msg.linear_acceleration.z = d['az']
        msg.linear_acceleration_covariance[0] = 1e-2
        msg.linear_acceleration_covariance[4] = 1e-2
        msg.linear_acceleration_covariance[8] = 1e-2
        if self.imu_wanted:
            self.pub_imu.publish(msg)
        if self.corrected_wanted:
            if self.gyro_bias.bias is not None:
                msg.angular_velocity.z -= self.gyro_bias.bias
            self.pub_imu_corrected.publish(msg)

    def publish_battery(self, d, stamp):
        msg = BatteryState()
        msg.header.stamp = stamp
        msg.voltage = d['vbat']
        msg.present = True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub_batt.publish(msg)
        self.pub_batt_v.publish(Float32(data=float(d['vbat'])))

    # ---------- 主循环 ----------

    def on_timer(self):
        _t0 = time.monotonic()
        self.prof_ticks += 1
        now = _t0

        if self.reset_future is not None:
            if not self.status_is_fresh(now):
                self.finish_odom_reset(False, '底盘状态失效，无法确认清零')
            elif now >= self.reset_deadline_at:
                self.finish_odom_reset(False, '清零序号未更新')

        if self.port is None:
            self.try_open()
        else:
            if ((self.host_armed and not self.status_is_fresh(now)) or
                    (self.enable_requested_at is not None and
                     now - self.enable_requested_at >= self.link_timeout)):
                self.get_logger().warn('底盘状态或使能确认超时，撤销本次运动会话')
                self.end_session()
            if self.port is None:
                return
            try:
                data = self.port.read()
            except OSError:
                self.disconnect_port('串口读失败，撤销运动会话并重连')
                return
            if data:
                bad_before = self.parser.bad
                _tp = time.monotonic()
                for frame_type, payload in self.parser.feed(data):
                    self.handle_frame(frame_type, payload)
                    if self.port is None:
                        break
                self.prof_parse += time.monotonic() - _tp
                if self.parser.bad != bad_before:
                    self.bad_before = self.parser.bad

        now = time.monotonic()
        if self.host_armed and self.status_is_fresh(now) and now >= self.next_heartbeat_at:
            self.next_heartbeat_at += HEARTBEAT_PERIOD
            if self.next_heartbeat_at <= now:
                self.next_heartbeat_at = now + HEARTBEAT_PERIOD
            self.write_frame(protocol.build_heartbeat())

        if now - self.last_cmd_tx >= self.cmd_period:
            self.last_cmd_tx = now
            self.send_command(now)

        self.prof_total += time.monotonic() - _t0

        if now - self.last_diag >= 1.0:
            self.last_diag = now
            self.log_diagnostics()

    def send_command(self, now):
        if not self.host_armed or not self.status_is_fresh(now):
            return
        if self.motion_stream or self.pending_velocity is not None:
            if now - self.cmd_stamp >= self.watchdog_s:
                self.request_stop()
                return
        if self.pending_velocity is not None:
            velocity = self.pending_velocity
            self.pending_velocity = None
            self.motion_stream = self.write_frame(protocol.build_cmd_vel(*velocity))

    def publish_status(self):
        now = time.monotonic()
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        diag = DiagnosticStatus(name='C30D 底盘状态', hardware_id='C30D')
        if self.status_is_fresh(now):
            status = self.status
            flags = status['status']
            stopped = bool(flags & protocol.STOPPED and flags & protocol.WHEELS_OK)
            reason = protocol.STOP_REASONS[(flags >> protocol.STOP_REASON_SHIFT) & 7]
            estop = 'unknown'
            if flags & protocol.ESTOP_VALID:
                estop = 'active' if flags & protocol.ESTOP_ACTIVE else 'released'
            diag.level = (DiagnosticStatus.WARN if flags & (protocol.LOCKED | protocol.POWER_FAULT)
                          else DiagnosticStatus.OK)
            diag.message = reason
            fields = {
                'pd3_enable': bool(flags & protocol.PD3_ENABLE),
                'motion_enabled': bool(flags & protocol.ARMED),
                'status_sample_monotonic_s': self.last_status_at,
                'host_armed': self.host_armed,
                'local_control': bool(flags & protocol.LOCAL_CONTROL),
                'zero_velocity_target': bool(flags & protocol.ZERO_TARGET_SUPPORTED),
                'velocity_neutral_required': self.needs_neutral,
                'velocity_valid': bool(flags & protocol.VELOCITY_VALID),
                'braking': bool(flags & protocol.BRAKING),
                'stopped_confirmed': stopped,
                'wheel_feedback_valid': bool(flags & protocol.WHEELS_OK),
                'wheel_fault_mask': (flags >> protocol.WHEEL_FAULT_SHIFT) & 15,
                'estop': estop,
                'locked': bool(flags & protocol.LOCKED),
                'tick_ms': status['tick'],
                'status': '0x%08x' % flags,
                'odom_reset_seq': status['odom_reset_seq'],
                'gyro_z_bias_rad_s': self.gyro_bias.bias,
                'gyro_bias_ready': self.gyro_bias.bias is not None,
                'gyro_bias_sampling': bool(self.gyro_bias.samples),
                'gyro_bias_l2_released': self.l2_state == 0 and self.l2_at is not None and now-self.l2_at < .35,
                'voltage': status['vbat'],
                'control_overruns': status['overrun'],
                'rx_bad': status['crc_err'],
            }
        else:
            diag.level = DiagnosticStatus.STALE
            diag.message = '未收到新鲜的 22 字节 STATUS'
            fields = {'host_armed': False, 'stopped_confirmed': False}
        diag.values = [KeyValue(key=key, value=str(value)) for key, value in fields.items()]
        msg.status = [diag]
        self.pub_status.publish(msg)

    def log_diagnostics(self):
        if self.port is None:
            return
        offset = ''
        if self.offset_samples:
            s = sorted(self.offset_samples)
            offset = ' offset=%.3fs' % s[len(s) // 2]
        self.get_logger().info(
            'odom=%d imu=%d status=%d bad=%d%s | ticks=%d/s parse=%.0fms total=%.0fms'
            % (self.frames.get(protocol.ODOM, 0), self.frames.get(protocol.IMU, 0),
               self.frames.get(protocol.STATUS, 0), self.parser.bad, offset,
               self.prof_ticks, self.prof_parse * 1000.0, self.prof_total * 1000.0))
        self.imu_wanted = self.pub_imu.get_subscription_count() > 0
        self.corrected_wanted = self.pub_imu_corrected.get_subscription_count() > 0
        self.prof_ticks = 0
        self.prof_parse = 0.0
        self.prof_total = 0.0

    def shutdown(self):
        self.finish_odom_reset(False, '底盘驱动退出')
        if self.port is not None:
            self.end_session()
            if self.port is not None:
                self.port.close()
                self.port = None


def main():
    rclpy.init()
    node = C30DBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
