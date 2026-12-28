"""Manage mapping and localization from the local robot-control socket."""

import argparse
import asyncio
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
from tempfile import TemporaryDirectory
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import SetInitialPose
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from slam_toolbox.srv import SerializePoseGraph
from robot_localization.srv import SetPose
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from c1_lidar.scan_viewer import compose_planar_pose, planar_pose
from map_catalog import MapCatalog, read_map, valid_name, write_grid
from robot_gateway import RobotGateway


SOCKET = f"\0robot-project.maps.{os.getuid()}"
MOTION_SOCKET = f"\0robot-project.c30d-status.{os.getuid()}"
PROJECT = Path(__file__).resolve().parents[2]
RETAINED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MapManager:
    def __init__(self, gateway):
        self.gateway = gateway
        self.catalog = MapCatalog(PROJECT / "maps")
        self.lock = asyncio.Lock()
        self.process = None
        self.mode = "idle"
        self.active = None
        self.since_ns = self.now()
        self.initial_ns = None
        self.pose_confirmed = False
        self.localizer_tf = 0
        self.correction = None
        self.scan_stamp = 0
        self.initial_sent_at = 0.0
        self.map_stamp = 0
        self.message = ""
        self.latest_grid = None
        self.last_saved = None
        self.latest_scan = None
        self.laser_mount = None
        self.auto_stage = None
        self.auto_failed = False
        self.auto_estimate = None
        self.odom_tf = None
        self.mapping_reset_pending = False
        self.reset_wheels = gateway.create_client(Trigger, "/c30d_base/reset_odom")
        self.reset_ekf = gateway.create_client(SetPose, "/set_pose")
        self.save_graph = gateway.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        self.amcl_state = gateway.create_client(GetState, "/amcl/get_state")
        self.map_state = gateway.create_client(GetState, "/map_server/get_state")
        self.set_pose = gateway.create_client(SetInitialPose, "/set_initial_pose")
        self.nomotion = gateway.create_client(Empty, "/request_nomotion_update")
        self.global_localize = gateway.create_client(Empty, "/reinitialize_global_localization")
        gateway.create_subscription(TFMessage, "/tf_static", self.receive_static_tf,
                                    QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        gateway.create_subscription(OccupancyGrid, "/map", self.receive_map, RETAINED)
        gateway.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.receive_pose, RETAINED)
        gateway.create_subscription(TFMessage, "/tf", self.receive_tf, qos_profile_sensor_data)
        gateway.create_subscription(LaserScan, "/scan_filtered", self.receive_scan, qos_profile_sensor_data)
        self.state_pub = gateway.create_publisher(String, "/k1_map_session", RETAINED)
        gateway.create_subscription(
            PoseWithCovarianceStamped, "/k1_navigation/initialpose", self.receive_initial_pose, 1
        )
        gateway.create_timer(0.25, self.publish_state)

    def now(self):
        return self.gateway.get_clock().now().nanoseconds

    def receive_map(self, msg):
        if msg.header.frame_id == "map" and msg.info.width and msg.info.height:
            self.map_stamp = Time.from_msg(msg.header.stamp).nanoseconds
            self.latest_grid = msg

    def receive_pose(self, msg):
        if (self.mode != "navigation" or self.initial_ns is None or msg.header.frame_id != "map"
                or Time.from_msg(msg.header.stamp).nanoseconds < self.initial_ns):
            return
        var = msg.pose.covariance
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.auto_estimate = (Time.from_msg(msg.header.stamp).nanoseconds, (p.x, p.y, yaw), tuple(var))
        self.pose_confirmed = all(
            math.isfinite(var[i]) and 0 <= var[i] <= bound for i, bound in
            ((0, .25**2), (7, .25**2), (35, math.radians(20)**2))
        )

    def receive_tf(self, message):
        for transform in message.transforms:
            if (transform.header.frame_id, transform.child_frame_id) == ("map", "odom"):
                self.localizer_tf = Time.from_msg(transform.header.stamp).nanoseconds
                self.correction = planar_pose(transform.transform)
            elif (transform.header.frame_id, transform.child_frame_id) == ("odom", "base_link"):
                self.odom_tf = (Time.from_msg(transform.header.stamp).nanoseconds,
                                planar_pose(transform.transform))

    def receive_static_tf(self, message):
        for tf in message.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("base_link", "laser_link"):
                self.laser_mount = planar_pose(tf.transform)

    def receive_scan(self, message):
        if message.header.frame_id == "laser_link" and message.ranges:
            self.scan_stamp = Time.from_msg(message.header.stamp).nanoseconds
            self.latest_scan = message

    def phase(self):
        if self.mode != "navigation":
            return self.mode
        if self.auto_stage:
            return self.auto_stage
        if self.auto_failed:
            return "manual_pose"
        if self.initial_ns is None:
            return "waiting_pose"
        now = self.now()
        if (self.pose_confirmed and self.localizer_tf >= self.initial_ns
                and -.5e9 <= now - self.localizer_tf <= 1.5e9
                and 0 <= now - self.scan_stamp <= .5e9):
            return "tracking"
        return "uncertain" if time.monotonic() - self.initial_sent_at > 12 else "localizing"

    def status(self):
        if self.process is not None and self.process.returncode is not None and self.mode != "switching":
            self.mode, self.message = "error", "建图或定位进程已退出"
        return {"mode": self.mode, "phase": self.phase(), "map": self.active,
                "generation": str(self.since_ns), "since_ns": str(self.since_ns),
                "busy": self.lock.locked(), "message": self.message,
                "last_saved_id": self.last_saved[0] if self.last_saved else None}

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(self.status(), ensure_ascii=False)))

    def stationary(self):
        gateway = self.gateway
        if (gateway.query("stopped") is not True or gateway.pose_at is None
                or gateway.odom_stamp is None or time.monotonic() - gateway.pose_at > .5
                or math.hypot(*gateway.velocity[:2]) > .015 or abs(gateway.velocity[2]) > .06):
            raise ValueError("请松开 L2 并等底盘停稳后再操作")

    async def call(self, client, request, label, timeout=20):
        try:
            async with asyncio.timeout(timeout):
                while not client.service_is_ready():
                    await asyncio.sleep(.08)
                future = client.call_async(request)
                try:
                    while not future.done():
                        await asyncio.sleep(.05)
                    return future.result()
                finally:
                    if not future.done():
                        client.remove_pending_request(future)
                        future.cancel()
        except TimeoutError as exc:
            raise ValueError(label + "超时") from exc

    async def save(self, name, *, remember=True):
        name = valid_name(name)
        self.stationary()
        saved_odom = self.gateway.pose
        if self.mode != "mapping" or self.map_stamp < self.since_ns or self.latest_grid is None:
            raise ValueError("等待建图收到首张底图后再保存")
        with TemporaryDirectory(prefix=".save-", dir=self.catalog.root) as work:
            folder = Path(work)
            prefix = str(folder / "mapping")
            response = await self.call(self.save_graph, SerializePoseGraph.Request(filename=prefix), "保存位姿图")
            if response.result != SerializePoseGraph.Response.RESULT_SUCCESS:
                raise ValueError("SLAM 返回位姿图保存失败")
            self.stationary()
            grid = self.latest_grid
            q = grid.info.origin.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            write_grid(folder, grid, yaw)
            if (self.correction is not None and self.localizer_tf >= self.since_ns
                    and abs(self.now() - self.localizer_tf) < 2e9):
                pose = compose_planar_pose(self.correction, self.gateway.pose)
                (folder / "last_pose.json").write_text(json.dumps(pose, allow_nan=False))
            entry = self.catalog.new_version(folder, name)
            if remember:
                self.last_saved = (entry["id"], self.since_ns, saved_odom)
            return entry

    async def stop_process(self):
        child = self.process
        if child is None:
            return
        if child.returncode is None:
            child.send_signal(signal.SIGINT)
        try:
            await asyncio.wait_for(child.wait(), timeout=12)
        except TimeoutError:
            os.killpg(child.pid, signal.SIGTERM)
            await asyncio.wait_for(child.wait(), timeout=8)
        self.process = None

    def publishers_gone(self):
        for topic, names in (("/map", {"slam_toolbox", "map_server"}),
                             ("/tf", {"slam_toolbox", "amcl"})):
            if any(info.node_name in names for info in self.gateway.get_publishers_info_by_topic(topic)):
                return False
        return self.gateway.count_publishers("/map") == 0

    async def wait_for(self, check, label, timeout=18):
        try:
            async with asyncio.timeout(timeout):
                while not check():
                    if self.process is not None and self.process.returncode is not None:
                        raise ValueError("建图或定位进程提前退出")
                    await asyncio.sleep(.08)
        except TimeoutError as exc:
            raise ValueError(label + "超时") from exc

    def wheel_sequence(self):
        try:
            sequence = int(self.gateway.fields["odom_reset_seq"])
        except (KeyError, ValueError) as exc:
            raise ValueError("未收到有效的底盘清零序号") from exc
        if not 0 <= sequence <= 65535:
            raise ValueError("底盘清零序号无效")
        return sequence

    async def reset_wheel_odometry(self):
        self.stationary()
        before = self.wheel_sequence()
        requested_at = time.monotonic()
        reply = await self.call(self.reset_wheels, Trigger.Request(), "底盘里程计清零", 3)
        if not reply.success:
            raise ValueError("底盘里程计清零失败：" + reply.message)

        def sequence_changed():
            self.stationary()
            return self.gateway.sample_time > requested_at and self.wheel_sequence() != before

        await self.wait_for(sequence_changed, "等待底盘清零序号变化", 2)
        self.gateway.get_logger().info(f"建图前底盘里程计已清零：{before} → {self.wheel_sequence()}")

    async def reset_fused_pose(self):
        self.stationary()
        requested_at = self.now()
        request = SetPose.Request()
        request.pose.header.frame_id = "odom"
        request.pose.header.stamp = Time(nanoseconds=requested_at).to_msg()
        request.pose.pose.pose.orientation.w = 1.0
        for i in (0, 7, 35):
            request.pose.pose.covariance[i] = .0001
        await self.call(self.reset_ekf, request, "EKF 位姿归零", 3)

        def pose_is_zero():
            self.stationary()
            if self.odom_tf is None:
                return False
            stamp, (x, y, yaw) = self.odom_tf
            return (stamp > requested_at and 0 <= self.now() - stamp <= 500_000_000
                    and math.hypot(x, y) <= .01 and abs(yaw) <= math.radians(1))

        await self.wait_for(pose_is_zero, "等待 EKF 位姿归零确认", 3)
        self.gateway.get_logger().info(f"建图前 EKF 位姿已归零：{self.odom_tf[1]}")

    def scan_matches(self, guess):
        grid, scan = self.latest_grid, self.latest_scan
        if (grid is None or scan is None or self.laser_mount is None
                or not 0 <= self.now() - self.scan_stamp <= 500_000_000
                or not all(math.isfinite(value) for value in guess)):
            return False
        lx, ly, yaw = compose_planar_pose(guess, self.laser_mount)
        info = grid.info
        origin = info.origin.position
        q = info.origin.orientation
        rotation = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        c, s = math.cos(rotation), math.sin(rotation)
        radius = max(1, math.ceil(.12 / info.resolution))
        matched = total = 0
        stride = max(1, len(scan.ranges) // 100)
        for index in range(0, len(scan.ranges), stride):
            distance = scan.ranges[index]
            if not max(.2, scan.range_min) <= distance < min(10., scan.range_max):
                continue
            angle = yaw + scan.angle_min + index * scan.angle_increment
            dx = lx + distance * math.cos(angle) - origin.x
            dy = ly + distance * math.sin(angle) - origin.y
            x = math.floor((c*dx + s*dy)/info.resolution)
            y = math.floor((c*dy - s*dx)/info.resolution)
            total += 1
            if any(grid.data[j*info.width+i] >= 65
                   for j in range(max(0, y-radius), min(info.height, y+radius+1))
                   for i in range(max(0, x-radius), min(info.width, x+radius+1))):
                matched += 1
        return total >= 30 and matched / total >= .78

    async def automatic_localization(self, guess):
        try:
            for stage in (("parking_pose", "global_pose") if guess is not None else ("global_pose",)):
                self.auto_stage = stage
                self.publish_state()
                self.stationary()
                if stage == "parking_pose":
                    for _ in range(4):
                        if self.scan_matches(guess):
                            break
                        await asyncio.sleep(.2)
                    else:
                        self.gateway.get_logger().info("停车位姿未通过雷达对齐检查，尝试全局定位")
                        continue
                self.initial_ns, self.initial_sent_at = self.now(), time.monotonic()
                self.pose_confirmed, self.auto_estimate = False, None
                try:
                    if stage == "parking_pose":
                        await self.send_initial_pose(*guess)
                    else:
                        await self.call(self.global_localize, Empty.Request(), "全局定位", 3)
                    checked, matches = 0, 0
                    for _ in range(8 if stage == "parking_pose" else 18):
                        self.stationary()
                        await self.call(self.nomotion, Empty.Request(), "刷新静止定位", 2)
                        await asyncio.sleep(.35)
                        self.stationary()
                        if self.auto_estimate is None:
                            continue
                        stamp, pose, covariance = self.auto_estimate
                        if stamp <= checked:
                            continue
                        checked = stamp
                        precise = (self.pose_confirmed if stage == "parking_pose" else
                                   all(math.isfinite(covariance[i]) and 0 <= covariance[i] <= limit
                                       for i, limit in ((0, .15**2), (7, .15**2), (35, math.radians(12)**2))))
                        if precise and self.localizer_tf >= stamp and self.scan_matches(pose):
                            matches += 1
                            if matches >= 2:
                                self.pose_confirmed = True
                                self.gateway.get_logger().info(f"自动定位通过：{stage}")
                                return
                        else:
                            matches = 0
                except (ValueError, OSError) as exc:
                    self.gateway.get_logger().warning(f"自动定位阶段 {stage}：{exc}")
        except ValueError as exc:
            self.gateway.get_logger().warning(str(exc))
        finally:
            self.auto_stage = None
        self.auto_failed = True
        self.initial_ns, self.pose_confirmed = None, False

    async def stop_navigation(self):
        self.publish_state()
        try:
            async with asyncio.timeout(4.0):
                try:
                    reader, writer = await asyncio.open_unix_connection(MOTION_SOCKET)
                except ConnectionRefusedError:
                    return
                try:
                    writer.write(b'{"action":"stop_navigation"}\n')
                    await writer.drain()
                    reply = json.loads(await reader.readline())
                finally:
                    writer.close()
                    await writer.wait_closed()
        except (OSError, TimeoutError, ValueError) as exc:
            raise ValueError("无法确认导航控制权已释放") from exc
        if reply.get("value") not in ("idle", "stopped"):
            raise ValueError("导航停车或解除使能未确认")

    async def switch(self, mode, map_id=None):
        await self.stop_navigation()
        self.stationary()
        guess = None
        if mode == "navigation":
            if map_id is None and self.mode == "mapping" and self.last_saved:
                map_id = self.last_saved[0]
            folder, selected = self.catalog.get(map_id)
            guess = selected.get("last_pose")
            if self.last_saved and self.last_saved[:2] == (map_id, self.since_ns):
                saved = self.last_saved[2]
                pose = self.gateway.pose
                if (math.dist(saved[:2], pose[:2]) >= .10
                        or abs(math.remainder(pose[2]-saved[2], math.tau)) >= math.radians(10)):
                    guess = None
            read_map(folder)
            if self.mode == mode and self.active and self.active["id"] == map_id:
                return {"state": self.status()}
            command = ["ros2", "launch", "c30d_slam", "navigation.launch.py",
                       "map:=" + str(folder / "mapping.yaml")]
        elif mode == "mapping":
            if self.mode == mode:
                return {"state": self.status()}
            selected = None
            command = ["ros2", "launch", "c30d_slam", "c30d_slam.launch.py"]
        else:
            raise ValueError("模式无效")
        if self.process is None and not self.publishers_gone():
            raise ValueError("请先退出独立启动的 SLAM 或定位进程")
        backup = await self.save("切换前备份", remember=False) if self.mode == "mapping" else None
        self.stationary()
        reset_for_mapping = mode == "mapping" and (self.mode == "navigation" or self.mapping_reset_pending)
        if reset_for_mapping:
            await self.reset_wheel_odometry()
            self.mapping_reset_pending = True
        self.mode, self.active, self.message = "switching", None, ""
        self.initial_ns, self.pose_confirmed = None, False
        self.auto_failed = False
        self.publish_state()
        try:
            await self.stop_process()
            await self.wait_for(self.publishers_gone, "等待旧地图节点退出", 30)
            if reset_for_mapping:
                await self.reset_fused_pose()
                self.stationary()
            self.since_ns = self.now()
            self.map_stamp = 0
            self.latest_grid = None
            self.process = await asyncio.create_subprocess_exec(*command, stdin=subprocess.DEVNULL,
                                                                 start_new_session=True)
            await self.wait_for(lambda: self.map_stamp >= self.since_ns, "等待底图", 24)
            if mode == "navigation":
                for client in (self.map_state, self.amcl_state):
                    for _ in range(24):
                        state = await self.call(client, GetState.Request(), "等待定位节点", 5)
                        if state.current_state.label == "active":
                            break
                        await asyncio.sleep(.25)
                    else:
                        raise ValueError("定位节点未激活")
            self.mode, self.active = mode, selected
            self.mapping_reset_pending = False
            if mode == "navigation":
                await self.automatic_localization(guess)
            else:
                self.last_saved = None
            self.publish_state()
            return {"state": self.status(), "backup": backup}
        except (ValueError, OSError, TimeoutError) as exc:
            await self.stop_process()
            self.mode, self.active, self.message = "error", None, "地图切换失败：" + str(exc)
            self.publish_state()
            raise

    async def send_initial_pose(self, x, y, yaw):
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = Time(nanoseconds=int(self.gateway.odom_stamp * 1e9)).to_msg()
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        yaw = math.remainder(yaw, math.tau)
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        for i, var in ((0, .20**2), (7, .20**2), (35, math.radians(20)**2)):
            pose.pose.covariance[i] = var
        await self.call(self.set_pose, SetInitialPose.Request(pose=pose), "发送初始位姿", 5)

    def receive_initial_pose(self, message):
        if message.header.frame_id != "map" or self.mode != "navigation" or self.lock.locked():
            return
        pose = message.pose.pose
        q, p = pose.orientation, pose.position
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if (not -3e9 <= self.now() - stamp <= 3e9
                or not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
                or abs(q.x) > .01 or abs(q.y) > .01 or abs(math.hypot(q.z, q.w) - 1) > .01):
            self.gateway.get_logger().warning("RViz 初始位姿的时间或坐标无效")
            return
        yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        asyncio.create_task(self.initialize_from_rviz(p.x, p.y, yaw))

    async def initialize_from_rviz(self, x, y, yaw):
        try:
            await self.dispatch({"action": "initialize", "generation": str(self.since_ns),
                                 "x": x, "y": y, "yaw": yaw})
        except ValueError as exc:
            self.gateway.get_logger().warning(f"RViz 初始位姿未应用：{exc}")

    async def initialize(self, request):
        await self.stop_navigation()
        self.stationary()
        if self.mode != "navigation" or request.get("generation") != str(self.since_ns):
            raise ValueError("地图已切换，请重新选择初始位姿")
        try:
            x, y, yaw = (request[k] for k in ("x", "y", "yaw"))
            if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw)):
                raise ValueError()
        except (KeyError, ValueError, OverflowError) as exc:
            raise ValueError("初始位姿无效") from exc
        folder, _ = self.catalog.get(self.active["id"])
        image, config = read_map(folder)
        ox, oy, angle = config["origin"]
        local_x = (x-ox)*math.cos(angle) + (y-oy)*math.sin(angle)
        local_y = (y-oy)*math.cos(angle) - (x-ox)*math.sin(angle)
        width, height = image.size
        resolution = config["resolution"]
        if not (0 <= local_x < width*resolution and 0 <= local_y < height*resolution):
            raise ValueError("请在已保存地图范围内选择车身中心")
        if image.getpixel((int(local_x/resolution), height-1-int(local_y/resolution))) < 250:
            raise ValueError("请在已知的空地上设置车身中心")
        self.auto_failed = False
        self.initial_ns = self.now()
        self.pose_confirmed = False
        self.initial_sent_at = time.monotonic()
        self.publish_state()
        try:
            await self.send_initial_pose(x, y, yaw)
        except ValueError:
            self.initial_ns = None
            self.publish_state()
            raise
        # AMCL normally resamples after motion; request updates while the vehicle is parked.
        for _ in range(12):
            if self.phase() == "tracking" or self.gateway.query("stopped") is not True:
                break
            await self.call(self.nomotion, Empty.Request(), "刷新静止定位", 3)
            await asyncio.sleep(.35)
        self.gateway.get_logger().info(
            f"AMCL phase={self.phase()} covariance_ok={self.pose_confirmed} "
            f"map_tf_age_ms={(self.now()-self.localizer_tf)/1e6:.1f} scan_age_ms={(self.now()-self.scan_stamp)/1e6:.1f}")
        return {"state": self.status()}

    async def dispatch(self, body):
        action = body.get("action")
        if action == "list":
            return {"maps": self.catalog.list(), "state": self.status()}
        if action == "preview":
            return self.catalog.preview(body.get("id"))
        if self.lock.locked():
            raise ValueError("地图操作正在进行，请稍候")
        async with self.lock:
            if action == "switch":
                return await self.switch(body.get("mode"), body.get("id"))
            if action == "save":
                return {"map": await self.save(body.get("name"))}
            if action == "initialize":
                return await self.initialize(body)
            raise ValueError("地图操作无效")

    async def handle(self, reader, writer):
        try:
            peer = writer.get_extra_info("socket")
            _, uid, _ = struct.unpack("3i", peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
            if uid != os.getuid():
                return
            raw = await asyncio.wait_for(reader.readuntil(b"\n"), timeout=2)
            body = json.loads(raw)
            if not isinstance(body, dict):
                raise ValueError("请求格式无效")
            answer = await self.dispatch(body)
        except (ValueError, OSError, KeyError, TypeError, TimeoutError) as exc:
            answer = {"error": str(exc)}
        finally:
            try:
                if "answer" in locals():
                    writer.write(json.dumps(answer, ensure_ascii=False, allow_nan=False).encode() + b"\n")
                    await writer.drain()
            except (BrokenPipeError, ConnectionResetError):
                pass
            writer.close()


async def serve():
    gateway = RobotGateway("k1_map_manager", monitor_scan=False)
    manager = MapManager(gateway)
    async def spin_ros():
        while rclpy.ok():
            rclpy.spin_once(gateway, timeout_sec=0)
            await asyncio.sleep(.003)

    spin = asyncio.create_task(spin_ros())
    try:
        async with await asyncio.start_unix_server(manager.handle, path=SOCKET, limit=8192):
            gateway.get_logger().info("地图管理已启动")
            await asyncio.shield(spin)
    finally:
        try:
            await manager.stop_process()
        finally:
            spin.cancel()
            await asyncio.gather(spin, return_exceptions=True)
            gateway.destroy_node()


def main():
    parser = argparse.ArgumentParser(description="K1 地图管理、建图和 AMCL 定位")
    parser.add_argument("--import-map", type=Path, help="导入已保存的地图目录")
    parser.add_argument("--name", help="导入地图时的显示名称")
    args = parser.parse_args()
    if args.import_map:
        if not args.name:
            parser.error("导入地图时需要指定 --name")
        catalog = MapCatalog(PROJECT / "maps")
        print(catalog.import_map(args.import_map.resolve(), args.name))
        return
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
