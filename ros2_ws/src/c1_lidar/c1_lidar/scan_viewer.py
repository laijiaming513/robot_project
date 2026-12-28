"""Serve the C1 scan comparison and live SLAM map over Wi-Fi."""

from base64 import b64decode, b64encode
from collections import deque
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import socket
import subprocess
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .scan_geometry import (
    HALF_LENGTH_M, HALF_WIDTH_M, REAR_SPEAKER_DEPTH_M, REAR_SPEAKER_HALF_WIDTH_M,
    in_rear_speaker_mask, scan_points,
)

STALE_S = 0.6
MAP_CORRECTION_MAX_AGE_NS = 1_500_000_000
ODOM_MAX_AGE_NS = 250_000_000
SCAN_MAX_AGE_NS = 300_000_000
MAP_SOCKET = f"\0robot-project.maps.{os.getuid()}"


def stamp_key(scan):
    return (scan.header.stamp.sec, scan.header.stamp.nanosec)


def planar_pose(transform):
    t, q = transform.translation, transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return [t.x, t.y, yaw]


def compose_planar_pose(parent, child):
    x, y, yaw = parent
    child_x, child_y, child_yaw = child
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return [
        x + cos_yaw * child_x - sin_yaw * child_y,
        y + sin_yaw * child_x + cos_yaw * child_y,
        math.remainder(yaw + child_yaw, math.tau),
    ]


class ScanViewer(Node):
    def __init__(self):
        super().__init__("c1_scan_compare")
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self, qos=QoSProfile(depth=8))
        self.raw = {}
        self.filtered = {}
        self.latest = None
        self.paired = None
        self.times = deque(maxlen=40)
        self.map_times = deque(maxlen=40)
        self.map_rate = (0.0, 0.0)
        self.grid_key = None
        self.grid = None
        self.grid_stamp = 0
        self.map_session = None
        self.map_scans = deque(maxlen=6)
        self.map_overlay = {"pose": None, "scan_pose": None, "points": ()}
        self.create_subscription(LaserScan, "/scan", self.on_raw, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan_filtered", self.on_filtered, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(String, "/k1_map_session", self.on_session, map_qos)
        self.create_timer(0.1, self.update_overlay)

    def on_raw(self, scan):
        try:
            transform = self.transforms.lookup_transform(
                "base_link", scan.header.frame_id, Time.from_msg(scan.header.stamp)
            ).transform
        except TransformException:
            self.latest = self.paired = None
            return
        now = time.monotonic()
        if self.times and now - self.times[-1] > STALE_S:
            self.times.clear()
        self.times.append(now)
        hz = (len(self.times) - 1) / (now - self.times[0]) if len(self.times) > 1 else 0
        points = tuple(scan_points(scan, transform))
        t = transform.translation
        key = stamp_key(scan)
        self.latest = self.raw[key] = (now, hz, scan.header.frame_id, (t.x, t.y, t.z), points)
        self.match(key)
        self.trim(self.raw)

    def on_filtered(self, scan):
        self.map_scans.append(scan)
        key = stamp_key(scan)
        self.filtered[key] = scan
        self.match(key)
        self.trim(self.filtered)

    def on_session(self, message):
        self.map_session = (time.monotonic(), json.loads(message.data))

    def on_map(self, grid):
        info = grid.info
        if grid.header.frame_id != "map" or not info.width or not info.height:
            return
        now = time.monotonic()
        if self.map_times and now - self.map_times[-1] > STALE_S:
            self.map_times.clear()
        self.map_times.append(now)
        if len(self.map_times) > 1:
            self.map_rate = (now, (len(self.map_times) - 1) / (now - self.map_times[0]))
        else:
            self.map_rate = (now, 0.0)
        self.grid_stamp = Time.from_msg(grid.header.stamp).nanoseconds
        origin = info.origin
        q = origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        data = grid.data.tobytes()
        key = (info.width, info.height, info.resolution, origin.position.x, origin.position.y, yaw, data)
        if key != self.grid_key:
            self.grid_key = key
            self.grid = {
                "revision": str(time.monotonic_ns()),
                "width": info.width,
                "height": info.height,
                "resolution": info.resolution,
                "origin": [origin.position.x, origin.position.y, yaw],
                "cells": b64encode(data).decode("ascii"),
            }

    def update_overlay(self):
        now_ns = self.get_clock().now().nanoseconds
        pose = scan_pose = None
        points = ()
        try:
            correction = self.transforms.lookup_transform("map", "odom", Time())
        except TransformException:
            correction = None

        if correction is not None:
            correction_age = now_ns - Time.from_msg(correction.header.stamp).nanoseconds
            if correction_age <= MAP_CORRECTION_MAX_AGE_NS:
                map_to_odom = planar_pose(correction.transform)
                try:
                    odom = self.transforms.lookup_transform("odom", "base_link", Time())
                    odom_age = now_ns - Time.from_msg(odom.header.stamp).nanoseconds
                    if odom_age <= ODOM_MAX_AGE_NS:
                        pose = compose_planar_pose(map_to_odom, planar_pose(odom.transform))
                except TransformException:
                    pass
                scan_pose, points = self.project_recent_scan(map_to_odom, now_ns)

        self.map_overlay = {"pose": pose, "scan_pose": scan_pose, "points": points}

    def project_recent_scan(self, map_to_odom, now_ns):
        # The latest scan may arrive before its odometry transform.
        for scan in reversed(self.map_scans):
            stamp = Time.from_msg(scan.header.stamp)
            if not 0 <= now_ns - stamp.nanoseconds <= SCAN_MAX_AGE_NS:
                continue
            try:
                odom = self.transforms.lookup_transform("odom", "base_link", stamp)
                extrinsics = self.transforms.lookup_transform("base_link", scan.header.frame_id, stamp)
            except TransformException:
                continue
            points = tuple((round(x, 3), round(y, 3)) for _, x, y in scan_points(scan, extrinsics.transform))
            if points:
                return compose_planar_pose(map_to_odom, planar_pose(odom.transform)), points
        return None, ()

    def mapping_snapshot(self, revision):
        grid = self.grid
        last_map, hz = self.map_rate
        if time.monotonic() - last_map > STALE_S:
            hz = 0.0
        session = None
        overlay = self.map_overlay
        if self.map_session is not None:
            received_at, state = self.map_session
            session = {**state, "available": time.monotonic() - received_at < 2.0}
            if state["mode"] not in ("mapping", "navigation") or self.grid_stamp < int(state["since_ns"]):
                grid = None
            if grid is None or (state["mode"] == "navigation" and state["phase"] != "tracking"):
                overlay = {"pose": None, "scan_pose": None, "points": ()}
        return {
            "grid": grid if grid is not None and grid["revision"] != revision else None,
            "map_hz": round(hz, 2),
            "session": session,
            **overlay,
        }

    @staticmethod
    def trim(cache):
        while len(cache) > 16:
            del cache[next(iter(cache))]

    def match(self, key):
        raw = self.raw.get(key)
        filtered = self.filtered.get(key)
        if raw is None or filtered is None or raw[2] != filtered.header.frame_id:
            return
        points = tuple((x, y, not math.isfinite(filtered.ranges[i]))
                       for i, x, y in raw[4] if i < len(filtered.ranges))
        self.paired = (raw, points)

    def snapshot(self):
        now = time.monotonic()
        raw, paired = self.latest, self.paired
        if raw is None or now - raw[0] > STALE_S:
            return {"connected": False}
        paired_ok = paired is not None and now - paired[0][0] <= STALE_S
        if paired_ok:
            raw, points = paired
        else:
            points = tuple((x, y, False) for _, x, y in raw[4])
        return {
            "connected": True, "paired": paired_ok, "hz": round(raw[1], 2), "frame": raw[2],
            "xyz": raw[3], "points": tuple((round(x, 4), round(y, 4), removed) for x, y, removed in points),
            "removed": sum(removed for _, _, removed in points),
            "rear_speaker_removed": sum(removed and in_rear_speaker_mask(x, y) for x, y, removed in points),
            "half_length": HALF_LENGTH_M, "half_width": HALF_WIDTH_M,
            "rear_speaker_depth": REAR_SPEAKER_DEPTH_M,
            "rear_speaker_half_width": REAR_SPEAKER_HALF_WIDTH_M,
        }


def wifi_address():
    interfaces = json.loads(subprocess.check_output(
        ["ip", "-j", "-4", "addr", "show", "dev", "wlan0", "scope", "global"],
        text=True,
    ))
    for interface in interfaces:
        for address in interface["addr_info"]:
            if address["family"] == "inet":
                return address["local"]
    raise RuntimeError("wlan0 has no IPv4 address")


def map_request(request):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
            peer.settimeout(95 if request["action"] in ("save", "switch") else 12)
            peer.connect(MAP_SOCKET)
            peer.sendall(json.dumps(request, allow_nan=False).encode() + b"\n")
            with peer.makefile("rb") as stream:
                return json.loads(stream.readline(4_000_000))
    except (OSError, ValueError):
        return {"error": "K1 地图管理服务暂不可用"}


def serve(node):
    web = Path(get_package_share_directory("c1_lidar")) / "web"
    pages = {"/": (web / "scan_compare.html").read_bytes(), "/mapping": (web / "mapping.html").read_bytes()}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            if url.path in pages:
                self.send(200, "text/html; charset=utf-8", pages[url.path])
            elif url.path == "/scan.json":
                self.send(200, "application/json", json.dumps(node.snapshot()).encode())
            elif url.path == "/api/maps":
                self.map_answer({"action": "list"})
            elif url.path == "/api/maps/preview":
                map_id = parse_qs(url.query).get("id", [""])[0]
                answer = map_request({"action": "preview", "id": map_id})
                if "error" in answer:
                    self.send(404, "application/json", json.dumps(answer).encode())
                else:
                    self.send(200, "image/png", b64decode(answer["image"]))
            elif url.path == "/mapping.json":
                revision = parse_qs(url.query).get("revision", [""])[0]
                payload = json.dumps(node.mapping_snapshot(revision), separators=(",", ":")).encode()
                accepts_gzip = "gzip" in self.headers.get("Accept-Encoding", "")
                self.send(200, "application/json", payload, compressed=accepts_gzip)
            else:
                self.send(404, "text/plain", b"Not found")

        def do_POST(self):
            if self.path != "/api/maps":
                self.send(404, "text/plain", b"Not found")
                return
            if (self.headers.get("Origin") != f"http://{host}:8765"
                    or self.headers.get_content_type() != "application/json"):
                self.send(403, "application/json", b'{"error":"Forbidden origin"}')
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError()
                self.connection.settimeout(4)
                request = json.loads(self.rfile.read(length))
                if not isinstance(request, dict) or request.get("action") not in ("switch", "save", "initialize"):
                    raise ValueError()
            except (OSError, ValueError):
                self.send(400, "application/json", b'{"error":"Invalid request"}')
                return
            self.map_answer(request)

        def map_answer(self, request):
            answer = map_request(request)
            self.send(409 if "error" in answer else 200, "application/json", json.dumps(answer).encode())

        def send(self, code, kind, data, compressed=False):
            self.send_response(code)
            if compressed:
                data = gzip.compress(data, compresslevel=1)
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_args):
            pass

    host = wifi_address()
    with ThreadingHTTPServer((host, 8765), Handler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        node.get_logger().info(f"http://{host}:8765/mapping")
        try:
            rclpy.spin(node)
        finally:
            server.shutdown()
            thread.join()


def main():
    rclpy.init()
    node = ScanViewer()
    try:
        serve(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
