"""Check the C1 scan against the chassis footprint swept by the current motion."""

import math
import time

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from c1_lidar.scan_geometry import HALF_LENGTH_M, HALF_WIDTH_M, scan_points

SCAN_MAX_AGE_S = 0.35
CLEARANCE_M = 0.04
MIN_STOP_GAP_M = 0.10
APPROACH_TARGET_M = 0.10
APPROACH_CRAWL_MPS = 0.055
APPROACH_DECEL_MPS2 = 0.045
REACTION_S = 0.35
BRAKE_DECEL_MPS2 = 0.35
NAV_HALF_LENGTH_M = 0.25
NAV_HALF_WIDTH_M = 0.225
SIDES = ("front", "front_left", "left", "rear_left", "rear", "rear_right", "right", "front_right")


class ScanBlocked(RuntimeError):
    def __init__(self, side=None, gap=None):
        self.side = side
        super().__init__(f"C1 障碍 {side}，距车体 {gap:.3f} m" if side else "C1 扫描或外参不可用")


def footprint_gap(x, y):
    return math.hypot(max(0.0, abs(x) - HALF_LENGTH_M), max(0.0, abs(y) - HALF_WIDTH_M))


def sweep_entry(x, y, dx, dy, end):
    # Inverse translation of the point along the direction of travel.
    start = 0.0
    for point, travel, edge in ((x, dx, HALF_LENGTH_M), (y, dy, HALF_WIDTH_M)):
        edge += CLEARANCE_M
        if abs(travel) < 1e-9:
            if abs(point) > edge:
                return None
            continue
        a, b = (point - edge) / travel, (point + edge) / travel
        start, end = max(start, min(a, b)), min(end, max(a, b))
        if start > end:
            return None
    if start == 0.0:
        # A point in the initial padding blocks only motion toward it.
        outside_x = x - min(HALF_LENGTH_M, max(-HALF_LENGTH_M, x))
        outside_y = y - min(HALF_WIDTH_M, max(-HALF_WIDTH_M, y))
        if outside_x * dx + outside_y * dy <= 1e-9:
            return None
    return start


def obstacle(x, y):
    side = math.floor(math.atan2(y, x) / (math.pi / 4) + 0.5) % len(SIDES)
    return ScanBlocked(SIDES[side], footprint_gap(x, y))


class ScanGuard:
    def __init__(self, node):
        self.node = node
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, node)
        self.scan_stamp = None
        self.received_at = None
        self.points = ()
        self.laser_origin = None
        self.subscription = node.create_subscription(
            LaserScan, "/scan_filtered", self.update_scan, qos_profile_sensor_data
        )

    def update_scan(self, scan):
        self.points = ()
        if scan.header.frame_id != "laser_link":
            return
        stamp = Time.from_msg(scan.header.stamp)
        if not stamp.nanoseconds or not self.fresh_stamp(stamp):
            return
        try:
            transform = self.transforms.lookup_transform("base_link", scan.header.frame_id, stamp).transform
        except TransformException:
            return
        self.points = tuple((x, y) for _, x, y in scan_points(scan, transform)
                            if math.isfinite(x) and math.isfinite(y))
        self.laser_origin = (transform.translation.x, transform.translation.y)
        self.scan_stamp = stamp
        self.received_at = time.monotonic()

    def fresh_stamp(self, stamp):
        age = (self.node.get_clock().now() - stamp).nanoseconds / 1e9
        return -0.05 <= age <= SCAN_MAX_AGE_S

    def rear_clear(self, distance):
        self.check()
        # Test the enlarged Nav2 rectangle along the entire reverse, plus stopping room.
        lx, ly = self.laser_origin
        rear = -NAV_HALF_LENGTH_M - distance - MIN_STOP_GAP_M
        left = NAV_HALF_WIDTH_M
        observed = set()
        for x, y in self.points:
            if rear <= x <= 0.0 and abs(y) <= left:
                return False
            if x < rear < lx:
                crossing = ly + (y - ly) * (rear - lx) / (x - lx)
                # Require actual returns beyond the corridor in its left, center and right thirds.
                if abs(crossing) <= left:
                    observed.add(math.floor((crossing + left) * 3 / (2 * left)))
        return {0, 1, 2}.issubset(observed)

    def limit(self, command, measured=(0.0, 0.0, 0.0)):
        self.check(measured)
        vx, vy, wz = command
        speed = math.hypot(vx, vy)
        if speed > 1e-9:
            dx, dy = vx / speed, vy / speed
            crawl = min(speed, APPROACH_CRAWL_MPS)
            crawl_travel = REACTION_S * crawl + crawl**2 / (2 * BRAKE_DECEL_MPS2)
            approach_travel = (REACTION_S * (speed - crawl)
                               + (speed**2 - crawl**2) / (2 * APPROACH_DECEL_MPS2))
            search = APPROACH_TARGET_M - CLEARANCE_M + crawl_travel + approach_travel
            nearest = None
            for x, y in self.points:
                entry = sweep_entry(x, y, dx, dy, search)
                if entry is not None and (nearest is None or entry < nearest[0]):
                    nearest = (entry, x, y)
            if nearest is not None:
                entry, x, y = nearest
                room = entry + CLEARANCE_M - APPROACH_TARGET_M - crawl_travel
                if room <= 0.0:
                    raise obstacle(x, y)
                offset = APPROACH_DECEL_MPS2 * REACTION_S
                cap = math.sqrt((crawl + offset)**2 + 2 * APPROACH_DECEL_MPS2 * room) - offset
                vx, vy = dx * min(speed, cap), dy * min(speed, cap)
        limited = (vx, vy, wz)
        self.check(limited)
        return limited

    def check(self, *velocities):
        if (not self.points or self.scan_stamp is None or not self.fresh_stamp(self.scan_stamp)
                or time.monotonic() - self.received_at > SCAN_MAX_AGE_S):
            raise ScanBlocked()

        paths = []
        turning = False
        for vx, vy, wz in velocities:
            speed = math.hypot(vx, vy)
            if speed > 1e-9:
                stopping_travel = REACTION_S * speed + speed**2 / (2 * BRAKE_DECEL_MPS2)
                # The swept rectangle already includes the clearance at its leading edge.
                travel = max(MIN_STOP_GAP_M - CLEARANCE_M, stopping_travel)
                paths.append((travel * vx / speed, travel * vy / speed))
            turning |= abs(wz) > 1e-9
        turn_radius = math.hypot(HALF_LENGTH_M, HALF_WIDTH_M) + CLEARANCE_M

        nearest = None
        for x, y in self.points:
            if ((turning and math.hypot(x, y) <= turn_radius)
                    or any(sweep_entry(x, y, dx, dy, 1.0) is not None for dx, dy in paths)):
                gap = footprint_gap(x, y)
                if nearest is None or gap < nearest[0]:
                    nearest = (gap, x, y)
        if nearest is not None:
            gap, x, y = nearest
            raise obstacle(x, y)
