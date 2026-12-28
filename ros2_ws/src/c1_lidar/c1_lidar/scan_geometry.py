"""Project indexed scan returns into the chassis XY plane."""

import math

HALF_LENGTH_M = 0.15
HALF_WIDTH_M = 0.125
REAR_SPEAKER_DEPTH_M = 0.03
REAR_SPEAKER_HALF_WIDTH_M = 0.055


def scan_points(scan, transform):
    """Yield each valid return's beam index and XY coordinates in base_link."""
    t, q = transform.translation, transform.rotation
    xx = 1 - 2 * (q.y * q.y + q.z * q.z)
    xy = 2 * (q.x * q.y - q.z * q.w)
    yx = 2 * (q.x * q.y + q.z * q.w)
    yy = 1 - 2 * (q.x * q.x + q.z * q.z)

    for index, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + index * scan.angle_increment
            u, v = distance * math.cos(angle), distance * math.sin(angle)
            yield index, t.x + xx * u + xy * v, t.y + yx * u + yy * v


def in_rear_speaker_mask(x, y):
    rear_edge = -HALF_LENGTH_M
    return (
        rear_edge - REAR_SPEAKER_DEPTH_M <= x < rear_edge
        and abs(y) <= REAR_SPEAKER_HALF_WIDTH_M
    )


def chassis_ranges(scan, transform):
    ranges = list(scan.ranges)
    for index, x, y in scan_points(scan, transform):
        in_chassis = abs(x) <= HALF_LENGTH_M and abs(y) <= HALF_WIDTH_M
        if in_chassis or in_rear_speaker_mask(x, y):
            ranges[index] = math.nan
    return ranges
