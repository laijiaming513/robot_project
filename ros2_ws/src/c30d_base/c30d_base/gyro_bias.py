"""Estimate the gyro Z offset only during continuous, confirmed standstill."""

import math
import statistics

from . import protocol


class GyroBias:
    WINDOW_MS = 5000
    MIN_SAMPLES = 450
    MAX_GAP_MS = 60
    MAX_RATE = 0.02       # rad/s, reject motion during calibration
    MAX_STD = 0.004
    MAX_BIAS = 0.01
    MAX_RESIDUAL = 0.012  # rad/s, individual IMU samples after initial calibration
    MAX_MEAN_RESIDUAL = 0.00175  # rad/s, reject sustained rotation or sensor steps
    TIME_CONSTANT_S = 90.0

    def __init__(self):
        self.bias = None
        self.samples = []
        self.start_tick = None
        self.last_tick = None
        self.stationary = False

    def freeze(self):
        self.samples.clear()

    def update_status(self, flags):
        required = protocol.STOPPED | protocol.WHEELS_OK | protocol.IMU_OK
        blocked = (protocol.LOCAL_CONTROL | protocol.VELOCITY_VALID |
                   protocol.CALIBRATING | protocol.POWER_FAULT)
        self.stationary = flags & required == required and not flags & blocked
        if not self.stationary:
            self.samples.clear()

    def observe(self, tick, gz):
        residual_ok = self.bias is None or abs(gz - self.bias) < self.MAX_RESIDUAL
        if not self.stationary or not math.isfinite(gz) or abs(gz) >= self.MAX_RATE or not residual_ok:
            self.freeze()
            return
        if self.samples:
            gap = (tick - self.last_tick) & 0xffffffff
            if gap == 0:
                return
            if gap > self.MAX_GAP_MS:
                self.samples.clear()
        self.last_tick = tick
        self.samples.append(gz)
        if len(self.samples) == 1:
            self.start_tick = tick
        if ((tick - self.start_tick) & 0xffffffff) < self.WINDOW_MS:
            return
        if len(self.samples) >= self.MIN_SAMPLES:
            mean = statistics.fmean(self.samples)
            if abs(mean) < self.MAX_BIAS and statistics.pstdev(self.samples, mean) < self.MAX_STD:
                if self.bias is None:
                    self.bias = mean
                elif abs(mean - self.bias) <= self.MAX_MEAN_RESIDUAL:
                    duration_s = ((tick - self.start_tick) & 0xffffffff) / 1000.0
                    weight = -math.expm1(-duration_s / self.TIME_CONSTANT_S)
                    self.bias += weight * (mean - self.bias)
        self.samples.clear()
