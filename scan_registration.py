"""Pure, conservative encoder-to-radar-frame registration primitives.

The caller must supply monotonic times from the same host clock. Radar packet
parse time is *not* the RF acquisition time; a registered result based on it
remains provisional until device/host latency is measured in the field.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Any, Mapping


HOST_PARSE_CLOCK = "host_packet_parse_monotonic"
FRAME_COUNTER_CLOCK = "frame_counter_x_cfg_period_estimate_only"
DEVICE_CPU_CLOCK = "device_cpu_cycles_linear_regression"


class DeviceCycleClock:
    """Map one device clock epoch into host monotonic time using recent packets."""

    def __init__(self) -> None:
        self._samples: deque[tuple[int, float]] = deque(maxlen=64)
        self._last_cycles = 0
        self._fit: tuple[int, float, float] | None = None

    def _start_epoch(self, cycles: int, host_time: float) -> None:
        self._samples.clear()
        self._samples.append((0, host_time))
        self._last_cycles = cycles
        self._fit = None

    def observe(self, cycles: Any, host_time: float) -> tuple[float | None, str | None]:
        if type(cycles) is not int or not 0 <= cycles < 2**32:
            return None, "invalid_device_clock_counter"
        if not self._samples:
            self._start_epoch(cycles, host_time)
            return host_time, None

        step = (cycles - self._last_cycles) % 2**32
        if step == 0:
            return None, "duplicate_device_clock_counter"
        unwrapped = self._samples[-1][0] + step
        if self._fit is not None:
            origin, intercept, slope = self._fit
            predicted = intercept + slope * (unwrapped - origin)
        else:
            predicted = host_time
        if step > 2**31 or abs(predicted - host_time) > 0.1:
            self._start_epoch(cycles, host_time)
            return host_time, "device_clock_reset"

        self._last_cycles = cycles
        self._samples.append((unwrapped, host_time))
        origin, host_origin = self._samples[0]
        if unwrapped == origin:
            return host_time, None
        x_mean = sum(count - origin for count, _ in self._samples) / len(self._samples)
        y_mean = math.fsum(stamp - host_origin for _, stamp in self._samples) / len(self._samples)
        variance = covariance = 0.0
        for count, stamp in self._samples:
            dx = (count - origin) - x_mean
            variance += dx * dx
            covariance += dx * ((stamp - host_origin) - y_mean)
        slope = covariance / variance
        if slope <= 0:
            self._start_epoch(cycles, host_time)
            return host_time, "device_clock_reset"
        intercept = host_origin + (y_mean - slope * x_mean)
        self._fit = (origin, intercept, slope)
        return intercept + slope * (unwrapped - origin), None


@dataclass(frozen=True)
class AngleSample:
    query_started_monotonic_s: float
    query_completed_monotonic_s: float
    angle_deg: float

    @property
    def midpoint_s(self) -> float:
        return (self.query_started_monotonic_s + self.query_completed_monotonic_s) / 2.0

    @property
    def query_duration_s(self) -> float:
        return self.query_completed_monotonic_s - self.query_started_monotonic_s


@dataclass(frozen=True)
class Registration:
    status: str
    yaw_deg: float | None = None
    sample_gap_s: float | None = None
    angular_span_deg: float | None = None
    time_basis: str = HOST_PARSE_CLOCK


class EncoderDirectionVerifier:
    """Infer encoder trend after enough measured travel; never guess a large wrap."""

    def __init__(self, *, min_travel_deg: float = 2.0,
                 max_step_deg: float = 90.0) -> None:
        if not math.isfinite(min_travel_deg) or min_travel_deg <= 0:
            raise ValueError("min_travel_deg must be positive")
        if not math.isfinite(max_step_deg) or not 0 < max_step_deg < 180:
            raise ValueError("max_step_deg must be between 0 and 180")
        self.min_travel_deg = float(min_travel_deg)
        self.max_step_deg = float(max_step_deg)
        self.previous_angle_deg: float | None = None
        self.travel_deg = 0.0
        self.direction: int | None = None

    def add_angle(self, angle_deg: float) -> int | None:
        angle = float(angle_deg)
        if not math.isfinite(angle):
            raise ValueError("encoder angle must be finite")
        if self.previous_angle_deg is None:
            self.previous_angle_deg = angle
            return None
        delta = (angle - self.previous_angle_deg + 180.0) % 360.0 - 180.0
        self.previous_angle_deg = angle
        if abs(delta) > self.max_step_deg:
            raise ValueError("encoder step is too large to infer direction safely")
        self.travel_deg += delta
        if abs(self.travel_deg) >= self.min_travel_deg:
            self.direction = 1 if self.travel_deg > 0 else -1
        return self.direction


def estimate_frame_yaw(
    frame_parse_monotonic_s: float,
    before: AngleSample,
    after: AngleSample,
    *,
    direction: int,
    zero_deg: float = 0.0,
    mounting_yaw_deg: float = 0.0,
    max_gap_s: float = 0.1,
    max_query_duration_s: float = 0.05,
    max_span_deg: float = 10.0,
    max_possible_rpm: float = 130.0,
) -> Registration:
    """Interpolate a single-turn encoder angle only between trustworthy samples.

    ``direction`` is +1 for increasing encoder angles, -1 for decreasing.
    Samples that could cover >=180 degrees at ``max_possible_rpm`` are rejected
    because single-turn readings cannot reveal a hidden full revolution.
    A rejected frame must not be plotted at a guessed azimuth.
    """
    if direction not in (-1, 1):
        raise ValueError("direction must be +1 or -1")
    if not all(math.isfinite(value) for value in (
        frame_parse_monotonic_s, before.query_started_monotonic_s,
        before.query_completed_monotonic_s, before.angle_deg,
        after.query_started_monotonic_s, after.query_completed_monotonic_s,
        after.angle_deg, zero_deg, mounting_yaw_deg,
    )):
        raise ValueError("timestamps and angles must be finite")
    limits = (max_gap_s, max_query_duration_s, max_span_deg, max_possible_rpm)
    if not all(math.isfinite(value) and value > 0 for value in limits):
        raise ValueError("quality limits must be positive")
    if before.query_duration_s < 0 or after.query_duration_s < 0:
        raise ValueError("query completion cannot precede its start")

    start_s, end_s = before.midpoint_s, after.midpoint_s
    if end_s <= start_s or not start_s <= frame_parse_monotonic_s <= end_s:
        return Registration("unbracketed")
    gap_s = end_s - start_s
    if gap_s > max_gap_s:
        return Registration("sample_gap", sample_gap_s=gap_s)
    if max(before.query_duration_s, after.query_duration_s) > max_query_duration_s:
        return Registration("query_duration", sample_gap_s=gap_s)
    if gap_s * max_possible_rpm * 6.0 >= 180.0:
        return Registration("ambiguous_wrap", sample_gap_s=gap_s)

    forward_span = (direction * (after.angle_deg - before.angle_deg)) % 360.0
    if forward_span >= 180.0:
        return Registration("ambiguous_wrap", sample_gap_s=gap_s,
                            angular_span_deg=forward_span)
    if forward_span > max_span_deg:
        return Registration("angular_span", sample_gap_s=gap_s,
                            angular_span_deg=forward_span)

    fraction = (frame_parse_monotonic_s - start_s) / gap_s
    angle = before.angle_deg + direction * forward_span * fraction
    yaw = (angle - zero_deg + mounting_yaw_deg) % 360.0
    return Registration("registered", yaw, gap_s, forward_span)


def register_points(
    points: list[Mapping[str, Any]],
    registration: Registration,
    *,
    mounting_roll_deg: float = 0.0,
) -> list[dict[str, Any]] | None:
    """Apply installation roll about local forward y, then turntable yaw about z.

    Coordinates are local x=lateral, y=forward, z=up. The roll sign and
    electrical/mechanical zero require target-based physical calibration.
    """
    if registration.status != "registered" or registration.yaw_deg is None:
        return None
    if not math.isfinite(mounting_roll_deg):
        raise ValueError("mounting roll must be finite")
    roll = math.radians(mounting_roll_deg)
    yaw = math.radians(registration.yaw_deg)
    cr, sr = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(yaw), math.sin(yaw)
    transformed = []
    for point in points:
        x, y, z = float(point["x"]), float(point["y"]), float(point["z"])
        rolled_x, rolled_z = x * cr + z * sr, -x * sr + z * cr
        result = dict(point)
        result.update({"x": rolled_x * cy - y * sy,
                       "y": rolled_x * sy + y * cy,
                       "z": rolled_z})
        transformed.append(result)
    return transformed
