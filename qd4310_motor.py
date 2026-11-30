"""QD4310 USB serial speed control; importing never enables motion."""

import math
import os
import re
import threading
import time

import serial


MIN_RPM = 0.1
MAX_RPM = 130.0


def status_poll_period_ns(
    rpm: float, *, max_span_deg: float = 10.0, max_period_ms: float = 20.0,
    min_period_ms: float = 2.0, safety_factor: float = 0.7,
) -> int:
    """Return a bounded poll period for the commanded speed and angle budget."""
    limits = (rpm, max_span_deg, max_period_ms, min_period_ms, safety_factor)
    try:
        valid = all(type(value) in (int, float) and math.isfinite(value) for value in limits)
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError("status poll speed and limits must be finite numbers")
    rpm = validate_rpm(rpm)
    if not 0 < max_span_deg < 180 or not 0 < safety_factor <= 1:
        raise ValueError("status poll max_span_deg must be in (0, 180) and safety_factor in (0, 1]")
    if not 0 < min_period_ms <= max_period_ms or not math.isfinite(max_period_ms * 1e6):
        raise ValueError("status poll periods must be positive, finite and ordered")
    min_period_ns = math.ceil(min_period_ms * 1e6)
    max_period_ns = math.floor(max_period_ms * 1e6)
    if min_period_ms < 1e-6 or min_period_ns > max_period_ns:
        raise ValueError("status poll period bounds must allow a period of at least one nanosecond")
    angular_budget_ns = max_span_deg * 1e9 / (rpm * 6.0)
    return min(max_period_ns, max(min_period_ns, math.floor(safety_factor * angular_budget_ns)))


def next_status_poll(start_ns: int, completed_ns: int, period_ns: int) -> tuple[int, int]:
    """Return the next grid slot and number of skipped slots, without catch-up.

    The caller supplies monotonic ticks; this function performs no sleep or I/O.
    A slot precisely at completion is available. Older slots are skipped.
    """
    if (any(type(tick) is not int for tick in (start_ns, completed_ns, period_ns))
            or completed_ns < start_ns or period_ns <= 0):
        raise ValueError("status poll times must be ordered integer ticks with a positive period")
    following = start_ns + period_ns
    skipped = max(0, (completed_ns - following + period_ns - 1) // period_ns)
    return following + skipped * period_ns, skipped


def validate_direction(value):
    if value not in ("cw", "ccw"):
        raise ValueError("QD4310 direction must be cw or ccw")
    return value


def parse_qdrive_status(response):
    """Parse the motor's USB status, whose angle wraps once per revolution."""
    message = response.decode("utf-8", errors="replace")
    if "Motor Status:" not in message:
        return None
    block = message.rsplit("Motor Status:", 1)[-1]
    angle = re.search(r"(?mi)^\s*Angle\s*:\s*([-+]?\d+(?:\.\d+)?)\s*rad\b", block)
    speed = re.search(r"(?mi)^\s*Speed\s*:\s*([-+]?\d+(?:\.\d+)?)\s*rpm\b", block)
    state = re.search(r"(?mi)^\s*Status\s*:\s*(enabled|disabled)\s*$", block)
    if angle is None or speed is None or state is None:
        return None
    angle_rad, speed_rpm = float(angle.group(1)), float(speed.group(1))
    if not math.isfinite(angle_rad) or not math.isfinite(speed_rpm):
        return None
    return {"angle_deg": math.degrees(angle_rad) % 360.0,
            "speed_rpm": speed_rpm, "enabled": state.group(1).lower() == "enabled"}


def _comports():
    from serial.tools import list_ports
    return list_ports.comports()


def list_qdrive_ports():
    """Find QDrive USB serial devices, without opening or commanding any port."""
    by_id_dir = "/dev/serial/by-id"
    aliases = ([f"{by_id_dir}/{name}" for name in os.listdir(by_id_dir)]
               if os.path.isdir(by_id_dir) else [])
    matches = []
    for port in _comports():
        if port.vid != 0x0483 or port.pid != 0x5741:
            continue
        if "qdrive" not in ((port.product or "") + " " + (port.description or "")).lower():
            continue
        stable_paths = [alias for alias in aliases
                        if os.path.realpath(alias) == os.path.realpath(port.device)]
        matches.append(sorted(stable_paths)[0] if stable_paths else port.device)
    return sorted(set(matches))


def resolve_qd4310_port(port_spec):
    if port_spec != "auto":
        return port_spec
    candidates = list_qdrive_ports()
    if not candidates:
        raise RuntimeError("No QD4310 QDrive USB serial device found")
    if len(candidates) != 1:
        raise RuntimeError(f"Multiple QD4310 QDrive USB devices found: {candidates}; configure a specific /dev/serial/by-id/ path")
    return candidates[0]


def validate_rpm(value):
    try:
        rpm = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError("QD4310 rpm must be a number") from exc
    if not math.isfinite(rpm) or not MIN_RPM <= rpm <= MAX_RPM:
        raise ValueError(f"QD4310 rpm must be between {MIN_RPM} and {MAX_RPM}")
    return rpm


class Qd4310Motor:
    def __init__(self, port):
        if not port:
            raise ValueError("QD4310 USB serial port is not configured")
        self.port = port
        self._serial = None
        self._lock = threading.Lock()

    @staticmethod
    def _speed_command(rpm, direction="ccw"):
        validate_direction(direction)
        signed_rpm = -rpm if direction == "cw" else rpm
        return f"ctrl speed {signed_rpm:g}\n".encode("ascii")

    @staticmethod
    def _write(conn, command):
        if conn.write(command) != len(command):
            raise OSError("QD4310 USB serial command was only partly written")

    def start(self, rpm, direction="ccw"):
        rpm = validate_rpm(rpm)
        direction = validate_direction(direction)
        with self._lock:
            if self._serial is not None:
                raise RuntimeError("QD4310 motor is already enabled")
            port = resolve_qd4310_port(self.port)
            conn = serial.Serial(port, baudrate=115200, timeout=0.005, write_timeout=0.5)
            try:
                self._write(conn, b"enable\n")
                self._write(conn, self._speed_command(rpm, direction))
            except Exception:
                for command in (b"ctrl speed 0\n", b"disable\n"):
                    try:
                        self._write(conn, command)
                    except Exception:
                        pass
                conn.close()
                raise
            self._serial = conn

    def set_speed(self, rpm, direction="ccw"):
        rpm = validate_rpm(rpm)
        direction = validate_direction(direction)
        with self._lock:
            if self._serial is None:
                raise RuntimeError("QD4310 motor is not running")
            self._write(self._serial, self._speed_command(rpm, direction))

    def read_status_timed(self):
        """Query status with host monotonic timestamps around the USB round-trip."""
        with self._lock:
            if self._serial is None:
                raise RuntimeError("QD4310 motor is not running")
            conn = self._serial
            query_start = time.monotonic()
            if conn.in_waiting:
                conn.read(conn.in_waiting)
            self._write(conn, b"status\n")
            response = bytearray()
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline and len(response) < 4096:
                response.extend(conn.read(min(conn.in_waiting or 1, 4096 - len(response))))
                if b"QDrive:/$" in response:
                    break
            query_end = time.monotonic()
            telemetry = parse_qdrive_status(bytes(response))
            if telemetry is None:
                return None
            return {
                **telemetry,
                "query_started_monotonic_s": query_start,
                "query_completed_monotonic_s": query_end,
            }

    def read_status(self):
        """Retain the original read-only single-turn status interface."""
        sample = self.read_status_timed()
        if sample is None:
            return None
        return {key: sample[key] for key in ("angle_deg", "speed_rpm", "enabled")}

    def stop(self):
        with self._lock:
            conn, self._serial = self._serial, None
            if conn is None:
                return
            first_error = None
            try:
                self._write(conn, b"ctrl speed 0\n")
            except Exception as exc:
                first_error = exc
            try:
                self._write(conn, b"disable\n")
            except Exception as exc:
                if first_error is None:
                    first_error = exc
            finally:
                conn.close()
            if first_error is not None:
                raise first_error
