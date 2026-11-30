"""Thread-safe runtime health state for the radar service."""

from __future__ import annotations

import threading
import time
from typing import Any, Mapping


class RadarHealthMonitor:
    """Summarize data-link health without exposing hardware objects to the UI."""

    def __init__(self, *, clock=time.time, monotonic=time.monotonic):
        self._clock = clock
        self._monotonic = monotonic
        self._lock = threading.RLock()
        self._data_connected = False
        self._data_source = "serial_tlv"
        self._data_port = ""
        self._started_at_s: float | None = None
        self._last_frame_at_monotonic_s: float | None = None
        self._last_frame_num: int | None = None
        self._frames_parsed = 0
        self._bytes_received = 0
        self._parser_errors = 0
        self._malformed_packets = 0
        self._last_error: str | None = None

    def mark_serial_open(self, data_port: str) -> None:
        self._mark_data_open(data_port, "serial_tlv")

    def mark_tcp_open(self) -> None:
        self._mark_data_open("", "tcp_rpf1")

    def _mark_data_open(self, data_port: str, data_source: str) -> None:
        with self._lock:
            self._data_connected = True
            self._data_source = data_source
            self._data_port = data_port
            self._started_at_s = self._clock()
            self._last_frame_at_monotonic_s = None
            self._last_frame_num = None
            self._last_error = None

    def mark_bytes(self, count: int) -> None:
        with self._lock:
            self._bytes_received += max(0, int(count))

    def mark_frame(self, frame_num: int) -> None:
        with self._lock:
            self._last_frame_at_monotonic_s = self._monotonic()
            self._last_frame_num = int(frame_num)
            self._frames_parsed += 1
            self._last_error = None

    def mark_error(self, error: Exception | str, *, disconnected: bool = False) -> None:
        with self._lock:
            self._parser_errors += 1
            self._last_error = str(error)
            if disconnected:
                self._data_connected = False

    def mark_malformed_packet(self, reason: Exception | str) -> None:
        with self._lock:
            self._malformed_packets += 1
            self.mark_error(reason)

    def mark_serial_closed(self) -> None:
        self.mark_data_closed()

    def mark_data_closed(self) -> None:
        with self._lock:
            self._data_connected = False

    def snapshot(self, *, recording: Mapping[str, Any] | None = None, stale_after_s: float = 2.0) -> dict[str, Any]:
        with self._lock:
            now = self._monotonic()
            age_s = None if self._last_frame_at_monotonic_s is None else max(0.0, now - self._last_frame_at_monotonic_s)
            if not self._data_connected:
                data_status = "offline"
            elif age_s is None:
                data_status = "waiting_for_frame"
            elif age_s > stale_after_s:
                data_status = "stale"
            else:
                data_status = "streaming"
            return {
                "data_status": data_status,
                "data_port": self._data_port,
                "serial_connected": self._data_connected and self._data_source == "serial_tlv",
                "last_frame_age_s": age_s,
                "last_frame_num": self._last_frame_num,
                "frames_parsed": self._frames_parsed,
                "bytes_received": self._bytes_received,
                "parser_errors": self._parser_errors,
                "malformed_packets": self._malformed_packets,
                "last_error": self._last_error,
                "recording": dict(recording or {}),
            }
