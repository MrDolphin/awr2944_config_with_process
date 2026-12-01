"""Hardware-independent runtime helpers for radar recording and configuration."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import os
import queue
import threading
import time
from pathlib import Path
from typing import Any, Mapping


class ConfigPathError(ValueError):
    """Raised when a requested configuration escapes the configuration directory."""


def resolve_config_path(config_root: str | Path, filename: str, *, must_exist: bool = False) -> Path:
    """Return a safe ``.cfg`` path rooted under ``config_root``.

    The browser protocol accepts a filename, not an arbitrary path. Keeping this
    invariant here prevents accidental writes outside ``Config``.
    """

    if not isinstance(filename, str) or not filename:
        raise ConfigPathError("配置文件名不能为空")
    candidate = Path(filename)
    if candidate.name != filename or candidate.suffix != ".cfg":
        raise ConfigPathError("配置文件名必须是 Config 目录下的 .cfg 文件")

    root = Path(config_root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    path = (root / candidate.name).resolve()
    if path.parent != root:
        raise ConfigPathError("配置文件路径无效")
    if must_exist and not path.is_file():
        raise ConfigPathError("配置文件不存在")
    return path


def config_snapshot(path: str | Path | None) -> dict[str, Any]:
    """Capture a stable, serializable identity for the applied radar profile."""

    if not path:
        return {"name": None, "sha256": None, "content": None}
    config_path = Path(path)
    if not config_path.is_file():
        return {"name": config_path.name, "sha256": None, "content": None}
    content = config_path.read_text(encoding="utf-8")
    return {
        "name": config_path.name,
        "sha256": hashlib.sha256(content.encode("utf-8")).hexdigest(),
        "content": content,
    }


def validate_range_quick_check(options: Mapping[str, Any] | None) -> None:
    if options is None:
        return
    if not isinstance(options, Mapping):
        raise ValueError("距离核对参数格式无效")
    for key in ("truth_m", "search_half_width_m"):
        value = options.get(key)
        try:
            valid = type(value) in (int, float) and 0 < value and math.isfinite(value)
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError("激光距离和搜峰半宽必须是大于 0 的有限数值")


class _RangeProfileQuickCheck:
    """Summarize positive local peaks in persisted, physically scaled profiles."""

    def __init__(self, options: Mapping[str, Any] | None, config_hash: str | None):
        truth = float(options["truth_m"]) if options is not None else None
        half_width = float(options["search_half_width_m"]) if options is not None else None
        self._config_hash = config_hash
        self._lower_m = max(0, truth - half_width) if truth is not None else 0
        self._upper_m = truth + half_width if truth is not None else math.inf
        self._summary = dict(
            truth_m=truth, search_half_width_m=half_width, profile_frames=0, scaled_frames=0,
            config_mismatch_frames=0, peak_frames=0, bin_size_m=None, bin_count=None,
            last_peak_m=None, last_peak_bin=None, last_peak_value=None, max_peak_value=None,
            last_peak_frame_num=None, mean_peak_m=None, mean_error_m=None,
            min_peak_m=None, max_peak_m=None,
        )

    def observe(self, frame: Mapping[str, Any]) -> None:
        profile = frame.get("range_profile")
        if not profile:
            return
        summary = self._summary
        summary["profile_frames"] += 1
        summary["bin_count"] = len(profile) if summary["bin_count"] is None else summary["bin_count"]
        if frame.get("range_profile_config_sha256") != self._config_hash:
            summary["config_mismatch_frames"] += 1
            return
        step = frame.get("range_profile_bin_size_m")
        if step is None or step <= 0 or not math.isfinite(step * len(profile)):
            return
        summary["scaled_frames"] += 1
        summary["bin_size_m"] = step
        summary["bin_count"] = len(profile)
        lower_bin = max(1, math.ceil(min(len(profile) - 1, self._lower_m / step)))
        upper_bin = math.floor(min(len(profile) - 2, self._upper_m / step))
        peak_value, peak_bin = 0, None
        for i in range(lower_bin, upper_bin + 1):
            if profile[i] > peak_value and profile[i - 1] < profile[i] >= profile[i + 1]:
                peak_value, peak_bin = profile[i], i
        if peak_bin is None:
            return
        distance = peak_bin * step
        count = summary["peak_frames"] + 1
        previous_mean = summary["mean_peak_m"]
        mean = distance if previous_mean is None else previous_mean + (distance - previous_mean) / count
        truth = summary["truth_m"]
        summary.update(
            peak_frames=count, last_peak_m=distance, last_peak_bin=peak_bin,
            last_peak_value=peak_value,
            max_peak_value=peak_value if count == 1 else max(summary["max_peak_value"], peak_value),
            last_peak_frame_num=frame["frame_num"],
            mean_peak_m=mean, mean_error_m=mean - truth if truth is not None else None,
            min_peak_m=distance if count == 1 else min(summary["min_peak_m"], distance),
            max_peak_m=distance if count == 1 else max(summary["max_peak_m"], distance),
        )

    def snapshot(self) -> dict[str, Any]:
        return self._summary.copy()


class PointCloudRecorder:
    """Record replayable frames without making the serial parser wait for disk I/O.

    Frames are accepted through a bounded queue.  When storage cannot keep up,
    the recorder reports dropped frames rather than slowing or crashing the
    radar serial thread.  Each persisted frame is flushed; ``sync_every_frames``
    controls the stronger (but slower) OS-level sync cadence. A clean stop
    always syncs; an unclean shutdown may lose the most recent sync interval.
    """

    def __init__(
        self,
        capture_root: str | Path,
        *,
        clock=time.time,
        monotonic=time.monotonic,
        max_queue_size: int = 256,
        sync_every_frames: int = 100,
    ):
        self._capture_root = Path(capture_root)
        self._clock = clock
        self._monotonic = monotonic
        self._lock = threading.RLock()
        self._capture_dir: Path | None = None
        self._metadata_path: Path | None = None
        self._frames_file = None
        self._raw_file = None
        self._points_file = None
        self._motor_file = None
        self._registration_file = None
        self._turn_diagnostics_file = None
        self._map_resets_file = None
        self._points_writer = None
        self._frames = 0
        self._points = 0
        self._motor_samples = 0
        self._registration_events = 0
        self._turn_diagnostics = 0
        self._map_resets = 0
        self._last_frame: int | None = None
        self._queue: queue.Queue[tuple[str, Mapping[str, Any], bytes | None] | None] | None = None
        self._writer_thread: threading.Thread | None = None
        self._max_queue_size = max_queue_size
        self._sync_every_frames = sync_every_frames
        self._dropped_frames = 0
        self._dropped_motor_samples = 0
        self._dropped_registration_events = 0
        self._dropped_turn_diagnostics = 0
        self._dropped_map_resets = 0
        self._writer_error: str | None = None
        self._accepting = False
        self._quick_check: _RangeProfileQuickCheck | None = None

    def start(self, active_config: Mapping[str, Any] | None = None,
              *, registration: Mapping[str, Any] | None = None,
              quick_check: Mapping[str, Any] | None = None) -> str:
        with self._lock:
            if self._capture_dir is not None:
                return str(self._capture_dir)
            validate_range_quick_check(quick_check)
            config = dict(active_config or {})
            profile_check = _RangeProfileQuickCheck(quick_check, config.get("sha256"))

            timestamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self._clock()))
            capture_dir = self._capture_root / f"capture_{timestamp}"
            suffix = 1
            while capture_dir.exists():
                capture_dir = self._capture_root / f"capture_{timestamp}_{suffix:02d}"
                suffix += 1
            created_paths: list[Path] = []
            try:
                capture_dir.mkdir(parents=True)
                self._frames_file = (capture_dir / "frames.jsonl").open("w", encoding="utf-8")
                created_paths.append(capture_dir / "frames.jsonl")
                self._raw_file = (capture_dir / "frames.tlv").open("wb")
                created_paths.append(capture_dir / "frames.tlv")
                self._points_file = (capture_dir / "points.csv").open("w", newline="", encoding="utf-8")
                created_paths.append(capture_dir / "points.csv")
                self._motor_file = (capture_dir / "motor_samples.jsonl").open("w", encoding="utf-8")
                created_paths.append(capture_dir / "motor_samples.jsonl")
                self._registration_file = (capture_dir / "live_registration.jsonl").open("w", encoding="utf-8")
                created_paths.append(capture_dir / "live_registration.jsonl")
                self._turn_diagnostics_file = (capture_dir / "turn_diagnostics.jsonl").open("w", encoding="utf-8")
                created_paths.append(capture_dir / "turn_diagnostics.jsonl")
                self._map_resets_file = (capture_dir / "map_resets.jsonl").open("w", encoding="utf-8")
                created_paths.append(capture_dir / "map_resets.jsonl")
                self._points_writer = csv.writer(self._points_file)
                self._points_writer.writerow([
                    "record_index", "host_time_s", "frame_num", "point_index", "x_m", "y_m", "z_m", "v_mps", "snr_db", "noise_db"
                ])
                metadata = {
                    "schema_version": 4,
                    "started_at_s": self._clock(),
                    "active_config": config,
                    "registration": dict(registration or {}),
                    "recording_status": "active",
                    "files": {
                        "frames": "frames.jsonl", "raw_tlv": "frames.tlv", "points": "points.csv",
                        "motor_samples": "motor_samples.jsonl",
                        "live_registration": "live_registration.jsonl",
                        "turn_diagnostics": "turn_diagnostics.jsonl",
                        "map_resets": "map_resets.jsonl",
                    },
                    "recording_policy": {
                        "max_queue_size": self._max_queue_size,
                        "sync_every_frames": self._sync_every_frames,
                    },
                }
                metadata_path = capture_dir / "metadata.json"
                metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
                created_paths.append(metadata_path)
            except Exception:
                self._close_files()
                for path in created_paths:
                    try:
                        path.unlink()
                    except OSError:
                        pass
                try:
                    capture_dir.rmdir()
                except OSError:
                    pass
                raise
            self._capture_dir = capture_dir
            self._metadata_path = metadata_path
            self._frames = 0
            self._points = 0
            self._motor_samples = 0
            self._registration_events = 0
            self._turn_diagnostics = 0
            self._map_resets = 0
            self._last_frame = None
            self._dropped_frames = 0
            self._dropped_motor_samples = 0
            self._dropped_registration_events = 0
            self._dropped_turn_diagnostics = 0
            self._dropped_map_resets = 0
            self._writer_error = None
            self._quick_check = profile_check
            self._accepting = True
            self._queue = queue.Queue(maxsize=self._max_queue_size)
            self._writer_thread = threading.Thread(target=self._writer_loop, name="pointcloud-recorder", daemon=True)
            self._writer_thread.start()
            return str(capture_dir)

    def record_frame(self, frame: Mapping[str, Any], raw_packet: bytes | None = None) -> bool:
        """Persist one frame, including empty frames, and return whether it was new."""

        with self._lock:
            if not self._accepting or self._queue is None or self._writer_error is not None:
                return False
            frame_num = int(frame.get("frame_num", -1))
            if frame_num == self._last_frame:
                return False
            payload = ("frame", dict(frame), raw_packet)
            try:
                self._queue.put_nowait(payload)
            except queue.Full:
                self._dropped_frames += 1
                return False
            self._last_frame = frame_num
            return True

    def record_motor_sample(self, sample: Mapping[str, Any]) -> bool:
        """Queue a read-only encoder result and the host query time bracket."""
        try:
            start = float(sample["query_started_monotonic_s"])
            end = float(sample["query_completed_monotonic_s"])
            angle = float(sample["angle_deg"])
            speed = sample.get("speed_rpm")
            if not all(math.isfinite(value) for value in (start, end, angle)) or end < start:
                raise ValueError("invalid motor sample time or angle")
            if speed is not None and not math.isfinite(float(speed)):
                raise ValueError("invalid motor sample speed")
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("motor sample requires finite query times and angle") from exc
        payload = {
            "query_started_monotonic_s": start,
            "query_completed_monotonic_s": end,
            "angle_deg": angle,
            "speed_rpm": float(speed) if speed is not None else None,
            "enabled": sample.get("enabled"),
            "time_basis": "host_monotonic_query_bracket",
        }
        with self._lock:
            if not self._accepting or self._queue is None or self._writer_error is not None:
                return False
            try:
                self._queue.put_nowait(("motor", payload, None))
            except queue.Full:
                self._dropped_motor_samples += 1
                return False
            return True

    def record_registration_event(self, event: Mapping[str, Any]) -> bool:
        """Queue one live frame-registration decision for later analysis."""
        try:
            frame_num = int(event["frame_num"])
            frame_time = float(event["host_monotonic_s"])
            status = event["status"]
            if not math.isfinite(frame_time) or not isinstance(status, str) or not status:
                raise ValueError("invalid registration event")
            payload = dict(event)
            payload.update({"frame_num": frame_num, "host_monotonic_s": frame_time, "status": status})
            for key in (
                "yaw_deg", "sample_gap_s", "angular_span_deg",
                "before_sample_midpoint_s", "after_sample_midpoint_s",
                "before_query_duration_s", "after_query_duration_s",
            ):
                if payload.get(key) is not None and not math.isfinite(float(payload[key])):
                    raise ValueError("registration event metrics must be finite")
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("registration event requires frame, time, and status") from exc
        with self._lock:
            if not self._accepting or self._queue is None or self._writer_error is not None:
                return False
            try:
                self._queue.put_nowait(("registration", payload, None))
            except queue.Full:
                self._dropped_registration_events += 1
                return False
            return True

    def record_turn_diagnostics(self, summary: Mapping[str, Any]) -> bool:
        """Queue one completed turn; keep summaries out of per-frame logs."""
        with self._lock:
            if not self._accepting or self._queue is None or self._writer_error is not None:
                return False
            try:
                self._queue.put_nowait(("turn", dict(summary), None))
            except queue.Full:
                self._dropped_turn_diagnostics += 1
                return False
            return True

    def record_map_reset(self, event: Mapping[str, Any]) -> bool:
        """Queue an actual map invalidation separately from frame decisions."""
        with self._lock:
            if not self._accepting or self._queue is None or self._writer_error is not None:
                return False
            try:
                self._queue.put_nowait(("map_reset", dict(event), None))
            except queue.Full:
                self._dropped_map_resets += 1
                return False
            return True

    def stop(self) -> dict[str, Any]:
        with self._lock:
            writer_queue = self._queue
            writer_thread = self._writer_thread
            self._accepting = False
        if writer_queue is not None:
            writer_queue.put(None)
        if writer_thread is not None:
            writer_thread.join()
        with self._lock:
            try:
                self._flush(sync=True)
            except OSError as exc:
                self._writer_error = self._writer_error or f"final sync failed: {exc}"
            self._close_files()
            status = self.status()
            self._persist_completion_status(status)
            status["writer_error"] = self._writer_error
            self._queue = None
            self._writer_thread = None
            self._capture_dir = None
            self._metadata_path = None
            self._last_frame = None
            self._quick_check = None
            return status

    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._capture_dir is not None,
                "capture_id": self._capture_dir.name if self._capture_dir else "",
                "path": str(self._capture_dir) if self._capture_dir else "",
                "frames": self._frames,
                "rows": self._points,
                "points": self._points,
                "motor_samples": self._motor_samples,
                "registration_events": self._registration_events,
                "turn_diagnostics": self._turn_diagnostics,
                "map_resets": self._map_resets,
                "queued_frames": self._queue.qsize() if self._queue is not None else 0,
                "dropped_frames": self._dropped_frames,
                "dropped_motor_samples": self._dropped_motor_samples,
                "dropped_registration_events": self._dropped_registration_events,
                "dropped_turn_diagnostics": self._dropped_turn_diagnostics,
                "dropped_map_resets": self._dropped_map_resets,
                "writer_error": self._writer_error,
                "quick_check": self._quick_check.snapshot() if self._quick_check is not None else None,
            }

    def _writer_loop(self) -> None:
        assert self._queue is not None
        while True:
            payload = self._queue.get()
            try:
                if payload is None:
                    return
                with self._lock:
                    failed = self._writer_error is not None
                if not failed:
                    kind, data, raw_packet = payload
                    if kind == "frame":
                        self._write_frame(data, raw_packet)
                    elif kind == "motor":
                        self._write_motor_sample(data)
                    elif kind == "registration":
                        self._write_registration_event(data)
                    elif kind == "turn":
                        with self._lock:
                            self._turn_diagnostics_file.write(json.dumps(data, ensure_ascii=False) + "\n")
                            self._turn_diagnostics_file.flush()
                            self._turn_diagnostics += 1
                    elif kind == "map_reset":
                        with self._lock:
                            self._map_resets_file.write(json.dumps(data, ensure_ascii=False) + "\n")
                            self._map_resets_file.flush()
                            self._map_resets += 1
                    else:
                        raise ValueError(f"unknown capture record kind: {kind}")
            except Exception as exc:
                with self._lock:
                    self._writer_error = f"{type(exc).__name__}: {exc}"
                    self._accepting = False
            finally:
                self._queue.task_done()

    def _write_frame(self, frame: Mapping[str, Any], raw_packet: bytes | None) -> None:
        with self._lock:
            if self._frames_file is None or self._points_writer is None:
                return
            host_time_s = float(frame.get("host_time_s", self._clock()))
            raw_offset = self._raw_file.tell() if self._raw_file is not None else None
            raw_length = len(raw_packet or b"")
            if raw_packet and self._raw_file is not None:
                self._raw_file.write(raw_packet)
            points = list(frame.get("points") or [])
            frame_record = {
                "record_index": self._frames,
                "host_time_s": host_time_s,
                "host_monotonic_s": frame.get("host_monotonic_s", self._monotonic()),
                "frame_num": int(frame.get("frame_num", -1)),
                "device_time_cpu_cycles": frame.get("device_time_cpu_cycles"),
                "detected_object_count": frame.get("detected_object_count"),
                "point_count": len(points),
                "side_info_count": frame.get("side_info_count", 0),
                "tlv_types": frame.get("tlv_types", []),
                "raw_offset": raw_offset,
                "raw_length": raw_length,
            }
            self._frames_file.write(json.dumps(frame_record, ensure_ascii=False) + "\n")
            for index, point in enumerate(points):
                self._points_writer.writerow([
                    frame_record["record_index"], f"{host_time_s:.6f}", frame_record["frame_num"], index,
                    point.get("x", ""), point.get("y", ""), point.get("z", ""), point.get("v", ""),
                    point.get("snr", ""), point.get("noise", ""),
                ])
            self._frames += 1
            self._points += len(points)
            self._quick_check.observe(frame)
            sync = self._sync_every_frames > 0 and self._frames % self._sync_every_frames == 0
        # The writer thread owns these files until stop() joins it. Disk sync must
        # not hold the lock used by record_frame() on the serial-reading path.
        self._flush(sync=sync)

    def _write_motor_sample(self, sample: Mapping[str, Any]) -> None:
        with self._lock:
            if self._motor_file is None:
                return
            self._motor_file.write(json.dumps(sample, ensure_ascii=False) + "\n")
            self._motor_file.flush()
            self._motor_samples += 1

    def _write_registration_event(self, event: Mapping[str, Any]) -> None:
        with self._lock:
            if self._registration_file is None:
                return
            self._registration_file.write(json.dumps(event, ensure_ascii=False) + "\n")
            self._registration_file.flush()
            self._registration_events += 1

    def _flush(self, *, sync: bool = False) -> None:
        for file_obj in (self._frames_file, self._raw_file, self._points_file,
                         self._motor_file, self._registration_file, self._turn_diagnostics_file,
                         self._map_resets_file):
            if file_obj is not None:
                file_obj.flush()
                if sync:
                    os.fsync(file_obj.fileno())

    def _close_files(self) -> None:
        for file_obj in (self._frames_file, self._raw_file, self._points_file,
                         self._motor_file, self._registration_file, self._turn_diagnostics_file,
                         self._map_resets_file):
            if file_obj is not None:
                try:
                    file_obj.close()
                except OSError as exc:
                    self._writer_error = self._writer_error or f"file close failed: {exc}"
        self._frames_file = self._raw_file = self._points_file = self._motor_file = None
        self._registration_file = self._points_writer = None
        self._turn_diagnostics_file = None
        self._map_resets_file = None

    def _persist_completion_status(self, status: Mapping[str, Any]) -> None:
        """Make capture quality available to later offline replay and field triage."""

        if self._metadata_path is None:
            return
        try:
            metadata = json.loads(self._metadata_path.read_text(encoding="utf-8"))
            metadata.update({
                "recording_status": "failed" if status["writer_error"] else (
                    "completed_with_drops" if status["dropped_frames"] or status["dropped_motor_samples"]
                    or status["dropped_registration_events"] or status["dropped_turn_diagnostics"]
                    or status["dropped_map_resets"]
                    else "completed"
                ),
                "completed_at_s": self._clock(),
                "frames": status["frames"],
                "points": status["points"],
                "motor_samples": status["motor_samples"],
                "registration_events": status["registration_events"],
                "turn_diagnostics": status["turn_diagnostics"],
                "map_resets": status["map_resets"],
                "dropped_frames": status["dropped_frames"],
                "dropped_motor_samples": status["dropped_motor_samples"],
                "dropped_registration_events": status["dropped_registration_events"],
                "dropped_turn_diagnostics": status["dropped_turn_diagnostics"],
                "dropped_map_resets": status["dropped_map_resets"],
                "writer_error": status["writer_error"],
                "quick_check": status["quick_check"],
            })
            temporary_path = self._metadata_path.with_suffix(".json.tmp")
            with temporary_path.open("w", encoding="utf-8") as handle:
                json.dump(metadata, handle, ensure_ascii=False, indent=2)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary_path, self._metadata_path)
        except (OSError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self._writer_error = self._writer_error or f"metadata update failed: {exc}"
