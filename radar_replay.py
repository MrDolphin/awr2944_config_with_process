"""Safe, dependency-free access to recorded radar captures for offline replay."""

from __future__ import annotations

import base64
import csv
import hashlib
import json
import math
import statistics
import struct
from collections import Counter, deque
from itertools import islice
from pathlib import Path
from typing import Any, Iterator

from range_profile_axis import range_profile_bin_size_m
from scan_revolutions import analyze_revolutions
from tools.register_scan_capture import iter_packet_tlvs, read_indexed_packet


HISTORICAL_WINDOW_RECORDS = 1024
MAX_PROFILE_BYTES = 4096
TI_Q9_DB_PER_COUNT = 20.0 * math.log10(2.0) / 512.0
TLV2_LOCAL_PEAK_MIN_MARGIN_Q9 = 150


class CaptureAccessError(ValueError):
    """Raised when a capture request is invalid or its on-disk data is unusable."""


class CaptureCatalog:
    """Read captures under one root without exposing arbitrary filesystem paths."""

    def __init__(self, capture_root: str | Path):
        self._capture_root = Path(capture_root)

    def list_captures(self) -> list[dict[str, Any]]:
        if not self._capture_root.exists():
            return []
        captures = []
        for path in sorted(self._capture_root.glob("capture_*"), reverse=True):
            if path.is_symlink() or not path.is_dir() or path.resolve().parent != self._capture_root.resolve():
                continue
            try:
                metadata = self._read_metadata(path)
                frames = self._count_frames(path)
                active_config = metadata.get("active_config", {})
                captures.append({
                    "id": path.name,
                    "started_at_s": metadata.get("started_at_s"),
                    "active_config": {
                        "name": active_config.get("name"),
                        "sha256": active_config.get("sha256"),
                    } if isinstance(active_config, dict) else {},
                    "frames": frames,
                    "schema_version": metadata.get("schema_version"),
                    "recording_status": metadata.get("recording_status", "unknown"),
                    "dropped_frames": metadata.get("dropped_frames"),
                    "writer_error": metadata.get("writer_error"),
                })
            except (CaptureAccessError, OSError, json.JSONDecodeError):
                captures.append({"id": path.name, "invalid": True, "frames": 0})
        return captures

    def get_frame(self, capture_id: Any, record_index: Any, *, include_intensity: bool = False,
                  intensity_window: str = "rolling") -> dict[str, Any]:
        capture_dir = self._resolve_capture(capture_id)
        try:
            expected_index = int(record_index)
        except (TypeError, ValueError) as exc:
            raise CaptureAccessError("record index must be an integer") from exc
        window = deque(maxlen=HISTORICAL_WINDOW_RECORDS) if include_intensity else None
        frames = self._iter_frame_records(capture_dir)
        for frame in frames:
            if window is not None:
                window.append(frame)
            if frame.get("record_index") == expected_index:
                frame["points"] = self._read_points(capture_dir, expected_index)
                if window is not None:
                    records = list(window)
                    if intensity_window == "fixed_zero":
                        records.extend(islice(frames, HISTORICAL_WINDOW_RECORDS))
                    frame["historical_intensity"] = self._historical_intensity(
                        capture_dir, records, frame, fixed_zero=intensity_window == "fixed_zero"
                    )
                return frame
        raise CaptureAccessError("frame not found")

    def _historical_intensity(self, path: Path, records: list[dict[str, Any]], selected: dict,
                              *, fixed_zero: bool) -> dict[str, Any]:
        anchor = next(i for i, row in enumerate(records) if row is selected)
        start, end = 0, len(records)
        # Do not join across a restart (uint32 wrap is not a restart).
        for i in range(anchor, 0, -1):
            if not _ordered_archive_pair(records[i - 1], records[i]):
                start = i
                break
        for i in range(anchor + 1, len(records)):
            if not _ordered_archive_pair(records[i - 1], records[i]):
                end = i
                break
        records = records[start:end]
        result = dict(selected_status="raw_unavailable", selected_profile_u16le=None,
                      selected_registration_status=None, bin_size_m=None, spokes=[],
                      max_internal_gap_deg=None, gap_frames=None, internal_gaps=[],
                      time_basis=None, window_limit=HISTORICAL_WINDOW_RECORDS)
        result["window"] = dict(mode="fixed_zero" if fixed_zero else "rolling", complete=False,
                                start_record_index=selected["record_index"], end_record_index=selected["record_index"])
        raw_path = _archive_file(path, "frames.tlv")
        if raw_path is None:
            return result
        events = _historical_angles(path, {_record_identity(frame) for frame in records})
        direction = 0
        if fixed_zero:
            records, complete, direction = _fixed_zero_records(records, selected, events)
            result["window"]["complete"] = complete
        try:
            config = self._read_metadata(path).get("active_config")
        except (OSError, ValueError):
            config = None
        cfg = config.get("content") if isinstance(config, dict) else None
        if not isinstance(cfg, str) or hashlib.sha256(cfg.encode("utf-8")).hexdigest() != config.get("sha256"):
            cfg = None

        previous = None
        travel = 0.0
        gaps = []
        interval_records = []
        counts = {"malformed_packet": 0, "tlv2_missing": 0, "angle_unavailable": 0,
                  "registration_rejected": 0, "incompatible_profile": 0}
        profile_length = None
        with raw_path.open("rb") as raw:
            for frame in reversed(records):
                key = _record_identity(frame)
                event = events.get(key)
                event_status = event.get("status") if event else None
                if not isinstance(event_status, str):
                    event_status = None
                angle = event.get("yaw_deg") if event_status == "registered" else None
                yaw = _finite_number(angle) if type(angle) in (int, float) else None
                if yaw is not None:
                    yaw %= 360.0
                    if previous is not None:
                        last_yaw, last_key, last_event = previous
                        # Across a long gap, the shortest arc could hide a turn.
                        speeds = (_finite_number(e.get("max_possible_rpm")) or 130.0 for e in (event, last_event))
                        if not fixed_zero and (_angle_context(event) != _angle_context(last_event)
                                or (last_key[1] - key[1]) * 6 * max(130.0, *speeds) >= 180):
                            break
                        step = (last_yaw - yaw + 180) % 360 - 180
                        sign = 1 if step > 0 else -1 if step < 0 else 0
                        if not fixed_zero and sign and direction and sign != direction:
                            break
                        direction = direction or sign
                        travel += max(0.0, direction * step)
                        if not fixed_zero and travel >= 360 - 1e-8:
                            break
                    previous = yaw, key, event
                    if result["time_basis"] is None:
                        result["time_basis"] = event.get("time_basis")

                status, profile = _historical_profile(raw, frame)
                if profile:
                    profile_length = profile_length or len(profile)
                    if len(profile) != profile_length:
                        status, profile = "incompatible_profile", None
                    else:
                        status = ("registered" if yaw is not None else
                                  "registration_rejected" if event_status not in (None, "", "registered")
                                  else "angle_unavailable")
                encoded = base64.b64encode(profile).decode("ascii") if profile else None
                if frame is selected:
                    result.update(selected_status=status, selected_profile_u16le=encoded,
                                  selected_registration_status=event_status)
                if status in counts:
                    counts[status] += 1
                result["window"]["start_record_index"] = frame["record_index"]
                if frame is records[-1]:
                    result["window"]["end_record_index"] = frame["record_index"]
                if profile and yaw is not None:
                    spokes = result["spokes"]
                    if spokes:
                        later = spokes[-1]
                        # Track sweep travel too: a long real gap must not be reported as its complement.
                        if travel > later["travel"]:
                            gaps.append(dict(start_deg=yaw, end_deg=later["yaw_deg"], direction=direction,
                                             width_deg=travel - later["travel"],
                                             start_frame_num=frame["frame_num"], end_frame_num=later["frame_num"],
                                             start_record_index=frame["record_index"], end_record_index=later["record_index"],
                                             evidence=_archive_gap_evidence(frame, later, interval_records)))
                    spokes.append(dict(frame_num=frame["frame_num"], record_index=frame["record_index"],
                                       yaw_deg=yaw, profile_u16le=encoded, travel=travel))
                    interval_records.clear()
                elif result["spokes"]:
                    row = dict(frame_num=frame["frame_num"], record_index=frame["record_index"], status=status)
                    if status == "registration_rejected":
                        row["reason"] = event_status
                    interval_records.append(row)
        result["spokes"].reverse()
        for spoke in result["spokes"]:
            del spoke["travel"]
        if gaps:
            largest = max(gaps, key=lambda item: item["width_deg"])
            result.update(max_internal_gap_deg=largest["width_deg"],
                          gap_frames=[largest["start_frame_num"], largest["end_frame_num"]],
                          internal_gaps=list(reversed(gaps)))
        result["bin_size_m"] = range_profile_bin_size_m(cfg, profile_length // 2) if profile_length else None
        result["unpainted_records"] = counts
        return result

    def get_analysis(self, capture_id: Any) -> dict[str, Any]:
        """Build bounded, display-ready quality metrics for one recorded capture."""
        capture_dir = self._resolve_capture(capture_id)
        metadata = self._read_metadata(capture_dir)
        frames = list(self._iter_frame_records(capture_dir))
        point_metrics, point_rows = self._collect_point_analysis(capture_dir)
        active_config = metadata.get("active_config") if isinstance(metadata.get("active_config"), dict) else {}
        cfg_text, cfg_verified = _verified_config_text(active_config)
        tlv2_summary, tlv2_by_record = _analyze_tlv2_profiles(capture_dir, frames, cfg_text)
        continuity = _analyze_frame_continuity(frames)
        point_buckets = _analyze_point_range_buckets(point_rows)
        registration = _analyze_registration(capture_dir, metadata)
        trend = []
        frame_times = []

        for frame in frames:
            record_index = int(frame.get("record_index", -1))
            metrics = point_metrics.get(record_index, _empty_point_metrics())
            host_time_s = _finite_number(frame.get("host_time_s"))
            if host_time_s is not None:
                frame_times.append(host_time_s)
            frame_tlv2 = tlv2_by_record.get(record_index, {})
            trend.append({
                "record_index": record_index,
                "frame_num": frame.get("frame_num"),
                "host_time_s": host_time_s,
                "point_count": int(frame.get("point_count") or 0),
                "side_info_count": int(frame.get("side_info_count") or 0),
                "range_mean_m": _mean_or_none(metrics["ranges"]),
                "speed_abs_mean_mps": _mean_or_none(metrics["speed_abs"]),
                "snr_mean_db": _mean_or_none(metrics["snr"]),
                "noise_mean_db": _mean_or_none(metrics["noise"]),
                "tlv2_peak_bin": frame_tlv2.get("peak_bin"),
                "tlv2_peak_range_m": frame_tlv2.get("peak_range_m"),
                "tlv2_peak_q9": frame_tlv2.get("peak_q9"),
            })

        intervals_ms = [
            (right - left) * 1000.0
            for left, right in zip(frame_times, frame_times[1:])
            if right >= left
        ]
        raw_bytes = sum(int(frame.get("raw_length") or 0) for frame in frames)
        point_counts = [int(frame.get("point_count") or 0) for frame in frames]
        all_metrics = _merge_point_metrics(point_metrics.values())
        duration_s = (frame_times[-1] - frame_times[0]) if len(frame_times) > 1 else 0.0

        return {
            "capture_id": capture_dir.name,
            "summary": {
                "frame_count": len(frames),
                "point_count": sum(point_counts),
                "empty_frame_count": sum(1 for count in point_counts if count == 0),
                "duration_s": duration_s,
                "frames_per_second": (len(frames) - 1) / duration_s if duration_s > 0 else None,
                "points_per_frame": _distribution(point_counts),
                "frame_interval_ms": _distribution(intervals_ms),
                "range_m": _distribution(all_metrics["ranges"]),
                "speed_abs_mps": _distribution(all_metrics["speed_abs"]),
                "snr_db": _distribution(all_metrics["snr"]),
                "noise_db": _distribution(all_metrics["noise"]),
                "raw_bytes": raw_bytes,
                "dropped_frames": metadata.get("dropped_frames"),
                "dropped_queues": {
                    "frames": metadata.get("dropped_frames"),
                    "motor_samples": metadata.get("dropped_motor_samples"),
                    "registration_events": metadata.get("dropped_registration_events"),
                    "turn_diagnostics": metadata.get("dropped_turn_diagnostics"),
                    "map_resets": metadata.get("dropped_map_resets"),
                },
                "frame_continuity": continuity,
                "writer_error": metadata.get("writer_error"),
                "recording_status": metadata.get("recording_status", "unknown"),
                "quick_check": metadata.get("quick_check"),
                "tlv2_profile": tlv2_summary,
                "point_range_buckets": point_buckets,
                "registration": registration,
                "active_config": {
                    "name": active_config.get("name"),
                    "sha256": active_config.get("sha256"),
                    "cfg_sha256_verified": cfg_verified,
                },
            },
            "trend": trend,
        }

    def iter_frame_summaries(self, capture_id: Any, *, offset: Any = 0, limit: Any = 200) -> Iterator[dict[str, Any]]:
        capture_dir = self._resolve_capture(capture_id)
        try:
            start = max(0, int(offset))
            maximum = min(200, max(1, int(limit)))
        except (TypeError, ValueError) as exc:
            raise CaptureAccessError("offset and limit must be integers") from exc
        for index, frame in enumerate(self._iter_frame_records(capture_dir)):
            if index < start:
                continue
            if index >= start + maximum:
                break
            yield frame

    def _resolve_capture(self, capture_id: Any) -> Path:
        if not isinstance(capture_id, str) or not capture_id or Path(capture_id).name != capture_id:
            raise CaptureAccessError("invalid capture id")
        root = self._capture_root.resolve()
        candidate = (root / capture_id).resolve()
        if candidate.parent != root or not candidate.is_dir() or not candidate.name.startswith("capture_"):
            raise CaptureAccessError("capture not found")
        return candidate

    @staticmethod
    def _read_metadata(capture_dir: Path) -> dict[str, Any]:
        metadata_path = capture_dir / "metadata.json"
        with metadata_path.open("r", encoding="utf-8") as handle:
            metadata = json.load(handle)
        if not isinstance(metadata, dict):
            raise CaptureAccessError("invalid capture metadata")
        return metadata

    @staticmethod
    def _iter_frame_records(capture_dir: Path) -> Iterator[dict[str, Any]]:
        frames_path = capture_dir / "frames.jsonl"
        with frames_path.open("r", encoding="utf-8") as handle:
            for line in handle:
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                except json.JSONDecodeError:
                    if handle.tell() == frames_path.stat().st_size:
                        break
                    raise
                if not isinstance(record, dict):
                    raise CaptureAccessError("invalid frame record")
                yield record

    def _count_frames(self, capture_dir: Path) -> int:
        return sum(1 for _ in self._iter_frame_records(capture_dir))

    @classmethod
    def _point_metrics_by_frame(cls, capture_dir: Path) -> dict[int, dict[str, list[float]]]:
        metrics, _ = cls._collect_point_analysis(capture_dir)
        return metrics

    @staticmethod
    def _collect_point_analysis(
        capture_dir: Path,
    ) -> tuple[dict[int, dict[str, list[float]]], list[tuple[int, float, float | None, float | None]]]:
        points_path = capture_dir / "points.csv"
        metrics: dict[int, dict[str, list[float]]] = {}
        point_rows: list[tuple[int, float, float | None, float | None]] = []
        if not points_path.is_file():
            return metrics, point_rows
        with points_path.open("r", newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                try:
                    record_index = int(row["record_index"])
                except (KeyError, TypeError, ValueError):
                    continue
                frame_metrics = metrics.setdefault(record_index, _empty_point_metrics())
                x = _finite_number(row.get("x_m"))
                y = _finite_number(row.get("y_m"))
                z = _finite_number(row.get("z_m"))
                velocity = _finite_number(row.get("v_mps"))
                snr = _finite_number(row.get("snr_db"))
                noise = _finite_number(row.get("noise_db"))
                speed_abs = abs(velocity) if velocity is not None else None
                if x is not None and y is not None and z is not None:
                    range_m = math.sqrt(x * x + y * y + z * z)
                    frame_metrics["ranges"].append(range_m)
                    point_rows.append((record_index, range_m, snr, speed_abs))
                if speed_abs is not None:
                    frame_metrics["speed_abs"].append(speed_abs)
                if snr is not None:
                    frame_metrics["snr"].append(snr)
                if noise is not None:
                    frame_metrics["noise"].append(noise)
        return metrics, point_rows

    @staticmethod
    def _read_points(capture_dir: Path, record_index: int) -> list[dict[str, Any]]:
        points_path = capture_dir / "points.csv"
        if not points_path.is_file():
            return []
        with points_path.open("r", newline="", encoding="utf-8") as handle:
            rows = csv.DictReader(handle)
            return [
                {
                    "x": float(row["x_m"]),
                    "y": float(row["y_m"]),
                    "z": float(row["z_m"]),
                    "v": float(row["v_mps"]),
                    "snr": float(row["snr_db"]) if row["snr_db"] else None,
                    "noise": float(row["noise_db"]) if row["noise_db"] else None,
                }
                for row in rows
                if int(row["record_index"]) == record_index
            ]


def _finite_number(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _archive_file(path: Path, name: str) -> Path | None:
    candidate = path / name
    return candidate if not candidate.is_symlink() and candidate.is_file() and candidate.resolve().parent == path else None


def _record_identity(frame: dict) -> tuple[int, float] | None:
    number, stamp = frame.get("frame_num"), frame.get("host_monotonic_s")
    if (type(number) is int and 0 <= number < 2**32 and type(stamp) in (int, float)
            and math.isfinite(stamp)):
        return number, stamp
    return None


def _ordered_archive_pair(left: dict, right: dict) -> bool:
    a, b = _record_identity(left), _record_identity(right)
    return bool(a and b and b[1] > a[1] and 0 < (b[0] - a[0]) % 2**32 < 2**31)


def _fixed_zero_records(records: list[dict], selected: dict, events: dict) -> tuple[list[dict], bool, int]:
    """Select the archived zero-to-zero segment containing the chosen record."""
    anchor = _record_identity(selected)
    if anchor is None:
        return [selected], False, 0
    observed = []
    for index, row in enumerate(records):
        event = events.get(_record_identity(row))
        angle = event.get("yaw_deg") if event and event.get("status") == "registered" else None
        if type(angle) in (int, float) and math.isfinite(angle):
            observed.append((index, event))
    if not observed:
        return [selected], False, 0
    max_rpm = max([130.0] + [(_finite_number(e.get("max_possible_rpm")) or 130.0) for _, e in observed])
    # Infer direction locally from recorded yaw, not from the encoder sign/command.
    deltas = []
    for (_, a), (_, b) in zip(observed, observed[1:]):
        dt = b["host_monotonic_s"] - a["host_monotonic_s"]
        step = (b["yaw_deg"] - a["yaw_deg"] + 180) % 360 - 180
        if _angle_context(a) == _angle_context(b) and dt * 6 * max_rpm < 180 and 1e-6 < abs(step) < 180:
            deltas.append((abs((a["host_monotonic_s"] + b["host_monotonic_s"]) / 2 - anchor[1]), step))
    direction = -1 if deltas and min(deltas, key=lambda pair: pair[0])[1] < 0 else 1
    # Broad offline step bound retains visible gaps. The ambiguity guard in
    # analyze_revolutions still rejects intervals that could span half a turn.
    turns = analyze_revolutions([event for _, event in observed], direction=direction,
                                max_interval_s=1.0, max_step_deg=179.999, max_possible_rpm=max_rpm)["turns"]
    anchor_index = next(i for i, row in enumerate(records) if row is selected)
    for i, turn in enumerate(turns):
        indices = turn["event_indices"]
        start = observed[indices[0]][0]
        end = observed[indices[-1]][0] + 1
        if i == 0:
            start = 0
        if i + 1 == len(turns):
            end = len(records)
        elif turns[i + 1]["segment"] == turn["segment"]:
            end = observed[turns[i + 1]["event_indices"][0]][0]
        if start <= anchor_index < end:
            if end - start > HISTORICAL_WINDOW_RECORDS:
                start = max(start, anchor_index - HISTORICAL_WINDOW_RECORDS + 1)
                end = min(end, start + HISTORICAL_WINDOW_RECORDS)
                return records[start:end], False, direction
            return records[start:end], turn["complete"], direction
    return [selected], False, direction


def _archive_gap_evidence(earlier: dict, later: dict, reverse_records: list[dict]) -> dict:
    records = list(reversed(reverse_records))
    numbers = [earlier["frame_num"], *(row["frame_num"] for row in records), later["frame_num"]]
    steps = [(b - a) % 2**32 for a, b in zip(numbers, numbers[1:])]
    observed = all(0 < step < 100000 for step in steps)
    missing = []
    if observed:
        # Same guard and bounded example list as live_scan's gap evidence.
        for before, step in zip(numbers, steps):
            missing.extend((before + i) % 2**32 for i in range(1, min(step, 17 - len(missing))))
    return dict(interval_observed=observed, raw_missing_frame_numbers=missing,
                raw_missing_count=sum(step - 1 for step in steps) if observed else None,
                records=records)


def _angle_context(event: dict) -> tuple:
    return tuple(event.get(key) for key in (
        "time_basis", "registration_direction", "registration_zero_deg",
        "registration_mounting_yaw_deg", "registration_mounting_roll_deg", "rf_time_calibrated",
    ))


def _historical_angles(path: Path, wanted: set) -> dict:
    events = {}
    source = _archive_file(path, "live_registration.jsonl")
    if source is not None:
        with source.open(encoding="utf-8") as handle:
            for line in handle:
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue
                key = _record_identity(event) if isinstance(event, dict) else None
                if key is not None and key in wanted:
                    events[key] = None if key in events else event
    return events


def _historical_profile(raw, frame: dict) -> tuple[str, bytes | None]:
    try:
        packet = read_indexed_packet(raw, frame)
        tlvs = list(iter_packet_tlvs(packet))
        profiles = [(offset, size) for kind, offset, size in tlvs if kind == 2]
        if [kind for kind, _, _ in tlvs] != frame.get("tlv_types") or len(profiles) > 1:
            raise ValueError("inconsistent TLV index")
        if not profiles:
            return "tlv2_missing", None
        offset, size = profiles[0]
        if not 0 < size <= MAX_PROFILE_BYTES or size % 2:
            raise ValueError("invalid TLV2 payload size")
        return "valid", packet[offset:offset + size]
    except ValueError:
        return "malformed_packet", None


def _empty_point_metrics() -> dict[str, list[float]]:
    return {"ranges": [], "speed_abs": [], "snr": [], "noise": []}


def _merge_point_metrics(values: Iterator[dict[str, list[float]]]) -> dict[str, list[float]]:
    merged = _empty_point_metrics()
    for metrics in values:
        for name, points in metrics.items():
            merged[name].extend(points)
    return merged


def _mean_or_none(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _distribution(values: list[float | int]) -> dict[str, float | None]:
    if not values:
        return {"mean": None, "median": None, "p95": None, "min": None, "max": None}
    ordered = sorted(float(value) for value in values)
    p95_index = min(len(ordered) - 1, math.ceil(len(ordered) * 0.95) - 1)
    return {
        "mean": statistics.fmean(ordered),
        "median": statistics.median(ordered),
        "p95": ordered[p95_index],
        "min": ordered[0],
        "max": ordered[-1],
    }


def _verified_config_text(active_config: Any) -> tuple[str | None, bool]:
    if not isinstance(active_config, dict):
        return None, False
    cfg = active_config.get("content")
    sha256 = active_config.get("sha256")
    if isinstance(cfg, str) and isinstance(sha256, str):
        if hashlib.sha256(cfg.encode("utf-8")).hexdigest() == sha256:
            return cfg, True
    return None, False


def _analyze_frame_continuity(frames: list[dict[str, Any]]) -> dict[str, int]:
    raw_missing_frames = 0
    frame_gap_count = 0
    frame_resets = 0
    prev_num: int | None = None
    for frame in frames:
        num = frame.get("frame_num")
        if type(num) is not int or not 0 <= num < 2**32:
            prev_num = None
            continue
        if prev_num is not None:
            step = (num - prev_num) % 2**32
            if 0 < step < 100000:
                if step > 1:
                    raw_missing_frames += step - 1
                    frame_gap_count += 1
            else:
                frame_resets += 1
        prev_num = num
    return {
        "raw_missing_frames": raw_missing_frames,
        "frame_gap_count": frame_gap_count,
        "frame_resets": frame_resets,
    }


def _analyze_tlv2_profiles(
    capture_dir: Path,
    frames: list[dict[str, Any]],
    cfg_text: str | None,
) -> tuple[dict[str, Any], dict[int, dict[str, Any]]]:
    raw_path = _archive_file(capture_dir, "frames.tlv")
    per_frame: dict[int, dict[str, Any]] = {}
    empty_dist = _distribution([])
    summary: dict[str, Any] = {
        "raw_available": raw_path is not None,
        "valid_frames": 0,
        "tlv2_missing_frames": 0,
        "malformed_packets": 0,
        "bin_count": None,
        "bin_size_m": None,
        "max_range_m": None,
        "noise_floor_q9": None,
        "noise_floor_db": None,
        "peak_bin": empty_dist,
        "peak_range_m": empty_dist,
        "peak_q9": empty_dist,
        "peak_relative_db": empty_dist,
        "dominant_peak": None,
        "top_local_peaks": [],
    }
    if raw_path is None:
        return summary, per_frame

    bin_size_cache: dict[int, float | None] = {}
    dominant_counts: Counter[int] = Counter()
    noise_floors: list[float] = []
    peak_bins: list[int] = []
    peak_ranges: list[float] = []
    peak_q9s: list[int] = []
    peak_rel_dbs: list[float] = []
    local_accum: dict[int, dict[str, Any]] = {}

    with raw_path.open("rb") as raw:
        for frame in frames:
            record_index = int(frame.get("record_index", -1))
            status, payload = _historical_profile(raw, frame)
            if status == "tlv2_missing":
                summary["tlv2_missing_frames"] += 1
                continue
            if status != "valid" or payload is None:
                summary["malformed_packets"] += 1
                continue

            bin_count = len(payload) // 2
            summary["valid_frames"] += 1
            if summary["bin_count"] is None:
                summary["bin_count"] = bin_count
            if bin_count < 2:
                continue
            if bin_count not in bin_size_cache:
                bin_size_cache[bin_count] = range_profile_bin_size_m(cfg_text, bin_count) if cfg_text else None
            bin_size_m = bin_size_cache[bin_count]
            if summary["bin_size_m"] is None and bin_size_m is not None:
                summary["bin_size_m"] = bin_size_m
                summary["max_range_m"] = (bin_count - 1) * bin_size_m

            vals = struct.unpack(f"<{bin_count}H", payload)
            frame_floor = float(statistics.median(vals[bin_count // 2:] or vals))
            noise_floors.append(frame_floor)

            local_peaks = [
                i for i in range(1, bin_count - 1)
                if vals[i - 1] < vals[i] >= vals[i + 1]
            ]
            primary_bin = (
                max(local_peaks, key=lambda i: vals[i])
                if local_peaks
                else max(range(1, bin_count), key=lambda i: vals[i])
            )
            primary_q9 = vals[primary_bin]
            primary_range_m = primary_bin * bin_size_m if bin_size_m is not None else None
            primary_rel_db = max(0.0, primary_q9 - frame_floor) * TI_Q9_DB_PER_COUNT

            per_frame[record_index] = {
                "peak_bin": primary_bin,
                "peak_range_m": primary_range_m,
                "peak_q9": primary_q9,
            }
            dominant_counts[primary_bin] += 1
            peak_bins.append(primary_bin)
            peak_q9s.append(primary_q9)
            peak_rel_dbs.append(primary_rel_db)
            if primary_range_m is not None:
                peak_ranges.append(primary_range_m)

            significant = sorted(
                (i for i in local_peaks if vals[i] - frame_floor >= TLV2_LOCAL_PEAK_MIN_MARGIN_Q9),
                key=lambda i: vals[i],
                reverse=True,
            )[:3]
            for b in significant:
                entry = local_accum.setdefault(b, {"frames": 0, "q9_sum": 0.0, "rel_db_sum": 0.0, "max_q9": 0})
                entry["frames"] += 1
                entry["q9_sum"] += vals[b]
                entry["rel_db_sum"] += max(0.0, vals[b] - frame_floor) * TI_Q9_DB_PER_COUNT
                if vals[b] > entry["max_q9"]:
                    entry["max_q9"] = vals[b]

    valid_frames = summary["valid_frames"]
    primary_bin_size_m = summary["bin_size_m"]
    if noise_floors:
        floor_q9 = statistics.median(noise_floors)
        summary["noise_floor_q9"] = floor_q9
        summary["noise_floor_db"] = floor_q9 * TI_Q9_DB_PER_COUNT
    summary["peak_bin"] = _distribution(peak_bins)
    summary["peak_range_m"] = _distribution(peak_ranges)
    summary["peak_q9"] = _distribution(peak_q9s)
    summary["peak_relative_db"] = _distribution(peak_rel_dbs)
    if dominant_counts and valid_frames > 0:
        best_bin, best_count = dominant_counts.most_common(1)[0]
        summary["dominant_peak"] = {
            "bin": best_bin,
            "range_m": best_bin * primary_bin_size_m if primary_bin_size_m is not None else None,
            "frame_count": best_count,
            "frame_ratio": best_count / valid_frames,
        }
    if local_accum and valid_frames > 0:
        ranked = sorted(
            local_accum.items(),
            key=lambda pair: (-pair[1]["rel_db_sum"], -pair[1]["frames"], pair[0]),
        )[:5]
        summary["top_local_peaks"] = [
            {
                "bin": b,
                "range_m": b * primary_bin_size_m if primary_bin_size_m is not None else None,
                "frame_count": item["frames"],
                "frame_ratio": item["frames"] / valid_frames,
                "mean_q9": item["q9_sum"] / item["frames"],
                "max_q9": item["max_q9"],
                "mean_relative_db": item["rel_db_sum"] / item["frames"],
            }
            for b, item in ranked
        ]
    return summary, per_frame


def _analyze_point_range_buckets(
    point_rows: list[tuple[int, float, float | None, float | None]],
) -> list[dict[str, Any]]:
    if not point_rows:
        return []
    max_r = max(row[1] for row in point_rows)
    step_m = 0.5 if max_r <= 20.0 else 1.0 if max_r <= 80.0 else 2.0
    buckets: dict[int, dict[str, Any]] = {}
    for record_index, range_m, snr, speed_abs in point_rows:
        idx = int(range_m // step_m)
        bucket = buckets.setdefault(idx, {"frames": set(), "ranges": [], "snrs": [], "speeds": []})
        bucket["frames"].add(record_index)
        bucket["ranges"].append(range_m)
        if snr is not None:
            bucket["snrs"].append(snr)
        if speed_abs is not None:
            bucket["speeds"].append(speed_abs)
    ordered = sorted(
        buckets.items(),
        key=lambda pair: (-len(pair[1]["ranges"]), -len(pair[1]["frames"]), pair[0]),
    )[:5]
    return [
        {
            "range_start_m": idx * step_m,
            "range_end_m": (idx + 1) * step_m,
            "point_count": len(data["ranges"]),
            "frame_count": len(data["frames"]),
            "mean_range_m": statistics.fmean(data["ranges"]),
            "mean_snr_db": _mean_or_none(data["snrs"]),
            "mean_speed_abs_mps": _mean_or_none(data["speeds"]),
        }
        for idx, data in ordered
    ]


def _iter_json_lines(path: Path | None) -> Iterator[dict[str, Any]]:
    if path is None:
        return
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(obj, dict):
                yield obj


def _analyze_registration(capture_dir: Path, metadata: dict[str, Any]) -> dict[str, Any]:
    reg_cfg = metadata.get("registration") if isinstance(metadata.get("registration"), dict) else {}
    motor_sample_count = sum(1 for _ in _iter_json_lines(_archive_file(capture_dir, "motor_samples.jsonl")))
    event_count = 0
    registered_count = 0
    rejected_count = 0
    time_basis = None
    registered_yaws: list[float] = []
    for event in _iter_json_lines(_archive_file(capture_dir, "live_registration.jsonl")):
        event_count += 1
        if time_basis is None and isinstance(event.get("time_basis"), str):
            time_basis = event.get("time_basis")
        if event.get("status") == "registered":
            registered_count += 1
            yaw = _finite_number(event.get("yaw_deg"))
            if yaw is not None:
                registered_yaws.append(yaw % 360.0)
        else:
            rejected_count += 1
    complete_turn_count = sum(
        1 for turn in _iter_json_lines(_archive_file(capture_dir, "turn_diagnostics.jsonl"))
        if turn.get("complete") is True
    )
    yaw_min_deg = min(registered_yaws) if registered_yaws else None
    yaw_max_deg = max(registered_yaws) if registered_yaws else None
    yaw_span_deg: float | None = None
    if len(registered_yaws) == 1:
        yaw_span_deg = 0.0
    elif len(registered_yaws) >= 2:
        ordered = sorted(registered_yaws)
        gaps = [b - a for a, b in zip(ordered, ordered[1:])] + [360.0 - ordered[-1] + ordered[0]]
        yaw_span_deg = max(0.0, 360.0 - max(gaps))
    return {
        "enabled": bool(reg_cfg.get("enabled") or motor_sample_count or event_count),
        "time_basis": time_basis,
        "motor_sample_count": motor_sample_count,
        "event_count": event_count,
        "registered_count": registered_count,
        "rejected_count": rejected_count,
        "yaw_min_deg": yaw_min_deg,
        "yaw_max_deg": yaw_max_deg,
        "yaw_span_deg": yaw_span_deg,
        "complete_turn_count": complete_turn_count,
    }
