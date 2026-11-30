"""Safe, dependency-free access to recorded radar captures for offline replay."""

from __future__ import annotations

import base64
import csv
import hashlib
import json
import math
import statistics
from collections import deque
from itertools import islice
from pathlib import Path
from typing import Any, Iterator

from range_profile_axis import range_profile_bin_size_m
from scan_revolutions import analyze_revolutions
from tools.register_scan_capture import iter_packet_tlvs, read_indexed_packet


HISTORICAL_WINDOW_RECORDS = 1024
MAX_PROFILE_BYTES = 4096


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
        point_metrics = self._point_metrics_by_frame(capture_dir)
        trend = []
        frame_times = []

        for frame in frames:
            record_index = int(frame.get("record_index", -1))
            metrics = point_metrics.get(record_index, _empty_point_metrics())
            host_time_s = _finite_number(frame.get("host_time_s"))
            if host_time_s is not None:
                frame_times.append(host_time_s)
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
        active_config = metadata.get("active_config") if isinstance(metadata.get("active_config"), dict) else {}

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
                "dropped_frames": metadata.get("dropped_frames", 0),
                "writer_error": metadata.get("writer_error"),
                "recording_status": metadata.get("recording_status", "unknown"),
                "active_config": {
                    "name": active_config.get("name"),
                    "sha256": active_config.get("sha256"),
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

    @staticmethod
    def _point_metrics_by_frame(capture_dir: Path) -> dict[int, dict[str, list[float]]]:
        points_path = capture_dir / "points.csv"
        metrics: dict[int, dict[str, list[float]]] = {}
        if not points_path.is_file():
            return metrics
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
                if x is not None and y is not None and z is not None:
                    frame_metrics["ranges"].append(math.sqrt(x * x + y * y + z * z))
                if velocity is not None:
                    frame_metrics["speed_abs"].append(abs(velocity))
                if snr is not None:
                    frame_metrics["snr"].append(snr)
                if noise is not None:
                    frame_metrics["noise"].append(noise)
        return metrics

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
