"""Export an offline player for a completed radar/camera receive-time session."""

from __future__ import annotations

import argparse
import base64
from collections import Counter
import csv
import hashlib
from io import BytesIO
from itertools import zip_longest
import json
import math
from pathlib import Path
from types import SimpleNamespace

from radar_camera_sync import match_camera_frame
from tools.camera.camera_capture import CameraFrame, CameraFrameBuffer
from .calibration import CalibrationError, load_calibration
from .projection import fresh_turntable_yaw, project_intensity_tracks, project_radar_point


MAX_ROWS = 200
MAX_POINTS = 2048
MAX_JPEG_BYTES = 4 * 1024 * 1024
MAX_EMBEDDED_JPEG_BYTES = 32 * 1024 * 1024
MAX_RADAR_ROW_BYTES = 8 * 1024 * 1024
TEMPLATE = Path(__file__).with_suffix(".html")


def _integer(value):
    if type(value) is int:
        return value if 0 <= value < 2**64 else None
    if isinstance(value, str) and 0 < len(value) <= 20 and value.isascii() and value.isdecimal():
        return _integer(int(value))
    return None


def _finite(value):
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _radar_time(frame):
    if frame.get("host_monotonic_ns") is not None:
        return _integer(frame["host_monotonic_ns"])
    seconds = _finite(frame.get("host_monotonic_s"))
    return _integer(int(seconds * 1e9)) if seconds is not None and 0 <= seconds < 2**64 / 1e9 else None


def _radar_rows(source):
    while line := source.readline(MAX_RADAR_ROW_BYTES + 1):
        if len(line) > MAX_RADAR_ROW_BYTES:
            raise ValueError("radar row exceeds the replay size bound")
        value = json.loads(line)
        if not isinstance(value, dict):
            raise ValueError("radar row must be a JSON object")
        yield value


def _input_file(session, name):
    path = session / name
    if path.is_symlink() or path.resolve().parent != session or not path.is_file():
        raise ValueError(f"required session file unavailable: {name}")
    return path


def _matching_limits(metadata):
    thresholds = metadata.get("sync_thresholds_ms")
    if not isinstance(thresholds, dict):
        raise ValueError("recorded sync thresholds are missing")
    good, stale = (_finite(thresholds.get(key)) for key in ("matched", "stale"))
    if good is None or stale is None or not 0 <= good <= stale <= 1000:
        raise ValueError("invalid recorded sync thresholds")
    return good, stale


def _points(frame):
    points = frame.get("points")
    if not isinstance(points, list):
        return [], 0
    valid = []
    for point in points[:MAX_POINTS]:
        if isinstance(point, dict):
            axes = [_finite(point.get(axis)) for axis in ("x", "y", "z")]
            if all(value is not None and abs(value) <= 10_000 for value in axes):
                valid.append(axes)
    return valid, len(points) - len(valid)


def _calibration(path):
    if path is None:
        return None, None, "not_calibrated"
    try:
        raw = Path(path).read_bytes()
        cal = load_calibration(path)
        if not all(math.isfinite(value) for value in (
            cal.fx, cal.fy, cal.cx, cal.cy, *cal.distortion, *cal.translation_radar_to_camera_m,
        )):
            raise CalibrationError("non-finite intrinsic or extrinsic values")
    except (OSError, ValueError, OverflowError):
        return None, None, "invalid_calibration"
    return cal, "sha256:" + hashlib.sha256(raw).hexdigest(), "available"


def _jpeg(session, frame_id):
    from PIL import Image, UnidentifiedImageError

    folder = session / "camera_frames"
    path = folder / f"{frame_id}.jpg"
    if (folder.resolve() != folder or path.is_symlink()
            or path.resolve().parent != folder or not path.is_file()):
        return None, "camera_image_missing"
    try:
        with path.open("rb") as source:
            data = source.read(MAX_JPEG_BYTES + 1)
        if len(data) > MAX_JPEG_BYTES:
            return None, "camera_image_invalid"
        with Image.open(BytesIO(data)) as image:
            width, height = image.size
            if image.format != "JPEG" or width * height > 8_000_000:
                return None, "camera_image_invalid"
            image.load()
    except (OSError, ValueError, UnidentifiedImageError, Image.DecompressionBombError):
        return None, "camera_image_invalid"
    return (data, width, height), "matched"


def _project(row, frame, cal, calibration_id, calibration_state, image):
    if row["status"] != "matched":
        return [], [], "pair_not_matched"
    if cal is None:
        return [], [], calibration_state
    if image[1:] != (cal.image_width, cal.image_height):
        return [], [], "image_size_mismatch"
    recorded = frame.get("camera_projection")
    if isinstance(recorded, dict) and recorded.get("calibration_id") not in (None, calibration_id):
        return [], [], "recorded_calibration_mismatch"
    pose = None
    if cal.mount_mode == "fixed_camera":
        data = frame.get("sensor_pose")
        yaw = fresh_turntable_yaw(data)
        # The existing fixed-camera pinhole projection supports yaw only.
        if yaw is None or any(_finite(data.get(axis)) != 0 for axis in ("pitch_deg", "roll_deg")):
            return [], [], "fixed_camera_pose_unusable"
        pose = SimpleNamespace(yaw_deg=yaw)
    projected = []
    for point in row["radar_points_m"]:
        result = project_radar_point(point, cal, pose, clip_to_image=True)
        if result is not None and all(math.isfinite(value) for value in result):
            projected.append(list(result[:2]))
    tracks = frame.get("intensity_tracks")
    projected_tracks = project_intensity_tracks(frame, tracks, cal) if isinstance(tracks, list) else []
    return projected, projected_tracks, "available"


def export_session(session_dir: Path, output_dir: Path, *, calibration_path: Path | None = None,
                   offset_ms: float = 0, start_index: int = 0, limit: int = 60) -> dict:
    """Read a bounded window of archived pairs and export a self-contained viewer."""
    session, output = Path(session_dir).resolve(), Path(output_dir).resolve()
    if output.is_relative_to(session) or output.exists():
        raise ValueError("output must be a new directory outside the input session")
    if type(start_index) is not int or start_index < 0 or type(limit) is not int or not 1 <= limit <= MAX_ROWS:
        raise ValueError("invalid replay range")
    correction = _finite(offset_ms)
    if correction is None or abs(correction) > 1000:
        raise ValueError("offset must be finite and within ±1000 ms")
    delta_ns = round(correction * 1_000_000)
    metadata = json.loads(_input_file(session, "session_metadata.json").read_text(encoding="utf-8"))
    if (not isinstance(metadata, dict) or metadata.get("recording_status") != "completed"
            or metadata.get("clock_basis") != "pi_receive_monotonic"):
        raise ValueError("expected a completed session on one Pi receive-time clock")
    good, stale = _matching_limits(metadata)
    cal, calibration_id, calibration_state = _calibration(calibration_path)
    frames, images, image_cache = [], {}, {}
    last_radar, last_camera, last_camera_id, embedded_bytes = None, None, None, 0
    clock_invalid = camera_epoch_changed = False
    with _input_file(session, "radar_frames.jsonl").open("rb") as radar, \
         _input_file(session, "fusion_index.csv").open(newline="", encoding="utf-8") as index_file:
        index = csv.DictReader(index_file)
        required = {"radar_frame_num", "radar_monotonic_ns", "camera_frame_id",
                    "camera_monotonic_ns", "sync_status", "time_offset_ms"}
        if not required.issubset(index.fieldnames or ()):
            raise ValueError("sync index is missing required columns")
        for i, (frame, indexed) in enumerate(zip_longest(_radar_rows(radar), index)):
            if i >= start_index + limit:
                break
            if frame is None or indexed is None:
                raise ValueError("radar and sync index row counts disagree")
            frame_num, rtime = _integer(frame.get("frame_num")), _radar_time(frame)
            sync = frame.get("camera_sync")
            sync = sync if isinstance(sync, dict) else {}
            cid, ctime = _integer(sync.get("frame_id")), _integer(sync.get("capture_monotonic_ns"))
            original = sync.get("status") or "unavailable"
            raw = (ctime - rtime) / 1e6 if ctime is not None and rtime is not None else None
            adjustments = raw + delta_ns / 1e6 if raw is not None else None
            agrees = (
                frame_num is not None and rtime is not None
                and (frame_num, rtime) == (_integer(indexed["radar_frame_num"]), _integer(indexed["radar_monotonic_ns"]))
                and (cid, ctime, original) == (_integer(indexed["camera_frame_id"]),
                                               _integer(indexed["camera_monotonic_ns"]), indexed["sync_status"])
                and original in ("matched", "degraded", "stale", "unavailable", "disabled")
            )
            if agrees and raw is not None:
                check = [_finite(sync.get("time_offset_ms")), _finite(indexed["time_offset_ms"])]
                agrees = all(value is not None and abs(value - raw) <= 0.002 for value in check)
            if agrees:
                clock_invalid |= (last_radar is not None and rtime < last_radar
                                  or last_camera is not None and ctime is not None and ctime < last_camera)
                if cid is not None and ctime is not None:
                    camera_epoch_changed |= (last_camera_id is not None and (
                        cid < last_camera_id or (cid == last_camera_id and ctime != last_camera)
                    ))
                    last_camera_id, last_camera = cid, ctime
                last_radar = rtime
            if i < start_index:
                continue
            points, dropped = _points(frame)
            row = dict(record_index=i, radar_frame_num=frame_num, candidate_camera_frame_id=cid,
                       radar_monotonic_ns=rtime, camera_monotonic_ns=ctime, recorded_status=original,
                       raw_offset_ms=raw, adjusted_offset_ms=adjustments,
                       radar_points_m=points, omitted_radar_points=dropped, image_id=None, image_size=None)
            image = None
            if clock_invalid:
                row["status"] = "clock_rollback"
            elif camera_epoch_changed:
                row["status"] = "camera_epoch_changed"
            elif not agrees:
                row["status"] = "index_mismatch"
            elif cid is None or raw is None or original in ("unavailable", "disabled"):
                row["status"] = "no_camera_candidate"
            else:
                # Recheck only the explicitly recorded pair. The archive does
                # not contain every camera frame, so do not re-pair across rows.
                buffer = CameraFrameBuffer(capacity=1)
                buffer.append(CameraFrame(cid, ctime + delta_ns, 0, 0, 0, b""))
                result = match_camera_frame(rtime, buffer, "", good, stale)
                row["adjusted_offset_ms"] = result.time_offset_ms
                row["status"] = result.status
                if original != "matched" and result.status == "matched":
                    row["status"] = "recorded_pair_not_matched"
                if row["status"] == "matched":
                    if cid not in image_cache:
                        found, state = _jpeg(session, cid)
                        if found is not None:
                            if embedded_bytes + len(found[0]) > MAX_EMBEDDED_JPEG_BYTES:
                                raise ValueError("replay image budget exceeded; use a smaller window")
                            embedded_bytes += len(found[0])
                            images[str(cid)] = base64.b64encode(found[0]).decode("ascii")
                        image_cache[cid] = (found, state)
                    image, row["status"] = image_cache[cid]
                    if image is not None:
                        row["image_id"], row["image_size"] = cid, list(image[1:])
            row["projected"], row["projected_tracks"], row["projection_reason"] = _project(
                row, frame, cal, calibration_id, calibration_state, image)
            frames.append(row)
    if not frames:
        raise ValueError("the selected session window is empty")
    report = dict(
        schema_version=1, clock_basis="pi_receive_monotonic", hardware_sync_verified=False,
        field_calibration_verified=False, offset_ms=delta_ns / 1e6,
        thresholds_ms={"matched": good, "stale": stale},
        evidence_kind=("synthetic_fixture" if metadata.get("evidence_kind") == "synthetic_fixture" else "archive_input"),
        calibration_id=calibration_id, calibration_status=calibration_state,
        status_counts=dict(Counter(row["status"] for row in frames)), frames=frames,
    )
    viewer = json.dumps(dict(report, images=images), ensure_ascii=True, allow_nan=False).replace("<", "\\u003c")
    html = TEMPLATE.read_text(encoding="utf-8").replace("__EMBEDDED_REPLAY_JSON__", viewer)
    output.mkdir(parents=True, exist_ok=False)
    (output / "index.html").write_text(html, encoding="utf-8")
    (output / "pairs.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    (output / "COMPLETE").touch()
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--calibration", type=Path, help="Explicitly selected calibration file")
    parser.add_argument("--offset-ms", type=float, default=0, help="Add to camera receive time for comparison only")
    parser.add_argument("--start-index", type=int, default=0, help="Zero-based record index")
    parser.add_argument("--limit", type=int, default=60, help=f"Maximum frames to export (1–{MAX_ROWS})")
    args = parser.parse_args()
    try:
        report = export_session(args.session, args.output, calibration_path=args.calibration,
                                offset_ms=args.offset_ms, start_index=args.start_index, limit=args.limit)
    except (OSError, ValueError, ImportError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(report["status_counts"], sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
