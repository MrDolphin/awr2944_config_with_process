"""Fit signed latency from the same fixed reflector in two opposite recordings.

Use uncompensated host-parse registration. Record at least two complete turns
per direction with the same CFG and mounting calibration. Select the target's
range bins when other reflectors are present. Reports are written to stdout.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scan_registration import HOST_PARSE_CLOCK
from scan_revolutions import analyze_revolutions
from tools.audit_scan_capture import _identity, _read_rows
from tools.register_scan_capture import extract_range_profile, iter_packet_tlvs, read_indexed_packet


def _signed_difference(angle, reference):
    return (angle - reference + 180) % 360 - 180


def _wrap_bearing(angle):
    wrapped = angle % 360
    return 0.0 if wrapped == 360 else wrapped


def _mean_bearing(angles):
    radians = [math.radians(angle % 360) for angle in angles]
    x = math.fsum(math.cos(angle) for angle in radians)
    y = math.fsum(math.sin(angle) for angle in radians)
    if math.hypot(x, y) <= len(radians) * 1e-12:
        raise ValueError("ambiguous circular mean of target bearings")
    return _wrap_bearing(math.degrees(math.atan2(y, x)))


def _usable_samples(samples, label):
    result = []
    for sample in samples:
        if sample.get("status", "registered") != "registered":
            continue
        try:
            yaw, omega = float(sample["yaw_deg"]), float(sample["omega_deg_s"])
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
        if math.isfinite(yaw) and math.isfinite(omega) and omega != 0:
            result.append((yaw, omega, sample.get("turn_index", len(result))))
    if len(result) < 2:
        raise ValueError(f"{label}: at least two valid registered target samples are required")
    sign = math.copysign(1, result[0][1])
    if any(math.copysign(1, omega) != sign for _, omega, _ in result):
        raise ValueError(f"{label}: samples mix encoder directions")
    return result


def estimate_bidirectional_latency(cw_samples, ccw_samples, *, target_true_yaw_deg=None):
    """Fit two groups of mappings with yaw_deg and signed omega_deg_s (deg/s).

    Optional keys are status and turn_index. The zero offset is the amount to
    add to the zero used for the input bearings when a surveyed yaw is supplied.
    The reported latency uses the principal signed branch of the angular
    difference. A negative estimate cannot be applied as an RF latency.
    """
    cw = _usable_samples(cw_samples, "CW")
    ccw = _usable_samples(ccw_samples, "CCW")
    cw_speed = statistics.fmean(omega for _, omega, _ in cw)
    ccw_speed = statistics.fmean(omega for _, omega, _ in ccw)
    if (cw_speed > 0) == (ccw_speed > 0):
        raise ValueError("CW and CCW must have opposite measured speeds")
    cw_angle = _mean_bearing([yaw for yaw, _, _ in cw])
    ccw_angle = _mean_bearing([yaw for yaw, _, _ in ccw])
    difference = _signed_difference(cw_angle, ccw_angle)
    if math.isclose(abs(difference), 180, rel_tol=0, abs_tol=1e-9):
        raise ValueError("target bearing difference is ambiguous at 180 degrees")
    relative_speed = cw_speed - ccw_speed
    if not math.isfinite(relative_speed):
        raise ValueError("relative speed is outside the finite range")
    latency = difference / relative_speed
    if not math.isfinite(latency):
        raise ValueError("latency fit is outside the finite range")
    true_yaw = _wrap_bearing(cw_angle - cw_speed * latency)
    if target_true_yaw_deg is not None and not math.isfinite(target_true_yaw_deg):
        raise ValueError("target_true_yaw_deg must be finite")
    zero_offset = (None if target_true_yaw_deg is None
                   else _signed_difference(true_yaw, target_true_yaw_deg % 360))

    dispersion = {}
    for label, rows in (("cw", cw), ("ccw", ccw)):
        turns = []
        for yaw, omega, turn in rows:
            corrected = _wrap_bearing(_wrap_bearing(yaw) - omega * latency)
            turns.append(dict(turn_index=turn, measured_yaw_deg=yaw % 360, omega_deg_s=omega,
                              corrected_yaw_deg=corrected,
                              residual_deg=_signed_difference(corrected, true_yaw)))
        dispersion[f"{label}_turns"] = turns
        dispersion[f"{label}_deg"] = math.sqrt(statistics.fmean(
            row["residual_deg"] ** 2 for row in turns
        ))
    return dict(rf_latency_s=latency, true_target_yaw_deg=true_yaw,
                recommended_zero_offset_deg=zero_offset, dispersion=dispersion,
                cw_sample_count=len(cw), ccw_sample_count=len(ccw),
                cw_omega_deg_s=cw_speed, ccw_omega_deg_s=ccw_speed)


def _capture_context(path):
    metadata = json.loads((path / "metadata.json").read_text(encoding="utf-8"))
    config = metadata.get("active_config") or {}
    content = config.get("content")
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest() if isinstance(content, str) else None
    if not content or digest != config.get("sha256"):
        raise ValueError(f"{path.name}: original CFG snapshot and matching SHA-256 required")
    registration = metadata.get("registration") or {}
    direction = registration.get("direction")
    if type(direction) is not int or direction not in (-1, 1):
        raise ValueError(f"{path.name}: capture requires a measured encoder direction")
    angles = tuple(float(registration.get(key, 0.0))
                   for key in ("zero_deg", "mounting_yaw_deg", "mounting_roll_deg"))
    if not all(math.isfinite(angle) for angle in angles):
        raise ValueError(f"{path.name}: registration angles must be finite")
    _require_host_parse(registration)
    return digest, direction, angles


def _require_host_parse(row):
    if row.get("time_basis", HOST_PARSE_CLOCK) != HOST_PARSE_CLOCK or row.get("rf_latency_s", 0) != 0:
        raise ValueError("calibration requires uncompensated host-packet-parse registration")


def _target_power(raw, frame, bin_range):
    if 2 not in frame.get("tlv_types", []):
        return None
    packet = read_indexed_packet(raw, frame)
    types = [kind for kind, _, _ in iter_packet_tlvs(packet)]
    if types != frame["tlv_types"] or types.count(2) != 1:
        raise ValueError(f"frame {frame['frame_num']}: invalid indexed TLV2")
    bins = extract_range_profile(packet)
    if not bins or len(bins) > 2048:
        raise ValueError(f"frame {frame['frame_num']}: invalid TLV2 bin count")
    if bin_range is not None:
        start, end = bin_range
        if end >= len(bins):
            raise ValueError(f"frame {frame['frame_num']}: bin_range exceeds recorded TLV2")
        bins = bins[start:end + 1]
    return max(bins)


def _turn_peaks(path, *, direction, angles, bin_range):
    decisions = {}
    for event in _read_rows(path / "live_registration.jsonl"):
        key = _identity(event)
        if key in decisions:
            raise ValueError(f"{path.name}: duplicate live registration frame identity")
        decisions[key] = event
    events, frames = [], []
    seen = set()
    for frame in _read_rows(path / "frames.jsonl"):
        key = _identity(frame)
        if key in seen:
            raise ValueError(f"{path.name}: duplicate raw frame identity")
        seen.add(key)
        event = decisions.get(key)
        if event is None or event.get("status") != "registered":
            continue
        _require_host_parse(event)
        if (event.get("registration_direction", direction) != direction
                or any(event.get(key, angle) != angle for key, angle in zip(
                    ("registration_zero_deg", "registration_mounting_yaw_deg",
                     "registration_mounting_roll_deg"), angles))):
            raise ValueError(f"{path.name}: live registration calibration changed within the capture")
        events.append(event)
        frames.append(frame)

    turns = analyze_revolutions(events, direction=direction)["turns"]
    peaks = []
    with (path / "frames.tlv").open("rb") as raw:
        for turn in turns:
            if not turn["complete"]:
                continue
            observations = []
            for index in turn["event_indices"]:
                event = events[index]
                power = _target_power(raw, frames[index], bin_range)
                if power is not None:
                    observations.append((power, event))
            if len(observations) < 2:
                continue
            highest = max(power for power, _ in observations)
            candidates = [event for power, event in observations if power == highest]
            if len(candidates) != 1:
                continue
            peak = candidates[0]
            gap = float(peak.get("sample_gap_s") or 0)
            span = float(peak.get("angular_span_deg") or 0)
            if math.isfinite(gap) and math.isfinite(span) and gap > 0 and 0 < span < 180:
                peaks.append(dict(turn_index=turn["turn_index"], yaw_deg=peak["yaw_deg"],
                                  omega_deg_s=direction * span / gap))
    return peaks


def calibrate_from_captures(cw_dir, ccw_dir, *, bin_range=None, target_true_yaw_deg=None):
    """Use the strongest registered TLV2 spoke in each complete encoder turn.

    bin_range is an inclusive pair of zero-based indices isolating a single
    fixed reflector. Tied peaks cannot distinguish a target bearing. Speed is
    measured from the encoder bracket recorded for each selected spoke.
    """
    if bin_range is not None:
        if (not isinstance(bin_range, (tuple, list)) or len(bin_range) != 2
                or any(type(value) is not int for value in bin_range)
                or not 0 <= bin_range[0] <= bin_range[1]):
            raise ValueError("bin_range must be an inclusive pair of ordered nonnegative integers")
    cw_path, ccw_path = Path(cw_dir), Path(ccw_dir)
    cw_hash, cw_direction, cw_angles = _capture_context(cw_path)
    ccw_hash, ccw_direction, ccw_angles = _capture_context(ccw_path)
    if cw_hash != ccw_hash:
        raise ValueError("CFG SHA-256 mismatch between CW and CCW captures")
    if cw_direction == ccw_direction:
        raise ValueError("CW and CCW captures require opposite measured encoder directions")
    if cw_angles != ccw_angles:
        raise ValueError("CW and CCW captures must use the same encoder zero and mounting angles")
    result = estimate_bidirectional_latency(
        _turn_peaks(cw_path, direction=cw_direction, angles=cw_angles, bin_range=bin_range),
        _turn_peaks(ccw_path, direction=ccw_direction, angles=ccw_angles, bin_range=bin_range),
        target_true_yaw_deg=target_true_yaw_deg,
    )
    offset = result["recommended_zero_offset_deg"]
    result.update(
        cfg_hash_check={"matched": True, "sha256": cw_hash},
        recommended_registration_zero_deg=None if offset is None else _wrap_bearing(cw_angles[0] + offset),
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cw_dir", type=Path)
    parser.add_argument("ccw_dir", type=Path)
    parser.add_argument("--bin-range", nargs=2, type=int, metavar=("FIRST", "LAST"),
                        help="inclusive zero-based raw TLV2 bins covering the fixed reflector")
    parser.add_argument("--target-true-yaw-deg", type=float,
                        help="independently measured target bearing for encoder zero correction")
    args = parser.parse_args()
    try:
        result = calibrate_from_captures(args.cw_dir, args.ccw_dir, bin_range=args.bin_range,
                                         target_true_yaw_deg=args.target_true_yaw_deg)
        output = json.dumps(result, indent=2, allow_nan=False)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    print(output)


if __name__ == "__main__":
    main()
