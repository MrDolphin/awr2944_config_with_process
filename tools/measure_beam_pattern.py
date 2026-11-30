"""Measure a fixed reflector's azimuth pattern from an offline TLV2 capture."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from polar_intensity_dsp import normalize_psf_kernel, q9_counts_to_relative_db
from range_profile_axis import range_profile_bin_size_m
from scan_registration import HOST_PARSE_CLOCK
from scan_revolutions import analyze_revolutions
from tools.audit_scan_capture import INPUT_NAMES, _identity, _read_rows
from tools.register_scan_capture import extract_range_profile, iter_packet_tlvs, read_indexed_packet


_GAP_FACTOR = 3.0
_ANGLE_TOLERANCE = 1e-9


def _signed_difference(angle, reference):
    difference = angle - reference
    return difference - 360.0 * (difference >= 180.0) + 360.0 * (difference < -180.0)


def _wrap_bearing(angle):
    wrapped = angle % 360.0
    return wrapped * (wrapped < 360.0)


def _peak_shift(angles, levels, index):
    if index == 0 or index == levels.size - 1:
        return 0.0
    left_x, right_x = map(float, (angles[index - 1], angles[index + 1]))
    left_slope = float(levels[index - 1]) / left_x
    right_slope = float(levels[index + 1]) / right_x
    if left_slope <= right_slope or not math.isfinite(left_slope - right_slope):
        return 0.0
    fraction = left_slope / (left_slope - right_slope)
    return (left_x + fraction * (right_x - left_x)) / 2.0


def _crossing(angles, levels, threshold):
    """Interpolate the first observed down-crossing on an outward trace."""
    crossings = np.flatnonzero(levels <= threshold)
    if not crossings.size:
        return None
    index = crossings[0]
    fraction = (threshold - levels[index - 1]) / (levels[index] - levels[index - 1])
    return float(angles[index - 1] + fraction * (angles[index] - angles[index - 1]))


def _sidelobe(angles, levels, half_window, background_db):
    """Find the strongest exterior local maximum, including quantized flat tops."""
    inside = np.abs(angles) <= half_window + _ANGLE_TOLERANCE
    angles, levels = angles[inside], levels[inside]
    changes = np.diff(levels)
    nonzero = np.flatnonzero(changes)
    previous_null = None
    peak = (None, None)
    for before, after in zip(nonzero, nonzero[1:]):
        level = float(levels[after])
        if changes[before] < 0 < changes[after] and level < -3:
            previous_null = level
        elif (changes[before] > 0 > changes[after] and previous_null is not None
              and level > background_db + 3.0 and level >= previous_null + 1.0
              and (peak[0] is None or level > peak[0])):
            peak = (level, float((angles[before + 1] + angles[after]) / 2.0))
    return peak


def _sample_psf(angles, power, *, half_window, step, background):
    # Symmetric support stops at the nearest observed edge on either side.
    extent = min(half_window, -float(angles[0]), float(angles[-1]))
    taps_per_side = (extent + min(_ANGLE_TOLERANCE, step * 1e-8)) / step
    if not 1 <= taps_per_side < 50_001:
        raise ValueError("psf_step_deg must yield 3 to 100001 taps inside observed support")
    radius = int(taps_per_side)
    grid = np.arange(-radius, radius + 1) * step
    samples = np.interp(grid, angles, power)
    kernel = normalize_psf_kernel(np.maximum(samples - background, 0.0))
    # Put normalization roundoff into the largest tap, preserving zero tails.
    kernel[kernel.argmax()] += 1.0 - math.fsum(kernel)
    weights = kernel.tolist()
    return dict(schema_version=1, domain="two_way_linear_power", step_deg=step,
                angles_deg=grid.tolist(), weights=weights, kernel=weights.copy())


def analyze_beam_pattern(azimuth_deg, power_db, *, expected_peak_yaw_deg=None,
                         half_window_deg=30.0, psf_step_deg=None, background_quantile=0.2,
                         min_dynamic_range_db=6.0) -> dict[str, Any]:
    """Analyze two-way dB samples around their maximum, using bearings modulo 360.

    Duplicate bearings retain the strongest measurement. Widths reference the
    measured peak level. Asymmetry is the right minus left -3 dB half-width.
    A gap over three median angular steps ends observable support. Sidelobes
    need 3 dB above the background quantile and a 1 dB rise from a null.
    """
    try:
        yaws, power = np.asarray(azimuth_deg), np.asarray(power_db)
        if np.iscomplexobj(yaws) or np.iscomplexobj(power):
            raise ValueError("complex beam samples")
        yaws, power = yaws.astype(float, copy=False), power.astype(float, copy=False)
        half_window = float(half_window_deg)
        step = None if psf_step_deg is None else float(psf_step_deg)
        expected = None if expected_peak_yaw_deg is None else float(expected_peak_yaw_deg)
        quantile, min_dynamic = float(background_quantile), float(min_dynamic_range_db)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("beam samples and analysis options must be real numbers") from error
    if yaws.ndim != 1 or yaws.shape != power.shape or yaws.size < 5:
        raise ValueError("at least five paired azimuth and power samples are required")
    if not np.isfinite(yaws).all() or not np.isfinite(power).all():
        raise ValueError("azimuth and power samples must be finite")
    if not (0 < half_window <= 180 and 0 <= quantile < 1 and math.isfinite(min_dynamic)
            and min_dynamic >= 0 and (step is None or math.isfinite(step) and step > 0)
            and (expected is None or math.isfinite(expected))):
        raise ValueError("invalid beam analysis angles, PSF step, background quantile or dynamic range")

    sample_count = yaws.size
    # Sort before finding the maximum so that ties and duplicate bearings are
    # deterministic under reversal or permutation of the observations.
    yaws = _wrap_bearing(yaws)
    order = np.argsort(yaws)
    yaws, starts = np.unique(yaws[order], return_index=True)
    power = np.maximum.reduceat(power[order], starts)
    if yaws.size < 5:
        raise ValueError("at least five distinct azimuth samples are required")
    circular_gaps = np.diff(yaws, append=yaws[0] + 360.0)
    gap_index = int(np.argmax(circular_gaps))
    median_step = float(np.median(np.delete(circular_gaps, gap_index)))
    gap_limit = _GAP_FACTOR * median_step + _ANGLE_TOLERANCE
    max_index = int(np.argmax(power))
    angles = _signed_difference(yaws, yaws[max_index])
    order = np.argsort(angles)
    angles = angles[order]
    with np.errstate(over="ignore"):
        levels = power[order] - power[max_index]
    if not np.isfinite(levels).all():
        raise ValueError("relative levels must be finite")
    peak_index = int(np.flatnonzero(order == max_index)[0])
    gaps = np.flatnonzero(np.diff(angles) > gap_limit)
    left_edge = int(gaps[gaps < peak_index][-1]) + 1 if np.any(gaps < peak_index) else 0
    right_edge = int(gaps[gaps >= peak_index][0]) + 1 if np.any(gaps >= peak_index) else angles.size
    angles, levels = angles[left_edge:right_edge], levels[left_edge:right_edge]
    peak_index -= left_edge
    left_levels, right_levels = levels[peak_index::-1], levels[peak_index:]
    if (left_edge and left_levels.min() > -3.0) or (right_edge < yaws.size and right_levels.min() > -3.0):
        raise ValueError("angular gap interrupts the -3 dB mainlobe")
    dynamic_range = -float(levels.min())
    if dynamic_range < min_dynamic:
        raise ValueError(f"insufficient dynamic range ({dynamic_range:.3g} dB)")

    shift = _peak_shift(angles, levels, peak_index)
    peak_yaw = float(_wrap_bearing(yaws[max_index] + shift))
    angles -= shift
    left_angles, right_angles = angles[peak_index::-1], angles[peak_index:]
    crossings = [(_crossing(left_angles, left_levels, threshold),
                  _crossing(right_angles, right_levels, threshold))
                 for threshold in (-3.0, -6.0, -12.0)]
    left_3db, right_3db = crossings[0]
    if left_3db is None or right_3db is None:
        raise ValueError("both -3 dB mainlobe crossings must be observed")
    width_3db, width_6db, width_12db = [
        None if left is None or right is None else right - left for left, right in crossings
    ]
    linear_power = np.power(10.0, levels / 10.0)
    background = float(np.quantile(linear_power, quantile))
    background_db = 10.0 * math.log10(background) if background > 0 else -math.inf
    left_sll, left_offset = _sidelobe(left_angles, left_levels, half_window, background_db)
    right_sll, right_offset = _sidelobe(right_angles, right_levels, half_window, background_db)
    sll = max((level for level in (left_sll, right_sll) if level is not None), default=None)
    psf = _sample_psf(angles, linear_power, half_window=half_window,
                      step=median_step if step is None else step, background=background)
    return dict(
        peak_yaw_deg=peak_yaw,
        mainlobe_center_3db_yaw_deg=_wrap_bearing(peak_yaw + (left_3db + right_3db) / 2.0),
        mainlobe_asymmetry_deg=left_3db + right_3db,
        mainlobe_offset_deg=None if expected is None else _signed_difference(peak_yaw, expected % 360.0),
        two_way_3db_beamwidth_deg=width_3db,
        two_way_6db_beamwidth_deg=width_6db,
        one_way_3db_beamwidth_deg=width_6db,
        one_way_6db_beamwidth_deg=width_12db,
        one_way_assumption="symmetric_tx_rx_halved_db",
        left_sidelobe_two_way_db=left_sll,
        left_sidelobe_offset_deg=left_offset,
        right_sidelobe_two_way_db=right_sll,
        right_sidelobe_offset_deg=right_offset,
        first_sidelobe_two_way_db=sll,
        first_sidelobe_one_way_db=None if sll is None else sll / 2.0,
        sample_count=sample_count,
        median_angular_step_deg=median_step,
        angular_span_deg=360.0 - float(circular_gaps[gap_index]),
        psf=psf,
    )


def _matched_frames(capture):
    decisions = {}
    for event in _read_rows(capture / "live_registration.jsonl"):
        identity = _identity(event)
        if identity in decisions:
            raise ValueError("duplicate live registration frame identity")
        decisions[identity] = event

    frames, events = [], []
    seen = set()
    for frame in _read_rows(capture / "frames.jsonl"):
        identity = _identity(frame)
        if identity in seen:
            raise ValueError("duplicate raw frame identity")
        seen.add(identity)
        event = decisions.get(identity)
        if event is not None and event.get("status") == "registered":
            frames.append(frame)
            events.append(event)
    return frames, events


def _timing_context(events, registration):
    timing = {}
    for key, default in (("time_basis", HOST_PARSE_CLOCK), ("rf_latency_s", 0.0),
                         ("rf_time_calibrated", False)):
        fallback = registration.get(key, default)
        value = events[0].get(key, fallback)
        if any(event.get(key, fallback) != value for event in events):
            raise ValueError(f"registered frames mix {key} values")
        timing[key] = value
    if (not isinstance(timing["time_basis"], str) or not timing["time_basis"]
            or type(timing["rf_time_calibrated"]) is not bool
            or type(timing["rf_latency_s"]) not in (int, float)
            or not math.isfinite(timing["rf_latency_s"]) or timing["rf_latency_s"] < 0):
        raise ValueError("invalid live registration time basis or RF latency metadata")
    return timing


def _select_turn(events, turn_index, require_complete_turn):
    if len(events) < 5:
        raise ValueError("at least five matched registered frames are required")
    yaws = np.asarray([event.get("yaw_deg") for event in events], dtype=float)
    times = np.asarray([event.get("registration_monotonic_s", event["host_monotonic_s"])
                        for event in events], dtype=float)
    if not np.isfinite(yaws).all() or not np.isfinite(times).all():
        raise ValueError("registered yaw and timestamps must be finite")
    yaws = _wrap_bearing(yaws)
    elapsed = np.diff(times)
    if np.any(elapsed <= 0):
        raise ValueError("registration timestamps must strictly increase")
    steps = _signed_difference(yaws[1:], yaws[:-1])
    moving = np.abs(steps) > _ANGLE_TOLERANCE
    if not moving.any():
        raise ValueError("capture has no measured rotation")
    typical_step = float(np.median(np.abs(steps[moving])))
    direction = 1 if np.median(steps[moving]) > 0 else -1
    typical_interval = float(np.median(elapsed))
    # Use the first observed bearing as the boundary, snapping floating-point
    # roundoff at subsequent crossings. Segment on the registered sample time.
    anchor = float(yaws[0])
    at_anchor = np.abs(_signed_difference(yaws, anchor)) <= _ANGLE_TOLERANCE
    turn_events = [dict(event, yaw_deg=anchor if at_anchor[index] else float(yaws[index]),
                        host_monotonic_s=float(times[index]))
                   for index, event in enumerate(events)]
    result = analyze_revolutions(
        turn_events, direction=direction, zero_deg=anchor,
        max_interval_s=_GAP_FACTOR * typical_interval + _ANGLE_TOLERANCE,
        max_step_deg=min(10.0, _GAP_FACTOR * typical_step) + _ANGLE_TOLERANCE,
        max_possible_rpm=min(130.0, 10.0 / typical_interval),
    )
    complete = [turn for turn in result["turns"] if turn["complete"]]
    if turn_index is not None:
        if turn_index >= len(complete):
            raise ValueError(f"turn_index {turn_index} is out of range for {len(complete)} complete turns")
        selected = complete[turn_index]["event_indices"]
    elif complete:
        selected = complete[0]["event_indices"]
    elif require_complete_turn:
        raise ValueError("capture has no observed complete turn")
    elif result["breaks"]:
        raise ValueError(f"capture is discontinuous at a registration gap or break: {result['breaks'][0]['reason']}")
    else:
        selected = list(range(len(events)))
    return selected, len(complete), yaws, times


def measure_beam_pattern_from_capture(capture_dir, *, bin_range, turn_index=None,
                                      expected_peak_yaw_deg=None, half_window_deg=30.0,
                                      psf_step_deg=None, num_virtual_antennas=1, q_bits=9,
                                      require_complete_turn=False) -> dict[str, Any]:
    """Analyze the first complete turn, a zero-based complete turn, or one sector.

    The inclusive zero-based bin range isolates the reflector. The reference
    distance is the midpoint of those bins on the theoretical CFG axis. RPM
    is the median absolute rate from successive registered angles and times.
    """
    if (not isinstance(bin_range, (tuple, list)) or len(bin_range) != 2
            or any(type(index) is not int for index in bin_range)
            or not 0 <= bin_range[0] <= bin_range[1]):
        raise ValueError("bin_range must contain two ordered nonnegative integer indices")
    if turn_index is not None and (type(turn_index) is not int or turn_index < 0):
        raise ValueError("turn_index must be a nonnegative integer")
    capture = Path(capture_dir)
    metadata = json.loads((capture / "metadata.json").read_text(encoding="utf-8"))
    if not isinstance(metadata, dict):
        raise ValueError("metadata.json must be a JSON object")
    config, registration = metadata.get("active_config") or {}, metadata.get("registration") or {}
    if not isinstance(config, dict) or not isinstance(registration, dict):
        raise ValueError("invalid active_config or registration metadata")
    content, digest = config.get("content"), config.get("sha256")
    if digest is not None and not isinstance(digest, str):
        raise ValueError("captured CFG SHA-256 must be a string")
    if content is not None:
        if not isinstance(content, str):
            raise ValueError("captured CFG content must be a string")
        computed = hashlib.sha256(content.encode("utf-8")).hexdigest()
        if digest is not None and digest != computed:
            raise ValueError("captured CFG SHA-256 mismatch")
        digest = computed

    frames, events = _matched_frames(capture)
    selected, complete_count, yaws, times = _select_turn(events, turn_index, require_complete_turn)
    timing = _timing_context([events[index] for index in selected], registration)
    first, last = bin_range
    indices, counts = [], []
    bin_count = None
    with (capture / "frames.tlv").open("rb") as raw:
        for index in selected:
            frame = frames[index]
            if 2 not in frame.get("tlv_types", []):
                continue
            packet = read_indexed_packet(raw, frame)
            types = [kind for kind, _, _ in iter_packet_tlvs(packet)]
            if types != frame["tlv_types"] or types.count(2) != 1:
                raise ValueError(f"frame {frame['frame_num']}: invalid indexed TLV2")
            profile = extract_range_profile(packet)
            if not profile or (bin_count is not None and len(profile) != bin_count):
                raise ValueError(f"frame {frame['frame_num']}: empty or inconsistent TLV2 profile")
            bin_count = len(profile)
            if last >= bin_count:
                raise ValueError(f"frame {frame['frame_num']}: bin_range exceeds {bin_count} TLV2 bins")
            indices.append(index)
            counts.append(max(profile[first:last + 1]))

    db = q9_counts_to_relative_db(counts, q_bits=q_bits, num_virtual_antennas=num_virtual_antennas)
    result = analyze_beam_pattern(yaws[indices], db, expected_peak_yaw_deg=expected_peak_yaw_deg,
                                  half_window_deg=half_window_deg, psf_step_deg=psf_step_deg)
    bin_size = range_profile_bin_size_m(content, bin_count)
    bearings, stamps = yaws[selected], times[selected]
    rates = np.abs(_signed_difference(bearings[1:], bearings[:-1])) / np.diff(stamps) / 6.0
    rpm = float(np.median(rates))
    if not math.isfinite(rpm):
        raise ValueError("measured RPM estimate must be finite")
    result.update(timing, cfg_sha256=digest, bin_range=list(bin_range), bin_size_m=bin_size,
                  reference_range_m=None if bin_size is None else (first + last) / 2.0 * bin_size,
                  measured_rpm_estimate=rpm, complete_turns_found=complete_count,
                  sample_count=len(indices), turn_index=(turn_index or 0) if complete_count else None)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture_dir", type=Path)
    bins = parser.add_mutually_exclusive_group(required=True)
    bins.add_argument("--bin-range", nargs=2, type=int, metavar=("FIRST", "LAST"),
                      help="inclusive zero-based TLV2 bins for the fixed reflector")
    bins.add_argument("--bin", type=int, metavar="INDEX", help="one zero-based TLV2 bin")
    parser.add_argument("--turn-index", type=int, help="zero-based index among complete turns")
    parser.add_argument("--expected-peak-yaw-deg", type=float)
    parser.add_argument("--half-window-deg", type=float, default=30.0)
    parser.add_argument("--psf-step-deg", type=float)
    parser.add_argument("--num-virtual-antennas", type=int, default=1)
    parser.add_argument("--psf-out", type=Path)
    parser.add_argument("--report-out", type=Path)
    args = parser.parse_args(argv)
    try:
        destinations = [path.resolve() for path in (args.report_out, args.psf_out) if path is not None]
        sources = {(args.capture_dir / name).resolve() for name in INPUT_NAMES}
        if len(set(destinations)) != len(destinations) or sources.intersection(destinations):
            raise ValueError("output paths must be distinct and preserve the capture inputs")
        result = measure_beam_pattern_from_capture(
            args.capture_dir, bin_range=args.bin_range if args.bin is None else (args.bin, args.bin),
            turn_index=args.turn_index, expected_peak_yaw_deg=args.expected_peak_yaw_deg,
            half_window_deg=args.half_window_deg, psf_step_deg=args.psf_step_deg,
            num_virtual_antennas=args.num_virtual_antennas,
        )
        report = json.dumps(result, allow_nan=False, indent=2) + "\n"
        if args.psf_out is not None:
            args.psf_out.write_text(json.dumps(result["psf"], allow_nan=False, indent=2) + "\n",
                                    encoding="utf-8", newline="\n")
        if args.report_out is not None:
            args.report_out.write_text(report, encoding="utf-8", newline="\n")
    except (OSError, ValueError, ArithmeticError, TypeError, KeyError) as error:
        parser.error(str(error))
    sys.stdout.write(report)


if __name__ == "__main__":
    main()
