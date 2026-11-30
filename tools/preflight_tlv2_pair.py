"""Check a target/empty TLV2 pair before comparing two archived PPI windows."""

import argparse
import base64
import hashlib
import json
import math
from pathlib import Path

from radar_replay import CaptureCatalog, _angle_context, _historical_angles, _record_identity


def _inspect(capture, index, start, span, end_bin, limit, label, issues):
    def fail(reason):
        issues.append(f"{label}:{reason}")

    catalog = CaptureCatalog(capture.parent)
    result = {"capture": capture.name, "index": index, "cfg_sha256": None, "angle_context": None,
              "sector_spokes": 0, "max_gap_deg": None, "bin_count": None, "bin_size_m": None}
    meta = catalog._read_metadata(capture)
    if meta.get("recording_status") != "completed":
        fail("recording_not_completed")
    cfg = meta.get("active_config") or {}
    content = cfg.get("content") if isinstance(cfg, dict) else None
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest() if isinstance(content, str) and content else None
    if digest is None or digest != cfg.get("sha256"):
        fail("cfg_unverified")
    else:
        result["cfg_sha256"] = digest
    frame = catalog.get_frame(capture.name, index, include_intensity=True)
    history = frame["historical_intensity"]
    result.update(frame_num=frame["frame_num"], bin_size_m=history["bin_size_m"],
                  selected_status=history["selected_status"])
    if history["selected_status"] != "registered":
        fail("selected_tlv2_not_registered")
    offsets = {}
    for spoke in history["spokes"]:
        offset = (spoke["yaw_deg"] - start) % 360
        if offset <= span:
            offsets[spoke["record_index"]] = offset
    unique = sorted(set(offsets.values()))
    result["sector_spokes"] = len(unique)
    if len(unique) < 2:
        fail("insufficient_sector_spokes")
    else:
        edges = [0, *unique, span]
        gap = max(b - a for a, b in zip(edges, edges[1:]))
        result["max_gap_deg"] = gap
        if gap > limit:
            fail("sector_gap_exceeds_limit")

    lengths = {len(base64.b64decode(s["profile_u16le"])) // 2 for s in history["spokes"]
               if s["record_index"] in offsets}
    if len(lengths) == 1:
        result["bin_count"] = lengths.pop()
    if not result["bin_size_m"] or result["bin_count"] is None or end_bin >= result["bin_count"]:
        fail("range_grid_unavailable")

    # Join the exact records behind the spokes, not merely the startup metadata.
    wanted = {_record_identity(row) for i, row in enumerate(catalog._iter_frame_records(capture)) if i in offsets}
    events = _historical_angles(capture, wanted)
    registered = [event for event in events.values() if event and event.get("status") == "registered"]
    contexts = {_angle_context(event) for event in registered}
    if len(registered) != len(offsets) or len(contexts) != 1:
        fail("angle_context_unavailable")
    else:
        context, = contexts
        if (not context[0] or context[1] not in (-1, 1)
                or any(type(value) not in (int, float) or not math.isfinite(value) for value in context[2:5])
                or type(context[5]) is not bool):
            fail("angle_context_unavailable")
        else:
            result["angle_context"] = list(context)

    in_order = list(offsets.values())
    steps = [b - a for a, b in zip(in_order, in_order[1:])]
    signs = {1 if step > 0 else -1 for step in steps if abs(step) > 1e-8}
    result["sector_scan_direction"] = signs.pop() if len(signs) == 1 else None
    if result["sector_scan_direction"] is None:
        fail("sector_direction_unavailable")
    return result


def preflight_pair(target, empty, *, target_index, empty_index, sector, bins, max_gap_deg):
    """Read-only eligibility check; success is not proof of field truth."""
    target, empty = target.resolve(), empty.resolve()
    start, end = sector
    low_bin, high_bin = bins
    if not all(0 <= a < 360 for a in sector) or start == end:
        raise ValueError("sector must have two different angles in [0, 360)")
    if not (0 < max_gap_deg < 180 and 1 <= low_bin <= high_bin <= 2047):
        raise ValueError("invalid range bins or angular gap limit")
    if min(target_index, empty_index) < 0:
        raise ValueError("record indices must be non-negative")
    if target == empty or target.samefile(empty):
        raise ValueError("target and empty must be different capture directories")

    issues = []
    span = (end - start) % 360
    positive = _inspect(target, target_index, start, span, high_bin, max_gap_deg, "target", issues)
    control = _inspect(empty, empty_index, start, span, high_bin, max_gap_deg, "empty", issues)
    for key, reason in (("cfg_sha256", "cfg_mismatch"), ("angle_context", "angle_context_mismatch"),
                        ("sector_scan_direction", "scan_direction_mismatch"), ("bin_count", "range_grid_mismatch"),
                        ("bin_size_m", "bin_size_mismatch")):
        if None not in (positive[key], control[key]) and positive[key] != control[key]:
            issues.append(reason)
    return {
        "schema": "o04-tlv2-pair-preflight-v1",
        "ready_for_comparison": not issues, "target_truth_verified": False,
        "operator_must_confirm": ["target_and_empty_labels", "same_site_and_mount", "same_motor_speed",
                                  "target_range_and_bearing", "same_display_options"],
        "sector_deg": list(sector), "bins": list(bins), "max_gap_limit_deg": max_gap_deg,
        "captures": {"target": positive, "empty": control}, "issues": issues,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path)
    parser.add_argument("empty", type=Path)
    parser.add_argument("--target-index", type=int, required=True)
    parser.add_argument("--empty-index", type=int, required=True)
    parser.add_argument("--sector", type=float, nargs=2, required=True)
    parser.add_argument("--bins", type=int, nargs=2, required=True)
    parser.add_argument("--max-gap-deg", type=float, required=True)
    try:
        report = preflight_pair(**vars(parser.parse_args(argv)))
    except (ValueError, OSError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(report, allow_nan=False))
    return 0 if report["ready_for_comparison"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
