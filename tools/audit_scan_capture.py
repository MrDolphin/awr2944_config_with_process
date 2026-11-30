"""Print a deterministic, read-only baseline for a recorded radar scan."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from tools.register_scan_capture import (
    MAGIC_WORD, MAX_INDEXED_PACKET_BYTES, PACKET_HEADER, iter_packet_tlvs, read_indexed_packet,
)


INPUT_NAMES = (
    "metadata.json", "frames.jsonl", "frames.tlv", "motor_samples.jsonl",
    "live_registration.jsonl", "turn_diagnostics.jsonl", "points.csv",
)
COUNTER_MOD = 2**32


def _fingerprint(path):
    digest = hashlib.sha256()
    size = 0
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(2**20), b""):
            digest.update(chunk)
            size += len(chunk)
    return {"bytes": size, "sha256": digest.hexdigest()}


def _read_rows(path):
    with path.open(encoding="utf-8") as source:
        rows = []
        for line_num, line in enumerate(source, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError("expected a JSON object")
            except ValueError as error:
                raise ValueError(f"{path.name} line {line_num}: {error}") from error
            rows.append(row)
    return rows


def _identity(row):
    number, stamp = row.get("frame_num"), row.get("host_monotonic_s")
    if (type(number) is not int or not 0 <= number < COUNTER_MOD
            or type(stamp) not in (float, int) or not math.isfinite(stamp)):
        raise ValueError("invalid frame number or host timestamp")
    return number, stamp


def _frame_counter(frames):
    if not frames:
        return dict(status="undetermined", missing_count=None, gaps=[], discontinuities=[])
    gaps, discontinuities = [], []
    for previous, current in zip(frames, frames[1:]):
        left, t0 = _identity(previous)
        right, t1 = _identity(current)
        step = (right - left) % COUNTER_MOD
        if step == 0 or step > COUNTER_MOD // 2 or t1 <= t0:
            discontinuities.append(dict(after_frame_num=left, before_frame_num=right,
                                        record_index=current["record_index"]))
        elif step > 1:
            gaps.append(dict(after_frame_num=left, before_frame_num=right,
                             first_missing_frame_num=(left + 1) % COUNTER_MOD,
                             last_missing_frame_num=(right - 1) % COUNTER_MOD,
                             count=step - 1))
    return dict(status="partial" if discontinuities else "observed",
                missing_count=sum(gap["count"] for gap in gaps),
                gaps=gaps, discontinuities=discontinuities)


def _embedded_next_header(packet, raw_offset):
    _, version, _, platform, frame_num, *_ = PACKET_HEADER.unpack_from(packet)
    cursor = PACKET_HEADER.size
    while (offset := packet.find(MAGIC_WORD, cursor)) != -1:
        available = len(packet) - offset
        if available < PACKET_HEADER.size:
            break
        _, next_version, size, next_platform, number, *_ = PACKET_HEADER.unpack_from(packet, offset)
        if (next_version == version and next_platform == platform
                and number == (frame_num + 1) % COUNTER_MOD
                and available < size <= MAX_INDEXED_PACKET_BYTES):
            return dict(frame_num=number, file_offset=raw_offset + offset,
                        bytes_present=available, declared_length=size)
        cursor = offset + len(MAGIC_WORD)
    return None


def _audit_tlv2(frames, path):
    if not frames or not path.is_file():
        return dict(status="undetermined", verified_count=None, absent_count=None,
                    undetermined_count=len(frames) if frames is not None else None, issues=[])
    verified = absent = 0
    issues = []
    with path.open("rb") as raw:
        for frame in frames:
            packet = None
            try:
                packet = read_indexed_packet(raw, frame)
                packet_types = []
                for kind, _, length in iter_packet_tlvs(packet):
                    if kind == 2 and (2 in packet_types or not 0 < length <= 4096 or length % 2):
                        raise ValueError("invalid or duplicate TLV2 payload")
                    packet_types.append(kind)
                if frame.get("tlv_types") != packet_types:
                    raise ValueError("parsed TLV types disagree with frame index")
            except ValueError as error:
                issue = {key: frame.get(key) for key in ("record_index", "frame_num", "raw_offset", "raw_length")}
                issue["reason"] = str(error)
                if packet is not None:
                    header = _embedded_next_header(packet, frame["raw_offset"])
                    if header is not None:
                        issue["embedded_next_header"] = header
                issues.append(issue)
                continue
            if 2 in packet_types:
                verified += 1
            else:
                absent += 1
    return dict(status="partial" if issues else "verified", verified_count=verified,
                absent_count=absent, undetermined_count=len(issues), issues=issues)


def _audit_registration(frames, events):
    if not frames or events is None:
        return dict(status="undetermined", registered_count=None, rejected_count=None,
                    unobserved_count=None, unmatched_events=None, rejected_by_status=None)
    raw_ids = {_identity(frame) for frame in frames}
    for_frame = {}
    for event in events:
        key = _identity(event)
        status = event.get("status")
        if key in for_frame or not isinstance(status, str) or not status:
            raise ValueError("live_registration.jsonl: duplicate identity or invalid status")
        for_frame[key] = status
    matched = raw_ids & for_frame.keys()
    counts = Counter(for_frame[key] for key in matched)
    registered = counts.pop("registered", 0)
    unobserved = len(raw_ids - matched)
    return dict(status="partial" if unobserved else "observed", registered_count=registered,
                rejected_count=sum(counts.values()), unobserved_count=unobserved,
                unmatched_events=len(for_frame) - len(matched), rejected_by_status=dict(counts))


def audit_capture(root):
    """Report only evidence present in this capture, without replaying or fixing it."""
    root = Path(root)
    if not root.is_dir():
        raise ValueError("capture directory does not exist")
    files = {name: _fingerprint(root / name) if (root / name).is_file() else None
             for name in INPUT_NAMES}
    metadata = (json.loads((root / "metadata.json").read_text(encoding="utf-8"))
                if files["metadata.json"] else {})
    if not isinstance(metadata, dict):
        raise ValueError("metadata.json: expected a JSON object")
    cfg = metadata.get("active_config")
    cfg = cfg if isinstance(cfg, dict) else {}
    content, declared = cfg.get("content"), cfg.get("sha256")
    declared = declared if isinstance(declared, str) else None
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest() if isinstance(content, str) else None
    config = dict(declared_sha256=declared, content_sha256=digest,
                  status="undetermined" if not (digest and declared)
                  else "verified" if digest == declared else "mismatch")
    frames = _read_rows(root / "frames.jsonl") if files["frames.jsonl"] else None
    if frames:
        for index, frame in enumerate(frames):
            _identity(frame)
            if type(frame.get("record_index")) is not int or frame["record_index"] != index:
                raise ValueError("frames.jsonl: record_index must be contiguous from zero")
        if len({_identity(frame) for frame in frames}) != len(frames):
            raise ValueError("frames.jsonl: duplicate frame identity")
    events = (_read_rows(root / "live_registration.jsonl")
              if files["live_registration.jsonl"] else None)
    return dict(schema_version=1, capture=root.name, files=files, config=config,
                indexed_frames=len(frames) if frames is not None else None,
                recorder_dropped_frames=metadata.get("dropped_frames"),
                frame_counter=_frame_counter(frames),
                tlv2=_audit_tlv2(frames, root / "frames.tlv"),
                registration=_audit_registration(frames, events))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture_dir", type=Path)
    args = parser.parse_args(argv)
    try:
        report = audit_capture(args.capture_dir)
        print(json.dumps(report, ensure_ascii=True, sort_keys=True, indent=2, allow_nan=False))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
