"""Conservative TLV2 distance-axis arithmetic from a *recorded* AWR2944 CFG.

This module never configures hardware. Its numbers assume the TI OOB real-ADC
range FFT: next-power-of-two FFT length and a positive-frequency TLV2 half.
They describe nominal bin locations, not target detection or calibration.
TI CLI field reference: https://dr-download.ti.com/software-development/
software-development-kit-sdk/MD-U4MY7aGNn5/04.06.00.01/
mmwave_mcuplus_sdk_user_guide.pdf
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

from range_profile_axis import range_profile_bin_size_m


def _fallback(reason: str, bin_count: int, config_sha256: str | None = None) -> dict:
    return {
        "range_axis": "bin_index_uncalibrated",
        "reason": reason,
        "config_sha256": config_sha256,
        "tlv2_bin_count": bin_count,
        "fft_size": None,
        "range_bin_size_m": None,
        "nominal_unambiguous_range_m": None,
        "last_tlv2_bin_m": None,
        "cfar_range_fov_m": None,
        "frame_period_ms": None,
        "interpretation": "Raw TLV2 bin index only; no distance conversion or detection claim.",
    }


def _one(commands: dict[str, list[list[str]]], name: str) -> list[str]:
    rows = commands.get(name, [])
    if len(rows) != 1:
        raise ValueError(f"{name}: expected exactly one command, found {len(rows)}")
    return rows[0]


def _positive_float(value: str, field: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{field}: expected positive finite value")
    return number


def _cfg_commands(content: str) -> dict[str, list[list[str]]]:
    commands: dict[str, list[list[str]]] = {}
    for raw in content.splitlines():
        tokens = raw.split("%", 1)[0].split("#", 1)[0].split()
        if tokens:
            commands.setdefault(tokens[0], []).append(tokens)
    return commands


def _configured_range_filter(commands: dict[str, list[list[str]]]) -> list[float] | None:
    rows = commands.get("cfarFovCfg", [])
    if any(len(row) != 5 or row[1] not in ("-1", "0") or row[2] not in ("0", "1") for row in rows):
        raise ValueError("cfarFovCfg: unsupported or incomplete command")
    ranges = [row for row in rows if row[2] == "0"]
    if len(ranges) > 1:
        raise ValueError("cfarFovCfg: conflicting range filters")
    if not ranges:
        return None
    low, high = map(float, ranges[0][3:5])
    if not all(map(math.isfinite, (low, high))) or low < 0 or high <= low:
        raise ValueError("cfarFovCfg: invalid range filter")
    return [low, high]


def _finite_browser_step(content: str, bin_count: int) -> float | None:
    try:
        step = range_profile_bin_size_m(content, bin_count)
    except (ZeroDivisionError, OverflowError):
        return None
    return step if step is not None and step > 0 and math.isfinite(step * bin_count) else None


def diagnose_capture_range_axis(metadata: dict, tlv2_bin_count: int) -> dict:
    """Return a theoretical axis, or preserve raw bin indices if evidence is weak.

    ``metadata`` is the captured ``metadata.json`` object, not a current CFG
    file that may have changed since acquisition. No files are read or written.
    """
    if not isinstance(tlv2_bin_count, int) or isinstance(tlv2_bin_count, bool) or tlv2_bin_count <= 0:
        return _fallback("TLV2 bin count is missing or invalid", tlv2_bin_count)
    config = metadata.get("active_config") if isinstance(metadata, dict) else None
    if not isinstance(config, dict) or not isinstance(config.get("content"), str) or not config["content"].strip():
        return _fallback("missing active_config.content in capture metadata", tlv2_bin_count)

    content = config["content"]
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest()
    if config.get("sha256") is not None and config["sha256"] != digest:
        return _fallback("active_config SHA-256 does not match content", tlv2_bin_count, digest)

    commands = _cfg_commands(content)

    try:
        adc = _one(commands, "adcCfg")
        profile = _one(commands, "profileCfg")
        frame = _one(commands, "frameCfg")
        if len(adc) != 3 or adc[2] != "0":
            raise ValueError("adcCfg: only real ADC output can use this conversion")
        if len(profile) < 12 or len(frame) != 9:
            raise ValueError("profileCfg/frameCfg: unsupported or incomplete CLI layout")
        if commands.get("dfeDataOutputMode") not in (None, [["dfeDataOutputMode", "1"]]):
            raise ValueError("dfeDataOutputMode: only legacy frame mode is supported")

        adc_samples = int(profile[10])
        frame_adc_samples = int(frame[5])
        if adc_samples <= 0 or adc_samples > 1_000_000:
            raise ValueError("profileCfg: invalid ADC sample count")
        if frame_adc_samples != adc_samples:
            raise ValueError("frameCfg: ADC sample count differs from profileCfg")
        chirp_start, chirp_end = int(frame[1]), int(frame[2])
        if chirp_start < 0 or chirp_end > 511 or chirp_start > chirp_end or int(frame[3]) <= 0:
            raise ValueError("frameCfg: invalid chirp indices or loop count")
        frame_chirps = set(range(chirp_start, chirp_end + 1))
        uncovered = frame_chirps.copy()
        profile_id = int(profile[1])
        for chirp in commands.get("chirpCfg", []):
            if len(chirp) < 4:
                raise ValueError("chirpCfg: incomplete command")
            start, end, chirp_profile = map(int, chirp[1:4])
            if start > end:
                raise ValueError("chirpCfg: invalid chirp indices")
            active = frame_chirps.intersection(range(start, end + 1))
            if active and chirp_profile != profile_id:
                raise ValueError("chirpCfg: active chirp references a different profileCfg")
            uncovered.difference_update(active)
        if uncovered:
            raise ValueError("chirpCfg: frame chirp range is not fully defined")

        slope = _positive_float(profile[8], "profileCfg slope") * 1e12
        sample_rate = _positive_float(profile[11], "profileCfg sample rate") * 1e3
        if not all(math.isfinite(value) and value > 0 for value in (slope, sample_rate)):
            raise ValueError("profileCfg: converted slope or sample rate is not finite")
        frame_period = _positive_float(frame[6], "frameCfg period")
        fft_size = 1 << (adc_samples - 1).bit_length()
        if tlv2_bin_count != fft_size // 2:
            raise ValueError("TLV2 bin count differs from real-ADC FFT positive half")

        cfar_range = _configured_range_filter(commands)
    except (ValueError, OverflowError, IndexError) as exc:
        return _fallback(str(exc), tlv2_bin_count, digest)

    step = _finite_browser_step(" ".join(profile), tlv2_bin_count)
    if step is None:
        return _fallback("profileCfg: theoretical range axis is unsupported or not finite", tlv2_bin_count, digest)
    return {
        "range_axis": "metres_theoretical_uncalibrated",
        "reason": None,
        "config_sha256": digest,
        "tlv2_bin_count": tlv2_bin_count,
        "fft_size": fft_size,
        "adc_samples": adc_samples,
        "adc_output_format": "real",
        "range_bin_size_m": step,
        "nominal_unambiguous_range_m": step * tlv2_bin_count,
        "last_tlv2_bin_m": step * (tlv2_bin_count - 1),
        "cfar_range_fov_m": cfar_range,
        "frame_period_ms": frame_period,
        "interpretation": (
            "Theoretical real-ADC FFT conversion from captured CFG; not a detection "
            "or field-validated range claim. cfarFovCfg filters output points only."
        ),
    }


def describe_range_domains(metadata: dict, tlv2_bin_count: int, ppi_radius_m: float) -> dict:
    """Compare configured filtering, requested zoom and the TLV2 range coordinate."""
    if type(tlv2_bin_count) is not int or tlv2_bin_count < 1:
        raise ValueError("TLV2 bin count must be a positive integer")
    if ppi_radius_m not in (15, 30, 50, 100, 200):
        raise ValueError("PPI radius must be one of the current metric display presets")
    axis = diagnose_capture_range_axis(metadata, tlv2_bin_count)
    cfg = metadata.get("active_config") if isinstance(metadata, dict) else None
    content = cfg.get("content") if isinstance(cfg, dict) else None
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest() if isinstance(content, str) and content.strip() else None
    expected = cfg.get("sha256") if isinstance(cfg, dict) else None
    integrity = ("missing_content" if digest is None else "hash_not_provided" if expected is None
                 else "verified" if expected == digest else "hash_mismatch")
    filt = None
    filter_note = None
    if integrity in ("verified", "hash_not_provided"):
        try:
            filt = _configured_range_filter(_cfg_commands(content))
        except ValueError as exc:
            filter_note = str(exc)
    else:
        filter_note = integrity

    browser_step = (_finite_browser_step(content, tlv2_bin_count)
                    if integrity in ("verified", "hash_not_provided") else None)
    bin_end = tlv2_bin_count - 1
    browser_end = browser_step * bin_end if browser_step is not None else None
    historical_end = browser_end if integrity == "verified" else None
    return {
        "configuration_integrity": integrity,
        "configured_detection_filter_m": filt,
        "detection_filter_note": filter_note,
        "requested_ppi_radius_m": ppi_radius_m,
        "effective_live_tlv2_ppi_radius_m": ppi_radius_m if browser_end is not None else None,
        "effective_historical_tlv2_ppi_radius_m": (
            min(ppi_radius_m, historical_end) if historical_end is not None else None
        ),
        "range_profile_axis_units": "m" if browser_end is not None else "bin",
        "range_profile_axis_last_coordinate": browser_end if browser_end is not None else bin_end,
        "browser_range_profile_bin_size_m": browser_step,
        "tlv2_axis": axis,
        "physical_detection_verified": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--metadata", type=Path, help="Recorded metadata.json")
    source.add_argument("--cfg", type=Path, help="Standalone CFG to inspect (does not prove application)")
    parser.add_argument("--tlv2-bins", type=int, required=True, help="Observed range-profile length")
    parser.add_argument("--ppi-radius-m", type=int, choices=(15, 30, 50, 100, 200), required=True)
    args = parser.parse_args()
    try:
        if args.cfg:
            content = args.cfg.read_bytes().decode("utf-8-sig")
            digest = hashlib.sha256(content.encode("utf-8")).hexdigest()
            metadata = {"active_config": {"content": content, "sha256": digest}}
        else:
            metadata = json.loads(args.metadata.read_text(encoding="utf-8-sig"))
        report = describe_range_domains(metadata, args.tlv2_bins, args.ppi_radius_m)
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
    report["input_kind"] = "standalone_cfg_not_proof_of_application" if args.cfg else "capture_metadata"
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
