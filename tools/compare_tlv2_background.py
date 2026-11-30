"""Export paired raw/background TLV2 PPI images and display metrics offline."""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
from pathlib import Path

from radar_replay import CaptureCatalog


ROOT = Path(__file__).resolve().parents[1]
RADAR_APP = ROOT / "radar_app.html"
COMPARISON_SCRIPT = Path(__file__).with_suffix(".js")
MAX_WINDOWS = 20
CHROME_WINDOWS = Path("C:/Program Files/Google/Chrome/Application/chrome.exe")


def _roi(values):
    if values is None:
        return None
    a, b, low, high = values
    if not (0 <= a < 360 and 0 <= b < 360 and 1 <= low <= high <= 2047
            and int(low) == low and int(high) == high):
        raise ValueError("ROI format: start_deg,end_deg,start_bin,end_bin (bins start at 1)")
    return [a, b, int(low), int(high)]


def export_windows(windows: list[dict], output_dir: Path, *, scene: str = "candidate",
                   target_roi=None, neighbor_roi=None, threshold: float = 0.0,
                   brightness: float = 1.0, bright_level: float = 0.65,
                   scale_ceiling: float | None = None,
                   chrome_executable: Path | None = None) -> dict:
    """Render paired PNGs using the application's real historical PPI canvas."""
    output_dir = Path(output_dir).resolve()
    if output_dir.exists():
        raise FileExistsError(output_dir)
    if not 1 <= len(windows) <= MAX_WINDOWS:
        raise ValueError(f"comparison requires 1 to {MAX_WINDOWS} replay windows")
    indices = [frame.get("record_index") for frame in windows]
    if (any(type(index) is not int or index < 0 for index in indices)
            or any(a >= b for a, b in zip(indices, indices[1:]))):
        raise ValueError("record indices must be unique and increasing")
    if scene not in ("candidate", "target", "empty"):
        raise ValueError("scene must be candidate, target, or empty")
    if (target_roi is None) != (neighbor_roi is None) or scene == "target" and target_roi is None:
        raise ValueError("target and neighboring comparison ROIs must be supplied together")
    if not (0 <= threshold <= 0.95 and 0.1 <= brightness <= 1 and 0 < bright_level <= brightness):
        raise ValueError("invalid display threshold, brightness, or bright-region level")
    if scale_ceiling is not None and not (math.isfinite(scale_ceiling) and 0 < scale_ceiling <= 65535):
        raise ValueError("scale ceiling must be in (0, 65535]")
    options = dict(target_roi=_roi(target_roi), neighbor_roi=_roi(neighbor_roi),
                   threshold=threshold, brightness=brightness, bright_level=bright_level,
                   scale_ceiling=scale_ceiling)

    # Browser use is a local opt-in developer dependency, not a server dependency.
    from playwright.sync_api import sync_playwright

    script = COMPARISON_SCRIPT.read_text(encoding="utf-8")
    chrome = chrome_executable or (CHROME_WINDOWS if os.name == "nt" and CHROME_WINDOWS.is_file() else None)
    launch_options = {"executable_path": str(chrome)} if chrome else {}
    output_dir.mkdir(parents=True, exist_ok=False)
    reference = None
    frames = []
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(**launch_options)
        try:
            context = browser.new_context(offline=True, viewport={"width": 1440, "height": 900}, device_scale_factor=1)
            page = context.new_page()
            page.goto(RADAR_APP.as_uri(), wait_until="networkidle")
            page.evaluate("() => { canvas.width = 800; canvas.height = 800; }")
            for frame in windows:
                history = frame.get("historical_intensity") or {}
                replay = {"record_index": frame["record_index"], "historical_intensity": history}
                result = page.evaluate(script, {"frame": replay, "options": options})
                outcome = dict(record_index=frame["record_index"], frame_num=frame.get("frame_num"),
                               time_basis=history.get("time_basis"), window=history.get("window"))
                if result["status"] == "compared":
                    reference = result.pop("reference")
                    for mode in ("raw", "background"):
                        name = f"{frame['record_index']:06d}_{mode}.png"
                        (output_dir / name).write_bytes(base64.b64decode(result.pop(f"{mode}_base64"), validate=True))
                        result[f"{mode}_png"] = name
                frames.append(dict(outcome, **result))
            browser_version = browser.version
        finally:
            browser.close()
    scale = {key: reference[key] for key in ("floor", "ceiling")} if reference else None
    report = dict(
        schema_version=1, scene=scene, scene_label_source="operator_or_unlabeled_candidate",
        range_units=("m" if reference["bin_size_m"] else "bin") if reference else None,
        display=dict(options, scale=scale, reference=reference, canvas_px=800, blind_zone_m=0,
                     scale_policy=("operator_ceiling_zero_floor_locked" if scale_ceiling is not None
                                   else "first_usable_raw_ceiling_zero_floor_locked")),
        metrics=dict(
            units="normalized_display_level_before_alpha_quantization",
            bright_regions="4-connected observed polar cells; never bridge missing angular support",
            change="mean absolute display-level change in exact common yaw/bin cells of adjacent windows",
            target_truth_verified=False, detection_performance_claim=False,
        ),
        sources=dict(browser_version=browser_version,
                     radar_app_sha256=hashlib.sha256(RADAR_APP.read_bytes()).hexdigest(),
                     comparison_script_sha256=hashlib.sha256(script.encode("utf-8")).hexdigest(),
                     windows_sha256=hashlib.sha256(json.dumps(windows, sort_keys=True).encode("utf-8")).hexdigest()),
        frames=frames,
    )
    (output_dir / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    # A decode/browser/write error leaves no success marker and never overwrites any report.
    if any(row["status"] == "compared" for row in frames):
        (output_dir / "COMPLETE").touch()
    return report


def _parse_roi(value: str):
    try:
        return _roi(tuple(map(float, value.split(","))))
    except (ValueError, OverflowError, TypeError) as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--start-index", required=True, type=int, help="Zero-based archive record index")
    parser.add_argument("--frames", default=1, type=int, help=f"Consecutive replay windows (max {MAX_WINDOWS})")
    parser.add_argument("--scene", choices=("candidate", "target", "empty"), default="candidate",
                        help="Scene label supplied by operator; does not imply target truth")
    parser.add_argument("--target-roi", type=_parse_roi, help="azimuth_start,azimuth_end,bin_start,bin_end")
    parser.add_argument("--neighbor-roi", type=_parse_roi, help="Same format; target cells excluded from neighborhood")
    parser.add_argument("--threshold", type=float, default=0.0)
    parser.add_argument("--brightness", type=float, default=1.0)
    parser.add_argument("--bright-level", type=float, default=0.65)
    parser.add_argument("--scale-ceiling", type=float, help="Reuse the same display scale across separate captures")
    parser.add_argument("--chrome-executable", type=Path)
    args = parser.parse_args(argv)
    capture_dir, output_dir = args.capture_dir.resolve(), args.output_dir.resolve()
    if output_dir.is_relative_to(capture_dir):
        parser.error("output must be outside the input capture")
    if args.start_index < 0 or not 1 <= args.frames <= MAX_WINDOWS:
        parser.error(f"use a non-negative start index and 1 to {MAX_WINDOWS} frames")
    if not all(math.isfinite(value) for value in (args.threshold, args.brightness, args.bright_level)):
        parser.error("display settings must be finite")
    try:
        catalog = CaptureCatalog(capture_dir.parent)
        windows = [catalog.get_frame(capture_dir.name, index, include_intensity=True)
                   for index in range(args.start_index, args.start_index + args.frames)]
        report = export_windows(windows, output_dir, scene=args.scene, target_roi=args.target_roi,
                                neighbor_roi=args.neighbor_roi, threshold=args.threshold,
                                brightness=args.brightness, bright_level=args.bright_level,
                                scale_ceiling=args.scale_ceiling,
                                chrome_executable=args.chrome_executable)
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
    compared = sum(row["status"] == "compared" for row in report["frames"])
    print(f"Compared {compared}/{len(windows)} replay windows. Report: {output_dir / 'report.json'}")
    return 0 if compared else 1


if __name__ == "__main__":
    raise SystemExit(main())
