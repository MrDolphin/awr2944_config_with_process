"""Analytical and recorded-fixture tests for offline beam measurements."""

import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from polar_intensity_dsp import (
    TI_Q9_DB_PER_COUNT,
    load_psf_kernel_from_json,
    richardson_lucy_azimuth_sharpen,
)
from range_profile_axis import range_profile_bin_size_m
from tools.measure_beam_pattern import analyze_beam_pattern, measure_beam_pattern_from_capture


def gaussian_two_way_db(offset_deg):
    return -6.0 * (np.asarray(offset_deg) / 5.0) ** 2


class BeamPatternTests(unittest.TestCase):
    def test_gaussian_widths_peak_offset_and_psf(self):
        x = np.linspace(-30, 30, 601)
        result = analyze_beam_pattern(x + 85, gaussian_two_way_db(x - 0.035),
                                      expected_peak_yaw_deg=84.5)
        self.assertAlmostEqual(result["peak_yaw_deg"], 85.035, places=8)
        self.assertAlmostEqual(result["mainlobe_offset_deg"], 0.535, places=8)
        self.assertAlmostEqual(result["mainlobe_center_3db_yaw_deg"], 85.035, delta=0.002)
        self.assertAlmostEqual(result["mainlobe_asymmetry_deg"], 0, delta=0.003)
        self.assertAlmostEqual(result["two_way_3db_beamwidth_deg"], 10 / math.sqrt(2), delta=0.004)
        self.assertAlmostEqual(result["two_way_6db_beamwidth_deg"], 10, delta=0.004)
        self.assertEqual(result["one_way_3db_beamwidth_deg"], result["two_way_6db_beamwidth_deg"])
        self.assertAlmostEqual(result["one_way_6db_beamwidth_deg"], 10 * math.sqrt(2), delta=0.004)
        self.assertEqual(result["one_way_assumption"], "symmetric_tx_rx_halved_db")
        self.assertIsNone(result["first_sidelobe_two_way_db"])
        psf = result["psf"]
        self.assertEqual(psf["schema_version"], 1)
        self.assertEqual(psf["domain"], "two_way_linear_power")
        self.assertAlmostEqual(psf["step_deg"], 0.1)
        self.assertEqual(len(psf["weights"]) % 2, 1)
        np.testing.assert_allclose(psf["angles_deg"], -np.asarray(psf["angles_deg"])[::-1])
        np.testing.assert_allclose(np.diff(psf["angles_deg"]), psf["step_deg"])
        self.assertAlmostEqual(sum(psf["weights"]), 1.0)
        self.assertGreaterEqual(min(psf["weights"]), 0)
        self.assertEqual(psf["weights"], psf["kernel"])

    def test_sinc_fourth_power_resolves_first_sidelobes(self):
        x = np.linspace(-30, 30, 2401)
        power = 40 * np.log10(np.maximum(np.abs(np.sinc(x / 9)), 1e-10))
        result = analyze_beam_pattern(x, power)
        self.assertAlmostEqual(result["first_sidelobe_two_way_db"], -26.52, delta=0.04)
        self.assertAlmostEqual(result["first_sidelobe_one_way_db"], -13.26, delta=0.02)
        self.assertAlmostEqual(result["left_sidelobe_two_way_db"], result["right_sidelobe_two_way_db"])
        self.assertAlmostEqual(result["left_sidelobe_offset_deg"], -12.87, delta=0.03)
        self.assertAlmostEqual(result["right_sidelobe_offset_deg"], 12.87, delta=0.03)

    def test_baseline_ripple_is_not_a_sidelobe(self):
        x = np.linspace(-20, 20, 401)
        power = np.maximum(gaussian_two_way_db(x), -24 + 0.2 * np.cos(x * 4))
        result = analyze_beam_pattern(x, power)
        self.assertIsNone(result["first_sidelobe_two_way_db"])
        self.assertIsNone(result["first_sidelobe_one_way_db"])

    def test_north_crossing_and_reverse_or_unsorted_order(self):
        yaws = np.linspace(-20, 20, 401) % 360
        power = gaussian_two_way_db(np.linspace(-20, 20, 401) - 0.2)
        result = analyze_beam_pattern(yaws, power, expected_peak_yaw_deg=359.5)
        self.assertAlmostEqual(result["peak_yaw_deg"], 0.2, places=8)
        self.assertAlmostEqual(result["mainlobe_offset_deg"], 0.7, places=8)
        self.assertEqual(result, analyze_beam_pattern(yaws[::-1], power[::-1], expected_peak_yaw_deg=359.5))
        order = np.random.default_rng(42).permutation(yaws.size)
        self.assertEqual(result, analyze_beam_pattern(yaws[order], power[order], expected_peak_yaw_deg=359.5))

    def test_deep_width_requires_both_observed_crossings(self):
        x = np.linspace(-6, 9, 151)
        result = analyze_beam_pattern(x, gaussian_two_way_db(x), psf_step_deg=0.25)
        self.assertIsNone(result["one_way_6db_beamwidth_deg"])
        self.assertAlmostEqual(result["one_way_3db_beamwidth_deg"], 10)
        self.assertEqual(result["psf"]["angles_deg"][-1], 6)

    def test_asymmetric_mainlobe_offsets_and_first_downward_crossings(self):
        relative_angles = np.linspace(-20, 20, 401)
        half_width = np.where(relative_angles < 0, 3.0, 5.0)
        power = -3.0 * (relative_angles / half_width) ** 2
        power = np.maximum(power, -2.0 - (relative_angles - 12.0) ** 2)
        result = analyze_beam_pattern(relative_angles + 359.5, power)
        self.assertAlmostEqual(result["two_way_3db_beamwidth_deg"], 8.0)
        self.assertAlmostEqual(result["mainlobe_center_3db_yaw_deg"], 0.5)
        self.assertAlmostEqual(result["mainlobe_asymmetry_deg"],
                               2 * ((0.5 - result["peak_yaw_deg"] + 180) % 360 - 180))
        self.assertIsNone(result["mainlobe_offset_deg"])

    def test_rejects_short_nonfinite_shallow_truncated_and_gapped_mainlobes(self):
        x = np.linspace(-12, 12, 241)
        gap = (x < 1) | (x > 2)
        for angles, power, message in (
            (x[:4], np.zeros(4), "at least five"),
            (x, np.full(x.size, np.nan), "finite"),
            (x, np.sin(x), "dynamic range"),
            (x[x >= -2], gaussian_two_way_db(x[x >= -2]), "-3 dB"),
            (x[gap], gaussian_two_way_db(x[gap]), "angular gap"),
        ):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                analyze_beam_pattern(angles, power)


class CaptureBeamPatternTests(unittest.TestCase):
    config = "profileCfg 0 77 7 3 60 0 0 30 1 8 5000 0 0 30\nsensorStart\n"
    clock = "host_packet_parse_monotonic"
    center = 0.2

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.capture = self.root / "capture"

    def write_capture(self, angles, *, attenuation=1.0, missing=None, tlv_missing=None,
                      cfg=True, second_turn_center=None):
        self.capture.mkdir(exist_ok=True)
        direction = int(np.sign(angles[1] - angles[0]))
        metadata = {"registration": {"direction": direction, "time_basis": self.clock,
                                     "rf_latency_s": 0.02, "rf_time_calibrated": True}}
        if cfg:
            metadata["active_config"] = {"content": self.config,
                                         "sha256": hashlib.sha256(self.config.encode()).hexdigest()}
        (self.capture / "metadata.json").write_text(json.dumps(metadata), encoding="utf-8", newline="\n")
        frames, events = [], []
        with (self.capture / "frames.tlv").open("wb") as raw:
            for index, angle in enumerate(angles):
                travel = abs(float(angle - angles[0]))
                center = self.center
                if second_turn_center is not None and travel >= 360:
                    center = second_turn_center
                offset = (angle - center + 180) % 360 - 180
                db = 70 + attenuation * max(float(gaussian_two_way_db(offset)), -50)
                count = round(db / TI_Q9_DB_PER_COUNT)
                has_tlv = not (tlv_missing and tlv_missing[0] <= angle <= tlv_missing[1])
                payload = struct.pack("<II4H", 2, 8, 64000, count, 20, 0) if has_tlv else b""
                packet = struct.pack("<8sIIIIIIII", b"\x02\x01\x04\x03\x06\x05\x08\x07",
                                     0, 40 + len(payload), 0, index, index * 100, 0, int(has_tlv), 0) + payload
                stamp = 1 + travel / 6
                identity = dict(frame_num=index, host_monotonic_s=stamp)
                frames.append(dict(identity, record_index=index, raw_offset=raw.tell(),
                                   raw_length=len(packet), tlv_types=[2] if has_tlv else []))
                raw.write(packet)
                if missing and missing[0] <= angle <= missing[1]:
                    events.append(dict(identity, status="sample_gap"))
                    continue
                events.append(dict(identity, status="registered", yaw_deg=float(angle % 360),
                                   registration_direction=direction, registration_monotonic_s=stamp - 0.02,
                                   sample_gap_s=0.05, angular_span_deg=0.3, time_basis=self.clock,
                                   rf_latency_s=0.02, rf_time_calibrated=True))
        for filename, rows in (("frames.jsonl", frames), ("live_registration.jsonl", events)):
            (self.capture / filename).write_text("".join(json.dumps(row) + "\n" for row in rows),
                                                 encoding="utf-8", newline="\n")

    def run_cli(self, *args):
        script = Path(__file__).resolve().parents[1] / "tools" / "measure_beam_pattern.py"
        return subprocess.run([sys.executable, "-B", str(script), str(self.capture), *args],
                              capture_output=True, text=True, encoding="utf-8", check=False)

    def test_sector_capture_provenance_and_cli_exports(self):
        angles = np.arange(-18, 19, 0.3)
        self.write_capture(angles)
        result = measure_beam_pattern_from_capture(self.capture, bin_range=(1, 2),
                                                   expected_peak_yaw_deg=0, psf_step_deg=0.3)
        self.assertAlmostEqual(result["peak_yaw_deg"], self.center, delta=0.05)
        self.assertAlmostEqual(result["one_way_3db_beamwidth_deg"], 10, delta=0.035)
        self.assertEqual(result["cfg_sha256"], hashlib.sha256(self.config.encode()).hexdigest())
        self.assertEqual(result["bin_range"], [1, 2])
        step = range_profile_bin_size_m(self.config, 4)
        self.assertEqual(result["bin_size_m"], step)
        self.assertAlmostEqual(result["reference_range_m"], 1.5 * step)
        self.assertEqual(result["time_basis"], self.clock)
        self.assertEqual(result["rf_latency_s"], 0.02)
        self.assertIs(result["rf_time_calibrated"], True)
        self.assertAlmostEqual(result["measured_rpm_estimate"], 1.0)
        self.assertEqual(result["complete_turns_found"], 0)
        self.assertEqual(result["sample_count"], len(angles))
        self.assertAlmostEqual(result["median_angular_step_deg"], 0.3)
        self.assertAlmostEqual(result["angular_span_deg"], angles[-1] - angles[0])
        psf_out, report_out = self.root / "psf.json", self.root / "report.json"
        process = self.run_cli("--bin-range", "1", "2", "--expected-peak-yaw-deg", "0",
                               "--psf-step-deg", "0.3", "--report-out", str(report_out),
                               "--psf-out", str(psf_out))
        self.assertEqual(process.returncode, 0, process.stderr)
        self.assertEqual(json.loads(process.stdout), result)
        self.assertEqual(json.loads(report_out.read_text(encoding="utf-8")), result)
        self.assertEqual(json.loads(psf_out.read_text(encoding="utf-8")), result["psf"])
        single_bin = self.run_cli("--bin", "1")
        self.assertEqual(single_bin.returncode, 0, single_bin.stderr)
        self.assertEqual(json.loads(single_bin.stdout)["bin_range"], [1, 1])

    def test_complete_turn_selection_works_for_both_directions_and_no_cfg(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.write_capture(34.2 + direction * (np.arange(1201) * 0.6), cfg=False,
                                   second_turn_center=123.3)
                result = measure_beam_pattern_from_capture(self.capture, bin_range=(1, 1),
                                                           turn_index=1, require_complete_turn=True)
                self.assertEqual(result["complete_turns_found"], 2)
                self.assertEqual(result["sample_count"], 600)
                self.assertAlmostEqual(result["measured_rpm_estimate"], 1.0)
                self.assertAlmostEqual(result["peak_yaw_deg"], 123.3, delta=0.03)
                for field in ("cfg_sha256", "bin_size_m", "reference_range_m"):
                    self.assertIsNone(result[field])

    def test_capture_fail_closed(self):
        for angles, options, kwargs, message in (
            (np.arange(-18, 19, 0.3), {"missing": (1, 3)}, {}, "gap"),
            (np.arange(-18, 19, 0.3), {"tlv_missing": (1, 3)}, {}, "angular gap"),
            (np.arange(-18, 19, 0.3), {}, {"bin_range": (1, 4)}, "bin_range"),
            (np.arange(-18, 19, 0.3), {"attenuation": 0.08}, {}, "dynamic range"),
            (np.arange(-1, 19, 0.3), {}, {}, "-3 dB"),
            (np.arange(-18, 19, 0.3), {}, {"require_complete_turn": True}, "complete turn"),
            (np.arange(-18, 19, 0.3), {}, {"turn_index": 3}, "turn_index"),
        ):
            with self.subTest(message=message):
                self.write_capture(angles, **options)
                with self.assertRaisesRegex(ValueError, message):
                    measure_beam_pattern_from_capture(self.capture, **(dict(bin_range=(1, 1)) | kwargs))
        invalid = self.run_cli("--bin", "4")
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("bin_range", invalid.stderr)
        self.assertEqual(invalid.stdout, "")
        self.assertNotEqual(self.run_cli("--bin", "1", "--bin-range", "1", "2").returncode, 0)

    def test_exported_capture_psf_improves_richardson_lucy_resolution(self):
        self.write_capture(np.arange(-24, 25, 0.3))
        path = self.root / "psf.json"
        process = self.run_cli("--bin", "1", "--psf-step-deg", "0.3", "--psf-out", str(path))
        self.assertEqual(process.returncode, 0, process.stderr)
        kernel = load_psf_kernel_from_json(path.read_text(encoding="utf-8"))
        x = np.arange(400) * 0.3
        pair = (10 ** (gaussian_two_way_db(x - x[186]) / 10)
                + 10 ** (gaussian_two_way_db(x - x[214]) / 10))
        single = 10 ** (gaussian_two_way_db(x - x[200]) / 10)
        observed = 10 * np.log10(np.maximum(np.column_stack([pair, single]), 1e-12))
        restored = richardson_lucy_azimuth_sharpen(observed, kernel, iterations=25,
                                                  wrap_azimuth=False)["sharpened_db"]

        def valley(grid):
            return min(grid[180:195, 0].max(), grid[205:220, 0].max()) - grid[200, 0]

        def width(grid):
            return np.count_nonzero(grid[:, 1] >= grid[:, 1].max() - 3) * 0.3

        self.assertGreater(valley(restored), valley(observed) + 1)
        self.assertLess(width(restored), width(observed) - 1)


if __name__ == "__main__":
    unittest.main()
