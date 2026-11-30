import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest


def readings(yaws, omega):
    return [{"yaw_deg": yaw, "omega_deg_s": omega} for yaw in yaws]


class ScanLatencyCalibrationTests(unittest.TestCase):
    def test_fit_uses_signed_angle_and_unequal_speeds_across_north(self):
        from tools.calibrate_scan_latency import estimate_bidirectional_latency

        result = estimate_bidirectional_latency(
            readings([0.8, 1.2], 150), readings([355.3, 355.7], -125),
            target_true_yaw_deg=355.0,
        )
        self.assertAlmostEqual(result["rf_latency_s"], 0.02)
        self.assertAlmostEqual(result["true_target_yaw_deg"], 358.0)
        self.assertAlmostEqual(result["recommended_zero_offset_deg"], 3.0)
        self.assertEqual((result["cw_sample_count"], result["ccw_sample_count"]), (2, 2))
        self.assertAlmostEqual(result["dispersion"]["cw_deg"], 0.2)
        self.assertAlmostEqual(result["dispersion"]["ccw_deg"], 0.2)

    def test_motor_labels_can_have_either_sign_in_encoder_coordinates(self):
        from tools.calibrate_scan_latency import estimate_bidirectional_latency

        result = estimate_bidirectional_latency(readings([21, 21], -100),
                                                readings([26, 26], 150))
        self.assertAlmostEqual(result["rf_latency_s"], 0.02)
        self.assertAlmostEqual(result["true_target_yaw_deg"], 23.0)
        self.assertIsNone(result["recommended_zero_offset_deg"])

    def test_fit_requires_two_valid_samples_in_each_direction(self):
        from tools.calibrate_scan_latency import estimate_bidirectional_latency

        rejected = dict(yaw_deg=40, omega_deg_s=-180, status="angular_span")
        with self.assertRaisesRegex(ValueError, "at least two"):
            estimate_bidirectional_latency(readings([1, 2], 180),
                                           readings([358], -180) + [rejected])

    def test_fit_rejects_same_direction_mixed_motion_and_ambiguous_angles(self):
        from tools.calibrate_scan_latency import estimate_bidirectional_latency

        for left, right, error in (
            (readings([10, 10], 180), readings([8, 8], 180), "opposite"),
            (readings([10, 10], 180), readings([8], 180) + readings([8], -180), "direction"),
            (readings([0, 180], 180), readings([8, 8], -180), "ambiguous"),
            (readings([0, 0], 180), readings([180, 180], -180), "ambiguous"),
        ):
            with self.subTest(error=error), self.assertRaisesRegex(ValueError, error):
                estimate_bidirectional_latency(left, right)


class CaptureLatencyCalibrationTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.cw, self.ccw = self.root / "cw", self.root / "ccw"
        self.config = "frameCfg 0 0 16 0 100 10 1 0\nsensorStart\n"
        self.write_capture(self.cw, direction=1, target_peak=2)
        self.write_capture(self.ccw, direction=-1, target_peak=358)

    def write_capture(self, path, *, direction, target_peak, cfg=None,
                      missing_peak_turn=None, corrupt_bin_length=False):
        path.mkdir(exist_ok=True)
        cfg = self.config if cfg is None else cfg
        metadata = {
            "active_config": {"content": cfg, "sha256": hashlib.sha256(cfg.encode()).hexdigest()},
            "registration": {"direction": direction, "zero_deg": 12, "mounting_yaw_deg": 0},
        }
        (path / "metadata.json").write_text(json.dumps(metadata), encoding="utf-8")
        frames, events = [], []
        with (path / "frames.tlv").open("wb") as raw:
            for number in range(3 * 180 + 1):
                yaw = (direction * number * 2) % 360
                turn = number // 180
                values = (600, 100 if yaw == target_peak and turn != missing_peak_turn else 1)
                length = 11 if corrupt_bin_length and number == 1 else 4
                payload = struct.pack("<II2H", 2, length, *values)
                packet = struct.pack("<8sIIIIIIII", b"\x02\x01\x04\x03\x06\x05\x08\x07",
                                     0, 40 + len(payload), 0, number, number * 100, 0, 1, 0) + payload
                ident = {"frame_num": number, "host_monotonic_s": 1 + number * 0.02}
                frames.append(dict(ident, record_index=number, raw_offset=raw.tell(),
                                   raw_length=len(packet), tlv_types=[2]))
                raw.write(packet)
                events.append(dict(ident, status="registered", yaw_deg=yaw,
                                   angular_span_deg=2.0, sample_gap_s=0.02,
                                   registration_direction=direction))
        for name, rows in (("frames.jsonl", frames), ("live_registration.jsonl", events)):
            (path / name).write_text("".join(json.dumps(row) + "\n" for row in rows),
                                     encoding="utf-8")

    def test_capture_fit_uses_registered_tlv2_turn_peaks_and_checks_cfg(self):
        from tools.calibrate_scan_latency import calibrate_from_captures

        result = calibrate_from_captures(self.cw, self.ccw, bin_range=(1, 1),
                                         target_true_yaw_deg=355)
        self.assertAlmostEqual(result["rf_latency_s"], 0.02)
        self.assertAlmostEqual(result["true_target_yaw_deg"], 0.0)
        self.assertAlmostEqual(result["recommended_zero_offset_deg"], 5)
        self.assertAlmostEqual(result["recommended_registration_zero_deg"], 17)
        self.assertEqual((result["cw_sample_count"], result["ccw_sample_count"]), (3, 3))
        self.assertTrue(result["cfg_hash_check"]["matched"])
        self.assertEqual(result["cfg_hash_check"]["sha256"],
                         hashlib.sha256(self.config.encode()).hexdigest())
        self.assertEqual(len(result["dispersion"]["cw_turns"]), 3)
        self.assertAlmostEqual(result["dispersion"]["ccw_turns"][0]["residual_deg"], 0)

    def test_capture_fit_rejects_mismatched_and_forged_cfg_hashes(self):
        from tools.calibrate_scan_latency import calibrate_from_captures

        self.write_capture(self.ccw, direction=-1, target_peak=358, cfg=self.config + "% different")
        with self.assertRaisesRegex(ValueError, "CFG SHA-256 mismatch between"):
            calibrate_from_captures(self.cw, self.ccw)
        path = self.ccw / "metadata.json"
        metadata = json.loads(path.read_text(encoding="utf-8"))
        metadata["active_config"]["sha256"] = hashlib.sha256(self.config.encode()).hexdigest()
        path.write_text(json.dumps(metadata), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "snapshot"):
            calibrate_from_captures(self.cw, self.ccw)

    def test_capture_fit_rejects_bad_bin_ranges_missing_echoes_and_truncated_tlv(self):
        from tools.calibrate_scan_latency import calibrate_from_captures

        with self.assertRaisesRegex(ValueError, "bin_range"):
            calibrate_from_captures(self.cw, self.ccw, bin_range=(2, 1))
        with self.assertRaisesRegex(ValueError, "at least two"):
            calibrate_from_captures(self.cw, self.ccw, bin_range=(0, 0))
        self.write_capture(self.cw, direction=1, target_peak=2, corrupt_bin_length=True)
        with self.assertRaisesRegex(ValueError, "truncated TLV payload"):
            calibrate_from_captures(self.cw, self.ccw, bin_range=(1, 1))

    def test_capture_fit_rejects_same_direction_and_precompensated_events(self):
        from tools.calibrate_scan_latency import calibrate_from_captures

        self.write_capture(self.ccw, direction=1, target_peak=358)
        with self.assertRaisesRegex(ValueError, "opposite measured encoder"):
            calibrate_from_captures(self.cw, self.ccw, bin_range=(1, 1))
        self.write_capture(self.ccw, direction=-1, target_peak=358)
        path = self.ccw / "live_registration.jsonl"
        rows = path.read_text(encoding="utf-8").splitlines()
        rows[1] = json.dumps(dict(json.loads(rows[1]), rf_latency_s=0.02))
        path.write_text("\n".join(rows) + "\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "uncompensated host-packet-parse"):
            calibrate_from_captures(self.cw, self.ccw, bin_range=(1, 1))

    def test_cli_returns_json_on_success_and_nonzero_on_insufficient_signal(self):
        script = Path(__file__).resolve().parents[1] / "tools" / "calibrate_scan_latency.py"
        command = [sys.executable, "-B", str(script), str(self.cw), str(self.ccw)]
        success = subprocess.run(command + ["--bin-range", "1", "1"], capture_output=True)
        self.assertEqual(success.returncode, 0, success.stderr)
        self.assertAlmostEqual(json.loads(success.stdout)["rf_latency_s"], 0.02)
        failure = subprocess.run(command + ["--bin-range", "0", "0"], capture_output=True)
        self.assertNotEqual(failure.returncode, 0)
        self.assertIn(b"at least two", failure.stderr)
        self.assertEqual(failure.stdout, b"")
