import hashlib
import io
import json
import struct
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from radar_runtime import PointCloudRecorder
from tools import preflight_tlv2_pair as comparison


class PairPreflightTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def capture(self, *, seconds, headings, slope=4, zero=0, missing_profile_at=None):
        recorder = PointCloudRecorder(self.root, clock=lambda: seconds)
        cfg = f"profileCfg 0 77 186 7 57.14 0 0 {slope} 1 8 13349 0 0 158\n"
        basis = "host_packet_parse_monotonic"
        capture = Path(recorder.start(
            {"name": "test.cfg", "content": cfg, "sha256": hashlib.sha256(cfg.encode()).hexdigest()},
            registration=dict(direction=1, zero_deg=zero, mounting_yaw_deg=0, mounting_roll_deg=90,
                              time_basis=basis, rf_time_calibrated=False, motor_direction="ccw"),
        ))
        packet_header = struct.Struct("<8sIIIIIIII")
        for index, heading in enumerate(headings):
            frame, stamp = 100 + index, 5 + index / 100
            payload = (b"" if index == missing_profile_at else
                       struct.pack("<II4H", 2, 8, 1, 2, 3, 4))
            raw = packet_header.pack(b"\x02\x01\x04\x03\x06\x05\x08\x07", 1,
                                     packet_header.size + len(payload), 0, frame, 0, 0, bool(payload), 0)
            recorder.record_frame(dict(frame_num=frame, host_time_s=seconds + stamp, host_monotonic_s=stamp,
                                       points=[], tlv_types=[2] if payload else []), raw + payload)
            recorder.record_registration_event(dict(frame_num=frame, host_monotonic_s=stamp, yaw_deg=heading,
                                                   status="registered", time_basis=basis, registration_direction=1,
                                                   registration_zero_deg=zero, registration_mounting_yaw_deg=0,
                                                   registration_mounting_roll_deg=90, rf_time_calibrated=False))
        recorder.stop()
        return capture

    def preflight(self, target, empty, **options):
        parameters = dict(target_index=3, empty_index=3, sector=(358, 4), bins=(1, 3), max_gap_deg=2.2)
        return comparison.preflight_pair(target, empty, **(parameters | options))

    def test_distinct_captures_cover_same_cross_zero_sector(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4])
        empty = self.capture(seconds=1700000002, headings=[358.2, 0.2, 2.2, 4.2])
        report = self.preflight(target, empty)
        self.assertTrue(report["ready_for_comparison"], report)
        self.assertFalse(report["target_truth_verified"])
        self.assertEqual(report["captures"]["target"]["max_gap_deg"], 2)
        self.assertEqual(report["captures"]["empty"]["sector_spokes"], 3)

    def test_internal_gap_fails_despite_matching_outer_angles(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4])
        empty = self.capture(seconds=1700000002, headings=[358, 358.2, 358.4, 4])
        report = self.preflight(target, empty)
        self.assertFalse(report["ready_for_comparison"])
        self.assertIn("empty:sector_gap_exceeds_limit", report["issues"])

    def test_rejects_different_cfg_and_registration_zero(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4])
        empty = self.capture(seconds=1700000002, headings=[358, 0, 2, 4], slope=5, zero=5)
        report = self.preflight(target, empty)
        self.assertFalse(report["ready_for_comparison"])
        self.assertIn("cfg_mismatch", report["issues"])
        self.assertIn("angle_context_mismatch", report["issues"])

    def test_selected_missing_tlv2_does_not_use_an_old_scan(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4], missing_profile_at=3)
        empty = self.capture(seconds=1700000002, headings=[358, 0, 2, 4])
        report = self.preflight(target, empty)
        self.assertFalse(report["ready_for_comparison"])
        self.assertIn("target:selected_tlv2_not_registered", report["issues"])

    def test_rejects_unverifiable_cfg_snapshot(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4])
        empty = self.capture(seconds=1700000002, headings=[358, 0, 2, 4])
        meta = empty / "metadata.json"
        data = json.loads(meta.read_text(encoding="utf-8"))
        data["active_config"]["content"] += "% overwritten"
        meta.write_text(json.dumps(data), encoding="utf-8")
        report = self.preflight(target, empty)
        self.assertFalse(report["ready_for_comparison"])
        self.assertIn("empty:cfg_unverified", report["issues"])

    def test_cli_report_refuses_unavailable_range_grid_without_creating_files(self):
        target = self.capture(seconds=1700000000, headings=[358, 0, 2, 4])
        empty = self.capture(seconds=1700000002, headings=[358, 0, 2, 4])
        before = {f: f.read_bytes() for f in self.root.rglob("*") if f.is_file()}
        with redirect_stdout(io.StringIO()) as stream:
            code = comparison.main([str(target), str(empty), "--target-index", "3", "--empty-index", "3",
                                    "--sector", "358", "4", "--bins", "1", "4", "--max-gap-deg", "2.2"])
        self.assertEqual(code, 1)
        report = json.loads(stream.getvalue())
        self.assertIn("target:range_grid_unavailable", report["issues"])
        self.assertIn("empty:range_grid_unavailable", report["issues"])
        self.assertEqual({f: f.read_bytes() for f in self.root.rglob("*") if f.is_file()}, before)


if __name__ == "__main__":
    unittest.main()
