import base64
import hashlib
import json
import struct
import tempfile
import unittest
from pathlib import Path

from radar_replay import CaptureAccessError, CaptureCatalog
from radar_runtime import PointCloudRecorder


class CaptureCatalogTests(unittest.TestCase):
    def setUp(self):
        self._temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self._temporary_directory.name)
        recorder = PointCloudRecorder(self.root, clock=lambda: 1_700_000_000.0)
        self.capture_id = Path(recorder.start({"name": "dock.cfg"})).name
        recorder.record_frame({"frame_num": 1, "host_time_s": 10.0, "points": []}, b"empty")
        recorder.record_frame({
            "frame_num": 2, "host_time_s": 10.1,
            "points": [{"x": 1.0, "y": 2.0, "z": 0.5, "v": -0.3, "snr": 9.0, "noise": 4.0}],
        }, b"point")
        recorder.record_frame({
            "frame_num": 1, "host_time_s": 10.3,
            "points": [{"x": 3.0, "y": 4.0, "z": 0.5, "v": 0.1}],
        }, b"reset")
        recorder.stop()
        self.catalog = CaptureCatalog(self.root)

    def tearDown(self):
        self._temporary_directory.cleanup()

    def test_lists_capture_with_metadata_and_frame_count(self):
        captures = self.catalog.list_captures()
        self.assertEqual(captures[0]["id"], self.capture_id)
        self.assertEqual(captures[0]["frames"], 3)
        self.assertEqual(captures[0]["active_config"]["name"], "dock.cfg")
        self.assertNotIn("content", captures[0]["active_config"])
        self.assertEqual(captures[0]["recording_status"], "completed")

    def test_reads_empty_and_populated_frames_for_display(self):
        empty = self.catalog.get_frame(self.capture_id, 0)
        populated = self.catalog.get_frame(self.capture_id, 1)
        reset_frame = self.catalog.get_frame(self.capture_id, 2)
        self.assertEqual(empty["points"], [])
        self.assertEqual(populated["point_count"], 1)
        self.assertEqual(populated["points"][0]["x"], 1.0)
        self.assertEqual(populated["raw_length"], 5)
        self.assertEqual(reset_frame["frame_num"], 1)
        self.assertEqual(reset_frame["points"][0]["x"], 3.0)

    def test_rejects_path_traversal_and_missing_frame(self):
        with self.assertRaises(CaptureAccessError):
            self.catalog.get_frame("../outside", 1)
        with self.assertRaises(CaptureAccessError):
            self.catalog.get_frame(self.capture_id, 99)

    def test_frame_summary_pagination_has_safe_limit(self):
        summaries = list(self.catalog.iter_frame_summaries(self.capture_id, offset=1, limit=999))
        self.assertEqual([frame["record_index"] for frame in summaries], [1, 2])
        with self.assertRaises(CaptureAccessError):
            list(self.catalog.iter_frame_summaries(self.capture_id, limit="many"))

    def test_builds_analysis_for_quality_review(self):
        analysis = self.catalog.get_analysis(self.capture_id)

        self.assertEqual(analysis["capture_id"], self.capture_id)
        self.assertEqual(analysis["summary"]["frame_count"], 3)
        self.assertEqual(analysis["summary"]["point_count"], 2)
        self.assertEqual(analysis["summary"]["empty_frame_count"], 1)
        self.assertAlmostEqual(analysis["summary"]["duration_s"], 0.3)
        self.assertAlmostEqual(analysis["summary"]["frame_interval_ms"]["median"], 150.0)
        self.assertAlmostEqual(analysis["summary"]["snr_db"]["mean"], 9.0)
        self.assertAlmostEqual(analysis["summary"]["noise_db"]["mean"], 4.0)
        self.assertEqual(analysis["trend"][1]["point_count"], 1)
        self.assertAlmostEqual(analysis["trend"][1]["range_mean_m"], 2.291287847, places=6)
        self.assertFalse(analysis["summary"]["active_config"]["cfg_sha256_verified"])
        self.assertEqual(analysis["summary"]["tlv2_profile"]["malformed_packets"], 3)
        self.assertEqual(analysis["summary"]["dropped_queues"]["frames"], 0)
        self.assertEqual(analysis["summary"]["frame_continuity"]["frame_resets"], 1)
        self.assertTrue(analysis["summary"]["point_range_buckets"])
        self.assertFalse(analysis["summary"]["registration"]["enabled"])


class HistoricalIntensityTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.capture = self.root / "capture_replay"
        self.capture.mkdir()
        self.catalog = CaptureCatalog(self.root)
        self.profile = struct.pack("<4H", 7, 25, 65535, 2)
        cfg = "profileCfg 0 77 186 7 57.14 0 0 4 1 8 13349 0 0 158\n"
        self.metadata = {"active_config": {
            "content": cfg, "sha256": hashlib.sha256(cfg.encode()).hexdigest(),
        }}
        self.write_metadata()
        packet_header = struct.Struct("<8sIIIIIIII")
        raw, records, events = bytearray(), [], []
        for i in range(7):
            frame = 100 + i
            stamp = 5 + i / 100
            payload = struct.pack("<II", 2, len(self.profile)) + self.profile if i != 5 else b""
            kinds = [2] if payload else []
            if i == 2:  # A later corrupt TLV must invalidate even a readable TLV2.
                payload += struct.pack("<II", 6, 100)
                kinds.append(6)
            records.append(dict(record_index=i, frame_num=frame, host_monotonic_s=stamp,
                                raw_offset=len(raw), raw_length=packet_header.size + len(payload), tlv_types=kinds))
            raw += packet_header.pack(b"\x02\x01\x04\x03\x06\x05\x08\x07", 1,
                                      packet_header.size + len(payload), 0, frame, 0, 0, len(kinds), 0)
            raw += payload
            events.append(dict(frame_num=frame, host_monotonic_s=stamp if i != 1 else stamp + 0.001,
                               yaw_deg=358 + i * 2, status="unbracketed" if i == 3 else "registered",
                               time_basis="host_packet_parse_monotonic"))
        events.append(dict(events[4]))  # Ambiguous evidence must not create a spoke.
        (self.capture / "frames.tlv").write_bytes(raw)
        (self.capture / "frames.jsonl").write_text("".join(json.dumps(x) + "\n" for x in records))
        (self.capture / "live_registration.jsonl").write_text("".join(json.dumps(x) + "\n" for x in events))

    def write_metadata(self):
        (self.capture / "metadata.json").write_text(json.dumps(self.metadata), encoding="utf-8")

    def history(self, index):
        return self.catalog.get_frame(self.capture.name, index, include_intensity=True)["historical_intensity"]

    def test_historical_seek_is_deterministic_and_only_paints_valid_unique_spokes(self):
        direct = self.history(6)
        for i in range(6):
            self.history(i)
        self.assertEqual(self.history(6), direct)
        self.assertEqual([s["frame_num"] for s in direct["spokes"]], [100, 106])
        self.assertEqual([s["yaw_deg"] for s in direct["spokes"]], [358, 10])
        self.assertEqual(base64.b64decode(direct["spokes"][0]["profile_u16le"]), self.profile)
        self.assertEqual(direct["max_internal_gap_deg"], 12)
        self.assertGreater(direct["bin_size_m"], 0)
        self.assertNotIn("historical_intensity", self.catalog.get_frame(self.capture.name, 6))

    def test_historical_selected_profile_is_independent_of_angle_or_packet_failures(self):
        self.assertEqual(self.history(1)["selected_status"], "angle_unavailable")
        self.assertTrue(self.history(1)["selected_profile_u16le"])
        self.assertEqual(self.history(2)["selected_status"], "malformed_packet")
        self.assertIsNone(self.history(2)["selected_profile_u16le"])
        self.assertEqual(self.history(3)["selected_status"], "registration_rejected")
        self.assertEqual(self.history(3)["selected_registration_status"], "unbracketed")
        self.assertEqual(self.history(5)["selected_status"], "tlv2_missing")
        (self.capture / "live_registration.jsonl").unlink()
        self.metadata["active_config"]["sha256"] = "wrong"
        self.write_metadata()
        profile_only = self.history(6)
        self.assertEqual(profile_only["spokes"], [])
        self.assertIsNone(profile_only["bin_size_m"])
        self.assertTrue(profile_only["selected_profile_u16le"])

    def test_gap_evidence_uses_archived_frame_indices_and_keeps_causes_separate(self):
        path = self.capture / "frames.jsonl"
        lines = path.read_text().splitlines(keepends=True)
        path.write_text("".join(line for i, line in enumerate(lines) if i != 4))
        gap, = self.history(6).get("internal_gaps", [])
        self.assertEqual((gap["start_deg"], gap["end_deg"], gap["direction"]), (358, 10, 1))
        self.assertEqual((gap["start_frame_num"], gap["end_frame_num"]), (100, 106))
        self.assertEqual((gap["start_record_index"], gap["end_record_index"]), (0, 6))
        evidence = gap["evidence"]
        self.assertEqual(evidence["raw_missing_frame_numbers"], [104])
        self.assertEqual(evidence["raw_missing_count"], 1)
        self.assertEqual(evidence["records"], [
            {"record_index": 1, "frame_num": 101, "status": "angle_unavailable"},
            {"record_index": 2, "frame_num": 102, "status": "malformed_packet"},
            {"record_index": 3, "frame_num": 103, "status": "registration_rejected", "reason": "unbracketed"},
            {"record_index": 5, "frame_num": 105, "status": "tlv2_missing"},
        ])

    def write_registered_profiles(self, count, yaw_at, *, first_frame=100, rate_hz=200):
        packet_header = struct.Struct("<8sIIIIIIII")
        tlv = struct.pack("<II", 2, len(self.profile)) + self.profile
        length = packet_header.size + len(tlv)
        raw, records, events = bytearray(), [], []
        for index in range(count):
            number = (first_frame + index) % 2**32
            stamp = 5 + index / rate_hz
            raw += packet_header.pack(b"\x02\x01\x04\x03\x06\x05\x08\x07", 1, length, 0, number, 0, 0, 1, 0)
            raw += tlv
            records.append(dict(record_index=index, frame_num=number, host_monotonic_s=stamp,
                                raw_offset=index * length, raw_length=length, tlv_types=[2]))
            events.append(dict(frame_num=number, host_monotonic_s=stamp, yaw_deg=yaw_at(index),
                               status="registered", time_basis="host_packet_parse_monotonic"))
        (self.capture / "frames.tlv").write_bytes(raw)
        for filename, rows in (("frames.jsonl", records), ("live_registration.jsonl", events)):
            (self.capture / filename).write_text("".join(json.dumps(row) + "\n" for row in rows))

    def fixed_history(self, index):
        return self.catalog.get_frame(self.capture.name, index, include_intensity=True,
                                      intensity_window="fixed_zero")["historical_intensity"]

    def test_rolling_window_keeps_up_to_1024_indexed_profiles(self):
        self.write_registered_profiles(1025, lambda index: index * 0.25)
        for count in (600, 1024, 1025):
            with self.subTest(records=count):
                history = self.history(count - 1)
                start = max(0, count - 1024)
                self.assertEqual([s["record_index"] for s in history["spokes"]], list(range(start, count)))
                self.assertEqual(history["window_limit"], 1024)
                self.assertEqual(history["window"]["start_record_index"], start)
                self.assertEqual(history["window"]["end_record_index"], count - 1)

    def test_fixed_zero_turn_is_complete_only_if_it_fits_in_1024_records(self):
        for count in (1024, 1025):
            with self.subTest(records=count):
                self.write_registered_profiles(count + 2, lambda index: ((index - 1) % count) * 360 / count)
                history = self.fixed_history(600)
                self.assertEqual([s["record_index"] for s in history["spokes"]], list(range(1, 1025)))
                self.assertEqual(history["window"], {"mode": "fixed_zero", "complete": count == 1024,
                                                     "start_record_index": 1, "end_record_index": 1024})

    def test_fixed_zero_turn_is_frozen_between_recorded_crossings(self):
        self.write_registered_profiles(100, lambda index: (350 + 5 * index) % 360,
                                       first_frame=2**32 - 10, rate_hz=50)
        first = self.fixed_history(2)
        self.assertEqual(first["window"], {"mode": "fixed_zero", "complete": True,
                                           "start_record_index": 2, "end_record_index": 73})
        self.assertEqual([s["record_index"] for s in first["spokes"]], list(range(2, 74)))
        self.assertEqual(self.fixed_history(50)["spokes"], first["spokes"])
        self.assertEqual(self.history(50)["spokes"][-1]["record_index"], 50)
        self.assertFalse(self.fixed_history(1)["window"]["complete"])
        self.assertFalse(self.fixed_history(85)["window"]["complete"])
        self.assertEqual(self.fixed_history(85)["spokes"][-1]["record_index"], 99)


class CaptureAnalysisDetailTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.capture = self.root / "capture_analysis_full"
        self.capture.mkdir()
        self.catalog = CaptureCatalog(self.root)
        cfg = (
            "profileCfg 0 77 15 6 52 0 0 50 1 64 25000 0 0 158\n"
            "frameCfg 0 0 32 0 64 20 1 0\n"
        )
        self.cfg_hash = hashlib.sha256(cfg.encode("utf-8")).hexdigest()
        self.metadata = {
            "schema_version": 4,
            "recording_status": "completed",
            "dropped_frames": 1,
            "dropped_motor_samples": 2,
            "dropped_registration_events": 0,
            "dropped_turn_diagnostics": 0,
            "dropped_map_resets": 0,
            "writer_error": None,
            "active_config": {"name": "preset_near_docking_40m.cfg", "sha256": self.cfg_hash, "content": cfg},
            "registration": {"enabled": True, "direction": 1, "zero_deg": 0.0,
                             "mounting_yaw_deg": 0.0, "mounting_roll_deg": 0.0},
        }
        (self.capture / "metadata.json").write_text(json.dumps(self.metadata), encoding="utf-8")

        packet_header = struct.Struct("<8sIIIIIIII")
        raw = bytearray()
        records = []
        frame_specs = [
            (0, 100, True, False),
            (1, 101, True, False),
            (2, 104, True, False),   # 2 missing frames (102, 103)
            (3, 105, False, False),  # missing TLV2
            (4, 106, True, True),    # malformed TLV
            (5, 2, True, False),     # counter reset
        ]
        for rec_idx, fnum, has_tlv2, malformed in frame_specs:
            vals = [3200] * 32
            vals[0] = 6200   # DC leakage must be ignored by peak search
            vals[3] = 5400   # Primary local peak
            vals[15] = 4500  # Secondary local peak
            payload = struct.pack("<II", 2, len(vals) * 2) + struct.pack(f"<{len(vals)}H", *vals) if has_tlv2 else b""
            kinds = [2] if has_tlv2 else []
            if malformed:
                payload += struct.pack("<II", 6, 100)
                kinds.append(6)
            offset = len(raw)
            length = packet_header.size + len(payload)
            raw += packet_header.pack(b"\x02\x01\x04\x03\x06\x05\x08\x07", 1, length, 0, fnum, 0, 0, len(kinds), 0)
            raw += payload
            records.append({
                "record_index": rec_idx,
                "frame_num": fnum,
                "host_time_s": 1000.0 + rec_idx * 0.02,
                "host_monotonic_s": 50.0 + rec_idx * 0.02,
                "point_count": 2 if rec_idx in (0, 2) else 0,
                "side_info_count": 2 if rec_idx in (0, 2) else 0,
                "tlv_types": kinds,
                "raw_offset": offset,
                "raw_length": length,
            })
        (self.capture / "frames.tlv").write_bytes(raw)
        (self.capture / "frames.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in records), encoding="utf-8"
        )
        points_csv = "\n".join([
            "record_index,host_time_s,frame_num,point_index,x_m,y_m,z_m,v_mps,snr_db,noise_db",
            "0,1000.000000,100,0,0.0,4.8,0.0,0.1,16.0,5.0",
            "0,1000.000000,100,1,0.0,24.4,0.0,0.2,11.0,5.0",
            "2,1000.040000,104,0,0.0,4.9,0.0,0.0,18.0,4.5",
            "2,1000.040000,104,1,0.0,24.5,0.0,0.3,12.0,4.5",
        ]) + "\n"
        (self.capture / "points.csv").write_text(points_csv, encoding="utf-8")
        (self.capture / "motor_samples.jsonl").write_text(
            "".join(json.dumps({"angle_deg": a, "query_completed_monotonic_s": 50.0 + i * 0.02}) + "\n"
                    for i, a in enumerate([355.0, 359.0, 2.0, 5.0])),
            encoding="utf-8",
        )
        reg_rows = [
            {"frame_num": 100, "host_monotonic_s": 50.00, "yaw_deg": 355.0, "status": "registered"},
            {"frame_num": 101, "host_monotonic_s": 50.02, "yaw_deg": 359.0, "status": "registered"},
            {"frame_num": 104, "host_monotonic_s": 50.04, "yaw_deg": 5.0, "status": "registered"},
            {"frame_num": 105, "host_monotonic_s": 50.06, "yaw_deg": None, "status": "unbracketed"},
        ]
        (self.capture / "live_registration.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in reg_rows), encoding="utf-8"
        )
        (self.capture / "turn_diagnostics.jsonl").write_text(
            json.dumps({"turn_index": 0, "complete": True}) + "\n", encoding="utf-8"
        )

    def test_get_analysis_summarizes_tlv2_peaks_points_continuity_and_registration(self):
        analysis = self.catalog.get_analysis(self.capture.name)
        summary = analysis["summary"]

        self.assertTrue(summary["active_config"]["cfg_sha256_verified"])
        self.assertEqual(summary["dropped_queues"], {
            "frames": 1, "motor_samples": 2, "registration_events": 0,
            "turn_diagnostics": 0, "map_resets": 0,
        })
        self.assertEqual(summary["frame_continuity"], {
            "raw_missing_frames": 2, "frame_gap_count": 1, "frame_resets": 1,
        })

        tlv2 = summary["tlv2_profile"]
        self.assertTrue(tlv2["raw_available"])
        self.assertEqual(tlv2["valid_frames"], 4)
        self.assertEqual(tlv2["tlv2_missing_frames"], 1)
        self.assertEqual(tlv2["malformed_packets"], 1)
        self.assertEqual(tlv2["bin_count"], 32)
        self.assertGreater(tlv2["bin_size_m"], 0)
        self.assertAlmostEqual(tlv2["max_range_m"], 31 * tlv2["bin_size_m"], places=6)
        self.assertAlmostEqual(tlv2["noise_floor_q9"], 3200.0)
        self.assertEqual(tlv2["peak_bin"]["median"], 3.0)
        self.assertAlmostEqual(tlv2["peak_q9"]["median"], 5400.0)
        self.assertGreater(tlv2["peak_relative_db"]["mean"], 20.0)
        self.assertEqual(tlv2["dominant_peak"]["bin"], 3)
        self.assertEqual(tlv2["dominant_peak"]["frame_count"], 4)
        top_bins = [item["bin"] for item in tlv2["top_local_peaks"]]
        self.assertIn(3, top_bins)
        self.assertIn(15, top_bins)
        self.assertNotIn(0, top_bins)

        buckets = summary["point_range_buckets"]
        self.assertEqual(len(buckets), 2)
        self.assertEqual(sum(b["point_count"] for b in buckets), 4)

        reg = summary["registration"]
        self.assertTrue(reg["enabled"])
        self.assertEqual(reg["motor_sample_count"], 4)
        self.assertEqual(reg["event_count"], 4)
        self.assertEqual(reg["registered_count"], 3)
        self.assertEqual(reg["rejected_count"], 1)
        self.assertAlmostEqual(reg["yaw_span_deg"], 10.0, places=3)
        self.assertEqual(reg["complete_turn_count"], 1)

        self.assertEqual(analysis["trend"][0]["tlv2_peak_bin"], 3)
        self.assertEqual(analysis["trend"][0]["tlv2_peak_q9"], 5400)
        self.assertIsNone(analysis["trend"][3]["tlv2_peak_bin"])

        self.metadata["active_config"]["sha256"] = "0" * 64
        (self.capture / "metadata.json").write_text(json.dumps(self.metadata), encoding="utf-8")
        unverified = self.catalog.get_analysis(self.capture.name)
        self.assertFalse(unverified["summary"]["active_config"]["cfg_sha256_verified"])
        self.assertIsNone(unverified["summary"]["tlv2_profile"]["bin_size_m"])


if __name__ == "__main__":
    unittest.main()
