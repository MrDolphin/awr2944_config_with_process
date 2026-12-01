import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from radar_runtime import ConfigPathError, PointCloudRecorder, config_snapshot, resolve_config_path


class ConfigPathTests(unittest.TestCase):
    def test_resolves_only_simple_cfg_name_under_root(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "Config"
            path = resolve_config_path(root, "docking.cfg")
            self.assertEqual(path, root.resolve() / "docking.cfg")

    def test_rejects_path_traversal_and_non_cfg_name(self):
        with tempfile.TemporaryDirectory() as directory:
            for filename in ("../outside.cfg", "nested/profile.cfg", "profile.txt", "profile.CFG", ""):
                with self.assertRaises(ConfigPathError):
                    resolve_config_path(directory, filename)

    def test_config_snapshot_hashes_actual_content(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.cfg"
            path.write_text("sensorStop\n", encoding="utf-8")
            snapshot = config_snapshot(path)
            self.assertEqual(snapshot["name"], "profile.cfg")
            self.assertEqual(len(snapshot["sha256"]), 64)
            self.assertEqual(snapshot["content"], "sensorStop\n")


class RecorderTests(unittest.TestCase):
    def test_quick_check_persists_windowed_peaks_and_frame_coverage(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory)
            capture = Path(recorder.start({"sha256": "cfg"}, quick_check={
                "truth_m": 2.1, "search_half_width_m": 0.7,
            }))
            self.assertEqual(recorder.status()["capture_id"], capture.name)
            frames = [
                {"range_profile": [900, 1, 8, 1, 29, 2, 500], "range_profile_bin_size_m": 0.5},
                {"range_profile": [900, 1, 2, 8, 1, 29, 500], "range_profile_bin_size_m": 0.5},
                {"range_profile": [0, 1, 2, 3, 4, 5, 6], "range_profile_bin_size_m": 0.5},
                {"range_profile": [0, 1, 2, 3, 4, 5, 6]},
                {},
                {"range_profile": [0, 1, 8, 2, 29, 2, 1], "range_profile_bin_size_m": 0.5,
                 "range_profile_config_sha256": "different"},
            ]
            for number, frame in enumerate(frames, 10):
                recorder.record_frame({
                    "frame_num": number, "range_profile_config_sha256": "cfg", **frame,
                })
            status = recorder.stop()
            summary = status["quick_check"]
            self.assertEqual(status["capture_id"], capture.name)
            self.assertEqual(recorder.status()["capture_id"], "")
            self.assertEqual(status["frames"], 6)
            self.assertEqual(summary["profile_frames"], 5)
            self.assertEqual(summary["scaled_frames"], 3)
            self.assertEqual(summary["config_mismatch_frames"], 1)
            self.assertEqual(summary["peak_frames"], 2)
            self.assertEqual(summary["bin_size_m"], 0.5)
            self.assertEqual(summary["bin_count"], 7)
            self.assertEqual(summary["last_peak_frame_num"], 11)
            self.assertEqual(summary["last_peak_bin"], 3)
            self.assertEqual(summary["last_peak_value"], 8)
            self.assertEqual(summary["max_peak_value"], 29)
            self.assertEqual(summary["last_peak_m"], 1.5)
            self.assertAlmostEqual(summary["mean_peak_m"], 1.75)
            self.assertAlmostEqual(summary["mean_error_m"], -0.35)
            self.assertEqual(summary["min_peak_m"], 1.5)
            self.assertEqual(summary["max_peak_m"], 2.0)
            metadata = json.loads((capture / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["quick_check"], summary)

            capture_no_truth = Path(recorder.start())
            recorder.record_frame({
                "frame_num": 99, "range_profile": [900, 2, 9, 9, 2],
                "range_profile_bin_size_m": 0.25,
            })
            stopped_no_truth = recorder.stop()
            summary = stopped_no_truth["quick_check"]
            self.assertEqual(stopped_no_truth["capture_id"], capture_no_truth.name)
            self.assertEqual(summary["last_peak_m"], 0.5)
            self.assertEqual(summary["last_peak_bin"], 2)
            self.assertEqual(summary["last_peak_value"], 9)
            self.assertEqual(summary["bin_count"], 5)
            self.assertIsNone(summary["mean_error_m"])

    def test_quick_check_rejects_invalid_truth_without_creating_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory)
            for invalid in ([], {"truth_m": "2", "search_half_width_m": 0.5},
                            {"truth_m": 1, "search_half_width_m": 0},
                            {"truth_m": float("nan"), "search_half_width_m": 0.5}):
                with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                    recorder.start(quick_check=invalid)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_final_sync_error_is_reported_in_stop_and_capture_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory)
            capture = Path(recorder.start())
            with patch.object(recorder, "_flush", side_effect=OSError("sync failed")):
                status = recorder.stop()
            self.assertIn("sync failed", status["writer_error"])
            self.assertFalse(recorder.status()["enabled"])
            metadata = json.loads((capture / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["recording_status"], "failed")
            self.assertEqual(metadata["writer_error"], status["writer_error"])

    def test_completed_turn_diagnostics_are_saved_separately_from_frame_events(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory)
            capture_dir = Path(recorder.start())
            turn = {"first_frame_num": 1, "last_frame_num": 60,
                    "max_gap_start_frame_num": 9, "max_gap_end_frame_num": 12,
                    "max_gap_evidence": {"raw_missing_frame_numbers": [10]}}
            try:
                method = getattr(recorder, "record_turn_diagnostics", None)
                self.assertTrue(callable(method))
                self.assertTrue(method(turn))
                self.assertTrue(method(dict(turn, first_frame_num=61, last_frame_num=120)))
            finally:
                status = recorder.stop()
            metadata = json.loads((capture_dir / "metadata.json").read_text(encoding="utf-8"))
            path = capture_dir / metadata["files"]["turn_diagnostics"]
            rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(rows, [turn, dict(turn, first_frame_num=61, last_frame_num=120)])
            self.assertEqual(status["turn_diagnostics"], 2)
            self.assertEqual(metadata["dropped_turn_diagnostics"], 0)
            self.assertEqual(status["registration_events"], 0)

    def test_capture_metadata_records_requested_registration_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory, clock=lambda: 1_700_000_000.0)
            capture_dir = Path(recorder.start(registration={
                "enabled": True, "direction": 1, "zero_deg": 0.0,
                "mounting_yaw_deg": 0.0, "mounting_roll_deg": 90.0,
                "source": "recording_request", "motor_active": False,
            }))
            recorder.stop()
            metadata = json.loads((capture_dir / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["registration"]["mounting_roll_deg"], 90.0)
            self.assertFalse(metadata["registration"]["motor_active"])

    def test_records_motor_samples_and_registration_events_in_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory, clock=lambda: 1_700_000_000.0)
            capture_dir = Path(recorder.start())
            try:
                self.assertTrue(recorder.record_motor_sample({
                    "query_started_monotonic_s": 10.0,
                    "query_completed_monotonic_s": 10.012,
                    "angle_deg": 359.0,
                    "speed_rpm": 30.0,
                    "enabled": True,
                }))
                self.assertTrue(recorder.record_registration_event({
                    "frame_num": 17,
                    "host_monotonic_s": 10.025,
                    "status": "registered",
                    "yaw_deg": 12.5,
                    "rf_time_calibrated": False,
                    "pose_compensated": False,
                }))
            finally:
                status = recorder.stop()
            samples = [json.loads(line) for line in
                       (capture_dir / "motor_samples.jsonl").read_text(encoding="utf-8").splitlines()]
            events = [json.loads(line) for line in
                      (capture_dir / "live_registration.jsonl").read_text(encoding="utf-8").splitlines()]
            metadata = json.loads((capture_dir / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(samples[0]["angle_deg"], 359.0)
            self.assertEqual(samples[0]["time_basis"], "host_monotonic_query_bracket")
            self.assertEqual(events[0]["frame_num"], 17)
            self.assertEqual(events[0]["status"], "registered")
            self.assertEqual(status["motor_samples"], 1)
            self.assertEqual(status["registration_events"], 1)
            self.assertEqual(metadata["schema_version"], 4)
            self.assertEqual(metadata["files"]["motor_samples"], "motor_samples.jsonl")
            self.assertEqual(metadata["files"]["live_registration"], "live_registration.jsonl")

    def test_rejects_invalid_motor_and_registration_times(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory)
            capture_dir = Path(recorder.start())
            try:
                with self.assertRaises(ValueError):
                    recorder.record_motor_sample({
                        "query_started_monotonic_s": 2.0,
                        "query_completed_monotonic_s": 1.0,
                        "angle_deg": 20.0,
                    })
                with self.assertRaises(ValueError):
                    recorder.record_registration_event({
                        "frame_num": 1, "host_monotonic_s": float("nan"), "status": "registered"
                    })
            finally:
                recorder.stop()
            self.assertEqual((capture_dir / "motor_samples.jsonl").read_text(encoding="utf-8"), "")
            self.assertEqual((capture_dir / "live_registration.jsonl").read_text(encoding="utf-8"), "")

    def test_records_empty_and_populated_frames_with_raw_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = PointCloudRecorder(directory, clock=lambda: 1_700_000_000.0, monotonic=lambda: 99.0)
            capture_dir = Path(recorder.start({"name": "dock.cfg", "sha256": "abc"}))
            self.assertTrue(recorder.record_frame({"frame_num": 7, "points": []}, b"raw-empty"))
            self.assertTrue(recorder.record_frame({
                "frame_num": 8,
                "host_time_s": 12.5,
                "points": [{"x": 1.0, "y": 2.0, "z": 0.0, "v": -0.2, "snr": 12.0, "noise": 8.0}],
            }, b"raw-point"))
            self.assertFalse(recorder.record_frame({"frame_num": 8, "points": []}))
            status = recorder.stop()

            self.assertEqual(status["frames"], 2)
            self.assertEqual(status["points"], 1)
            self.assertEqual((capture_dir / "frames.tlv").read_bytes(), b"raw-emptyraw-point")
            records = [json.loads(line) for line in (capture_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual([record["point_count"] for record in records], [0, 1])
            self.assertEqual([record["raw_length"] for record in records], [9, 9])
            metadata = json.loads((capture_dir / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["active_config"]["name"], "dock.cfg")
            self.assertEqual(metadata["recording_policy"]["sync_every_frames"], 100)
            self.assertEqual(metadata["recording_status"], "completed")
            self.assertEqual(metadata["frames"], 2)

    def test_default_recording_does_not_fsync_every_frame_but_syncs_on_stop(self):
        with tempfile.TemporaryDirectory() as directory, patch("radar_runtime.os.fsync") as sync:
            recorder = PointCloudRecorder(directory)
            recorder.start()
            try:
                for frame_num in range(2):
                    self.assertTrue(recorder.record_frame({"frame_num": frame_num, "points": []}, b"raw"))
                deadline = time.monotonic() + 1
                while recorder.status()["frames"] < 2 and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(recorder.status()["frames"], 2)
                self.assertEqual(sync.call_count, 0)
            finally:
                recorder.stop()
            self.assertGreater(sync.call_count, 0)

    def test_periodic_fsync_does_not_block_frame_enqueue(self):
        sync_started = threading.Event()
        release_sync = threading.Event()
        enqueue_finished = threading.Event()
        accepted = []

        def delayed_fsync(_fd):
            sync_started.set()
            release_sync.wait(2)

        with tempfile.TemporaryDirectory() as directory, patch("radar_runtime.os.fsync", side_effect=delayed_fsync):
            recorder = PointCloudRecorder(directory, sync_every_frames=1)
            capture_dir = Path(recorder.start())
            producer = None
            try:
                self.assertTrue(recorder.record_frame({"frame_num": 1, "points": []}, b"first"))
                self.assertTrue(sync_started.wait(1), "writer never reached periodic fsync")

                def enqueue_next():
                    accepted.append(recorder.record_frame({"frame_num": 2, "points": []}, b"second"))
                    enqueue_finished.set()

                producer = threading.Thread(target=enqueue_next, daemon=True)
                producer.start()
                enqueued_during_sync = enqueue_finished.wait(0.5)
            finally:
                release_sync.set()
                if producer is not None:
                    producer.join(2)
                status = recorder.stop()

            self.assertTrue(enqueued_during_sync, "periodic fsync blocked the serial producer")
            self.assertEqual(accepted, [True])
            self.assertEqual(status["frames"], 2)
            self.assertEqual((capture_dir / "frames.tlv").read_bytes(), b"firstsecond")

    def test_writer_error_stops_accepting_frames_without_blocking_stop(self):
        class BrokenRecorder(PointCloudRecorder):
            def _write_frame(self, frame, raw_packet):
                raise OSError("disk unavailable")

        with tempfile.TemporaryDirectory() as directory:
            recorder = BrokenRecorder(directory)
            recorder.start()
            self.assertTrue(recorder.record_frame({"frame_num": 1, "points": []}))
            deadline = time.monotonic() + 1
            while recorder.status()["writer_error"] is None and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(recorder.status()["writer_error"], "OSError: disk unavailable")
            self.assertFalse(recorder.record_frame({"frame_num": 2, "points": []}))
            self.assertEqual(recorder.stop()["frames"], 0)


if __name__ == "__main__":
    unittest.main()
