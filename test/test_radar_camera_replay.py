"""Exercise the real recorder, offline viewer, and projection gate."""

from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image
from radar_camera_recording import RadarCameraSessionWriter
from tools.camera.camera_capture import CameraFrame

try:
    from playwright.sync_api import sync_playwright
except ImportError:
    sync_playwright = None


CHROME = Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe")
MS = 1_000_000


def create_fixture(root, rows=None, *, frame_metadata=None):
    image = BytesIO()
    Image.new("RGB", (64, 48), "#284e62").save(image, format="JPEG")
    writer = RadarCameraSessionWriter(clock=lambda: 1_700_000_000, monotonic_ns=lambda: 0)
    session = writer.start(root, {"sync_thresholds_ms": {"matched": 50, "stale": 100},
                                  "evidence_kind": "synthetic_fixture"})
    if rows is None:
        rows = [(100, 110, 1, "matched", True), (200, 260, 2, "degraded", True),
            (400, 410, 3, "matched", False), (300, 420, 4, "stale", True),
            (500, 510, 5, "matched", True)]
    for number, (radar, camera, camera_id, status, saved) in enumerate(rows, 1):
        message = {"frame_num": number, "host_monotonic_ns": radar * MS,
                   "points": [{"x": 0, "y": 0, "z": 4}],
                   "camera_sync": {"frame_id": camera_id, "capture_monotonic_ns": camera * MS,
                                   "status": status, "time_offset_ms": camera - radar}}
        if frame_metadata:
            message.update(frame_metadata)
        measured = CameraFrame(camera_id, camera * MS, camera * MS, 64, 48, image.getvalue()) if saved else None
        writer.append(message, measured)
    writer.stop()
    return session


def write_calibration(root, *, width=64, invalid=False, mount_mode="co_rotating", forward=False):
    path = root / f"calib_{width}_{invalid}_{mount_mode}.json"
    path.write_text(json.dumps({
        "schema_version": 1, "image_size": [width, 48],
        "camera_matrix": {"fx": float("inf") if invalid else 40.0, "fy": 40.0, "cx": 32.0, "cy": 24.0},
        "distortion": [0.0] * 5, "mount_mode": mount_mode,
        "radar_to_camera": {"rotation_3x3": [[1, 0, 0], [0, 0, -1], [0, 1, 0]] if forward
                            else [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "translation_m": [0, 0, 0]},
        "rms_reprojection_error_px": 0.5,
    }), encoding="utf-8")
    return path


class RadarCameraReplayTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.session = create_fixture(self.root)

    def test_offset_missing_image_and_time_rollback_never_force_a_pair(self):
        from tools.fusion.radar_camera_replay import export_session

        output = self.root / "replay"
        report = export_session(self.session, output, offset_ms=15)
        rows = report["frames"]
        self.assertEqual([row["status"] for row in rows],
                         ["matched", "degraded", "camera_image_missing", "clock_rollback", "clock_rollback"])
        self.assertEqual(rows[0]["raw_offset_ms"], 10)
        self.assertEqual(rows[0]["adjusted_offset_ms"], 25)
        self.assertEqual(rows[1]["adjusted_offset_ms"], 75)
        self.assertEqual(rows[0]["image_id"], 1)
        self.assertTrue(all(row["image_id"] is None and not row["projected"] for row in rows[1:]))
        self.assertEqual(rows[0]["projection_reason"], "not_calibrated")
        self.assertTrue(all(row["projected_tracks"] == [] for row in rows))
        self.assertFalse(report["hardware_sync_verified"])
        self.assertTrue((output / "index.html").is_file())
        self.assertTrue((output / "COMPLETE").is_file())
        subset = export_session(self.session, self.root / "subset", start_index=4, limit=1)
        self.assertEqual(subset["frames"][0]["status"], "clock_rollback")

    def test_camera_id_cannot_be_reused_for_a_different_timestamp(self):
        from tools.fusion.radar_camera_replay import export_session

        session = create_fixture(self.root, [
            (100, 105, 20, "matched", True), (110, 105, 20, "matched", True),
            (200, 205, 20, "matched", True), (300, 305, 21, "matched", True),
        ])
        report = export_session(session, self.root / "reused-camera")
        self.assertEqual([row["status"] for row in report["frames"]],
                         ["matched", "matched", "camera_epoch_changed", "camera_epoch_changed"])
        self.assertEqual([row["image_id"] for row in report["frames"]], [20, 20, None, None])

    def test_projection_requires_valid_explicit_calibration_image_size_and_pose(self):
        from tools.fusion.radar_camera_replay import export_session

        cases = [
            (write_calibration(self.root), "available"),
            (write_calibration(self.root, invalid=True), "invalid_calibration"),
            (write_calibration(self.root, width=128), "image_size_mismatch"),
            (write_calibration(self.root, mount_mode="fixed_camera"), "fixed_camera_pose_unusable"),
        ]
        for i, (calibration, status) in enumerate(cases):
            with self.subTest(status=status):
                report = export_session(self.session, self.root / f"case_{i}", calibration_path=calibration)
                row = report["frames"][0]
                self.assertEqual(row["projection_reason"], status)
                self.assertEqual(row["projected"], [[32.0, 24.0]] if status == "available" else [])
                self.assertFalse(report["field_calibration_verified"])
                self.assertTrue(all(not item["projected"] for item in report["frames"][1:]))

    def test_recorded_intensity_tracks_share_gates_and_undo_only_the_required_rotations(self):
        from tools.fusion.radar_camera_replay import export_session

        track = {"track_id": 9, "status": "confirmed", "units": "m", "x": -1, "y": 4,
                 "range_m": 4.1, "azimuth_deg": 14, "speed": 3, "area_m2": 0.6, "peak_scr_db": 12}
        pose = {"status": "fresh", "yaw_deg": 90, "pitch_deg": 0, "roll_deg": 0, "pose_age_ms": 10}
        metadata = {"intensity_tracks": [track, dict(track, status="tentative"),
                                         dict(track, units="bin"), dict(track, y=float("nan"))],
                    "sensor_pose": pose}
        fixed = write_calibration(self.root, mount_mode="fixed_camera", forward=True)
        co_rotating = write_calibration(self.root, forward=True)
        wrong_size = write_calibration(self.root, width=128, mount_mode="fixed_camera", forward=True)
        cases = [
            (None, metadata, "not_calibrated", None),
            (wrong_size, metadata, "image_size_mismatch", None),
            (fixed, dict(metadata, sensor_pose=dict(pose, pose_age_ms=101)), "fixed_camera_pose_unusable", None),
            (fixed, metadata, "available", 22.0),
            (fixed, dict(metadata, pose_compensated=True), "available", None),
            (fixed, dict(metadata, pose_compensated=True, heading_deg=90, heading_status="stale"), "available", None),
            (fixed, dict(metadata, pose_compensated=True, heading_deg=90,
                         intensity_tracks=[dict(track, x=-4, y=-1)]), "available", 22.0),
            (co_rotating, dict(metadata, intensity_tracks=[dict(track, x=-4, y=1)]), "available", 42.0),
            (co_rotating, dict(metadata, sensor_pose=None), "available", None),
        ]
        for i, (calibration, evidence, reason, expected_u) in enumerate(cases):
            with self.subTest(case=i):
                # Make each recording root independent of fixture timestamps.
                root = self.root / f"tracks-session-{i}"
                root.mkdir()
                session = create_fixture(root, frame_metadata=evidence)
                report = export_session(session, self.root / f"tracks-replay-{i}", calibration_path=calibration)
                row = report["frames"][0]
                self.assertEqual(row["projection_reason"], reason)
                self.assertTrue(all(item["projected_tracks"] == [] for item in report["frames"][1:]))
                if expected_u is None:
                    self.assertEqual(row["projected_tracks"], [])
                else:
                    projected, = row["projected_tracks"]
                    self.assertAlmostEqual(projected["u"], expected_u)
                    self.assertEqual(projected["v"], 24.0)
                    self.assertAlmostEqual(projected["depth_m"], 4.0)
                    self.assertEqual((projected["track_id"], projected["speed_mps"],
                                      projected["elevation_assumed_m"], projected["source"]),
                                     (9, 3, 0.0, "polar_intensity_track"))

    @unittest.skipUnless(sync_playwright is not None and CHROME.is_file(), "Browser fixture needs local Chrome")
    def test_browser_plays_images_and_clears_projection_when_the_pair_is_rejected(self):
        from tools.fusion.radar_camera_replay import export_session

        output = self.root / "browser"
        export_session(self.session, output, calibration_path=write_calibration(self.root))
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True, executable_path=str(CHROME))
            page = browser.new_page(viewport={"width": 1280, "height": 800}, offline=True)
            errors = []
            page.on("pageerror", lambda error: errors.append(error))
            page.goto((output / "index.html").as_uri(), wait_until="networkidle")
            page.wait_for_function("!document.querySelector('#cameraFrame').hidden")
            self.assertEqual(page.locator("#projection circle").count(), 1)
            self.assertIn("外参已载入", page.locator("#calibrationState").inner_text())
            self.assertIn("雷达 #1", page.locator("#frameIdentity").inner_text())
            self.assertIn("+10.00 ms", page.locator("#clockDifference").inner_text())
            page.get_by_role("button", name="下一帧").click()
            self.assertTrue(page.locator("#cameraFrame").is_hidden())
            self.assertEqual(page.locator("#projection circle").count(), 0)
            self.assertIn("时间差偏大", page.locator("#pairState").inner_text())
            self.assertIn("外参已载入", page.locator("#calibrationState").inner_text())
            self.assertIn("不投影", page.locator("#calibrationState").inner_text())
            page.locator("#framePicker").select_option("4")
            self.assertIn("时钟回退", page.locator("#pairState").inner_text())
            self.assertEqual(errors, [])
            browser.close()


if __name__ == "__main__":
    unittest.main()
