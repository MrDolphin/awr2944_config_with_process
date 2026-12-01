import base64
import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from radar_config_github import GitHubConfigUploader, GitHubUploadError
from radar_control import RadarConfigManager


class RadarConfigManagerTests(unittest.TestCase):
    def test_save_list_and_read_only_cfg_profiles(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            self.assertTrue(manager.save("dock.cfg", "sensorStop\n")["success"])
            self.assertEqual(manager.list_configs()["files"], ["dock.cfg"])
            self.assertEqual(manager.read("dock.cfg")["content"], "sensorStop\n")
            self.assertFalse(manager.save("dock.CFG", "x")["success"])
            self.assertFalse(manager.read("../outside.cfg")["success"])

    def test_delete_protects_active_or_changed_profiles(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            manager = RadarConfigManager(root)
            manager.save("dock.cfg", "old\n")
            revision = manager.read("dock.cfg")["revision"]
            self.assertFalse(manager.delete("../outside.cfg", revision, None)["success"])
            self.assertFalse(manager.delete("dock.cfg", revision, "dock.cfg")["success"])
            manager.save("dock.cfg", "new\n")
            self.assertFalse(manager.delete("dock.cfg", revision, None)["success"])
            self.assertEqual(manager.read("dock.cfg")["content"], "new\n")
            revision = manager.read("dock.cfg")["revision"]
            self.assertTrue(manager.delete("dock.cfg", revision, "other.cfg")["success"])
            self.assertFalse(manager.delete("dock.cfg", revision, None)["success"])
            self.assertEqual(manager.list_configs()["files"], [])

    def test_upload_uses_only_current_saved_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            raw = b"% saved\r\nsensorStop\r\n"
            (root / "dock.cfg").write_bytes(raw)
            revision = hashlib.sha256(raw).hexdigest()
            self.assertFalse(RadarConfigManager(root).upload("dock.cfg", revision)["success"])
            github = GitHubConfigUploader("owner/repo", "radar/configs", "test-token")
            manager = RadarConfigManager(root, github)
            self.assertEqual(manager.read("dock.cfg")["revision"], revision)
            with patch.object(github, "upload", return_value={"outcome": "created"}) as upload:
                self.assertFalse(manager.upload("../dock.cfg", revision)["success"])
                self.assertFalse(manager.upload("dock.cfg", "stale")["success"])
                upload.assert_not_called()
                self.assertTrue(manager.upload("dock.cfg", revision)["success"])
                upload.assert_called_once_with("dock.cfg", raw)

    def test_apply_uses_runtime_detected_cfg_port_and_returns_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            calls = []

            def fake_sender(port, path):
                calls.append((port, Path(path)))
                return True

            result = manager.apply("dock.cfg", "sensorStart\n", "/dev/ttyACM7", fake_sender)
            self.assertTrue(result["success"])
            self.assertEqual(calls[0][0], "/dev/ttyACM7")
            self.assertEqual(calls[0][1].name, "dock.cfg")
            self.assertEqual(result["active_config"]["content"], "sensorStart\n")

    def test_apply_returns_failure_without_snapshot_when_radar_rejects(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            result = manager.apply("dock.cfg", "sensorStart\n", "/dev/ttyACM7", lambda *_: False)
            self.assertEqual(result, {"success": False, "filename": "dock.cfg"})

    def test_apply_handles_sender_status_with_optional_message(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            for message in ("Error: sensorStart rejected", ""):
                with self.subTest(message=message):
                    result = manager.apply("dock.cfg", "sensorStart\n", "fake", lambda *_: (False, message))
                    expected = {"success": False, "filename": "dock.cfg"}
                    if message:
                        expected["message"] = message
                    self.assertEqual(result, expected)
            result = manager.apply("dock.cfg", "sensorStart\n", "fake", lambda *_: (True, "Done"))
            self.assertTrue(result["success"])
            self.assertEqual(result["active_config"]["content"], "sensorStart\n")

    def test_apply_rejects_blank_content_and_sender_exceptions(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            blank_result = manager.apply("dock.cfg", " \n", "/dev/ttyACM7", lambda *_: True)
            self.assertFalse(blank_result["success"])

            result = manager.apply(
                "dock.cfg", "sensorStart\n", "/dev/ttyACM7", lambda *_: (_ for _ in ()).throw(OSError("offline"))
            )
            self.assertFalse(result["success"])
            self.assertIn("offline", result["message"])

    def test_failed_atomic_save_preserves_previous_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = RadarConfigManager(Path(directory) / "Config")
            self.assertTrue(manager.save("dock.cfg", "old\n")["success"])
            with patch("radar_control.os.replace", side_effect=OSError("disk full")):
                result = manager.save("dock.cfg", "new\n")
            self.assertFalse(result["success"])
            self.assertEqual(manager.read("dock.cfg")["content"], "old\n")


class GitHubConfigUploaderTests(unittest.TestCase):
    def setUp(self):
        self.github = GitHubConfigUploader("owner/repo", "radar/configs", "test-token")
        self.raw = b"sensorStop\r\n"

    def test_create_uploads_only_selected_cfg_to_config_on_explicit_branch(self):
        with patch("radar_config_github.HTTPSConnection") as connect:
            connection = connect.return_value
            connection.getresponse.side_effect = [SimpleNamespace(status=404), SimpleNamespace(status=201)]
            result = self.github.upload("dock #1.cfg", self.raw)
        self.assertEqual(result["outcome"], "created")
        connect.assert_called_with("api.github.com", timeout=8)
        read, write = connection.request.call_args_list
        self.assertEqual(read.args, ("GET", "/repos/owner/repo/contents/Config/dock%20%231.cfg?ref=radar%2Fconfigs"))
        self.assertEqual(write.args, ("PUT", "/repos/owner/repo/contents/Config/dock%20%231.cfg"))
        self.assertEqual(write.kwargs["headers"]["Authorization"], "Bearer test-token")
        payload = json.loads(write.kwargs["body"])
        self.assertEqual(base64.b64decode(payload["content"]), self.raw)
        self.assertEqual(payload["branch"], "radar/configs")
        self.assertNotIn("sha", payload)

    def test_update_supplies_remote_blob_sha_and_identical_upload_skips_write(self):
        remote_sha = "a" * 40
        with patch.object(self.github, "_request", side_effect=[(200, {"type": "file", "sha": remote_sha}), (200, {})]) as request:
            self.assertEqual(self.github.upload("dock.cfg", self.raw)["outcome"], "updated")
            self.assertEqual(request.call_args.args[2]["sha"], remote_sha)
        blob = f"blob {len(self.raw)}\0".encode("ascii") + self.raw
        with patch.object(self.github, "_request", return_value=(200, {
            "type": "file", "sha": hashlib.sha1(blob, usedforsecurity=False).hexdigest(),
        })) as request:
            self.assertEqual(self.github.upload("dock.cfg", self.raw)["outcome"], "unchanged")
            request.assert_called_once()

    def test_access_conflict_and_timeout_report_failure(self):
        for code in (401, 403, 409, 422):
            with self.subTest(code=code), patch.object(self.github, "_request", side_effect=[(404, {}), (code, {})]):
                with self.assertRaisesRegex(GitHubUploadError, str(code)):
                    self.github.upload("dock.cfg", self.raw)
        with patch("radar_config_github.HTTPSConnection") as connect:
            connect.return_value.request.side_effect = TimeoutError("test-token")
            with self.assertRaises(GitHubUploadError) as failure:
                self.github.upload("dock.cfg", self.raw)
            self.assertNotIn("test-token", str(failure.exception))


if __name__ == "__main__":
    unittest.main()
