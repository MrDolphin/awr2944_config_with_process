import base64
import json
from pathlib import Path
import struct
import tempfile
import unittest


CHROME = Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe")


def make_window(index, target_strength):
    spokes = []
    for offset, yaw in enumerate([356, 358, 0, 2, 4, 6, 8, 10, 42]):
        bins = (0, 100, target_strength if yaw == 0 else 100, 100)
        profile = base64.b64encode(struct.pack("<4H", *bins)).decode("ascii")
        spokes.append(dict(yaw_deg=yaw, frame_num=10 + offset, record_index=offset,
                           profile_u16le=profile))
    return dict(record_index=index, frame_num=10 + index, historical_intensity=dict(
        spokes=spokes, bin_size_m=None,
        window=dict(mode="rolling", start_record_index=0, end_record_index=index),
        time_basis="host_packet_parse_monotonic",
    ))


@unittest.skipUnless(CHROME.is_file(), "Local Chrome required for renderer integration")
class BackgroundComparisonTests(unittest.TestCase):
    def test_exports_paired_images_and_metrics_on_one_scale_without_inventing_spokes(self):
        from tools.compare_tlv2_background import export_windows

        windows = [make_window(8, 550), make_window(9, 300)]
        before = json.dumps(windows)
        options = dict(target_roi=(359, 1, 2, 2), neighbor_roi=(355, 11, 2, 2),
                       scene="candidate", chrome_executable=CHROME)
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "result"
            report = export_windows(windows, output, **options)
            self.assertEqual(json.dumps(windows), before)
            self.assertEqual(report, json.loads((output / "report.json").read_text()))
            self.assertTrue((output / "COMPLETE").is_file())
            self.assertEqual(report["display"]["scale"], {"floor": 0, "ceiling": 550})
            self.assertEqual(report["range_units"], "bin")
            self.assertEqual(report["scene"], "candidate")
            first, second = report["frames"]
            self.assertEqual(first["sampled_cells"], 27)
            self.assertEqual(first["raw"]["target_peak"], 1)
            self.assertAlmostEqual(first["background"]["target_peak"], 450 / 550)
            self.assertGreater(first["raw"]["neighbor_median"], first["background"]["neighbor_median"])
            self.assertEqual(first["raw"]["candidate_bright_regions"], 1)
            self.assertEqual(first["background"]["candidate_bright_regions"], 1)
            self.assertEqual(second["change_from_previous"]["common_cells"], 27)
            self.assertAlmostEqual(second["change_from_previous"]["raw_mean_abs"], (250 / 550) / 27)
            self.assertAlmostEqual(second["change_from_previous"]["background_mean_abs"], (250 / 550) / 27)
            for row in report["frames"]:
                raw = (output / row["raw_png"]).read_bytes()
                background = (output / row["background_png"]).read_bytes()
                self.assertTrue(raw.startswith(b"\x89PNG\r\n\x1a\n"))
                self.assertNotEqual(raw, background)
            with self.assertRaises(FileExistsError):
                export_windows(windows, output, **options)

    def test_preserves_an_unavailable_window_in_the_sequence(self):
        from tools.compare_tlv2_background import export_windows

        absent = dict(record_index=7, frame_num=17, historical_intensity=dict(spokes=[]))
        with tempfile.TemporaryDirectory() as temporary:
            flat_background = make_window(8, 100)
            report = export_windows([absent, flat_background], Path(temporary) / "result",
                                    scene="empty", scale_ceiling=1000, bright_level=0.05,
                                    chrome_executable=CHROME)
            first, second = report["frames"]
            self.assertEqual(first["status"], "no_observed_cells")
            self.assertNotIn("raw_png", first)
            self.assertIsNone(second["change_from_previous"])
            self.assertEqual(report["display"]["scale"], {"floor": 0, "ceiling": 1000})
            self.assertEqual(second["raw"]["candidate_bright_regions"], 2)  # No bridge over 10°→42°.
            self.assertEqual(second["background"]["candidate_bright_regions"], 0)


if __name__ == "__main__":
    unittest.main()
