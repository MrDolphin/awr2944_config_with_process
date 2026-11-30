from contextlib import redirect_stdout
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest

from tools.register_scan_capture import MAGIC_WORD
from tools.replay_scan_timebases import verify_live_replay_profiles


def packet(number, tlvs, *, declared_length=None):
    body = b"".join(struct.pack("<II", kind, size) + payload
                    for kind, size, payload in tlvs)
    return struct.pack("<8sIIIIIIII", MAGIC_WORD, 0x04070001,
                       declared_length or 40 + len(body), 0x2944,
                       number, 0, 0, len(tlvs), 0) + body


def write_capture(root, packets):
    frames, raw = [], bytearray()
    for number, tlv_types, blob in packets:
        index = len(frames)
        frames.append(dict(record_index=index, frame_num=number,
                           host_monotonic_s=1.0 + index,
                           raw_offset=len(raw), raw_length=len(blob),
                           tlv_types=tlv_types))
        raw.extend(blob)
    (root / "frames.tlv").write_bytes(raw)
    (root / "frames.jsonl").write_text(
        "".join(json.dumps(row) + "\n" for row in frames), encoding="utf-8")
    return frames, bytes(raw)


class AuditScanCaptureTests(unittest.TestCase):
    def test_baseline_is_repeatable_and_keeps_evidence_classes_separate(self):
        self.assertIsNotNone(importlib.util.find_spec("tools.audit_scan_capture"),
                             "the offline capture baseline CLI is not implemented")
        from tools.audit_scan_capture import main

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            good = packet(10, [(2, 2, b"\x01\x00")])
            fragment = packet(12, [], declared_length=128)
            bad = packet(11, [(7, 4096, b"test" + fragment)])
            absent = packet(13, [])
            frames, raw = write_capture(root, [(10, [2], good), (11, [7], bad), (13, [], absent)])
            events = [dict(frames[0], status="registered", yaw_deg=30.0),
                      dict(frames[1], status="angular_span"),
                      dict(frames[2], host_monotonic_s=9.0, status="registered", yaw_deg=40.0)]
            (root / "live_registration.jsonl").write_text(
                "".join(json.dumps(row) + "\n" for row in events), encoding="utf-8")
            cfg = "frameCfg 0 0 16 0 656 10 1 0"
            digest = hashlib.sha256(cfg.encode()).hexdigest()
            (root / "metadata.json").write_text(
                json.dumps({"active_config": {"content": cfg, "sha256": digest}}), encoding="utf-8")
            before = {f.name: f.read_bytes() for f in root.iterdir()}
            outputs = []
            for _ in range(2):
                with redirect_stdout(io.StringIO()) as stdout:
                    self.assertEqual(main([str(root)]), 0)
                outputs.append(stdout.getvalue())
            self.assertEqual(outputs[0], outputs[1])
            self.assertEqual(before, {f.name: f.read_bytes() for f in root.iterdir()})
            report = json.loads(outputs[0])
            self.assertEqual(report["config"]["content_sha256"], digest)
            self.assertEqual(report["config"]["status"], "verified")
            self.assertEqual(report["files"]["frames.tlv"]["sha256"], hashlib.sha256(raw).hexdigest())
            self.assertEqual(report["frame_counter"]["missing_count"], 1)
            self.assertEqual(report["frame_counter"]["gaps"][0]["first_missing_frame_num"], 12)
            tlv = report["tlv2"]
            self.assertEqual((tlv["verified_count"], tlv["absent_count"], tlv["undetermined_count"]),
                             (1, 1, 1))
            issue = tlv["issues"][0]
            self.assertEqual((issue["frame_num"], issue["raw_offset"]), (11, len(good)))
            self.assertEqual(issue["embedded_next_header"], dict(
                frame_num=12, file_offset=len(good) + 52, bytes_present=40, declared_length=128))
            registration = report["registration"]
            self.assertEqual((registration["registered_count"], registration["rejected_count"],
                              registration["unobserved_count"], registration["unmatched_events"]),
                             (1, 1, 1, 1))
            self.assertEqual(registration["rejected_by_status"], {"angular_span": 1})
            self.assertIsNone(report["files"]["motor_samples.jsonl"])

    def test_missing_evidence_is_undetermined_not_zero(self):
        self.assertIsNotNone(importlib.util.find_spec("tools.audit_scan_capture"))
        from tools.audit_scan_capture import audit_capture

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            write_capture(root, [(30, [2], packet(30, [(2, 2, b"\x01\x00")]))])
            (root / "frames.tlv").unlink()
            report = audit_capture(root)
            self.assertEqual(report["tlv2"]["status"], "undetermined")
            self.assertIsNone(report["tlv2"]["absent_count"])
            self.assertEqual(report["tlv2"]["undetermined_count"], 1)
            self.assertEqual(report["registration"]["status"], "undetermined")
            self.assertIsNone(report["registration"]["rejected_count"])
            self.assertIsNone(report["registration"]["unobserved_count"])

    def test_malformed_tail_after_a_valid_tlv2_cannot_count_as_verified(self):
        self.assertIsNotNone(importlib.util.find_spec("tools.audit_scan_capture"))
        from tools.audit_scan_capture import audit_capture

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            malformed = packet(10, [(2, 2, b"\x01\x00"), (7, 4096, b"")])
            write_capture(root, [(10, [2, 7], malformed)])
            tlv = audit_capture(root)["tlv2"]
            self.assertEqual((tlv["verified_count"], tlv["absent_count"], tlv["undetermined_count"]),
                             (0, 0, 1))

    def test_strict_replay_names_the_frame_and_offset_without_recovering_it(self):
        bad = packet(41, [(7, 4096, b"")])
        with self.assertRaisesRegex(ValueError, r"frame 41.*offset 9.*truncated TLV payload"):
            verify_live_replay_profiles(
                [dict(frame_num=41, raw_offset=9, raw_length=len(bad), tlv_types=[7])],
                io.BytesIO(b"\x00" * 9 + bad))
