"""检查板端参考补丁、规格与 Python 线缆合同的一致性。"""

from pathlib import Path
import re
import struct
import unittest
import zlib

import polar_intensity_dsp
import profile_stream as wire


ROOT = Path(__file__).resolve().parents[1]
PATCH = ROOT / "firmware/awr2944p_rpf1_patch"
SPEC = ROOT / "docs/plans/awr2944p_1d_fft_j9_rpf1_firmware_spec.md"


class FirmwareContractTests(unittest.TestCase):
    def test_header_macros_match_python_contract(self):
        expected = {
            "MAGIC": '"RPF1"',
            "VERSION": wire.VERSION,
            "HEADER_BYTES": wire.HEADER.size,
            "RECORD_BYTES": wire.RECORD.size,
            "MAX_BINS": wire.MAX_BINS,
            "MAX_BATCH_SAMPLES": wire.MAX_BATCH_SAMPLES,
            "MAX_PACKET_BYTES": wire.MAX_PACKET_BYTES,
            "MAX_FEED_BYTES": wire.MAX_FEED_BYTES,
            "SOURCE_UNKNOWN": wire.SOURCE_UNKNOWN,
            "ANGLE_ENCODER": wire.ANGLE_ENCODER,
            "ANGLE_SYNTHETIC": wire.ANGLE_SYNTHETIC,
            "TIME_DEVICE_MONOTONIC": wire.TIME_DEVICE_MONOTONIC,
            "TIME_SYNTHETIC_SHARED_HOST": wire.TIME_SYNTHETIC_SHARED_HOST,
        }
        self.assertEqual(wire.MAGIC, b"RPF1")
        self.assertEqual(tuple(expected.values())[1:],
                         (1, 16, 24, 2048, 16, 65936, 263744, 0, 1, 2, 1, 2))
        macros = dict(re.findall(r'^#define RPF1_(\w+)[ \t]+([^\n]+)$',
                                 (PATCH / "rpf1_wire.h").read_text(encoding="utf-8"), re.M))
        self.assertEqual(set(macros), set(expected))
        for name, value in expected.items():
            with self.subTest(name=name):
                actual = macros[name] if isinstance(value, str) else int(macros[name].rstrip("uU"), 0)
                self.assertEqual(actual, value)

    def test_c_sources_declare_crc_endianness_and_q9_saturation(self):
        source = (PATCH / "rpf1_wire.c").read_text(encoding="utf-8")
        self.assertIn("0xEDB88320", source)
        self.assertRegex(source, r"dst\[0\]\s*=\s*\(uint8_t\)value")
        self.assertRegex(source, r"dst\[1\]\s*=\s*\(uint8_t\)\(value >> 8\)")
        for bits in (16, 32, 64):
            self.assertGreaterEqual(source.count(f"write_u{bits}le("), 2)
        self.assertIn("write_u32le(dst + 12, rpf1_crc32(body, body_bytes))", source)
        self.assertNotRegex(source, r"memcpy\s*\(")
        dsp = (PATCH / "range_1d_coherent.c").read_text(encoding="utf-8")
        self.assertRegex(dsp, r"512\.0\s*\*\s*log2\(")
        self.assertRegex(dsp, r"return\s+0;")
        self.assertRegex(dsp, r"return\s+UINT16_MAX;")
        self.assertEqual((1 << 16) - 1, 65535)
        self.assertAlmostEqual(polar_intensity_dsp.TI_Q9_DB_PER_COUNT * 512, 6.020599913279624)

    def test_documented_golden_packet_matches_encoder_decoder_and_crc(self):
        spec = SPEC.read_text(encoding="utf-8")
        packet_match = re.search(r"```rpf1-hex\n([0-9a-fA-F\s]+)\n```", spec)
        crc_match = re.search(r"黄金 CRC32 `0x([0-9a-fA-F]{8})`", spec)
        self.assertIsNotNone(packet_match)
        self.assertIsNotNone(crc_match)
        samples = (
            wire.ProfileSample(0x0102030405060708, 0x1112131415161718, None,
                               wire.SOURCE_UNKNOWN, wire.TIME_DEVICE_MONOTONIC,
                               struct.pack("<3H", 0, 0x1234, 65535)),
            wire.ProfileSample(0x0102030405060709, 0x1112131415161719, 359999,
                               wire.ANGLE_ENCODER, wire.TIME_DEVICE_MONOTONIC,
                               struct.pack("<H", 512)),
        )
        packet = bytes.fromhex(packet_match.group(1))
        crc = int(crc_match.group(1), 16)
        self.assertEqual(packet, wire.encode_batch(samples))
        self.assertEqual(wire.HEADER.unpack_from(packet)[-1], crc)
        self.assertEqual(zlib.crc32(packet[wire.HEADER.size:]), crc)
        self.assertEqual(wire.ProfileDecoder().feed(packet, received_host_ns=42),
                         [wire.DecodedBatch(samples, 42)])
        corrupt = bytearray(packet)
        corrupt[-1] ^= 1
        with self.assertRaisesRegex(wire.StreamFormatError, "CRC mismatch"):
            wire.ProfileDecoder().feed(corrupt, received_host_ns=42)

    def test_spec_lists_all_wire_fields_and_h3_dependencies(self):
        spec = SPEC.read_text(encoding="utf-8")
        for marker in (wire.HEADER.format, wire.RECORD.format, "Windows", "gcc", "clang",
                       "cl.exe", "Arm", "tiarmclang", "cl6x", "SysConfig", "mmwave_mcuplus_sdk",
                       "GNU Make", "UniFlash", "未进行板端交叉编译、烧录或 J9 实测",
                       "交叉编译、烧录与实机测试归入 H3", "0xEDB88320"):
            with self.subTest(marker=marker):
                self.assertIn(marker, spec)
        for name in ("VERSION", "MAX_BINS", "MAX_BATCH_SAMPLES", "MAX_PACKET_BYTES",
                     "MAX_FEED_BYTES", "SOURCE_UNKNOWN", "ANGLE_ENCODER", "ANGLE_SYNTHETIC",
                     "TIME_DEVICE_MONOTONIC", "TIME_SYNTHETIC_SHARED_HOST"):
            with self.subTest(constant=name):
                self.assertIn(f"`{name} = {getattr(wire, name)}`", spec)
        fields = (
            (0, "magic", "4s"), (4, "version", "B"), (5, "reserved", "B"),
            (6, "count", "H"), (8, "body_bytes", "I"), (12, "body_crc32", "I"),
            (0, "sequence", "Q"), (8, "acquisition_ns", "Q"), (16, "yaw_millideg", "i"),
            (20, "angle_source", "B"), (21, "time_source", "B"), (22, "bin_count", "H"),
            (24, "bins_u16le", "H[]"),
        )
        for offset, name, fmt in fields:
            with self.subTest(field=name):
                self.assertIn(f"| {offset} | `{name}` | `{fmt}` |", spec)

    def test_deliverables_are_utf8_without_bom_and_lf(self):
        paths = [SPEC, Path(__file__)]
        paths.extend(PATCH / name for name in (
            "README.md", "rpf1_wire.h", "rpf1_wire.c", "range_1d_coherent.h",
            "range_1d_coherent.c", "mmw_demo_j9_rpf1_hook.c",
        ))
        for path in paths:
            with self.subTest(path=path.name):
                self.assertTrue(path.is_file(), path)
                data = path.read_bytes()
                self.assertNotIn(b"\r", data)
                self.assertFalse(data.startswith(b"\xef\xbb\xbf"))
                self.assertTrue(data.endswith(b"\n"))
                data.decode("utf-8")
