import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch


class ProfileStreamTests(unittest.TestCase):
    def test_fragmented_and_coalesced_batches_preserve_independent_samples(self):
        from profile_stream import ProfileDecoder, ProfileSample, encode_batch

        a = ProfileSample(17, 1000, 90000, 1, 1, struct.pack("<3H", 11, 22, 65535))
        b = ProfileSample(18, 2000, None, 0, 1, struct.pack("<2H", 31, 42))
        c = ProfileSample(19, 0, None, 0, 0, struct.pack("<H", 61))
        first, second = encode_batch([a, b]), encode_batch([c])
        decoder = ProfileDecoder()
        self.assertEqual(decoder.feed(first[:3], received_host_ns=1), [])
        self.assertEqual(decoder.feed(first[3:-1], received_host_ns=2), [])
        batches = decoder.feed(first[-1:] + second, received_host_ns=9999)
        self.assertEqual([batch.samples for batch in batches], [(a, b), (c,)])
        self.assertEqual([batch.received_host_ns for batch in batches], [9999, 9999])
        self.assertEqual(decoder.stats.batches, 2)
        self.assertEqual(decoder.stats.samples, 3)
        self.assertEqual(decoder.buffered_bytes, 0)
        decoder.finish()
        self.assertEqual(decoder.stats.truncated_streams, 0)

    def test_invalid_header_fails_closed_without_waiting_for_claimed_length(self):
        from profile_stream import HEADER, MAGIC, ProfileDecoder, StreamFormatError

        decoder = ProfileDecoder()
        with self.assertRaises(StreamFormatError):
            decoder.feed(HEADER.pack(MAGIC, 1, 0, 1, 2**32 - 1, 0), received_host_ns=0)
        self.assertEqual(decoder.stats.invalid_batches, 1)
        self.assertEqual(decoder.buffered_bytes, 0)
        with self.assertRaises(StreamFormatError):
            decoder.feed(b"anything", received_host_ns=0)
        self.assertEqual(decoder.stats.invalid_batches, 1)

    def test_eof_drops_only_the_incomplete_batch(self):
        from profile_stream import ProfileDecoder, ProfileSample, encode_batch

        sample = ProfileSample(2, 0, None, 0, 0, b"\x01\0")
        batch = encode_batch([sample])
        decoder = ProfileDecoder()
        decoded = decoder.feed(batch + batch[:7], received_host_ns=10)
        self.assertEqual(decoded[0].samples, (sample,))
        decoder.finish()
        self.assertEqual(decoder.stats.truncated_streams, 1)
        self.assertEqual(decoder.stats.truncated_bytes, 7)
        self.assertEqual(decoder.buffered_bytes, 0)

    def test_crc_error_and_out_of_range_bin_count_are_rejected(self):
        from profile_stream import MAX_BINS, ProfileDecoder, ProfileSample, StreamFormatError, encode_batch

        sample = ProfileSample(2, 0, None, 0, 0, b"\x01\0")
        packet = encode_batch([sample])
        decoder = ProfileDecoder()
        with self.assertRaises(StreamFormatError):
            decoder.feed(packet[:-1] + bytes([packet[-1] ^ 1]), received_host_ns=10)
        self.assertEqual(decoder.stats.invalid_batches, 1)
        self.assertEqual(decoder.stats.samples, 0)
        with self.assertRaises(ValueError):
            encode_batch([ProfileSample(3, 0, None, 0, 0, b"\0\0" * (MAX_BINS + 1))])


class LoopbackPressureTests(unittest.TestCase):
    def test_windows_machine_metadata_and_loopback_avoid_wmi(self):
        from tools import benchmark_profile_stream as benchmark

        version = SimpleNamespace(major=10, minor=0, build=22631)
        forbidden = AssertionError("Windows benchmark must not query WMI or platform identity APIs")
        with (
            patch.object(sys, "platform", "win32"),
            patch.object(sys, "getwindowsversion", return_value=version, create=True),
            patch.object(benchmark.platform, "_wmi_query", side_effect=forbidden, create=True),
            patch.object(benchmark.platform, "platform", side_effect=forbidden),
            patch.object(benchmark.platform, "uname", side_effect=forbidden),
            patch.object(benchmark.platform, "processor", side_effect=forbidden),
            patch.dict(benchmark.os.environ, PROCESSOR_IDENTIFIER="Test CPU", PROCESSOR_ARCHITECTURE="AMD64"),
        ):
            report = benchmark.run_benchmark(rate=100, duration_s=0.02, bins=2, batch_size=2)
            expected = {"platform": "win32-10.0.22631", "processor": "Test CPU",
                        "logical_cpus": benchmark.os.cpu_count(), "python": benchmark.platform.python_version()}
            self.assertTrue(report["passed"], report)
            self.assertEqual(report["machine"], expected)
            self.assertEqual(benchmark._machine_metadata(), expected)

            with patch.dict(benchmark.os.environ, PROCESSOR_IDENTIFIER=""):
                self.assertEqual(benchmark._machine_metadata()["processor"], "AMD64")

    def test_normal_run_verifies_sequences_payload_and_latency(self):
        from tools.benchmark_profile_stream import run_benchmark

        report = run_benchmark(rate=100, duration_s=0.2, bins=32, batch_size=4)
        self.assertTrue(report["passed"], report)
        self.assertEqual(report["profiles_expected"], 20)
        self.assertEqual(report["profiles_received"], 20)
        self.assertEqual(report["latency_ms"]["count"], 20)
        self.assertEqual(report["sequence_errors"] + report["payload_errors"], 0)

    def test_loopback_disconnect_and_backpressure_are_distinct_and_bounded(self):
        from profile_stream import MAX_PACKET_BYTES
        from tools.benchmark_profile_stream import run_benchmark

        cutoff = run_benchmark(rate=100, duration_s=0.2, bins=64, batch_size=4, scenario="disconnect")
        self.assertTrue(cutoff["passed"], cutoff)
        self.assertEqual(cutoff["profiles_received"], 4)
        self.assertEqual(cutoff["truncated_streams"], 1)
        self.assertEqual(cutoff["send_timeouts"], 0)
        slow = run_benchmark(rate=100, duration_s=0.2, bins=512, batch_size=8, scenario="backpressure")
        self.assertTrue(slow["passed"], slow)
        self.assertEqual(slow["send_timeouts"], 1)
        self.assertLessEqual(slow["max_parser_retained_bytes"], MAX_PACKET_BYTES)
        self.assertLessEqual(slow["max_sender_batch_bytes"], MAX_PACKET_BYTES)


if __name__ == "__main__":
    unittest.main()
