import base64
import socket
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

import profile_stream as rpf1
import radar_server as server


def make_sample(sequence, bins, acquisition_ns=0, time_source=rpf1.SOURCE_UNKNOWN):
    return rpf1.ProfileSample(
        sequence, acquisition_ns, 270_125, rpf1.ANGLE_SYNTHETIC, time_source, bins,
    )


class Rpf1ConversionTests(unittest.TestCase):
    def test_uint16_values_and_original_metadata_survive_conversion(self):
        sequence = (1 << 40) + 17
        acquired = (1 << 41) + 29
        received = (1 << 42) + 37
        bins = struct.pack("<4H", 0, 256, 32768, 65535)
        for time_source in (rpf1.TIME_DEVICE_MONOTONIC, rpf1.TIME_SYNTHETIC_SHARED_HOST,
                            rpf1.SOURCE_UNKNOWN):
            with self.subTest(time_source=time_source):
                stamp = acquired if time_source else 0
                sample = make_sample(sequence, bins, stamp, time_source)
                if time_source == rpf1.SOURCE_UNKNOWN:
                    sample = rpf1.ProfileSample(sequence, stamp, None, rpf1.SOURCE_UNKNOWN,
                                                time_source, bins)
                frame = rpf1.sample_to_radar_frame(
                    sample, received_host_ns=received, host_time_s=100.5,
                    host_monotonic_s=40.5, bin_size_m=0.125,
                )
                self.assertEqual(frame, {
                    "frame_num": 17, "rpf1_sequence": sequence, "rpf1_acquisition_ns": stamp,
                    "rpf1_received_host_ns": received, "rpf1_angle_source": sample.angle_source,
                    "rpf1_time_source": time_source, "rpf1_yaw_deg": 270.125 if time_source else None,
                    "data_source": "tcp_rpf1", "range_profile": [0, 256, 32768, 65535],
                    "device_time_cpu_cycles": 29 if time_source == rpf1.TIME_DEVICE_MONOTONIC else None,
                    "points": [], "detected_object_count": 0, "tlv_types": [2],
                    "side_info_count": 0, "has_side_info": False, "host_time_s": 100.5,
                    "host_monotonic_s": 40.5, "range_profile_bin_size_m": 0.125,
                })


class RadarDataSourceTests(unittest.TestCase):
    def test_cli_defaults_to_serial_and_accepts_explicit_tcp_modes(self):
        parser = server.build_arg_parser()
        args = parser.parse_args(["--data_port", "fake", "--baud", "115200", "--log_file", "capture"])
        self.assertEqual(args.data_source, "serial")
        source = server.create_radar_data_source(args)
        self.assertIsInstance(source, server.SerialTlvSource)
        self.assertEqual((source.data_port_name, source.baud_rate, source.log_file),
                         ("fake", 115200, "capture"))
        self.assertIsInstance(server.create_radar_data_source(parser.parse_args([])), server.SerialTlvSource)

        args = parser.parse_args(["--data-source", "tcp-rpf1"])
        source = server.create_radar_data_source(args)
        self.assertIsInstance(source, server.TcpRpf1Source)
        self.assertEqual((source.host, source.port, source.mode), ("127.0.0.1", 9100, "listen"))
        args = parser.parse_args(["--data-source", "tcp-rpf1", "--rpf1-host", "localhost",
                                  "--rpf1-port", "1234", "--rpf1-mode", "connect"])
        source = server.create_radar_data_source(args)
        self.assertEqual((source.host, source.port, source.mode), ("localhost", 1234, "connect"))

    def test_invalid_tcp_parameters_are_rejected_before_opening_a_socket(self):
        invalid = (
            {"mode": "other"}, {"host": ""}, {"host": " "}, {"port": -1}, {"port": 65536},
            {"port": True}, {"port": 0, "mode": "connect"}, {"read_bytes": 0},
            {"read_bytes": rpf1.MAX_FEED_BYTES + 1}, {"io_timeout_s": 0},
            {"io_timeout_s": float("nan")}, {"reconnect_delay_s": -1},
        )
        with patch.object(socket, "socket") as open_socket:
            for overrides in invalid:
                with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                    server.TcpRpf1Source(**({"host": "127.0.0.1", "port": 0} | overrides))
            args = server.build_arg_parser().parse_args([
                "--data-source", "tcp-rpf1", "--rpf1-mode", "connect", "--rpf1-port", "0",
            ])
            with self.assertRaises(ValueError):
                server.create_radar_data_source(args)
            open_socket.assert_not_called()

    def test_tcp_startup_bypasses_serial_probe_and_stops_source(self):
        args = server.build_arg_parser().parse_args([
            "--data-source", "tcp-rpf1", "--rpf1-port", "0", "--data_port", "unused",
        ])
        source = server.create_radar_data_source(args)

        def check_streaming_startup(_ws_port):
            self.assertTrue(source.ready_event.wait(2))
            self.assertEqual(server.runtime_state["data_source"], "tcp_rpf1")
            self.assertEqual(server.runtime_state["data_port"], "")

        with (
            patch.object(server, "runtime_state", dict(server.runtime_state)),
            patch.object(server, "radar_health", server.RadarHealthMonitor()),
            patch.object(server, "create_radar_data_source", return_value=source),
            patch.object(server, "run_websocket_server", side_effect=check_streaming_startup) as run_ws,
            patch.object(server, "auto_detect_ports") as probe,
            patch.object(server.serial, "Serial") as open_serial,
        ):
            server.run_radar_data_server(args)
        run_ws.assert_called_once_with(args.ws_port)
        probe.assert_not_called()
        open_serial.assert_not_called()
        with self.assertRaises(OSError), socket.create_connection(source.bound_address, timeout=0.25):
            pass

    def test_serial_source_uses_strict_tlv_parser_and_preserves_raw_packet(self):
        profile = [0, 65535]
        tlv = struct.pack("<II2H", 2, 4, *profile)
        packet = server.RADAR_PACKET_HEADER.pack(
            server.MAGIC_WORD, 0, server.RADAR_PACKET_HEADER.size + len(tlv), 0, 42, 17, 0, 1, 0,
        ) + tlv
        stop = threading.Event()

        def read_packet(_count):
            stop.set()
            return packet

        serial_port = Mock(in_waiting=len(packet))
        serial_port.read.side_effect = read_packet
        with (
            patch.object(server.serial, "Serial", return_value=serial_port),
            patch.object(server, "runtime_state", dict(server.runtime_state)),
            patch.object(server, "radar_health", server.RadarHealthMonitor()),
            patch.object(server, "latest_radar_frame", {}),
            patch.object(server, "record_pointcloud_frame") as record,
            patch.object(server.logger, "disabled", True),
        ):
            server.SerialTlvSource("fake", 3125000).run(stop)
            frame = server.latest_radar_frame
            self.assertEqual(server.get_runtime_health()["data_source"], "serial_tlv")
        self.assertEqual({key: frame[key] for key in server.parse_radar_packet(packet)},
                         server.parse_radar_packet(packet))
        self.assertEqual(frame["range_profile"], profile)
        record.assert_called_once_with(frame, packet)
        serial_port.close.assert_called_once()


class TcpRpf1SourceTests(unittest.TestCase):
    def setUp(self):
        for name, value in (
            ("radar_health", server.RadarHealthMonitor()),
            ("runtime_state", dict(server.runtime_state)),
            ("latest_radar_frame", {}),
            ("live_scan_assembler", None),
        ):
            patcher = patch.object(server, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def start_source(self, port=0, **kwargs):
        source = server.TcpRpf1Source("127.0.0.1", port, **kwargs)
        stop = threading.Event()
        thread = threading.Thread(target=source.run, args=(stop,), daemon=True)
        thread.start()
        self.addCleanup(self.stop_source, stop, thread)
        if source.mode == "listen":
            self.assertTrue(source.ready_event.wait(2), "TCP listener did not become ready")
        return source, stop, thread

    def stop_source(self, stop, thread):
        stop.set()
        thread.join(0.75)
        self.assertFalse(thread.is_alive(), "TCP source did not stop")

    def wait_for(self, predicate):
        deadline = time.monotonic() + 2
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for TCP frame processing")
            time.sleep(0.002)

    def test_loopback_registers_and_exports_every_bin_at_400_to_800_profiles_per_second(self):
        count, bins, batch_size, target_rate = 480, 512, 8, 600
        expected = [struct.pack(f"<{bins}H", 0, 65535, *(
            (sequence * 257 + offset * 131) & 0xFFFF for offset in range(bins - 2)
        )) for sequence in range(count)]
        batches = [rpf1.encode_batch([
            make_sample(index, expected[index], 1_000_000 + index, rpf1.TIME_SYNTHETIC_SHARED_HOST)
            for index in range(start, start + batch_size)
        ]) for start in range(0, count, batch_size)]
        source, _, _ = self.start_source()
        server.configure_live_scan(dict(
            server.gimbal_scan["config"], live_registration_enabled=True,
            registration_clock_mode=server.HOST_PARSE_CLOCK, registration_direction=1,
            registration_zero_deg=0, registration_mounting_yaw_deg=0,
            registration_mounting_roll_deg=0,
        ))
        encoder_start = time.monotonic()
        encoder_stop = threading.Event()
        encoder_ready = threading.Event()

        def feed_encoder():
            previous = None
            while not encoder_stop.is_set():
                stamp = time.monotonic()
                # Windows can return the same monotonic tick on consecutive polls.
                if stamp != previous:
                    server.add_live_motor_sample({
                        "query_started_monotonic_s": stamp, "query_completed_monotonic_s": stamp,
                        "angle_deg": 10 + (stamp - encoder_start) * 30,
                    })
                    previous = stamp
                    encoder_ready.set()
                encoder_stop.wait(0.020)

        encoder = threading.Thread(target=feed_encoder, daemon=True)
        encoder.start()
        try:
            self.assertTrue(encoder_ready.wait(2))
            with socket.create_connection(source.bound_address, timeout=2) as sender:
                sender.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                started = time.perf_counter()
                for index, packet in enumerate(batches, 1):
                    deadline = started + index * batch_size / target_rate
                    time.sleep(max(0, deadline - time.perf_counter()))
                    sender.sendall(packet)
                self.wait_for(lambda: server.get_live_scan_snapshot()["registered_frames"] == count)
                elapsed = time.perf_counter() - started
                rate = count / elapsed
                scan = server.get_live_scan_snapshot()
                self.assertEqual(scan["coverage"]["valid_spokes"], count)
                self.assertEqual(scan["rejected_frames"], {})
                health = server.get_runtime_health()
                self.assertEqual(health["data_status"], "streaming")
                self.assertEqual(health["data_source"], "tcp_rpf1")
                self.assertFalse(health["serial_connected"])
                self.assertEqual(health["frames_parsed"], count)
                self.assertEqual(health["bytes_received"], sum(map(len, batches)))
                self.assertEqual(health["malformed_packets"], 0)
                self.assertEqual(health["parser_errors"], 0)
                self.assertGreaterEqual(rate, 400)
                self.assertLessEqual(rate, 800)

                generation, cursor = None, 0
                received = []
                while True:
                    delta = server.get_live_profile_delta(generation, cursor, compact=True)
                    self.assertEqual(delta["encoding"], "u16le_b64_v1")
                    self.assertFalse(delta["truncated"])
                    for spoke in delta["spokes"]:
                        self.assertEqual(spoke["frame_num"], len(received))
                        # Only the independently supplied encoder can produce these angles.
                        self.assertAlmostEqual(spoke["yaw_deg"],
                                               10 + (spoke["host_monotonic_s"] - encoder_start) * 30,
                                               places=5)
                        received.append(base64.b64decode(spoke["profile_u16le"], validate=True))
                    if not delta["has_more"]:
                        break
                    self.assertGreater(delta["latest_seq"], cursor)
                    generation, cursor = delta["generation"], delta["latest_seq"]
                self.assertEqual(len(received), count)
                for sequence, (actual, original) in enumerate(zip(received, expected)):
                    self.assertEqual(actual, original, f"profile {sequence} differs")
                print(f"RPF1 loopback: {count}/{count} profiles x {bins} bins, "
                      f"{elapsed:.3f}s, {rate:.1f} profiles/s, 0 parser errors", flush=True)
        finally:
            encoder_stop.set()
            encoder.join(1)
            self.assertFalse(encoder.is_alive())

    def test_listener_disconnects_bad_crc_magic_and_length_then_recovers(self):
        source, _, _ = self.start_source()
        good = rpf1.encode_batch([make_sample(1, b"\x01\x00")])
        bad_packets = (
            (good[:-1] + bytes([good[-1] ^ 1]), "CRC"),
            (b"BAD!" + good[4:], "header"),
            (rpf1.HEADER.pack(rpf1.MAGIC, rpf1.VERSION, 0, 1, rpf1.MAX_PACKET_BYTES, 0), "length"),
        )
        with patch.object(server, "record_pointcloud_frame") as record:
            for index, (broken, reason) in enumerate(bad_packets, 1):
                with self.subTest(reason=reason):
                    with socket.create_connection(source.bound_address, timeout=2) as peer:
                        peer.sendall(broken)
                        self.assertEqual(peer.recv(1), b"")
                    health = server.get_runtime_health()
                    self.assertEqual(health["malformed_packets"], index)
                    self.assertEqual(health["data_status"], "offline")
                    self.assertIn(reason, health["last_error"])
                    self.assertEqual(health["frames_parsed"], index - 1)
                    valid = rpf1.encode_batch([make_sample(index, b"\x01\x00")])
                    with socket.create_connection(source.bound_address, timeout=2) as peer:
                        peer.sendall(valid[:9])
                        peer.sendall(valid[9:])
                        self.wait_for(lambda: server.get_runtime_health()["frames_parsed"] == index)
                        self.assertEqual(server.get_runtime_health()["data_status"], "streaming")
                    self.assertEqual(server.latest_radar_frame["rpf1_sequence"], index)
            self.wait_for(lambda: record.call_count == len(bad_packets))
            self.assertTrue(all(call.args[1] is None for call in record.call_args_list))

    def test_preserves_valid_batch_before_bad_header_and_discards_partial_stream_at_eof(self):
        source, _, _ = self.start_source()
        packet = rpf1.encode_batch([make_sample(1, b"\x00\x80")])
        with socket.create_connection(source.bound_address, timeout=2) as peer:
            peer.sendall(packet + b"BAD!" + packet[4:])
            self.assertEqual(peer.recv(1), b"")
        with socket.create_connection(source.bound_address, timeout=2) as peer:
            peer.sendall(packet[:-1])
            peer.shutdown(socket.SHUT_WR)
            self.assertEqual(peer.recv(1), b"")

        health = server.get_runtime_health()
        self.assertEqual(health["frames_parsed"], 1)
        self.assertEqual(health["bytes_received"], len(packet))
        self.assertEqual(health["malformed_packets"], 2)
        self.assertIn("truncated RPF1 stream", health["last_error"])
        self.assertEqual(server.latest_radar_frame["range_profile"], [32768])

    def test_connector_reconnects_and_stop_closes_established_socket(self):
        with socket.create_server(("127.0.0.1", 0)) as listener:
            listener.settimeout(2)
            _, stop, thread = self.start_source(listener.getsockname()[1], mode="connect")
            for index in (1, 2):
                peer, _ = listener.accept()
                with peer:
                    peer.settimeout(2)
                    peer.sendall(rpf1.encode_batch([make_sample(index, b"\x04\x00")]))
                    self.wait_for(lambda: server.get_runtime_health()["frames_parsed"] == index)
                    self.assertEqual(server.latest_radar_frame["range_profile"], [4])
                    if index == 2:
                        self.stop_source(stop, thread)
                        self.assertEqual(peer.recv(1), b"")
            self.assertEqual(server.get_runtime_health()["data_status"], "offline")


if __name__ == "__main__":
    unittest.main()
