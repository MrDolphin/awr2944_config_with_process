import asyncio
import base64
import importlib
import json
import struct
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.camera.camera_capture import CameraFrame
from sensor_pose import SensorPoseHistory
from tools.fusion.calibration import RadarCameraCalibration


class FakeCliSerial:
    def __init__(self, replies):
        self.replies = replies
        self.response = b""
        self.writes = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.response)

    def write(self, data):
        self.writes.append(data)
        self.response = self.replies.get(data, b"")
        if data in (b"\r", b"\r\n"):
            self.response = b"mmwDemo:/>"

    def read(self, count):
        data, self.response = self.response[:count], self.response[count:]
        return data

    def reset_input_buffer(self):
        self.response = b""

    def close(self):
        self.closed = True


class RadarConfigSerialTests(unittest.IsolatedAsyncioTestCase):
    async def test_capture_quick_check_in_stop_reply_and_replay_analysis(self):
        server = importlib.import_module("radar_server")
        received = asyncio.get_running_loop().create_future()
        messages = []
        profile = {
            "frame_num": 9, "points": [], "range_profile": [500, 1, 20, 3, 12, 2, 0, 0],
            "host_monotonic_s": 1.0, "host_time_s": 10.0,
        }
        config = {"name": "fixture.cfg", "sha256": "fixture", "content":
                  "profileCfg 0 77 186 7 57.14 0 0 4 1 8 13349 0 0 158\n"}
        expected_range = 2 * server.range_profile_bin_size_m(config["content"], 8)

        class FakeWebSocket:
            async def __aiter__(self):
                yield json.dumps({"type": "pointcloud_record", "action": "start", "quick_check": {
                    "truth_m": expected_range, "search_half_width_m": expected_range * 0.2,
                }})
                server._publish_radar_frame(profile)
                yield json.dumps({"type": "pointcloud_record", "action": "stop"})
                yield json.dumps({"type": "replay", "action": "analysis",
                                  "capture_id": messages[1]["capture_id"]})

            async def send(self, message):
                reply = json.loads(message)
                if reply.get("type") in ("pointcloud_record_status", "replay_analysis"):
                    messages.append(reply)
                    if reply["type"] == "replay_analysis":
                        received.set_result(reply)

        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(server, "pointcloud_recorder", server.PointCloudRecorder(directory)),
            patch.object(server, "capture_catalog", server.CaptureCatalog(directory)),
            patch.object(server, "latest_radar_frame", {"frame_num": -1}),
            patch.object(server, "radar_health", server.RadarHealthMonitor()),
            patch.dict(server.runtime_state, {"active_config": config}),
            patch.object(server, "add_live_radar_frame"),
            patch.object(server, "record_radar_camera_frame"),
            patch.object(server.logger, "disabled", True),
        ):
            task = asyncio.create_task(server.handle_client(FakeWebSocket()))
            try:
                analysis = await asyncio.wait_for(received, 2)
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
                if server.pointcloud_recorder.status()["enabled"]:
                    server.pointcloud_recorder.stop()
        started, stopped, _ = messages
        self.assertTrue(started["recording"])
        self.assertFalse(stopped["recording"])
        self.assertEqual(started["capture_id"], stopped["capture_id"])
        self.assertEqual(stopped["capture_id"], Path(stopped["path"]).name)
        self.assertEqual(stopped["frames"], 1)
        self.assertEqual(stopped["dropped_frames"], 0)
        self.assertIsNone(stopped["writer_error"])
        self.assertEqual(stopped["quick_check"]["last_peak_frame_num"], 9)
        self.assertEqual(stopped["quick_check"]["mean_error_m"], 0)
        self.assertEqual(analysis["analysis"]["summary"]["quick_check"], stopped["quick_check"])
        self.assertIn("tlv2_profile", analysis["analysis"]["summary"])
        self.assertIn("point_range_buckets", analysis["analysis"]["summary"])
        self.assertIn("frame_continuity", analysis["analysis"]["summary"])
        self.assertIn("registration", analysis["analysis"]["summary"])
        self.assertIn("dropped_queues", analysis["analysis"]["summary"])

    async def test_websocket_stream_requests_compact_intensity_delta(self):
        server = importlib.import_module("radar_server")
        sent = asyncio.get_running_loop().create_future()
        stamp = server.time.monotonic()
        profile = [0, 65535, 256]
        assembler = server.LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                             mounting_roll_deg=0)
        for when, angle in ((stamp - 0.04, 0), (stamp, 6)):
            assembler.add_motor_sample(dict(query_started_monotonic_s=when,
                                            query_completed_monotonic_s=when, angle_deg=angle))
        assembler.add_frame(dict(frame_num=42, host_monotonic_s=stamp - 0.02,
                                 points=[], range_profile=profile))

        class FakeWebSocket:
            def __aiter__(self):
                return self

            async def __anext__(self):
                raise StopAsyncIteration

            async def send(self, message):
                if not sent.done():
                    sent.set_result(json.loads(message))

        with (
            patch.object(server, "latest_radar_frame", {"frame_num": 42, "points": []}),
            patch.object(server, "gimbal_scan", dict(server.gimbal_scan, enabled=False)),
            patch.object(server, "live_scan_assembler", assembler),
            patch.object(server, "get_live_profile_delta", wraps=server.get_live_profile_delta) as delta,
            patch.object(server, "websockets", types.SimpleNamespace(
                exceptions=types.SimpleNamespace(ConnectionClosed=RuntimeError),
            )),
            patch.object(server.logger, "disabled", True),
        ):
            task = asyncio.create_task(server.handle_client(FakeWebSocket()))
            try:
                frame = await asyncio.wait_for(sent, timeout=2)
            finally:
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
        delta.assert_called_once_with(None, 0, compact=True)
        batch = frame["gimbal_scan"]["intensity_ppi"]
        self.assertEqual(batch["encoding"], "u16le_b64_v1")
        spoke, = batch["spokes"]
        self.assertEqual(spoke["frame_num"], 42)
        self.assertNotIn("range_profile", spoke)
        self.assertEqual(struct.unpack("<3H", base64.b64decode(spoke["profile_u16le"])), tuple(profile))
        with patch.object(server, "live_scan_assembler", None):
            disabled = server.get_live_profile_delta(None, 0, compact=True)
            self.assertEqual(disabled["state"], "disabled")
            self.assertEqual(disabled["encoding"], "u16le_b64_v1")
            self.assertNotIn("encoding", server.get_live_profile_delta(None, 0))

    async def apply_config(self, commands, replies, *, experimental_clock=False):
        server = importlib.import_module("radar_server")
        port = FakeCliSerial(replies)
        original_config = {
            "name": "old.cfg",
            "sha256": "old",
            "content": "dfeDataOutputMode 1\nframeCfg 0 0 16 0 656 10 1 0\nsensorStart\n",
        }
        registration_config = dict(server.gimbal_scan["config"], live_registration_enabled=True)
        status = asyncio.get_running_loop().create_future()
        now = 0.0

        def advance(seconds):
            nonlocal now
            now += seconds

        class FakeWebSocket:
            async def __aiter__(self):
                yield json.dumps({
                    "type": "apply_config", "filename": "dock.cfg", "content": "\n".join(commands),
                })

            async def send(self, message):
                response = json.loads(message)
                if response["type"] == "apply_status":
                    status.set_result(response)

        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(server, "config_manager", server.RadarConfigManager(directory)),
            patch.object(server, "runtime_state", {"cfg_port": "fake", "active_config": original_config}),
            patch.object(server, "latest_radar_frame", {"frame_num": -1}),
            patch.object(server, "global_cold_boot", True),
            patch.object(server, "gimbal_scan", {"enabled": False}),
            patch.object(server, "_experimental_frame_clock_enabled", return_value=experimental_clock),
            patch.object(server, "live_scan_assembler", None),
            patch.object(server, "websockets", types.SimpleNamespace(
                exceptions=types.SimpleNamespace(ConnectionClosed=RuntimeError),
            )),
            patch.object(server.logger, "disabled", True),
            patch.object(server.serial, "Serial", return_value=port),
            patch.object(server, "time", types.SimpleNamespace(time=lambda: now, sleep=advance)),
        ):
            task = asyncio.create_task(server.handle_client(FakeWebSocket()))
            try:
                response = await asyncio.wait_for(status, timeout=2)
            finally:
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            active_config = server.runtime_state["active_config"]
            if experimental_clock and not response["success"]:
                with self.assertRaisesRegex(ValueError, "last CFG apply failed"):
                    server.configure_live_scan(registration_config)

        self.assertTrue(port.closed)
        self.assertEqual(port.writes[:4], [b"sensorStop\r", b"resetDevice\r", b"\r", b"\r\n"])
        return response, active_config, original_config, port.writes[4:]

    async def test_cfg_error_blocks_later_commands_and_keeps_active_config(self):
        commands = ["flushCfg", "channelCfg 15 1 0", "sensorStart"]
        for error_reply in (b"Error: bad configuration\r\nmmwDemo:/>", b"eRrOr: bad configuration\r\n"):
            for experimental_clock in (False, True):
                with self.subTest(error_reply=error_reply, experimental_clock=experimental_clock):
                    response, active, original, writes = await self.apply_config(
                        commands, {b"flushCfg\r": b"Done\r\nmmwDemo:/>", b"channelCfg 15 1 0\r": error_reply},
                        experimental_clock=experimental_clock,
                    )
                    self.assertEqual(writes, [b"flushCfg\r", b"channelCfg 15 1 0\r"])
                    self.assertFalse(response["success"])
                    self.assertNotIn("active_config", response)
                    self.assertIn("channelCfg 15 1 0", response["message"])
                    self.assertIn(error_reply.decode().replace("\r\n", " ").strip(), response["message"])
                    self.assertIs(active, original)

    async def test_cfg_fifth_silent_command_blocks_later_commands(self):
        commands = [f"cmd{i}" for i in range(1, 8)]
        response, active, original, writes = await self.apply_config(commands, {})

        self.assertEqual(writes, [f"cmd{i}\r".encode() for i in range(1, 6)])
        self.assertFalse(response["success"])
        self.assertNotIn("active_config", response)
        self.assertIn("cmd5", response["message"])
        self.assertIn("连续 5 条指令无响应", response["message"])
        self.assertIs(active, original)

    async def test_sensor_start_requires_confirmation_and_rejects_firmware_exception(self):
        for start_reply, reason in ((b"sensorStart Exception: ./mss/mmw_cli.c, line 295.\r\n", "Exception"),
                                    (b"sensorStart\r\n", "确认"), (b"", "确认")):
            with self.subTest(start_reply=start_reply):
                response, active, original, writes = await self.apply_config(
                    ["flushCfg", "sensorStart"], {
                        b"flushCfg\r": b"Done\r\nmmwDemo:/>", b"sensorStart\r": start_reply,
                    },
                )
                self.assertEqual(writes, [b"flushCfg\r", b"sensorStart\r"])
                self.assertFalse(response["success"])
                self.assertIn(reason, response["message"])
                self.assertIs(active, original)

    async def test_cfg_partial_reply_resets_silence_and_normal_replies_succeed(self):
        commands = [f"cmd{i}" for i in range(1, 11)]
        response, active, _, writes = await self.apply_config(
            commands, {b"cmd5\r": b"Done\r\n", b"cmd10\r": b"Done\r\nmmwDemo:/>"},
        )

        self.assertEqual(writes, [f"{command}\r".encode() for command in commands])
        self.assertTrue(response["success"])
        self.assertEqual(active["name"], "dock.cfg")


class RadarSerialIntegrationTests(unittest.TestCase):
    def test_auto_detected_xds_link_follows_the_same_interface_after_reenumeration(self):
        server = importlib.import_module("radar_server")
        cli_link = Path("/dev/serial/by-id/usb-Texas_Instruments_XDS110_fixture-if00")
        data_link = Path("/dev/serial/by-id/usb-Texas_Instruments_XDS110_fixture-if03")
        ports = {cli_link: "/dev/ttyACM0", data_link: "/dev/ttyACM3"}
        args = types.SimpleNamespace(cfg_port="", data_port="", qd4310_port="", baud=3125000)
        with (
            patch.object(server, "auto_detect_ports", return_value=("/dev/ttyACM0", "/dev/ttyACM3")),
            patch.object(server, "list_radar_acm_ports", return_value=list(ports.values())),
            patch.object(server, "list_qdrive_ports", return_value=[]),
            patch.object(server.Path, "glob", return_value=[cli_link, data_link]),
            patch.object(server.os.path, "realpath", side_effect=lambda path: ports.get(path, path)),
            patch.object(server.os.path, "exists", return_value=True),
            patch.object(server.serial, "Serial") as serial_open,
            patch.dict(server.runtime_state),
        ):
            server._prepare_serial_radar_ports(args)
            self.assertEqual((args.cfg_port, args.data_port), (str(cli_link), str(data_link)))
            self.assertEqual(serial_open.call_args.args[0], str(data_link))
            self.assertEqual(server.runtime_state["data_port"], str(data_link))

    def test_live_heading_entry_is_opt_in_and_records_deferred_registration(self):
        server = importlib.import_module("radar_server")
        defaults = server.gimbal_scan["config"]
        self.assertIs(defaults["registration_heading_compensation_enabled"], False)
        config = dict(defaults, live_registration_enabled=True,
                      registration_heading_compensation_enabled=True,
                      registration_heading_max_gap_s=0.12,
                      registration_heading_max_step_deg=10.0)
        with patch.object(server, "live_scan_assembler", None), \
                patch.object(server.pointcloud_recorder, "record_registration_event") as record:
            server.configure_live_scan(config)
            server.add_live_heading_sample({"host_monotonic_s": 1.0, "heading_deg": 24})
            server.add_live_radar_frame({"frame_num": 11, "host_monotonic_s": 1.01, "points": []})
            for stamp, angle in ((1.0, 20), (1.02, 26)):
                server.add_live_motor_sample({"query_started_monotonic_s": stamp,
                                              "query_completed_monotonic_s": stamp, "angle_deg": angle})
            record.assert_not_called()
            server.add_live_heading_sample({"host_monotonic_s": 1.02, "heading_deg": 20})
            event = record.call_args.args[0]
            self.assertTrue(event["pose_compensated"])
            self.assertAlmostEqual(event["yaw_deg"], 45.0)

            record.reset_mock()
            server.add_live_radar_frame({"frame_num": 12, "host_monotonic_s": 1.03, "points": []})
            server.add_live_motor_sample({"query_started_monotonic_s": 1.04,
                                          "query_completed_monotonic_s": 1.04, "angle_deg": 30})
            with patch.object(server.time, "monotonic", return_value=1.16):
                server.get_live_scan_snapshot()
            self.assertEqual(record.call_args.args[0]["status"], "heading_stale")

    @staticmethod
    def packet(frame_num, payload=b"", *, tlv_count=0, object_count=0, declared_length=None):
        return struct.pack(
            "<8sIIIIIIII", b"\x02\x01\x04\x03\x06\x05\x08\x07",
            0, 40 + len(payload) if declared_length is None else declared_length,
            0, frame_num, 1234, object_count, tlv_count, 0,
        ) + payload

    def run_stream(self, *chunks, forward_live=False):
        server = importlib.import_module("radar_server")
        stop_event = threading.Event()
        pending = list(chunks)
        initial = {"frame_num": 41}
        monitor = server.RadarHealthMonitor()

        class FakeSerial:
            @property
            def in_waiting(self):
                return len(pending[0]) if pending else 0

            def read(self, _count):
                data = pending.pop(0)
                if not pending:
                    stop_event.set()
                return data

            def reset_input_buffer(self):
                pass

            def close(self):
                pass

        with (
            patch.object(server.serial, "Serial", return_value=FakeSerial()),
            patch.object(server, "radar_health", monitor),
            patch.object(server, "latest_radar_frame", initial),
            patch.object(server, "add_live_radar_frame",
                         wraps=server.add_live_radar_frame if forward_live else None) as live,
            patch.object(server, "record_pointcloud_frame") as points,
            patch.object(server, "record_radar_camera_frame") as camera,
            patch.object(server.logger, "disabled", True),
        ):
            server.radar_serial_thread("fake", 3125000, stop_event=stop_event)
            return server.latest_radar_frame, monitor.snapshot(), live, points, camera

    def test_empty_packet_is_forwarded_with_header_time_and_raw_bytes(self):
        packet = self.packet(42)
        frame, health, live, points, camera = self.run_stream(packet)

        points.assert_called_once_with(frame, packet)
        live.assert_called_once_with(frame)
        camera.assert_called_once()
        self.assertEqual(camera.call_args.args[0]["frame_num"], 42)
        self.assertEqual(health["frames_parsed"], 1)
        self.assertEqual(frame["frame_num"], 42)
        self.assertEqual(frame["device_time_cpu_cycles"], 1234)
        self.assertEqual(frame["detected_object_count"], 0)
        self.assertEqual(frame["points"], [])

    def test_packet_cpu_cycles_and_rf_settings_reach_live_recording_and_spokes(self):
        server = importlib.import_module("radar_server")
        mode = "device_cpu_cycles_linear_regression"
        options = dict(server.gimbal_scan["config"], live_registration_enabled=True,
                       registration_clock_mode=mode, registration_rf_latency_s=0.055,
                       registration_rf_time_calibrated=True)
        stamp = server.time.monotonic()
        bins = [0, 65535] + list(range(50000, 50510))
        payload = struct.pack("<II512H", 2, 1024, *bins)
        with patch.object(server, "live_scan_assembler", None), \
                patch.object(server.pointcloud_recorder, "record_registration_event") as record, \
                patch.object(server.pointcloud_recorder, "start", return_value="fixture") as start, \
                patch.object(server.logger, "disabled", True):
            server.configure_live_scan(options)
            for seconds, angle in ((-0.08, 1), (-0.04, 4), (-0.02, 6)):
                server.add_live_motor_sample(dict(query_started_monotonic_s=stamp + seconds,
                                                  query_completed_monotonic_s=stamp + seconds,
                                                  angle_deg=angle))
            frame, *_ = self.run_stream(self.packet(42, payload, tlv_count=1), forward_live=True)
            self.assertEqual(frame["device_time_cpu_cycles"], 1234)
            event = record.call_args.args[0]
            self.assertEqual(event["status"], "registered")
            self.assertAlmostEqual(event["registration_monotonic_s"],
                                   frame["host_monotonic_s"] - 0.055)
            legacy_delta = server.get_live_profile_delta(None, 0)
            profile, = legacy_delta["spokes"]
            compact_delta = server.get_live_profile_delta(None, 0, compact=True)
            self.assertNotIn("encoding", legacy_delta)
            self.assertEqual(compact_delta["encoding"], "u16le_b64_v1")
            self.assertLess(len(json.dumps(compact_delta)), len(json.dumps(legacy_delta)) * 0.5)
            compact_profile, = compact_delta["spokes"]
            encoded = compact_profile.pop("profile_u16le")
            self.assertNotIn("range_profile", compact_profile)
            self.assertEqual(base64.b64decode(encoded, validate=True), payload[8:])
            self.assertEqual(compact_profile, {key: value for key, value in profile.items()
                                               if key != "range_profile"})
            self.assertEqual(server.get_live_profile_delta(None, 0, compact=False), legacy_delta)
            with patch.dict(server.gimbal_scan, {"config": options}):
                server.start_pointcloud_recording()
            for row in (event, profile, server.get_live_scan_snapshot(),
                        start.call_args.kwargs["registration"]):
                self.assertEqual(row["time_basis"], mode)
                self.assertEqual(row["rf_latency_s"], 0.055)
                self.assertIs(row["rf_time_calibrated"], True)

    def test_parser_rejects_invalid_packet_headers(self):
        server = importlib.import_module("radar_server")
        packet = self.packet(42)
        for raw, reason in (
            (packet[:39], "truncated radar packet header"),
            (b"\x00" * 8 + packet[8:], "invalid radar packet magic"),
            (self.packet(42, declared_length=64), "frame 42.*declared 64 bytes, received 40"),
        ):
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    server.parse_radar_packet(raw)

    def test_padded_tlv_frame_decodes_point_profile_and_side_info(self):
        tlvs = (
            struct.pack("<IIffff", 1, 16, 1.0, 2.0, 3.0, -0.5)
            + struct.pack("<IIHH", 2, 4, 10, 20)
            + struct.pack("<IIhh", 7, 4, 123, -45)
        )
        unpadded = self.packet(42, tlvs, tlv_count=3, object_count=1)
        packet = self.packet(42, tlvs + bytes(-len(unpadded) % 32), tlv_count=3, object_count=1)
        frame, health, live, points, camera = self.run_stream(packet)

        points.assert_called_once_with(frame, packet)
        live.assert_called_once_with(frame)
        camera.assert_called_once()
        self.assertEqual(health["frames_parsed"], 1)
        self.assertEqual(health["malformed_packets"], 0)
        self.assertEqual(frame["tlv_types"], [1, 2, 7])
        self.assertEqual(frame["range_profile"], [10, 20])
        self.assertEqual(frame["points"], [
            {"x": 1.0, "y": 2.0, "z": 3.0, "v": -0.5, "snr": 12.3, "noise": -4.5},
        ])
        self.assertEqual(frame["side_info_count"], 1)
        self.assertTrue(frame["has_side_info"])

    def test_malformed_tlvs_are_counted_and_never_published(self):
        first_tlv = struct.pack("<IIffff", 1, 16, 1.0, 2.0, 3.0, 0.0)
        for bad_tlv, reason in (
            (struct.pack("<I", 2), "truncated TLV header (type 2)"),
            (struct.pack("<IIH", 2, 4, 1), "truncated TLV payload"),
            (struct.pack("<II", 1, 15) + bytes(15), "type 1 length 15"),
            (struct.pack("<II", 2, 3) + bytes(3), "type 2 length 3"),
            (struct.pack("<II", 7, 2) + bytes(2), "type 7 length 2"),
        ):
            with self.subTest(reason=reason):
                packet = self.packet(42, first_tlv + bad_tlv, tlv_count=2, object_count=1)
                frame, health, live, points, camera = self.run_stream(packet)

                self.assertEqual(frame, {"frame_num": 41})
                self.assertEqual(health["frames_parsed"], 0)
                self.assertEqual(health["malformed_packets"], 1)
                self.assertEqual(health["parser_errors"], 1)
                self.assertIsNone(health["last_frame_num"])
                self.assertIn("frame 42 TLV 1", health["last_error"])
                self.assertIn(reason, health["last_error"])
                self.assertIn("packet byte", health["last_error"])
                live.assert_not_called()
                points.assert_not_called()
                camera.assert_not_called()

    def test_recovers_frame_38315_from_declared_span_of_truncated_frame_38314(self):
        valid_tlv = struct.pack("<IIffff", 1, 16, 1.0, 2.0, 3.0, 0.0)
        truncated_tlv = struct.pack("<IIH", 2, 256, 10)
        broken = self.packet(38314, valid_tlv + truncated_tlv, tlv_count=2, declared_length=128)
        profile = struct.pack("<II2H", 2, 4, 10, 20)
        good = self.packet(38315, profile + bytes(12), tlv_count=1)
        self.assertLess(len(broken), 128)
        self.assertGreaterEqual(len(broken + good), 128)
        frame, health, live, points, camera = self.run_stream(broken, good)

        self.assertEqual(frame["frame_num"], 38315)
        self.assertEqual(frame["range_profile"], [10, 20])
        self.assertEqual(health["last_frame_num"], 38315)
        self.assertEqual(health["frames_parsed"], 1)
        self.assertEqual(health["malformed_packets"], 1)
        live.assert_called_once_with(frame)
        points.assert_called_once_with(frame, good)
        camera.assert_called_once()
        self.assertEqual(camera.call_args.args[0]["frame_num"], 38315)


class CameraServiceLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.server = importlib.import_module("radar_server")
        self.server.stop_camera_services()
        self.server.camera_services.update({"public_base_url": "", "last_error": ""})

    def tearDown(self):
        self.server.stop_camera_services()

    def test_intensity_tracks_share_point_gates_and_use_the_correct_scan_coordinates(self):
        from dataclasses import replace
        from polar_target_tracker import PolarTrack

        track = PolarTrack(track_id=3, status="confirmed", units="m", x=-1, y=4,
                           vx=0, vy=2, range_val=4.1, range_m=4.1, azimuth_deg=14,
                           speed=2, heading_deg=0, peak_scr_db=11, area_m2=0.5,
                           cell_count=5, hits=3, age=3, missed=0, hit_history=(True,) * 3,
                           range_min_bin=3, range_max_bin=5, azimuth_start_deg=13,
                           azimuth_span_deg=2, trail=())
        calibration = RadarCameraCalibration(
            64, 48, 40.0, 40.0, 32.0, 24.0, (0, 0, 0, 0, 0),
            ((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, 0, 0), "fixed_camera", 1.0,
        )
        pose = {"status": "fresh", "yaw_deg": 90, "pitch_deg": 0, "roll_deg": 0, "pose_age_ms": 10}
        frame = {"points": [{"x": 4, "y": 0, "z": 0}], "camera_sync": {"status": "matched"},
                 "sensor_pose": pose, "intensity_tracks": [track]}
        project = self.server.camera_projection_metadata
        with patch.object(self.server, "active_camera_calibration", None):
            self.assertEqual(project(frame)["reason"], "calibration_not_loaded")
            self.assertEqual(project(frame)["tracks"], [])
        with patch.object(self.server, "active_camera_calibration", calibration):
            valid = project(frame, intensity_tracks=[track, replace(track, status="tentative").to_dict(),
                                                     replace(track, units="bin"), replace(track, x=float("inf"))])
            self.assertEqual((valid["input_tracks"], valid["skipped_tracks"]), (4, 3))
            self.assertEqual(len(valid["points"]), 1)
            self.assertEqual(valid["tracks"], [{"track_id": 3, "u": 22.0, "v": 24.0, "depth_m": 4.0,
                                                "range_m": 4.1, "azimuth_deg": 14, "speed_mps": 2,
                                                "peak_scr_db": 11, "area_m2": 0.5, "elevation_assumed_m": 0.0,
                                                "source": "polar_intensity_track"}])
            self.assertEqual(project(frame, intensity_tracks=[])["tracks"], [])
            for options, reason in (({"camera_sync": {"status": "stale"}}, "camera_sync_not_matched"),
                                    ({"sensor_pose": dict(pose, pose_age_ms=101)}, "fixed_camera_pose_stale")):
                rejected = project(dict(frame, **options))
                self.assertEqual((rejected["reason"], rejected["points"], rejected["tracks"]), (reason, [], []))
            with patch.dict(self.server.camera_services, {"config": types.SimpleNamespace(width=128, height=48)}):
                rejected = project(frame)
                self.assertEqual((rejected["reason"], rejected["points"], rejected["tracks"]),
                                 ("camera_image_size_mismatch", [], []))
            world = dict(frame, pose_compensated=True, intensity_tracks=[replace(track, x=-4, y=-1).to_dict()])
            self.assertEqual(project(world)["tracks"], [])
            self.assertEqual(project(dict(world, heading_deg=90, heading_status="stale"))["tracks"], [])
            self.assertAlmostEqual(project(dict(world, heading_deg=90))["tracks"][0]["u"], 22.0)

        with patch.object(self.server, "active_camera_calibration", replace(calibration, mount_mode="co_rotating")):
            body = dict(frame, intensity_tracks=[replace(track, x=-4, y=1)])
            self.assertAlmostEqual(project(body)["tracks"][0]["u"], 42.0)
            self.assertEqual(project(dict(body, sensor_pose=None))["tracks"], [])
            self.assertEqual(project(dict(body, sensor_pose=dict(pose, yaw_deg=float("nan"))))["tracks"], [])
            world = dict(frame, heading_deg=90, pose_compensated=True,
                         intensity_tracks=[replace(track, x=-1, y=-4)])
            self.assertAlmostEqual(project(world)["tracks"][0]["u"], 42.0)

    def test_measured_pose_metadata_uses_receive_time_and_stale_threshold(self):
        self.server.sensor_pose_history = SensorPoseHistory()
        self.server.sensor_pose_history.append(
            self.server.SensorPose(1_000_000_000, 12.3, -1.4, 0.0, "encoder")
        )

        fresh = self.server.sensor_pose_metadata(1.040)
        stale = self.server.sensor_pose_metadata(1.051)

        self.assertEqual(fresh["status"], "fresh")
        self.assertEqual(fresh["yaw_deg"], 12.3)
        self.assertEqual(fresh["source"], "encoder")
        self.assertEqual(stale["status"], "stale")

    def test_projection_requires_matched_camera_and_fresh_pose_then_clips_points(self):
        self.server.active_camera_calibration = RadarCameraCalibration(
            1280, 720, 800.0, 800.0, 640.0, 360.0, (0, 0, 0, 0, 0),
            ((1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0), "fixed_camera", 1.0,
        )
        self.server.active_calibration_id = "sha256:test"
        frame = {"points": [{"x": 0, "y": 0, "z": 5, "v": 0.12, "snr": 12}, {"x": 100, "y": 0, "z": 1}],
                 "camera_sync": {"status": "matched"},
                 "sensor_pose": {"status": "fresh", "yaw_deg": 0, "pitch_deg": 0, "roll_deg": 0, "pose_age_ms": 10}}
        valid = self.server.camera_projection_metadata(frame)
        self.assertEqual(valid["status"], "valid")
        self.assertEqual(valid["calibration_id"], "sha256:test")
        self.assertEqual(len(valid["points"]), 1)
        self.assertEqual(valid["points"][0]["velocity_mps"], 0.12)
        frame["sensor_pose"]["pose_age_ms"] = 101
        self.assertEqual(self.server.camera_projection_metadata(frame)["status"], "suppressed")
        frame["sensor_pose"]["pose_age_ms"] = 10; frame["camera_sync"]["status"] = "stale"
        self.assertEqual(self.server.camera_projection_metadata(frame)["reason"], "camera_sync_not_matched")

    def test_start_owns_runtime_and_http_server_then_stop_is_idempotent(self):
        events = []

        class FakeRuntime:
            def __init__(self, config, buffer):
                self.buffer = buffer

            def start(self):
                events.append("runtime.start")

            def stop(self):
                events.append("runtime.stop")

        class FakeHttpServer:
            def __init__(self, host, port, runtime, buffer):
                self.host = host
                self.port = port

            def start(self):
                events.append("http.start")

            def stop(self):
                events.append("http.stop")

        with (
            patch.object(self.server, "load_camera_config", return_value=object()),
            patch.object(self.server, "CameraRuntime", FakeRuntime),
            patch.object(self.server, "CameraHttpServer", FakeHttpServer),
        ):
            self.server.start_camera_services("camera.cfg", "127.0.0.1", 8081, "http://pi:8081")
            self.assertTrue(self.server.camera_services["enabled"])
            self.assertEqual(self.server.camera_services["public_base_url"], "http://pi:8081")
            self.server.stop_camera_services()
            self.server.stop_camera_services()

        self.assertEqual(events, ["runtime.start", "http.start", "http.stop", "runtime.stop"])

    def test_start_failure_releases_runtime_and_leaves_camera_unavailable(self):
        events = []

        class FakeRuntime:
            def __init__(self, config, buffer):
                pass

            def start(self):
                events.append("runtime.start")

            def stop(self):
                events.append("runtime.stop")

        class FailingHttpServer:
            def __init__(self, host, port, runtime, buffer):
                pass

            def start(self):
                events.append("http.start")
                raise RuntimeError("bind failed")

            def stop(self):
                events.append("http.stop")

        with (
            patch.object(self.server, "load_camera_config", return_value=object()),
            patch.object(self.server, "CameraRuntime", FakeRuntime),
            patch.object(self.server, "CameraHttpServer", FailingHttpServer),
        ):
            self.server.start_camera_services("camera.cfg", "127.0.0.1", 8081, "http://pi:8081")

        self.assertFalse(self.server.camera_services["enabled"])
        self.assertIsNone(self.server.camera_services["runtime"])
        self.assertEqual(events, ["runtime.start", "http.start", "runtime.stop"])
        self.assertEqual(self.server.camera_services["last_error"], "bind failed")

    def test_camera_enable_requires_browser_reachable_base_url(self):
        with patch.object(self.server, "load_camera_config") as load_config:
            self.server.start_camera_services("camera.cfg", "0.0.0.0", 8081, "")

        load_config.assert_not_called()
        self.assertFalse(self.server.camera_services["enabled"])
        self.assertIn("public base URL", self.server.camera_services["last_error"])

    def test_metadata_is_unavailable_until_camera_is_enabled(self):
        metadata = self.server.camera_sync_metadata(1.0)
        self.assertEqual(metadata["status"], "unavailable")
        self.assertEqual(metadata["clock_basis"], "pi_receive_monotonic")
        self.assertIsNone(metadata["frame_url"])

    def test_metadata_matches_camera_frame_with_receive_time_clock(self):
        buffer = self.server.CameraFrameBuffer()
        buffer.append(CameraFrame(3, 1_020_000_000, 1_020_000_001, 1280, 720, b"jpeg"))
        self.server.camera_services.update({
            "enabled": True,
            "buffer": buffer,
            "public_base_url": "http://pi:8081",
        })

        metadata = self.server.camera_sync_metadata(1.0)

        self.assertEqual(metadata["status"], "matched")
        self.assertEqual(metadata["frame_id"], 3)
        self.assertEqual(metadata["time_offset_ms"], 20.0)
        self.assertEqual(metadata["frame_url"], "http://pi:8081/camera/frame/3.jpg")
        self.assertEqual(metadata["clock_basis"], "pi_receive_monotonic")

    def test_keyboard_interrupt_cleanup_stops_camera_services(self):
        events = []

        class FakeRuntime:
            def stop(self):
                events.append("runtime.stop")

        class FakeHttpServer:
            def stop(self):
                events.append("http.stop")

        self.server.camera_services.update({
            "enabled": True,
            "runtime": FakeRuntime(),
            "http": FakeHttpServer(),
        })

        with (
            patch.object(self.server, "main_ws_server", new=lambda _port: object()),
            patch.object(self.server.asyncio, "run", side_effect=KeyboardInterrupt),
        ):
            self.server.run_websocket_server(8765)

        self.assertEqual(events, ["http.stop", "runtime.stop"])
        self.assertFalse(self.server.camera_services["enabled"])


if __name__ == "__main__":
    unittest.main()
