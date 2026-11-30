import importlib
import json
import logging
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch


class FakeSerialPort:
    def __init__(self):
        self.writes = []
        self.closed = False

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.closed = True


class Qd4310ProtocolTests(unittest.TestCase):
    def test_speed_limit_accepts_120_and_130_but_rejects_above_130(self):
        from qd4310_motor import validate_rpm

        self.assertEqual(validate_rpm(120), 120)
        self.assertEqual(validate_rpm(130), 130)
        with self.assertRaises(ValueError):
            validate_rpm(130.1)

    def test_direction_uses_signed_speed_without_changing_magnitude(self):
        from qd4310_motor import Qd4310Motor

        port = FakeSerialPort()
        with patch("qd4310_motor.serial.Serial", return_value=port):
            motor = Qd4310Motor("/dev/ttyUSB9")
            motor.start(2, direction="cw")
            motor.set_speed(1, direction="cw")
            motor.stop()
        self.assertEqual(port.writes[:3],
                         [b"enable\n", b"ctrl speed -2\n", b"ctrl speed -1\n"])

    def test_invalid_direction_never_opens_motor_port(self):
        from qd4310_motor import Qd4310Motor

        with patch("qd4310_motor.serial.Serial") as open_port:
            with self.assertRaises(ValueError):
                Qd4310Motor("/dev/ttyUSB9").start(1, direction="reverse\nreboot")
        open_port.assert_not_called()

    def test_status_parser_reads_real_format_as_single_turn_angle(self):
        from qd4310_motor import parse_qdrive_status

        response = (b"status\r\nMotor Status:\r\n  Status       : enabled\r\n"
                    b"  Speed        : -2.000 rpm\r\n  Angle        : 6.000 rad\r\n"
                    b"  Voltage      : 16.118 V\r\n\r\nQDrive:/$ ")
        telemetry = parse_qdrive_status(response)
        self.assertTrue(telemetry["enabled"])
        self.assertAlmostEqual(telemetry["speed_rpm"], -2)
        self.assertAlmostEqual(telemetry["angle_deg"], 343.774677, places=5)
        self.assertIsNone(parse_qdrive_status(b"ctrl speed 2\r\nSetting speed = 2 rpm"))

    def test_running_motor_queries_status_on_owned_serial_port(self):
        from qd4310_motor import Qd4310Motor

        class StatusPort(FakeSerialPort):
            def __init__(self):
                super().__init__()
                self.reply = b""

            def write(self, data):
                result = super().write(data)
                if data == b"status\n":
                    self.reply = (b"Motor Status:\r\n  Status : enabled\r\n"
                                  b"  Speed : 1.000 rpm\r\n  Angle : 0.863 rad\r\nQDrive:/$ ")
                return result

            @property
            def in_waiting(self):
                return len(self.reply)

            def read(self, amount):
                data, self.reply = self.reply[:amount], self.reply[amount:]
                return data

        port = StatusPort()
        with patch("qd4310_motor.serial.Serial", return_value=port):
            motor = Qd4310Motor("/dev/ttyUSB9")
            motor.start(1)
            telemetry = motor.read_status()
            motor.stop()
        self.assertAlmostEqual(telemetry["angle_deg"], 49.446, places=2)
        self.assertEqual(port.writes[2], b"status\n")

    def test_auto_resolves_unique_qdrive_on_each_start(self):
        from qd4310_motor import Qd4310Motor

        qdrive = lambda device, serial_number: types.SimpleNamespace(
            device=device, vid=0x0483, pid=0x5741,
            product="QDrive ComPort", description="QDrive ComPort",
            serial_number=serial_number,
        )
        xds110 = types.SimpleNamespace(
            device="/dev/ttyACM0", vid=0x0451, pid=0xBEF3,
            product="XDS110", description="XDS110", serial_number="RE450055",
        )
        motor = Qd4310Motor("auto")
        with patch("qd4310_motor.os.path.isdir", return_value=False), patch("qd4310_motor._comports", side_effect=[
            [xds110, qdrive("/dev/ttyACM1", "old")],
            [xds110, qdrive("/dev/ttyACM2", "new")],
        ]), patch("qd4310_motor.serial.Serial", side_effect=[FakeSerialPort(), FakeSerialPort()]) as open_port:
            motor.start(1)
            motor.stop()
            motor.start(1)
            motor.stop()
        self.assertEqual([call.args[0] for call in open_port.call_args_list],
                         ["/dev/ttyACM1", "/dev/ttyACM2"])

    def test_auto_fails_closed_for_zero_or_multiple_qdrives(self):
        from qd4310_motor import Qd4310Motor

        qdrive = lambda device: types.SimpleNamespace(
            device=device, vid=0x0483, pid=0x5741,
            product="QDrive ComPort", description="QDrive ComPort",
            serial_number=device,
        )
        with patch("qd4310_motor._comports", side_effect=[
            [], [qdrive("/dev/ttyACM1"), qdrive("/dev/ttyACM2")],
        ]), patch("qd4310_motor.serial.Serial") as open_port:
            with self.assertRaisesRegex(RuntimeError, "No QD4310"):
                Qd4310Motor("auto").start(1)
            with self.assertRaisesRegex(RuntimeError, "Multiple QD4310"):
                Qd4310Motor("auto").start(1)
        open_port.assert_not_called()

    def test_auto_prefers_identity_bound_linux_by_id_path(self):
        from qd4310_motor import resolve_qd4310_port

        device = types.SimpleNamespace(
            device="/dev/ttyACM2", vid=0x0483, pid=0x5741,
            product="QDrive ComPort", description="QDrive ComPort",
            serial_number="NEW",
        )
        alias = "/dev/serial/by-id/usb-STMicroelectronics_QDrive_ComPort_NEW-if00"
        with patch("qd4310_motor._comports", return_value=[device]), patch(
            "qd4310_motor.os.path.isdir", return_value=True
        ), patch("qd4310_motor.os.listdir", return_value=[alias.rsplit("/", 1)[-1]]), patch(
            "qd4310_motor.os.path.realpath", side_effect=lambda path: "/dev/ttyACM2" if path == alias else path
        ):
            self.assertEqual(resolve_qd4310_port("auto"), alias)

    def test_start_update_and_stop_use_bounded_ascii_commands(self):
        from qd4310_motor import Qd4310Motor

        port = FakeSerialPort()
        with patch("qd4310_motor.serial.Serial", return_value=port) as open_port:
            motor = Qd4310Motor("/dev/serial/by-id/qd4310-test")
            motor.start(10)
            motor.set_speed(5.5)
            motor.stop()

        open_port.assert_called_once_with(
            "/dev/serial/by-id/qd4310-test", baudrate=115200,
            timeout=0.005, write_timeout=0.5,
        )
        self.assertEqual(
            port.writes,
            [b"enable\n", b"ctrl speed 10\n", b"ctrl speed 5.5\n",
             b"ctrl speed 0\n", b"disable\n"],
        )
        self.assertTrue(port.closed)

    def test_invalid_speed_never_opens_port(self):
        from qd4310_motor import Qd4310Motor

        with patch("qd4310_motor.serial.Serial") as open_port:
            motor = Qd4310Motor("/dev/ttyUSB9")
            for value in (0, -1, 130.1, float("nan"), "1\nreset"):
                with self.assertRaises(ValueError):
                    motor.start(value)
            open_port.assert_not_called()

    def test_short_serial_write_is_not_reported_as_success(self):
        from qd4310_motor import Qd4310Motor

        port = FakeSerialPort()
        port.write = lambda data: len(data) - 1
        with patch("qd4310_motor.serial.Serial", return_value=port):
            with self.assertRaises(OSError):
                Qd4310Motor("/dev/ttyUSB9").start(1)
        self.assertTrue(port.closed)

    def test_failed_speed_command_still_attempts_both_stop_commands(self):
        from qd4310_motor import Qd4310Motor

        port = FakeSerialPort()

        def write(data):
            port.writes.append(data)
            if data in (b"ctrl speed 1\n", b"ctrl speed 0\n"):
                raise OSError("serial failure")
            return len(data)

        port.write = write
        with patch("qd4310_motor.serial.Serial", return_value=port):
            with self.assertRaises(OSError):
                Qd4310Motor("/dev/ttyUSB9").start(1)
        self.assertEqual(port.writes, [b"enable\n", b"ctrl speed 1\n",
                                       b"ctrl speed 0\n", b"disable\n"])
        self.assertTrue(port.closed)


class Qd4310ServerModeTests(unittest.TestCase):
    def _import_server(self):
        previous_serial = sys.modules.get("serial")
        previous_websockets = sys.modules.get("websockets")
        sys.modules["serial"] = types.SimpleNamespace(Serial=object, SerialException=OSError)
        sys.modules["websockets"] = types.SimpleNamespace(
            exceptions=types.SimpleNamespace(ConnectionClosed=RuntimeError)
        )
        sys.modules.pop("radar_server", None)
        with patch("logging.FileHandler", return_value=logging.NullHandler()), patch("logging.basicConfig"):
            server = importlib.import_module("radar_server")
        return server, previous_serial, previous_websockets

    def _restore_modules(self, previous_serial, previous_websockets):
        sys.modules.pop("radar_server", None)
        if previous_serial is None:
            sys.modules.pop("serial", None)
        else:
            sys.modules["serial"] = previous_serial
        if previous_websockets is None:
            sys.modules.pop("websockets", None)
        else:
            sys.modules["websockets"] = previous_websockets

    def test_usb_mode_requires_server_configured_port(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            ok, message = server.start_gimbal_scan({
                "mode": "qd4310", "rpm": 10, "qd4310_port": "/dev/ttyACM0"
            })
            self.assertFalse(ok)
            self.assertIn("port", message.lower())
            self.assertFalse(server.gimbal_scan["enabled"])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_invalid_usb_rpm_returns_error_without_starting_thread(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            server.gimbal_scan["config"]["qd4310_port"] = "/dev/ttyUSB9"
            with patch.object(server.threading, "Thread") as thread:
                ok, message = server.start_gimbal_scan({"mode": "qd4310", "rpm": "bad"})
            self.assertFalse(ok)
            self.assertIn("rpm", message.lower())
            thread.assert_not_called()
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_configured_usb_mode_selects_driver_and_updates_speed(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            server.gimbal_scan["config"]["qd4310_port"] = "/dev/serial/by-id/qd4310-test"
            created = []

            class FakeThread:
                def __init__(self, *, target, args, daemon):
                    created.append((target, args, daemon))

                def start(self):
                    pass

            with patch.object(server.threading, "Thread", FakeThread):
                ok, _message = server.start_gimbal_scan({"mode": "qd4310", "rpm": 10})
            self.assertTrue(ok)
            self.assertIs(created[0][0], server.qd4310_scan_loop)
            self.assertEqual(created[0][1][0]["qd4310_port"], "/dev/serial/by-id/qd4310-test")
            fake_motor = types.SimpleNamespace(set_speed=lambda rpm, direction="ccw": created.append((rpm, direction)))
            server.gimbal_scan["motor"] = fake_motor
            self.assertEqual(server.set_qd4310_speed(5.5), (True, "QD4310 speed updated"))
            self.assertEqual(created[-1], (5.5, "ccw"))
            self.assertEqual(server.gimbal_scan["rpm"], 5.5)
            self.assertFalse(server.set_qd4310_speed(130.1)[0])
            self.assertEqual(created[-1], (5.5, "ccw"))
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_usb_worker_stops_motor_when_stop_requested(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            stop_event = threading.Event()
            calls = []

            class FakeMotor:
                def __init__(self, port):
                    calls.append(("port", port))

                def start(self, rpm, direction="ccw"):
                    calls.append(("start", rpm, direction))
                    stop_event.set()

                def stop(self):
                    calls.append(("stop",))

            server.gimbal_scan["enabled"] = True
            with patch.object(server, "Qd4310Motor", FakeMotor):
                server.qd4310_scan_loop({"qd4310_port": "/dev/ttyUSB9", "rpm": 1}, stop_event)
            self.assertEqual(calls, [("port", "/dev/ttyUSB9"), ("start", 1, "ccw"), ("stop",)])
            self.assertFalse(server.gimbal_scan["enabled"])
            self.assertIsNone(server.gimbal_scan["motor"])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_poll_policy_defaults_to_fixed_and_can_be_explicitly_selected(self):
        server, previous_serial, previous_websockets = self._import_server()
        self.addCleanup(self._restore_modules, previous_serial, previous_websockets)
        server.gimbal_scan["config"]["qd4310_port"] = "fixture"
        self.assertEqual(server.get_gimbal_scan_status()["poll_policy"], "fixed_wait")
        with patch.dict(server.os.environ, {"RADAR_QD4310_POLL_POLICY": "invalid"}), \
                patch.object(server.threading, "Thread") as thread:
            ok, message = server.start_gimbal_scan({"mode": "qd4310", "rpm": 30})
            self.assertFalse(ok)
            self.assertIn("qd4310_poll_policy", message)
            thread.assert_not_called()
        with patch.dict(server.os.environ, {"RADAR_QD4310_POLL_POLICY": "deadline"}), \
                patch.object(server.threading, "Thread"):
            self.assertTrue(server.start_gimbal_scan({"mode": "qd4310", "rpm": 30})[0])
        self.assertEqual(server.get_gimbal_scan_status()["poll_policy"], "deadline")
        server.gimbal_scan["enabled"] = False
        with patch.dict(server.os.environ, {"RADAR_QD4310_POLL_POLICY": "deadline"}), \
                patch.object(server.threading, "Thread"):
            self.assertTrue(server.start_gimbal_scan({
                "mode": "qd4310", "rpm": 30, "qd4310_poll_policy": "fixed_wait",
            })[0])
        self.assertEqual(server.get_gimbal_scan_status()["poll_policy"], "fixed_wait")

    def test_worker_waits_on_the_grid_and_uses_updated_speed(self):
        server, previous_serial, previous_websockets = self._import_server()
        self.addCleanup(self._restore_modules, previous_serial, previous_websockets)
        for policy, registration, expected in (
            ("deadline", True, [0.009, 0.008722222]),
            ("fixed_wait", True, [0.02, 0.02]),
            ("deadline", False, [0.2, 0.2]),
        ):
            with self.subTest(policy=policy, registration=registration):
                config = dict(server.gimbal_scan["config"], mode="qd4310", rpm=30,
                              qd4310_port="fixture", qd4310_poll_policy=policy,
                              live_registration_enabled=registration)
                clock_ns = 0
                waits = []
                stop = threading.Event()

                def read_status():
                    nonlocal clock_ns
                    clock_ns += (31 if not waits else 1) * 1_000_000
                    if waits:
                        self.assertTrue(server.set_qd4310_speed(120)[0])
                    return None

                def wait(seconds):
                    nonlocal clock_ns
                    waits.append(seconds)
                    clock_ns += round(seconds * 1e9)
                    if len(waits) == 2:
                        stop.set()

                motor = types.SimpleNamespace(start=lambda *_: None, stop=lambda: None,
                                              set_speed=lambda *_: None, read_status_timed=read_status)
                server.gimbal_scan.update(enabled=True, config=config, rpm=30)
                with patch.object(server, "Qd4310Motor", return_value=motor), \
                        patch.object(server.time, "monotonic_ns", side_effect=lambda: clock_ns), \
                        patch.object(stop, "wait", side_effect=wait):
                    server.qd4310_scan_loop(config, stop)
                self.assertEqual(len(waits), 2)
                for actual, target in zip(waits, expected):
                    self.assertAlmostEqual(actual, target, places=9)
                self.assertEqual(server.get_gimbal_scan_status()["poll_skipped_slots"],
                                 int(policy == "deadline" and registration))

    def test_qdrive_direction_is_explicit_and_cannot_reverse_while_running(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            server.gimbal_scan["config"]["qd4310_port"] = "auto"
            with patch.object(server.threading, "Thread") as thread:
                ok, message = server.start_gimbal_scan({"mode": "qd4310", "rpm": 2, "direction": "sideways"})
            self.assertFalse(ok)
            self.assertIn("direction", message.lower())
            thread.assert_not_called()
            with patch.object(server.threading, "Thread"):
                ok, _ = server.start_gimbal_scan({"mode": "qd4310", "rpm": 2, "direction": "cw"})
            self.assertTrue(ok)
            self.assertEqual(server.gimbal_scan["direction"], "cw")
            motor = types.SimpleNamespace(set_speed=lambda *args: self.fail("motor must not reverse"))
            server.gimbal_scan["motor"] = motor
            ok, message = server.set_qd4310_speed(2, "ccw")
            self.assertFalse(ok)
            self.assertIn("stop", message.lower())
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_motor_encoder_angle_is_fresh_telemetry_not_radar_yaw(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            stop_event = threading.Event()

            class FakeMotor:
                def __init__(self, port):
                    pass

                def start(self, rpm, direction="ccw"):
                    pass

                def read_status_timed(self):
                    stop_event.set()
                    now = time.monotonic()
                    return {"angle_deg": 49.446, "speed_rpm": 1.0, "enabled": True,
                            "query_started_monotonic_s": now,
                            "query_completed_monotonic_s": now}

                def stop(self):
                    pass

            server.gimbal_scan.update({"enabled": True, "yaw_actual_deg": 0.0})
            server.gimbal_scan["config"]["mode"] = "qd4310"
            timeout = threading.Timer(0.5, stop_event.set)
            timeout.start()
            try:
                with patch.object(server, "Qd4310Motor", FakeMotor):
                    server.qd4310_scan_loop({"qd4310_port": "auto", "rpm": 1, "direction": "ccw"}, stop_event)
            finally:
                timeout.cancel()
            # Stopped samples are retained for diagnostics, never represented as fresh yaw.
            self.assertAlmostEqual(server.gimbal_scan["motor_angle_deg"], 49.446)
            self.assertEqual(server.gimbal_scan["yaw_actual_deg"], 0.0)
            self.assertIsNone(server.get_gimbal_scan_status()["motor_angle_deg"])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_timed_motor_sample_is_forwarded_to_explicit_recording(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            stop_event = threading.Event()
            sample = {
                "angle_deg": 12.0, "speed_rpm": 30.0, "enabled": True,
                "query_started_monotonic_s": 1.0,
                "query_completed_monotonic_s": 1.01,
            }

            class FakeMotor:
                def __init__(self, port):
                    pass

                def start(self, rpm, direction):
                    pass

                def read_status_timed(self):
                    stop_event.set()
                    return sample

                def stop(self):
                    pass

            with patch.object(server, "Qd4310Motor", FakeMotor), patch.object(
                server.pointcloud_recorder, "record_motor_sample", return_value=True
            ) as record:
                server.qd4310_scan_loop(
                    {"qd4310_port": "auto", "rpm": 30, "direction": "ccw"}, stop_event
                )
            record.assert_called_once_with(sample)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_qd_loop_rejects_registration_direction_opposite_to_encoder_trend(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            stop_event = threading.Event()
            samples = iter([
                {"angle_deg": 10.0, "speed_rpm": 30.0, "enabled": True,
                 "query_started_monotonic_s": 1.0, "query_completed_monotonic_s": 1.01},
                {"angle_deg": 7.0, "speed_rpm": 30.0, "enabled": True,
                 "query_started_monotonic_s": 1.02, "query_completed_monotonic_s": 1.03},
            ])

            class FakeMotor:
                def start(self, rpm, direction):
                    pass

                def read_status_timed(self):
                    sample = next(samples)
                    if sample["angle_deg"] == 7.0:
                        stop_event.set()
                    return sample

                def stop(self):
                    pass

            config = dict(server.gimbal_scan["config"])
            config.update({
                "qd4310_port": "auto", "rpm": 30, "direction": "cw",
                "live_registration_enabled": True, "registration_direction": 1,
            })
            with patch.object(server, "Qd4310Motor", return_value=FakeMotor()):
                server.qd4310_scan_loop(config, stop_event)

            self.assertEqual(server.gimbal_scan["status"], "error")
            self.assertEqual(server.gimbal_scan["encoder_direction_detected"], -1)
            self.assertFalse(server.gimbal_scan["encoder_direction_verified"])
            self.assertIn("expected +1", server.gimbal_scan["last_error"])
            self.assertIsNone(server.live_scan_assembler)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_qd_loop_enables_registration_only_after_encoder_trend_matches(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            stop_event = threading.Event()
            samples = iter([
                {"angle_deg": 358.0, "speed_rpm": 30.0, "enabled": True,
                 "query_started_monotonic_s": 1.0, "query_completed_monotonic_s": 1.01},
                {"angle_deg": 1.0, "speed_rpm": 30.0, "enabled": True,
                 "query_started_monotonic_s": 1.02, "query_completed_monotonic_s": 1.03},
            ])

            class FakeMotor:
                def start(self, rpm, direction):
                    pass

                def read_status_timed(self):
                    sample = next(samples)
                    if sample["angle_deg"] == 1.0:
                        stop_event.set()
                    return sample

                def stop(self):
                    pass

            config = dict(server.gimbal_scan["config"])
            config.update({
                "qd4310_port": "auto", "rpm": 30, "direction": "ccw",
                "live_registration_enabled": True, "registration_direction": 1,
                "encoder_direction_detected": None,
                "encoder_direction_verified": False,
                "encoder_direction_observed_travel_deg": 0.0,
            })
            with patch.object(server, "Qd4310Motor", return_value=FakeMotor()):
                server.qd4310_scan_loop(config, stop_event)

            self.assertEqual(server.gimbal_scan["encoder_direction_detected"], 1)
            self.assertTrue(server.gimbal_scan["encoder_direction_verified"])
            self.assertAlmostEqual(server.gimbal_scan["encoder_direction_observed_travel_deg"], 3.0)
            self.assertIsNotNone(server.live_scan_assembler)
            self.assertEqual(server.gimbal_scan["last_error"], "")
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_idle_recording_uses_requested_roll_without_starting_motor(self):
        server, old_serial, old_websockets = self._import_server()
        try:
            with patch.object(server.pointcloud_recorder, "start", return_value="capture-test") as start, \
                    patch.object(server.pointcloud_recorder, "record_registration_event", return_value=True) as record, \
                    patch.object(server.threading, "Thread") as thread:
                server.start_pointcloud_recording({
                    "enabled": True, "direction": 1, "zero_deg": 0,
                    "mounting_yaw_deg": 0, "mounting_roll_deg": 90,
                })
                for frame_num in range(20):
                    server.add_live_radar_frame({
                        "frame_num": frame_num, "host_monotonic_s": 1.02 + frame_num * 0.1,
                        "points": [{"x": 0.1, "y": 1.5, "z": -0.3}],
                    })
            self.assertEqual(start.call_args.kwargs["registration"]["mounting_roll_deg"], 90)
            self.assertIn("encoder_direction_verified", start.call_args.kwargs["registration"])
            self.assertIn("encoder_direction_detected", start.call_args.kwargs["registration"])
            self.assertIn("motor_direction", start.call_args.kwargs["registration"])
            self.assertEqual(record.call_args.args[0]["registration_mounting_roll_deg"], 90)
            self.assertNotEqual(record.call_args.args[0]["status"], "registered")
            thread.assert_not_called()
        finally:
            self._restore_modules(old_serial, old_websockets)

    def test_recording_rejects_calibration_change_during_active_scan(self):
        server, old_serial, old_websockets = self._import_server()
        try:
            server.gimbal_scan["enabled"] = True
            server.gimbal_scan["config"]["live_registration_enabled"] = True
            with patch.object(server.pointcloud_recorder, "start") as start:
                with self.assertRaisesRegex(ValueError, "differs from active motor scan"):
                    server.start_pointcloud_recording({
                        "enabled": True, "direction": 1, "zero_deg": 0,
                        "mounting_yaw_deg": 0, "mounting_roll_deg": 90,
                    })
            start.assert_not_called()
        finally:
            self._restore_modules(old_serial, old_websockets)

    def test_idle_recording_rejects_nonfinite_roll_without_mutating_config(self):
        server, old_serial, old_websockets = self._import_server()
        try:
            with patch.object(server.pointcloud_recorder, "start") as start:
                with self.assertRaisesRegex(ValueError, "must be finite"):
                    server.start_pointcloud_recording({
                        "enabled": True, "direction": 1, "zero_deg": 0,
                        "mounting_yaw_deg": 0, "mounting_roll_deg": float("nan"),
                    })
            start.assert_not_called()
            self.assertEqual(server.gimbal_scan["config"]["registration_mounting_roll_deg"], 0)
        finally:
            self._restore_modules(old_serial, old_websockets)

    def test_actual_map_reset_is_persisted_once_without_polluting_frame_events(self):
        from radar_runtime import PointCloudRecorder

        server, previous_serial, previous_websockets = self._import_server()
        try:
            with tempfile.TemporaryDirectory() as directory:
                recorder = PointCloudRecorder(directory)
                with patch.object(server, "pointcloud_recorder", recorder):
                    server.live_scan_assembler = server.LiveScanAssembler(
                        direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0)
                    capture = Path(recorder.start())
                    try:
                        server.add_live_motor_sample(dict(query_started_monotonic_s=1.,
                            query_completed_monotonic_s=1., angle_deg=0.))
                        server.add_live_radar_frame(dict(frame_num=9, host_monotonic_s=1.01,
                            points=[], range_profile=[100]))
                        server.add_live_motor_sample(dict(query_started_monotonic_s=1.02,
                            query_completed_monotonic_s=1.02, angle_deg=3.6))
                        with patch.object(server.time, 'monotonic', return_value=3.):
                            server.get_live_scan_snapshot()
                            server.get_live_scan_snapshot()
                    finally:
                        recorder.stop()
                path = capture / 'map_resets.jsonl'
                self.assertTrue(path.is_file())
                rows = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]['reason'], 'telemetry_stale')
                self.assertEqual(rows[0]['host_monotonic_s'], 3.)
                self.assertEqual(rows[0]['last_seen_frame_num'], 9)
                self.assertIsNone(rows[0]['trigger_frame_num'])
                meta = json.loads((capture / 'metadata.json').read_text(encoding='utf-8'))
                self.assertEqual(meta['map_resets'], 1)
                self.assertEqual(meta['dropped_map_resets'], 0)
                self.assertEqual(meta['registration_events'], 1)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_each_completed_turn_is_forwarded_to_the_active_recording_once(self):
        from radar_runtime import PointCloudRecorder

        server, previous_serial, previous_websockets = self._import_server()
        try:
            with tempfile.TemporaryDirectory() as directory:
                recorder = PointCloudRecorder(directory, max_queue_size=1024)
                with patch.object(server, "pointcloud_recorder", recorder):
                    server.live_scan_assembler = server.LiveScanAssembler(
                        direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0)
                    capture = Path(recorder.start())
                    try:
                        for n in range(123):
                            if n:
                                server.add_live_radar_frame({"frame_num": n,
                                    "host_monotonic_s": 1 + n * .02 - .01,
                                    "points": [], "range_profile": [100, 200]})
                            stamp = 1 + n * .02
                            server.add_live_motor_sample({"query_started_monotonic_s": stamp,
                                "query_completed_monotonic_s": stamp, "angle_deg": n * 6 % 360})
                    finally:
                        recorder.stop()
                path = capture / "turn_diagnostics.jsonl"
                self.assertTrue(path.is_file())
                turns = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
                self.assertEqual([(turn["first_frame_num"], turn["last_frame_num"])
                                  for turn in turns], [(1, 60), (61, 120)])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_live_registration_decision_is_forwarded_to_recording(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            server.live_scan_assembler = server.LiveScanAssembler(
                direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0
            )
            with patch.object(server.pointcloud_recorder, "record_registration_event", return_value=True) as record:
                server.add_live_motor_sample({
                    "query_started_monotonic_s": 1.0,
                    "query_completed_monotonic_s": 1.0,
                    "angle_deg": 0.0,
                })
                server.add_live_radar_frame({
                    "frame_num": 9, "host_monotonic_s": 1.02,
                    "points": [{"x": 0.0, "y": 1.0, "z": 0.0}],
                })
                server.add_live_motor_sample({
                    "query_started_monotonic_s": 1.04,
                    "query_completed_monotonic_s": 1.04,
                    "angle_deg": 6.0,
                })
            event = record.call_args.args[0]
            self.assertEqual(event["frame_num"], 9)
            self.assertEqual(event["status"], "registered")
            self.assertAlmostEqual(event["yaw_deg"], 3.0)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_fake_motor_and_radar_capture_can_be_registered_offline(self):
        from radar_runtime import PointCloudRecorder
        from tools.register_scan_capture import register_capture

        server, previous_serial, previous_websockets = self._import_server()
        try:
            with tempfile.TemporaryDirectory() as directory:
                recorder = PointCloudRecorder(Path(directory) / "captures")
                capture_dir = Path(recorder.start())
                stop_event = threading.Event()
                server.live_scan_assembler = server.LiveScanAssembler(
                    direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=90
                )

                class FakeMotor:
                    reads = 0

                    def __init__(self, port):
                        pass

                    def start(self, rpm, direction):
                        pass

                    def read_status_timed(self):
                        self.reads += 1
                        if self.reads == 2:
                            frame = {
                                "frame_num": 3, "host_monotonic_s": 1.02,
                                "points": [{"x": 1.0, "y": 2.0, "z": 0.0}],
                            }
                            recorder.record_frame(frame)
                            server.add_live_radar_frame(frame)
                            stop_event.set()
                        angle = 0.0 if self.reads == 1 else 6.0
                        when = 1.0 if self.reads == 1 else 1.04
                        return {
                            "angle_deg": angle, "speed_rpm": 30.0, "enabled": True,
                            "query_started_monotonic_s": when,
                            "query_completed_monotonic_s": when,
                        }

                    def stop(self):
                        pass

                with patch.object(server, "Qd4310Motor", FakeMotor), patch.object(
                    server, "pointcloud_recorder", recorder
                ):
                    server.qd4310_scan_loop(
                        {"qd4310_port": "auto", "rpm": 30, "direction": "ccw"}, stop_event
                    )
                status = recorder.stop()
                self.assertEqual(status["motor_samples"], 2)
                self.assertEqual(status["registration_events"], 1)
                output = Path(directory) / "registered"
                summary = register_capture(
                    capture_dir, capture_dir / "motor_samples.jsonl", output,
                    direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=90,
                )
                self.assertEqual(summary["registered_frames"], 1)
                self.assertEqual(summary["registered_points"], 1)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_experimental_registration_clock_requires_explicit_opt_in_and_active_frame_cfg(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            config = dict(server.gimbal_scan['config'], live_registration_enabled=True)
            with patch.dict(server.os.environ, {'RADAR_EXPERIMENTAL_FRAME_CLOCK': '0'}):
                server.configure_live_scan(config)
                self.assertEqual(server.get_live_scan_snapshot()['time_basis'], 'host_packet_parse_monotonic')
            with patch.dict(server.os.environ, {'RADAR_EXPERIMENTAL_FRAME_CLOCK': '1'}):
                with self.assertRaisesRegex(ValueError, 'CFG'):
                    server.configure_live_scan(config)
                with patch.dict(server.runtime_state, {'active_config': {
                    'content': 'dfeDataOutputMode 1\nframeCfg 0 0 16 0 656 10 1 0\nsensorStart\n'}}):
                    server.configure_live_scan(config)
                    status = server.get_live_scan_snapshot()
                    self.assertEqual(status['time_basis'], 'frame_counter_x_cfg_period_estimate_only')
                    self.assertEqual(status['experimental_frame_period_ms'], 10)
                    self.assertFalse(status['rf_time_calibrated'])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_live_registration_requires_explicit_opt_in_and_valid_calibration(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            self.assertEqual(server.get_live_scan_snapshot()["state"], "disabled")
            server.gimbal_scan["config"]["qd4310_port"] = "auto"
            with patch.object(server.threading, "Thread") as thread:
                ok, message = server.start_gimbal_scan({
                    "mode": "qd4310", "rpm": 1,
                    "live_registration_enabled": True,
                    "registration_direction": 0,
                })
                self.assertFalse(ok, message)
                thread.assert_not_called()
                ok, message = server.start_gimbal_scan({
                    "mode": "qd4310", "rpm": 1,
                    "live_registration_enabled": True,
                    "registration_direction": 1,
                    "registration_zero_deg": 12.5,
                    "registration_mounting_roll_deg": 90,
                })
            self.assertTrue(ok, message)
            self.assertEqual(server.get_live_scan_snapshot()["state"], "disabled")
            self.assertFalse(server.gimbal_scan["encoder_direction_verified"])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_live_frame_uses_bracketing_measured_angles_without_motor_commands(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            config = dict(server.gimbal_scan["config"])
            config["live_registration_enabled"] = True
            server.configure_live_scan(config)
            server.add_live_motor_sample({
                "angle_deg": 0.0,
                "query_started_monotonic_s": 100.000,
                "query_completed_monotonic_s": 100.002,
            })
            server.add_live_radar_frame({
                "frame_num": 7, "host_monotonic_s": 100.021,
                "points": [{"x": 0.0, "y": 1.0, "z": 0.0, "v": 0.0}],
            })
            server.add_live_motor_sample({
                "angle_deg": 5.0,
                "query_started_monotonic_s": 100.040,
                "query_completed_monotonic_s": 100.042,
            })
            with patch.object(server.time, "monotonic", return_value=100.043):
                snapshot = server.get_live_scan_snapshot()
            self.assertEqual(snapshot["state"], "provisional")
            self.assertEqual(snapshot["registered_frames"], 1)
            self.assertEqual(snapshot["map_frames"], 1)
            self.assertEqual(len(snapshot["points"]), 1)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_live_tlv2_delta_is_available_without_tlv1_points(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            config = dict(server.gimbal_scan["config"])
            config["live_registration_enabled"] = True
            server.configure_live_scan(config)
            server.add_live_motor_sample({
                "angle_deg": 0.0, "query_started_monotonic_s": 100.0,
                "query_completed_monotonic_s": 100.0,
            })
            server.add_live_radar_frame({
                "frame_num": 7, "host_monotonic_s": 100.02, "points": [],
                "range_profile": [100, 200, 900], "range_profile_bin_size_m": 0.05,
            })
            server.add_live_motor_sample({
                "angle_deg": 5.0, "query_started_monotonic_s": 100.04,
                "query_completed_monotonic_s": 100.04,
            })
            batch = server.get_live_profile_delta(None, 0)
            self.assertEqual(len(batch["spokes"]), 1)
            self.assertEqual(batch["spokes"][0]["range_profile"], [100, 200, 900])
            self.assertEqual(server.get_live_profile_delta(batch["generation"], batch["latest_seq"])["spokes"], [])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_radar_port_inventory_excludes_qdrive_usb_device(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            qdrive = "/dev/serial/by-id/qdrive-test"
            paths = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"]
            with patch.object(server, "list_qdrive_ports", return_value=[]), patch("glob.glob", return_value=paths), patch.object(
                server.os.path, "realpath", side_effect=lambda path: "/dev/ttyACM0" if path == qdrive else path
            ):
                self.assertEqual(server.list_radar_acm_ports(qdrive), paths[1:])
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_auto_radar_port_inventory_excludes_detected_qdrive(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            paths = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"]
            with patch("glob.glob", return_value=paths), patch.object(
                server, "list_qdrive_ports", return_value=["/dev/ttyACM2"]
            ):
                self.assertEqual(server.list_radar_acm_ports("auto"), paths[:2])
                args = types.SimpleNamespace(qd4310_port="auto", cfg_port="/dev/ttyACM2", data_port="")
                with self.assertRaises(ValueError):
                    server.validate_radar_ports_not_motor(args)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_explicit_radar_port_cannot_use_motor_device(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            qdrive = "/dev/serial/by-id/qdrive-test"
            args = types.SimpleNamespace(qd4310_port=qdrive, cfg_port="/dev/ttyACM0", data_port="")
            with patch.object(server, "list_qdrive_ports", return_value=[]), patch.object(
                server.os.path, "realpath", side_effect=lambda path: "/dev/ttyACM0" if path == qdrive else path
            ):
                with self.assertRaises(ValueError):
                    server.validate_radar_ports_not_motor(args)
        finally:
            self._restore_modules(previous_serial, previous_websockets)

    def test_motor_only_server_does_not_probe_radar_ports(self):
        server, previous_serial, previous_websockets = self._import_server()
        try:
            args = types.SimpleNamespace(
                qd4310_port="/dev/serial/by-id/qdrive-test", enable_camera=True,
                camera_config="camera.cfg", camera_http_host="0.0.0.0",
                camera_http_port=8081, camera_public_base_url="http://pi:8081",
                ws_port=8765,
            )
            with patch.object(server, "auto_detect_ports") as probe, patch.object(
                server, "start_camera_services"
            ) as camera, patch.object(server, "run_websocket_server") as websocket:
                server.run_motor_only_server(args)
            probe.assert_not_called()
            camera.assert_called_once_with("camera.cfg", "0.0.0.0", 8081, "http://pi:8081")
            websocket.assert_called_once_with(8765)
            args.qd4310_port = ""
            with self.assertRaises(ValueError):
                server.run_motor_only_server(args)
        finally:
            self._restore_modules(previous_serial, previous_websockets)


if __name__ == "__main__":
    unittest.main()
