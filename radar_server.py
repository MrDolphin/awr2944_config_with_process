import serial
import time
import struct
import argparse
import sys
import json
import threading
import asyncio
import websockets
import logging
import os
import math
import re
import subprocess
import hashlib
import socket
from abc import ABC, abstractmethod
from types import SimpleNamespace
from pathlib import Path
from profile_stream import (
    HEADER as RPF1_HEADER, MAX_FEED_BYTES, RECORD as RPF1_RECORD,
    ProfileDecoder, StreamFormatError, sample_to_radar_frame,
)
from radar_config_github import GitHubConfigUploader
from radar_control import RadarConfigManager
from radar_health import RadarHealthMonitor
from radar_replay import CaptureAccessError, CaptureCatalog
from radar_runtime import PointCloudRecorder, validate_range_quick_check
from encoder_gpio import open_encoder_sweep_session
from encoder_scan import EncoderSweepPlan
from radar_camera_sync import match_camera_frame
from radar_camera_recording import RadarCameraSessionWriter
from sensor_pose import SensorPose, SensorPoseHistory, pose_metadata
from tools.camera.camera_capture import CameraFrameBuffer, CameraRuntime
from tools.camera.camera_config import load_camera_config
from tools.camera.camera_http import CameraHttpServer
from tools.fusion.calibration import CalibrationError, load_calibration
from tools.fusion.projection import fresh_turntable_yaw, project_intensity_tracks, project_radar_point
from qd4310_motor import (
    Qd4310Motor, list_qdrive_ports, next_status_poll, status_poll_period_ns,
    validate_direction, validate_rpm,
)
from live_scan import PROFILE_U16LE_ENCODING, LiveScanAssembler
from scan_registration import FRAME_COUNTER_CLOCK, HOST_PARSE_CLOCK, EncoderDirectionVerifier
from range_profile_axis import range_profile_bin_size_m
from tools.analyze_scan_timing import frame_period_from_metadata

# 配置日志：同时输出到文件和控制台
config_dir = os.path.dirname(os.path.abspath(__file__))
log_path = os.path.join(config_dir, "radar_debug.log")

logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s [%(levelname)s] %(message)s',
    handlers=[
        logging.FileHandler(log_path, encoding='utf-8'),
        logging.StreamHandler(sys.stdout)
    ]
)
logger = logging.getLogger("RadarServer")

# TI 毫米波雷达的“魔法词”
MAGIC_WORD = b'\x02\x01\x04\x03\x06\x05\x08\x07'
RADAR_PACKET_HEADER = struct.Struct("<8sIIIIIIII")
RADAR_TLV_HEADER = struct.Struct("<II")
RADAR_TLV_ITEM_SIZES = {1: 16, 2: 2, 7: 4}

# 共享变量，存储最新一帧的结构化数据，供 WebSockets 广播
latest_radar_frame = {
    "frame_num": 0,
    "points": [],  # Type 1 散点云 [{x, y, z, v, snr, noise}, ...]
    "tlv_types": [],
    "side_info_count": 0,
    "has_side_info": False,
    "targets": []
}

pointcloud_recording = {
    "enabled": False,
    "file": None,
    "writer": None,
    "path": "",
    "rows": 0,
    "last_frame": -1
}

runtime_state = {
    "cfg_port": "",
    "data_port": "",
    "data_source": "serial_tlv",
    "active_config": {"name": None, "sha256": None, "content": None},
}
capture_root = Path(config_dir) / "captures" / "pointcloud_logs"
pointcloud_recorder = PointCloudRecorder(capture_root)
radar_camera_session_root = Path(config_dir) / "captures" / "radar_camera_sessions"
radar_camera_session_writer = RadarCameraSessionWriter()
sensor_pose_history = SensorPoseHistory()
active_camera_calibration = None
active_calibration_id = None
capture_catalog = CaptureCatalog(capture_root)
config_manager = RadarConfigManager(
    Path(config_dir) / "Config",
    GitHubConfigUploader(
        os.getenv("RADAR_CFG_GITHUB_REPOSITORY", ""),
        os.getenv("RADAR_CFG_GITHUB_BRANCH", ""),
        os.getenv("RADAR_CFG_GITHUB_TOKEN", ""),
    ),
)
radar_health = RadarHealthMonitor()
live_scan_assembler = None

camera_services = {"enabled": False, "runtime": None, "http": None, "buffer": None, "config": None, "public_base_url": "", "last_error": ""}


def start_camera_services(config_path, host, port, public_base_url):
    """Start the optional camera owner; failures remain isolated from radar."""
    if camera_services["enabled"]:
        return
    runtime = None
    http_server = None
    runtime_started = False
    http_started = False
    try:
        if not public_base_url:
            raise ValueError("camera public base URL is required when camera is enabled")
        config = load_camera_config(Path(config_path))
        buffer = CameraFrameBuffer()
        runtime = CameraRuntime(config, buffer)
        http_server = CameraHttpServer(host, int(port), runtime, buffer)
        runtime.start()
        runtime_started = True
        http_server.start()
        http_started = True
        camera_services.update({"enabled": True, "runtime": runtime, "http": http_server, "buffer": buffer, "config": config, "public_base_url": public_base_url.rstrip("/"), "last_error": ""})
    except Exception as error:
        if http_started and http_server is not None:
            http_server.stop()
        if runtime_started and runtime is not None:
            runtime.stop()
        camera_services.update({"enabled": False, "runtime": None, "http": None, "buffer": None, "config": None, "public_base_url": ""})
        camera_services["last_error"] = str(error)
        logger.error(f"Camera service unavailable: {error}")


def stop_camera_services():
    if camera_services.get("http"):
        camera_services["http"].stop()
    if camera_services.get("runtime"):
        camera_services["runtime"].stop()
    camera_services.update({"enabled": False, "runtime": None, "http": None, "buffer": None, "config": None})


def camera_sync_metadata(radar_monotonic_s):
    buffer = camera_services.get("buffer")
    if not camera_services.get("enabled") or buffer is None:
        return {"status": "unavailable", "frame_id": None, "capture_monotonic_ns": None, "time_offset_ms": None, "frame_url": None, "clock_basis": "pi_receive_monotonic"}
    result = match_camera_frame(int(float(radar_monotonic_s) * 1_000_000_000), buffer, camera_services.get("public_base_url", ""))
    return {"status": result.status, "frame_id": result.frame_id, "capture_monotonic_ns": result.capture_monotonic_ns, "time_offset_ms": result.time_offset_ms, "frame_url": result.frame_url, "clock_basis": "pi_receive_monotonic"}


def _git_provenance():
    try:
        commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=config_dir, text=True, capture_output=True, check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "status", "--porcelain"], cwd=config_dir, text=True, capture_output=True, check=True).stdout.strip())
        return {"commit": commit, "dirty": dirty}
    except (OSError, subprocess.SubprocessError):
        return {"commit": None, "dirty": None}


def start_radar_camera_recording():
    config = camera_services.get("config")
    camera_config = ({"device": config.device, "width": config.width, "height": config.height, "fps": config.fps,
                      "input_format": config.input_format} if config else None)
    return radar_camera_session_writer.start(radar_camera_session_root, {
        "git": _git_provenance(),
        "radar_config": runtime_state["active_config"],
        "camera_config": camera_config,
        "sync_thresholds_ms": {"matched": 50, "stale": 100},
        "mount_mode": "unconfigured",
    })


def stop_radar_camera_recording():
    path = radar_camera_session_writer.active_path
    radar_camera_session_writer.stop()
    return str(path) if path else ""


def get_radar_camera_recording_status():
    path = radar_camera_session_writer.active_path
    return {"enabled": path is not None, "path": str(path) if path else ""}


def record_radar_camera_frame(frame):
    if radar_camera_session_writer.active_path is None:
        return
    sync = frame.get("camera_sync") or {}
    frame_id = sync.get("frame_id") if isinstance(sync, dict) else None
    buffer = camera_services.get("buffer")
    camera_frame = buffer.get(int(frame_id)) if buffer is not None and frame_id is not None else None
    radar_camera_session_writer.append(frame, camera_frame, frame.get("sensor_pose"))


def publish_measured_pose(yaw_deg, pitch_deg, *, source):
    """Publish measured orientation only; this function never commands motion."""
    sensor_pose_history.append(SensorPose(time.monotonic_ns(), float(yaw_deg), float(pitch_deg), 0.0, source))


def sensor_pose_metadata(radar_monotonic_s):
    return pose_metadata(sensor_pose_history, int(float(radar_monotonic_s) * 1_000_000_000))


def load_camera_calibration(path):
    """Load a validated calibration explicitly selected by the operator."""
    global active_camera_calibration, active_calibration_id
    if not path:
        active_camera_calibration = active_calibration_id = None
        return None
    calibration_path = Path(path)
    active_camera_calibration = load_calibration(calibration_path)
    active_calibration_id = "sha256:" + hashlib.sha256(calibration_path.read_bytes()).hexdigest()
    return active_camera_calibration


def camera_projection_metadata(frame, *, intensity_tracks=None):
    """Project point detections and externally supplied intensity tracks for one frame."""
    tracks = frame.get("intensity_tracks") if intensity_tracks is None else intensity_tracks
    tracks = tracks if isinstance(tracks, (list, tuple)) else ()
    calibration = active_camera_calibration
    metadata = {
        "calibration_id": active_calibration_id if calibration is not None else None,
        "calibration_schema_version": 1 if calibration is not None else None,
        "points": [], "tracks": [], "input_tracks": len(tracks), "skipped_tracks": len(tracks),
    }
    if calibration is None:
        return dict(metadata, status="unavailable", reason="calibration_not_loaded")
    sync = frame.get("camera_sync") or {}
    if sync.get("status") != "matched":
        return dict(metadata, status="suppressed", reason="camera_sync_not_matched")
    pose = None
    if calibration.mount_mode == "fixed_camera":
        yaw = fresh_turntable_yaw(frame.get("sensor_pose"))
        if yaw is None:
            return dict(metadata, status="suppressed", reason="fixed_camera_pose_stale")
        pose = SimpleNamespace(yaw_deg=yaw)
    config = camera_services.get("config")
    if config is not None and (config.width != calibration.image_width or config.height != calibration.image_height):
        return dict(metadata, status="suppressed", reason="camera_image_size_mismatch")
    projected = []
    for point in frame.get("points", []):
        result = project_radar_point((float(point.get("x", 0)), float(point.get("y", 0)), float(point.get("z", 0))), calibration, pose, clip_to_image=True)
        if result is not None:
            u, v, depth = result
            projected.append({"u": u, "v": v, "depth_m": depth, "range_m": math.sqrt(float(point.get("x", 0)) ** 2 + float(point.get("y", 0)) ** 2 + float(point.get("z", 0)) ** 2), "velocity_mps": point.get("v"), "power": point.get("snr")})
    projected_tracks = project_intensity_tracks(frame, tracks, calibration)
    return dict(metadata, status="valid", reason=None,
                rms_reprojection_error_px=calibration.rms_reprojection_error_px,
                points=projected, input_points=len(frame.get("points", [])),
                tracks=projected_tracks, skipped_tracks=len(tracks) - len(projected_tracks))

gimbal_scan = {
    "enabled": False,
    "thread": None,
    "stop_event": None,
    "last_error": "",
    "status": "idle",
    "cycle": 0,
    "endpoint": "",
    "yaw_actual_deg": 0.0,
    "pitch_actual_deg": 0.0,
    "direction": "cw",
    "rpm": 1.0,
    "frame_angle_deg": 3.936,
    "start_time_s": 0.0,
    "combined_points": [],
    "last_update_s": 0.0,
    "motor": None,
    "motor_angle_deg": None,
    "motor_speed_rpm": None,
    "motor_angle_sample_monotonic_s": None,
    "owner": None,
    "poll_policy": "fixed_wait",
    "poll_skipped_slots": 0,
    "encoder_direction_detected": None,
    "encoder_direction_verified": False,
    "encoder_direction_observed_travel_deg": 0.0,
    "config": {
        "mode": "motor",
        "motor_pwm_gpio": 12,
        "motor_dir_gpio": 17,
        "direction": "cw",
        "rpm": 1.0,
        "pwm_duty": 0.25,
        "frame_period_s": 0.656,
        "encoder_enabled": False,
        "encoder_a_gpio": 22,
        "encoder_b_gpio": 23,
        "counts_per_rev": 0,
        "scan_min_angle_deg": 0.0,
        "scan_max_angle_deg": 180.0,
        "scan_cruise_duty": 0.45,
        "scan_approach_duty": 0.18,
        "scan_approach_window_deg": 15.0,
        "scan_settle_s": 0.25,
        "servo_port": "/dev/ttyUSB0",
        "qd4310_port": "",
        "qd4310_poll_policy": "fixed_wait",
        "live_registration_enabled": False,
        "registration_direction": 1,
        "registration_zero_deg": 0.0,
        "registration_mounting_yaw_deg": 0.0,
        "registration_mounting_roll_deg": 0.0,
        "registration_max_gap_s": 0.1,
        "registration_max_query_duration_s": 0.05,
        "registration_max_span_deg": 10.0,
        "registration_stale_after_s": 1.0,
        "registration_clock_mode": None,
        "registration_rf_latency_s": 0.0,
        "registration_rf_time_calibrated": False,
        "registration_heading_compensation_enabled": False,
        "registration_heading_max_gap_s": 0.2,
        "registration_heading_max_step_deg": 45.0,
        "encoder_direction_detected": None,
        "encoder_direction_verified": False,
        "encoder_direction_observed_travel_deg": 0.0,
        "baud": 115200,
        "pitch_id": 1,
        "yaw_id": 2,
        "pitch_fixed_deg": 0.0,
        "yaw0_deg": 0.0,
        "yaw180_deg": 180.0,
        "move_ms": 500,
        "pause_ms": 250,
        "center_pwm": 1500,
        "min_pwm": 500,
        "max_pwm": 2500,
        "us_per_degree": 2000.0 / 270.0
    }
}

SERVO_POS_RE = None

def clamp_value(value, low, high):
    return max(low, min(high, value))

def servo_deg_to_pwm(deg, center_pwm, us_per_degree, min_pwm, max_pwm):
    return int(round(clamp_value(center_pwm + deg * us_per_degree, min_pwm, max_pwm)))

def servo_pwm_to_deg(pwm, center_pwm, us_per_degree):
    return (pwm - center_pwm) / us_per_degree

def build_servo_move_cmd(servo_id, pwm, move_ms):
    return f"#{int(servo_id):03d}P{int(pwm):04d}T{int(move_ms):04d}!".encode("ascii")

def read_servo_positions(ser, wait_s=0.12):
    global SERVO_POS_RE
    if SERVO_POS_RE is None:
        import re
        SERVO_POS_RE = re.compile(rb"#(\d{3})P(\d{3,4})!")
    try:
        ser.reset_input_buffer()
        ser.write(b"#255PRAD!")
        time.sleep(wait_s)
        data = ser.read_all()
        return {int(sid): int(pos) for sid, pos in SERVO_POS_RE.findall(data)}
    except Exception:
        return {}

def rotate_point_xy(pt, yaw_deg):
    yaw = yaw_deg * 3.141592653589793 / 180.0
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    x = float(pt.get("x", 0.0))
    y = float(pt.get("y", 0.0))
    out = dict(pt)
    out["x"] = cos_y * x - sin_y * y
    out["y"] = sin_y * x + cos_y * y
    out["scan_yaw_deg"] = yaw_deg
    return out

def snapshot_rotated_points(yaw_deg):
    frame = dict(latest_radar_frame)
    return [rotate_point_xy(pt, yaw_deg) for pt in frame.get("points", [])]

def motor_scan_angle_deg():
    if not gimbal_scan.get("start_time_s"):
        return 0.0
    elapsed = max(0.0, time.time() - float(gimbal_scan["start_time_s"]))
    sign = 1.0 if gimbal_scan.get("direction") == "cw" else -1.0
    return (sign * float(gimbal_scan.get("rpm", 0.0)) * 6.0 * elapsed) % 360.0

def motor_scan_loop(config, stop_event):
    gimbal_scan["status"] = "opening"
    gimbal_scan["last_error"] = ""
    pwm = None
    direction = None
    try:
        from gpiozero import DigitalOutputDevice, PWMOutputDevice

        pwm_gpio = int(config["motor_pwm_gpio"])
        dir_gpio = int(config["motor_dir_gpio"])
        rpm = max(0.0, float(config["rpm"]))
        duty = clamp_value(float(config["pwm_duty"]), 0.0, 1.0)
        clockwise = str(config.get("direction", "cw")).lower() != "ccw"

        pwm = PWMOutputDevice(pwm_gpio, frequency=1000)
        direction = DigitalOutputDevice(dir_gpio)

        if clockwise:
            direction.off()
            pwm.value = duty
        else:
            direction.on()
            pwm.value = 1.0 - duty

        gimbal_scan["status"] = "running"
        gimbal_scan["last_update_s"] = time.time()
        logger.info(
            f"Motor scan started: PWM GPIO{pwm_gpio}, DIR GPIO{dir_gpio}, "
            f"direction={'cw' if clockwise else 'ccw'}, rpm={rpm:.2f}, duty={duty:.2f}"
        )

        while not stop_event.is_set():
            gimbal_scan["yaw_actual_deg"] = motor_scan_angle_deg()
            gimbal_scan["last_update_s"] = time.time()
            time.sleep(0.05)

        gimbal_scan["status"] = "stopping"
    except Exception as e:
        gimbal_scan["last_error"] = str(e)
        gimbal_scan["status"] = "error"
        logger.error(f"Motor scan loop error: {e}")
    finally:
        try:
            if pwm:
                pwm.value = 0
                pwm.close()
            if direction:
                direction.off()
                direction.close()
        except Exception:
            pass
        gimbal_scan["enabled"] = False
        if gimbal_scan["status"] != "error":
            gimbal_scan["status"] = "idle"


def _validate_qd4310_poll_policy(policy):
    if policy not in ("fixed_wait", "deadline"):
        raise ValueError("qd4310_poll_policy (RADAR_QD4310_POLL_POLICY) must be fixed_wait or deadline")
    return policy


def qd4310_scan_loop(config, stop_event):
    """Run the explicitly requested USB motor until a stop event arrives."""
    motor = Qd4310Motor(config["qd4310_port"])
    verify_direction = bool(config.get("live_registration_enabled"))
    verifier = EncoderDirectionVerifier() if verify_direction else None
    pending_verification_samples = []
    try:
        policy = _validate_qd4310_poll_policy(config.get("qd4310_poll_policy", "fixed_wait"))
        gimbal_scan.update(poll_policy=policy, poll_skipped_slots=0)
        max_span_deg = config.get("registration_max_span_deg", 10.0)
        poll_slot_ns = None
        if stop_event.is_set():
            return
        gimbal_scan["status"] = "opening"
        motor.start(config["rpm"], config.get("direction", "ccw"))
        gimbal_scan["motor"] = motor
        gimbal_scan["status"] = "verifying_direction" if verify_direction else "running"
        gimbal_scan["last_update_s"] = time.time()
        last_telemetry = time.monotonic()
        while not stop_event.is_set():
            fast_poll = verify_direction or live_scan_assembler is not None
            deadline_poll = policy == "deadline" and fast_poll
            if deadline_poll and poll_slot_ns is None:
                poll_slot_ns = time.monotonic_ns()
            sample = motor.read_status_timed()
            if sample is not None:
                if not sample["enabled"]:
                    raise RuntimeError("QD4310 controller became disabled while running")
                gimbal_scan["motor_angle_deg"] = sample["angle_deg"]
                gimbal_scan["motor_speed_rpm"] = sample["speed_rpm"]
                gimbal_scan["motor_angle_sample_monotonic_s"] = sample["query_completed_monotonic_s"]
                pointcloud_recorder.record_motor_sample(sample)
                if verifier is None or config.get("encoder_direction_verified"):
                    add_live_motor_sample(sample)
                else:
                    pending_verification_samples.append(sample)
                    pending_verification_samples[:] = pending_verification_samples[-2:]
                    detected = verifier.add_angle(sample["angle_deg"])
                    travel = verifier.travel_deg
                    config["encoder_direction_observed_travel_deg"] = travel
                    gimbal_scan["encoder_direction_observed_travel_deg"] = travel
                    if detected is not None:
                        expected = int(config["registration_direction"])
                        config["encoder_direction_detected"] = detected
                        gimbal_scan["encoder_direction_detected"] = detected
                        if detected != expected:
                            config["encoder_direction_verified"] = False
                            gimbal_scan["encoder_direction_verified"] = False
                            raise RuntimeError(
                                "QD4310 encoder direction mismatch: "
                                f"expected {expected:+d}, measured {detected:+d}; "
                                "registration remains disabled"
                            )
                        config["encoder_direction_verified"] = True
                        gimbal_scan["encoder_direction_verified"] = True
                        configure_live_scan(config)
                        for verified_sample in pending_verification_samples:
                            add_live_motor_sample(verified_sample)
                        pending_verification_samples.clear()
                        gimbal_scan["status"] = "running"
                last_telemetry = time.monotonic()
            elif time.monotonic() - last_telemetry > 1.0:
                raise RuntimeError("QD4310 status unavailable for over 1 second")
            if deadline_poll:
                period_ns = status_poll_period_ns(
                    float(gimbal_scan.get("rpm", config["rpm"])), max_span_deg=max_span_deg,
                )
                completed_ns = time.monotonic_ns()
                poll_slot_ns, skipped = next_status_poll(poll_slot_ns, completed_ns, period_ns)
                gimbal_scan["poll_skipped_slots"] += skipped
                stop_event.wait((poll_slot_ns - completed_ns) / 1e9)
            else:
                poll_slot_ns = None
                stop_event.wait(0.02 if verify_direction or live_scan_assembler is not None else 0.2)
        gimbal_scan["status"] = "stopping"
    except Exception as exc:
        gimbal_scan["last_error"] = str(exc)
        gimbal_scan["status"] = "error"
        logger.error("QD4310 USB control failed: %s", exc)
    finally:
        try:
            motor.stop()
        except Exception as exc:
            gimbal_scan["last_error"] = f"QD4310 stop failed: {exc}"
            gimbal_scan["status"] = "error"
            logger.error("QD4310 stop failed: %s", exc)
        gimbal_scan["motor"] = None
        gimbal_scan["owner"] = None
        gimbal_scan["enabled"] = False
        if gimbal_scan["status"] != "error":
            gimbal_scan["status"] = "idle"


def encoder_scan_loop(config, stop_event):
    """Run the hardware-backed, stop-settle-capture encoder scan mode.

    This loop is selected only after an explicit ``encoder_enabled`` opt-in.
    A new radar frame is required after a settled endpoint before the platform
    reverses, so all stitched endpoint points come from a stationary sensor.
    """
    gimbal_scan["status"] = "opening"
    gimbal_scan["last_error"] = ""
    resources = None
    try:
        from gpiozero import DigitalInputDevice, DigitalOutputDevice, PWMOutputDevice

        plan = EncoderSweepPlan(
            counts_per_rev=int(config["counts_per_rev"]),
            min_angle_deg=float(config["scan_min_angle_deg"]),
            max_angle_deg=float(config["scan_max_angle_deg"]),
            cruise_duty=float(config["scan_cruise_duty"]),
            approach_duty=float(config["scan_approach_duty"]),
            approach_window_deg=float(config["scan_approach_window_deg"]),
            settle_s=float(config["scan_settle_s"]),
            require_capture_release=True,
        )
        session, resources = open_encoder_sweep_session(
            plan,
            pwm_gpio=int(config["motor_pwm_gpio"]),
            direction_gpio=int(config["motor_dir_gpio"]),
            encoder_a_gpio=int(config["encoder_a_gpio"]),
            encoder_b_gpio=int(config["encoder_b_gpio"]),
            pwm_factory=PWMOutputDevice,
            direction_factory=DigitalOutputDevice,
            input_factory=DigitalInputDevice,
        )
        endpoint_points = {"min": [], "max": []}
        ready_frame_num = None
        gimbal_scan["status"] = "running"

        while not stop_event.is_set():
            snapshot = session.tick(now_s=time.monotonic())
            gimbal_scan["yaw_actual_deg"] = snapshot.angle_deg
            publish_measured_pose(snapshot.angle_deg, 0.0, source="encoder")
            gimbal_scan["direction"] = snapshot.command.mode
            gimbal_scan["last_update_s"] = time.time()
            gimbal_scan["status"] = "capturing" if snapshot.capture_ready else "running"

            if snapshot.capture_ready:
                frame = dict(latest_radar_frame)
                frame_num = int(frame.get("frame_num", -1))
                if ready_frame_num is None:
                    ready_frame_num = frame_num
                elif frame_num != ready_frame_num:
                    endpoint = "max" if snapshot.command.reason.endswith("_max") else "min"
                    endpoint_points[endpoint] = [
                        rotate_point_xy(point, snapshot.angle_deg) for point in frame.get("points", [])
                    ]
                    gimbal_scan["endpoint"] = endpoint
                    gimbal_scan["combined_points"] = endpoint_points["min"] + endpoint_points["max"]
                    gimbal_scan["cycle"] += 1 if endpoint == "min" else 0
                    session.release_capture()
                    ready_frame_num = None
            else:
                ready_frame_num = None
            time.sleep(0.01)

        gimbal_scan["status"] = "stopping"
    except Exception as e:
        gimbal_scan["last_error"] = str(e)
        gimbal_scan["status"] = "error"
        logger.error(f"Encoder scan loop error: {e}")
    finally:
        if resources:
            try:
                resources.close()
            except Exception:
                pass
        gimbal_scan["enabled"] = False
        if gimbal_scan["status"] != "error":
            gimbal_scan["status"] = "idle"

def gimbal_scan_loop(config, stop_event):
    gimbal_scan["status"] = "opening"
    gimbal_scan["last_error"] = ""
    logger.info(f"Gimbal scan opening servo port {config['servo_port']} baud={config['baud']}")
    try:
        ser = serial.Serial(config["servo_port"], int(config["baud"]), timeout=0.2)
    except Exception as e:
        gimbal_scan["enabled"] = False
        gimbal_scan["status"] = "error"
        gimbal_scan["last_error"] = f"open servo port failed: {e}"
        logger.error(f"Gimbal scan open servo port failed: {e}")
        return

    try:
        pitch_pwm = servo_deg_to_pwm(
            float(config["pitch_fixed_deg"]),
            int(config["center_pwm"]),
            float(config["us_per_degree"]),
            int(config["min_pwm"]),
            int(config["max_pwm"])
        )
        logger.info(
            f"Gimbal scan set pitch ID{int(config['pitch_id']):03d}: "
            f"{float(config['pitch_fixed_deg']):.1f}deg -> P{pitch_pwm}"
        )
        ser.write(build_servo_move_cmd(config["pitch_id"], pitch_pwm, int(config["move_ms"])))
        time.sleep(max(0.05, int(config["move_ms"]) / 1000.0))

        yaw0_pwm = servo_deg_to_pwm(
            float(config["yaw0_deg"]), int(config["center_pwm"]), float(config["us_per_degree"]),
            int(config["min_pwm"]), int(config["max_pwm"])
        )
        yaw180_pwm = servo_deg_to_pwm(
            float(config["yaw180_deg"]), int(config["center_pwm"]), float(config["us_per_degree"]),
            int(config["min_pwm"]), int(config["max_pwm"])
        )

        cycle = 0
        endpoint_points = {"yaw0": [], "yaw180": []}
        while not stop_event.is_set():
            for name, yaw_cmd_deg, yaw_pwm in [
                ("yaw0", float(config["yaw0_deg"]), yaw0_pwm),
                ("yaw180", float(config["yaw180_deg"]), yaw180_pwm),
            ]:
                if stop_event.is_set():
                    break
                gimbal_scan["status"] = "moving"
                gimbal_scan["endpoint"] = name
                logger.info(
                    f"Gimbal scan move yaw ID{int(config['yaw_id']):03d} {name}: "
                    f"{yaw_cmd_deg:.1f}deg -> P{yaw_pwm}, move_ms={int(config['move_ms'])}"
                )
                ser.write(build_servo_move_cmd(config["yaw_id"], yaw_pwm, int(config["move_ms"])))
                time.sleep(max(0.02, int(config["move_ms"]) / 1000.0))

                gimbal_scan["status"] = "settling"
                time.sleep(max(0.0, int(config["pause_ms"]) / 1000.0))

                positions = read_servo_positions(ser)
                yaw_pwm_actual = positions.get(int(config["yaw_id"]), yaw_pwm)
                pitch_pwm_actual = positions.get(int(config["pitch_id"]), pitch_pwm)
                yaw_actual = servo_pwm_to_deg(yaw_pwm_actual, int(config["center_pwm"]), float(config["us_per_degree"]))
                pitch_actual = servo_pwm_to_deg(pitch_pwm_actual, int(config["center_pwm"]), float(config["us_per_degree"]))

                gimbal_scan["status"] = "capturing"
                gimbal_scan["yaw_actual_deg"] = yaw_actual
                gimbal_scan["pitch_actual_deg"] = pitch_actual
                publish_measured_pose(yaw_actual, pitch_actual, source="servo_feedback")
                logger.info(
                    f"Gimbal scan actual yaw={yaw_actual:.1f}deg P{yaw_pwm_actual}, "
                    f"pitch={pitch_actual:.1f}deg P{pitch_pwm_actual}, points={len(latest_radar_frame.get('points', []))}"
                )
                endpoint_points[name] = snapshot_rotated_points(yaw_actual)
                combined = endpoint_points["yaw0"] + endpoint_points["yaw180"]
                if combined:
                    gimbal_scan["combined_points"] = combined
                    gimbal_scan["cycle"] = cycle
                    gimbal_scan["last_update_s"] = time.time()
                    gimbal_scan["status"] = "running"

            cycle += 1

        gimbal_scan["status"] = "stopping"
        center_pwm = int(config["center_pwm"])
        try:
            ser.write(build_servo_move_cmd(config["yaw_id"], center_pwm, int(config["move_ms"])))
            ser.write(build_servo_move_cmd(config["pitch_id"], pitch_pwm, int(config["move_ms"])))
            time.sleep(max(0.05, int(config["move_ms"]) / 1000.0))
        except Exception:
            pass
    except Exception as e:
        gimbal_scan["last_error"] = str(e)
        gimbal_scan["status"] = "error"
        logger.error(f"Gimbal scan loop error: {e}")
    finally:
        try:
            ser.close()
        except Exception:
            pass
        gimbal_scan["enabled"] = False
        if gimbal_scan["status"] != "error":
            gimbal_scan["status"] = "idle"

def start_gimbal_scan(params):
    if gimbal_scan["enabled"]:
        return False, "gimbal scan already running"

    config = dict(gimbal_scan["config"])
    for key in config:
        if key in params and key != "qd4310_port":
            config[key] = params[key]

    numeric_int_keys = ["baud", "pitch_id", "yaw_id", "move_ms", "pause_ms", "center_pwm", "min_pwm", "max_pwm", "motor_pwm_gpio", "motor_dir_gpio", "encoder_a_gpio", "encoder_b_gpio", "counts_per_rev", "registration_direction"]
    numeric_float_keys = ["pitch_fixed_deg", "yaw0_deg", "yaw180_deg", "us_per_degree", "rpm", "pwm_duty", "frame_period_s", "scan_min_angle_deg", "scan_max_angle_deg", "scan_cruise_duty", "scan_approach_window_deg", "scan_settle_s", "registration_zero_deg", "registration_mounting_yaw_deg", "registration_mounting_roll_deg", "registration_max_gap_s", "registration_max_query_duration_s", "registration_max_span_deg", "registration_stale_after_s"]
    for key in numeric_int_keys:
        try:
            config[key] = int(float(config[key]))
        except (TypeError, ValueError, OverflowError) as exc:
            return False, f"invalid {key}: {exc}"
    for key in numeric_float_keys:
        try:
            config[key] = float(config[key])
        except (TypeError, ValueError, OverflowError) as exc:
            return False, f"invalid {key}: {exc}"
    config["encoder_enabled"] = bool(config.get("encoder_enabled"))
    config["live_registration_enabled"] = config.get("live_registration_enabled") is True

    stop_event = threading.Event()
    frame_angle_deg = abs(float(config["rpm"]) * 6.0 * float(config["frame_period_s"]))
    mode = str(config.get("mode", "motor")).lower()
    if mode == "encoder":
        if not config["encoder_enabled"]:
            return False, "encoder scan is disabled until explicit hardware opt-in"
        if config["counts_per_rev"] <= 0:
            return False, "encoder counts_per_rev must be calibrated before start"
        thread_target = encoder_scan_loop
    elif mode == "servo":
        thread_target = gimbal_scan_loop
    elif mode == "qd4310":
        if not config["qd4310_port"]:
            return False, "QD4310 USB port is not configured on the server"
        try:
            config["rpm"] = validate_rpm(config["rpm"])
            config["direction"] = validate_direction(params.get("direction", "ccw"))
            policy = _validate_qd4310_poll_policy(params.get(
                "qd4310_poll_policy",
                os.environ.get("RADAR_QD4310_POLL_POLICY", config["qd4310_poll_policy"]),
            ))
            if policy == "deadline" and config["live_registration_enabled"]:
                status_poll_period_ns(config["rpm"], max_span_deg=config["registration_max_span_deg"])
        except ValueError as exc:
            return False, str(exc)
        config["qd4310_poll_policy"] = policy
        config["mode"] = "qd4310"
        if config["live_registration_enabled"]:
            try:
                _make_live_scan_assembler(config)
            except (TypeError, ValueError) as exc:
                return False, str(exc)
        config["encoder_direction_detected"] = None
        config["encoder_direction_verified"] = False
        config["encoder_direction_observed_travel_deg"] = 0.0
        configure_live_scan(None)
        thread_target = qd4310_scan_loop
    else:
        config["mode"] = "motor"
        thread_target = motor_scan_loop
    if mode != "qd4310":
        configure_live_scan(None)
    thread = threading.Thread(target=thread_target, args=(config, stop_event), daemon=True)
    gimbal_scan.update({
        "enabled": True,
        "thread": thread,
        "stop_event": stop_event,
        "config": config,
        "last_error": "",
        "status": "starting",
        "poll_policy": config["qd4310_poll_policy"] if mode == "qd4310" else "fixed_wait",
        "poll_skipped_slots": 0,
        "direction": str(config.get("direction", "cw")).lower(),
        "rpm": float(config["rpm"]),
        "frame_angle_deg": frame_angle_deg,
        "start_time_s": time.time(),
        "yaw_actual_deg": 0.0,
        "combined_points": [],
        "last_update_s": 0.0,
        "encoder_direction_detected": None,
        "encoder_direction_verified": False,
        "encoder_direction_observed_travel_deg": 0.0,
    })
    gimbal_scan["motor_angle_deg"] = None
    gimbal_scan["motor_speed_rpm"] = None
    gimbal_scan["motor_angle_sample_monotonic_s"] = None
    thread.start()
    if config["mode"] == "qd4310":
        return True, "QD4310 USB motor starting"
    return True, "motor scan started" if config["mode"] == "motor" else "gimbal scan started"

def stop_gimbal_scan():
    ev = gimbal_scan.get("stop_event")
    if ev and gimbal_scan["enabled"]:
        ev.set()
        gimbal_scan["status"] = "stopping"
    return True, "gimbal scan stopping"


def set_qd4310_speed(rpm, direction=None):
    if not gimbal_scan["enabled"] or gimbal_scan["config"].get("mode") != "qd4310":
        return False, "QD4310 USB motor is not running"
    try:
        rpm = validate_rpm(rpm)
        direction = validate_direction(direction or gimbal_scan["direction"])
        if direction != gimbal_scan["direction"]:
            return False, "Stop the QD4310 motor before changing direction"
        motor = gimbal_scan.get("motor")
        if motor is None:
            return False, "QD4310 USB motor is still opening"
        motor.set_speed(rpm, direction)
    except ValueError as exc:
        return False, str(exc)
    except (RuntimeError, OSError, serial.SerialException) as exc:
        gimbal_scan["last_error"] = str(exc)
        stop_gimbal_scan()
        return False, str(exc)
    gimbal_scan["rpm"] = rpm
    gimbal_scan["config"]["rpm"] = rpm
    gimbal_scan["frame_angle_deg"] = rpm * 6.0 * gimbal_scan["config"]["frame_period_s"]
    gimbal_scan["last_update_s"] = time.time()
    return True, "QD4310 speed updated"

def get_gimbal_scan_status():
    sample_time = gimbal_scan.get("motor_angle_sample_monotonic_s")
    age_ms = max(0.0, (time.monotonic() - sample_time) * 1000) if sample_time is not None else None
    angle_fresh = (gimbal_scan["enabled"] and gimbal_scan["config"].get("mode") == "qd4310"
                   and age_ms is not None and age_ms <= 1000)
    live_status = get_live_scan_snapshot()
    live_status["points"] = len(live_status["points"])
    return {
        "type": "gimbal_scan_status",
        "enabled": gimbal_scan["enabled"],
        "status": gimbal_scan["status"],
        "cycle": gimbal_scan["cycle"],
        "endpoint": gimbal_scan["endpoint"],
        "yaw_actual_deg": gimbal_scan["yaw_actual_deg"],
        "pitch_actual_deg": gimbal_scan["pitch_actual_deg"],
        "direction": gimbal_scan["direction"],
        "rpm": gimbal_scan["rpm"],
        "mode": gimbal_scan["config"].get("mode"),
        "poll_policy": gimbal_scan["poll_policy"],
        "poll_skipped_slots": gimbal_scan["poll_skipped_slots"],
        "port_configured": bool(gimbal_scan["config"].get("qd4310_port")),
        "frame_angle_deg": gimbal_scan["frame_angle_deg"],
        "motor_angle_deg": gimbal_scan["motor_angle_deg"] if angle_fresh else None,
        "motor_speed_rpm": gimbal_scan["motor_speed_rpm"] if angle_fresh else None,
        "motor_angle_age_ms": round(age_ms) if angle_fresh else None,
        "motor_angle_source": "qd4310_usb_status_single_turn" if angle_fresh else None,
        "encoder_direction_detected": gimbal_scan["encoder_direction_detected"],
        "encoder_direction_verified": gimbal_scan["encoder_direction_verified"],
        "encoder_direction_observed_travel_deg": gimbal_scan["encoder_direction_observed_travel_deg"],
        "live_registration": live_status,
        "points": len(gimbal_scan["combined_points"]),
        "last_update_s": gimbal_scan["last_update_s"],
        "last_error": gimbal_scan["last_error"],
        "config": gimbal_scan["config"]
    }

def _recording_registration_snapshot(request, current, motor_active):
    """Validate and snapshot calibration without changing runtime or motor state."""
    keys = {
        "direction": "registration_direction",
        "zero_deg": "registration_zero_deg",
        "mounting_yaw_deg": "registration_mounting_yaw_deg",
        "mounting_roll_deg": "registration_mounting_roll_deg",
    }
    direction_evidence = {
        "motor_direction": current.get("direction"),
        "encoder_direction_detected": current.get("encoder_direction_detected"),
        "encoder_direction_verified": bool(current.get("encoder_direction_verified", False)),
        "encoder_direction_observed_travel_deg": float(
            current.get("encoder_direction_observed_travel_deg", 0.0)
        ),
    }
    if request is None:
        return {
            "enabled": bool(current["live_registration_enabled"]),
            **{key: current[config_key] for key, config_key in keys.items()},
            **direction_evidence,
            "source": "server_state", "motor_active": motor_active,
        }
    if not isinstance(request, dict) or type(request.get("enabled")) is not bool:
        raise ValueError("recording registration must contain an explicit enabled boolean")
    try:
        raw_direction = float(request["direction"])
        if raw_direction not in (-1.0, 1.0):
            raise ValueError("registration direction must be +1 or -1")
        direction = int(raw_direction)
        values = {key: float(request[key]) for key in keys if key != "direction"}
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError("registration calibration must be finite")
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError("recording registration is incomplete") from exc
    snapshot = {
        "enabled": request["enabled"], "direction": direction, **values,
        **direction_evidence,
        "source": "recording_request", "motor_active": motor_active,
    }
    if motor_active:
        actual = _recording_registration_snapshot(None, current, motor_active)
        if any(snapshot[key] != actual[key] for key in ("enabled", *keys)):
            raise ValueError("recording calibration differs from active motor scan; stop scan before changing it")
    return snapshot


def start_pointcloud_recording(registration=None, *, quick_check=None):
    validate_range_quick_check(quick_check)
    snapshot = _recording_registration_snapshot(
        registration, gimbal_scan["config"], bool(gimbal_scan["enabled"])
    )
    if registration is not None and not gimbal_scan["enabled"]:
        config = dict(gimbal_scan["config"])
        config.update({
            "live_registration_enabled": snapshot["enabled"],
            "registration_direction": snapshot["direction"],
            "registration_zero_deg": snapshot["zero_deg"],
            "registration_mounting_yaw_deg": snapshot["mounting_yaw_deg"],
            "registration_mounting_roll_deg": snapshot["mounting_roll_deg"],
        })
        configure_live_scan(config)
        gimbal_scan["config"] = config
    assembler = live_scan_assembler
    if snapshot["enabled"] and assembler is not None:
        snapshot.update(assembler.clock_metadata(),
                        experimental_frame_period_ms=assembler.experimental_frame_period_ms)
    out_path = pointcloud_recorder.start(runtime_state["active_config"], registration=snapshot,
                                         quick_check=quick_check)
    _sync_recording_status()
    logger.info(f"📝 点云记录已开启: {out_path}")
    return out_path

def stop_pointcloud_recording():
    status = pointcloud_recorder.stop()
    _sync_recording_status()
    logger.info(f"🛑 点云记录已关闭: {status['path']} rows={status['rows']}")
    return status

def record_pointcloud_frame(frame, raw_packet=None):
    pointcloud_recorder.record_frame(frame, raw_packet)
    _sync_recording_status()


def _make_live_scan_assembler(config):
    """Validate registration calibration and build an inactive assembler."""
    period = None
    clock_mode = config.get("registration_clock_mode")
    if _uses_frame_counter_clock(config):
        try:
            if runtime_state.get("config_apply_failed"):
                raise ValueError("the last CFG apply failed and radar cadence is unknown")
            period = frame_period_from_metadata(runtime_state)
            commands = [line.split() for line in runtime_state["active_config"]["content"].splitlines()]
            modes = [words for words in commands if words and words[0] == "dfeDataOutputMode"]
            frames = [words for words in commands if words and words[0] == "frameCfg"]
            if modes != [["dfeDataOutputMode", "1"]] or len(frames[0]) != 9:
                raise ValueError("requires this demo's standard frameCfg and dfeDataOutputMode 1")
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Experimental frame clock requires a successfully applied standard radar CFG: {exc}") from exc
    return LiveScanAssembler(
        direction=int(config["registration_direction"]),
        zero_deg=float(config["registration_zero_deg"]),
        mounting_yaw_deg=float(config["registration_mounting_yaw_deg"]),
        mounting_roll_deg=float(config["registration_mounting_roll_deg"]),
        max_gap_s=float(config["registration_max_gap_s"]),
        max_query_duration_s=float(config["registration_max_query_duration_s"]),
        max_span_deg=float(config["registration_max_span_deg"]),
        stale_after_s=float(config["registration_stale_after_s"]),
        # Allow 800 profiles/s across a 100 ms encoder gap, plus a complete TCP batch.
        max_pending_frames=128 if runtime_state.get("data_source") == "tcp_rpf1" else 16,
        experimental_frame_period_ms=period,
        clock_mode=clock_mode,
        rf_latency_s=float(config.get("registration_rf_latency_s", 0.0)),
        rf_time_calibrated=config.get("registration_rf_time_calibrated", False),
        heading_compensation_enabled=config.get("registration_heading_compensation_enabled", False),
        heading_max_gap_s=float(config.get("registration_heading_max_gap_s", 0.2)),
        heading_max_step_deg=float(config.get("registration_heading_max_step_deg", 45.0)),
    )


def _experimental_frame_clock_enabled():
    return os.environ.get("RADAR_EXPERIMENTAL_FRAME_CLOCK") == "1"


def _uses_frame_counter_clock(config):
    mode = config.get("registration_clock_mode")
    return mode == FRAME_COUNTER_CLOCK or (mode is None and _experimental_frame_clock_enabled())


def configure_live_scan(config):
    """Replace the optional measured-angle assembler without opening hardware."""
    global live_scan_assembler
    previous = live_scan_assembler
    live_scan_assembler = None
    if previous is not None:
        previous.invalidate_map("registration_reconfigured", now_monotonic_s=time.monotonic())
        _record_live_map_resets(previous)
    if not config or not config.get("live_registration_enabled"):
        return
    live_scan_assembler = _make_live_scan_assembler(config)


def add_live_motor_sample(sample):
    assembler = live_scan_assembler
    if assembler is not None:
        turn = assembler.add_motor_sample(sample)
        _record_live_registration_events(assembler)
        if turn is not None:
            pointcloud_recorder.record_turn_diagnostics(turn)


def add_live_radar_frame(frame):
    assembler = live_scan_assembler
    if assembler is not None:
        assembler.add_frame(frame)
        _record_live_registration_events(assembler)


def add_live_heading_sample(sample):
    """Forward a timestamped external heading to the active live assembler."""
    assembler = live_scan_assembler
    if assembler is not None:
        assembler.add_heading_sample(sample)
        _record_live_registration_events(assembler)


def _record_live_registration_events(assembler):
    _record_live_map_resets(assembler)
    for event in assembler.drain_events():
        pointcloud_recorder.record_registration_event(event)


def _record_live_map_resets(assembler):
    for event in assembler.drain_map_resets():
        pointcloud_recorder.record_map_reset(event)


def get_live_scan_snapshot():
    assembler = live_scan_assembler
    if assembler is None:
        return {
            "state": "disabled", "points": [], "registered_frames": 0,
            "pending_frames": 0, "rejected_frames": {},
            "time_basis": HOST_PARSE_CLOCK, "rf_latency_s": 0.0,
            "rf_time_calibrated": False, "pose_compensated": False,
            "heading_compensation_enabled": False, "turntable_yaw_deg": None, "heading_deg": None,
        }
    snapshot = assembler.snapshot(now_monotonic_s=time.monotonic())
    _record_live_registration_events(assembler)
    return snapshot


def get_live_profile_delta(generation, after_seq, *, compact=False):
    assembler = live_scan_assembler
    if assembler is None:
        delta = {
            "state": "disabled", "generation": None, "oldest_seq": 0,
            "latest_seq": 0, "has_more": False, "truncated": False,
            "spokes": [], "time_basis": HOST_PARSE_CLOCK,
            "rf_latency_s": 0.0, "rf_time_calibrated": False,
        }
        if compact:
            delta["encoding"] = PROFILE_U16LE_ENCODING
        return delta
    return assembler.profile_delta(generation, after_seq, compact=compact)

def get_recording_status():
    _sync_recording_status()
    return pointcloud_recorder.status()


def get_runtime_health():
    status = radar_health.snapshot(recording=get_recording_status())
    status.update({
        "cfg_port": runtime_state["cfg_port"],
        "data_source": runtime_state.get("data_source", "serial_tlv"),
        "active_config": {
            "name": runtime_state["active_config"].get("name"),
            "sha256": runtime_state["active_config"].get("sha256"),
        },
    })
    return status


def _sync_recording_status():
    status = pointcloud_recorder.status()
    pointcloud_recording.update({
        "enabled": status["enabled"],
        "path": status["path"],
        "rows": status["rows"],
    })

def list_radar_acm_ports(qd4310_port=""):
    """Never probe a detected QDrive motor as a radar CLI/data port."""
    import glob
    motor_targets = {os.path.realpath(port) for port in list_qdrive_ports()}
    if qd4310_port and qd4310_port != "auto":
        motor_targets.add(os.path.realpath(qd4310_port))
    return [port for port in sorted(glob.glob('/dev/ttyACM*'))
            if os.path.realpath(port) not in motor_targets]


def validate_radar_ports_not_motor(args):
    motor_targets = {os.path.realpath(port) for port in list_qdrive_ports()}
    if args.qd4310_port and args.qd4310_port != "auto":
        motor_targets.add(os.path.realpath(args.qd4310_port))
    for name in ("cfg_port", "data_port"):
        port = getattr(args, name, "")
        if port and os.path.realpath(port) in motor_targets:
            raise ValueError(f"--{name} points to a QD4310 USB motor")


def stable_xds110_port(port):
    """Keep the detected XDS110 interface if Linux reassigns its ACM number."""
    if not port.startswith("/dev/ttyACM"):
        return port
    aliases = Path("/dev/serial/by-id").glob("usb-Texas_Instruments_XDS110*-if*")
    return next((str(alias) for alias in sorted(aliases) if os.path.realpath(alias) == port), port)


def auto_detect_ports(qd4310_port=""):
    ports = list_radar_acm_ports(qd4310_port)
    cfg_port = None
    data_port = None
    
    logger.info(f"🔍 启动暴力版全自动搜寻 (候选: {ports})...")
    for p in ports:
        test_s = None
        try:
            # 探测 115200 是否有 CLI 响应
            test_s = serial.Serial(p, 115200, timeout=1.0)
            # 【暴力唤醒】：快速击发 10 个回车，冲散残留垃圾数据
            for _ in range(10):
                test_s.write(b'\r\n')
                time.sleep(0.02)
                
            time.sleep(0.5)
            if test_s.in_waiting > 0:
                resp = test_s.read(test_s.in_waiting).decode('utf-8', errors='ignore')
                if 'mmwDemo:/>' in resp:
                    cfg_port = p
                    logger.info(f"  [SUCCESS] 强制找回配置口: {p}")
                    # 如果已经找到了，就没必要把缓冲区留给后面，清空它
                    test_s.flushInput()
        except Exception as e:
            logger.debug(f"  [Skip] {p}: {e}")
        finally:
            if test_s:
                try: test_s.close()
                except: pass
    
    if cfg_port:
        remaining = [p for p in ports if p != cfg_port]
        if remaining:
            data_port = remaining[0]
            logger.info(f"  [PROBE] 推测数据口: {data_port}")
            
    return cfg_port, data_port
global_cold_boot = True
CLI_ERROR = re.compile(r"\b(?:error|exception|assert(?:ion)?)\b", re.IGNORECASE)


def evaluate_cli_command_response(
    line: str, full_response: str, silence_streak: int, *, max_silence_streak: int = 5
) -> str | None:
    """Return the rejection reason for one CFG command, if any."""
    if CLI_ERROR.search(full_response):
        return f"雷达拒绝指令 {line}：{' '.join(full_response.split())}"
    if line.split(maxsplit=1)[:1] == ["sensorStart"] and (
        "mmwDemo:" not in full_response and not any(row.strip() == "Done" for row in full_response.splitlines())
    ):
        return f"雷达未确认 sensorStart：{' '.join(full_response.split()) or '无回执'}"
    if silence_streak >= max_silence_streak:
        return f"雷达连续 {silence_streak} 条指令无响应，最后一条：{line}"
    return None


def send_config_to_radar(cfg_port_name, config_file_path) -> bool | tuple[bool, str]:
    global global_cold_boot
    if not cfg_port_name:
        logger.error("❌ 找不到雷达配置端口")
        return False
        
    logger.info(f"🚀 [雷达底层重置版] 准备强袭下发配置 -> {cfg_port_name}...")
    try:
        # AWR2944 CLI 建议使用 0.5s 以上的超时
        cfg_port = serial.Serial(cfg_port_name, 115200, timeout=0.5) 
        
        # 【终极救命神技】：执行纯净版“硬件+软件”双修复位 (Hard & Soft Reset)！
        # TI AWR2944 的底层 DFE/通道参数在不掉电的情况下是被物理锁死的（强行覆写报错）。
        # 这里直接让雷达强制归零崩溃状态，把它扇醒！
        logger.info("  [Reset Sequence] 正在强行剥夺底层物理锁，将芯片轰入冷启动态...")
        # 【终极救命神技】：执行纯净版“软复位 (Soft Reboot)”！
        logger.info("  [Reset Sequence] 正在下发软重启指令，将芯片轰入纯净冷启动态...")
        try:
            # 1. 软打断
            cfg_port.write(b'sensorStop\r')
            time.sleep(0.3)
            cfg_port.reset_input_buffer()
            # 2. 软件重启
            cfg_port.write(b'resetDevice\r')
            logger.info("  [Wait Boot] 等待雷达内核重新加载并交出控制权 (最长 8s) ...")
            
            boot_timeout = time.time() + 8.0
            is_awake = False
            full_wake_resp = ""
            while time.time() < boot_timeout:
                cfg_port.write(b'\r')  # 不断敲门
                time.sleep(0.2)
                if cfg_port.in_waiting > 0:
                    resp = cfg_port.read(cfg_port.in_waiting).decode('utf-8', errors='ignore')
                    full_wake_resp += resp
                    if "mmwDemo:" in full_wake_resp or "Texas Instruments" in full_wake_resp:
                        is_awake = True
                        break
                        
            if is_awake:
                logger.info("  [BOOT OK] 雷达固件已苏醒！")
            else:
                logger.warning("  [BOOT WARN] 8秒内未收到明确苏醒旗语，强制放行试试...")
                
            time.sleep(0.5) 
            cfg_port.reset_input_buffer()
        except: pass

    except Exception as e:
        logger.error(f"❌ 无法打开配置口 {cfg_port_name}: {e}")
        return False

    try:
        # 路径健壮性增强：如果直接找不到，去 Config 目录下找
        if not os.path.exists(config_file_path):
            alt_path = os.path.join("/home/pi/Config", os.path.basename(config_file_path))
            if os.path.exists(alt_path):
                config_file_path = alt_path
            else:
                logger.error(f"❌ 配置文件不存在: {config_file_path} (且在 Config 目录下也未找到)")
                return False
                
        with open(config_file_path, 'r', encoding='utf-8') as f:
            lines = f.readlines()

        filtered_lines = []
        for line in lines:
            line_str = line.strip()
            # 由于我们现在有了物理级重启，不需要再搞什么阉割参数的脏活了！全盘照收！
            if line_str == "" or line_str.startswith("%"): continue
            filtered_lines.append(line_str)
            
        global_cold_boot = False # 第一次下发完毕后永远标为False

        # --- 【探测脉冲】：发送 \r\n 唤醒雷达提示符 ---
        logger.info("  [Port Probe] 正在唤醒雷达提示符...")
        cfg_port.write(b'\r\n')
        time.sleep(0.5)
        
        # 清空启动时的残留回响
        if cfg_port.in_waiting > 0:
            resp = cfg_port.read(cfg_port.in_waiting).decode('utf-8', errors='ignore')
            if 'mmwDemo:/>' in resp:
                logger.info("  [OK] 雷达 CLI 握手成功！")
            
        logger.info(f"开始下发 {len(filtered_lines)} 行脚本指令 (来自: {config_file_path})...")
        silence_streak = 0
        
        for line in filtered_lines:
            if line == "" or line.startswith("%"): continue
            
            # 【不可逾越的物理发射冷却】
            # 即便代码运行再快，TI 的底层 RTOS 也必须有几十毫秒的消化时间，否则必死机！
            time.sleep(0.05)
            
            # 【指令提速：设定基础等待】
            timeout_val = 0.3
            if any(cmd in line for cmd in ["calib", "sensorStart", "multiObjBeamForming", "cfarFovCfg", "compRangeBias", "measureRangeBias", "profileCfg"]):
                timeout_val = 1.0
            
            # 【核心护城河】：发射前强制清空上一条可能残留的幽灵回显，杜绝串口串台！
            try: cfg_port.reset_input_buffer()
            except: pass
            
            # 【致命警告】：TI 雷达控制台(CLI)规范终端字符【必须且只能】是回车(\r)！
            # 千万不要改成 \n 或 \r\n！这会导致部分配置命令被跳过执行（返回空），从而引发后续紧跟着的物理参数指令报错！
            cfg_port.write((line + '\r').encode('utf-8'))
            
            # 【快速读取雷达回显】
            prompt_found = False
            start_wait = time.time()
            full_response = ""
            
            while not prompt_found and (time.time() - start_wait < timeout_val):
                if cfg_port.in_waiting > 0:
                    chunk = cfg_port.read(cfg_port.in_waiting).decode('utf-8', errors='ignore')
                    full_response += chunk
                    # 强匹配 mmwDemo:/>
                    prompt_found = "mmwDemo:" in full_response
                    if prompt_found or CLI_ERROR.search(full_response):
                        break
                time.sleep(0.01)
            
            clean_resp = " ".join(full_response.split())
            silence_streak = 0 if clean_resp else silence_streak + 1
            error = evaluate_cli_command_response(line, full_response, silence_streak)
            if error:
                logger.error("  [Radar] %s", error)
                return False, error

            if prompt_found:
                logger.info(f"  [Radar] {line} -> ✅ OK")
            elif clean_resp:
                logger.info(f"  [Radar] {line} -> ⏳ {clean_resp}")
            else:
                logger.debug(f"  [Radar] {line} -> (Silent)")

        logger.info("✅ 雷达握手配置下发流程完毕!")
        time.sleep(0.5)
        return True
    except Exception as e:
        logger.error(f"❌ 下发配置过程报错: {e}")
        return False
    finally:
        try:
            cfg_port.close()
        except Exception as exc:
            logger.warning("关闭雷达配置串口失败: %s", exc)


def parse_radar_packet(raw_packet: bytes) -> dict:
    """Decode a complete TI packet, allowing padding after its declared TLVs."""
    packet_size = len(raw_packet)
    if packet_size < RADAR_PACKET_HEADER.size:
        raise ValueError(
            f"truncated radar packet header: received {packet_size} bytes, need {RADAR_PACKET_HEADER.size}"
        )
    magic, _, declared_size, _, frame_num, cpu_cycles, detected_objects, tlv_count, _ = (
        RADAR_PACKET_HEADER.unpack_from(raw_packet)
    )
    if magic != MAGIC_WORD:
        raise ValueError(f"frame {frame_num}: invalid radar packet magic at packet byte 0: {magic.hex(' ')}")
    if declared_size != packet_size:
        raise ValueError(
            f"frame {frame_num}: packet length mismatch, declared {declared_size} bytes, received {packet_size}"
        )

    points = []
    side_info = []
    range_profile = []
    tlv_types = []
    packet = memoryview(raw_packet)
    offset = RADAR_PACKET_HEADER.size
    for index in range(tlv_count):
        available = packet_size - offset
        if available < RADAR_TLV_HEADER.size:
            kind = struct.unpack_from("<I", packet, offset)[0] if available >= 4 else "unknown"
            raise ValueError(
                f"frame {frame_num} TLV {index}: truncated TLV header (type {kind}) at packet byte {offset}, "
                f"need {RADAR_TLV_HEADER.size} bytes, available {available}"
            )
        tlv_type, tlv_length = RADAR_TLV_HEADER.unpack_from(packet, offset)
        offset += RADAR_TLV_HEADER.size
        available = packet_size - offset
        if tlv_length > available:
            raise ValueError(
                f"frame {frame_num} TLV {index}: truncated TLV payload at packet byte {offset}, "
                f"type {tlv_type}, declared {tlv_length} bytes, available {available}"
            )
        item_size = RADAR_TLV_ITEM_SIZES.get(tlv_type)
        if item_size is not None and tlv_length % item_size:
            raise ValueError(
                f"frame {frame_num} TLV {index}: type {tlv_type} length {tlv_length} at packet byte {offset} "
                f"must be a multiple of {item_size} bytes"
            )

        tlv_types.append(tlv_type)
        end = offset + tlv_length
        payload = packet[offset:end]
        if tlv_type == 1:
            points.extend(
                {"x": x, "y": y, "z": z, "v": v} for x, y, z, v in struct.iter_unpack("<ffff", payload)
            )
        elif tlv_type == 2:
            range_profile = list(struct.unpack(f"<{tlv_length // 2}H", payload))
        elif tlv_type == 7:
            # TI reports SNR and noise in units of 0.1 dB.
            side_info.extend(
                {"snr": snr / 10.0, "noise": noise / 10.0} for snr, noise in struct.iter_unpack("<hh", payload)
            )
        offset = end

    for point, side in zip(points, side_info):
        point.update(side)
    return {
        "frame_num": frame_num,
        "device_time_cpu_cycles": cpu_cycles,
        "detected_object_count": detected_objects,
        "points": points,
        "range_profile": range_profile,
        "tlv_types": tlv_types,
        "side_info_count": len(side_info),
        "has_side_info": bool(side_info),
    }


def _publish_radar_frame(frame, raw_packet=None):
    """Send a decoded frame through the live view and both recording paths."""
    global latest_radar_frame
    profile = frame["range_profile"]
    active_config = runtime_state["active_config"]
    frame["range_profile_config_sha256"] = active_config.get("sha256")
    if profile and frame.get("range_profile_bin_size_m") is None:
        # The existing bounded cache keys on CFG content and the number of FFT bins.
        frame["range_profile_bin_size_m"] = range_profile_bin_size_m(
            active_config.get("content"), len(profile)
        )
    else:
        frame.setdefault("range_profile_bin_size_m", None)
    latest_radar_frame = frame
    radar_health.mark_frame(frame["frame_num"])
    add_live_radar_frame(frame)
    record_pointcloud_frame(frame, raw_packet)
    recording_frame = dict(frame)
    host_monotonic_s = frame["host_monotonic_s"]
    recording_frame["camera_sync"] = camera_sync_metadata(host_monotonic_s)
    recording_frame["sensor_pose"] = sensor_pose_metadata(host_monotonic_s)
    record_radar_camera_frame(recording_frame)


class RadarDataSource(ABC):
    """A radar frame producer owned by a single service thread."""

    data_source: str

    @abstractmethod
    def run(self, stop_event: threading.Event | None = None) -> None:
        """Read and publish frames until stopped."""


class SerialTlvSource(RadarDataSource):
    data_source = "serial_tlv"

    def __init__(self, data_port_name, baud_rate, log_file=""):
        self.data_port_name = data_port_name
        self.baud_rate = baud_rate
        self.log_file = log_file

    def run(self, stop_event=None):
        runtime_state["data_source"] = self.data_source
        data_port_name, baud_rate = self.data_port_name, self.baud_rate
        buffer = bytearray()
        stats = {"count": 0, "last": time.time(), "last_tlv": time.time()}
        MAX_PACKET_LEN = 1024 * 1024

        try:
            ser = serial.Serial(data_port_name, baud_rate, timeout=1)
            ser.reset_input_buffer()
            radar_health.mark_serial_open(data_port_name)
            logger.info(f"✅ [Engine 3.27+] 解析引擎就绪: {data_port_name}")
        except Exception as e:
            radar_health.mark_error(e, disconnected=True)
            logger.error(f"❌ 无法开启数据口: {e}"); return

        while stop_event is None or not stop_event.is_set():
            try:
                if ser.in_waiting > 0:
                    chunk = ser.read(ser.in_waiting)
                    buffer.extend(chunk)
                    radar_health.mark_bytes(len(chunk))
                    stats["count"] += len(chunk)

                    if time.time() - stats["last"] > 5:
                        logger.info(f"💓 [LIVE] T:{stats['count']} bytes | Buffer:{len(buffer)}")
                        stats["last"] = time.time()

                # 【无情刮痧机器】：只要手里还有牌，就疯狂把它解包出去直到耗干！
                progress_made = False
                while len(buffer) >= RADAR_PACKET_HEADER.size:
                    m_idx = buffer.find(MAGIC_WORD)
                    if m_idx == -1:
                        if len(buffer) > 65536: buffer = buffer[-4096:]
                        break # 连魔数都没有，跳出等喂饭
                    if m_idx > 0: buffer = buffer[m_idx:]
                    if len(buffer) < RADAR_PACKET_HEADER.size: break

                    _, _, p_len, _, frame_num, *_ = RADAR_PACKET_HEADER.unpack_from(buffer)
                    if not RADAR_PACKET_HEADER.size <= p_len <= MAX_PACKET_LEN:
                        radar_health.mark_malformed_packet(
                            f"frame {frame_num}: invalid radar packet length {p_len} bytes at packet byte 12, "
                            f"expected {RADAR_PACKET_HEADER.size} to {MAX_PACKET_LEN} bytes"
                        )
                        buffer = buffer[len(MAGIC_WORD):]
                        continue

                    if len(buffer) < p_len: break # 这一帧还没吐完，保留现场，去等喂饭

                    raw_packet = bytes(buffer[:p_len])
                    try:
                        frame = parse_radar_packet(raw_packet)
                    except ValueError as exc:
                        radar_health.mark_malformed_packet(exc)
                        # A damaged packet can include the next frame's header inside its declared length.
                        buffer = buffer[len(MAGIC_WORD):]
                        continue
                    buffer = buffer[p_len:]
                    progress_made = True
                    frame.update({
                        "host_time_s": time.time(),
                        "host_monotonic_s": time.monotonic(),
                    })
                    _publish_radar_frame(frame, raw_packet)
                    if time.time() - stats["last_tlv"] > 5:
                        logger.info(
                            f"📦 [TLV] frame={frame['frame_num']} types={frame['tlv_types']} "
                            f"points={len(frame['points'])} sideInfo={frame['side_info_count']}"
                        )
                        stats["last_tlv"] = time.time()

                # 【CPU 退烧药】：如果这一圈下来根本没东西吃，也没有任何成功开包的帧，必须休眠释放 CPU！
                if not progress_made and ser.in_waiting == 0:
                    time.sleep(0.005)

            except Exception as e:
                err_msg = str(e)
                radar_health.mark_error(e, disconnected=("Input/output error" in err_msg or "Errno 5" in err_msg))
                if "Input/output error" in err_msg or "Errno 5" in err_msg:
                    # 物理拔插或设备离线导致的端口句柄失效，不再无限刷屏报错，静默等待重连或重启
                    time.sleep(2)
                    try:
                        ser.close()
                    except Exception:
                        pass
                    while stop_event is None or not stop_event.is_set():
                        try:
                            ser = serial.Serial(data_port_name, baud_rate, timeout=1)
                            ser.reset_input_buffer()
                            radar_health.mark_serial_open(data_port_name)
                            logger.info(f"Radar data port reconnected: {data_port_name}")
                            break
                        except Exception as reconnect_error:
                            radar_health.mark_error(reconnect_error, disconnected=True)
                            time.sleep(2)
                else:
                    logger.error(f"⚠️ 核心引擎跑飞: {e}，正在尝试自愈...")
                    time.sleep(1)

                # 自愈：清空缓冲区并尝试重新获取端口掌控
                buffer = bytearray()
                try: ser.reset_input_buffer()
                except: pass

        try:
            ser.close()
        except Exception:
            pass
        radar_health.mark_serial_closed()


def radar_serial_thread(data_port_name, baud_rate, log_file="", stop_event=None):
    """Compatibility entry point for the original radar data UART worker."""
    SerialTlvSource(data_port_name, baud_rate, log_file).run(stop_event)


class TcpRpf1Source(RadarDataSource):
    """Read bounded RPF1 batches from one TCP peer at a time."""

    data_source = "tcp_rpf1"

    def __init__(self, host, port, *, mode="listen", read_bytes=65536,
                 io_timeout_s=0.05, reconnect_delay_s=0.1):
        if mode not in ("listen", "connect"):
            raise ValueError("RPF1 mode must be listen or connect")
        if not isinstance(host, str) or not host.strip():
            raise ValueError("RPF1 host must be nonempty")
        minimum_port = 1 if mode == "connect" else 0
        if type(port) is not int or not minimum_port <= port <= 65535:
            raise ValueError(f"RPF1 {mode} port must be in {minimum_port}..65535")
        if type(read_bytes) is not int or not 1 <= read_bytes <= MAX_FEED_BYTES:
            raise ValueError(f"RPF1 read_bytes must be in 1..{MAX_FEED_BYTES}")
        if not math.isfinite(io_timeout_s) or io_timeout_s <= 0:
            raise ValueError("RPF1 I/O timeout must be positive and finite")
        if not math.isfinite(reconnect_delay_s) or reconnect_delay_s < 0:
            raise ValueError("RPF1 reconnect delay must be nonnegative and finite")
        self.host = host.strip()
        self.port = port
        self.mode = mode
        self.read_bytes = read_bytes
        self.io_timeout_s = io_timeout_s
        self.reconnect_delay_s = reconnect_delay_s
        self.ready_event = threading.Event()
        self.bound_address = None

    def run(self, stop_event=None):
        runtime_state["data_source"] = self.data_source
        stop = stop_event if stop_event is not None else threading.Event()
        if self.mode == "listen":
            try:
                self._listen(stop)
            except OSError as exc:
                radar_health.mark_error(exc, disconnected=True)
                logger.error("RPF1 listener failed on %s:%s: %s", self.host, self.port, exc)
            return

        while not stop.is_set():
            try:
                connection = socket.create_connection((self.host, self.port), timeout=self.io_timeout_s)
            except OSError as exc:
                radar_health.mark_error(exc, disconnected=True)
            else:
                self._read_connection(connection, stop)
            stop.wait(self.reconnect_delay_s)

    def _listen(self, stop):
        self.ready_event.clear()
        self.bound_address = None
        if stop.is_set():
            return
        family = socket.AF_INET6 if ":" in self.host else socket.AF_INET
        with socket.create_server((self.host, self.port), family=family) as listener:
            listener.settimeout(self.io_timeout_s)
            self.bound_address = listener.getsockname()
            self.ready_event.set()
            logger.info("RPF1 listening on %s", self.bound_address)
            while not stop.is_set():
                try:
                    connection, _ = listener.accept()
                except TimeoutError:
                    continue
                self._read_connection(connection, stop)

    def _read_connection(self, connection, stop):
        with connection:
            if stop.is_set():
                return
            decoder = ProfileDecoder()
            try:
                connection.settimeout(self.io_timeout_s)
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                radar_health.mark_tcp_open()
                while not stop.is_set():
                    try:
                        chunk = connection.recv(self.read_bytes)
                    except TimeoutError:
                        continue
                    if not chunk:
                        if decoder.buffered_bytes:
                            radar_health.mark_malformed_packet("truncated RPF1 stream at EOF")
                        return

                    received_host_ns = time.monotonic_ns()
                    host_time_s = time.time()
                    try:
                        batches = decoder.feed(chunk, received_host_ns=received_host_ns)
                    except StreamFormatError as exc:
                        # TCP can deliver a valid batch and a corrupt successor in one read.
                        self._publish_batches(exc.accepted_batches, host_time_s)
                        radar_health.mark_malformed_packet(exc)
                        return
                    self._publish_batches(batches, host_time_s)
            except OSError as exc:
                radar_health.mark_error(exc, disconnected=True)
            finally:
                radar_health.mark_data_closed()

    @staticmethod
    def _publish_batches(batches, host_time_s):
        for batch in batches:
            radar_health.mark_bytes(RPF1_HEADER.size + sum(
                RPF1_RECORD.size + len(sample.bins_u16le) for sample in batch.samples
            ))
            for sample in batch.samples:
                # RPF1 angle is source metadata. The assembler gets angle brackets
                # separately from add_live_motor_sample, using the local receive clock.
                frame = sample_to_radar_frame(
                    sample, received_host_ns=batch.received_host_ns, host_time_s=host_time_s,
                    host_monotonic_s=batch.received_host_ns / 1_000_000_000,
                )
                _publish_radar_frame(frame, raw_packet=None)


# WebSocket 广播与指令处理逻辑
async def handle_client(websocket):
    logger.info("📱 客户端已建立 Webhook 连接! 正在启动指令同步...")
    last_sent_frame = -1

    async def upload_config(filename, revision):
        # Leave the same connection free to receive stop and status commands.
        result = await asyncio.to_thread(config_manager.upload, filename, revision)
        result["type"] = "upload_config_status"
        await websocket.send(json.dumps(result))
    
    # 创建一个监听任务用于接收前端发来的指令
    async def receive_commands():
        global ARGS  # 提取全局参数以便动态修改
        upload_task = None
        try:
            async for message in websocket:
                try:
                    cmd = json.loads(message)
                    if not isinstance(cmd, dict):
                        await websocket.send(json.dumps({"type": "command_error", "message": "command must be a JSON object"}))
                        continue
                    ctype = cmd.get("type")
                    if ctype == "list_configs":
                        result = config_manager.list_configs()
                        result["type"] = "config_list"
                        result["active_filename"] = runtime_state["active_config"].get("name")
                        result["github_destination"] = config_manager.github_destination
                        await websocket.send(json.dumps(result))
                    
                    elif ctype == "read_config":
                        result = config_manager.read(cmd.get("filename"))
                        response_type = "config_content" if result.pop("success") else "config_error"
                        result["type"] = response_type
                        await websocket.send(json.dumps(result))
                    
                    elif ctype == "save_config":
                        result = config_manager.save(cmd.get("filename"), cmd.get("content"))
                        result["type"] = "save_status"
                        await websocket.send(json.dumps(result))

                    elif ctype == "delete_config":
                        result = config_manager.delete(
                            cmd.get("filename"), cmd.get("revision"), runtime_state["active_config"].get("name")
                        )
                        result["type"] = "delete_config_status"
                        await websocket.send(json.dumps(result))

                    elif ctype == "upload_config":
                        if upload_task is None or upload_task.done():
                            upload_task = asyncio.create_task(upload_config(cmd.get("filename"), cmd.get("revision")))

                    elif ctype == "apply_config":
                        frame_counter_clock = _uses_frame_counter_clock(gimbal_scan.get("config", {}))
                        if frame_counter_clock and (
                                gimbal_scan["enabled"] or pointcloud_recorder.status()["enabled"]):
                            result = {"success": False, "message":
                                      "Stop motor scan and recording before applying CFG with experimental frame clock"}
                        else:
                            if frame_counter_clock:
                                configure_live_scan(None)
                            result = config_manager.apply(
                                cmd.get("filename"), cmd.get("content"), runtime_state["cfg_port"], send_config_to_radar
                            )
                            # Keep the last successful snapshot, but do not trust its cadence after a failed apply.
                            runtime_state["config_apply_failed"] = not result["success"]
                        if result["success"]:
                            runtime_state["active_config"] = result.pop("active_config")
                        result["type"] = "apply_status"
                        await websocket.send(json.dumps(result))

                    elif ctype == "pointcloud_record":
                        action = cmd.get("action")
                        if action == "start":
                            try:
                                path = start_pointcloud_recording(cmd.get("registration"),
                                                                 quick_check=cmd.get("quick_check"))
                            except (ValueError, OSError) as exc:
                                status = get_recording_status()
                                status.update({
                                    "type": "pointcloud_record_status", "recording": status["enabled"],
                                    "success": False, "message": str(exc),
                                })
                                await websocket.send(json.dumps(status))
                                continue
                            status = get_recording_status()
                            capture_id = status.get("capture_id") or (Path(path).name if path else "")
                            status.update({
                                "type": "pointcloud_record_status", "recording": True,
                                "path": path, "capture_id": capture_id,
                            })
                            await websocket.send(json.dumps(status))
                        elif action == "stop":
                            status = stop_pointcloud_recording()
                            capture_id = status.get("capture_id") or (
                                Path(status["path"]).name if status.get("path") else ""
                            )
                            status.update({
                                "type": "pointcloud_record_status", "recording": False,
                                "enabled": False, "capture_id": capture_id,
                            })
                            await websocket.send(json.dumps(status))
                        elif action == "status":
                            status = get_recording_status()
                            status["type"] = "pointcloud_record_status"
                            status["recording"] = status["enabled"]
                            if not status.get("capture_id") and status.get("path"):
                                status["capture_id"] = Path(status["path"]).name
                            await websocket.send(json.dumps(status))
                    elif ctype == "radar_camera_record":
                        action = cmd.get("action")
                        if action == "start":
                            path = start_radar_camera_recording()
                            await websocket.send(json.dumps({
                                "type": "radar_camera_record_status", "recording": True, "path": str(path)
                            }))
                        elif action == "stop":
                            path = stop_radar_camera_recording()
                            await websocket.send(json.dumps({
                                "type": "radar_camera_record_status", "recording": False, "path": path
                            }))
                        elif action == "status":
                            status = get_radar_camera_recording_status()
                            status.update({"type": "radar_camera_record_status", "recording": status["enabled"]})
                            await websocket.send(json.dumps(status))
                    elif ctype == "system_health":
                        status = get_runtime_health()
                        status["type"] = "system_health_status"
                        await websocket.send(json.dumps(status))
                    elif ctype == "replay":
                        action = cmd.get("action")
                        try:
                            if action == "list":
                                await websocket.send(json.dumps({
                                    "type": "replay_capture_list", "captures": capture_catalog.list_captures()
                                }))
                            elif action == "frame":
                                selection = cmd.get("capture_id"), cmd.get("record_index")
                                if cmd.get("include_intensity") is True:
                                    window = "fixed_zero" if cmd.get("intensity_window") == "fixed_zero" else "rolling"
                                    frame = await asyncio.to_thread(capture_catalog.get_frame, *selection,
                                                                    include_intensity=True, intensity_window=window)
                                else:
                                    frame = capture_catalog.get_frame(*selection)
                                await websocket.send(json.dumps({
                                    "type": "replay_frame", "capture_id": cmd.get("capture_id"),
                                    "request_id": cmd.get("request_id"), "frame": frame
                                }))
                            elif action == "frames":
                                offset = cmd.get("offset", 0)
                                limit = cmd.get("limit", 200)
                                frames = list(capture_catalog.iter_frame_summaries(
                                    cmd.get("capture_id"), offset=offset, limit=limit
                                ))
                                await websocket.send(json.dumps({
                                    "type": "replay_frame_list", "capture_id": cmd.get("capture_id"),
                                    "offset": int(offset), "frames": frames,
                                    "has_more": len(frames) == min(200, max(1, int(limit)))
                                }))
                            elif action == "analysis":
                                analysis = await asyncio.to_thread(
                                    capture_catalog.get_analysis, cmd.get("capture_id")
                                )
                                await websocket.send(json.dumps({
                                    "type": "replay_analysis",
                                    "capture_id": cmd.get("capture_id"),
                                    "analysis": analysis,
                                }))
                            else:
                                await websocket.send(json.dumps({"type": "command_error", "message": "unknown replay action"}))
                        except (CaptureAccessError, OSError, UnicodeError, ValueError, json.JSONDecodeError) as exc:
                            await websocket.send(json.dumps({"type": "replay_error", "message": str(exc)}))
                    elif ctype == "gimbal_scan":
                        action = cmd.get("action")
                        params = cmd.get("params") or {}
                        if action == "start":
                            ok, message = start_gimbal_scan(params)
                            if ok and gimbal_scan["config"].get("mode") == "qd4310":
                                gimbal_scan["owner"] = websocket
                            payload = get_gimbal_scan_status()
                            payload.update({"success": ok, "message": message})
                            await websocket.send(json.dumps(payload))
                        elif action == "stop":
                            ok, message = stop_gimbal_scan()
                            payload = get_gimbal_scan_status()
                            payload.update({"success": ok, "message": message})
                            await websocket.send(json.dumps(payload))
                        elif action in ("set_speed", "speed"):
                            ok, message = set_qd4310_speed(params.get("rpm"), params.get("direction"))
                            payload = get_gimbal_scan_status()
                            payload.update({"success": ok, "message": message})
                            await websocket.send(json.dumps(payload))
                        elif action == "status":
                            await websocket.send(json.dumps(get_gimbal_scan_status()))
                        else:
                            await websocket.send(json.dumps({"type": "command_error", "message": "unknown gimbal action"}))
                    else:
                        await websocket.send(json.dumps({"type": "command_error", "message": "unknown command"}))

                except Exception as e:
                    await websocket.send(json.dumps({"type": "command_error", "message": str(e)}))
                    logger.error(f"❌ 指令处理解析错误: {e}")
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            if gimbal_scan.get("owner") is websocket:
                stop_gimbal_scan()
            if upload_task is not None:
                upload_task.cancel()
                await asyncio.gather(upload_task, return_exceptions=True)

    # 创建一个推流任务
    async def stream_data():
        nonlocal last_sent_frame
        last_profile_generation = None
        last_profile_seq = 0
        pending_profile_more = False
        try:
            while True:
                if latest_radar_frame["frame_num"] != last_sent_frame or pending_profile_more:
                    # 如果不是命令包，则发送雷达点云包
                    try:
                        frame = dict(latest_radar_frame)
                        frame["pointcloud_recording"] = get_recording_status()
                        frame["runtime_health"] = get_runtime_health()
                        frame["camera_sync"] = camera_sync_metadata(
                            frame.get("host_monotonic_s", time.monotonic())
                        )
                        frame["sensor_pose"] = sensor_pose_metadata(
                            frame.get("host_monotonic_s", time.monotonic())
                        )
                        frame["camera_projection"] = camera_projection_metadata(frame)
                        if gimbal_scan["enabled"] and gimbal_scan["config"].get("mode") == "motor":
                            yaw_deg = motor_scan_angle_deg()
                            gimbal_scan["yaw_actual_deg"] = yaw_deg
                            gimbal_scan["combined_points"] = [rotate_point_xy(pt, yaw_deg) for pt in frame.get("points", [])]
                            gimbal_scan["last_update_s"] = time.time()
                        live_status = get_live_scan_snapshot()
                        profile_batch = get_live_profile_delta(
                            last_profile_generation, last_profile_seq, compact=True
                        )
                        if live_status["state"] != "disabled":
                            gimbal_scan["combined_points"] = live_status["points"]
                            if live_status.get("last_yaw_deg") is not None:
                                gimbal_scan["yaw_actual_deg"] = live_status["last_yaw_deg"]
                        live_metadata = dict(live_status)
                        live_metadata["points"] = len(live_status["points"])
                        frame["gimbal_scan"] = {
                            "enabled": gimbal_scan["enabled"],
                            "status": gimbal_scan["status"],
                            "cycle": gimbal_scan["cycle"],
                            "endpoint": gimbal_scan["endpoint"],
                            "yaw_actual_deg": gimbal_scan["yaw_actual_deg"],
                            "pitch_actual_deg": gimbal_scan["pitch_actual_deg"],
                            "direction": gimbal_scan["direction"],
                            "rpm": gimbal_scan["rpm"],
                            "mode": gimbal_scan["config"].get("mode"),
                            "poll_policy": gimbal_scan["poll_policy"],
                            "poll_skipped_slots": gimbal_scan["poll_skipped_slots"],
                            "port_configured": bool(gimbal_scan["config"].get("qd4310_port")),
                            "frame_angle_deg": gimbal_scan["frame_angle_deg"],
                            "points": gimbal_scan["combined_points"],
                            "live_registration": live_metadata,
                            "intensity_ppi": profile_batch,
                            "last_update_s": gimbal_scan["last_update_s"],
                            "last_error": gimbal_scan["last_error"]
                        }
                        await websocket.send(json.dumps(frame))
                        last_profile_generation = profile_batch["generation"]
                        last_profile_seq = profile_batch["latest_seq"]
                        pending_profile_more = profile_batch["has_more"]
                        last_sent_frame = latest_radar_frame["frame_num"]
                    except: break
                await asyncio.sleep(0.04) # 约 25Hz 推送
        except websockets.exceptions.ConnectionClosed:
            pass

    # 并行执行两个任务
    await asyncio.gather(receive_commands(), stream_data())

async def main_ws_server(port):
    logger.info(f"🌐 远程交互 WebSocket 服务器已就绪: ws://0.0.0.0:{port}")
    async with websockets.serve(handle_client, "0.0.0.0", port):
        await asyncio.Future() 


def run_websocket_server(port):
    """Run the WebSocket server and always release the optional camera owner."""
    try:
        asyncio.run(main_ws_server(port))
    except KeyboardInterrupt:
        print("\n中枢已关闭。")
    finally:
        stop_gimbal_scan()
        thread = gimbal_scan.get("thread")
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        stop_radar_camera_recording()
        stop_camera_services()


def run_motor_only_server(args):
    """Serve the camera and USB motor UI without opening radar serial ports."""
    if not args.qd4310_port:
        raise ValueError("--motor-only requires --qd4310-port")
    logger.warning("Motor-only mode: radar serial detection and radar stream are disabled")
    if args.enable_camera:
        start_camera_services(
            args.camera_config,
            args.camera_http_host,
            args.camera_http_port,
            args.camera_public_base_url,
        )
    run_websocket_server(args.ws_port)


def build_arg_parser():
    parser = argparse.ArgumentParser(description="雷达【远程交互版服务器】")
    parser.add_argument('--cfg_port', type=str, default='')
    parser.add_argument('--data_port', type=str, default='')
    parser.add_argument('--data-source', choices=('serial', 'tcp-rpf1'), default='serial',
                        help='radar data transport (default: serial TLV)')
    parser.add_argument('--rpf1-host', default='127.0.0.1', help='RPF1 bind or destination host')
    parser.add_argument('--rpf1-port', type=int, default=9100)
    parser.add_argument('--rpf1-mode', choices=('listen', 'connect'), default='listen')
    parser.add_argument('--baud', type=int, default=3125000)
    parser.add_argument('--cfg_file', type=str, default='')
    parser.add_argument('--ws_port', type=int, default=8765)
    parser.add_argument('--log_file', type=str, default='')
    parser.add_argument('--gimbal_port', type=str, default='/dev/ttyUSB0')
    parser.add_argument('--qd4310-port', type=str, default='',
                        help='QD4310 USB serial device, auto for one detected QDrive; blank disables USB motor control')
    parser.add_argument('--motor-only', action='store_true',
                        help='serve QD4310 and optional camera without probing radar serial ports')
    parser.add_argument('--enable-camera', action='store_true',
                        help='start the optional single-owner camera service')
    parser.add_argument('--camera-config', type=str,
                        default=str(Path(config_dir) / 'tools' / 'camera' / 'camera_config.cfg'))
    parser.add_argument('--camera-http-host', type=str, default='0.0.0.0')
    parser.add_argument('--camera-http-port', type=int, default=8081)
    parser.add_argument('--camera-public-base-url', type=str, default='',
                        help='browser-reachable base URL, for example http://192.168.33.30:8081')
    parser.add_argument('--camera-calibration', type=str, default='',
                        help='validated radar-camera calibration JSON; projection remains disabled when omitted')
    return parser


def create_radar_data_source(args):
    """Build the selected source without opening a serial port or socket."""
    if args.data_source == "serial":
        return SerialTlvSource(args.data_port, args.baud, args.log_file)
    if args.data_source == "tcp-rpf1":
        return TcpRpf1Source(args.rpf1_host, args.rpf1_port, mode=args.rpf1_mode)
    raise ValueError(f"unknown radar data source: {args.data_source}")


def _prepare_serial_radar_ports(args):
    validate_radar_ports_not_motor(args)

    # 自动探测逻辑集成
    logger.info("⏳ 正在自动识别雷达串口映射...")
    d_cfg, d_data = auto_detect_ports(args.qd4310_port)

    sys_ports = list_radar_acm_ports(args.qd4310_port)

    # 智能选择：如果写死的参数不存在，依次降级：
    # 1. 尝试使用全自动探测出的可用端口 (d_cfg / d_data)
    # 2. 如果雷达挂起装死导致探测不到，强制从当前系统中实际插着的 ACM 列表里按顺序认领！
    if args.cfg_port and os.path.exists(args.cfg_port): real_cfg_port = args.cfg_port
    elif d_cfg: real_cfg_port = d_cfg
    else: real_cfg_port = sys_ports[0] if sys_ports else ('' if args.qd4310_port else '/dev/ttyACM0')

    if args.data_port and os.path.exists(args.data_port): real_data_port = args.data_port
    elif d_data: real_data_port = d_data
    else:
        rem_ports = [p for p in sys_ports if os.path.realpath(p) != os.path.realpath(real_cfg_port)]
        real_data_port = rem_ports[0] if rem_ports else ('' if args.qd4310_port else '/dev/ttyACM1')

    real_cfg_port = stable_xds110_port(real_cfg_port)
    real_data_port = stable_xds110_port(real_data_port)
    logger.info(f"📍 最终映射确定: Config={real_cfg_port}, Data={real_data_port}")
    # WebSocket 配置下发必须使用自动探测后的真实端口，而不是空的启动参数。
    args.cfg_port = real_cfg_port
    args.data_port = real_data_port
    runtime_state["cfg_port"] = real_cfg_port
    runtime_state["data_port"] = real_data_port

    # 等待端口上线且未被占用的自愈容错逻辑
    logger.info(f"⏳ 等待雷达串口连接与就绪 ({real_cfg_port}, {real_data_port})...")
    wait_tic = 0
    while True:
        if os.path.exists(real_cfg_port) and os.path.exists(real_data_port):
            s1 = None
            s2 = None
            try:
                # 试开一下，确保没有被残留的孤儿进程独占（Errno 16）
                s1 = serial.Serial(real_cfg_port, 115200, timeout=0)
                s2 = serial.Serial(real_data_port, args.baud, timeout=0)
                logger.info("✅ 雷达串口已上线并处于空闲状态！")
                break
            except serial.SerialException as e:
                err_msg = str(e)
                if wait_tic == 0:
                    if "Device or resource busy" in err_msg:
                        logger.warning(f"⚠️ 端口被占用 ({err_msg.split(':')[-1].strip()})，持续释放资源并等待控制权...")
                    elif "Permission denied" in err_msg:
                        logger.warning(f"⚠️ 端口权限不足，等待 udev 规则赋予权限...")
            finally:
                if s1:
                    try: s1.close()
                    except: pass
                if s2:
                    try: s2.close()
                    except: pass
        wait_tic += 1
        time.sleep(1.0)


def run_radar_data_server(args, *, source: RadarDataSource | None = None):
    """Prepare the selected data transport and own its reader thread."""
    if args.data_source == "serial":
        _prepare_serial_radar_ports(args)
    if source is None:
        source = create_radar_data_source(args)
    if args.data_source == "tcp-rpf1":
        # An explicitly configured CLI port remains available for manual CFG commands.
        args.data_port = ""
        if args.cfg_port:
            validate_radar_ports_not_motor(args)
        runtime_state.update(cfg_port=args.cfg_port, data_port="")
    runtime_state["data_source"] = source.data_source

    # Leave CFG changes to the operator through the web client.
    if args.cfg_file:
        logger.warning(f"🚧 启动参数屏蔽: 虽收到 {args.cfg_file}，但为保护雷达硬件状态，已禁止后台自动下发。请在网页端手动下发。")

    stop = threading.Event()
    thread = threading.Thread(target=source.run, args=(stop,), daemon=True)
    thread.start()
    try:
        if args.enable_camera:
            start_camera_services(
                args.camera_config,
                args.camera_http_host,
                args.camera_http_port,
                args.camera_public_base_url,
            )
        run_websocket_server(args.ws_port)
    finally:
        stop.set()
        thread.join(timeout=2)


if __name__ == "__main__":
    parser = build_arg_parser()
    ARGS = parser.parse_args()
    tcp_source = None
    if ARGS.data_source == "tcp-rpf1" and not ARGS.motor_only:
        try:
            tcp_source = create_radar_data_source(ARGS)
        except ValueError as exc:
            parser.error(str(exc))
    gimbal_scan["config"]["servo_port"] = ARGS.gimbal_port
    gimbal_scan["config"]["qd4310_port"] = ARGS.qd4310_port
    if ARGS.camera_calibration:
        try:
            load_camera_calibration(ARGS.camera_calibration)
            logger.info(f"Loaded radar-camera calibration {active_calibration_id}")
        except CalibrationError as error:
            logger.error(f"Camera projection disabled: invalid calibration: {error}")
    
    # 【战前清场】：自动猎杀全系统内所有残留的前代 radar_server.py 进程
    import os, signal
    current_pid = os.getpid()
    try:
        pids = [int(p) for p in os.listdir('/proc') if p.isdigit()]
        for pid in pids:
            if pid == current_pid: continue
            try:
                with open(f'/proc/{pid}/cmdline', 'r', encoding='utf-8', errors='ignore') as f:
                    cmdline = f.read().replace('\x00', ' ')
                    if 'radar_server.py' in cmdline and 'python' in cmdline:
                        logger.warning(f"🧹 发现残存前代环境影子 (PID: {pid})，正在强制扫除...")
                        os.kill(pid, signal.SIGKILL)
            except: pass
    except Exception as e:
        logger.debug(f"进程清理跳过: {e}")

    # 【独断专行】：系统级单例锁，杜绝一切多开进程抢夺串口的灵异现象！
    import fcntl
    lock_file = open('/tmp/radar_server.lock', 'w')
    try:
        fcntl.lockf(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except IOError:
        logger.error("🛑 检测到旧的 radar_server 仍在后台运行（可能是 systemd 守护进程或另一终端）！")
        logger.error("👉 为保护雷达串口状态机，本次启动已被自动拦截。请先彻底 kill 前代进程！")
        sys.exit(1)

    if ARGS.motor_only:
        try:
            run_motor_only_server(ARGS)
        except ValueError as exc:
            parser.error(str(exc))
        sys.exit(0)

    try:
        run_radar_data_server(ARGS, source=tcp_source)
    except ValueError as exc:
        parser.error(str(exc))
