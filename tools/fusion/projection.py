"""Pure pinhole projection; hardware motion is intentionally absent."""
from collections.abc import Mapping
from functools import partial
import math

from .calibration import RadarCameraCalibration


def project_radar_point(point_radar_m, calibration: RadarCameraCalibration, pose=None, *, clip_to_image=False):
    x, y, z = point_radar_m; r = calibration.rotation_radar_to_camera; t = calibration.translation_radar_to_camera_m
    if calibration.mount_mode == "fixed_camera" and pose is not None:
        yaw = math.radians(float(pose.yaw_deg))
        x, y = math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y
    xc, yc, zc = (sum(r[i][j] * (x, y, z)[j] for j in range(3)) + t[i] for i in range(3))
    if zc <= 0: return None
    xn, yn = xc / zc, yc / zc; k1, k2, p1, p2, k3 = calibration.distortion; radius = xn*xn + yn*yn; radial = 1 + k1*radius + k2*radius*radius + k3*radius*radius*radius
    xd = xn*radial + 2*p1*xn*yn + p2*(radius + 2*xn*xn); yd = yn*radial + p1*(radius + 2*yn*yn) + 2*p2*xn*yn
    u, v = calibration.fx*xd + calibration.cx, calibration.fy*yd + calibration.cy
    if clip_to_image and not (0 <= u < calibration.image_width and 0 <= v < calibration.image_height): return None
    return (u, v, zc)


def _finite_number(value):
    if value is None or isinstance(value, bool):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if math.isfinite(value) else None


def fresh_turntable_yaw(pose):
    """Read the measured turntable yaw from frame-aligned pose metadata."""
    if not isinstance(pose, Mapping) or pose.get("status") != "fresh":
        return None
    age = _finite_number(pose.get("pose_age_ms"))
    if age is None or not 0 <= age <= 100:
        return None
    return _finite_number(pose.get("yaw_deg"))


def project_intensity_tracks(frame, tracks, calibration: RadarCameraCalibration):
    """Project confirmed metric tracks after the caller's camera and frame gates.

    Track x/y are already in scan coordinates. A world-coordinate track requires
    the heading for this frame. The track's own heading describes its velocity.
    The producer can omit heading_status when heading_deg is aligned to the frame.
    """
    if not tracks:
        return []
    heading = (_finite_number(frame.get("heading_deg"))
               if frame.get("heading_status", "fresh") == "fresh" else None)
    turntable = 0.0
    if calibration.mount_mode == "co_rotating":
        turntable = fresh_turntable_yaw(frame.get("sensor_pose"))
        if turntable is None:
            return []

    projected = []
    frame_world = frame.get("pose_compensated", False)
    for track in tracks:
        # Attribute access reads PolarTrack without copying its full trail.
        get = track.get if isinstance(track, Mapping) else partial(getattr, track)
        if get("status", None) != "confirmed" or get("units", None) != "m":
            continue
        x, y = _finite_number(get("x", None)), _finite_number(get("y", None))
        if x is None or y is None:
            continue
        world = get("pose_compensated", frame_world)
        if type(world) is not bool or (world and heading is None):
            continue
        # Undo vessel heading (world to vessel) and, for co-rotating mounts,
        # turntable yaw (vessel to instantaneous radar). Both turn about z.
        yaw = math.radians(-(turntable % 360.0 + (heading % 360.0 if world else 0.0)))
        c, s = math.cos(yaw), math.sin(yaw)
        elevation_m = 0.0
        result = project_radar_point((c * x - s * y, s * x + c * y, elevation_m),
                                     calibration, pose=None, clip_to_image=True)
        if result is None or not all(math.isfinite(value) for value in result):
            continue
        u, v, depth = result
        projected.append({
            "track_id": get("track_id", None), "u": u, "v": v, "depth_m": depth,
            "range_m": _finite_number(get("range_m", None)),
            "azimuth_deg": _finite_number(get("azimuth_deg", None)),
            "speed_mps": _finite_number(get("speed", None)),
            "peak_scr_db": _finite_number(get("peak_scr_db", None)),
            "area_m2": _finite_number(get("area_m2", None)),
            "elevation_assumed_m": elevation_m, "source": "polar_intensity_track",
        })
    return projected
