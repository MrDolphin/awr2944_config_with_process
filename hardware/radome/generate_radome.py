"""Parametric 3D-printable 77-81 GHz radome generator (v2) for AWR2944PEVM + QD4310 on Bambu Lab P2S.

v2 upgrades:
  - 6-lug 30 deg bayonet twist-lock (drop in at 0 deg -> twist 30 deg CW -> lock with radial M4 screw)
  - Coplanar face O-ring / 3 mm silicone cord waterproof groove
  - Support-free open-frame motor & slip-ring bridge (32 mm vertical slip-ring clearance underneath QD4310)

Generates watertight binary STL files (millimeters) + engineering previews:
  1. radome_upper_dome.stl          - Monolithic RF cylinder + 45 deg cone roof (2.30 mm full-wave wall)
  2. radome_upper_dome_halfwave.stl - Thin-wall variant (1.15 mm half-wave wall)
  3. radome_base_plate.stl          - Waterproof base with 6 bayonet hooks, O-ring groove & M16/M12 ports
  4. motor_pedestal_bridge.stl      - Open-frame QD4310 + slip-ring bridge (exported upside-down, support-free)
  5. radar_rotor_bracket.stl        - QD4310 rotor hub + 90 deg rolled EVM slotted bracket
  6. rf_test_coupons.stl            - 5-step thickness test coupons (1.15, 1.25, 1.70, 2.25, 2.35 mm)
  7. radome_assembly.stl            - Full stacked assembly (dome in locked -30 deg position)
"""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import manifold3d as m3d
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


OUT_DIR = Path(__file__).resolve().parent
SECTIONS = 180


def export_binary_stl(manifold: m3d.Manifold, path: Path) -> int:
    """Export a manifold3d Manifold to a verified binary STL file and return triangle count."""
    mesh = manifold.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float32)
    faces = np.asarray(mesh.tri_verts, dtype=np.int32)
    if not np.all(np.isfinite(verts)):
        raise ValueError(f"Non-finite vertices in {path.name}")

    tris = verts[faces]
    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    safe_normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-12).astype(np.float32)
    if not np.all(np.isfinite(safe_normals)):
        raise ValueError(f"Non-finite normals in {path.name}")

    tri_count = len(faces)
    stl_dtype = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    records = np.empty(tri_count, dtype=stl_dtype)
    records["n"] = safe_normals
    records["v"] = tris
    records["attr"] = 0

    header = f"AWR2944PEVM 79GHz Radome v2 ({path.name})".encode("ascii", errors="ignore")[:80].ljust(80, b" ")
    with path.open("wb") as f:
        f.write(header)
        f.write(struct.pack("<I", tri_count))
        records.tofile(f)

    expected_size = 84 + 50 * tri_count
    actual_size = path.stat().st_size
    if actual_size != expected_size:
        raise RuntimeError(f"STL size mismatch for {path.name}: {actual_size} != {expected_size}")
    return tri_count


def validate_manifold(m: m3d.Manifold, name: str, tri_count: int) -> dict[str, object]:
    """Validate manifold status, positive volume, and Bambu Lab P2S build envelope (256^3 mm)."""
    status = m.status()
    if status != m3d.Error.NoError:
        raise RuntimeError(f"{name} manifold error: {status}")
    vol = float(m.volume())
    if vol <= 0.0:
        raise RuntimeError(f"{name} non-positive volume: {vol}")

    xmin, ymin, zmin, xmax, ymax, zmax = (float(v) for v in m.bounding_box())
    size = [xmax - xmin, ymax - ymin, zmax - zmin]
    fits_p2s = all(s <= 256.0 for s in size)
    return {
        "name": name,
        "status": str(status),
        "triangles": tri_count,
        "volume_cm3": round(vol / 1000.0, 2),
        "bounds_min_mm": [round(v, 2) for v in (xmin, ymin, zmin)],
        "bounds_max_mm": [round(v, 2) for v in (xmax, ymax, zmax)],
        "size_mm": [round(v, 2) for v in size],
        "fits_bambu_p2s_256": fits_p2s,
    }


def _revolve_ccw(profile_rz: list[tuple[float, float]], sections: int, degrees: float = 360.0) -> m3d.Manifold:
    """Revolve a closed 2D (r, z) profile around Z, ensuring positive enclosed volume."""
    m = m3d.Manifold.revolve(m3d.CrossSection([profile_rz]), sections, degrees)
    if m.volume() < 0.0:
        m = m3d.Manifold.revolve(m3d.CrossSection([list(reversed(profile_rz))]), sections, degrees)
    return m


def _cyl_z(radius: float, height: float, x: float, y: float, z0: float, sections: int = 48) -> m3d.Manifold:
    return m3d.Manifold.cylinder(height, radius, radius, sections).translate([x, y, z0])


def _box_z0(sx: float, sy: float, sz: float, cx: float, cy: float, z0: float) -> m3d.Manifold:
    return m3d.Manifold.cube([sx, sy, sz], center=False).translate([cx - sx / 2.0, cy - sy / 2.0, z0])


def build_upper_dome(wall_thickness_mm: float = 2.30, sections: int = SECTIONS) -> m3d.Manifold:
    """Build monolithic upper dome with 6 bayonet tabs and radial M4 lock dimples.

    Dimensions (mm):
      - Bore ID: 199.6 (r_bore = 99.8, 0.3 mm radial slip clearance over base lip)
      - Base ring OD: 221.0 (r_ring_out = 110.5), 6 outward bayonet tabs to R = 116.0
      - RF Cylinder ID: 210.0 (r_cyl_in = 105.0), OD = 210.0 + 2 * wall_thickness_mm
      - Clean RF window: z_local = 20.0 .. ~147.7 (127.7 mm tall, zero ribs/seams)
      - 45 deg cone roof up to z = 240.0, top plateau OD = 30.0 (support-free)
    """
    r_bore = 99.8
    r_ring_out = 110.5
    r_cyl_in = 105.0
    r_cyl_out = r_cyl_in + wall_thickness_mm

    z_ring = 11.0
    z_trans = 20.0
    r_top_out = 15.0
    cone_wall = max(3.2, wall_thickness_mm)

    z_total = 240.0
    z_cone_start = z_total - (r_cyl_out - r_top_out)
    z_in_peak = z_total - cone_wall
    r_in_top = max(9.0, r_top_out - cone_wall)
    z_in_cone_start = z_in_peak - (r_cyl_in - r_in_top)

    profile = [
        (r_bore, 0.0),
        (r_ring_out, 0.0),
        (r_ring_out, z_ring),
        (r_cyl_out, z_trans),
        (r_cyl_out, z_cone_start),
        (r_top_out, z_total),
        (0.0, z_total),
        (0.0, z_in_peak),
        (r_in_top, z_in_peak),
        (r_cyl_in, z_in_cone_start),
        (r_cyl_in, z_trans),
        (r_bore, z_ring),
    ]
    dome = _revolve_ccw(profile, sections)

    # 6 outward bayonet tabs centered at 0, 60, 120, 180, 240, 300 deg (20 deg arc each)
    # 45 deg top bevel: (116.0, 5.5) -> (110.5, 11.0) => r + z_local = 121.50
    tab_profile = [(108.0, 0.0), (116.0, 0.0), (116.0, 5.5), (110.5, 11.0), (108.0, 11.0)]
    tab_base = _revolve_ccw(tab_profile, sections=12, degrees=20.0)
    tabs = [tab_base.rotate([0.0, 0.0, k * 60.0 - 10.0]) for k in range(6)]

    # Visual alignment tick at 0 deg on collar (kept inside R <= 110.0 so it clears R=111.3 hooks)
    align_tick = _box_z0(2.2, 2.2, 6.0, 108.7, 0.0, 11.0)
    dome = m3d.Manifold.batch_boolean([dome, *tabs, align_tick], m3d.OpType.Add)

    # 2 radial M4 locking holes (Ø5.2 mm) on 0 deg and 180 deg tabs at z_local = 2.8 mm
    lock_pos = m3d.Manifold.cylinder(6.0, 2.6, 2.6, 32).rotate([0.0, 90.0, 0.0]).translate([111.5, 0.0, 2.8])
    lock_neg = m3d.Manifold.cylinder(6.0, 2.6, 2.6, 32).rotate([0.0, -90.0, 0.0]).translate([-111.5, 0.0, 2.8])
    return dome - m3d.Manifold.compose([lock_pos, lock_neg])


def build_base_plate(sections: int = SECTIONS) -> m3d.Manifold:
    """Build 3D-printed waterproof base with 6 bayonet hooks, O-ring groove, and open slip-ring bay.

    Support-free upright print (z = 0 flat on bed):
      - Coplanar sealing shelf at z_mate = 10.0 mm across R = 99.5..116.8 mm
      - Face O-ring / 3 mm silicone cord groove: R = 101.2..105.0 (width 3.8, floor z = 7.7)
      - 6 inward 45 deg bayonet hooks centered at 30, 90, 150, 210, 270, 330 deg (24 deg arc)
      - 6 clockwise end-stop bumpers + 2 radial M4 lock bosses at 330 and 150 deg
      - Open central bay for slip-ring + 4xM3 bridge bosses on PCD 76 mm
    """
    r_wall_out = 122.0
    r_wall_in = 116.8
    r_lip_out = 99.5
    r_lip_in = 95.0
    r_oring_in = 101.2
    r_oring_out = 105.0
    z_oring_bot = 7.7
    z_mate = 10.0
    z_lip_top = 14.0
    z_floor = 8.0
    z_wall_top = 24.5

    profile = [
        (0.0, 0.0),
        (r_wall_out, 0.0),
        (r_wall_out, z_wall_top),
        (r_wall_in, z_wall_top),
        (r_wall_in, z_mate),
        (r_oring_out, z_mate),
        (r_oring_out, z_oring_bot),
        (r_oring_in, z_oring_bot),
        (r_oring_in, z_mate),
        (r_lip_out, z_mate),
        (r_lip_out, z_lip_top - 0.8),
        (r_lip_out - 0.8, z_lip_top),
        (r_lip_in, z_lip_top),
        (r_lip_in, z_floor),
        (0.0, z_floor),
    ]
    base = _revolve_ccw(profile, sections)
    additions = [base]

    # 6 inward 45 deg self-supporting bayonet hooks at 30, 90, 150, 210, 270, 330 deg
    # Bevel: (116.8, 15.05) -> (111.3, 20.55) => r + z_world = 131.85 (0.35 mm axial gap above dome tab)
    hook_profile = [(116.8, 15.05), (118.0, 15.05), (118.0, 24.5), (111.3, 24.5), (111.3, 20.55)]
    hook_base = _revolve_ccw(hook_profile, sections=14, degrees=24.0)

    # 6 clockwise end-stop bumpers at [center - 14.0, center - 10.2]
    stop_profile = [(111.3, 10.0), (118.0, 10.0), (118.0, 24.5), (111.3, 24.5)]
    stop_base = _revolve_ccw(stop_profile, sections=4, degrees=3.8)

    for center in (30.0, 90.0, 150.0, 210.0, 270.0, 330.0):
        additions.append(hook_base.rotate([0.0, 0.0, center - 12.0]))
        additions.append(stop_base.rotate([0.0, 0.0, center - 14.0]))

    # 2 radial M4 locking screw bosses at 330 and 150 deg (125*cos(30)=108.25 <= 122, zero XY growth)
    lock_boss_profile = [(118.0, 6.0), (125.0, 6.0), (125.0, 24.5), (118.0, 24.5)]
    lock_boss_base = _revolve_ccw(lock_boss_profile, sections=10, degrees=14.0)
    for center in (150.0, 330.0):
        additions.append(lock_boss_base.rotate([0.0, 0.0, center - 7.0]))

    # 4 radial stiffening ribs at 45, 135, 225, 315 deg (R = 44.5 .. 95 mm, clear of motor-bridge feet R<=44)
    rib_len = r_lip_in - 44.5
    for k in range(4):
        ang_deg = 45.0 + k * 90.0
        rib = _box_z0(rib_len, 4.5, 6.0, 44.5 + rib_len / 2.0, 0.0, z_floor).rotate([0.0, 0.0, ang_deg])
        additions.append(rib)

    # 4 motor-bridge M3 insert bosses on PCD 76 mm (R = 38.0 mm, z = 8..12 mm)
    # and 4 USV mount bosses on PCD 156 mm (R = 78.0 mm, z = 8..11 mm)
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        additions.append(_cyl_z(6.5, 4.0, 38.0 * math.cos(ang), 38.0 * math.sin(ang), z_floor, sections=32))
        additions.append(_cyl_z(9.0, 3.0, 78.0 * math.cos(ang), 78.0 * math.sin(ang), z_floor, sections=36))

    # Flat bosses for M16 cable gland (+62, 0) and M12 ePTFE breather (-62, 0)
    additions.append(_cyl_z(15.0, 3.0, 62.0, 0.0, z_floor, sections=48))
    additions.append(_cyl_z(13.0, 3.0, -62.0, 0.0, z_floor, sections=48))

    base = m3d.Manifold.batch_boolean(additions, m3d.OpType.Add)

    cutters = []
    # 2 radial M4 heat-set insert through-holes (Ø5.6 mm) at 330 and 150 deg, z_world = 12.8 mm
    for center in (150.0, 330.0):
        hole = m3d.Manifold.cylinder(11.0, 2.8, 2.8, 32).rotate([0.0, 90.0, 0.0]).translate([115.5, 0.0, 12.8]).rotate([0.0, 0.0, center])
        cutters.append(hole)

    # 4 x M3 brass heat-set insert blind holes (Ø4.5 mm, z = 4.5..13.0 mm) on PCD 76 mm
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        cutters.append(_cyl_z(2.25, 8.5, 38.0 * math.cos(ang), 38.0 * math.sin(ang), 4.5, sections=24))

    # 4 x M5 USV mounting through-holes (Ø5.5 mm) on PCD 156 mm
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        cutters.append(_cyl_z(2.75, 16.0, 78.0 * math.cos(ang), 78.0 * math.sin(ang), -1.0, sections=32))

    # M16 cable gland through-hole (Ø16.3 mm) at (+62, 0)
    cutters.append(_cyl_z(8.15, 16.0, 62.0, 0.0, -1.0, sections=48))

    # M12 ePTFE waterproof breather valve through-hole (Ø12.3 mm) at (-62, 0)
    cutters.append(_cyl_z(6.15, 16.0, -62.0, 0.0, -1.0, sections=48))

    return base - m3d.Manifold.compose(cutters)


def build_motor_pedestal_bridge(sections: int = 72) -> m3d.Manifold:
    """Build support-free open-frame QD4310 + slip-ring bridge (exported upside-down!).

    Print orientation (z_print = 0..28.0 mm):
      - Top motor deck rests flat on bed (z_print = 0..5.0 mm, OD 58 mm)
      - 4 flared legs at 45/135/225/315 deg slope <= 40 deg up to foot pads (R=32..44, z_print=23..28 mm)
    Installed orientation (flip 180 deg around X, translate +40.0 mm in Z):
      - Feet bolt onto base PCD 76 mm bosses at z_world = 12.0 mm
      - Motor deck top sits at z_world = 40.0 mm -> 32 mm vertical space & open side windows for slip ring!
    """
    deck = _cyl_z(29.0, 5.0, 0.0, 0.0, 0.0, sections=sections)

    leg_cs = m3d.CrossSection([[(22.0, 5.0), (29.0, 5.0), (44.0, 23.0), (44.0, 28.0), (32.0, 28.0), (32.0, 23.0)]])
    leg_base = m3d.Manifold.extrude(leg_cs, 12.0).translate([0.0, 0.0, -6.0]).rotate([90.0, 0.0, 0.0])
    legs = [leg_base.rotate([0.0, 0.0, 45.0 + k * 90.0]) for k in range(4)]

    bridge = m3d.Manifold.batch_boolean([deck, *legs], m3d.OpType.Add)

    cutters = []
    # Central slip-ring bore Ø22.6 mm
    cutters.append(_cyl_z(11.3, 8.0, 0.0, 0.0, -1.0, sections=48))

    # QD4310 Pattern 1: 4 x M3 clearance (Ø3.4 mm) on PCD 38.5 mm (0/90/180/270 deg)
    for k in range(4):
        ang = math.radians(k * 90.0)
        cutters.append(_cyl_z(1.7, 8.0, 19.25 * math.cos(ang), 19.25 * math.sin(ang), -1.0, sections=24))

    # QD4310 Pattern 2: 4 x M3 clearance (Ø3.4 mm) on PCD 30.0 mm (45/135/225/315 deg)
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        cutters.append(_cyl_z(1.7, 8.0, 15.0 * math.cos(ang), 15.0 * math.sin(ang), -1.0, sections=24))

    # 4 x M3 base-mount clearance holes (Ø3.4 mm) on PCD 76.0 mm (45/135/225/315 deg)
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        cutters.append(_cyl_z(1.7, 10.0, 38.0 * math.cos(ang), 38.0 * math.sin(ang), 20.0, sections=24))

    return bridge - m3d.Manifold.compose(cutters)


def build_rotor_bracket(sections: int = 72) -> m3d.Manifold:
    """Build QD4310 rotor adapter + 90 deg rolled AWR2944PEVM slotted vertical bracket."""
    flange = _cyl_z(21.0, 6.0, 0.0, 0.0, 0.0, sections=sections)
    plate = _box_z0(68.0, 5.0, 68.0, 0.0, -18.0, 0.0)

    wing_l = _box_z0(19.0, 22.5, 6.0, -24.5, -9.25, 0.0)
    wing_r = _box_z0(19.0, 22.5, 6.0, 24.5, -9.25, 0.0)

    tri_cs = m3d.CrossSection([[(0.0, 0.0), (16.0, 0.0), (0.0, 28.0)]])
    gusset_base = m3d.Manifold.extrude(tri_cs, 4.0).rotate([90.0, 0.0, 0.0]).rotate([0.0, 0.0, 90.0])
    gusset_l = gusset_base.translate([-29.0, -15.5, 6.0])
    gusset_r = gusset_base.translate([25.0, -15.5, 6.0])

    bracket = m3d.Manifold.batch_boolean([flange, plate, wing_l, wing_r, gusset_l, gusset_r], m3d.OpType.Add)

    cutters = []
    cutters.append(_cyl_z(6.5, 10.0, 0.0, 0.0, -1.0, sections=36))

    for k in range(4):
        ang = math.radians(k * 90.0)
        cutters.append(_cyl_z(1.7, 10.0, 11.0 * math.cos(ang), 11.0 * math.sin(ang), -1.0, sections=24))

    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        cutters.append(_cyl_z(1.7, 10.0, 12.5 * math.cos(ang), 12.5 * math.sin(ang), -1.0, sections=24))

    for x_pos in (-22.0, 0.0, 22.0):
        z_start, z_end = (18.0, 58.0) if x_pos != 0.0 else (26.0, 58.0)
        cutters.append(_box_z0(3.5, 12.0, z_end - z_start, x_pos, -18.0, z_start))
        c_end = m3d.Manifold.cylinder(12.0, 1.75, 1.75, 24).rotate([90.0, 0.0, 0.0])
        cutters.append(c_end.translate([x_pos, -12.0, z_start]))
        cutters.append(c_end.translate([x_pos, -12.0, z_end]))

    return bracket - m3d.Manifold.compose(cutters)


def build_test_coupons() -> m3d.Manifold:
    """Build 5 flat 78x78 mm RF attenuation test coupons: 1.15, 1.25, 1.70, 2.25, 2.35 mm."""
    thicknesses = [1.15, 1.25, 1.70, 2.25, 2.35]
    positions = [(-82.0, -43.0), (0.0, -43.0), (82.0, -43.0), (-41.0, 43.0), (41.0, 43.0)]
    parts = []
    for idx, (t, (cx, cy)) in enumerate(zip(thicknesses, positions), start=1):
        plate = _box_z0(78.0, 78.0, t, cx, cy, 0.0)
        notches = [_cyl_z(1.8, t + 2.0, cx - 32.0 + n * 6.0, cy - 33.0, -1.0, sections=16) for n in range(idx)]
        parts.append(plate - m3d.Manifold.compose(notches))
    return m3d.Manifold.compose(parts)


def build_assembly_preview(
    dome: m3d.Manifold,
    base: m3d.Manifold,
    bridge: m3d.Manifold,
    bracket: m3d.Manifold,
) -> tuple[m3d.Manifold, dict[str, float]]:
    """Stack base + flipped bridge + locked dome (-30 deg) + dummies, and run interference checks."""
    bridge_placed = bridge.rotate([180.0, 0.0, 0.0]).translate([0.0, 0.0, 40.0])
    dome_dropin = dome.translate([0.0, 0.0, 10.0])
    dome_locked = dome.rotate([0.0, 0.0, -30.0]).translate([0.0, 0.0, 10.0])

    interference = {
        "base_vs_dome_dropin_0deg_mm3": round(float((base ^ dome_dropin).volume()), 6),
        "base_vs_dome_locked_minus30deg_mm3": round(float((base ^ dome_locked).volume()), 6),
        "base_vs_motor_bridge_mm3": round(float((base ^ bridge_placed).volume()), 6),
    }

    slip_ring_dummy = _cyl_z(11.0, 22.0, 0.0, 0.0, 18.0, sections=36)
    motor_dummy = _cyl_z(24.5, 24.0, 0.0, 0.0, 40.0, sections=48)
    bracket_placed = bracket.translate([0.0, 0.0, 64.0])
    evm_dummy = _box_z0(70.0, 2.0, 85.0, 0.0, -4.0, 66.0)

    assembly = m3d.Manifold.compose([base, bridge_placed, dome_locked, slip_ring_dummy, motor_dummy, bracket_placed, evm_dummy])
    return assembly, interference


def _plot_polygons(ax: plt.Axes, polys: list[np.ndarray], color: str, lw: float = 1.3, label: str | None = None) -> None:
    used = False
    for poly in polys:
        if len(poly) < 2:
            continue
        closed = np.vstack([poly, poly[0]])
        ax.plot(closed[:, 0], closed[:, 1], color=color, linewidth=lw, label=label if not used else None)
        used = True


def render_views(dome: m3d.Manifold, base: m3d.Manifold, bridge: m3d.Manifold, bracket: m3d.Manifold) -> None:
    """Render 330/150 deg locked bayonet cross-section + P2S bed layout and 3D cutaway."""
    fig = plt.figure(figsize=(15.5, 8.8), dpi=160)

    # 1. Cross-section along 330 / 150 deg plane (slices straight through locked bayonet hook, dome tab, & M4 lock boss)
    ax1 = fig.add_subplot(1, 2, 1)
    dome_locked = dome.rotate([0.0, 0.0, -30.0]).translate([0.0, 0.0, 10.0])
    bridge_placed = bridge.rotate([180.0, 0.0, 0.0]).translate([0.0, 0.0, 40.0])
    bracket_placed = bracket.translate([0.0, 0.0, 64.0])

    # Rotate +30 deg around Z so the 330/150 deg axis maps onto X, then slice Y = 0
    for m, color, lbl in [
        (base, "#2563eb", "Base Plate (Bayonet + Lock Boss)"),
        (bridge_placed, "#7c3aed", "Open Motor Bridge (32 mm Clear)"),
        (dome_locked, "#d97706", "Upper Radome (Locked -30°, 2.3 mm)"),
        (bracket_placed, "#10b981", "Rotor Bracket"),
    ]:
        polys = m.rotate([0.0, 0.0, 30.0]).rotate([-90.0, 0.0, 0.0]).slice(0.0).to_polygons()
        _plot_polygons(ax1, polys, color=color, lw=1.35, label=lbl)

    # Dummy slip ring (Ø22x22) + QD4310 (Ø49x24) + rolled EVM + +-30 deg vertical RF beam
    ax1.add_patch(plt.Rectangle((-11.0, 18.0), 22.0, 22.0, fill=False, edgecolor="#0ea5e9", ls="-.", lw=1.2, label="Slip Ring (Ø22×22)"))
    ax1.add_patch(plt.Rectangle((-24.5, 40.0), 49.0, 24.0, fill=False, edgecolor="#4b5563", ls="--", lw=1.3, label="QD4310 (Ø49×24)"))
    ax1.plot([0.0, 0.0], [66.0, 151.0], color="#dc2626", lw=2.2, label="Rolled 90° EVM Plane")
    ant_z = 98.0
    ax1.scatter([0.0], [ant_z], color="#dc2626", s=40, zorder=5)
    for deg in (-30.0, 0.0, 30.0):
        r_hit = 105.0
        z_hit = ant_z + r_hit * math.tan(math.radians(deg))
        ax1.plot([0.0, r_hit], [ant_z, z_hit], color="#ef4444", ls=":", lw=1.2)
    ax1.text(42.0, ant_z + 36.0, "+30° Beam", color="#dc2626", fontsize=8.5)
    ax1.text(42.0, ant_z - 42.0, "-30° Beam", color="#dc2626", fontsize=8.5)

    ax1.annotate("Clean RF Window\nz=30..157.7 mm (127.7 mm)", xy=(-106.0, 98.0), xytext=(-148.0, 148.0),
                 arrowprops=dict(arrowstyle="->", color="#111827"), fontsize=8)
    ax1.annotate("45° Bayonet Hook + Tab\n+ Radial M4 Lock (z=12.8)", xy=(117.0, 16.0), xytext=(54.0, -18.0),
                 arrowprops=dict(arrowstyle="->", color="#111827"), fontsize=8)
    ax1.annotate("O-Ring Ø206×3.0\n(z_mate=10.0 mm)", xy=(-103.1, 9.0), xytext=(-146.0, -18.0),
                 arrowprops=dict(arrowstyle="->", color="#111827"), fontsize=8)

    ax1.set_title("Locked Bayonet Cross-Section (330°/150° Plane, mm)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Radial Axis (mm)")
    ax1.set_ylabel("Z (mm)")
    ax1.set_aspect("equal")
    ax1.set_xlim(-155, 148)
    ax1.set_ylim(-28, 262)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=7.2)

    # 2. Top-down layout on Bambu P2S 256 x 256 bed
    ax2 = fig.add_subplot(1, 2, 2)
    ax2.add_patch(plt.Rectangle((-128, -128), 256, 256, fill=False, edgecolor="#111827", lw=1.8, label="P2S Bed (256×256 mm)"))
    ax2.add_patch(plt.Rectangle((-128, -128), 18, 28, facecolor="#fca5a5", edgecolor="#dc2626", lw=1.2, alpha=0.75, label="P2S Cutter Zone"))

    _plot_polygons(ax2, base.slice(10.5).to_polygons(), color="#2563eb", lw=1.05, label="Base Shelf / Stops / Ports (z=10.5)")
    _plot_polygons(ax2, base.slice(22.0).to_polygons(), color="#d97706", lw=1.15, label="Bayonet Hooks & Lock Bosses (z=22)")
    _plot_polygons(ax2, bridge_placed.slice(37.0).to_polygons(), color="#7c3aed", lw=1.0, label="Motor Bridge Deck (z=37)")

    ax2.set_title("Base & Bayonet Top View + P2S Bed Clearance", fontsize=11, fontweight="bold")
    ax2.set_xlabel("X (mm)")
    ax2.set_ylabel("Y (mm)")
    ax2.set_aspect("equal")
    ax2.set_xlim(-142, 142)
    ax2.set_ylim(-142, 142)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=7.5)

    plt.tight_layout()
    plt.savefig(OUT_DIR / "radome_cross_section_and_bed.png", dpi=160)
    plt.close(fig)

    # 3. Fast low-poly 3D isometric cutaway
    fig3 = plt.figure(figsize=(10, 8), dpi=160)
    ax3 = fig3.add_subplot(111, projection="3d")

    dome_vis = build_upper_dome(wall_thickness_mm=2.30, sections=48).rotate([0.0, 0.0, -30.0]).translate([0.0, 0.0, 10.0])
    base_vis = build_base_plate(sections=48)
    bridge_vis = build_motor_pedestal_bridge(sections=36).rotate([180.0, 0.0, 0.0]).translate([0.0, 0.0, 40.0])
    bracket_vis = build_rotor_bracket(sections=36).translate([0.0, 0.0, 64.0])
    cutter_half = _box_z0(300.0, 160.0, 300.0, 0.0, -80.0, -10.0)
    dome_half = dome_vis - cutter_half

    for m, color, alpha in [
        (base_vis, "#3b82f6", 0.58),
        (bridge_vis, "#7c3aed", 0.85),
        (dome_half, "#f59e0b", 0.42),
        (bracket_vis, "#10b981", 0.90),
    ]:
        mesh = m.to_mesh()
        v = mesh.vert_properties[:, :3]
        f = mesh.tri_verts
        ax3.plot_trisurf(v[:, 0], v[:, 1], v[:, 2], triangles=f, color=color, alpha=alpha, linewidth=0.05, edgecolor="#00000018")

    ax3.set_title("Radome v2 3D Cutaway (Bayonet + Open Slip-Ring Bridge)", fontsize=11.5, fontweight="bold")
    ax3.set_xlabel("X (mm)")
    ax3.set_ylabel("Y (mm)")
    ax3.set_zlabel("Z (mm)")
    ax3.set_xlim(-130, 130)
    ax3.set_ylim(-130, 130)
    ax3.set_zlim(0, 260)
    ax3.set_box_aspect([1, 1, 1])
    ax3.view_init(elev=22, azim=-55)
    plt.tight_layout()
    plt.savefig(OUT_DIR / "radome_3d_cutaway.png", dpi=160)
    plt.close(fig3)


def main() -> None:
    dome_full = build_upper_dome(wall_thickness_mm=2.30)
    dome_half = build_upper_dome(wall_thickness_mm=1.15)
    base = build_base_plate()
    bridge = build_motor_pedestal_bridge()
    bracket = build_rotor_bracket()
    coupons = build_test_coupons()
    assembly, interference = build_assembly_preview(dome_full, base, bridge, bracket)

    outputs = {
        "radome_upper_dome.stl": dome_full,
        "radome_upper_dome_halfwave.stl": dome_half,
        "radome_base_plate.stl": base,
        "motor_pedestal_bridge.stl": bridge,
        "radar_rotor_bracket.stl": bracket,
        "rf_test_coupons.stl": coupons,
        "radome_assembly.stl": assembly,
    }

    report = []
    for filename, mesh in outputs.items():
        tri_count = export_binary_stl(mesh, OUT_DIR / filename)
        info = validate_manifold(mesh, filename, tri_count)
        if filename == "radome_assembly.stl":
            info["interference_checks"] = interference
        report.append(info)

    render_views(dome_full, base, bridge, bracket)
    (OUT_DIR / "geometry_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
