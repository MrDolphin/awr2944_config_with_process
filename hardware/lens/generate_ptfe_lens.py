"""Generate 77 GHz cylindrical PTFE lenses and their sliding mounts in millimeters."""

from __future__ import annotations

import argparse
import json
import math
import struct
from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np


FREQUENCY_GHZ = 77.0
WAVELENGTH_MM = 299.792458 / FREQUENCY_GHZ
FEED_Y_MM = -4.0
ANTENNA_Z_MM = 98.0
FOCUS_OFFSETS_MM = (-5.0, 0.0, 5.0)
RADOME_INNER_RADIUS_MM = 105.0
RF_WINDOW_Z_MM = (30.0, 157.7)
RADOME_LOCKED_LIFT_MM = 10.0
RADOME_ROOF_TOP_Z_MM = 240.0 - 3.2 + RADOME_LOCKED_LIFT_MM
RADOME_ROOF_TOP_RADIUS_MM = 15.0 - 3.2
RADOME_INNER_ROOF_START_Z_MM = round(
    RADOME_ROOF_TOP_Z_MM - (RADOME_INNER_RADIUS_MM - RADOME_ROOF_TOP_RADIUS_MM), 9
)


@dataclass(frozen=True)
class LensDesign:
    name: str
    focus_axis: str
    aperture_mm: float
    focal_length_mm: float
    extrusion_length_mm: float
    target_half_angle_deg: float
    refractive_index: float = 1.442
    edge_thickness_mm: float = 2.5

    @property
    def vertex_y_mm(self) -> float:
        return FEED_Y_MM + self.focal_length_mm

    @property
    def max_sag_mm(self) -> float:
        return float(hyperbolic_sag_mm(
            self.aperture_mm / 2, self.focal_length_mm, self.refractive_index
        ))

    @property
    def flat_y_mm(self) -> float:
        return self.vertex_y_mm + self.max_sag_mm + self.edge_thickness_mm


DESIGNS = (
    LensDesign("plan_a_vertical_roll90", "z", 32.0, 26.0, 76.0, 8.0),
    LensDesign("plan_b_horizontal_upright", "x", 80.0, 60.0, 56.0, 3.2),
)


@dataclass(frozen=True)
class RayTrace:
    relative_opl_mm: np.ndarray
    inside_angle_rad: np.ndarray
    exit_angle_rad: np.ndarray
    snell_residual: np.ndarray


def hyperbolic_sag_mm(u_mm: float | np.ndarray, f_mm: float, n: float) -> np.ndarray:
    """Return the feed-side surface's axial sag relative to its center."""
    u = np.asarray(u_mm, dtype=float)
    return (np.hypot(f_mm, np.sqrt((n + 1) / (n - 1)) * u) - f_mm) / (n + 1)


def trace_optical_rays(design: LensDesign, u_mm: np.ndarray) -> RayTrace:
    """Apply Snell at both interfaces to meridional rays from the design focus."""
    u = np.asarray(u_mm, dtype=float)
    f, n = design.focal_length_mm, design.refractive_index
    sag = hyperbolic_sag_mm(u, f, n)
    # Differentiate the sag, then orient the normal toward the dielectric.
    slope = u / ((n - 1) * (f + (n + 1) * sag))
    normal = -np.arctan(slope)
    incidence = np.arctan2(u, f + sag) - normal
    inside = normal + np.arcsin(np.sin(incidence) / n)
    exit_angle = np.arcsin(n * np.sin(inside))
    # Full axial optical path is this reduced path plus n * center thickness.
    opl = np.hypot(u, f + sag) - n * sag
    return RayTrace(opl, inside, exit_angle, np.sin(incidence) - n * np.sin(-normal))


def _beamwidth_deg(aperture_mm: float) -> float:
    # Fourier transform of cos(pi*u/D) on [-D/2, D/2], divided by its DC value.
    low, high = 0.0, 1.0
    for _ in range(48):
        q = (low + high) / 2
        field = np.pi / 4 * (np.sinc(q + 0.5) + np.sinc(q - 0.5))
        if field**2 > 0.5:
            low = q
        else:
            high = q
    half_width = math.asin(WAVELENGTH_MM / aperture_mm * (low + high) / 2)
    return math.degrees(2 * half_width)


def optical_report(design: LensDesign) -> dict:
    """Summarize the design-focus ray checks and scalar diffraction estimates."""
    aperture = design.aperture_mm
    f = design.focal_length_mm
    sag = design.max_sag_mm
    u = np.linspace(-aperture / 2, aperture / 2, 801)
    rays = trace_optical_rays(design, u)

    def error_upper_bound(error):
        # Round upward to a fixed precision for reproducibility across NumPy builds.
        return math.ceil(np.max(np.abs(error)) * 1e12) / 1e12

    return {
        "focus_axis": design.focus_axis,
        "evm_roll_deg": 90 if design.focus_axis == "z" else 0,
        "non_focus_length_mm": design.extrusion_length_mm,
        "refractive_index": design.refractive_index,
        "aperture_mm": aperture,
        "focal_length_mm": f,
        "f_number": round(f / aperture, 9),
        "curved_vertex_y_mm": design.vertex_y_mm,
        "flat_exit_y_mm": round(design.flat_y_mm, 9),
        "max_sag_mm": round(sag, 9),
        "center_thickness_mm": round(sag + design.edge_thickness_mm, 9),
        "edge_thickness_mm": design.edge_thickness_mm,
        "capture_half_angle_deg": round(math.degrees(math.atan2(aperture / 2, f + sag)), 9),
        "target_input_half_angle_deg": 30.0,
        "target_output_half_angle_deg": design.target_half_angle_deg,
        "theoretical_3db_beamwidth_deg": round(_beamwidth_deg(aperture), 9),
        "depth_of_focus_half_range_mm": round(2 * WAVELENGTH_MM * (f / aperture)**2, 9),
        "ray_trace": {
            "sample_count": len(u),
            "relative_opl_error_upper_bound_mm": error_upper_bound(rays.relative_opl_mm - f),
            "exit_angle_error_upper_bound_rad": error_upper_bound(rays.exit_angle_rad),
            "snell_residual_upper_bound": error_upper_bound(rays.snell_residual),
        },
    }


@dataclass(frozen=True)
class Mesh:
    vertices: np.ndarray
    faces: np.ndarray


def _grid_surface(cells, point_at) -> Mesh:
    """Emit exposed cell faces using one shared index for every grid corner."""
    vertex_ids = {}
    faces = []
    occupied = {tuple(cell) for cell in np.argwhere(cells)}
    for cell in sorted(occupied):
        for axis in range(3):
            for step in (-1, 1):
                neighbor = list(cell)
                neighbor[axis] += step
                if tuple(neighbor) in occupied:
                    continue
                quad = []
                for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    corner = list(cell)
                    corner[axis] += step == 1
                    corner[(axis + 1) % 3] += a
                    corner[(axis + 2) % 3] += b
                    quad.append(vertex_ids.setdefault(tuple(corner), len(vertex_ids)))
                a, b, c, d = quad if step == 1 else quad[::-1]
                faces.extend(((a, b, c), (a, c, d)))
    return Mesh(np.array([point_at(*corner) for corner in vertex_ids]), np.array(faces))


def build_lens(design: LensDesign) -> Mesh:
    half_aperture = design.aperture_mm / 2
    half_span = design.extrusion_length_mm / 2
    u = np.linspace(-half_aperture, half_aperture, 161)
    curved_y = design.vertex_y_mm + hyperbolic_sag_mm(
        u, design.focal_length_mm, design.refractive_index
    )
    flat_y = design.flat_y_mm
    if design.focus_axis == "z":
        return _grid_surface(
            np.ones((1, 1, len(u) - 1), dtype=bool),
            lambda i, j, k: ((2 * i - 1) * half_span, flat_y if j else curved_y[k],
                             ANTENNA_Z_MM + u[k]),
        )
    return _grid_surface(
        np.ones((len(u) - 1, 1, 1), dtype=bool),
        lambda i, j, k: (u[i], flat_y if j else curved_y[i],
                         ANTENNA_Z_MM + (2 * k - 1) * half_span),
    )


@dataclass(frozen=True)
class FocusSlot:
    """An M3 clearance slot running along Y through the mount along Z."""

    x_center_mm: float
    y_center_mm: float
    width_mm: float = 3.4
    center_travel_mm: float = 10.0

    @property
    def opening_length_mm(self) -> float:
        return self.center_travel_mm + self.width_mm

    @property
    def x_bounds_mm(self) -> tuple[float, float]:
        half_width = self.width_mm / 2
        return self.x_center_mm - half_width, self.x_center_mm + half_width

    @property
    def y_bounds_mm(self) -> tuple[float, float]:
        half_length = self.opening_length_mm / 2
        return self.y_center_mm - half_length, self.y_center_mm + half_length


def focus_slots(design: LensDesign) -> tuple[FocusSlot, FocusSlot]:
    if design.focus_axis == "z":
        x = design.extrusion_length_mm / 2 - 3.0
        y = design.vertex_y_mm - 10.5
    else:
        x = design.aperture_mm / 2 - 6.0
        y = design.vertex_y_mm - 11.0
    return FocusSlot(-x, y), FocusSlot(x, y)


def build_mount(design: LensDesign) -> Mesh:
    # The two cheeks guide the lens along its focusing axis during assembly.
    # Overlapping lips and rear pads retain it along Y without entering the solid lens.
    fit_gap = 0.2
    lip_overlap = 1.0
    wall = 4.0
    back = (design.vertex_y_mm - 3.2, design.vertex_y_mm - fit_gap)
    front = (design.flat_y_mm + fit_gap, design.flat_y_mm + 2.2)
    cheek_y = (back[0], front[1])
    slots = focus_slots(design)
    if design.focus_axis == "z":
        half_x = design.extrusion_length_mm / 2
        half_z = design.aperture_mm / 2
        z_min, z_max = ANTENNA_Z_MM - half_z, ANTENNA_Z_MM + half_z
        flange_z = (z_min - wall - fit_gap, z_min - fit_gap)
        full_x = (-half_x - wall, half_x + wall)
        boxes = [(full_x, (slots[0].y_center_mm - 9.5, front[1]), flange_z)]
        for side in (-1, 1):
            cheek_x = tuple(sorted((side * (half_x + fit_gap), side * (half_x + wall))))
            lip_x = tuple(sorted((side * (half_x - lip_overlap), side * (half_x + wall))))
            boxes.extend((
                (cheek_x, cheek_y, (flange_z[0], z_max)),
                (lip_x, front, (z_min, z_max)),
                (lip_x, back, (ANTENNA_Z_MM - 3.0, ANTENNA_Z_MM + 3.0)),
            ))
    else:
        half_x = design.aperture_mm / 2
        half_z = design.extrusion_length_mm / 2
        full_x = (-half_x - wall, half_x + wall)
        flange_z = (ANTENNA_Z_MM - half_z - wall, ANTENNA_Z_MM - half_z - fit_gap)
        boxes = [
            (full_x, (slots[0].y_center_mm - 10.0, back[1]), flange_z),
            ((full_x[0], -half_x - fit_gap), cheek_y,
             (flange_z[0], ANTENNA_Z_MM + half_z + wall)),
        ]
        for side in (-1, 1):
            cheek_z = tuple(sorted(ANTENNA_Z_MM + side * d for d in
                                   (half_z + fit_gap, half_z + wall)))
            lip_z = tuple(sorted(ANTENNA_Z_MM + side * d for d in
                                 (half_z - lip_overlap, half_z + wall)))
            boxes.extend((
                (full_x, cheek_y, cheek_z),
                (full_x, front, lip_z),
                ((-3.0, 3.0), back, lip_z),
            ))

    # Split every box face on the same XYZ grid, including the slot boundaries.
    slot_cuts = [(slot.x_bounds_mm, slot.y_bounds_mm, flange_z) for slot in slots]
    axes = [sorted({p for box in boxes + slot_cuts for p in box[axis]}) for axis in range(3)]
    centers = np.ix_(*(0.5 * (np.array(axis[:-1]) + axis[1:]) for axis in axes))
    cells = np.zeros(tuple(len(axis) - 1 for axis in axes), dtype=bool)
    for box, inside in [(box, True) for box in boxes] + [(cut, False) for cut in slot_cuts]:
        mask = np.logical_and.reduce(np.broadcast_arrays(*(
            (low < center) & (center < high) for center, (low, high) in zip(centers, box)
        )))
        cells[mask] = inside
    return _grid_surface(cells, lambda i, j, k: (axes[0][i], axes[1][j], axes[2][k]))


def build_parts(design: LensDesign) -> dict[str, Mesh]:
    return {"lens": build_lens(design), "focus_mount": build_mount(design)}


def _face_vectors(mesh: Mesh) -> tuple[np.ndarray, np.ndarray]:
    triangles = mesh.vertices[mesh.faces]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    return triangles, normals


def _non_manifold_vertex_count(faces: np.ndarray, vertex_count: int) -> int:
    # The oriented link of a manifold vertex consists of exactly one cycle.
    links = [{} for _ in range(vertex_count)]
    for a, b, c in faces.tolist():
        links[a][b] = c
        links[b][c] = a
        links[c][a] = b
    invalid = 0
    for link in links:
        start = next(iter(link))
        cursor = link[start]
        count = 1
        while cursor != start:
            cursor = link[cursor]
            count += 1
        invalid += count != len(link)
    return invalid


def validate_mesh(mesh: Mesh, name: str) -> dict:
    """Check indexed topology, triangle areas, winding, volume and print envelope."""
    vertices, faces = mesh.vertices, mesh.faces
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices)
            or not np.isfinite(vertices).all()):
        raise ValueError(f"{name}: expected a nonempty finite Nx3 vertex array")
    if (faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
            or not np.issubdtype(faces.dtype, np.integer)
            or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError(f"{name}: expected in-range integer triangle indices")
    if len(np.unique(faces)) != len(vertices) or len(np.unique(vertices, axis=0)) != len(vertices):
        raise ValueError(f"{name}: unused or coincident vertices")

    def edges():
        for a, b, c in faces.tolist():
            yield (a, b)
            yield (b, c)
            yield (c, a)

    directed = Counter(edges())
    undirected = Counter(tuple(sorted(edge)) for edge in edges())
    boundary = sum(count == 1 for count in undirected.values())
    non_manifold = sum(
        count > 2 or (count == 2 and (directed[a, b] != 1 or directed[b, a] != 1))
        for (a, b), count in undirected.items()
    )
    triangles, normals = _face_vectors(mesh)
    areas = np.linalg.norm(normals, axis=1) / 2
    degenerate = int(np.count_nonzero(~np.isfinite(areas) | (areas <= 1e-9)))
    vertex_defects = None
    if not (boundary or non_manifold or degenerate):
        vertex_defects = _non_manifold_vertex_count(faces, len(vertices))
    watertight = vertex_defects == 0
    volume = float(np.einsum("ij,ij->", triangles[:, 0] - vertices[0], normals) / 6)
    min_xyz = vertices.min(axis=0)
    max_xyz = vertices.max(axis=0)
    dimensions = max_xyz - min_xyz
    return {
        "name": name,
        "vertex_count": len(vertices),
        "triangle_count": len(faces),
        "watertight": watertight,
        "boundary_edges": boundary,
        "non_manifold_edges": non_manifold,
        "non_manifold_vertices": vertex_defects,
        "degenerate_triangles": degenerate,
        "min_triangle_area_mm2": float(areas.min()),
        "volume_mm3": volume,
        "bounds_min_xyz_mm": min_xyz.tolist(),
        "bounds_max_xyz_mm": max_xyz.tolist(),
        "dimensions_xyz_mm": dimensions.tolist(),
        "fits_bambu_p2s_256": bool(np.all(dimensions <= 256.0)),
    }


def export_binary_stl(mesh: Mesh, path: str | Path) -> None:
    """Write little-endian binary STL with outward unit facet normals."""
    path = Path(path)
    result = validate_mesh(mesh, path.name)
    if not result["watertight"] or not math.isfinite(result["volume_mm3"]) or result["volume_mm3"] <= 0:
        raise ValueError(f"{path.name}: STL requires a closed, outward-wound mesh")
    triangles, normals = _face_vectors(mesh)
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    record = struct.Struct("<12fH")
    with path.open("wb") as output:
        output.write(b"77 GHz PTFE lens assembly (mm)".ljust(80, b"\0"))
        output.write(struct.pack("<I", len(triangles)))
        for normal, triangle in zip(normals, triangles):
            output.write(record.pack(*normal, *triangle.ravel(), 0))
    expected = 84 + record.size * len(triangles)
    if path.stat().st_size != expected:
        raise OSError(f"{path}: expected {expected} bytes")


def radome_inner_radius_at_z(z_mm: float | np.ndarray) -> np.ndarray:
    """Return the full-wave locked dome's free radius in world coordinates."""
    z = np.asarray(z_mm, dtype=float)
    # The ID 210 mm cylinder meets the inner 1:1 roof slope at Z 153.6 mm.
    # The reference Z 157.7 mm is the RF window label and the outer roof knee.
    radius = np.minimum(RADOME_INNER_RADIUS_MM, RADOME_ROOF_TOP_RADIUS_MM
                        + (RADOME_ROOF_TOP_Z_MM - z))
    return np.where((z >= RF_WINDOW_Z_MM[0]) & (z <= RADOME_ROOF_TOP_Z_MM), radius, 0.0)


def check_radome_clearance(
    meshes: Mapping[str, Mesh], focus_offsets_mm=FOCUS_OFFSETS_MM,
) -> dict:
    """Check the full-circle swept envelope at each Y offset, including the roof."""
    offsets = np.asarray(tuple(focus_offsets_mm), dtype=float)
    if offsets.ndim != 1 or not offsets.size or not np.isfinite(offsets).all() or not meshes:
        raise ValueError("Clearance requires parts and at least one finite Y offset")
    vertices = [mesh.vertices for mesh in meshes.values()]
    if any(v.ndim != 2 or v.shape[1] != 3 or not len(v) or not np.isfinite(v).all()
           for v in vertices):
        raise ValueError("Clearance requires finite, nonempty Nx3 vertices for every part")
    z_min = min(float(v[:, 2].min()) for v in vertices)
    z_max = max(float(v[:, 2].max()) for v in vertices)
    in_cavity = RF_WINDOW_Z_MM[0] <= z_min and z_max < RADOME_ROOF_TOP_Z_MM
    in_window = RF_WINDOW_Z_MM[0] <= z_min and z_max <= RF_WINDOW_Z_MM[1]
    radii = [radome_inner_radius_at_z(v[:, 2]) for v in vertices]

    # The radius minus hypot(X, Y) is concave in the modeled cavity. Its minimum
    # over each triangle and each linear span of travel is at a vertex or endpoint.
    positions = []
    for offset in offsets:
        sweep = [np.hypot(v[:, 0], v[:, 1] + offset) for v in vertices]
        gap_by_part = {
            name: float(np.min(radius - part_sweep))
            for name, radius, part_sweep in zip(meshes, radii, sweep)
        }
        limiting_part = min(gap_by_part, key=gap_by_part.__getitem__)
        gap = gap_by_part[limiting_part]
        positions.append({
            "focus_offset_mm": float(offset),
            "min_radial_clearance_mm": gap,
            "max_sweep_radius_mm": max(float(part_sweep.max()) for part_sweep in sweep),
            "limiting_part": limiting_part,
            "zero_interference": in_cavity and gap > 0.0,
        })
    return {
        "z_bounds_mm": [z_min, z_max],
        "within_clean_rf_window": in_window,
        "within_radome_cavity_height": in_cavity,
        "positions": positions,
        "min_radial_clearance_mm": min(p["min_radial_clearance_mm"] for p in positions),
        "max_sweep_radius_mm": max(p["max_sweep_radius_mm"] for p in positions),
        "zero_interference": all(p["zero_interference"] for p in positions),
    }


def _round_report(value):
    if isinstance(value, dict):
        return {key: _round_report(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_round_report(item) for item in value]
    # Preserve sub-nanometer ray error bounds and stabilize dimensional results.
    if isinstance(value, float) and abs(value) >= 1e-9:
        return round(value, 9)
    return value


def build_geometry_report() -> dict:
    """Calculate and gate the offline acceptance report for the standard designs."""
    report = {
        "frequency_ghz": FREQUENCY_GHZ,
        "free_space_wavelength_mm": WAVELENGTH_MM,
        "feed_y_mm": FEED_Y_MM,
        "antenna_phase_center_z_mm": ANTENNA_Z_MM,
        "optical_model": {
            "ray_plane": "meridional focusing plane at design focus (Y offset 0 mm)",
            "beamwidth": "full half-power width from scalar cosine-tapered aperture field",
            "depth_of_focus": "paraxial quarter-wave edge-to-center path error, plus/minus 2 lambda (f/D)^2",
        },
        "radome": {
            "source": "hardware/radome/generate_radome.py: full-wave dome_locked",
            "inner_diameter_mm": 2 * RADOME_INNER_RADIUS_MM,
            "locked_dome_z_lift_mm": RADOME_LOCKED_LIFT_MM,
            "clean_rf_window_z_mm": list(RF_WINDOW_Z_MM),
            "requested_roof_start_r_z_mm": [RADOME_INNER_RADIUS_MM, RF_WINDOW_Z_MM[1]],
            "locked_inner_roof_start_r_z_mm": [RADOME_INNER_RADIUS_MM, RADOME_INNER_ROOF_START_Z_MM],
            "locked_inner_roof_top_r_z_mm": [RADOME_ROOF_TOP_RADIUS_MM, RADOME_ROOF_TOP_Z_MM],
        },
        "plans": {},
        "verification_scope": "offline ray model, mesh geometry, and radome envelope",
    }
    for design in DESIGNS:
        parts = build_parts(design)
        meshes = {name: validate_mesh(mesh, name) for name, mesh in parts.items()}
        for name, stats in meshes.items():
            if not (stats["watertight"] and stats["volume_mm3"] > 0 and stats["fits_bambu_p2s_256"]):
                raise ValueError(f"{design.name}/{name}: mesh acceptance failed")
        clearance = check_radome_clearance(parts)
        if not clearance["zero_interference"] or not clearance["within_clean_rf_window"]:
            raise ValueError(f"{design.name}: locked radome envelope acceptance failed")
        optics = optical_report(design)
        if max(value for key, value in optics["ray_trace"].items() if "upper_bound" in key) >= 1e-9:
            raise ValueError(f"{design.name}: ray trace acceptance failed")
        report["plans"][design.name] = {
            "optics": optics,
            "mount": {
                "lens_insertion_open_side": "+Z" if design.focus_axis == "z" else "+X",
                "retaining_faces": "left/right cheeks" if design.focus_axis == "z" else "top/bottom cheeks",
                "focus_axis": "y",
                "through_slot_axis": "z",
                "through_slot_profile": "rectangular",
                "fastener": "M3",
                "slots": [{
                    "center_xy_mm": [slot.x_center_mm, slot.y_center_mm],
                    "opening_width_mm": slot.width_mm,
                    "opening_length_mm": slot.opening_length_mm,
                    "center_travel_mm": slot.center_travel_mm,
                } for slot in focus_slots(design)],
            },
            "meshes": meshes,
            "radome_clearance": clearance,
        }
    return _round_report(report)


def _write_preview(assemblies: Mapping[str, Mapping[str, Mesh]], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig, axes = plt.subplots(1, len(assemblies), figsize=(11, 5), layout="constrained",
                             subplot_kw={"projection": "3d", "proj_type": "ortho"})
    try:
        for ax, (name, parts) in zip(axes, assemblies.items()):
            for part, mesh in parts.items():
                color = "#3b82f6" if part == "lens" else "#e19a39"
                ax.add_collection3d(Poly3DCollection(mesh.vertices[mesh.faces], facecolors=color,
                                                    shade=True))
            vertices = np.concatenate([mesh.vertices for mesh in parts.values()])
            ax.auto_scale_xyz(*vertices.T)
            ax.set_box_aspect(np.ptp(vertices, axis=0))
            ax.set(xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)", title=name)
            ax.view_init(elev=30, azim=-55)
        fig.savefig(path, dpi=160)
    finally:
        plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--write-stl", action="store_true")
    parser.add_argument("--write-preview", action="store_true")
    parser.add_argument("--write-report", action="store_true")
    args = parser.parse_args()
    report = json.dumps(build_geometry_report(), indent=2, allow_nan=False)
    if not (args.write_report or args.write_stl or args.write_preview):
        print(report)
        return
    args.out_dir.mkdir(parents=True, exist_ok=True)
    if args.write_report:
        (args.out_dir / "geometry_report.json").write_text(report + "\n", encoding="utf-8", newline="\n")
    if args.write_stl or args.write_preview:
        assemblies = {design.name: build_parts(design) for design in DESIGNS}
        if args.write_stl:
            for name, parts in assemblies.items():
                for part, mesh in parts.items():
                    export_binary_stl(mesh, args.out_dir / f"{name}_{part}.stl")
        if args.write_preview:
            _write_preview(assemblies, args.out_dir / "ptfe_lens_preview.png")


if __name__ == "__main__":
    main()
