"""Offline optical and mechanical acceptance for the P3.1 lens designs."""

import json
import math
import struct
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from hardware.lens import generate_ptfe_lens as lens


ROOT = Path(__file__).resolve().parents[1]


class PtfeLensGeometryTests(unittest.TestCase):
    def test_full_aperture_has_constant_optical_path_and_axial_output(self):
        for design in lens.DESIGNS:
            with self.subTest(design=design.name):
                u = np.linspace(-design.aperture_mm / 2, design.aperture_mm / 2, 801)
                sag = lens.hyperbolic_sag_mm(u, design.focal_length_mm, design.refractive_index)
                opl = np.hypot(u, design.focal_length_mm + sag) - design.refractive_index * sag
                self.assertLess(np.max(np.abs(opl - design.focal_length_mm)), 1e-9)
                trace = lens.trace_optical_rays(design, u)
                self.assertLess(np.max(np.abs(trace.relative_opl_mm - opl)), 1e-9)
                self.assertLess(np.max(np.abs(trace.inside_angle_rad)), 1e-9)
                self.assertLess(np.max(np.abs(trace.exit_angle_rad)), 1e-9)
                self.assertLess(np.max(np.abs(trace.snell_residual)), 1e-9)

    def test_theoretical_beamwidth_is_full_width_at_half_power(self):
        for design, expected_deg in zip(lens.DESIGNS, (8.0, 3.2), strict=True):
            with self.subTest(design=design.name):
                optics = lens.optical_report(design)
                width = optics["theoretical_3db_beamwidth_deg"]
                self.assertAlmostEqual(width, expected_deg, delta=0.4)
                u = np.linspace(-design.aperture_mm / 2, design.aperture_mm / 2, 1001)
                illumination = np.cos(np.pi * u / design.aperture_mm)
                phase = 2 * np.pi * u * math.sin(math.radians(width / 2)) / lens.WAVELENGTH_MM
                relative_power = abs(np.dot(illumination, np.exp(1j * phase)) / illumination.sum()) ** 2
                self.assertAlmostEqual(relative_power, 0.5, places=5)

    def test_meshes_are_watertight_and_fit_the_printer(self):
        for design in lens.DESIGNS:
            for name, mesh in lens.build_parts(design).items():
                with self.subTest(design=design.name, part=name):
                    result = lens.validate_mesh(mesh, name)
                    self.assertTrue(result["watertight"])
                    self.assertEqual(result["boundary_edges"], 0)
                    self.assertEqual(result["non_manifold_edges"], 0)
                    self.assertEqual(result["non_manifold_vertices"], 0)
                    self.assertEqual(result["degenerate_triangles"], 0)
                    self.assertGreater(result["volume_mm3"], 0)
                    self.assertGreater(result["min_triangle_area_mm2"], 1e-9)
                    self.assertTrue(result["fits_bambu_p2s_256"])

    def test_binary_stl_has_outward_unit_normals_and_expected_size(self):
        with TemporaryDirectory() as temp_dir:
            for design in lens.DESIGNS:
                for name, mesh in lens.build_parts(design).items():
                    with self.subTest(design=design.name, part=name):
                        path = Path(temp_dir) / f"{design.name}_{name}.stl"
                        lens.export_binary_stl(mesh, path)
                        data = path.read_bytes()
                        tri_count = len(mesh.faces)
                        self.assertEqual(struct.unpack_from("<I", data, 80)[0], tri_count)
                        self.assertEqual(len(data), 84 + 50 * tri_count)
                        for record in struct.iter_unpack("<12fH", data[84:]):
                            normal = record[:3]
                            a, b, c = np.asarray(record[3:12]).reshape(3, 3)
                            self.assertTrue(np.all(np.isfinite(normal)))
                            self.assertAlmostEqual(np.linalg.norm(normal), 1.0, places=6)
                            self.assertGreater(np.dot(normal, np.cross(b - a, c - a)), 0)

    def test_mesh_validator_detects_missing_faces_and_wrong_edge_winding(self):
        mesh = lens.build_lens(lens.DESIGNS[0])
        open_mesh = lens.Mesh(mesh.vertices, mesh.faces[1:])
        result = lens.validate_mesh(open_mesh, "open mesh")
        self.assertFalse(result["watertight"])
        self.assertEqual(result["boundary_edges"], 3)

        reversed_faces = mesh.faces.copy()
        reversed_faces[0] = reversed_faces[0, ::-1]
        invalid_mesh = lens.Mesh(mesh.vertices, reversed_faces)
        result = lens.validate_mesh(invalid_mesh, "inconsistent winding")
        self.assertFalse(result["watertight"])
        self.assertEqual(result["boundary_edges"], 0)
        self.assertEqual(result["non_manifold_edges"], 3)

    def test_m3_slot_sweeps_are_open_through_the_mount(self):
        for design in lens.DESIGNS:
            mesh = lens.build_mount(design)
            triangles = mesh.vertices[mesh.faces]
            horizontal = np.ptp(triangles[:, :, 2], axis=1) == 0
            xy = triangles[horizontal, :, :2]
            edges = np.roll(xy, -1, axis=1) - xy

            def vertical_line_hits_face(x, y):
                v = np.array([x, y]) - xy
                signs = edges[:, :, 0] * v[:, :, 1] - edges[:, :, 1] * v[:, :, 0]
                return np.any(np.all(signs >= 0, axis=1) | np.all(signs <= 0, axis=1))

            slots = lens.focus_slots(design)
            self.assertEqual(len(slots), 2)
            self.assertGreater(slots[1].x_center_mm - slots[0].x_center_mm, slots[0].width_mm)
            for slot in slots:
                with self.subTest(design=design.name, x=slot.x_center_mm):
                    self.assertGreaterEqual(slot.center_travel_mm, 10.0)
                    x, y = slot.x_center_mm, slot.y_center_mm
                    for offset in (-5.0, 0.0, 5.0):
                        for angle in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                            self.assertFalse(vertical_line_hits_face(
                                x + 1.5 * math.cos(angle), y + offset + 1.5 * math.sin(angle)
                            ))
                    self.assertTrue(vertical_line_hits_face(x + 2.0, y))
                    self.assertTrue(vertical_line_hits_face(x, y - 7.0))

    def test_rotating_assembly_clears_radome_at_every_focus_position(self):
        self.assertEqual(lens.RADOME_INNER_RADIUS_MM, 105.0)
        for design in lens.DESIGNS:
            parts = lens.build_parts(design)
            with self.subTest(design=design.name):
                if design.focus_axis == "x":
                    self.assertTrue(all(np.max(np.abs(mesh.vertices[:, 0])) <= 44.0
                                        for mesh in parts.values()))
                result = lens.check_radome_clearance(parts)
                self.assertTrue(result["zero_interference"])
                self.assertTrue(result["within_clean_rf_window"])
                self.assertEqual([item["focus_offset_mm"] for item in result["positions"]],
                                 [-5.0, 0.0, 5.0])
                vertices = np.concatenate([mesh.vertices for mesh in parts.values()])
                self.assertGreaterEqual(float(vertices[:, 2].min()), 30.0)
                self.assertLessEqual(float(vertices[:, 2].max()), 157.7)
                for item in result["positions"]:
                    self.assertTrue(item["zero_interference"])
                    sweep = np.max(np.hypot(vertices[:, 0], vertices[:, 1] + item["focus_offset_mm"]))
                    self.assertLess(item["max_sweep_radius_mm"], 105.0)
                    self.assertAlmostEqual(item["max_sweep_radius_mm"], sweep)
                    self.assertAlmostEqual(item["min_radial_clearance_mm"], 105.0 - sweep)
                    self.assertGreater(item["min_radial_clearance_mm"], 0)

    def test_clearance_rejects_y_overrun_and_collision_with_locked_cone(self):
        mesh = lens.build_lens(lens.DESIGNS[1])
        pushed = lens.Mesh(mesh.vertices + [0, 40, 0], mesh.faces)
        result = lens.check_radome_clearance({"pushed": pushed})
        self.assertFalse(result["zero_interference"])
        self.assertLess(result["min_radial_clearance_mm"], 0)
        self.assertTrue(result["within_clean_rf_window"])

        self.assertAlmostEqual(lens.radome_inner_radius_at_z(153.6), 105.0)
        self.assertAlmostEqual(lens.radome_inner_radius_at_z(157.7), 100.9)
        self.assertAlmostEqual(lens.radome_inner_radius_at_z(246.8), 11.8)
        raised = lens.Mesh(mesh.vertices + [0, 0, 105], mesh.faces)
        result = lens.check_radome_clearance({"raised": raised})
        self.assertLess(result["max_sweep_radius_mm"], 105.0)
        self.assertLess(result["min_radial_clearance_mm"], 0)
        self.assertFalse(result["zero_interference"])
        self.assertFalse(result["within_clean_rf_window"])

    def test_checked_in_report_matches_recalculation_and_default_cli(self):
        path = ROOT / "hardware" / "lens" / "geometry_report.json"
        checked_in = path.read_bytes()
        self.assertNotIn(b"\r", checked_in)
        regenerated = json.dumps(lens.build_geometry_report(), indent=2, allow_nan=False) + "\n"
        self.assertEqual(checked_in, regenerated.encode("utf-8"))
        with TemporaryDirectory() as temp_dir:
            run = subprocess.run(
                [sys.executable, "-B", str(Path(lens.__file__)), "--out-dir", temp_dir],
                check=True, capture_output=True,
            )
            self.assertEqual(json.loads(run.stdout), json.loads(checked_in))
            self.assertEqual(list(Path(temp_dir).iterdir()), [])


if __name__ == "__main__":
    unittest.main()
