import math
import time
import unittest
from dataclasses import replace

import numpy as np

import polar_intensity_dsp as dsp


class PolarIntensityDspTests(unittest.TestCase):
    def assert_arrays_equal(self, actual, expected):
        self.assertTrue(np.array_equal(actual, expected), (actual, expected))

    def assert_arrays_close(self, actual, expected, *, rtol=1e-7):
        self.assertEqual(np.shape(actual), np.shape(expected))
        self.assertTrue(np.allclose(actual, expected, rtol=rtol, atol=1e-12, equal_nan=True), (actual, expected))

    def test_q9_relative_db_conversion_and_validation(self):
        raw = np.array([[0, 512], [1024, 2048]], dtype=np.uint16)
        original = raw.copy()
        raw.setflags(write=False)
        factor = 20.0 * math.log10(2.0)
        self.assertEqual(dsp.TI_Q9_DB_PER_COUNT, factor / 512)
        db = dsp.q9_counts_to_relative_db(raw)
        self.assertEqual(db.dtype, np.float64)
        self.assert_arrays_close(db, np.array([[0, 1], [2, 4]]) * factor)
        self.assert_arrays_close(dsp.q9_counts_to_relative_db(raw, q_bits=8,
                                  num_virtual_antennas=2, offset_db=-3), db - 3)
        self.assert_arrays_equal(raw, original)
        for args, kwargs in [([-1], {}), ([np.nan], {}), ([np.inf], {}),
                             ([0], {'q_bits': 0}), ([0], {'q_bits': 0.5}),
                             ([0], {'num_virtual_antennas': 0}),
                             ([0], {'offset_db': np.inf})]:
            with self.subTest(args=args, kwargs=kwargs), self.assertRaises(ValueError):
                dsp.q9_counts_to_relative_db(args, **kwargs)

    def test_fixed_db_window_preserves_nan_and_does_not_modify_source(self):
        db = np.array([10, 35, 55, 75, 90, np.nan])
        db.setflags(write=False)
        self.assert_arrays_close(dsp.apply_fixed_db_window(db), [0, 0, .5, 1, 1, np.nan])
        self.assert_arrays_close(dsp.apply_fixed_db_window(db, floor_db=25, span_db=20),
                                   [0, .5, 1, 1, 1, np.nan])
        for kwargs in ({'span_db': 0}, {'span_db': np.inf}, {'floor_db': np.nan}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                dsp.apply_fixed_db_window(db, **kwargs)

    def test_cfar_detects_single_target_and_resists_nearby_strong_interference(self):
        grid = np.full((13, 28), 40.0)
        grid[6, 12] = 57
        result = dsp.polar_os_cfar_2d(grid)
        self.assert_arrays_equal(np.argwhere(result.detections), [[6, 12]])
        grid[6, 16] = 90  # Strong reflector in the target's training window.
        grid[5, 13] = 66  # Neighbour in the guard region.
        grid.setflags(write=False)
        result = dsp.polar_os_cfar_2d(grid)
        self.assertTrue(result.detections[6, 12])
        self.assertEqual(result.noise_floor_db[6, 12], 40)
        self.assertEqual(result.threshold_db_map[6, 12], 50)
        self.assertEqual(result.margin_db[6, 12], 7)
        self.assertEqual(result.ref_count[6, 12], 76)
        self.assertEqual(grid[6, 16], 90)

    def test_cfar_suppresses_clutter_edge_and_excludes_blind_and_masked_cells(self):
        grid = np.full((11, 24), 29.0)
        grid[:, 12:] = 60  # Broad step in clutter level.
        grid[:, :2] = 120  # DC / near-range leak.
        grid[5, 3] = 44
        grid[4, 4] = 999
        mask = np.ones(grid.shape, dtype=bool)
        mask[4, 4] = False
        cfg = dsp.OsCfarConfig(min_range_bin=2)
        result = dsp.polar_os_cfar_2d(grid, cfg, valid_mask=mask)
        self.assertTrue(result.detections[5, 3])
        self.assertEqual(result.noise_floor_db[5, 3], 29)
        self.assertFalse(result.detections[:, :2].any())
        self.assertFalse(result.detections[:, 11:14].any())
        self.assertTrue(np.isnan(result.noise_floor_db[4, 4]))
        self.assertEqual(result.ref_count[4, 4], 0)
        self.assertFalse(mask[4, 4])

    def test_cfar_wraps_north_and_closes_across_missing_sectors(self):
        angles = [0, 1, 2, 40, 41, 358, 359]
        grid = np.full((len(angles), 15), 79.0)
        grid[[0, 1, 2, 5, 6], :] = 32
        grid[0, 7] = 49
        grid[6, 7] = 48
        cfg = dsp.OsCfarConfig(guard_range=0, train_range=1, guard_azimuth=0,
                               train_azimuth=2, min_valid_refs=9)
        result = dsp.polar_os_cfar_2d(grid, cfg, azimuth_deg=angles, max_azimuth_gap_deg=1.5)
        self.assertTrue(result.detections[0, 7])
        self.assertTrue(result.detections[6, 7])
        self.assertEqual(result.ref_count[0, 7], 14)
        self.assertEqual(result.ref_count[6, 7], 11)
        self.assertEqual(result.ref_count[3, 7], 5)
        self.assertFalse(result.detections[3, 7])
        for field in (result.noise_floor_db, result.threshold_db_map, result.margin_db):
            self.assertTrue(np.isnan(field[3, 7]))
        result = dsp.polar_os_cfar_2d(grid, replace(cfg, wrap_azimuth=False),
                                      azimuth_deg=angles, max_azimuth_gap_deg=1.5)
        self.assertEqual(result.ref_count[0, 7], 8)
        self.assertFalse(result.detections[0, 7])
        fractional = [0, .1, .2, 40, 40.1, 359.8, 359.9]
        result = dsp.polar_os_cfar_2d(grid, cfg, azimuth_deg=fractional, max_azimuth_gap_deg=.1)
        self.assertEqual(result.ref_count[0, 7], 14)
        self.assertTrue(result.detections[0, 7])

    def test_cfar_short_grids_do_not_duplicate_or_wrap_range_references(self):
        grid = np.array([[100.0, 20.0, 50.0, 70.0], [99.0, 25.0, 15.0, np.nan]])
        cfg = dsp.OsCfarConfig(guard_range=0, train_range=1, guard_azimuth=0,
                               train_azimuth=3, min_valid_refs=1, order_quantile=.5)
        result = dsp.polar_os_cfar_2d(grid, cfg)
        self.assertEqual(result.ref_count[0, 1], 3)
        self.assertEqual(result.noise_floor_db[0, 1], 25)
        self.assertEqual(result.ref_count[0, 3], 2)
        self.assertEqual(result.noise_floor_db[0, 3], 15)
        with self.assertRaises(ValueError):
            dsp.polar_os_cfar_2d(grid, valid_mask=np.ones((2, 1), dtype=bool))

    def test_smoothing_reduces_variance_and_resets_with_generation_or_shape(self):
        rng = np.random.default_rng(222)
        frames = rng.normal(40, 6, (60, 4, 8))
        smoother = dsp.PolarScanSmoother(alpha=.35)
        smoothed = np.array([smoother.update(frame, generation='old') for frame in frames])
        self.assertLess(smoothed[7:].var(), .4 * frames[7:].var())
        self.assert_arrays_equal(smoother.update(frames[-1], generation='new'), frames[-1])
        returned = smoother.update([[5.0]], generation='new')
        self.assert_arrays_equal(returned, [[5.0]])
        returned[0, 0] = 500
        self.assert_arrays_close(smoother.update([[15.0]], generation='new'), [[8.5]])

    def test_smoothing_preserves_unobserved_and_can_explicitly_carry_history(self):
        current = np.array([[30, np.nan, 55, 100, np.nan]])
        previous = np.array([[50, 40, np.nan, 10, np.nan]])
        mask = [[True, True, True, False, True]]
        current.setflags(write=False)
        previous.setflags(write=False)
        self.assert_arrays_close(dsp.exponential_smooth_polar(current, previous, alpha=.25, valid_mask=mask),
                                   [[45, np.nan, 55, np.nan, np.nan]])
        self.assert_arrays_close(dsp.exponential_smooth_polar(current, previous, alpha=.25, valid_mask=mask,
                                   carry_unobserved=True), [[45, 40, 55, 10, np.nan]])
        for alpha in (0, 1.1, np.nan):
            with self.subTest(alpha=alpha), self.assertRaises(ValueError):
                dsp.exponential_smooth_polar(current, previous, alpha=alpha)

    def test_rl_deepens_two_target_valley_narrows_beam_and_preserves_power(self):
        psf_x = np.arange(-9, 10)
        psf = dsp.normalize_psf_kernel(np.exp(-.5 * (psf_x / 2.6) ** 2))
        truth = np.full((81, 2), 1e-10)
        truth[[37, 43], 0] = 1
        truth[40, 1] = 1
        blurred = np.stack([np.convolve(column, psf, mode='same') for column in truth.T], axis=1)
        db = 10 * np.log10(blurred) + 65
        db.setflags(write=False)
        result = dsp.richardson_lucy_azimuth_sharpen(db, psf, iterations=20)
        sharpened = result['sharpened_db']
        self.assertTrue(result['experimental'] and result['psf_normalized'])
        self.assertEqual(result['iterations'], 20)
        self.assertEqual(result['max_gain_db'], 12)
        def valley(values):
            return np.mean(values[[37, 43], 0]) - values[40, 0]

        def width(values):
            return np.count_nonzero(values[:, 1] >= values[:, 1].max() - 3)

        self.assertGreater(valley(sharpened), valley(db) + 1.5)
        self.assertLess(width(sharpened), width(db))
        self.assert_arrays_close((10 ** (sharpened / 10)).sum(axis=0),
                                   (10 ** (db / 10)).sum(axis=0), rtol=.015)
        self.assertTrue(np.all(sharpened <= db + 12))

    def test_rl_keeps_nan_and_flat_observed_support_and_validates_psf(self):
        for payload in ('{"kernel":[1,2,1]}', {'psf':[1, 2, 1]},
                        {'angles_deg':[-1, 0, 1], 'weights':[1, 2, 1]}):
            self.assert_arrays_close(dsp.load_psf_kernel_from_json(payload), [.25, .5, .25])
        for kernel in ([], [0, 0], [1, -1], [np.inf], [np.nan], [[1]]):
            with self.subTest(kernel=kernel), self.assertRaises(ValueError):
                dsp.normalize_psf_kernel(kernel)
        for payload in ({}, {'angles_deg':[0], 'weights':[1, 2]}, 'invalid'):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                dsp.load_psf_kernel_from_json(payload)
        grid = np.full((12, 2), 4000.0)
        grid[3:7] = np.nan
        for wrap in (True, False):
            result = dsp.richardson_lucy_azimuth_sharpen(grid, [1, 4, 2, 1], wrap_azimuth=wrap)
            self.assert_arrays_close(result['sharpened_db'], grid)
        for kwargs in ({'iterations': 0}, {'iterations': 31}, {'max_gain_db': -1}, {'eps': 0}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                dsp.richardson_lucy_azimuth_sharpen(grid, [1], **kwargs)

    def test_cfar_processes_1024_by_512_grid(self):
        rng = np.random.default_rng(75)
        grid = rng.normal(40, 1.0, (1024, 512))
        grid[500, 10] = 88
        started = time.perf_counter()
        result = dsp.polar_os_cfar_2d(grid)
        elapsed = time.perf_counter() - started
        self.assertTrue(result.detections[500, 10])
        self.assertEqual(np.count_nonzero(result.detections), 1)
        self.assertLess(elapsed, 3.0, f'1024 × 512 CFAR took {elapsed:.3f} s')

    def test_stc_compensation_suppresses_near_and_lifts_far_with_cap(self):
        ranges = np.array([0.0, 4.0, 20.0, 60.0, 1000.0])
        grid = np.array([[50.0, 50.0, 50.0, 50.0, 50.0],
                         [np.nan, 40.0, 40.0, np.nan, 40.0]])
        unchanged = dsp.apply_stc_compensation_db(grid, ranges, slope_db_per_decade=0.0)
        self.assert_arrays_close(unchanged, grid)

        adjusted = dsp.apply_stc_compensation_db(
            grid, ranges, slope_db_per_decade=18.0, ref_range_m=20.0, max_adjust_db=24.0
        )
        self.assertAlmostEqual(adjusted[0, 0], 26.0)
        self.assertAlmostEqual(adjusted[0, 1], 50.0 + 18.0 * np.log10(4.0 / 20.0))
        self.assertAlmostEqual(adjusted[0, 2], 50.0)
        self.assertAlmostEqual(adjusted[0, 3], 50.0 + 18.0 * np.log10(60.0 / 20.0))
        self.assertAlmostEqual(adjusted[0, 4], 74.0)
        self.assertTrue(np.isnan(adjusted[1, 0]))
        self.assertTrue(np.isnan(adjusted[1, 3]))
        self.assertAlmostEqual(adjusted[1, 1], 40.0 + 18.0 * np.log10(4.0 / 20.0))

        for kwargs in ({'slope_db_per_decade': -1.0}, {'ref_range_m': 0.0}, {'max_adjust_db': -1.0}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                dsp.apply_stc_compensation_db(grid, ranges, **kwargs)
