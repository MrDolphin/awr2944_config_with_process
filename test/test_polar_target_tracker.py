"""Offline TLV2 clustering and tracking acceptance with deterministic fixtures."""

import math
import unittest

import numpy as np

from polar_intensity_dsp import OsCfarResult, polar_os_cfar_2d
from polar_target_tracker import (
    PolarClusterConfig,
    PolarTargetTracker,
    PolarTrackerConfig,
    extract_polar_clusters,
)


def cfar_fixture(angles, cells, bins=64):
    margin = np.full((len(angles), bins), -10.0)
    for row, col, value in cells:
        margin[row, col] = value
    floor = np.full_like(margin, 35.0)
    return OsCfarResult(floor, floor + 10, margin, margin > 0, np.full_like(margin, 50))


class PolarClusterTests(unittest.TestCase):
    def test_north_wrap_weighted_centroid_scr_and_area_without_mutation(self):
        angles = np.arange(0.0, 360.0, 2.0)
        result = cfar_fixture(angles, [(179, 10, 10), (0, 10, 20)])
        originals = [arr.copy() for arr in vars(result).values()]
        for arr in vars(result).values():
            arr.flags.writeable = False
        angles.flags.writeable = False
        cluster, = extract_polar_clusters(result, angles, bin_size_m=2)
        self.assertEqual(cluster.cell_count, 2)
        expected = math.degrees(math.atan2(math.sin(math.radians(-2)),
                                           10 + math.cos(math.radians(-2)))) % 360
        self.assertAlmostEqual(cluster.azimuth_deg, expected)
        self.assertAlmostEqual(cluster.range_m, 20)
        self.assertAlmostEqual(cluster.x_m, -20 * math.sin(math.radians(expected)))
        self.assertAlmostEqual(cluster.y_m, 20 * math.cos(math.radians(expected)))
        self.assertEqual(cluster.peak_scr_db, 30)
        self.assertEqual(cluster.mean_scr_db, 25)
        self.assertEqual(cluster.peak_margin_db, 20)
        self.assertAlmostEqual(cluster.azimuth_start_deg, 357)
        self.assertAlmostEqual(cluster.azimuth_span_deg, 4)
        self.assertAlmostEqual(cluster.area_m2, 2 * 20 * 2 * math.radians(2))
        for arr, original in zip(vars(result).values(), originals):
            self.assertTrue(np.array_equal(arr, original))
        no_axis, = extract_polar_clusters(result, angles)
        for field in ('range_m', 'x_m', 'y_m', 'area_m2'):
            self.assertIsNone(no_axis.to_dict()[field])
        self.assertEqual(len(extract_polar_clusters(
            result, angles, config=PolarClusterConfig(wrap_azimuth=False))), 2)

    def test_diagonal_connectivity_filters_and_gap_edges(self):
        angles = [358, 0, 2, 100, 102]
        result = cfar_fixture(angles, [(0, 10, 10), (1, 11, 20), (2, 11, 3),
                                       (3, 11, 7), (4, 11, 8)])
        self.assertEqual(len(extract_polar_clusters(result, angles)), 1)
        split = extract_polar_clusters(result, angles, max_azimuth_gap_deg=5)
        self.assertEqual([item.cell_count for item in split], [3, 2])
        self.assertAlmostEqual(split[0].range_bin, 10 + (100 + 10**.3) / (110 + 10**.3))
        masked = extract_polar_clusters(result, angles, azimuth_edge_mask=[True, True, False, True, False])
        self.assertEqual(split, masked)
        filtered = extract_polar_clusters(result, angles,
            config=PolarClusterConfig(connectivity=4, min_cells=2, min_margin_db=5),
            max_azimuth_gap_deg=5)
        self.assertEqual([item.cell_count for item in filtered], [2])
        self.assertAlmostEqual(filtered[0].range_bin, 11)


class PolarTrackerTests(unittest.TestCase):
    def test_seeded_sea_clutter_buoy_crossing_and_coasting(self):
        rng = np.random.default_rng(42)
        angles = np.arange(360, dtype=float)
        spike_angles = rng.permutation(np.arange(90, 291, 20))
        tracker = PolarTargetTracker()
        identities = {}
        for t in range(21):
            y_a, y_b = 49.0, 52.0
            targets = {'buoy': (-26, 41), 'a': (-16 + 1.6 * t, y_a), 'b': (16 - 1.6 * t, y_b)}
            grid = 34.0 + 10 * np.log10(1 + rng.exponential(size=(360, 150)))
            # A transient spike at independently ordered locations outside the target sector.
            grid[spike_angles[t % len(spike_angles)], 120] += 25
            for name, (x, y) in targets.items():
                if name == 'a' and t in (7, 8):
                    continue
                yaw = round(math.degrees(math.atan2(-x, y))) % 360
                distance = round(math.hypot(x, y) / .5)
                grid[yaw, distance] += 31
            detections = polar_os_cfar_2d(grid)
            clusters = extract_polar_clusters(detections, angles, bin_size_m=.5)
            tracks = tracker.update(clusters, float(t), generation='scan')
            self.assertEqual(len(tracks), 0 if t < 2 else 3, (t, tracks))
            if t < 2:
                continue
            for name, (x, y) in targets.items():
                track = min(tracks, key=lambda item: math.hypot(item.x - x, item.y - y))
                self.assertEqual(track.track_id, identities.setdefault(name, track.track_id), (t, name))
                self.assertLess(math.hypot(track.x - x, track.y - y), 1.6)
                if name == 'a' and t in (7, 8):
                    self.assertEqual(track.missed, t - 6)
                if t == 20:
                    self.assertAlmostEqual(track.vx, {'a': 1.6, 'b': -1.6, 'buoy': 0}[name], delta=.25)
                    self.assertAlmostEqual(track.vy, 0, delta=.25)
            self.assertEqual(len(set(identities.values())), 3)
        for t in range(21, 26):
            tracks = tracker.update([], float(t), generation='scan')
            self.assertEqual(len(tracks), 3 if t < 25 else 0)
        self.assertEqual(tracker.tracks, [])

    def test_north_motion_and_bin_units_then_generation_and_time_resets(self):
        tracker = PolarTargetTracker(units='bin')
        angles = [0, 1, 2, 356, 357, 358, 359]
        for t, pair in enumerate(((5, 6), (6, 0), (1, 2))):
            cluster, = extract_polar_clusters(cfar_fixture(
                angles, [(row, 30, 10) for row in pair]), angles, max_azimuth_gap_deg=2)
            tracker.update([cluster], float(t), generation='one')
            track, = tracker.tracks
            self.assertEqual(track.track_id, 1)
        track, = tracker.confirmed_tracks
        self.assertEqual(track.units, 'bin')
        self.assertIsNone(track.range_m)
        self.assertIsNone(track.area_m2)
        self.assertLess(track.x, 0)
        self.assertLess(track.vx, 0)
        self.assertEqual(track.hit_history, (True, True, True))
        self.assertEqual(len(track.trail), 3)
        self.assertEqual(tracker.update([cluster], 3, generation='two'), [])
        self.assertEqual(tracker.tracks[0].age, 1)
        tracker.update([cluster], 4, generation='two')
        self.assertEqual(tracker.tracks[0].age, 2)
        self.assertEqual(tracker.update([cluster], 3.5, generation='two'), [])
        self.assertEqual(tracker.tracks[0].hits, 1)

    def test_assignment_maximizes_valid_matches_before_minimizing_cost(self):
        angles = [270]
        tracker = PolarTargetTracker(PolarTrackerConfig(confirm_hits=1, max_gate_distance=4))
        def clusters(bins):
            return extract_polar_clusters(cfar_fixture(angles, [(0, col, 20) for col in bins]), angles,
                                          bin_size_m=1)
        before = tracker.update(clusters([10, 14]), 0)
        # The x=10 track is closer to 11 than 7, but taking 11 strands the second track.
        after = tracker.update(clusters([7, 11]), 1)
        self.assertEqual([track.track_id for track in after], [track.track_id for track in before])
        self.assertTrue(all(track.missed == 0 for track in after))
        self.assertLess(after[0].x, 10)
        self.assertLess(after[1].x, 14)

    def test_mahalanobis_gate_and_confirmed_priority(self):
        angles = [270]

        def cluster(bin):
            return extract_polar_clusters(cfar_fixture(angles, [(0, bin, 20)]), angles,
                                          bin_size_m=1)

        tracker = PolarTargetTracker()
        for t in range(3):
            tracker.update(cluster(10), t)
        self.assertEqual(tracker.confirmed_tracks[0].track_id, 1)
        # The 7 m displacement is inside the Euclidean gate but outside the
        # innovation gate when the next timestamp has little prediction time.
        tracker.update(cluster(17), 2.1)
        self.assertEqual([(item.track_id, item.missed) for item in tracker.tracks], [(1, 1), (2, 0)])
        tracker.update(cluster(15), 4)
        self.assertEqual([(item.track_id, item.hits) for item in tracker.tracks], [(1, 4), (2, 1)])

    def test_tentative_track_drops_when_initial_window_can_no_longer_confirm(self):
        angles = [0]
        clusters = extract_polar_clusters(cfar_fixture(angles, [(0, 20, 10)]), angles, bin_size_m=1)
        tracker = PolarTargetTracker(PolarTrackerConfig(confirm_hits=3, confirm_window=4, max_missed_tentative=8))
        tracker.update(clusters, 0)
        self.assertEqual(len(tracker.tracks), 1)
        tracker.update([], 1)
        self.assertEqual(len(tracker.tracks), 1)
        tracker.update([], 2)
        self.assertEqual(tracker.tracks, [])
