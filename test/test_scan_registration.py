import unittest

from scan_registration import (
    AngleSample,
    EncoderDirectionVerifier,
    estimate_frame_yaw,
    register_points,
)


class ScanRegistrationTests(unittest.TestCase):
    def test_heading_interpolates_short_arc_and_checks_quality(self):
        from scan_registration import HeadingHistory, HeadingSample, interpolate_heading

        history = HeadingHistory(capacity=2)
        self.assertEqual(interpolate_heading(1.0, history), (None, "heading_unavailable"))
        history.append(HeadingSample(1.0, 359.0))
        self.assertEqual(interpolate_heading(1.01, history), (None, "heading_unbracketed"))
        history.append(HeadingSample(1.125, 1.0))
        self.assertEqual(interpolate_heading(1.0625, history), (0.0, None))
        self.assertEqual(interpolate_heading(1.125, history), (1.0, None))
        self.assertEqual(interpolate_heading(0.99, history), (None, "heading_unbracketed"))
        self.assertEqual(interpolate_heading(2.0, history), (None, "heading_stale"))
        self.assertEqual(interpolate_heading(1.0625, history, max_gap_s=0.1),
                         (None, "heading_sample_gap"))
        history.append(HeadingSample(1.25, 60.0))
        self.assertEqual(tuple(sample.heading_deg for sample in history), (1.0, 60.0))
        self.assertEqual(interpolate_heading(1.2, history), (None, "heading_step_exceeded"))
        with self.assertRaises(ValueError):
            history.append(HeadingSample(1.25, 10.0))
        for stamp, angle, source in ((float("inf"), 0, "imu"), (1, float("nan"), "imu"),
                                     (1, 0, " ")):
            with self.subTest(stamp=stamp, angle=angle, source=source), self.assertRaises(ValueError):
                HeadingSample(stamp, angle, source)
        history.clear()
        self.assertEqual(tuple(history), ())
        history.append(HeadingSample(1.0, 1.0))
        history.append(HeadingSample(1.125, 359.0))
        self.assertEqual(interpolate_heading(1.0625, history), (0.0, None))

    def test_heading_compensation_preserves_encoder_quality_and_default_behavior(self):
        from scan_registration import apply_heading_compensation

        args = (1.02, AngleSample(1, 1, 20), AngleSample(1.04, 1.04, 26))
        plain = estimate_frame_yaw(*args, direction=1)
        self.assertEqual(plain.yaw_deg, 23.0)
        self.assertFalse(plain.pose_compensated)
        self.assertIsNone(plain.turntable_yaw_deg)
        self.assertIs(apply_heading_compensation(plain, None), plain)
        result = estimate_frame_yaw(*args, direction=1, heading_deg=347)
        self.assertEqual((result.yaw_deg, result.turntable_yaw_deg, result.heading_deg),
                         (10.0, 23.0, 347.0))
        self.assertTrue(result.pose_compensated)
        rejected = apply_heading_compensation(plain, None, heading_reason="heading_stale")
        self.assertEqual(rejected.status, "heading_stale")
        self.assertIsNone(rejected.yaw_deg)
        self.assertFalse(rejected.pose_compensated)
        self.assertEqual(rejected.sample_gap_s, plain.sample_gap_s)
        self.assertEqual(estimate_frame_yaw(*args, direction=1, heading_deg=float("nan")).status,
                         "heading_unavailable")
        self.assertEqual(estimate_frame_yaw(*args, direction=1, max_span_deg=1, heading_deg=10).status,
                         "angular_span")

    def test_device_clock_fit_uses_wrapped_cycles_and_smooths_host_jitter(self):
        from scan_registration import DeviceCycleClock

        clock = DeviceCycleClock()
        self.assertEqual(clock.observe(2**32 - 100, 10.00), (10.0, None))
        self.assertEqual(clock.observe(0, 10.02), (10.02, None))
        estimated, status = clock.observe(100, 10.05)
        self.assertIsNone(status)
        self.assertAlmostEqual(estimated, 10.0483333333)
        self.assertEqual(clock.observe(100, 10.06), (None, "duplicate_device_clock_counter"))
        for invalid in (None, -1, 2**32, True, 110.0):
            self.assertEqual(clock.observe(invalid, 10.06), (None, "invalid_device_clock_counter"))
        self.assertEqual(clock.observe(200, 10.25), (10.25, "device_clock_reset"))
        self.assertEqual(clock.observe(300, 10.24), (10.24, "device_clock_reset"))
        self.assertEqual(clock.observe(400, 10.26), (10.26, None))

    def test_device_clock_fit_keeps_only_the_latest_64_observations(self):
        from scan_registration import DeviceCycleClock

        clock = DeviceCycleClock()
        clock.observe(0, 9.99)
        for n in range(1, 65):
            estimate, status = clock.observe(n, 10 + n * 0.01)
            self.assertIsNone(status)
        self.assertAlmostEqual(estimate, 10.64, places=12)

    def test_encoder_direction_verifier_handles_wrap_and_ignores_jitter(self):
        increasing = EncoderDirectionVerifier(min_travel_deg=2.0)
        self.assertIsNone(increasing.add_angle(359.0))
        self.assertIsNone(increasing.add_angle(0.2))
        self.assertEqual(increasing.add_angle(1.5), 1)

        decreasing = EncoderDirectionVerifier(min_travel_deg=2.0)
        self.assertIsNone(decreasing.add_angle(1.0))
        self.assertIsNone(decreasing.add_angle(0.8))
        self.assertIsNone(decreasing.add_angle(1.0))
        self.assertEqual(decreasing.add_angle(358.5), -1)

    def test_interpolates_across_encoder_wrap_in_both_directions(self):
        ccw = estimate_frame_yaw(
            0.02,
            AngleSample(0.0, 0.0, 350.0),
            AngleSample(0.04, 0.04, 10.0),
            direction=1,
            max_span_deg=30.0,
        )
        self.assertEqual(ccw.status, "registered")
        self.assertAlmostEqual(ccw.yaw_deg, 0.0, places=5)

        cw = estimate_frame_yaw(
            0.02,
            AngleSample(0.0, 0.0, 10.0),
            AngleSample(0.04, 0.04, 350.0),
            direction=-1,
            max_span_deg=30.0,
        )
        self.assertEqual(cw.status, "registered")
        self.assertAlmostEqual(cw.yaw_deg, 0.0, places=5)

    def test_rejects_possible_hidden_revolution_even_when_angles_match(self):
        result = estimate_frame_yaw(
            1.0, AngleSample(0.0, 0.0, 30.0), AngleSample(2.0, 2.0, 30.0),
            direction=1, max_gap_s=2.1,
        )
        self.assertEqual(result.status, "ambiguous_wrap")

    def test_applies_zero_and_mounting_yaw_only_after_interpolation(self):
        result = estimate_frame_yaw(
            0.02,
            AngleSample(0.0, 0.0, 20.0),
            AngleSample(0.04, 0.04, 26.0),
            direction=1,
            zero_deg=10.0,
            mounting_yaw_deg=5.0,
            max_span_deg=30.0,
        )
        self.assertAlmostEqual(result.yaw_deg, 18.0)

    def test_rejects_unbracketed_stale_slow_or_ambiguous_samples(self):
        before = AngleSample(0.0, 0.01, 0.0)
        after = AngleSample(0.20, 0.21, 36.0)
        self.assertEqual(estimate_frame_yaw(-0.01, before, after, direction=1).status, "unbracketed")
        self.assertEqual(estimate_frame_yaw(0.1, before, after, direction=1).status, "sample_gap")
        self.assertEqual(
            estimate_frame_yaw(0.1, before, after, direction=1, max_gap_s=0.3).status,
            "angular_span",
        )
        long_query = AngleSample(0.0, 0.08, 0.0)
        self.assertEqual(
            estimate_frame_yaw(0.1, long_query, after, direction=1, max_gap_s=0.3,
                               max_span_deg=40.0).status,
            "query_duration",
        )
        ambiguous = AngleSample(0.2, 0.2, 190.0)
        self.assertEqual(
            estimate_frame_yaw(0.1, before, ambiguous, direction=1,
                               max_gap_s=0.3, max_span_deg=360.0).status,
            "ambiguous_wrap",
        )

    def test_roll_then_yaw_transform_preserves_original_fields(self):
        result = estimate_frame_yaw(
            0.06, AngleSample(0.0, 0.0, 0.0), AngleSample(0.12, 0.12, 90.0),
            direction=1, max_gap_s=0.13, max_span_deg=100.0,
        )
        original = {"x": 1.0, "y": 2.0, "z": 3.0, "snr": 12.0}
        rotated = register_points([original], result, mounting_roll_deg=90.0)[0]
        self.assertAlmostEqual(rotated["x"], 1.0 / 2 ** 0.5)
        self.assertAlmostEqual(rotated["y"], 5.0 / 2 ** 0.5)
        self.assertAlmostEqual(rotated["z"], -1.0)
        self.assertEqual(rotated["snr"], 12.0)
        self.assertEqual(original["x"], 1.0)

    def test_unregistered_frame_cannot_create_rotated_points(self):
        result = estimate_frame_yaw(
            0.5, AngleSample(0.0, 0.0, 0.0), AngleSample(1.0, 1.0, 90.0),
            direction=1,
        )
        self.assertIsNone(register_points([{"x": 1, "y": 2, "z": 0}], result))

    def test_rejects_nonfinite_quality_limit(self):
        with self.assertRaises(ValueError):
            estimate_frame_yaw(
                0.5, AngleSample(0.0, 0.0, 0.0), AngleSample(1.0, 1.0, 1.0),
                direction=1, max_gap_s=float("nan"),
            )


if __name__ == "__main__":
    unittest.main()
