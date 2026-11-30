import unittest

import qd4310_motor


class PollDeadlineTests(unittest.TestCase):
    def test_adaptive_period_floors_the_budget_and_clamps_to_limits(self):
        period = qd4310_motor.status_poll_period_ns
        self.assertEqual(period(30), 20_000_000)
        self.assertEqual(period(120), 9_722_222)
        self.assertEqual(period(130, max_span_deg=0.01), 2_000_000)
        self.assertEqual(period(120, max_span_deg=6, safety_factor=1), 8_333_333)

    def test_adaptive_period_rejects_invalid_limits_and_speed(self):
        period = qd4310_motor.status_poll_period_ns
        for rpm in (0, -30, 131, float("nan"), float("inf"), True):
            with self.subTest(rpm=rpm), self.assertRaises(ValueError):
                period(rpm)
        for options in ({"max_span_deg": 0}, {"max_span_deg": 180},
                        {"min_period_ms": 0.0000001}, {"min_period_ms": 21},
                        {"max_period_ms": float("inf")}, {"safety_factor": 1.01},
                        {"safety_factor": 0}, {"max_period_ms": -1}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                period(30, **options)

    def test_exact_boundary_does_not_skip_or_start_a_burst(self):
        decide = getattr(qd4310_motor, "next_status_poll", None)
        self.assertIsNotNone(decide, "pure status-poll decision is missing")
        self.assertEqual(decide(100, 103, 10), (110, 0))
        self.assertEqual(decide(100, 110, 10), (110, 0))
        self.assertEqual(decide(100, 111, 10), (120, 1))
        self.assertEqual(decide(100, 137, 10), (140, 3))
        with self.assertRaises(ValueError):
            decide(100, 99, 10)
        with self.assertRaises(ValueError):
            decide(100, 101, 0)


class EncoderPollSimulationTests(unittest.TestCase):
    def test_all_rpms_report_intervals_separately_from_the_two_frame_clocks(self):
        from tools.simulate_encoder_polling import run_matrix

        report = run_matrix()
        self.assertEqual(report, run_matrix())
        self.assertFalse(report["rf_time_calibrated"])
        rows = report["runs"]
        self.assertEqual({row["rpm"] for row in rows}, {30, 60, 90, 120})
        for row in rows:
            interval = row["encoder_midpoint_interval_ms"]
            self.assertLessEqual(interval["p50"], interval["p95"])
            self.assertLessEqual(interval["p95"], interval["max"])
            self.assertEqual(row["max_span_deg"], 10)
            self.assertEqual(row["queries_started"], row["queries_completed"] + row["query_censored_at_end"])
            self.assertEqual(row["queries_completed"], row["samples_returned"] + row["query_timeouts"])
            self.assertEqual(row["host_parse"]["time_basis"], "host_packet_parse_monotonic")
            self.assertEqual(row["counter_estimate"]["time_basis"], "frame_counter_x_cfg_period_estimate_only")
            for clock in ("host_parse", "counter_estimate"):
                stats = row[clock]
                self.assertEqual(sum(stats["frame_status_counts"].values()), row["radar_frames"])
                self.assertEqual(stats["rejected_frame_count"] + stats["registered_tlv2_lines"]
                                 + stats["unresolved_frame_count"], row["radar_frames"])

    def test_120_rpm_jitter_keeps_angle_rejections_without_clearing_the_map(self):
        from tools.simulate_encoder_polling import simulate_case

        adaptive = simulate_case(120, "deadline", "jitter")
        baseline = simulate_case(120, "fixed_wait", "steady")
        self.assertAlmostEqual(adaptive["ten_degree_budget_ms"], 13.8888889)
        self.assertEqual(baseline["encoder_midpoint_interval_ms"]["p50"], 23)
        self.assertGreater(adaptive["query_overruns"], 0)
        self.assertGreater(adaptive["skipped_poll_slots"], 0)
        self.assertLess(adaptive["encoder_midpoint_interval_ms"]["p50"], adaptive["ten_degree_budget_ms"])
        self.assertGreater(adaptive["encoder_midpoint_interval_ms"]["max"], adaptive["ten_degree_budget_ms"])
        for clock in ("host_parse", "counter_estimate"):
            self.assertGreater(adaptive[clock]["frame_status_counts"]["angular_span"], 0)
            self.assertGreater(adaptive[clock]["registered_tlv2_lines"], 0)
            self.assertEqual(adaptive[clock]["map_reset_count"], 0)

    def test_disconnect_trips_virtual_watchdog_without_inventing_encoder_samples(self):
        from tools.simulate_encoder_polling import simulate_case

        row = simulate_case(120, "deadline", "disconnect")
        self.assertGreater(row["query_timeouts"], 0)
        self.assertTrue(row["telemetry_watchdog_stopped"])
        self.assertEqual(row["queries_started"], row["samples_returned"] + row["query_timeouts"])
        self.assertGreater(row["host_parse"]["frame_status_counts"]["pending_overflow"], 0)
        self.assertGreater(row["host_parse"]["unresolved_frame_count"], 0)


if __name__ == "__main__":
    unittest.main()
