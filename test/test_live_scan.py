import base64
import json
import math
import inspect
import struct
import unittest

from live_scan import LiveScanAssembler


def sample(when, angle):
    return {
        "query_started_monotonic_s": when,
        "query_completed_monotonic_s": when,
        "angle_deg": angle,
        "speed_rpm": 30.0,
        "enabled": True,
    }


def frame(number, when, point=None):
    return {
        "frame_num": number,
        "host_monotonic_s": when,
        "points": [point or {"x": 0.0, "y": 1.0, "z": 0.0}],
    }


class LiveScanAssemblerTests(unittest.TestCase):
    def test_heading_wait_keeps_encoder_bracket_and_stationary_world_bearing(self):
        from scan_registration import HeadingSample

        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, heading_compensation_enabled=True)
        scan.add_heading_sample(HeadingSample(1.0, 10))
        scan.add_motor_sample(sample(1.0, 20))
        scan.add_frame(dict(frame(10, 1.01), range_profile=[10]))
        scan.add_motor_sample(sample(1.02, 24))
        self.assertEqual(scan.snapshot(now_monotonic_s=1.02)["pending_frames"], 1)
        self.assertEqual(scan.drain_events(), [])
        scan.add_motor_sample(sample(1.04, 28))
        scan.add_frame(dict(frame(11, 1.03), range_profile=[20]))
        scan.add_heading_sample({"host_monotonic_s": 1.04, "heading_deg": 2})

        events = scan.drain_events()
        spokes = scan.profile_delta(None, 0)["spokes"]
        snapshot = scan.snapshot(now_monotonic_s=1.04)
        for rows in (events, spokes):
            self.assertEqual([row["frame_num"] for row in rows], [10, 11])
            for row, turntable, heading in zip(rows, (22, 26), (8, 4)):
                self.assertAlmostEqual(row["yaw_deg"], 30)
                self.assertAlmostEqual(row["turntable_yaw_deg"], turntable)
                self.assertAlmostEqual(row["heading_deg"], heading)
                self.assertTrue(row["pose_compensated"])
                self.assertTrue(row["heading_compensation_enabled"])
        self.assertTrue(snapshot["pose_compensated"])
        self.assertAlmostEqual(snapshot["turntable_yaw_deg"], 26)
        self.assertAlmostEqual(snapshot["heading_deg"], 4)
        for point in snapshot["points"]:
            self.assertAlmostEqual(point["x"], -0.5)
            self.assertAlmostEqual(point["y"], math.sqrt(3) / 2)

        scan.add_frame(dict(frame(12, 1.05), range_profile=[30]))
        scan.add_motor_sample(sample(1.06, 32))
        self.assertEqual(scan.snapshot(now_monotonic_s=1.06)["pending_frames"], 1)
        scan.add_heading_sample(HeadingSample(1.04, 90))
        reset, = scan.drain_map_resets()
        rejected, = scan.drain_events()
        self.assertEqual(reset["reason"], "non_monotonic_heading")
        self.assertEqual(rejected["status"], "non_monotonic_heading")
        self.assertEqual(scan.profile_delta(None, 0)["spokes"], [])
        snapshot = scan.snapshot(now_monotonic_s=1.06)
        self.assertEqual(snapshot["points"], [])
        self.assertEqual(snapshot["pending_frames"], 0)
        self.assertEqual(snapshot["rejected_frames"]["non_monotonic_heading"], 1)
        self.assertFalse(snapshot["pose_compensated"])

    def test_live_heading_rejects_missing_stale_gap_and_jump(self):
        cases = (
            ((), "heading_unavailable"),
            (((0.5, 0),), "heading_stale"),
            (((1.0, 0),), "heading_stale"),  # Pending until the deadline.
            (((0.9, 0), (1.2, 1)), "heading_sample_gap"),
            (((1.0, 0), (1.02, 80)), "heading_step_exceeded"),
        )
        for headings, reason in cases:
            with self.subTest(headings=headings):
                scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                         mounting_roll_deg=0, heading_compensation_enabled=True)
                for stamp, angle in headings:
                    scan.add_heading_sample({"host_monotonic_s": stamp, "heading_deg": angle})
                scan.add_motor_sample(sample(1.0, 0))
                scan.add_frame(dict(frame(1, 1.01), range_profile=[10]))
                scan.add_motor_sample(sample(1.02, 4))
                snapshot = scan.snapshot(now_monotonic_s=1.25)
                event, = scan.drain_events()
                self.assertEqual(event["status"], reason)
                self.assertIsNone(event["yaw_deg"])
                self.assertFalse(event["pose_compensated"])
                self.assertEqual(snapshot["points"], [])
                self.assertEqual(snapshot["pending_frames"], 0)
                self.assertEqual(scan.profile_delta(None, 0)["spokes"], [])

    def test_late_heading_spoke_is_not_counted_in_the_next_measured_turn(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, heading_compensation_enabled=True)
        for n in range(60):
            scan.add_motor_sample(sample(1 + n * 0.02, n * 6 % 360))
        scan.add_heading_sample({"host_monotonic_s": 2.18, "heading_deg": 0})
        scan.add_frame(dict(frame(1, 2.19), range_profile=[10]))
        turn = scan.add_motor_sample(sample(2.20, 0))
        self.assertTrue(turn["max_gap_evidence"]["evidence_truncated"])
        scan.add_heading_sample({"host_monotonic_s": 2.23, "heading_deg": 0})
        scan.add_frame(dict(frame(2, 2.21), range_profile=[20]))
        for n in range(61, 121):
            turn = scan.add_motor_sample(sample(1 + n * 0.02, n * 6 % 360))
        self.assertEqual([row["status"] for row in scan.drain_events()], ["registered", "registered"])
        self.assertEqual(turn["valid_tlv2_spokes"], 1)
        self.assertEqual(turn["first_frame_num"], 2)

    def test_heading_samples_do_not_change_default_registration(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0)
        for stamp in (1.0, 1.02, 1.0):
            scan.add_heading_sample({"host_monotonic_s": stamp, "heading_deg": 56})
        scan.add_motor_sample(sample(1.0, 20))
        scan.add_frame(dict(frame(1, 1.01), range_profile=[10]))
        scan.add_motor_sample(sample(1.02, 24))
        event, = scan.drain_events()
        self.assertAlmostEqual(event["yaw_deg"], 22)
        for row in (event, scan.profile_delta(None, 0)["spokes"][0],
                    scan.snapshot(now_monotonic_s=1.02)):
            self.assertFalse(row["pose_compensated"])
            self.assertFalse(row["heading_compensation_enabled"])
            self.assertIsNone(row["heading_deg"])
        self.assertEqual(scan.drain_map_resets(), [])

    def test_rf_latency_uses_older_brackets_in_each_clock_mode(self):
        for mode, period in (("host_packet_parse_monotonic", None),
                             ("frame_counter_x_cfg_period_estimate_only", 20),
                             ("device_cpu_cycles_linear_regression", None)):
            with self.subTest(mode=mode):
                scan = LiveScanAssembler(
                    direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0,
                    clock_mode=mode, experimental_frame_period_ms=period,
                    rf_latency_s=0.06, rf_time_calibrated=True,
                )
                for n in range(6):
                    scan.add_motor_sample(sample(1 + n * 0.02, n * 3))
                scan.add_frame(dict(frame(100, 1.09), device_time_cpu_cycles=1000,
                                    range_profile=[12]))
                event, = scan.drain_events()
                self.assertEqual(event["status"], "registered")
                self.assertAlmostEqual(event["registration_monotonic_s"], 1.03)
                self.assertAlmostEqual(event["yaw_deg"], 4.5)
                self.assertEqual(event["before_sample_midpoint_s"], 1.02)
                delta = scan.profile_delta(None, 0)
                for payload in (event, delta, delta["spokes"][0],
                                scan.snapshot(now_monotonic_s=1.1)):
                    self.assertEqual(payload["time_basis"], mode)
                    self.assertEqual(payload["rf_latency_s"], 0.06)
                    self.assertIs(payload["rf_time_calibrated"], True)

    def test_explicit_clock_selection_and_latency_validation(self):
        options = dict(direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0)
        scan = LiveScanAssembler(**options, clock_mode="host_packet_parse_monotonic",
                                 experimental_frame_period_ms=10)
        self.assertEqual(scan.time_basis, "host_packet_parse_monotonic")
        for clock in ("bad", "frame_counter_x_cfg_period_estimate_only"):
            with self.subTest(clock=clock), self.assertRaises(ValueError):
                LiveScanAssembler(**options, clock_mode=clock)
        for latency in (-0.1, math.inf, math.nan):
            with self.subTest(latency=latency), self.assertRaises(ValueError):
                LiveScanAssembler(**options, rf_latency_s=latency)

    def test_latency_corrected_frame_can_use_a_bracket_across_turn_reporting_boundary(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, rf_latency_s=0.06)
        for n in range(62):
            scan.add_motor_sample(sample(1 + n * 0.02, n * 6 % 360))
        scan.add_frame(dict(frame(100, 2.23), range_profile=[12]))
        event, = scan.drain_events()
        self.assertEqual(event["status"], "registered")
        self.assertAlmostEqual(event["yaw_deg"], 351)

    def test_device_clock_rejects_duplicate_and_rebuilds_after_epoch_reset(self):
        scan = LiveScanAssembler(
            direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0,
            clock_mode="device_cpu_cycles_linear_regression",
        )
        scan.add_motor_sample(sample(1.00, 0))
        scan.add_motor_sample(sample(1.02, 4))
        for number, stamp, cycles in ((1, 1.01, 2**32 - 10), (2, 1.03, 10),
                                      (3, 1.04, 10), (4, 1.045, 2**32),
                                      (5, 1.05, 5)):
            scan.add_frame(dict(frame(number, stamp), device_time_cpu_cycles=cycles,
                                range_profile=[13]))
        self.assertEqual(scan.snapshot(now_monotonic_s=1.05)["coverage"]["observed_travel_deg"], 0)
        scan.add_motor_sample(sample(1.06, 8))
        events = {row["frame_num"]: row for row in scan.drain_events()}
        self.assertEqual({num: row["status"] for num, row in events.items()},
                         {1: "registered", 2: "device_clock_reset",
                          3: "duplicate_device_clock_counter", 4: "invalid_device_clock_counter",
                          5: "registered"})
        reset, = scan.drain_map_resets()
        self.assertEqual(reset["reason"], "device_clock_reset")
        self.assertEqual(reset["trigger_frame_num"], 5)
        self.assertAlmostEqual(events[5]["registration_monotonic_s"], 1.05)
        self.assertEqual([spoke["frame_num"] for spoke in scan.profile_delta(None, 0)["spokes"]],
                         [5])

    def test_short_bad_interval_preserves_map_and_ages_out_old_spokes(self):
        for period in (None, 10):
            with self.subTest(period=period):
                scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                         mounting_roll_deg=0, experimental_frame_period_ms=period)
                scan.add_motor_sample(sample(1.0, 0))
                for n in range(1, 211):
                    scan.add_frame(dict(frame(n, 1 + n * .01 - .005), range_profile=[100]))
                    if n <= 200 or n >= 207:
                        scan.add_motor_sample(sample(1 + n * .01, n * 1.8 % 360))
                    if n == 200:
                        generation = scan.profile_delta(None, 0)['generation']
                retained = scan.profile_delta(None, 0, max_spokes=512)
                self.assertEqual(retained['generation'], generation)
                self.assertGreater(len(retained['spokes']), 180)
                self.assertEqual(scan.snapshot(now_monotonic_s=3.10)['coverage']['phase'], 'rolling')
                self.assertEqual([event['frame_num'] for event in scan.drain_events()
                                  if event['status'] == 'angular_span'], list(range(201, 208)))
                for n in range(211, 412):
                    scan.add_frame(dict(frame(n, 1 + n * .01 - .005), range_profile=[100]))
                    scan.add_motor_sample(sample(1 + n * .01, n * 1.8 % 360))
                self.assertTrue(all(row['frame_num'] > 210 for row in
                                    scan.profile_delta(None, 0, max_spokes=512)['spokes']))

    def test_clock_reset_evidence_survives_successful_registration(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, experimental_frame_period_ms=10)
        scan.add_motor_sample(sample(1.00, 0))
        scan.add_frame(dict(frame(100, 1.01), range_profile=[100]))
        scan.add_motor_sample(sample(1.02, 3.6))
        generation = scan.profile_delta(None, 0)['generation']
        scan.add_frame(dict(frame(1, 1.025), range_profile=[100]))
        scan.add_motor_sample(sample(1.04, 7.2))
        status = scan.snapshot(now_monotonic_s=1.04)
        event = status.get('last_map_reset') or {}
        self.assertEqual(status.get('map_reset_count'), 1)
        self.assertEqual(event.get('reason'), 'frame_clock_reset')
        self.assertEqual(event['trigger_frame_num'], 1)
        self.assertEqual(event['host_monotonic_s'], 1.025)
        self.assertEqual(event['previous_generation'], generation)
        self.assertNotEqual(event['generation'], generation)
        self.assertEqual(scan.drain_map_resets(), [event])
        self.assertEqual(scan.drain_map_resets(), [])
        self.assertEqual(scan.snapshot(now_monotonic_s=1.04)['last_map_reset'], event)

    def test_experimental_clock_smooths_burst_without_rewriting_raw_frame_times(self):
        options = dict(direction=1, zero_deg=0, mounting_yaw_deg=0, mounting_roll_deg=0)
        self.assertIn('experimental_frame_period_ms', inspect.signature(LiveScanAssembler).parameters)
        scan = LiveScanAssembler(**options, experimental_frame_period_ms=10)
        scan.add_motor_sample(sample(1.00, 0))
        scan.add_motor_sample(sample(1.04, 7.2))
        scan.add_motor_sample(sample(1.06, 10.8))
        for num, stamp in [(100, 1.045), (101, 1.061), (103, 1.062)]:
            scan.add_frame(dict(frame(num, stamp), range_profile=[100]))
        scan.add_motor_sample(sample(1.08, 14.4))
        events = scan.drain_events()
        self.assertEqual([e['frame_num'] for e in events], [100, 101, 103])
        self.assertEqual([e['status'] for e in events], ['registered'] * 3)
        self.assertEqual([e['host_monotonic_s'] for e in events], [1.045, 1.061, 1.062])
        for event, expected in zip(events, (1.045, 1.055, 1.075)):
            self.assertAlmostEqual(event['registration_monotonic_s'], expected)
            self.assertFalse(event['rf_time_calibrated'])
        self.assertAlmostEqual(events[2]['yaw_deg'] - events[1]['yaw_deg'], 3.6)

    def test_experimental_clock_reset_clears_old_spokes_and_rejects_queued_frame(self):
        self.assertIn('experimental_frame_period_ms', inspect.signature(LiveScanAssembler).parameters)
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, experimental_frame_period_ms=10)
        scan.add_motor_sample(sample(1.00, 0))
        scan.add_motor_sample(sample(1.02, 3.6))
        scan.add_frame(dict(frame(100, 1.01), range_profile=[100]))
        scan.add_frame(dict(frame(102, 1.021), range_profile=[100]))
        generation = scan.profile_delta(None, None)['generation']
        scan.add_frame(dict(frame(1, 1.025), range_profile=[100]))
        scan.add_motor_sample(sample(1.04, 7.2))
        events = scan.drain_events()
        self.assertEqual([(e['frame_num'], e['status']) for e in events],
                         [(100, 'registered'), (102, 'frame_clock_reset'), (1, 'registered')])
        profiles = scan.profile_delta(None, None)
        self.assertNotEqual(profiles['generation'], generation)
        self.assertEqual([spoke['frame_num'] for spoke in profiles['spokes']], [1])

    def test_delayed_burst_uses_older_measured_bracket_not_latest_bracket(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, experimental_frame_period_ms=10)
        for n in range(4):
            scan.add_motor_sample(sample(1 + n * .02, n * 3.6))
            if n == 1:
                scan.add_frame(dict(frame(100, 1.01), range_profile=[100]))
        scan.add_frame(dict(frame(101, 1.061), range_profile=[100]))
        event = scan.drain_events()[-1]
        self.assertEqual(event['status'], 'registered')
        self.assertAlmostEqual(event['yaw_deg'], 3.6)
        self.assertEqual(event['after_sample_midpoint_s'], 1.04)

    def test_delayed_frame_is_not_assigned_to_an_already_closed_turn(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, experimental_frame_period_ms=20)
        for n in range(61):
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
            if 1 <= n < 60:
                scan.add_frame(dict(frame(n, 1 + n * .02 - .01), range_profile=[100]))
        scan.add_frame(dict(frame(60, 2.201), range_profile=[100]))
        self.assertEqual(scan.drain_events()[-1]['status'], 'frame_clock_previous_turn')

    def test_complete_turn_gap_identifies_boundary_and_missing_evidence_frames(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 61):
            if n != 10:
                source = frame(n, 1 + n * .02 - .01)
                if n != 11:
                    source['range_profile'] = [100, 200]
                scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        turn = scan.snapshot(now_monotonic_s=2.2)['latest_complete_turn']
        self.assertEqual((turn.get('max_gap_start_frame_num'),
                          turn.get('max_gap_end_frame_num')), (9, 12))
        self.assertEqual((turn.get('first_raw_frame_num'), turn.get('last_raw_frame_num')),
                         (1, 60))
        self.assertAlmostEqual(turn.get('max_gap_start_host_monotonic_s', 0), 1.17)
        self.assertAlmostEqual(turn.get('max_gap_end_host_monotonic_s', 0), 1.23)
        evidence = turn.get('max_gap_evidence', {})
        self.assertEqual(evidence.get('raw_missing_frame_numbers'), [10])
        self.assertEqual(evidence.get('tlv2_missing_frame_numbers'), [11])
        self.assertEqual(evidence.get('registration_rejected_frames'), [])
        self.assertEqual(evidence.get('classification'), 'undetermined')

    def test_complete_turn_gap_identifies_rejected_frame_without_calling_it_raw_loss(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_span_deg=12)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 61):
            source = frame(n, 1 + n * .02 - .01)
            source['range_profile'] = [100, 200]
            if n == 10:
                source['points'][0]['x'] = float('nan')
            scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        turn = scan.snapshot(now_monotonic_s=2.2)['latest_complete_turn']
        self.assertEqual((turn.get('max_gap_start_frame_num'),
                          turn.get('max_gap_end_frame_num')), (9, 11))
        evidence = turn.get('max_gap_evidence', {})
        self.assertEqual(evidence.get('raw_missing_frame_numbers'), [])
        self.assertEqual(evidence.get('registration_rejected_frames'),
                         [{'frame_num': 10, 'reason': 'invalid_point'}])
        self.assertEqual(evidence.get('classification'), 'registration_rejected')

    def test_gap_across_zero_has_frame_evidence_in_both_scan_directions(self):
        for direction in (1, -1):
            with self.subTest(direction=direction):
                scan = LiveScanAssembler(direction=direction, zero_deg=0,
                                         mounting_yaw_deg=0, mounting_roll_deg=0)
                scan.add_motor_sample(sample(1, -direction * 60 % 360))
                for n in range(1, 61):
                    if n != 10:
                        source = frame(n, 1 + n * .02 - .01)
                        source['range_profile'] = [100, 200]
                        scan.add_frame(source)
                    scan.add_motor_sample(sample(1 + n * .02, direction * (n * 6 - 60) % 360))
                turn = scan.snapshot(now_monotonic_s=2.2)['latest_complete_turn']
                evidence = turn['max_gap_evidence']
                self.assertEqual(evidence.get('raw_missing_frame_numbers'), [10])
                self.assertEqual(evidence.get('classification'), 'raw_frame_missing')

    def test_gap_across_turn_seam_is_not_treated_as_an_observed_frame_interval(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 61):
            if 1 < n < 60:
                source = frame(n, 1 + n * .02 - .01)
                source['range_profile'] = [100, 200]
                scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        turn = scan.snapshot(now_monotonic_s=2.2)['latest_complete_turn']
        self.assertEqual((turn['first_frame_num'], turn['last_frame_num']), (2, 59))
        self.assertEqual((turn['max_gap_start_frame_num'], turn['max_gap_end_frame_num']), (59, 2))
        self.assertIs(turn['max_gap_evidence'].get('interval_observed'), False)

    def test_latest_complete_turn_is_separate_from_rolling_window_and_cumulative_rejections(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 61):
            if n != 10:
                source = frame(n, 1 + n * .02 - .01)
                if n != 11:
                    source['range_profile'] = [100, 200]
                scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        result = scan.snapshot(now_monotonic_s=2.2)
        turn = result['latest_complete_turn']
        self.assertEqual(turn['valid_tlv2_spokes'], 58)
        self.assertAlmostEqual(turn['max_gap_deg'], 18)
        self.assertAlmostEqual(turn['max_gap_start_deg'], 51)
        self.assertAlmostEqual(turn['max_gap_end_deg'], 69)
        self.assertEqual(turn['raw_frame_missing'], 1)
        self.assertEqual(turn['tlv2_missing'], 1)
        self.assertEqual(turn['registration_rejected'], {})
        self.assertEqual(result['coverage']['window'], 'rolling_360_deg')
        self.assertNotEqual(result['coverage']['valid_spokes'], None)

    def test_latest_complete_turn_counts_registration_rejection_without_calling_it_raw_loss(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_span_deg=12)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 61):
            source = frame(n, 1 + n * .02 - .01)
            source['range_profile'] = [100, 200]
            if n == 10:
                source['points'][0]['x'] = float('nan')
            scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        turn = scan.snapshot(now_monotonic_s=2.2)['latest_complete_turn']
        self.assertEqual(turn['raw_frame_missing'], 0)
        self.assertEqual(turn['registration_rejected'], {'invalid_point': 1})
        self.assertEqual(turn['tlv2_missing'], 0)

    def test_coverage_counts_unique_angles_and_wrap_gap_not_painted_area(self):
        for direction in (1, -1):
            scan = LiveScanAssembler(direction=direction, zero_deg=0, mounting_yaw_deg=0,
                                     mounting_roll_deg=0)
            scan.add_motor_sample(sample(1, 0))
            for n in range(1, 61):
                if n not in (10, 11):
                    source = frame(n, 1 + n * .02 - .01)
                    source['range_profile'] = [100, 100, 100]
                    scan.add_frame(source)
                scan.add_motor_sample(sample(1 + n * .02, direction * n * 6 % 360))
            coverage = scan.snapshot(now_monotonic_s=2.2)['coverage']
            self.assertEqual(coverage['window'], 'rolling_360_deg')
            self.assertEqual(coverage['valid_spokes'], 58)
            self.assertEqual(coverage['unique_azimuths'], 58)
            self.assertAlmostEqual(coverage['max_gap_deg'], 18)
            self.assertFalse(coverage['capacity_limited'])
            self.assertEqual(coverage['phase'], 'rolling')

    def test_coverage_empty_stationary_and_stale_are_not_complete_scans(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        self.assertIsNone(scan.snapshot(now_monotonic_s=1)['coverage']['max_gap_deg'])
        scan.add_motor_sample(sample(1, 359))
        for n in (1, 2):
            source = frame(n, 1 + n * .02 - .01)
            source['range_profile'] = [100, 100]
            scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, 359))
        coverage = scan.snapshot(now_monotonic_s=1.04)['coverage']
        self.assertEqual(coverage['valid_spokes'], 2)
        self.assertEqual(coverage['unique_azimuths'], 1)
        self.assertEqual(coverage['max_gap_deg'], 360)
        self.assertEqual(coverage['phase'], 'collecting')
        stale = scan.snapshot(now_monotonic_s=3)['coverage']
        self.assertEqual(stale['valid_spokes'], 0)
        self.assertIsNone(stale['max_gap_deg'])
        self.assertEqual(stale['phase'], 'stale')

    def test_coverage_reports_capacity_eviction_until_it_leaves_window(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_profile_spokes=2)
        scan.add_motor_sample(sample(1, 0))
        for n in range(1, 4):
            source = frame(n, 1 + n * .02 - .01)
            source['range_profile'] = [100, 200]
            scan.add_frame(source)
            scan.add_motor_sample(sample(1 + n * .02, n * 6))
        self.assertTrue(scan.snapshot(now_monotonic_s=1.06)['coverage']['capacity_limited'])
        for n in range(4, 64):
            scan.add_motor_sample(sample(1 + n * .02, n * 6 % 360))
        coverage = scan.snapshot(now_monotonic_s=2.26)['coverage']
        self.assertFalse(coverage['capacity_limited'])
        self.assertEqual(coverage['valid_spokes'], 0)
        scan.reset()
        self.assertEqual(scan.snapshot(now_monotonic_s=3)['coverage']['phase'], 'stale')

    def test_default_scan_capacity_retains_1024_frames_and_reports_eviction(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        for number in range(1, 1026):
            source = frame(number, 1.0 + number * 0.005 - 0.0025)
            source["range_profile"] = [100, 200, 300]
            scan.add_frame(source)
            now = 1.0 + number * 0.005
            scan.add_motor_sample(sample(now, number * 0.25))
            if number in (400, 600, 1024, 1025):
                with self.subTest(frames=number):
                    evicted = number > 1024
                    retained = min(number, 1024)
                    snapshot = scan.snapshot(now_monotonic_s=now)
                    self.assertEqual(snapshot["map_frames"], retained)
                    self.assertEqual(snapshot["map_truncated"], evicted)
                    self.assertEqual(snapshot["coverage"]["valid_spokes"], retained)
                    self.assertEqual(snapshot["coverage"]["capacity_limited"], evicted)
                    batch = scan.profile_delta(None, 0, max_spokes=1025)
                    self.assertEqual([spoke["frame_num"] for spoke in batch["spokes"]],
                                     list(range(number - retained + 1, number + 1)))

    def test_registered_tlv2_profiles_are_delivered_once_with_measured_yaw(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        source = frame(1, 1.02)
        source["range_profile"] = [100, 200, 900]
        source["range_profile_bin_size_m"] = 0.05
        scan.add_frame(source)
        source["range_profile"][2] = 0
        self.assertEqual(scan.profile_delta(None, 0)["spokes"], [])
        scan.add_motor_sample(sample(1.04, 6))
        batch = scan.profile_delta(None, 0)
        self.assertEqual(len(batch["spokes"]), 1)
        self.assertAlmostEqual(batch["spokes"][0]["yaw_deg"], 3)
        self.assertEqual(batch["spokes"][0]["range_profile"], [100, 200, 900])
        self.assertEqual(batch["spokes"][0]["range_profile_bin_size_m"], 0.05)
        self.assertFalse(batch["spokes"][0]["rf_time_calibrated"])
        self.assertEqual(scan.profile_delta(batch["generation"], batch["latest_seq"])["spokes"], [])

    def test_profile_delta_batches_without_skipping_and_clears_on_discontinuity(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        for number in range(1, 4):
            before = 1.0 + (number - 1) * 0.02
            source = frame(number, before + 0.01)
            source["range_profile"] = [number] * 4
            scan.add_frame(source)
            scan.add_motor_sample(sample(1.0 + number * 0.02, number * 2))
        first = scan.profile_delta(None, 0, max_spokes=2)
        self.assertEqual([spoke["frame_num"] for spoke in first["spokes"]], [1, 2])
        self.assertTrue(first["has_more"])
        second = scan.profile_delta(first["generation"], first["latest_seq"], max_spokes=2)
        self.assertEqual([spoke["frame_num"] for spoke in second["spokes"]], [3])
        self.assertFalse(second["has_more"])
        scan.add_motor_sample(sample(1.36, 60))
        cleared = scan.profile_delta(first["generation"], second["latest_seq"])
        self.assertNotEqual(cleared["generation"], first["generation"])
        self.assertEqual(cleared["spokes"], [])

    def test_profile_u16le_encoder_checks_type_and_range(self):
        from live_scan import encode_profile_u16le

        self.assertEqual(base64.b64decode(encode_profile_u16le((0, 256, 65535))),
                         b"\x00\x00\x00\x01\xff\xff")
        for invalid in (True, 1.0, "1", None):
            with self.subTest(invalid=invalid), self.assertRaises(TypeError):
                encode_profile_u16le([invalid])
        for invalid in (-1, 65536):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                encode_profile_u16le([invalid])

    def test_compact_profile_delta_is_lossless_and_preserves_legacy_spokes(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        profile = [0, 65535] + list(range(50000, 50510))
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(dict(frame(42, 1.02), range_profile=profile, range_profile_bin_size_m=0.05))
        scan.add_motor_sample(sample(1.04, 6))

        legacy = scan.profile_delta(None, 0)
        compact = scan.profile_delta(None, 0, compact=True)
        self.assertNotIn("encoding", legacy)
        self.assertEqual(compact["encoding"], "u16le_b64_v1")
        self.assertLess(len(json.dumps(compact)), len(json.dumps(legacy)) * 0.5)
        compact_spoke, = compact["spokes"]
        self.assertNotIn("range_profile", compact_spoke)
        encoded = compact_spoke["profile_u16le"]
        decoded = list(struct.unpack("<512H", base64.b64decode(encoded, validate=True)))
        self.assertEqual(decoded, profile)
        restored = dict(compact)
        restored.pop("encoding")
        restored["spokes"] = [{k: v for k, v in compact_spoke.items() if k != "profile_u16le"}
                              | {"range_profile": decoded}]
        self.assertEqual(restored, legacy)
        compact_spoke["yaw_deg"] = -123
        self.assertEqual(scan.profile_delta(None, 0, compact=False), legacy)
        empty = scan.profile_delta(compact["generation"], compact["latest_seq"], compact=True)
        self.assertEqual((empty["spokes"], empty["encoding"]), ([], "u16le_b64_v1"))

    def test_unregistered_or_invalid_tlv2_never_becomes_a_spoke(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        source = frame(1, 1.01)
        source["range_profile"] = [1, 2, 3]
        scan.add_frame(source)
        scan.add_motor_sample(sample(1.02, 2))
        self.assertEqual(scan.profile_delta(None, 0)["spokes"][0]["range_profile_bin_size_m"], None)
        invalid = frame(2, 1.03)
        invalid["range_profile"] = [1, -1, 3]
        scan.add_frame(invalid)
        scan.add_motor_sample(sample(1.04, 4))
        self.assertEqual(len(scan.profile_delta(None, 0)["spokes"]), 1)

    def test_tlv2_spoke_expires_after_one_measured_turn_without_new_radar_frame(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        source = frame(1, 1.01)
        source["range_profile"] = [10, 20, 30]
        scan.add_frame(source)
        scan.add_motor_sample(sample(1.02, 6))
        self.assertEqual(len(scan.profile_delta(None, 0)["spokes"]), 1)
        for number in range(2, 62):
            scan.add_motor_sample(sample(1.0 + number * 0.02, (number * 6) % 360))
        self.assertEqual(scan.profile_delta(None, 0)["spokes"], [])

    def test_waits_for_later_encoder_sample_before_plotting_frame(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=90)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(1, 1.02))
        self.assertEqual(scan.snapshot(now_monotonic_s=1.02)["points"], [])
        self.assertEqual(scan.snapshot(now_monotonic_s=1.02)["pending_frames"], 1)

        scan.add_motor_sample(sample(1.04, 6))
        result = scan.snapshot(now_monotonic_s=1.05)
        self.assertEqual(result["state"], "provisional")
        self.assertEqual(result["registered_frames"], 1)
        self.assertEqual(result["pending_frames"], 0)
        self.assertAlmostEqual(result["last_yaw_deg"], 3.0)
        self.assertAlmostEqual(result["points"][0]["x"], -math.sin(math.radians(3)))
        self.assertAlmostEqual(result["points"][0]["y"], math.cos(math.radians(3)))
        self.assertFalse(result["rf_time_calibrated"])
        self.assertFalse(result["pose_compensated"])

    def test_rejects_large_sample_gap_without_filling_sector(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=90)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(1, 1.1))
        scan.add_motor_sample(sample(1.2, 36))
        result = scan.snapshot(now_monotonic_s=1.2)
        self.assertEqual(result["points"], [])
        self.assertEqual(result["last_frame_status"], "sample_gap")
        self.assertEqual(result["rejected_frames"]["sample_gap"], 1)
        events = scan.drain_events()
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]["frame_num"], 1)
        self.assertEqual(events[0]["status"], "sample_gap")
        self.assertEqual(events[0]["before_sample_midpoint_s"], 1.0)
        self.assertEqual(events[0]["after_sample_midpoint_s"], 1.2)
        self.assertFalse(events[0]["rf_time_calibrated"])

    def test_angle_wrap_uses_measured_direction(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 358))
        scan.add_frame(frame(1, 1.01))
        scan.add_motor_sample(sample(1.02, 2))
        self.assertAlmostEqual(scan.snapshot(now_monotonic_s=1.02)["last_yaw_deg"], 0)
        event = scan.drain_events()[0]
        self.assertEqual(event["status"], "registered")
        self.assertAlmostEqual(event["yaw_deg"], 0)
        self.assertAlmostEqual(event["angular_span_deg"], 4)
        self.assertEqual(event["point_count"], 1)
        self.assertEqual(event["registration_direction"], 1)
        self.assertEqual(event["registration_zero_deg"], 0)
        self.assertEqual(event["max_gap_s"], 0.1)

    def test_keeps_at_most_one_measured_revolution_and_clears_when_stale(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        for number in range(1, 63):
            before = 1.0 + (number - 1) * 0.05
            scan.add_frame(frame(number, before + 0.025))
            scan.add_motor_sample(sample(1.0 + number * 0.05, (number * 6) % 360))
        current = scan.snapshot(now_monotonic_s=4.11)
        self.assertLessEqual(len(current["points"]), 60)
        self.assertGreater(len(current["points"]), 0)
        stale = scan.snapshot(now_monotonic_s=6.0)
        self.assertEqual(stale["state"], "stale")
        self.assertEqual(stale["points"], [])

    def test_pending_frames_are_bounded_and_reset_removes_old_map(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_pending_frames=2)
        for number in range(3):
            scan.add_frame(frame(number, 1.01 + number * 0.01))
        self.assertEqual(scan.snapshot(now_monotonic_s=1.04)["pending_frames"], 2)
        self.assertEqual(scan.snapshot(now_monotonic_s=1.04)["rejected_frames"]["pending_overflow"], 1)
        overflow = scan.drain_events()[0]
        self.assertEqual(overflow["frame_num"], 0)
        self.assertEqual(overflow["status"], "pending_overflow")
        scan.reset()
        self.assertEqual(scan.snapshot(now_monotonic_s=1.04)["pending_frames"], 0)
        self.assertEqual(scan.snapshot(now_monotonic_s=1.04)["points"], [])
        self.assertEqual(scan.drain_events(), [])

    def test_discontinuous_encoder_interval_discards_previous_sweep(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(1, 1.02))
        scan.add_motor_sample(sample(1.04, 6))
        self.assertEqual(len(scan.snapshot(now_monotonic_s=1.05)["points"]), 1)
        scan.add_frame(frame(2, 1.14))
        scan.add_motor_sample(sample(1.34, 60))
        result = scan.snapshot(now_monotonic_s=1.35)
        self.assertEqual(result["points"], [])
        self.assertEqual(result["last_frame_status"], "sample_gap")
        self.assertEqual(result["discontinuity_reason"], "sample_gap")
        self.assertEqual(result["rejected_frames"]["sample_gap"], 1)

    def test_stationary_encoder_cannot_grow_map_without_bound(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_map_frames=3, max_map_points=3)
        scan.add_motor_sample(sample(1.0, 0))
        for number in range(1, 8):
            before = 1.0 + (number - 1) * 0.02
            scan.add_frame(frame(number, before + 0.01))
            scan.add_motor_sample(sample(1.0 + number * 0.02, 0))
        result = scan.snapshot(now_monotonic_s=1.15)
        self.assertEqual(len(result["points"]), 3)
        self.assertEqual(result["map_frames"], 3)
        self.assertTrue(result["map_truncated"])

    def test_rejects_oversized_frame_instead_of_silently_truncating_points(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_frame_points=2)
        scan.add_motor_sample(sample(1.0, 0))
        oversized = frame(1, 1.01)
        oversized["points"] = oversized["points"] * 3
        scan.add_frame(oversized)
        scan.add_motor_sample(sample(1.02, 2))
        result = scan.snapshot(now_monotonic_s=1.03)
        self.assertEqual(result["points"], [])
        self.assertEqual(result["rejected_frames"]["point_limit"], 1)
        self.assertEqual(scan.drain_events()[0]["status"], "point_limit")

    def test_invalid_point_is_rejected_without_poisoning_live_map(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        bad = frame(1, 1.01, {"x": math.nan, "y": 1.0, "z": 0.0})
        scan.add_frame(bad)
        self.assertEqual(scan.snapshot(now_monotonic_s=1.01)["rejected_frames"]["invalid_point"], 1)
        event = scan.drain_events()[0]
        self.assertEqual(event["status"], "invalid_point")
        self.assertEqual(event["point_count"], 1)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(2, 1.01))
        scan.add_motor_sample(sample(1.02, 2))
        self.assertEqual(len(scan.snapshot(now_monotonic_s=1.03)["points"]), 1)

    def test_event_backlog_is_bounded_and_loss_is_visible(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, max_frame_points=1,
                                 max_event_backlog=2)
        for number in range(3):
            oversized = frame(number, 1.0 + number * 0.01)
            oversized["points"] *= 2
            scan.add_frame(oversized)
        self.assertEqual(scan.snapshot(now_monotonic_s=1.03)["dropped_event_backlog"], 1)
        self.assertEqual([event["frame_num"] for event in scan.drain_events()], [1, 2])

    def test_stale_snapshot_discards_old_map_before_samples_resume(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0, stale_after_s=0.05)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(1, 1.02))
        scan.add_motor_sample(sample(1.04, 2))
        self.assertEqual(len(scan.snapshot(now_monotonic_s=1.05)["points"]), 1)

        stale = scan.snapshot(now_monotonic_s=1.10)
        self.assertEqual(stale["state"], "stale")
        self.assertEqual(stale["map_frames"], 0)
        self.assertEqual(stale["discontinuity_reason"], "telemetry_stale")

        scan.add_frame(frame(2, 1.06))
        scan.add_motor_sample(sample(1.08, 4))
        resumed = scan.snapshot(now_monotonic_s=1.09)
        self.assertEqual(len(resumed["points"]), 1)
        self.assertEqual(resumed["map_frames"], 1)

    def test_queued_frame_owns_validated_point_snapshot(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        source = frame(1, 1.01)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(source)

        source["points"][0]["x"] = math.nan
        source["points"].append({"x": math.nan, "y": 0.0, "z": 0.0})
        scan.add_motor_sample(sample(1.02, 2))

        points = scan.snapshot(now_monotonic_s=1.03)["points"]
        self.assertEqual(len(points), 1)
        self.assertTrue(math.isfinite(points[0]["x"]))

    def test_old_points_expire_after_one_measured_turn_even_without_new_radar_frames(self):
        scan = LiveScanAssembler(direction=1, zero_deg=0, mounting_yaw_deg=0,
                                 mounting_roll_deg=0)
        scan.add_motor_sample(sample(1.0, 0))
        scan.add_frame(frame(1, 1.01))
        scan.add_motor_sample(sample(1.02, 6))
        self.assertEqual(len(scan.snapshot(now_monotonic_s=1.02)["points"]), 1)
        for number in range(2, 62):
            scan.add_motor_sample(sample(1.0 + number * 0.02, (number * 6) % 360))
        result = scan.snapshot(now_monotonic_s=2.23)
        self.assertEqual(result["points"], [])
        self.assertEqual(result["map_frames"], 0)


if __name__ == "__main__":
    unittest.main()
