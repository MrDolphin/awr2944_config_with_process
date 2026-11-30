"""Run deterministic QD4310 status-poll simulations, without serial I/O."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from statistics import median

from qd4310_motor import next_status_poll, status_poll_period_ns
from tools.replay_scan_timebases import compare_live_turns


NS_PER_MS = 1_000_000
NS_PER_S = 1_000 * NS_PER_MS
DURATION_NS = 3 * NS_PER_S
FIXED_WAIT_NS = 20 * NS_PER_MS
QUERY_TIMEOUT_NS = 200 * NS_PER_MS
WATCHDOG_NS = NS_PER_S
NOMINAL_RADAR_PERIOD_MS = 10
MAX_SPAN_DEG = 10
RPM_LEVELS = (30, 60, 90, 120)
POLICIES = ("fixed_wait", "deadline")
SCENARIOS = ("steady", "jitter", "disconnect")


def _virtual_query(start_ns: int, scenario: str) -> tuple[int, bool]:
    """Return the assumed latency and whether that query yields telemetry."""
    if scenario == "disconnect" and start_ns >= 1_250 * NS_PER_MS:
        return QUERY_TIMEOUT_NS, False
    if scenario == "jitter" and 300 * NS_PER_MS <= start_ns % (700 * NS_PER_MS) < 360 * NS_PER_MS:
        return 32 * NS_PER_MS, True
    return 3 * NS_PER_MS, True


def _virtual_radar_frames() -> list[dict]:
    """Keep the same hypothetical radar stream across all encoder scenarios."""
    step = NOMINAL_RADAR_PERIOD_MS * NS_PER_MS
    last_parse = -1
    frames = []
    for frame_num, nominal_ns in enumerate(range(0, DURATION_NS, step)):
        delay_ms = (2, 3, 16, 9, 3)[frame_num % 5]
        last_parse = max(last_parse + 1, nominal_ns + delay_ms * NS_PER_MS)
        if last_parse >= DURATION_NS:
            break
        frames.append(dict(frame_num=frame_num, host_monotonic_s=last_parse / NS_PER_S,
                           tlv_types=[2], range_profile_valid=True))
    return frames


def _interval_summary(intervals_ms: list[float]) -> dict:
    ordered = sorted(intervals_ms)
    return dict(count=len(ordered),
                p50=median(ordered) if ordered else None,
                p95=ordered[math.ceil(0.95 * len(ordered)) - 1] if ordered else None,
                max=ordered[-1] if ordered else None)


def simulate_case(rpm: int, policy: str, scenario: str) -> dict:
    """Replay one fixed-duration virtual scenario through the real assembler."""
    if rpm not in RPM_LEVELS or policy not in POLICIES or scenario not in SCENARIOS:
        raise ValueError("unknown simulation speed, policy, or scenario")
    angular_budget_ns = MAX_SPAN_DEG * NS_PER_S / (rpm * 6)
    period = (FIXED_WAIT_NS if policy == "fixed_wait"
              else status_poll_period_ns(rpm, max_span_deg=MAX_SPAN_DEG))
    start = last_telemetry_ns = 0
    queries = timeouts = overruns = skipped_slots = censored = 0
    watchdog_at = None
    samples, midpoints_twice = [], []
    while start < DURATION_NS:
        latency, success = _virtual_query(start, scenario)
        completed = start + latency
        if completed > DURATION_NS:
            censored = 1
            break  # Censored at observation end, not counted as a timeout.
        queries += 1
        overruns += latency > period
        if success:
            last_telemetry_ns = completed
            twice_midpoint = start + completed
            midpoints_twice.append(twice_midpoint)
            samples.append(dict(query_started_monotonic_s=start / NS_PER_S,
                                query_completed_monotonic_s=completed / NS_PER_S,
                                angle_deg=(twice_midpoint * rpm * 3 / NS_PER_S) % 360,
                                enabled=True))
        else:
            timeouts += 1
            if completed - last_telemetry_ns > WATCHDOG_NS:
                watchdog_at = completed
                break
        if policy == "deadline":
            available_slots = (DURATION_NS - 1 - start) // period
            start, skipped = next_status_poll(start, completed, period)
            skipped_slots += min(skipped, available_slots)
        else:
            start = completed + period

    frames = _virtual_radar_frames()
    intervals_ms = [(b - a) / (2 * NS_PER_MS) for a, b in zip(midpoints_twice, midpoints_twice[1:])]
    timing = compare_live_turns(frames, samples, period_ms=NOMINAL_RADAR_PERIOD_MS, direction=1)
    output = dict(
        rpm=rpm, policy=policy, usb_scenario=scenario, comparison_period_ms=period / NS_PER_MS,
        max_span_deg=MAX_SPAN_DEG, ten_degree_budget_ms=angular_budget_ns / NS_PER_MS,
        queries_started=queries + censored, queries_completed=queries,
        query_censored_at_end=censored, samples_returned=len(samples), query_timeouts=timeouts,
        query_overruns=overruns, skipped_poll_slots=skipped_slots if policy == "deadline" else None,
        telemetry_watchdog_stopped=watchdog_at is not None,
        watchdog_at_ms=watchdog_at / NS_PER_MS if watchdog_at is not None else None,
        encoder_midpoint_interval_ms=_interval_summary(intervals_ms),
        midpoint_intervals_over_angle_budget=sum(interval > angular_budget_ns / NS_PER_MS
                                                 for interval in intervals_ms),
        radar_frames=len(frames),
    )
    for clock in ("host_parse", "counter_estimate"):
        stats = timing[clock]
        statuses = stats["frame_status_counts"]
        unresolved = statuses.get("unresolved_at_capture_end", 0)
        output[clock] = dict(
            time_basis=stats["time_basis"], frame_status_counts=statuses,
            registered_tlv2_lines=stats["registered_tlv2_lines"],
            rejected_frame_count=len(frames) - stats["registered_tlv2_lines"] - unresolved,
            unresolved_frame_count=unresolved,
            map_reset_count=stats["map_reset_count"], map_reset_reasons=stats["map_reset_reasons"],
        )
    return output


def run_matrix() -> dict:
    return dict(
        evidence="deterministic synthetic input; not physical USB or RF measurements",
        duration_ms=DURATION_NS / NS_PER_MS, nominal_radar_period_ms=NOMINAL_RADAR_PERIOD_MS,
        rf_time_calibrated=False, online_poll_default_changed=False,
        runs=[simulate_case(rpm, policy, scenario) for rpm in RPM_LEVELS
              for scenario in SCENARIOS for policy in POLICIES],
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Write the result to a new JSON file")
    args = parser.parse_args()
    rendered = json.dumps(run_matrix(), indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(rendered)
    else:
        print(rendered, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
