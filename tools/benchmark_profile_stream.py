"""Validate the host-only profile protocol over 127.0.0.1, without radar hardware."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import socket
import struct
import sys
import threading
import time

from profile_stream import (
    ANGLE_SYNTHETIC, MAX_BATCH_SAMPLES, MAX_BINS, MAX_PACKET_BYTES,
    TIME_SYNTHETIC_SHARED_HOST, ProfileDecoder, ProfileSample, StreamFormatError, encode_batch,
)


NS_PER_SEC = 1_000_000_000
SCENARIOS = ("normal", "disconnect", "backpressure")
READ_BYTES = 8192
SEND_TIMEOUT_S = 0.2


def _payload(sequence: int, bins: int) -> bytes:
    block = hashlib.sha256(struct.pack("<Q", sequence)).digest()
    return (block * ((2 * bins + len(block) - 1) // len(block)))[:2 * bins]


def _sample(sequence: int, bins: int, epoch_ns: int, rate: int) -> ProfileSample:
    return ProfileSample(sequence, epoch_ns + sequence * NS_PER_SEC // rate,
                         sequence * 137 % 360_000, ANGLE_SYNTHETIC,
                         TIME_SYNTHETIC_SHARED_HOST, _payload(sequence, bins))


def _latency(samples: list[int]) -> dict:
    values = sorted(samples)
    ranks = {f"p{percent}": values[math.ceil(len(values) * percent / 100) - 1] / 1e6
             if values else None for percent in (50, 95, 99)}
    return dict(count=len(values), **ranks, max=values[-1] / 1e6 if values else None)


def _machine_metadata() -> dict:
    if sys.platform.startswith("win"):
        # The platform identity APIs can block on WMI in Windows Python 3.12.
        version = sys.getwindowsversion()
        platform_name = f"{sys.platform}-{version.major}.{version.minor}.{version.build}"
        processor = os.environ.get("PROCESSOR_IDENTIFIER") or os.environ.get("PROCESSOR_ARCHITECTURE", "")
    else:
        platform_name = platform.platform()
        processor = platform.processor()
    return {"platform": platform_name, "processor": processor,
            "logical_cpus": os.cpu_count(), "python": platform.python_version()}


def run_benchmark(*, rate: int, duration_s: float, bins: int = 512, batch_size: int = 8,
                  scenario: str = "normal") -> dict:
    """Run one bounded local TCP connection and verify samples at the sink."""
    if (type(rate) is not int or not 1 <= rate <= 2000 or not 0.01 <= duration_s <= 60
            or type(bins) is not int or not 1 <= bins <= MAX_BINS
            or type(batch_size) is not int or not 1 <= batch_size <= MAX_BATCH_SAMPLES
            or scenario not in SCENARIOS):
        raise ValueError("unsupported benchmark parameters")
    expected = round(rate * duration_s)
    if expected < 1 or (scenario == "disconnect" and expected <= batch_size):
        raise ValueError("duration too short for the requested scenario")

    decoder = ProfileDecoder()
    sender_done = threading.Event()
    deadline_errors = []
    latencies = []
    received = sequence_errors = payload_errors = metadata_errors = received_bytes = 0
    sender_bytes = sent_batches = sent_samples = send_timeouts = max_wire = 0
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(2)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sender:
            sender.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if scenario == "backpressure":
                sender.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, READ_BYTES)
            sender.settimeout(SEND_TIMEOUT_S)
            sender.connect(listener.getsockname())
            receiver, _ = listener.accept()
            with receiver:
                if scenario == "backpressure":
                    receiver.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, READ_BYTES)
                receiver.settimeout(2)
                buffers = {"send": sender.getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF),
                           "receive": receiver.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)}
                epoch = time.perf_counter_ns()

                def verify(batch):
                    nonlocal received, sequence_errors, payload_errors, metadata_errors
                    for sample in batch.samples:
                        ordinal = received
                        received += 1
                        sequence_errors += sample.sequence != ordinal
                        want = _sample(ordinal, bins, epoch, rate)
                        payload_errors += sample.bins_u16le != want.bins_u16le
                        metadata_errors += (
                            sample.acquisition_ns, sample.yaw_millideg, sample.angle_source, sample.time_source
                        ) != (want.acquisition_ns, want.yaw_millideg, want.angle_source, want.time_source)
                        if scenario == "normal":
                            latencies.append(time.perf_counter_ns() - want.acquisition_ns)

                def drain():
                    nonlocal received_bytes
                    try:
                        if scenario == "backpressure" and not sender_done.wait(4):
                            raise TimeoutError("sender did not finish bounded backpressure trial")
                        while data := receiver.recv(READ_BYTES):
                            received_bytes += len(data)
                            for batch in decoder.feed(data, received_host_ns=time.perf_counter_ns()):
                                verify(batch)
                    except StreamFormatError as exc:
                        for batch in exc.accepted_batches:
                            verify(batch)
                        deadline_errors.append(f"decoder: {exc}")
                    except (OSError, ValueError) as exc:
                        deadline_errors.append(f"receiver: {exc}")
                    finally:
                        decoder.finish()

                drain_thread = threading.Thread(target=drain, name="profile-loopback-sink", daemon=True)
                drain_thread.start()
                limit = expected if scenario != "backpressure" else max(4096, expected)
                try:
                    for first in range(0, limit, batch_size):
                        stop = min(first + batch_size, limit)
                        if scenario == "normal":
                            delay = epoch + stop * NS_PER_SEC // rate - time.perf_counter_ns()
                            if delay > 0:
                                time.sleep(delay / NS_PER_SEC)
                        elif scenario == "backpressure" and time.perf_counter_ns() - epoch > 3 * NS_PER_SEC:
                            break
                        packet = encode_batch([_sample(seq, bins, epoch, rate) for seq in range(first, stop)])
                        max_wire = max(max_wire, len(packet))
                        if scenario == "disconnect" and first:
                            fragment = packet[:len(packet) // 2]
                            sender.sendall(fragment)
                            sender_bytes += len(fragment)
                            break
                        sender.sendall(packet)
                        sender_bytes += len(packet)
                        sent_batches += 1
                        sent_samples += stop - first
                except TimeoutError:
                    send_timeouts += 1  # Never resend a potentially partial TCP write.
                except OSError as exc:
                    deadline_errors.append(f"sender: {exc}")
                finally:
                    send_elapsed = (time.perf_counter_ns() - epoch) / NS_PER_SEC
                    try:
                        sender.shutdown(socket.SHUT_WR)
                    except OSError as exc:
                        deadline_errors.append(f"shutdown: {exc}")
                    sender_done.set()
                    drain_thread.join(timeout=5)
                if drain_thread.is_alive():
                    raise RuntimeError("loopback receiver failed to terminate")
                elapsed = (time.perf_counter_ns() - epoch) / NS_PER_SEC

    stats = asdict(decoder.stats)
    intact = not (sequence_errors or payload_errors or metadata_errors or deadline_errors or stats["invalid_batches"])
    bounded = (max_wire <= MAX_PACKET_BYTES and stats["max_retained_bytes"] <= MAX_PACKET_BYTES)
    if scenario == "normal":
        expected_outcome = (received == sent_samples == expected and not send_timeouts
                            and sender_bytes == received_bytes and not stats["truncated_streams"]
                            and duration_s - 0.5 <= send_elapsed <= duration_s + 0.5)
    elif scenario == "disconnect":
        expected_outcome = received == sent_samples == batch_size and stats["truncated_streams"] == 1 and not send_timeouts
    else:
        expected_outcome = send_timeouts == 1 and sent_samples <= received <= sent_samples + batch_size
    return {
        "passed": intact and bounded and expected_outcome, "scenario": scenario,
        "transport": "TCP IPv4 loopback only", "nominal_profiles_per_second": rate,
        "requested_duration_s": duration_s, "elapsed_s": elapsed, "send_elapsed_s": send_elapsed,
        "profiles_expected": expected if scenario != "backpressure" else None,
        "profiles_received": received, "whole_profiles_sent": sent_samples, "whole_batches_sent": sent_batches,
        "whole_send_bytes_completed": sender_bytes, "received_bytes": received_bytes, "send_timeouts": send_timeouts,
        "effective_receive_profiles_per_second": received / elapsed,
        "sequence_errors": sequence_errors, "payload_errors": payload_errors, "metadata_errors": metadata_errors,
        "errors": deadline_errors, "bins_per_profile": bins, "batch_size": batch_size,
        "max_parser_retained_bytes": stats["max_retained_bytes"], "max_sender_batch_bytes": max_wire,
        "max_packet_bytes": MAX_PACKET_BYTES, "truncated_streams": stats["truncated_streams"],
        "truncated_bytes": stats["truncated_bytes"], "decoder_invalid_batches": stats["invalid_batches"],
        "socket_buffers_bytes": buffers, "send_timeout_s": SEND_TIMEOUT_S, "recv_chunk_bytes": READ_BYTES,
        "latency_ms": _latency(latencies),
        "latency_basis": ("simulated nominal sample creation to verified host receive, shared perf_counter_ns;"
                          " includes batching and pacing; not a board/host clock offset"),
        "workload": "one local sender and one local verifier, no UI, disk-writes, hardware or control service",
        "machine": _machine_metadata(),
        "board_transport_verified": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=int, required=True)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--bins", type=int, default=512)
    parser.add_argument("--batch-size", type=int, default=8)
    parser.add_argument("--scenario", choices=SCENARIOS, default="normal")
    parser.add_argument("--output", type=Path, help="Write report to a new JSON file")
    args = parser.parse_args()
    report = run_benchmark(rate=args.rate, duration_s=args.seconds, bins=args.bins,
                           batch_size=args.batch_size, scenario=args.scenario)
    rendered = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(rendered)
    else:
        print(rendered, end="")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
