"""Bounded, host-only range-profile framing. Not a TI or Navtech wire format."""

from dataclasses import dataclass
import struct
from typing import Any
import zlib


MAGIC = b"RPF1"
VERSION = 1
HEADER = struct.Struct("<4sBBHII")  # magic, version, reserved, count, body bytes, body CRC32
RECORD = struct.Struct("<QQiBBH")   # sequence, acquisition ns, yaw millideg, angle/time source, bins
MAX_BINS = 2048
MAX_BATCH_SAMPLES = 16
MAX_PACKET_BYTES = HEADER.size + MAX_BATCH_SAMPLES * (RECORD.size + 2 * MAX_BINS)
MAX_FEED_BYTES = 4 * MAX_PACKET_BYTES

SOURCE_UNKNOWN = 0
ANGLE_ENCODER = 1
ANGLE_SYNTHETIC = 2
TIME_DEVICE_MONOTONIC = 1
TIME_SYNTHETIC_SHARED_HOST = 2


@dataclass(frozen=True)
class ProfileSample:
    sequence: int
    acquisition_ns: int
    yaw_millideg: int | None
    angle_source: int
    time_source: int
    bins_u16le: bytes

    @property
    def bin_count(self) -> int:
        return len(self.bins_u16le) // 2


def sample_to_radar_frame(
    sample: ProfileSample, *, received_host_ns: int, host_time_s: float,
    host_monotonic_s: float, bin_size_m: float | None = None,
) -> dict[str, Any]:
    """Adapt a decoded profile while retaining its original clock and angle metadata."""
    return {
        "frame_num": int(sample.sequence) & 0xFFFFFFFF,
        "device_time_cpu_cycles": (int(sample.acquisition_ns) & 0xFFFFFFFF
                                   if sample.time_source == TIME_DEVICE_MONOTONIC else None),
        "rpf1_sequence": sample.sequence,
        "rpf1_acquisition_ns": sample.acquisition_ns,
        "rpf1_angle_source": sample.angle_source,
        "rpf1_time_source": sample.time_source,
        "rpf1_yaw_deg": None if sample.yaw_millideg is None else sample.yaw_millideg / 1000.0,
        "rpf1_received_host_ns": received_host_ns,
        "data_source": "tcp_rpf1",
        "range_profile": list(struct.unpack(f"<{sample.bin_count}H", sample.bins_u16le)),
        "points": [],
        "detected_object_count": 0,
        "tlv_types": [2],
        "side_info_count": 0,
        "has_side_info": False,
        "host_time_s": host_time_s,
        "host_monotonic_s": host_monotonic_s,
        "range_profile_bin_size_m": bin_size_m,
    }


@dataclass(frozen=True)
class DecodedBatch:
    samples: tuple[ProfileSample, ...]
    received_host_ns: int


@dataclass
class StreamStats:
    batches: int = 0
    samples: int = 0
    invalid_batches: int = 0
    truncated_streams: int = 0
    truncated_bytes: int = 0
    max_retained_bytes: int = 0


class StreamFormatError(ValueError):
    def __init__(self, message: str, accepted_batches=()):
        super().__init__(message)
        self.accepted_batches = tuple(accepted_batches)


def _valid_sources(stamp: int, yaw: int, angle_source: int, time_source: int) -> bool:
    angle_ok = ((angle_source == SOURCE_UNKNOWN and yaw == -1)
                or (angle_source in (ANGLE_ENCODER, ANGLE_SYNTHETIC) and 0 <= yaw < 360_000))
    time_ok = (time_source in (TIME_DEVICE_MONOTONIC, TIME_SYNTHETIC_SHARED_HOST)
               or time_source == SOURCE_UNKNOWN and stamp == 0)
    return angle_ok and time_ok


def encode_batch(samples: list[ProfileSample] | tuple[ProfileSample, ...]) -> bytes:
    if not 1 <= len(samples) <= MAX_BATCH_SAMPLES:
        raise ValueError("invalid samples per batch")
    body = bytearray()
    for sample in samples:
        yaw = -1 if sample.yaw_millideg is None else sample.yaw_millideg
        bins = sample.bins_u16le
        if (not isinstance(bins, bytes) or not 2 <= len(bins) <= 2 * MAX_BINS or len(bins) % 2
                or not _valid_sources(sample.acquisition_ns, yaw, sample.angle_source, sample.time_source)
                or sample.yaw_millideg == -1):
            raise ValueError("invalid profile samples or source metadata")
        try:
            body.extend(RECORD.pack(sample.sequence, sample.acquisition_ns, yaw,
                                    sample.angle_source, sample.time_source, sample.bin_count))
        except struct.error as exc:
            raise ValueError("invalid profile record fields") from exc
        body.extend(bins)
    return HEADER.pack(MAGIC, VERSION, 0, len(samples), len(body), zlib.crc32(body)) + body


class ProfileDecoder:
    """One connection's parser. Fatal input closes it; reconnect with a new instance."""

    def __init__(self) -> None:
        self.stats = StreamStats()
        self._pending = bytearray()
        self._header = None
        self._closed = False

    @property
    def buffered_bytes(self) -> int:
        return len(self._pending)

    def _fail(self, message: str, accepted=()):
        self.stats.invalid_batches += 1
        self._pending.clear()
        self._header = None
        self._closed = True
        raise StreamFormatError(message, accepted)

    def feed(self, data: bytes, *, received_host_ns: int) -> list[DecodedBatch]:
        if self._closed:
            raise StreamFormatError("decoder is closed")
        if type(received_host_ns) is not int or received_host_ns < 0:
            raise ValueError("receive time must be non-negative host monotonic nanoseconds")
        if len(data) > MAX_FEED_BYTES:
            self._fail("feed exceeds bounded read size")
        chunk = memoryview(data)
        index = 0
        accepted = []
        while index < len(chunk):
            needed = HEADER.size if self._header is None else HEADER.size + self._header[1]
            take = min(needed - len(self._pending), len(chunk) - index)
            self._pending.extend(chunk[index:index + take])
            index += take
            self.stats.max_retained_bytes = max(self.stats.max_retained_bytes, len(self._pending))
            if len(self._pending) < needed:
                break
            if self._header is None:
                magic, version, reserved, count, length, crc = HEADER.unpack(self._pending)
                if (magic != MAGIC or version != VERSION or reserved or not 1 <= count <= MAX_BATCH_SAMPLES
                        or not count * (RECORD.size + 2) <= length <= count * (RECORD.size + 2 * MAX_BINS)):
                    self._fail("invalid batch header or declared length", accepted)
                self._header = count, length, crc
                continue
            count, _, crc = self._header
            body = self._pending[HEADER.size:]
            if zlib.crc32(body) != crc:
                self._fail("batch CRC mismatch", accepted)
            offset, samples = 0, []
            for _ in range(count):
                if len(body) - offset < RECORD.size:
                    self._fail("truncated sample descriptor", accepted)
                seq, stamp, yaw, angle_source, time_source, bin_count = RECORD.unpack_from(body, offset)
                offset += RECORD.size
                end = offset + 2 * bin_count
                if (not 1 <= bin_count <= MAX_BINS or end > len(body)
                        or not _valid_sources(stamp, yaw, angle_source, time_source)):
                    self._fail("invalid sample length or source", accepted)
                samples.append(ProfileSample(seq, stamp, None if yaw < 0 else yaw, angle_source,
                                             time_source, bytes(body[offset:end])))
                offset = end
            if offset != len(body):
                self._fail("unexpected bytes after declared samples", accepted)
            self.stats.batches += 1
            self.stats.samples += count
            accepted.append(DecodedBatch(tuple(samples), received_host_ns))
            self._header = None
            self._pending.clear()
        return accepted

    def finish(self) -> None:
        if self._pending:
            self.stats.truncated_streams += 1
            self.stats.truncated_bytes += len(self._pending)
            self._pending.clear()
        self._header = None
        self._closed = True
