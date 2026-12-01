"""Offline DSP for polar grids indexed by azimuth row and range column."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from numbers import Integral
from typing import Any

import numpy as np


# TI log2-magnitude Q9 counts convert to relative dB, without a calibrated dBm/dBFS reference.
TI_Q9_DB_PER_COUNT = 20.0 * math.log10(2.0) / 512.0


def _integer_at_least(value, minimum):
    return isinstance(value, Integral) and not isinstance(value, bool) and value >= minimum


def q9_counts_to_relative_db(counts, *, q_bits: int = 9, num_virtual_antennas: int = 1,
                             offset_db: float = 0.0) -> np.ndarray:
    """Convert log2 magnitude, optionally averaging a sum over virtual antennas."""
    if not _integer_at_least(q_bits, 1) or not _integer_at_least(num_virtual_antennas, 1):
        raise ValueError('q_bits and num_virtual_antennas must be positive integers')
    if not math.isfinite(offset_db):
        raise ValueError('offset_db must be finite')
    values = np.asarray(counts, dtype=np.float64)
    if not np.isfinite(values).all() or np.any(values < 0):
        raise ValueError('counts must be finite and nonnegative')
    scale = TI_Q9_DB_PER_COUNT if q_bits == 9 else 20.0 * math.log10(2.0) * 2.0 ** -int(q_bits)
    return np.asarray(values * (scale / num_virtual_antennas) + offset_db, dtype=np.float64)


def apply_fixed_db_window(db_values, *, floor_db: float = 35.0, span_db: float = 40.0) -> np.ndarray:
    """Map one fixed relative dB window to [0, 1], preserving NaN."""
    if not math.isfinite(floor_db) or not math.isfinite(span_db) or span_db <= 0:
        raise ValueError('floor_db must be finite and span_db must be finite and positive')
    values = np.asarray(db_values, dtype=np.float64)
    return np.asarray(np.clip((values - floor_db) / span_db, 0.0, 1.0))


def apply_stc_compensation_db(
    intensity_db,
    ranges_m,
    *,
    slope_db_per_decade: float = 18.0,
    ref_range_m: float = 20.0,
    max_adjust_db: float = 24.0,
) -> np.ndarray:
    """Apply Sensitivity Time Control (STC) gain vs range in dB, preserving NaN."""
    if not math.isfinite(slope_db_per_decade) or slope_db_per_decade < 0:
        raise ValueError('slope_db_per_decade must be finite and nonnegative')
    if not math.isfinite(ref_range_m) or ref_range_m <= 0:
        raise ValueError('ref_range_m must be finite and positive')
    if not math.isfinite(max_adjust_db) or max_adjust_db < 0:
        raise ValueError('max_adjust_db must be finite and nonnegative')
    grid = np.asarray(intensity_db, dtype=np.float64)
    ranges = np.asarray(ranges_m, dtype=np.float64)
    if ranges.ndim != 1 and ranges.shape != grid.shape:
        raise ValueError('ranges_m must be 1D or match intensity_db shape')
    if ranges.ndim == 1 and grid.ndim >= 1 and ranges.shape[0] != grid.shape[-1]:
        raise ValueError('1D ranges_m length must match trailing axis of intensity_db')
    if not np.isfinite(ranges).all() or np.any(ranges < 0):
        raise ValueError('ranges_m must be finite and nonnegative')
    if slope_db_per_decade == 0:
        return grid.copy()
    raw_adjust = slope_db_per_decade * np.log10(np.maximum(ranges, 1e-6) / ref_range_m)
    adjust = np.clip(raw_adjust, -max_adjust_db, max_adjust_db)
    return np.where(np.isfinite(grid), grid + adjust, np.nan)


@dataclass(frozen=True)
class OsCfarConfig:
    guard_range: int = 2
    train_range: int = 4
    guard_azimuth: int = 1
    train_azimuth: int = 2
    order_quantile: float = 0.75
    threshold_db: float = 10.0
    min_range_bin: int = 1
    min_valid_refs: int | None = None
    wrap_azimuth: bool = True

    def __post_init__(self):
        widths = (self.guard_range, self.train_range, self.guard_azimuth,
                  self.train_azimuth, self.min_range_bin)
        if not all(_integer_at_least(value, 0) for value in widths):
            raise ValueError('CFAR widths and min_range_bin must be nonnegative integers')
        if not (self.train_range or self.train_azimuth):
            raise ValueError('CFAR requires a training region')
        if not 0 < self.order_quantile <= 1 or not math.isfinite(self.threshold_db):
            raise ValueError('invalid CFAR quantile or threshold')
        if self.min_valid_refs is not None and not _integer_at_least(self.min_valid_refs, 1):
            raise ValueError('min_valid_refs must be a positive integer')


@dataclass(frozen=True)
class OsCfarResult:
    noise_floor_db: np.ndarray
    threshold_db_map: np.ndarray
    margin_db: np.ndarray
    detections: np.ndarray
    ref_count: np.ndarray


def _polar_grid(values):
    grid = np.asarray(values, dtype=np.float64)
    if grid.ndim != 2:
        raise ValueError('expected a 2D azimuth by range grid')
    return grid


def _observed(grid, valid_mask):
    valid = np.isfinite(grid)
    if valid_mask is not None:
        mask = np.asarray(valid_mask, dtype=bool)
        if mask.shape != grid.shape:
            raise ValueError('valid_mask must match the grid shape')
        valid &= mask
    return valid


def _azimuth_steps(row_count, radius, wrap, angles, max_gap):
    """Yield nearest reachable offset first, tracking each intervening edge."""
    if (angles is None) != (max_gap is None):
        raise ValueError('azimuth_deg and max_azimuth_gap_deg must be provided together')
    rows = np.arange(row_count)
    links = np.ones(row_count, dtype=bool)
    if angles is not None:
        angles = np.asarray(angles, dtype=np.float64)
        if angles.shape != (row_count,) or not np.isfinite(angles).all() or not 0 < max_gap <= 360:
            raise ValueError('expected finite azimuths matching the grid and a gap in (0, 360]')
        angles = angles % 360.0
        if row_count > 1:
            delta = np.roll(angles, -1) - angles
            forward = delta % 360.0
            reverse = -delta % 360.0
            # Accept either sweep direction. With two rows, the first-to-second
            # edge follows the supplied order, leaving its complement at the seam.
            clockwise = angles[1] > angles[0] if row_count == 2 else forward.sum() <= reverse.sum()
            steps = forward if clockwise else reverse
            # Decimal bearings can round slightly differently across the seam.
            links = (steps > 0) & (steps <= max_gap + 1e-12)
    if not wrap and row_count:
        links[-1] = False
    yield 0, rows, np.ones(row_count, dtype=bool)
    # Offsets that wrap to the same row share one reference. Prefer the shortest
    # reachable path, using the other path if a missing sector blocks the first.
    reached = {}
    positive = np.ones(row_count, dtype=bool)
    negative = positive.copy()
    for distance in range(1, min(radius, row_count - 1) + 1):
        positive &= links[(rows + distance - 1) % row_count]
        negative &= links[(rows - distance) % row_count]
        for offset, connected in ((distance, positive), (-distance, negative)):
            key = offset % row_count
            eligible = connected & ~reached[key] if key in reached else connected.copy()
            reached[key] = reached[key] | eligible if key in reached else eligible
            if eligible.any():
                yield offset, (rows + offset) % row_count, eligible


def polar_os_cfar_2d(intensity_db, config: OsCfarConfig | None = None, *, valid_mask=None,
                     azimuth_deg=None, max_azimuth_gap_deg=None) -> OsCfarResult:
    """Select the ceil(q * N)-th reference, with strict positive-margin detections.

    Azimuth rows follow sweep order, possibly across north. The range axis is
    linear. Invalid CUTs have zero references and insufficient support leaves NaN.
    """
    grid = _polar_grid(intensity_db)
    config = OsCfarConfig() if config is None else config
    valid = _observed(grid, valid_mask)
    valid[:, :config.min_range_bin] = False
    rows, bins = grid.shape
    azimuth_radius = config.guard_azimuth + config.train_azimuth
    range_radius = config.guard_range + config.train_range
    nominal_refs = ((2 * azimuth_radius + 1) * (2 * range_radius + 1)
                    - (2 * config.guard_azimuth + 1) * (2 * config.guard_range + 1))
    minimum = (nominal_refs + 1) // 2 if config.min_valid_refs is None else config.min_valid_refs
    offsets = []
    effective_radius = min(range_radius, max(0, bins - config.min_range_bin - 1))
    for da, azimuths, connected in _azimuth_steps(rows, azimuth_radius, config.wrap_azimuth,
                                                 azimuth_deg, max_azimuth_gap_deg):
        for dr in range(-effective_radius, effective_radius + 1):
            if abs(da) > config.guard_azimuth or abs(dr) > config.guard_range:
                offsets.append((azimuths, connected, dr))

    floor = np.full(grid.shape, np.nan)
    counts = np.zeros(grid.shape, dtype=np.int32)
    if offsets and valid.any():
        observed_grid = np.where(valid, grid, np.inf)
        # Limit the temporary reference volume while sorting along a contiguous axis.
        block_rows = max(1, 2**20 // (bins * len(offsets)))
        for start in range(0, rows, block_rows):
            block = slice(start, start + block_rows)
            block_valid = valid[block]
            if not block_valid.any():
                continue
            refs = np.full((*block_valid.shape, len(offsets)), np.inf)
            for index, (azimuths, connected, dr) in enumerate(offsets):
                target = slice(max(-dr, 0), min(bins - dr, bins))
                source = slice(max(dr, 0), min(bins + dr, bins))
                refs[:, target, index] = np.where(connected[block, None],
                                                  observed_grid[azimuths[block], source], np.inf)
            count = np.count_nonzero(np.isfinite(refs), axis=-1)
            counts[block] = np.where(block_valid, count, 0)
            qualifies = block_valid & (count >= minimum)
            if qualifies.any():
                eligible = refs[qualifies]
                ranks = np.ceil(count[qualifies] * config.order_quantile).astype(np.intp) - 1
                if np.all(ranks == ranks[0]):
                    eligible.partition(ranks[0], axis=-1)
                else:
                    eligible.sort(axis=-1)
                floor_block = floor[block]
                floor_block[qualifies] = eligible[np.arange(ranks.size), ranks]

    threshold = floor + config.threshold_db
    margin = grid - threshold
    return OsCfarResult(floor, threshold, margin, margin > 0, counts)


def exponential_smooth_polar(current_db, previous_db, *, alpha: float = 0.35,
                             valid_mask=None, carry_unobserved: bool = False) -> np.ndarray:
    """Smooth coincident observations, optionally carrying unobserved history."""
    if not 0 < alpha <= 1:
        raise ValueError('alpha must be in (0, 1]')
    current = _polar_grid(current_db)
    observed = _observed(current, valid_mask)
    result = np.where(observed, current, np.nan)
    if previous_db is not None:
        previous = _polar_grid(previous_db)
        if previous.shape != current.shape:
            raise ValueError('previous_db must match the current grid shape')
        previous_valid = np.isfinite(previous)
        both = observed & previous_valid
        result[both] = alpha * current[both] + (1 - alpha) * previous[both]
        if carry_unobserved:
            carry = ~observed & previous_valid
            result[carry] = previous[carry]
    return result


class PolarScanSmoother:
    """Store the last smoothed grid for a single scan generation and shape."""

    def __init__(self, alpha=0.35, carry_unobserved=False):
        if not 0 < alpha <= 1:
            raise ValueError('alpha must be in (0, 1]')
        self.alpha = alpha
        self.carry_unobserved = carry_unobserved
        self._generation = None
        self._previous = None

    def update(self, frame_db, *, generation=None, valid_mask=None) -> np.ndarray:
        frame = _polar_grid(frame_db)
        previous = self._previous
        if generation != self._generation or (previous is not None and previous.shape != frame.shape):
            previous = None
        result = exponential_smooth_polar(frame, previous, alpha=self.alpha,
                                          valid_mask=valid_mask, carry_unobserved=self.carry_unobserved)
        self._generation = generation
        self._previous = result.copy()
        return result


def normalize_psf_kernel(psf_kernel) -> np.ndarray:
    """Normalize a sampled linear-power PSF with its origin at the middle tap."""
    kernel = np.asarray(psf_kernel, dtype=np.float64)
    if kernel.ndim != 1 or not kernel.size or not np.isfinite(kernel).all() or np.any(kernel < 0):
        raise ValueError('PSF must be a nonempty vector of finite nonnegative weights')
    peak = kernel.max()
    if peak <= 0:
        raise ValueError('PSF must have positive total weight')
    scaled = kernel / peak
    return scaled / scaled.sum()


def load_psf_kernel_from_json(payload) -> np.ndarray:
    """Accept decoded JSON or JSON text with PSF weights in sampling order."""
    if isinstance(payload, (str, bytes, bytearray)):
        payload = json.loads(payload)
    if not isinstance(payload, Mapping):
        raise ValueError('PSF JSON must be an object')
    if 'kernel' in payload:
        return normalize_psf_kernel(payload['kernel'])
    if 'psf' in payload:
        return normalize_psf_kernel(payload['psf'])
    if 'angles_deg' in payload and 'weights' in payload:
        kernel = normalize_psf_kernel(payload['weights'])
        angles = np.asarray(payload['angles_deg'], dtype=np.float64)
        if angles.shape != kernel.shape or not np.isfinite(angles).all() or np.any(np.diff(angles) <= 0):
            raise ValueError('PSF angles must be finite, ordered and match the weights')
        return kernel
    raise ValueError('PSF JSON needs kernel, psf, or angles_deg and weights')


def _convolve_azimuth(values, kernel, origin, wrap):
    result = np.zeros_like(values)
    rows = values.shape[0]
    for tap, weight in enumerate(kernel):
        shift = tap - origin
        if not weight:
            continue
        if wrap:
            result += weight * np.roll(values, shift, axis=0)
        elif abs(shift) < rows:
            dst = slice(max(0, shift), min(rows, rows + shift))
            src = slice(max(0, -shift), min(rows, rows - shift))
            result[dst] += weight * values[src]
    return result


def richardson_lucy_azimuth_sharpen(intensity_db, psf_kernel, *, iterations: int = 5,
                                   max_gain_db: float = 12.0, wrap_azimuth: bool = True,
                                   eps: float = 1e-12) -> dict[str, Any]:
    """Apply capped Richardson–Lucy updates in power on the observed azimuth support."""
    if not _integer_at_least(iterations, 1) or iterations > 30:
        raise ValueError('iterations must be an integer in [1, 30]')
    if not math.isfinite(max_gain_db) or max_gain_db < 0 or not math.isfinite(eps) or eps <= 0:
        raise ValueError('max_gain_db must be finite and nonnegative, eps finite and positive')
    grid = _polar_grid(intensity_db)
    kernel = normalize_psf_kernel(psf_kernel)
    observed = np.isfinite(grid)
    sharpened = np.full(grid.shape, np.nan)
    if observed.any():
        ref = grid[observed].max()
        power = np.zeros_like(grid)
        power[observed] = 10.0 ** ((grid[observed] - ref) / 10.0)
        origin = kernel.size // 2
        adjoint_origin = kernel.size - 1 - origin
        support = _convolve_azimuth(observed.astype(float), kernel, origin, wrap_azimuth)
        support_weight = np.divide(1.0, support, out=np.zeros_like(support), where=observed & (support > eps))
        sensitivity = _convolve_azimuth(support_weight, kernel[::-1], adjoint_origin, wrap_azimuth)
        active = observed & (sensitivity > eps)
        estimate = power.copy()
        estimate[active] = np.maximum(estimate[active], eps)
        # Normalize the forward operator on observed samples, then use its true
        # adjoint, including that same normalization and the even-kernel origin.
        for _ in range(iterations):
            predicted = _convolve_azimuth(estimate, kernel, origin, wrap_azimuth) * support_weight
            ratio = power / np.maximum(predicted, eps) * support_weight
            correction = _convolve_azimuth(ratio, kernel[::-1], adjoint_origin, wrap_azimuth)
            estimate[active] *= correction[active] / sensitivity[active]
        restored = ref + 10.0 * np.log10(np.maximum(estimate[active], np.finfo(np.float64).tiny))
        sharpened[observed] = grid[observed]
        sharpened[active] = np.minimum(restored, grid[active] + max_gain_db)

    return {'sharpened_db': sharpened, 'iterations': iterations, 'experimental': True,
            'psf_normalized': True, 'max_gain_db': max_gain_db}
