"""Cluster polar OS-CFAR detections and track them in scan Cartesian coordinates."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from numbers import Integral
from typing import Literal

import numpy as np

from polar_intensity_dsp import OsCfarResult


def _integer_at_least(value, minimum):
    return isinstance(value, Integral) and not isinstance(value, bool) and value >= minimum


def _positive(value):
    return math.isfinite(value) and value > 0


def _xy(distance, yaw_deg):
    angle = math.radians(yaw_deg)
    return -distance * math.sin(angle), distance * math.cos(angle)


def _yaw(x, y):
    angle = math.degrees(math.atan2(-x, y)) % 360.0
    return 0.0 if angle == 360.0 else angle


@dataclass(frozen=True)
class PolarClusterConfig:
    connectivity: int = 8
    min_cells: int = 1
    wrap_azimuth: bool = True
    min_margin_db: float = 0.0

    def __post_init__(self):
        if self.connectivity not in (4, 8) or not _integer_at_least(self.min_cells, 1):
            raise ValueError('Expected 4 or 8 connectivity and a positive minimum cell count')
        if not math.isfinite(self.min_margin_db):
            raise ValueError('Expected a finite minimum margin')


@dataclass(frozen=True)
class PolarCluster:
    cluster_id: int
    range_bin: float
    range_m: float | None
    azimuth_deg: float
    x_m: float | None
    y_m: float | None
    peak_scr_db: float
    mean_scr_db: float
    peak_margin_db: float
    cell_count: int
    range_min_bin: int
    range_max_bin: int
    azimuth_start_deg: float
    azimuth_span_deg: float
    area_m2: float | None

    def to_dict(self) -> dict:
        return asdict(self)


def _azimuth_geometry(angles, wrap, max_gap, edge_mask):
    """Return successor links and support half-widths in increasing yaw."""
    forward = (np.roll(angles, -1) - angles) % 360
    reverse = (-forward) % 360
    increasing = (angles[1] > angles[0] if len(angles) == 2
                  else forward.sum() <= reverse.sum())
    gaps = forward if increasing else reverse
    enabled = np.ones(len(angles), dtype=bool)
    if edge_mask is not None:
        enabled = np.array(edge_mask, dtype=bool, copy=True)
        if enabled.shape != angles.shape:
            raise ValueError('Expected one azimuth edge flag per row')
    if not wrap and enabled.size:
        enabled[-1] = False
    if max_gap is not None:
        if not _positive(max_gap) or max_gap > 360:
            raise ValueError('Expected an azimuth gap in (0, 360]')
        enabled &= (gaps > 0) & (gaps <= max_gap + 1e-12)
    # Missing edges have no implied support across the hole. Use typical
    # connected spacing for their endpoints, bounded by a quarter of the gap.
    connected = gaps[enabled & (gaps > 0)]
    nominal = float(np.median(connected)) if connected.size else 0.0
    after = np.where(enabled, gaps / 2, np.minimum(nominal / 2, gaps / 4))
    before = np.roll(after, 1)
    return enabled, (before, after) if increasing else (after, before)


def _summarize_cluster(cluster_id, component, angles, half_widths, margin, scr, bin_size):
    rows, columns = np.asarray(component).T
    azimuth = angles[rows]
    radians = np.radians(azimuth)
    values = margin[rows, columns]
    weights = 10 ** (np.clip(values, 0, 60) / 10)
    range_bin = float(np.average(columns, weights=weights))
    sine, cosine = weights @ np.sin(radians), weights @ np.cos(radians)
    yaw = (_yaw(-sine, cosine) if math.hypot(sine, cosine) > 1e-12 * weights.sum()
           else float(azimuth[0]))

    # A cluster can straddle north. Cut its bounding arc at the largest
    # uncovered interval between the occupied rows' angular supports.
    left, right = half_widths
    occupied = np.unique(rows)
    ordered = occupied[np.argsort(angles[occupied], kind='stable')]
    ordered_yaw = angles[ordered]
    gaps = np.diff(np.r_[ordered_yaw, ordered_yaw[0] + 360])
    uncovered = gaps - right[ordered] - np.roll(left[ordered], -1)
    cut = int(np.argmax(uncovered))
    start_row = ordered[(cut + 1) % ordered.size]
    start = float((angles[start_row] - left[start_row]) % 360)
    span = float(360 - np.clip(uncovered[cut], 0, 360))
    range_m = x = y = area = None
    if bin_size is not None:
        range_m = range_bin * bin_size
        x, y = _xy(range_m, yaw)
        inner, outer = np.maximum(columns - .5, 0), columns + .5
        area = float(.5 * bin_size**2 * ((outer**2 - inner**2) @ np.radians(left[rows] + right[rows])))
    cell_scr = scr[rows, columns]
    return PolarCluster(cluster_id, range_bin, range_m, yaw, x, y,
                        float(cell_scr.max()), float(cell_scr.mean()), float(values.max()), len(component),
                        int(columns.min()), int(columns.max()), start, span, area)


def extract_polar_clusters(
    cfar_result: OsCfarResult,
    azimuth_deg,
    *,
    bin_size_m: float | None = None,
    config: PolarClusterConfig | None = None,
    max_azimuth_gap_deg: float | None = None,
    azimuth_edge_mask=None,
) -> list[PolarCluster]:
    """Group connected detections. Edge flag i connects row i to its successor.

    Azimuth rows follow sweep order in either direction. Each range cell is
    centered at its bin index, with edges half a bin away (clipped at zero).
    Angular cell edges follow adjacent bearing midpoints where supported.
    """
    config = config if config is not None else PolarClusterConfig()
    if bin_size_m is not None and not _positive(bin_size_m):
        raise ValueError('Expected a positive finite bin size')
    margin = np.asarray(cfar_result.margin_db, dtype=float)
    noise = np.asarray(cfar_result.noise_floor_db, dtype=float)
    threshold = np.asarray(cfar_result.threshold_db_map, dtype=float)
    detections = np.asarray(cfar_result.detections, dtype=bool)
    angles = np.asarray(azimuth_deg, dtype=float) % 360
    if (margin.ndim != 2 or any(grid.shape != margin.shape for grid in (noise, threshold, detections))
            or angles.shape != (margin.shape[0],) or not np.isfinite(angles).all()):
        raise ValueError('Expected matching polar CFAR grids and finite azimuth rows')
    links, widths = _azimuth_geometry(angles, config.wrap_azimuth, max_azimuth_gap_deg, azimuth_edge_mask)
    rows, bins = margin.shape
    with np.errstate(invalid='ignore'):
        scr = margin + (threshold - noise)
    active = detections & np.isfinite(scr) & np.isfinite(margin) & (margin >= config.min_margin_db)
    dr = 1 if config.connectivity == 8 else 0
    clusters = []
    for start_row, start_col in np.argwhere(active):
        if not active[start_row, start_col]:
            continue
        active[start_row, start_col] = False
        component = [(start_row, start_col)]
        for row, col in component:
            previous = (row - 1) % rows
            neighbors = [(row, col - 1), (row, col + 1)]
            if rows > 1 and links[previous]:
                neighbors.extend((previous, col + delta) for delta in range(-dr, dr + 1))
            if rows > 1 and links[row]:
                neighbors.extend(((row + 1) % rows, col + delta) for delta in range(-dr, dr + 1))
            for candidate_row, candidate_col in neighbors:
                if 0 <= candidate_col < bins and active[candidate_row, candidate_col]:
                    active[candidate_row, candidate_col] = False
                    component.append((candidate_row, candidate_col))
        if len(component) >= config.min_cells:
            clusters.append(_summarize_cluster(len(clusters) + 1, component, angles, widths,
                                               margin, scr, bin_size_m))
    return clusters


@dataclass(frozen=True)
class PolarTrackerConfig:
    process_accel_std: float = 0.6
    measurement_range_std: float = 1.0
    measurement_azimuth_std_deg: float = 1.5
    measurement_std_floor: float = 0.5
    gate_mahalanobis_sq: float = 9.21
    max_gate_distance: float = 12.0
    confirm_hits: int = 3
    confirm_window: int = 5
    max_missed_tentative: int = 2
    max_missed_confirmed: int = 4
    max_trail_length: int = 24
    initial_velocity_std: float = 3.0

    def __post_init__(self):
        noise = (self.process_accel_std, self.measurement_range_std, self.measurement_azimuth_std_deg)
        if any(not math.isfinite(value) or value < 0 for value in noise):
            raise ValueError('Expected finite nonnegative noise standard deviations')
        if not all(_positive(value) for value in (self.measurement_std_floor, self.gate_mahalanobis_sq,
                                                  self.max_gate_distance, self.initial_velocity_std)):
            raise ValueError('Expected positive noise floors, velocity uncertainty and association gates')
        if (not all(_integer_at_least(value, 1) for value in (self.confirm_hits, self.confirm_window))
                or self.confirm_hits > self.confirm_window
                or not all(_integer_at_least(value, 0) for value in (
                    self.max_missed_tentative, self.max_missed_confirmed, self.max_trail_length))):
            raise ValueError('Invalid confirmation, deletion or trail limits')


@dataclass(frozen=True)
class PolarTrack:
    track_id: int
    status: Literal['tentative', 'confirmed']
    units: Literal['m', 'bin']
    x: float
    y: float
    vx: float
    vy: float
    range_val: float
    range_m: float | None
    azimuth_deg: float
    speed: float
    heading_deg: float | None
    peak_scr_db: float
    area_m2: float | None
    cell_count: int
    hits: int
    age: int
    missed: int
    hit_history: tuple[bool, ...]
    range_min_bin: int
    range_max_bin: int
    azimuth_start_deg: float
    azimuth_span_deg: float
    trail: tuple[tuple[float, float], ...]

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class _TrackState:
    track_id: int
    state: np.ndarray
    covariance: np.ndarray
    cluster: PolarCluster
    history: list[bool]
    trail: list[tuple[float, float]]
    confirmed: bool = False
    hits: int = 0
    age: int = 0
    missed: int = 0


def _assign(costs, gate):
    """Rectangular Hungarian assignment with one dummy column per track.

    The dummy cost makes maximum gated cardinality take precedence over
    innovation cost. Infinite entries represent inadmissible associations.
    """
    rows, detections = costs.shape
    columns = detections + rows
    unmatched = (rows + 1) * gate
    u, v = [0.0] * (rows + 1), [0.0] * (columns + 1)
    owner, previous = [0] * (columns + 1), [0] * (columns + 1)
    for row in range(1, rows + 1):
        owner[0] = row
        column = 0
        slack, used = [math.inf] * (columns + 1), [False] * (columns + 1)
        while True:
            used[column] = True
            source = owner[column]
            delta, next_column = math.inf, 0
            for target in range(1, columns + 1):
                if used[target]:
                    continue
                cost = costs[source - 1, target - 1] if target <= detections else unmatched
                reduced = cost - u[source] - v[target]
                if reduced < slack[target]:
                    slack[target], previous[target] = reduced, column
                if slack[target] < delta:
                    delta, next_column = slack[target], target
            for target in range(columns + 1):
                if used[target]:
                    u[owner[target]] += delta
                    v[target] -= delta
                else:
                    slack[target] -= delta
            column = next_column
            if owner[column] == 0:
                break
        while column:
            parent = previous[column]
            owner[column] = owner[parent]
            column = parent
    return {owner[col] - 1: col - 1 for col in range(1, detections + 1) if owner[col]}


class PolarTargetTracker:
    """Constant-velocity Kalman tracker. Updates return confirmed snapshots."""

    def __init__(self, config: PolarTrackerConfig | None = None, *, units: Literal['m', 'bin'] = 'm'):
        if units not in ('m', 'bin'):
            raise ValueError("Expected units 'm' or 'bin'")
        self.config = config if config is not None else PolarTrackerConfig()
        self.units = units
        self._reset()

    def _reset(self):
        self._states: list[_TrackState] = []
        self._next_id = 1
        self._generation = None
        self._timestamp = None

    def _snapshot(self, track):
        x, y, vx, vy = map(float, track.state)
        distance, speed = math.hypot(x, y), math.hypot(vx, vy)
        cluster = track.cluster
        metric = self.units == 'm'
        return PolarTrack(track.track_id, 'confirmed' if track.confirmed else 'tentative', self.units,
                          x, y, vx, vy, distance, distance if metric else None, _yaw(x, y), speed,
                          _yaw(vx, vy) if speed > 1e-9 else None, cluster.peak_scr_db,
                          cluster.area_m2 if metric else None, cluster.cell_count, track.hits,
                          track.age, track.missed, tuple(track.history), cluster.range_min_bin,
                          cluster.range_max_bin, cluster.azimuth_start_deg, cluster.azimuth_span_deg,
                          tuple(track.trail))

    @property
    def confirmed_tracks(self) -> list[PolarTrack]:
        return [self._snapshot(track) for track in self._states if track.confirmed]

    @property
    def tracks(self) -> list[PolarTrack]:
        return [self._snapshot(track) for track in self._states]

    def _measurement(self, cluster):
        distance = cluster.range_m if self.units == 'm' else cluster.range_bin
        yaw = cluster.azimuth_deg
        if distance is None or not math.isfinite(distance) or distance < 0 or not math.isfinite(yaw):
            raise ValueError('Cluster must have a finite range in tracker units and a finite azimuth')
        radial = np.array(_xy(1, yaw))
        tangential = np.array((-radial[1], radial[0]))
        floor = self.config.measurement_std_floor
        range_std = max(floor, self.config.measurement_range_std)
        cross_std = max(floor, distance * math.radians(self.config.measurement_azimuth_std_deg))
        covariance = range_std**2 * np.outer(radial, radial) + cross_std**2 * np.outer(tangential, tangential)
        return distance * radial, covariance

    def _record(self, track, hit):
        config = self.config
        track.age += 1
        track.hits += int(hit)
        track.missed = 0 if hit else track.missed + 1
        track.history.append(hit)
        del track.history[:-config.confirm_window]
        track.confirmed |= sum(track.history) >= config.confirm_hits
        if config.max_trail_length:
            track.trail.append(tuple(map(float, track.state[:2])))
            del track.trail[:-config.max_trail_length]

    def _retain(self, track):
        if track.confirmed:
            return track.missed <= self.config.max_missed_confirmed
        return (track.missed <= self.config.max_missed_tentative
                and sum(track.history) + max(0, self.config.confirm_window - track.age) >= self.config.confirm_hits)

    def _match(self, group, remaining, measurements):
        if not group or not remaining:
            return {}
        gate = self.config.gate_mahalanobis_sq
        max_distance_sq = self.config.max_gate_distance**2
        costs = np.full((len(group), len(remaining)), np.inf)
        for row, track in enumerate(group):
            for col, index in enumerate(remaining):
                center, noise = measurements[index]
                residual = center - track.state[:2]
                if residual @ residual > max_distance_sq:
                    continue
                innovation = track.covariance[:2, :2] + noise
                distance = residual @ np.linalg.solve(innovation, residual)
                if distance <= gate:
                    costs[row, col] = distance
        # Isolated tentative tracks and clutter do not need dummy assignments.
        gated = np.isfinite(costs)
        rows = np.flatnonzero(gated.any(axis=1))
        columns = np.flatnonzero(gated.any(axis=0))
        matches = _assign(costs[np.ix_(rows, columns)], gate)
        return {group[rows[row]].track_id: remaining[columns[col]] for row, col in matches.items()}

    def update(self, clusters, timestamp_s: float, *, generation=None) -> list[PolarTrack]:
        if not math.isfinite(timestamp_s):
            raise ValueError('Expected a finite observation timestamp')
        clusters = list(clusters)
        measurements = [self._measurement(cluster) for cluster in clusters]
        if self._timestamp is not None and (generation != self._generation or timestamp_s < self._timestamp):
            self._reset()
        dt = 0.0 if self._timestamp is None else timestamp_s - self._timestamp
        self._timestamp, self._generation = timestamp_s, generation
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        accel = np.vstack((np.eye(2) * (.5 * dt**2), np.eye(2) * dt))
        process_noise = self.config.process_accel_std**2 * (accel @ accel.T)
        for track in self._states:
            track.state = transition @ track.state
            track.covariance = transition @ track.covariance @ transition.T + process_noise

        remaining = list(range(len(clusters)))
        matched = {}
        for confirmed in (True, False):
            group = [track for track in self._states if track.confirmed == confirmed]
            matches = self._match(group, remaining, measurements)
            matched.update(matches)
            used = set(matches.values())
            remaining = [index for index in remaining if index not in used]
        for track in self._states:
            index = matched.get(track.track_id)
            if index is not None:
                center, noise = measurements[index]
                covariance = track.covariance
                gain = np.linalg.solve(covariance[:2, :2] + noise, covariance[:2]).T
                track.state += gain @ (center - track.state[:2])
                correction = np.eye(4)
                correction[:, :2] -= gain
                # Joseph form preserves covariance symmetry and positivity.
                track.covariance = correction @ covariance @ correction.T + gain @ noise @ gain.T
                track.cluster = clusters[index]
            self._record(track, index is not None)
        self._states = [track for track in self._states if self._retain(track)]

        for index in remaining:
            center, noise = measurements[index]
            covariance = np.diag([0.0, 0.0, self.config.initial_velocity_std**2, self.config.initial_velocity_std**2])
            covariance[:2, :2] = noise
            track = _TrackState(self._next_id, np.r_[center, 0., 0.], covariance, clusters[index], [], [])
            self._next_id += 1
            self._record(track, True)
            self._states.append(track)
        return self.confirmed_tracks
