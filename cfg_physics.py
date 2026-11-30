"""Calculate nominal AWR2944 CFG metrics without configuring a radar."""

from math import isfinite

from range_profile_axis import SPEED_OF_LIGHT_MPS


HPF1_KHZ = (175, 235, 350, 700)
HPF2_KHZ = (350, 700, 1400, 2800)


def _command(commands, name, min_fields):
    rows = commands.get(name, [])
    if len(rows) != 1 or len(rows[0]) < min_fields:
        raise ValueError(f"{name}: expected one complete command")
    return rows[0]


def _number(row, index, minimum, maximum=None, *, integer=False):
    token = row[index]
    value = float(token)
    if (not isfinite(value) or value < minimum or (maximum is not None and value > maximum)
            or (integer and not value.is_integer())):
        raise ValueError(f"{row[0]}: invalid parameter {index} ({token})")
    return int(value) if integer else value


def _uart_metrics(monitor, bins, frame_ms, baud, points):
    points_enabled, profile_enabled, stats_enabled = (monitor[i] for i in (0, 1, 5))
    base = 40 + (8 + bins * 2 if profile_enabled else 0) + (32 if stats_enabled else 0)
    full = base + (points * 20 + 16 if points_enabled else 0)
    base_bytes = (base + 31) // 32 * 32
    full_bytes = (full + 31) // 32 * 32
    frame_rate = 1000.0 / frame_ms
    base_pct = base_bytes * 10 * frame_rate / baud * 100.0
    full_pct = full_bytes * 10 * frame_rate / baud * 100.0
    return full_bytes, base_pct, full_pct


def _chirp_issues(commands, frame_start, frame_end, tx_mask):
    missing = set(range(frame_start, frame_end + 1))
    issues = []
    for row in commands.get("chirpCfg", []):
        if len(row) < 9:
            raise ValueError("chirpCfg: incomplete command")
        start = _number(row, 1, 0, 511, integer=True)
        end = _number(row, 2, start, 511, integer=True)
        mask = _number(row, 8, 0, 15, integer=True)
        active_start, active_end = max(start, frame_start), min(end, frame_end)
        if active_start <= active_end:
            missing.difference_update(range(active_start, active_end + 1))
            if mask & ~tx_mask:
                issues.append({
                    "code": "chirp_tx_mask",
                    "message": f"chirpCfg {start}–{end}: TX mask {mask} exceeds channelCfg mask {tx_mask}",
                })
    if missing:
        indices = ", ".join(map(str, sorted(missing)))
        issues.append({"code": "chirp_coverage", "message": f"frameCfg: no chirpCfg for indices {indices}"})
    return issues


def analyze_cfg_physics(config_content: str, *, uart_baud: int = 3_125_000, assumed_points: int = 32) -> dict:
    """Return single-profile frame estimates and blocking issues for the supplied CFG.

    Invalid or incomplete inputs return an invalid_config issue without metrics.
    The UART model covers the frame header, range profile, stats and points.
    """
    if type(uart_baud) is not int or uart_baud <= 0:
        raise ValueError("uart_baud must be a positive integer")
    if type(assumed_points) is not int or assumed_points < 0:
        raise ValueError("assumed_points must be a nonnegative integer")

    commands = {}
    for line in config_content.splitlines():
        row = line.split("%", 1)[0].split()
        if row:
            commands.setdefault(row[0], []).append(row)

    try:
        return _analyze(commands, uart_baud, assumed_points)
    except (ValueError, OverflowError, ZeroDivisionError) as exc:
        return {"blocking_issues": [{"code": "invalid_config", "message": str(exc)}]}


def _analyze(commands, uart_baud, assumed_points):
    channel = _command(commands, "channelCfg", 3)
    adc = _command(commands, "adcCfg", 3)
    profile = _command(commands, "profileCfg", 14)
    frame = _command(commands, "frameCfg", 7)
    monitor = _command(commands, "guiMonitor", 8)
    tx_mask = _number(channel, 2, 1, 15, integer=True)
    adc_format = _number(adc, 2, 0, 2, integer=True)
    start_freq = _number(profile, 2, 0)
    idle = _number(profile, 3, 0)
    adc_start = _number(profile, 4, 0)
    ramp_end = _number(profile, 5, 0)
    slope = _number(profile, 8, 0)
    samples = _number(profile, 10, 2, 16384, integer=True)
    rate = _number(profile, 11, 0)
    hpf1 = HPF1_KHZ[_number(profile, 12, 0, 3, integer=True)]
    hpf2 = HPF2_KHZ[_number(profile, 13, 0, 3, integer=True)]
    frame_start = _number(frame, 1, 0, 511, integer=True)
    frame_end = _number(frame, 2, frame_start, 511, integer=True)
    loops = _number(frame, 3, 1, 65535, integer=True)
    frame_samples = _number(frame, 5, 0, integer=True)
    frame_ms = _number(frame, 6, 0)
    if min(start_freq, ramp_end, slope, rate, frame_ms) <= 0:
        raise ValueError("profileCfg/frameCfg: frequency, ramp, slope, rate and period must be positive")

    issues = _chirp_issues(commands, frame_start, frame_end, tx_mask)
    monitor_flags = [_number(monitor, i, 0, 2, integer=True) for i in range(2, 8)]
    range_filters = [row for row in commands.get("cfarFovCfg", []) if row[2:3] == ["0"]]
    cfar_range = None
    if range_filters:
        row = _command({"cfarFovCfg": range_filters}, "cfarFovCfg", 5)
        low = _number(row, 3, 0)
        cfar_range = [low, _number(row, 4, low)]

    c = SPEED_OF_LIGHT_MPS
    adc_time = samples / (rate / 1000.0)
    adc_end = adc_start + adc_time
    bandwidth = slope * adc_time
    sweep = slope * ramp_end
    fft_bins = 1 << (samples - 1).bit_length()
    profile_bins = fft_bins // 2 if adc_format == 0 else fft_bins
    bin_size = c * rate * 1e3 / (2 * slope * 1e12 * fft_bins)
    hpf_range_scale = 2 * slope * 1e9 / c

    chirps_per_loop = frame_end - frame_start + 1
    total_chirps = chirps_per_loop * loops
    chirp_us = idle + ramp_end
    active_ms = total_chirps * chirp_us / 1000.0
    duty = active_ms / frame_ms * 100.0
    center_freq = start_freq * 1e9 + sweep * 0.5e6
    wavelength = c / center_freq
    doppler = wavelength / (2 * active_ms / 1000.0)
    uart_bytes, base_uart, uart = _uart_metrics(monitor_flags, profile_bins, frame_ms, uart_baud, assumed_points)

    for blocked, code, message in (
        (duty > 50.0, "duty_cycle", f"Chirp duty cycle {duty:.2f}% exceeds 50%"),
        (uart > 80.0, "uart_utilization", f"Estimated UART utilization {uart:.2f}% exceeds 80%"),
        (adc_end > ramp_end, "adc_window", f"ADC ends at {adc_end:.2f} µs after the {ramp_end:.2f} µs ramp"),
        (frame_samples != samples, "adc_samples_mismatch",
         f"frameCfg ADC samples ({frame_samples}) differ from profileCfg ({samples})"),
    ):
        if blocked:
            issues.append({"code": code, "message": message})

    metrics = {
        "adc_time_us": adc_time,
        "adc_end_us": adc_end,
        "effective_bandwidth_mhz": bandwidth,
        "total_sweep_bandwidth_mhz": sweep,
        "range_resolution_m": c / (2 * bandwidth * 1e6),
        "fft_bins": fft_bins,
        "profile_bins": profile_bins,
        "bin_size_m": bin_size,
        "theoretical_max_range_m": (profile_bins - 1) * bin_size,
        "hpf1_khz": hpf1,
        "hpf2_khz": hpf2,
        "hpf1_cutoff_range_m": hpf1 / hpf_range_scale,
        "hpf2_cutoff_range_m": hpf2 / hpf_range_scale,
        "chirps_per_loop": chirps_per_loop,
        "total_chirps": total_chirps,
        "chirp_period_us": chirp_us,
        "active_frame_ms": active_ms,
        "duty_cycle_pct": duty,
        "center_freq_hz": center_freq,
        "wavelength_m": wavelength,
        "doppler_resolution_mps": doppler,
        "zero_doppler_half_width_mps": doppler / 2.0,
        "max_unambiguous_velocity_mps": wavelength / (4 * chirps_per_loop * chirp_us * 1e-6),
        "estimated_uart_bytes_per_frame": uart_bytes,
        "base_uart_pct": base_uart,
        "estimated_uart_pct": uart,
    }
    if not all(map(isfinite, metrics.values())):
        raise ValueError("CFG physics result is not finite")
    return {**metrics, "cfar_range_fov_m": cfar_range, "blocking_issues": issues}
