// Offline-only Playwright entry point. Use the actual PPI painter and background
// model, but deliberately lock the intensity scale across modes and frames.
({frame, options}) => {
    const state = globalThis.o04Comparison ||= {reference: null, previous: null};
    const historical = frame.historical_intensity;
    const spokes = (historical?.spokes || []).map(spoke => ({
        ...spoke, range_profile: decodeHistoricalProfile(spoke.profile_u16le),
    })).filter(spoke => Number.isFinite(spoke.yaw_deg) && spoke.range_profile.length >= 2);
    if (!spokes.length) {
        state.previous = null;
        return {status: 'no_observed_cells'};
    }
    const binSize = historical.bin_size_m > 0 ? historical.bin_size_m : null;
    const binCount = spokes[0].range_profile.length;
    const axisMax = binSize ? (binCount - 1) * binSize * (1 + Number.EPSILON) : binCount - 1;
    const {firstBin, maxBin, step} = intensityPpiBinWindow(binCount, binSize, axisMax, 0);
    if (spokes.some(spoke => spoke.range_profile.length !== binCount) ||
        (state.reference && (state.reference.bin_size_m !== binSize || state.reference.bin_count !== binCount))) {
        state.previous = null;
        return {status: 'incompatible_range_grid'};
    }
    const rawModel = buildIntensityPpiContrastModel(spokes, firstBin, maxBin, step, false);
    const backgroundModel = buildIntensityPpiContrastModel(spokes, firstBin, maxBin, step, true);
    const referenceCeiling = options.scale_ceiling ?? rawModel.ceiling;
    if (!state.reference && referenceCeiling > 0) state.reference = {
        floor: 0, ceiling: referenceCeiling, record_index: frame.record_index,
        bin_size_m: binSize, bin_count: binCount, first_bin: firstBin, last_bin: maxBin, bin_step: step,
    };
    if (!state.reference) {
        state.previous = null;
        return {status: 'no_nonzero_scale_reference'};
    }
    const {floor, ceiling} = state.reference;
    const cells = buildIntensityPpiCells(spokes, true);
    const bins = [];
    for (let bin = firstBin; bin <= maxBin; bin += step) bins.push(bin);
    const cols = bins.length;
    const yaw = cells.map(cell => (cell.spoke.yaw_deg % 360 + 360) % 360);
    const angularTouch = cells.map((cell, i) =>
        cells.length > 1 && Math.abs(cell.end_deg -
            (i + 1 < cells.length ? cells[i + 1].start_deg : cells[0].start_deg + 360)) < 1e-6);
    const within = (roi, angle, bin) => roi && bin >= roi[2] && bin <= roi[3] &&
        (roi[0] <= roi[1] ? angle >= roi[0] && angle <= roi[1] : angle >= roi[0] || angle <= roi[1]);
    const targetMask = cells.flatMap((_, row) => bins.map(bin => within(options.target_roi, yaw[row], bin)));
    const neighborMask = cells.flatMap((_, row) => bins.map(bin => within(options.neighbor_roi, yaw[row], bin)));
    const keys = yaw.flatMap(angle => bins.map(bin => `${angle}:${bin}`));

    function measure(model) {
        const levels = new Float64Array(keys.length);
        const target = [], neighbor = [];
        for (let i = 0; i < levels.length; i++) {
            const bin = bins[i % cols];
            const signal = ppiIntensityNormalized(cells[Math.floor(i / cols)].spoke.range_profile[bin], bin, model);
            levels[i] = Math.max(0, (signal - options.threshold) / (1 - options.threshold)) * options.brightness;
            if (targetMask[i]) target.push(levels[i]);
            else if (neighborMask[i]) neighbor.push(levels[i]);
        }
        const bright = Uint8Array.from(levels, value => value >= options.bright_level ? 1 : 0);
        let regions = 0;
        // Four-connected polar display cells. Never join across an empty
        // angular sector, including at 0 degrees.
        for (let i = 0; i < bright.length; i++) {
            if (!bright[i]) continue;
            regions++;
            bright[i] = 0;
            const stack = [i];
            while (stack.length) {
                const n = stack.pop();
                const row = Math.floor(n / cols), col = n % cols;
                const before = (row + cells.length - 1) % cells.length;
                const after = (row + 1) % cells.length;
                const neighbors = [];
                if (col > 0) neighbors.push(n - 1);
                if (col + 1 < cols) neighbors.push(n + 1);
                if (angularTouch[before]) neighbors.push(before * cols + col);
                if (angularTouch[row]) neighbors.push(after * cols + col);
                for (const j of neighbors) if (bright[j]) {
                    bright[j] = 0;
                    stack.push(j);
                }
            }
        }
        const peak = target.reduce((max, value) => max === null || value > max ? value : max, null);
        neighbor.sort((a, b) => a - b);
        const middle = Math.floor(neighbor.length / 2);
        const median = neighbor.length ? (neighbor[middle] + neighbor[Math.floor((neighbor.length - 1) / 2)]) / 2 : null;
        return {levels, metrics: {
            target_peak: peak, neighbor_median: median,
            peak_minus_neighbor: peak === null || median === null ? null : peak - median,
            target_cells: target.length, neighbor_cells: neighbor.length, candidate_bright_regions: regions,
        }};
    }
    const rawContrast = {background: null, floor, ceiling};
    const bgContrast = {background: backgroundModel.background, floor, ceiling};
    const raw = measure(rawContrast), bg = measure(bgContrast);
    let change = null;
    if (state.previous?.index + 1 === frame.record_index) {
        let count = 0, rawSum = 0, bgSum = 0;
        for (let i = 0; i < keys.length; i++) {
            const previous = state.previous.values.get(keys[i]);
            if (!previous) continue;
            count++;
            rawSum += Math.abs(raw.levels[i] - previous[0]);
            bgSum += Math.abs(bg.levels[i] - previous[1]);
        }
        change = {common_cells: count, raw_mean_abs: count ? rawSum / count : null,
                  background_mean_abs: count ? bgSum / count : null};
    }
    state.previous = {index: frame.record_index, values: new Map(keys.map((key, i) =>
        [key, [raw.levels[i], bg.levels[i]]]))};
    const paint = contrastModel => {
        paintIntensityPpi(spokes, binSize, axisMax, 0, {...options, contrastModel}, true, cells);
        return canvas.toDataURL('image/png').split(',')[1];
    };
    return {
        status: 'compared', reference: state.reference,
        sampled_spokes: cells.length, sampled_cells: keys.length,
        background_applied: Boolean(bgContrast.background),
        raw: raw.metrics, background: bg.metrics, change_from_previous: change,
        raw_base64: paint(rawContrast), background_base64: paint(bgContrast),
    };
}
