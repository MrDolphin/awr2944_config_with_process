#include "range_1d_coherent.h"

#include <math.h>

double range_1d_coherent_power(const RangeComplex16 rx[RANGE_1D_RX_COUNT],
                               const RangeRxCalibration *calibration)
{
    int64_t re = 0;
    int64_t im = 0;
    for (unsigned r = 0; r < RANGE_1D_RX_COUNT; ++r) {
        RangeComplex16 w = calibration->weight[r];
        re += (int64_t)w.re * rx[r].re - (int64_t)w.im * rx[r].im;
        im += (int64_t)w.re * rx[r].im + (int64_t)w.im * rx[r].re;
    }
    double scaled_re = (double)re / 32768.0;
    double scaled_im = (double)im / 32768.0;
    return scaled_re * scaled_re + scaled_im * scaled_im;
}

void range_1d_max_energy_update(double *peak, const RangeComplex16 *plane,
                                uint16_t bins, const RangeRxCalibration *calibration)
{
    for (uint16_t k = 0; k < bins; ++k) {
        double power = range_1d_coherent_power(plane + k * RANGE_1D_RX_COUNT, calibration);
        if (power > peak[k]) {
            peak[k] = power;
        }
    }
}

uint16_t range_1d_power_to_q9(double power)
{
    if (!(power > 1.0)) {
        return 0;
    }
    double q9 = floor(512.0 * log2(sqrt(power)) + 0.5);
    if (q9 >= UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)q9;
}

void range_1d_quantize_profile(uint16_t *dst, const double *power, uint16_t bins)
{
    for (uint16_t k = 0; k < bins; ++k) {
        dst[k] = range_1d_power_to_q9(power[k]);
    }
}
