#ifndef AWR2944P_RANGE_1D_COHERENT_H
#define AWR2944P_RANGE_1D_COHERENT_H

#include <stdint.h>

#define RANGE_1D_RX_COUNT 4u

typedef struct {
    int16_t re;
    int16_t im;
} RangeComplex16;

typedef struct {
    RangeComplex16 weight[RANGE_1D_RX_COUNT];
} RangeRxCalibration;

/* rx 为一个距离格、一个慢时间频格的四路复数。Q15 除数为 32768。 */
double range_1d_coherent_power(const RangeComplex16 rx[RANGE_1D_RX_COUNT],
                               const RangeRxCalibration *calibration);

/* 每个剖面开始时将 peak 清零，每次传入一个 [距离格][RX] 频格切片。 */
void range_1d_max_energy_update(double *peak, const RangeComplex16 *plane,
                                uint16_t bins, const RangeRxCalibration *calibration);

/* 输入为幅值平方。保持幅值取对数的 Q9 语义。 */
uint16_t range_1d_power_to_q9(double power);
void range_1d_quantize_profile(uint16_t *dst, const double *power, uint16_t bins);

#endif
