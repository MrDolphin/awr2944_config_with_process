#ifndef AWR2944P_RPF1_WIRE_H
#define AWR2944P_RPF1_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RPF1_MAGIC "RPF1"
#define RPF1_VERSION 1u
#define RPF1_HEADER_BYTES 16u
#define RPF1_RECORD_BYTES 24u
#define RPF1_MAX_BINS 2048u
#define RPF1_MAX_BATCH_SAMPLES 16u
#define RPF1_MAX_PACKET_BYTES 65936u
#define RPF1_MAX_FEED_BYTES 263744u

#define RPF1_SOURCE_UNKNOWN 0u
#define RPF1_ANGLE_ENCODER 1u
#define RPF1_ANGLE_SYNTHETIC 2u
#define RPF1_TIME_DEVICE_MONOTONIC 1u
#define RPF1_TIME_SYNTHETIC_SHARED_HOST 2u

/* 内存描述符。bins 指向 bin_count 个主机字节序数值。 */
typedef struct {
    uint64_t sequence;
    uint64_t acquisition_ns;
    int32_t yaw_millideg;
    uint8_t angle_source;
    uint8_t time_source;
    uint16_t bin_count;
    const uint16_t *bins;
} Rpf1Sample;

bool rpf1_validate_sample(const Rpf1Sample *sample);
uint32_t rpf1_crc32(const uint8_t *data, size_t bytes);

/* 校验失败或容量不足时返回 0，且不写入 dst。输入不得与 dst 重叠。 */
size_t rpf1_encode_batch(uint8_t *dst, size_t capacity,
                         const Rpf1Sample *samples, size_t count);

#endif
