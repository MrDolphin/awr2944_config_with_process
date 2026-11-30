#include "rpf1_wire.h"

static void write_u16le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static void write_u32le(uint8_t *dst, uint32_t value)
{
    write_u16le(dst, (uint16_t)value);
    write_u16le(dst + 2, (uint16_t)(value >> 16));
}

static void write_u64le(uint8_t *dst, uint64_t value)
{
    write_u32le(dst, (uint32_t)value);
    write_u32le(dst + 4, (uint32_t)(value >> 32));
}

uint32_t rpf1_crc32(const uint8_t *data, size_t bytes)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < bytes; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            uint32_t mask = (uint32_t)0 - (crc & 1u);
            crc = (crc >> 1) ^ (UINT32_C(0xEDB88320) & mask);
        }
    }
    return crc ^ UINT32_MAX;
}

bool rpf1_validate_sample(const Rpf1Sample *sample)
{
    if (sample == NULL || sample->bins == NULL ||
        sample->bin_count == 0 || sample->bin_count > RPF1_MAX_BINS) {
        return false;
    }
    bool angle_ok = (sample->angle_source == RPF1_SOURCE_UNKNOWN &&
                     sample->yaw_millideg == -1) ||
                    ((sample->angle_source == RPF1_ANGLE_ENCODER ||
                      sample->angle_source == RPF1_ANGLE_SYNTHETIC) &&
                     sample->yaw_millideg >= 0 && sample->yaw_millideg < 360000);
    bool time_ok = sample->time_source == RPF1_TIME_DEVICE_MONOTONIC ||
                   sample->time_source == RPF1_TIME_SYNTHETIC_SHARED_HOST ||
                   (sample->time_source == RPF1_SOURCE_UNKNOWN && sample->acquisition_ns == 0);
    return angle_ok && time_ok;
}

size_t rpf1_encode_batch(uint8_t *dst, size_t capacity,
                         const Rpf1Sample *samples, size_t count)
{
    if (dst == NULL || samples == NULL || count == 0 || count > RPF1_MAX_BATCH_SAMPLES) {
        return 0;
    }

    size_t packet_bytes = RPF1_HEADER_BYTES;
    for (size_t i = 0; i < count; ++i) {
        if (!rpf1_validate_sample(&samples[i])) {
            return 0;
        }
        packet_bytes += RPF1_RECORD_BYTES + 2u * samples[i].bin_count;
    }
    if (capacity < packet_bytes) {
        return 0;
    }

    uint8_t *body = dst + RPF1_HEADER_BYTES;
    uint8_t *record = body;
    for (size_t i = 0; i < count; ++i) {
        const Rpf1Sample *sample = &samples[i];
        write_u64le(record, sample->sequence);
        write_u64le(record + 8, sample->acquisition_ns);
        write_u32le(record + 16, (uint32_t)sample->yaw_millideg);
        record[20] = sample->angle_source;
        record[21] = sample->time_source;
        write_u16le(record + 22, sample->bin_count);
        record += RPF1_RECORD_BYTES;
        for (uint16_t bin = 0; bin < sample->bin_count; ++bin) {
            write_u16le(record, sample->bins[bin]);
            record += 2;
        }
    }

    for (size_t i = 0; i < sizeof(RPF1_MAGIC) - 1; ++i) {
        dst[i] = (uint8_t)RPF1_MAGIC[i];
    }
    dst[4] = RPF1_VERSION;
    dst[5] = 0;
    write_u16le(dst + 6, (uint16_t)count);
    size_t body_bytes = packet_bytes - RPF1_HEADER_BYTES;
    write_u32le(dst + 8, (uint32_t)body_bytes);
    write_u32le(dst + 12, rpf1_crc32(body, body_bytes));
    return packet_bytes;
}
