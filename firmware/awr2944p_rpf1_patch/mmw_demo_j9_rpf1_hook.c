#include "rpf1_wire.h"

#include <string.h>

struct netconn;
#ifdef RPF1_WITH_LWIP
#include "lwip/api.h"
#endif

#define PROFILE_BINS 512u
#define BATCH_SAMPLES 8u
#define PACKET_BYTES (RPF1_HEADER_BYTES + BATCH_SAMPLES * (RPF1_RECORD_BYTES + 2u * PROFILE_BINS))
#define BATCH_WAIT_NS UINT64_C(20000000)
#define SEND_WAIT_NS UINT64_C(100000000)
#define NS_PER_SECOND UINT64_C(1000000000)

/* TI 工程将 .rpf1_l3 映射到 L3。各缓冲区由网络任务独占。 */
#if defined(__TI_COMPILER_VERSION__) || defined(__ti_version__)
#define RPF1_L3 __attribute__((section(".rpf1_l3"), aligned(128)))
#else
#define RPF1_L3
#endif

static RPF1_L3 uint16_t batch_bins[BATCH_SAMPLES][PROFILE_BINS];
static RPF1_L3 uint8_t packet[PACKET_BYTES];
static Rpf1Sample samples[BATCH_SAMPLES];
static size_t sample_count;
static size_t packet_bytes;
static size_t sent_bytes;
static uint64_t send_started_ns;
static uint64_t dropped_profiles;
static size_t packet_samples;

/* CLI 包装器传入含命令名的 argv。返回 0/1/2 为新配置，-1 为拒绝。 */
int rpf1_stream_cfg(int argc, char *argv[], bool sensor_started)
{
    if (argc != 2 || sensor_started || argv == NULL || argv[1] == NULL) {
        return -1;
    }
    if (strcmp(argv[1], "0") == 0) {
        return 0;
    }
    if (strcmp(argv[1], "1") == 0) {
        return 1;
    }
    if (strcmp(argv[1], "2") == 0) {
        return 2;
    }
    return -1;
}

/* TI 适配器提供原子扩展的 RTI tick 和经核对的计数频率。 */
bool rpf1_rti_ticks_to_ns(uint64_t ticks, uint32_t tick_hz, uint64_t *ns)
{
    if (tick_hz == 0 || ns == NULL) {
        return false;
    }
    uint64_t seconds = ticks / tick_hz;
    uint64_t remainder = ticks % tick_hz;
    uint64_t fraction_ns = remainder * NS_PER_SECOND / tick_hz;
    if (seconds > (UINT64_MAX - fraction_ns) / NS_PER_SECOND) {
        return false;
    }
    *ns = seconds * NS_PER_SECOND + fraction_ns;
    return true;
}

/* 网络任务复制共享 L3 槽的数据后即可归还该槽。 */
bool rpf1_stream_push(uint64_t sequence, uint64_t acquisition_ns,
                      const uint16_t *bins, uint16_t bin_count)
{
    if (bins == NULL || bin_count == 0 || bin_count > PROFILE_BINS || sample_count == BATCH_SAMPLES) {
        ++dropped_profiles;
        return false;
    }
    uint16_t *copy = batch_bins[sample_count];
    memcpy(copy, bins, (size_t)bin_count * sizeof(*copy));
    samples[sample_count++] = (Rpf1Sample){
        .sequence = sequence,
        .acquisition_ns = acquisition_ns,
        .yaw_millideg = -1,
        .angle_source = RPF1_SOURCE_UNKNOWN,
        .time_source = RPF1_TIME_DEVICE_MONOTONIC,
        .bin_count = bin_count,
        .bins = copy,
    };
    return true;
}

/* 旧 TCP 连接关闭后清空在途批次，防止新连接从批次中间开始。 */
void rpf1_stream_disconnect(void)
{
    dropped_profiles += sample_count + packet_samples;
    sample_count = 0;
    packet_samples = 0;
    packet_bytes = 0;
    sent_bytes = 0;
}

uint64_t rpf1_stream_dropped_profiles(void)
{
    return dropped_profiles;
}

/* 仅网络任务调用。返回 -1 时由调用方关闭连接并清空状态。 */
int rpf1_stream_poll(struct netconn *conn, uint64_t now_ns)
{
    if (conn == NULL) {
        rpf1_stream_disconnect();
        return 0;
    }
    if (packet_bytes == 0 && sample_count != 0 &&
        (sample_count == BATCH_SAMPLES ||
         (now_ns >= samples[0].acquisition_ns &&
          now_ns - samples[0].acquisition_ns >= BATCH_WAIT_NS))) {
        packet_bytes = rpf1_encode_batch(packet, sizeof(packet), samples, sample_count);
        if (packet_bytes == 0) {
            return -1;
        }
        packet_samples = sample_count;
        sample_count = 0;
        sent_bytes = 0;
        send_started_ns = now_ns;
    }
    if (packet_bytes == 0) {
        return 0;
    }
    if (now_ns < send_started_ns || now_ns - send_started_ns >= SEND_WAIT_NS) {
        return -1;
    }

#ifdef RPF1_WITH_LWIP
    size_t written = 0;
    size_t remaining = packet_bytes - sent_bytes;
    err_t status = netconn_write_partly(conn, packet + sent_bytes, remaining,
                                       NETCONN_COPY | NETCONN_DONTBLOCK, &written);
    if (written > remaining || (status != ERR_OK && status != ERR_WOULDBLOCK && status != ERR_MEM)) {
        return -1;
    }
    sent_bytes += written;
    if (sent_bytes == packet_bytes) {
        packet_samples = 0;
        packet_bytes = 0;
        sent_bytes = 0;
    }
    return 0;
#else
    return -1;
#endif
}
