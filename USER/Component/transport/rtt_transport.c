#include "rtt_transport.h"

#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"

static rtt_transport_stats_t stats;

void rtt_transport_init(void)
{
    SEGGER_RTT_Init();
}

bool rtt_transport_write(void *context, const uint8_t *data, size_t size)
{
    (void)context;
    if (size == 0U) {
        return true;
    }
    if (size >= BUFFER_SIZE_UP || !SEGGER_RTT_WriteSkipNoLock(0U, data, (unsigned)size)) {
        ++stats.dropped_frames;
        return false;
    }
    ++stats.sent_frames;
    stats.sent_bytes += (uint32_t)size;
    return true;
}

size_t rtt_transport_read(uint8_t *data, size_t capacity)
{
    if (capacity == 0U) {
        return 0U;
    }
    unsigned count = SEGGER_RTT_ReadNoLock(0U, data, (unsigned)capacity);
    stats.received_bytes += count;
    return count;
}

rtt_transport_stats_t rtt_transport_stats(void)
{
    rtt_transport_stats_t snapshot = stats;
    snapshot.up_free = (uint16_t)SEGGER_RTT_GetAvailWriteSpace(0U);
    return snapshot;
}
