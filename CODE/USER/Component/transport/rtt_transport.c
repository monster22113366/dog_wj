#include "rtt_transport.h"

#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"

static const rtt_transport_config_t rtt_config = {
    .channel = 0U,
    .up_capacity = BUFFER_SIZE_UP,
};
static rtt_transport_t rtt;

static bool ring_write(rtt_transport_t *self, const uint8_t *data, size_t size)
{
    if (size == 0U) {
        return true;
    }
    if (size >= self->config->up_capacity || !SEGGER_RTT_WriteSkipNoLock(self->config->channel, data, (unsigned)size)) {
        ++self->stats.dropped_frames;
        return false;
    }
    ++self->stats.sent_frames;
    self->stats.sent_bytes += (uint32_t)size;
    return true;
}

static size_t ring_read(rtt_transport_t *self, uint8_t *data, size_t capacity)
{
    if (capacity == 0U) {
        return 0U;
    }
    unsigned count = SEGGER_RTT_ReadNoLock(self->config->channel, data, (unsigned)capacity);
    self->stats.received_bytes += count;
    return count;
}

static rtt_transport_stats_t ring_stats(const rtt_transport_t *self)
{
    rtt_transport_stats_t snapshot = self->stats;
    snapshot.up_free = (uint16_t)SEGGER_RTT_GetAvailWriteSpace(self->config->channel);
    return snapshot;
}

static const rtt_transport_ops_t rtt_ops = { .write = ring_write, .read = ring_read, .stats = ring_stats };

void rtt_transport_register(void)
{
    rtt.ops = &rtt_ops;
    rtt.config = &rtt_config;
    SEGGER_RTT_Init();
}

bool rtt_transport_write(void *context, const uint8_t *data, size_t size)
{
    (void)context;
    return rtt.ops->write(&rtt, data, size);
}

size_t rtt_transport_read(uint8_t *data, size_t capacity)
{
    return rtt.ops->read(&rtt, data, capacity);
}

rtt_transport_stats_t rtt_transport_stats(void)
{
    return rtt.ops->stats(&rtt);
}
