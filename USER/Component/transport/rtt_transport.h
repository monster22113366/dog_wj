#ifndef RTT_TRANSPORT_H
#define RTT_TRANSPORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t sent_frames;
    uint32_t dropped_frames;
    uint32_t sent_bytes;
    uint32_t received_bytes;
    uint16_t up_free;
} rtt_transport_stats_t;

/* Initialize once after D2 ECC initialization, before starting consumers. */
void rtt_transport_init(void);

/* Single MCU actor per direction. A write sends the entire frame or drops it. */
bool rtt_transport_write(void *context, const uint8_t *data, size_t size);
size_t rtt_transport_read(uint8_t *data, size_t capacity);
rtt_transport_stats_t rtt_transport_stats(void);

#endif
