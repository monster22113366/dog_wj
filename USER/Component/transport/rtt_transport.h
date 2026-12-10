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

typedef struct {
    unsigned channel, up_capacity;
} rtt_transport_config_t;

typedef struct rtt_transport rtt_transport_t;
typedef struct {
    bool (*write)(rtt_transport_t *self, const uint8_t *data, size_t size);
    size_t (*read)(rtt_transport_t *self, uint8_t *data, size_t capacity);
    rtt_transport_stats_t (*stats)(const rtt_transport_t *self);
} rtt_transport_ops_t;

struct rtt_transport {
    const rtt_transport_ops_t *ops;
    const rtt_transport_config_t *config;
    rtt_transport_stats_t stats;
};

/* 在 D2 ECC 初始化后、消费者启动前注册并初始化 RTT 控制块。 */
void rtt_transport_register(void);

/* MCU 每个方向各有一个所有者。写入整帧或丢弃整帧。 */
bool rtt_transport_write(void *context, const uint8_t *data, size_t size);
size_t rtt_transport_read(uint8_t *data, size_t capacity);
rtt_transport_stats_t rtt_transport_stats(void);

#endif
