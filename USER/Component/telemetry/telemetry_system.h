#ifndef TELEMETRY_SYSTEM_H
#define TELEMETRY_SYSTEM_H

#include "telemetry_generated.h"

typedef struct {
    /* OpenOCD 读取 attempts[0] 作为采集起点标记。 */
    uint32_t attempts[TELEMETRY_GROUP_COUNT], queue_drop[TELEMETRY_GROUP_COUNT];
    uint32_t rtt_drop[TELEMETRY_GROUP_COUNT], sent[TELEMETRY_GROUP_COUNT];
    uint32_t sample_max_cycles[TELEMETRY_GROUP_COUNT];
    uint8_t queue_peak[TELEMETRY_GROUP_COUNT];
    uint32_t firmware_crc, clock_hz, encode_drop;
    uint64_t schema_tag;
    uint16_t up_free;
    uint8_t version, dwt_status, isr_pending;
} telemetry_system_t;

extern volatile telemetry_system_t telemetry_system;

typedef struct {
    uint64_t schema_tag;
    uint8_t version;
} telemetry_config_t;

typedef struct telemetry telemetry_t;
typedef struct {
    void (*poll)(telemetry_t *self, uint32_t releases, uint16_t up_free, uint32_t now_ms);
} telemetry_ops_t;

struct telemetry {
    const telemetry_ops_t *ops;
    const telemetry_config_t *config;
    /* 指向原 ABI 符号，编码、统计及 SWD 共用这一份数据。 */
    volatile telemetry_system_t *system;
    void *write_context;
    uint16_t phase[TELEMETRY_GROUP_COUNT];
    uint8_t frame[TELEMETRY_FRAME_MAX];
    uint32_t last_cycle, last_ms;
    uint64_t total_cycles;
    bool clock_started, time_break_pending;
};

#endif
