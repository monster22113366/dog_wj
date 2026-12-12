#include "telemetry_system.h"
#include "telemetry_wire.h"

volatile telemetry_system_t telemetry_system __attribute__((section(".dtcm_bss.o01")));
_Static_assert(offsetof(telemetry_system_t, attempts) == 0, "SWD watermark offset");

static const telemetry_config_t telemetry_config = {
    .schema_tag = TELEMETRY_SCHEMA_TAG,
    .version = 1U,
};
static telemetry_t telemetry;

static telemetry_write_t lower_write;
static uint32_t (*lower_cycles)(void);

extern const uint8_t g_pfnVectors[], __flash_resident_end__[];
extern const uint8_t _sidata[], _sdata[], _edata[];

static uint32_t crc_span(uint32_t crc, uintptr_t start, uintptr_t end)
{
    for (uintptr_t address = start; address < end; ++address) {
        crc ^= *(const uint8_t *)address;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
        }
    }
    return crc;
}

static uint64_t sample_time(telemetry_t *self, uint32_t now_ms)
{
    volatile telemetry_system_t *system = self->system;
    uint32_t hz = system->clock_hz;
    uint32_t cycle = lower_cycles();
    if (hz == 0U) {
        return UINT64_MAX;
    }
    if (!self->clock_started) {
        self->clock_started = true;
    } else {
        uint32_t elapsed_ms = now_ms - self->last_ms;
        uint32_t elapsed_cycles = cycle - self->last_cycle;
        /* 容许 Tick 量化及读取 HAL Tick 和 DWT 之间的抢占。 */
        uint64_t upper = ((uint64_t)elapsed_ms + 2U) * hz;
        uint64_t lower = (uint64_t)(elapsed_ms > 2U ? elapsed_ms - 2U : 0U) * hz;
        uint64_t measured = (uint64_t)elapsed_cycles * 1000U;
        if (upper > (uint64_t)UINT32_MAX * 1000U || measured > upper || measured < lower) {
            self->last_cycle = cycle;
            self->last_ms = now_ms;
            system->dwt_status = 6U;
            self->time_break_pending = true;
            return UINT64_MAX;
        }
        self->total_cycles += elapsed_cycles;
    }
    self->last_cycle = cycle;
    self->last_ms = now_ms;
    system->dwt_status = self->time_break_pending ? 6U : 1U;
    return self->total_cycles / hz * 1000000U + self->total_cycles % hz * 1000000U / hz;
}

static void poll(telemetry_t *self, uint32_t releases, uint16_t up_free, uint32_t now_ms)
{
    volatile telemetry_system_t *system = self->system;
    uint64_t timestamp = sample_time(self, now_ms);
    system->up_free = up_free;
    for (uint8_t group = 0; group < TELEMETRY_GROUP_COUNT; ++group) {
        uint64_t accumulated = self->phase[group] + (uint64_t)releases * telemetry_rate[group];
        uint32_t due = (uint32_t)(accumulated / TELEMETRY_OWNER_HZ);
        self->phase[group] = (uint16_t)(accumulated % TELEMETRY_OWNER_HZ);
        if (due == 0U) {
            continue;
        }

        /* 保留序号缺口，跳过积压的旧快照。 */
        uint32_t sequence = system->attempts[group] + due - 1U;
        system->attempts[group] = sequence + 1U;
        system->queue_drop[group] += due - 1U;
        telemetry_values_t values;
        uint32_t start = lower_cycles();
        telemetry_snapshot(group, &values);
        uint32_t cycles = lower_cycles() - start;
        if (cycles > system->sample_max_cycles[group]) {
            system->sample_max_cycles[group] = cycles;
        }

        uint16_t length = telemetry_payload_size[group];
        uint8_t *payload = wire_header(self->frame, telemetry_wire_id[group], length, sequence, timestamp);
        if (telemetry_encode(group, &values, payload) != length) {
            ++system->encode_drop;
            continue;
        }
        if (lower_write(self->write_context, self->frame, wire_finish(self->frame, length))) {
            ++system->sent[group];
            if (group == TELEMETRY_SYSTEM) {
                self->time_break_pending = false;
            }
        } else {
            ++system->rtt_drop[group];
        }
    }
}

static const telemetry_ops_t telemetry_ops = { .poll = poll };

bool telemetry_register(telemetry_write_t write, void *context, uint32_t (*cycles)(void), uint32_t core_hz)
{
    if (!write || !cycles) return false;
    telemetry.ops = &telemetry_ops;
    telemetry.config = &telemetry_config;
    telemetry.system = &telemetry_system;
    lower_write = write;
    lower_cycles = cycles;
    telemetry.write_context = context;
    volatile telemetry_system_t *system = telemetry.system;
    system->version = telemetry.config->version;
    system->schema_tag = telemetry.config->schema_tag;
    uint32_t crc = crc_span(UINT32_MAX, (uintptr_t)g_pfnVectors,
                            (uintptr_t)__flash_resident_end__);
    uintptr_t data_end = (uintptr_t)_sidata + ((uintptr_t)_edata - (uintptr_t)_sdata);
    system->firmware_crc = ~crc_span(crc, (uintptr_t)_sidata, data_end);
    system->clock_hz = core_hz;
    system->dwt_status = core_hz != 0U ? 1U : 2U;
    return true;
}

void telemetry_poll(uint32_t releases, uint16_t up_free, uint32_t now_ms)
{
    telemetry.ops->poll(&telemetry, releases, up_free, now_ms);
}
