#include "telemetry_system.h"
#include "telemetry_wire.h"

#include "dwt.h"

volatile telemetry_system_t telemetry_system __attribute__((section(".dtcm_bss.o01")));
_Static_assert(offsetof(telemetry_system_t, attempts) == 0, "SWD watermark offset");

static telemetry_write_t write_frame;
static void *write_context;
static uint16_t phase[TELEMETRY_GROUP_COUNT];
static uint8_t frame[TELEMETRY_FRAME_MAX];
static uint32_t last_cycle, last_ms;
static uint64_t total_cycles;
static bool clock_started;
static bool time_break_pending;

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

void telemetry_init(telemetry_write_t write, void *context, uint32_t core_hz)
{
    write_frame = write;
    write_context = context;
    telemetry_system.version = 1U;
    telemetry_system.schema_tag = TELEMETRY_SCHEMA_TAG;
    uint32_t crc = crc_span(UINT32_MAX, (uintptr_t)g_pfnVectors,
                            (uintptr_t)__flash_resident_end__);
    uintptr_t data_end = (uintptr_t)_sidata + ((uintptr_t)_edata - (uintptr_t)_sdata);
    telemetry_system.firmware_crc = ~crc_span(crc, (uintptr_t)_sidata, data_end);
    telemetry_system.clock_hz = core_hz;
    telemetry_system.dwt_status = core_hz != 0U ? 1U : 2U;
}

static uint64_t sample_time(uint32_t now_ms)
{
    uint32_t hz = telemetry_system.clock_hz;
    uint32_t cycle = dwt_get_cycles();
    if (hz == 0U) {
        return UINT64_MAX;
    }
    if (!clock_started) {
        clock_started = true;
    } else {
        uint32_t elapsed_ms = now_ms - last_ms;
        uint32_t elapsed_cycles = cycle - last_cycle;
        /* Allow Tick quantization plus preemption between the HAL and DWT reads. */
        uint64_t upper = ((uint64_t)elapsed_ms + 2U) * hz;
        uint64_t lower = (uint64_t)(elapsed_ms > 2U ? elapsed_ms - 2U : 0U) * hz;
        uint64_t measured = (uint64_t)elapsed_cycles * 1000U;
        if (upper > (uint64_t)UINT32_MAX * 1000U || measured > upper || measured < lower) {
            last_cycle = cycle;
            last_ms = now_ms;
            telemetry_system.dwt_status = 6U;
            time_break_pending = true;
            return UINT64_MAX;
        }
        total_cycles += elapsed_cycles;
    }
    last_cycle = cycle;
    last_ms = now_ms;
    telemetry_system.dwt_status = time_break_pending ? 6U : 1U;
    return total_cycles / hz * 1000000U + total_cycles % hz * 1000000U / hz;
}

void telemetry_poll(uint32_t releases, uint16_t up_free, uint32_t now_ms)
{
    uint64_t timestamp = sample_time(now_ms);
    telemetry_system.up_free = up_free;
    for (uint8_t group = 0; group < TELEMETRY_GROUP_COUNT; ++group) {
        uint64_t accumulated = phase[group] + (uint64_t)releases * telemetry_rate[group];
        uint32_t due = (uint32_t)(accumulated / TELEMETRY_OWNER_HZ);
        phase[group] = (uint16_t)(accumulated % TELEMETRY_OWNER_HZ);
        if (due == 0U) {
            continue;
        }

        /* Preserve sequence gaps without producing a burst of stale snapshots. */
        uint32_t sequence = telemetry_system.attempts[group] + due - 1U;
        telemetry_system.attempts[group] = sequence + 1U;
        telemetry_system.queue_drop[group] += due - 1U;
        telemetry_values_t values;
        uint32_t start = dwt_get_cycles();
        telemetry_snapshot(group, &values);
        uint32_t cycles = dwt_elapsed_cycles(start);
        if (cycles > telemetry_system.sample_max_cycles[group]) {
            telemetry_system.sample_max_cycles[group] = cycles;
        }

        uint16_t length = telemetry_payload_size[group];
        uint8_t *payload = wire_header(frame, telemetry_wire_id[group], length, sequence, timestamp);
        if (telemetry_encode(group, &values, payload) != length) {
            ++telemetry_system.encode_drop;
            continue;
        }
        if (write_frame(write_context, frame, wire_finish(frame, length))) {
            ++telemetry_system.sent[group];
            if (group == TELEMETRY_SYSTEM) {
                time_break_pending = false;
            }
        } else {
            ++telemetry_system.rtt_drop[group];
        }
    }
}
