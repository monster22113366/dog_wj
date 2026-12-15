#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"
#include "app_periodic.h"
#include "app_observer.h"
#include "dwt.h"
#include "app_motor.h"
#include "app_attitude.h"
#include "app_remote.h"

app_motor_observation_t app_motor_observation;
app_attitude_snapshot_t app_attitude_o01;
app_remote_snapshot_t app_remote_o01;
app_control_snapshot_t app_control_o01;
#include "rtt_transport.h"
#include "telemetry_system.h"

/* Deterministic host Flash spans for the firmware identity routine. */
__asm__(".pushsection .rodata.g1_test, \"a\"\n"
        ".global g_pfnVectors, __flash_resident_end__, _sidata, g1_data_end, g1_data_start\n"
        "g_pfnVectors: .ascii \"G1-test\"\n"
        "__flash_resident_end__: .byte 0xff\n"
        "_sidata: g1_data_start: .ascii \"data\"\n"
        "g1_data_end:\n"
        ".popsection\n");

volatile app_runtime_stats_t app_runtime_stats;
static uint32_t cycles;

uint32_t dwt_get_cycles(void) { return cycles; }
uint32_t dwt_elapsed_cycles(uint32_t start) { return cycles - start; }

static void periodic_test(void)
{
    uint32_t deadline = UINT32_MAX - 1U;
    assert(app_periodic_due(deadline - 1U, &deadline, 2U) == 0U);
    assert(app_periodic_due(deadline, &deadline, 2U) == 1U && deadline == 0U);
    assert(app_periodic_due(5U, &deadline, 2U) == 3U && deadline == 6U);
    assert(app_periodic_due(6U, &deadline, 2U) == 1U && deadline == 8U);
    assert(app_periodic_due(7U, &deadline, 2U) == 0U);
    assert(app_periodic_due(17U, &deadline, 2U) == 5U && deadline == 18U);

    deadline = UINT32_MAX - 3U;
    assert(app_periodic_due(26U, &deadline, 10U) == 4U && deadline == 36U);
    assert(app_periodic_due(35U, &deadline, 10U) == 0U && deadline == 36U);
}

static uint8_t test_buffer[BUFFER_SIZE_UP];

static void transport_test(void)
{
    rtt_transport_register();
    assert(strcmp(_SEGGER_RTT.acID, "SEGGER RTT") == 0);
    assert(rtt_transport_stats().up_free == BUFFER_SIZE_UP - 1U);
    assert(((uintptr_t)&_SEGGER_RTT & 31U) == 0U);
    assert(((uintptr_t)_SEGGER_RTT.aUp[0].pBuffer & 31U) == 0U);
    assert(((uintptr_t)_SEGGER_RTT.aDown[0].pBuffer & 31U) == 0U);
    assert(rtt_transport_write(NULL, NULL, 0U));
    assert(!rtt_transport_write(NULL, test_buffer, BUFFER_SIZE_UP));
    assert(rtt_transport_write(NULL, test_buffer, BUFFER_SIZE_UP - 2U));
    const uint8_t edge[] = { 0xA5, 0x5A, 0xAB };
    uint32_t write_index = _SEGGER_RTT.aUp[0].WrOff;
    assert(!rtt_transport_write(NULL, edge, sizeof(edge)));
    assert(_SEGGER_RTT.aUp[0].WrOff == write_index);
    assert(SEGGER_RTT_ReadUpBufferNoLock(0, test_buffer, sizeof(test_buffer)) == BUFFER_SIZE_UP - 2U);
    assert(rtt_transport_write(NULL, edge, sizeof(edge)));
    assert(SEGGER_RTT_ReadUpBufferNoLock(0, test_buffer, sizeof(test_buffer)) == sizeof(edge));
    assert(memcmp(test_buffer, edge, sizeof(edge)) == 0);

    assert(rtt_transport_read(test_buffer, 0) == 0U);
    assert(rtt_transport_read(test_buffer, sizeof(test_buffer)) == 0U);
    assert(SEGGER_RTT_WriteDownBufferNoLock(0, edge, sizeof(edge)) == sizeof(edge));
    assert(rtt_transport_read(test_buffer, 1) == 1U && test_buffer[0] == edge[0]);
    assert(rtt_transport_read(test_buffer, sizeof(test_buffer)) == 2U);
    assert(memcmp(test_buffer, edge + 1, 2) == 0);
    assert(rtt_transport_stats().dropped_frames == 2U);
    assert(rtt_transport_stats().sent_frames == 2U);
    assert(rtt_transport_stats().received_bytes == sizeof(edge));
}

static void save_up(FILE *output)
{
    unsigned count = SEGGER_RTT_ReadUpBufferNoLock(0, test_buffer, sizeof(test_buffer));
    assert(fwrite(test_buffer, 1, count, output) == count);
}

static void telemetry_test(FILE *output)
{
    uint32_t ms = 0U;
    cycles = UINT32_MAX - 5000000U;
    assert(telemetry_register(rtt_transport_write, NULL, dwt_get_cycles, 550000000U));
    app_runtime_stats.core_hz = 550000000U;
    app_runtime_stats.started = 1U;
    for (unsigned i = 0; i < 40U; ++i) {
        cycles += 5500000U;
        ms += 10U;
        app_runtime_stats.fast_runs += 5U;
        app_runtime_stats.rtos_tick = ms;
        telemetry_poll(1, rtt_transport_stats().up_free, ms);
        save_up(output);
    }
    assert(telemetry_system.sent[0] == 4U && telemetry_system.sent[1] == 10U);

    /* Simulate a disconnected host with no space available. */
    assert(rtt_transport_write(NULL, test_buffer, BUFFER_SIZE_UP - 1U));
    cycles += 110000000U;
    ms += 200U;
    telemetry_poll(20U, 0U, ms);
    assert(telemetry_system.rtt_drop[0] == 1U && telemetry_system.rtt_drop[1] == 1U);
    assert(telemetry_system.queue_drop[0] == 1U && telemetry_system.queue_drop[1] == 4U);
    assert(SEGGER_RTT_ReadUpBufferNoLock(0, test_buffer, sizeof(test_buffer)) == BUFFER_SIZE_UP - 1U);

    cycles += 55000000U;
    ms += 100U;
    telemetry_poll(10U, rtt_transport_stats().up_free, ms);
    save_up(output);
    assert(telemetry_system.sent[0] == 5U && telemetry_system.sent[1] == 11U);

    /* Dot reset reproduction: a forged 6,899,940 us advance after 10 ms. */
    cycles += 3794967000U;
    ms += 10U;
    telemetry_poll(10U, rtt_transport_stats().up_free, ms);
    save_up(output);
    assert(telemetry_system.dwt_status == 6U);

    cycles += 5500000U;
    ms += 10U;
    telemetry_poll(10U, rtt_transport_stats().up_free, ms);
    save_up(output);
    assert(telemetry_system.dwt_status == 1U);

    cycles += 1U;
    ms += 8000U;
    telemetry_poll(10U, rtt_transport_stats().up_free, ms);
    save_up(output);
    assert(telemetry_system.dwt_status == 6U);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    periodic_test();
    transport_test();
    FILE *output = fopen(argv[1], "wb");
    assert(output != NULL);
    telemetry_test(output);
    assert(fclose(output) == 0);
    puts("PASS: absolute deadlines, tick wrap and overruns, RTT alignment, full/no-host, wrap, downlink, O01 encoder");
    return 0;
}
