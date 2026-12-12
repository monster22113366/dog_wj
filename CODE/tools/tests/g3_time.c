#include <assert.h>
#include <stdio.h>
#include "telemetry.c"

static uint32_t counter;
static unsigned system_count;
static bool full;
static uint8_t quality;
static uint64_t system_stamp;

static uint32_t fixture_cycles(void) { return counter; }
__asm__(".pushsection .rodata.r1_o01,\"a\"\n"
        ".global g_pfnVectors, __flash_resident_end__, _sidata, g3_data_end, g3_data_start\n"
        "g_pfnVectors: .byte 0x5a\n"
        "__flash_resident_end__: .byte 0xff\n"
        "_sidata: g3_data_start: .byte 0xa5\n"
        "g3_data_end:\n.popsection\n");
const uint16_t telemetry_rate[TELEMETRY_GROUP_COUNT]={[0]=10,[1]=25};
const uint16_t telemetry_payload_size[TELEMETRY_GROUP_COUNT]={[0]=1,[1]=1};
const uint8_t telemetry_wire_id[TELEMETRY_GROUP_COUNT]={[1]=1};
void telemetry_snapshot(uint8_t slot,telemetry_values_t *value) { (void)slot;(void)value; }
size_t telemetry_encode(uint8_t slot,const telemetry_values_t *value,uint8_t *out)
{
    (void)slot;(void)value;*out=0;return 1;
}
static bool sink(void *arg,const uint8_t *frame,size_t n)
{
    (void)arg;(void)n;
    if (full) return false;
    if (frame[3]==0) {
        ++system_count;
        quality=telemetry_system.dwt_status;
        system_stamp=0;
        for (unsigned i=0;i<8;++i) system_stamp|=(uint64_t)frame[10+i]<<(8*i);
    }
    return true;
}

int main(void)
{
    assert(!telemetry_register(sink,NULL,NULL,550000000U));
    assert(!telemetry_register(NULL,NULL,fixture_cycles,550000000U));
    assert(telemetry_register(sink,NULL,fixture_cycles,550000000U));
    uint32_t tick=UINT32_MAX-20U;
    counter=UINT32_MAX-1000U;
    telemetry_poll(1,8191,tick);
    tick+=10; counter+=5500000;
    telemetry_poll(1,8191,tick); /* Normal DWT wrap. */
    tick+=10; counter+=3794967000U;
    telemetry_poll(1,8191,tick); /* Anomaly on a release with no due group. */
    assert(!system_count && telemetry.time_break_pending);
    tick+=10; counter+=5500000;
    telemetry_poll(1,8191,tick); /* HAL wrap and recovered timestamp on a non-System frame. */
    assert(telemetry_system.dwt_status==6 && telemetry.time_break_pending);
    full=true;
    for (unsigned i=0;i<6;++i) {
        tick+=10; counter+=5500000;
        telemetry_poll(1,0,tick);
    }
    assert(!system_count && telemetry.time_break_pending && telemetry_system.rtt_drop[0]==1);
    tick+=10; counter+=1000000000U;
    telemetry_poll(1,0,tick);
    full=false;
    for (unsigned i=0;i<9;++i) {
        tick+=10; counter+=5500000;
        telemetry_poll(1,8191,tick);
    }
    assert(system_count==1 && quality==6 && system_stamp==170000 && !telemetry.time_break_pending);
    for (unsigned i=0;i<10;++i) {
        tick+=10; counter+=5500000;
        telemetry_poll(1,8191,tick);
    }
    assert(system_count==2 && quality==1 && system_stamp==270000);
    puts("PASS O01: silent DWT break, wrap, recovery, RTT full, repeated break and successful System latch");
}
