#include "network_transport.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t local[6] = {2, 0, 0, 0, 0, 2};
static const uint8_t peer[6] = {2, 0, 0, 0, 0, 1};
static uint8_t output[1514];
static unsigned length, tx_count, rx_count;
static uint32_t now;
static bool congested;

static uint32_t clock_ms(void) { return now; }

static bool emit(const uint8_t *data, uint16_t size)
{
    if (congested) return false;
    memcpy(output, data, size);
    length = size;
    ++tx_count;
    return true;
}

static void target(const uint8_t *data, uint16_t size)
{
    assert(size == MCU_UDP_TARGET_SIZE && data[0] == 0x53 && data[75] == 0x39);
    ++rx_count;
}

static void write16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

static uint16_t sum16(const uint8_t *data, unsigned count)
{
    unsigned total = 0;
    for (unsigned i = 0; i < count; i += 2)
        total += (unsigned)data[i] * 256 + (i + 1 < count ? data[i + 1] : 0);
    while (total > 0xffff) total = (total & 0xffff) + (total >> 16);
    return (uint16_t)~total;
}

static void header(uint8_t *data, uint16_t type)
{
    memcpy(data, local, 6);
    memcpy(data + 6, peer, 6);
    write16(data + 12, type);
}

static void arp(void)
{
    uint8_t data[42] = {0};
    header(data, 0x806);
    write16(data + 14, 1);
    write16(data + 16, 0x800);
    data[18] = 6; data[19] = 4;
    write16(data + 20, 2);
    memcpy(data + 22, peer, 6);
    memcpy(data + 28, (uint8_t[]){192,168,77,1}, 4);
    memcpy(data + 32, local, 6);
    memcpy(data + 38, (uint8_t[]){192,168,77,2}, 4);
    network_transport_receive(data, sizeof(data));
    network_transport_poll(1);
}

static void ipv4(uint8_t *frame, uint8_t protocol, uint16_t payload)
{
    header(frame, 0x800);
    uint8_t *ip = frame + 14;
    ip[0] = 0x45;
    write16(ip + 2, (uint16_t)(20 + payload));
    ip[8] = 64;
    ip[9] = protocol;
    memcpy(ip + 12, (uint8_t[]){192,168,77,1,192,168,77,2}, 8);
    write16(ip + 10, sum16(ip, 20));
}

int main(void)
{
    assert(network_transport_register(emit, target, clock_ms));
    assert(network_transport_start(local));
    uint8_t state[MCU_UDP_STATE_SIZE] = {0x53,0x4d,0x43,0x31,2,1,149};
    assert(!network_transport_send(state) && tx_count == 0);
    network_transport_poll(1);
    assert(!network_transport_send(state) && output[13] == 6);
    unsigned count = tx_count;
    assert(!network_transport_send(state) && tx_count == count); /* ARP 限速，旧 STATE 未排队。 */
    arp();
    assert(tx_count == count);
    assert(network_transport_send(state));
    assert(length == 14+20+8+169 && output[23] == 17 &&
           memcmp(output+42,state,sizeof(state)) == 0 && memcmp(output,peer,6) == 0);
    congested = true;
    assert(!network_transport_send(state));
    congested = false;

    uint8_t ping[14+20+8+4] = {0};
    ipv4(ping, 1, 12);
    ping[34] = 8; ping[38] = 23; ping[42] = 77;
    write16(ping+36, sum16(ping+34, 12));
    network_transport_receive(ping, sizeof(ping));
    network_transport_poll(1);
    assert(output[23] == 1 && output[34] == 0 && output[42] == 77);

    uint8_t udp[14+20+8+MCU_UDP_TARGET_SIZE] = {0};
    ipv4(udp, 17, (uint16_t)(sizeof(udp)-34));
    write16(udp+34, 50001);
    write16(udp+36, 50000);
    write16(udp+38, (uint16_t)(sizeof(udp)-34));
    udp[42] = 0x53; udp[sizeof(udp)-1] = 0x39;
    for (unsigned i=0; i<128; ++i) network_transport_receive(udp,sizeof(udp));
    network_transport_poll(1);
    assert(rx_count == 1);
    network_transport_receive(udp,sizeof(udp));
    network_transport_poll(0);
    assert(rx_count == 1 && !network_transport_send(state));
    network_transport_poll(2);
    assert(!network_transport_send(state)); /* 新代际清除旧 ARP 与接收帧。 */
    puts("PASS live lwIP NO_SYS: ARP, ICMP echo, UDP, no queued STATE, output backpressure, bounded RX and generation purge");
}
