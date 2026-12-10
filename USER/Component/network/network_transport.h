#ifndef NETWORK_TRANSPORT_H
#define NETWORK_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>
#include "lwip/netif.h"
#include "mcu_udp.h"

enum { NETWORK_FRAME_MAX = 1514 };
typedef bool (*network_emit_fn)(const uint8_t *, uint16_t);
typedef void (*network_target_fn)(const uint8_t *, uint16_t);

typedef struct {
    uint8_t mcu[4], peer[4], subnet[4];
    uint16_t local_port, peer_port;
} network_transport_config_t;

typedef struct network_transport network_transport_t;
typedef struct {
    bool (*start)(network_transport_t *, const uint8_t *);
    void (*receive)(network_transport_t *, const uint8_t *, uint16_t);
    void (*poll)(network_transport_t *, uint32_t);
    bool (*send)(network_transport_t *, const uint8_t *);
} network_transport_ops_t;

struct network_transport {
    const network_transport_ops_t *ops;
    const network_transport_config_t *config;
    struct netif interface;
    struct udp_pcb *udp;
    struct pbuf *rx;
    ip_addr_t peer;
    uint32_t generation, arp_ms;
    bool arp_requested;
    uint8_t mac[6], tx[NETWORK_FRAME_MAX];
};

bool network_transport_register(network_emit_fn emit, network_target_fn target, uint32_t (*clock)(void));
bool network_transport_start(const uint8_t mac[6]);
void network_transport_receive(const uint8_t *frame, uint16_t size);
void network_transport_poll(uint32_t generation);
bool network_transport_send(const uint8_t data[MCU_UDP_STATE_SIZE]);

#endif
