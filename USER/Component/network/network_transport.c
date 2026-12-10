#include "network_transport.h"

#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/timeouts.h"
#include "lwip/udp.h"
#include "netif/ethernet.h"
#include <string.h>

static network_transport_t transport;
static const network_transport_config_t transport_config = {
    .mcu = {192, 168, 77, 2}, .peer = {192, 168, 77, 1}, .subnet = {255, 255, 255, 0},
    .local_port = MCU_UDP_LOCAL_PORT, .peer_port = MCU_UDP_PEER_PORT,
};
static network_emit_fn lower_emit;
static network_target_fn publish_target;
static uint32_t (*read_clock)(void);

uint32_t sys_now(void) { return read_clock(); }

static err_t emit_ethernet(struct netif *interface, struct pbuf *p)
{
    network_transport_t *self = interface->state;
    if (!self->generation || p->tot_len > sizeof(self->tx) ||
        pbuf_copy_partial(p, self->tx, p->tot_len, 0) != p->tot_len ||
        !lower_emit(self->tx, p->tot_len)) return ERR_WOULDBLOCK;
    return ERR_OK;
}

static err_t init_interface(struct netif *interface)
{
    network_transport_t *self = interface->state;
    interface->name[0] = 'e';
    interface->name[1] = 'c';
    interface->output = etharp_output;
    interface->linkoutput = emit_ethernet;
    interface->mtu = 1500;
    interface->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET;
    interface->hwaddr_len = sizeof(self->mac);
    memcpy(interface->hwaddr, self->mac, sizeof(self->mac));
    return ERR_OK;
}

static void receive_udp(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                        const ip_addr_t *addr, uint16_t port)
{
    (void)pcb;
    network_transport_t *self = arg;
    uint8_t data[MCU_UDP_TARGET_SIZE];
    uint16_t size = p->tot_len;
    bool copied = size == sizeof(data) && pbuf_copy_partial(p, data, size, 0) == size;
    pbuf_free(p);
    if (self->generation && port == self->config->peer_port && ip_addr_cmp(addr, &self->peer)) {
        publish_target(copied ? data : NULL, size);
    }
}

static bool start(network_transport_t *self, const uint8_t *mac)
{
    lwip_init();
    memcpy(self->mac, mac, sizeof(self->mac));
    const uint8_t *mcu = self->config->mcu, *mask = self->config->subnet, *peer = self->config->peer;
    ip4_addr_t address, subnet, gateway;
    IP4_ADDR(&address, mcu[0], mcu[1], mcu[2], mcu[3]);
    IP4_ADDR(&subnet, mask[0], mask[1], mask[2], mask[3]);
    ip4_addr_set_zero(&gateway);
    IP_ADDR4(&self->peer, peer[0], peer[1], peer[2], peer[3]);
    if (!netif_add(&self->interface, &address, &subnet, &gateway, self, init_interface, ethernet_input)) {
        return false;
    }
    netif_set_up(&self->interface);
    self->udp = udp_new_ip_type(IPADDR_TYPE_V4);
    if (!self->udp || udp_bind(self->udp, IP_ADDR_ANY, self->config->local_port) != ERR_OK ||
        udp_connect(self->udp, &self->peer, self->config->peer_port) != ERR_OK) return false;
    udp_bind_netif(self->udp, &self->interface);
    udp_recv(self->udp, receive_udp, self);
    return true;
}

static void receive(network_transport_t *self, const uint8_t *frame, uint16_t size)
{
    if (!self->generation || self->rx || size < 14 || size > NETWORK_FRAME_MAX) return;
    struct pbuf *p = pbuf_alloc(PBUF_RAW, size, PBUF_POOL);
    if (!p) return;
    if (pbuf_take(p, frame, size) != ERR_OK) {
        pbuf_free(p);
        return;
    }
    self->rx = p;
}

static void poll(network_transport_t *self, uint32_t generation)
{
    struct pbuf *p = self->rx;
    self->rx = NULL;
    if (self->generation != generation) {
        if (self->generation) etharp_cleanup_netif(&self->interface);
        self->generation = generation;
        self->arp_requested = false;
        if (generation) netif_set_link_up(&self->interface);
        else netif_set_link_down(&self->interface);
        if (p) pbuf_free(p);
    } else if (p && self->interface.input(p, &self->interface) != ERR_OK) {
        pbuf_free(p);
    }
    sys_check_timeouts();
}

static bool send(network_transport_t *self, const uint8_t *data)
{
    if (!self->generation) return false;
    struct eth_addr *address;
    const ip4_addr_t *cached_ip;
    if (etharp_find_addr(&self->interface, ip_2_ip4(&self->peer), &address, &cached_ip) < 0) {
        /* 只查询 ARP。旧 STATE 不交给 ARP 队列延期发送。 */
        uint32_t now = sys_now();
        if (!self->arp_requested || now - self->arp_ms >= 1000U) {
            self->arp_requested = true;
            self->arp_ms = now;
            etharp_request(&self->interface, ip_2_ip4(&self->peer));
        }
        return false;
    }
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, MCU_UDP_STATE_SIZE, PBUF_RAM);
    if (!p) return false;
    bool sent = pbuf_take(p, data, MCU_UDP_STATE_SIZE) == ERR_OK &&
                udp_sendto_if(self->udp, p, &self->peer, self->config->peer_port, &self->interface) == ERR_OK;
    pbuf_free(p);
    return sent;
}

static const network_transport_ops_t transport_ops = { start, receive, poll, send };

bool network_transport_register(network_emit_fn emit, network_target_fn target, uint32_t (*clock)(void))
{
    if (!emit || !target || !clock) return false;
    transport.ops = &transport_ops;
    transport.config = &transport_config;
    lower_emit = emit;
    publish_target = target;
    read_clock = clock;
    return true;
}

bool network_transport_start(const uint8_t mac[6]) { return transport.ops->start(&transport, mac); }
void network_transport_receive(const uint8_t *frame, uint16_t size) { transport.ops->receive(&transport, frame, size); }
void network_transport_poll(uint32_t generation) { transport.ops->poll(&transport, generation); }
bool network_transport_send(const uint8_t data[MCU_UDP_STATE_SIZE]) { return transport.ops->send(&transport, data); }
