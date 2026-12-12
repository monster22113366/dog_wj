#ifndef G4_FAKE_TUSB_H
#define G4_FAKE_TUSB_H
#include <stdbool.h>
#include <stdint.h>
typedef struct { bool vbus_sensing; } tud_configure_dwc2_t;
typedef struct { unsigned role, speed; } tusb_rhport_init_t;
#define CFG_TUD_CONFIGURE_DWC2_DEFAULT {true}
#define TUD_CFGID_DWC2 1
#define TUSB_ROLE_DEVICE 1
#define TUSB_SPEED_FULL 2
#define CFG_TUD_NET_MTU 1514
bool tud_configure(unsigned, unsigned, const tud_configure_dwc2_t *);
bool tusb_init(unsigned, const tusb_rhport_init_t *);
void tud_task_ext(unsigned, bool);
bool tud_task_event_ready(void);
bool tud_connected(void);
bool tud_mounted(void);
bool tud_suspended(void);
bool tud_ready(void);
void tud_network_recv_renew(void);
bool tud_network_can_xmit(uint16_t);
bool tud_ecm_xmit_checked(void *, uint16_t);
void tud_int_handler(unsigned);
extern uint8_t tud_network_mac_address[6];
#endif
