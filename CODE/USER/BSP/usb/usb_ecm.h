#ifndef USB_ECM_H
#define USB_ECM_H

#include "usb_link.h"

typedef void (*usb_frame_fn)(const uint8_t *, uint16_t);
typedef void (*usb_link_fn)(uint32_t);

typedef struct {
    uint8_t irq_priority;
} usb_ecm_config_t;

typedef struct usb_ecm usb_ecm_t;
typedef struct {
    bool (*start)(usb_ecm_t *);
    void (*poll)(usb_ecm_t *);
    bool (*send)(usb_ecm_t *, const uint8_t *, uint16_t);
    usb_ecm_status_t (*status)(usb_ecm_t *);
    uint32_t (*nonce)(usb_ecm_t *);
} usb_ecm_ops_t;

struct usb_ecm {
    const usb_ecm_ops_t *ops;
    const usb_ecm_config_t *config;
    usb_ecm_status_t status;
    uint32_t loss_event, rng_since;
    bool rng_started;
    bool alt, renew, loss_latched;
};

bool usb_ecm_register(usb_frame_fn frame, usb_link_fn link);
bool usb_ecm_start(void);
void usb_ecm_poll(void);
bool usb_ecm_send(const uint8_t *frame, uint16_t size);
usb_ecm_status_t usb_ecm_status(void);
uint32_t usb_ecm_nonce(void);
void usb_ecm_device_mac(uint8_t mac[6]);

#endif
