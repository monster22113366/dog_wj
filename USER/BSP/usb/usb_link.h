#ifndef USB_LINK_H
#define USB_LINK_H
#include <stdbool.h>
#include <stdint.h>

enum { USB_LOSS_RESET = 1, USB_LOSS_UNPLUG, USB_LOSS_SUSPEND, USB_LOSS_CONFIGURATION, USB_LOSS_ALT };

typedef struct {
    uint32_t generation, disconnects, last_loss, last_loss_ms;
    bool connected, configured, link_up, suspended;
} usb_ecm_status_t;
#endif
