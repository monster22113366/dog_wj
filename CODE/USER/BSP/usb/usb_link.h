#ifndef USB_LINK_H
#define USB_LINK_H
#include <stdbool.h>
#include <stdint.h>

enum { USB_LOSS_RESET = 1, USB_LOSS_UNPLUG, USB_LOSS_SUSPEND, USB_LOSS_CONFIGURATION, USB_LOSS_ALT };

enum {
    USB_BOOT_IDLE, USB_BOOT_WAIT_CLOCK, USB_BOOT_WAIT_DATA, USB_BOOT_CLOCK_ERROR,
    USB_BOOT_SEED_ERROR, USB_BOOT_HISTORY_DISCARDED, USB_BOOT_ZERO, USB_BOOT_READY
};
enum { USB_BOOT_SOURCE_RNG = 1 };

typedef struct {
    uint32_t generation, disconnects, last_loss, last_loss_ms;
    bool connected, configured, link_up, suspended;
    uint32_t boot_restarts;
    uint8_t boot_status, boot_error;
} usb_ecm_status_t;
#endif
