#ifndef NETWORK_SNAPSHOT_H
#define NETWORK_SNAPSHOT_H
#include <stdint.h>

typedef struct {
    uint32_t usb_disconnect_count, usb_generation, usb_last_loss, usb_last_loss_ms;
    uint32_t udp_rx_count, udp_tx_count, udp_tx_drop, target_accept_count, target_reject_count;
    uint32_t target_timeout_count, last_target_age_ms, host_session_id, ack_target_seq;
    uint32_t network_stop_count, last_stop_reason, last_stop_time_ms, last_stop_epoch, retired_session_id;
    uint32_t boot_id, boot_restarts;
    uint8_t boot_source, boot_status, boot_error;
    uint8_t usb_connected, usb_configured, link_up, network_enabled, last_reject, startup_failed, mcu_mode;
} app_network_snapshot_t;
#endif
