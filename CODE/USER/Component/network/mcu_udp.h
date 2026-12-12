#ifndef MCU_UDP_H
#define MCU_UDP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    MCU_UDP_VERSION = 2, MCU_UDP_STATE = 1, MCU_UDP_TARGET = 2,
    MCU_UDP_HEADER = 20, MCU_UDP_STATE_SIZE = 169, MCU_UDP_TARGET_SIZE = 76,
    MCU_UDP_AXIS_COUNT = 12, MCU_UDP_JOINT_MASK = 0xfff,
    MCU_UDP_LOCAL_PORT = 50000, MCU_UDP_PEER_PORT = 50001,
    MCU_UDP_STATE_MS = 4, MCU_UDP_REFERENCE_MS = 40, MCU_UDP_COMMAND_MS = 60
};

typedef enum {
    MCU_DISABLED, MCU_RISING, MCU_READY, MCU_POLICY, MCU_STOPPING, MCU_FAULT
} mcu_wire_mode_t;

typedef enum {
    MCU_REQ_DISABLE, MCU_REQ_STAND, MCU_REQ_POLICY, MCU_REQ_CROUCH
} mcu_wire_request_t;

typedef struct {
    uint32_t seq, boot_id, session_id;
} mcu_udp_header_t;

typedef struct {
    mcu_udp_header_t header;
    uint64_t sample_time_us;
    uint32_t max_sensor_age_us, ack_target_seq, fault_bits;
    uint16_t joint_valid_mask;
    uint8_t imu_valid, mode;
    float q[MCU_UDP_AXIS_COUNT], dq[MCU_UDP_AXIS_COUNT];
    float omega[3], gravity[3];
    uint8_t remote_mode;
    float vx_ref;
} mcu_udp_state_t;

typedef struct {
    mcu_udp_header_t header;
    uint32_t state_seq_used;
    uint8_t mode;
    float q[MCU_UDP_AXIS_COUNT];
} mcu_udp_target_t;

bool mcu_udp_decode_target(const uint8_t *data, size_t size, mcu_udp_target_t *target);
void mcu_udp_encode_state(uint8_t data[MCU_UDP_STATE_SIZE], const mcu_udp_state_t *state);
bool mcu_udp_newer(uint32_t seq, uint32_t last);
uint32_t mcu_udp_next(uint32_t seq);

#endif
