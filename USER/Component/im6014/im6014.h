#ifndef IM6014_H
#define IM6014_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "wire_transfer.h"

enum { IM6014_REQUEST_SIZE = 20, IM6014_RESPONSE_SIZE = 26, IM6014_MAX_ID = 14,
       IM6014_TORQUE_COUNTS_PER_NM = 2560 };
typedef enum { IM6014_STOP = 0, IM6014_FOC = 1 } im6014_mode_t;
typedef enum {
    IM6014_OK, IM6014_LENGTH, IM6014_HEADER, IM6014_CRC, IM6014_ID, IM6014_MODE
} im6014_decode_t;

/* 角度、角速度和力矩均以转子侧为准。 */
typedef struct {
    uint8_t id;
    im6014_mode_t mode;
    bool watchdog;
    float torque, velocity, position, kp, kd;
} im6014_command_t;

typedef struct {
    im6014_mode_t mode;
    bool watchdog;
    int16_t driver_c, winding_c;
    float voltage, torque, velocity, position;
    uint32_t fault;
    uint8_t warning;
} im6014_feedback_t;

typedef bool (*im6014_wire_begin_fn)(unsigned, const uint8_t *, size_t, size_t);
typedef wire_result_t (*im6014_wire_take_fn)(unsigned, uint8_t *, size_t, bool *);
typedef void (*im6014_wire_action_fn)(unsigned);
typedef bool (*im6014_wire_ready_fn)(unsigned);
typedef wire_status_t (*im6014_wire_status_fn)(unsigned);
typedef uint32_t (*im6014_wire_rx_ms_fn)(unsigned);

/* 先由装配层绑定两条通道共用的传输能力。事务状态由 BSP 按通道持有。 */
bool im6014_register(im6014_wire_begin_fn begin, im6014_wire_take_fn take,
                     im6014_wire_action_fn cancel, im6014_wire_action_fn reject,
                     im6014_wire_ready_fn ready, im6014_wire_status_fn status,
                     im6014_wire_rx_ms_fn rx_ms);

uint32_t im6014_crc32(const uint8_t *bytes, size_t words);
bool im6014_encode(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE]);
bool im6014_encode_limited(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE],
                           uint16_t max_abs_counts);
im6014_decode_t im6014_decode(const uint8_t *frame, size_t length, uint8_t id,
                             im6014_feedback_t *feedback);
/* 编码与提交独立，调用方在提交前可保持最终授权的原子性。 */
bool im6014_begin(unsigned channel, const uint8_t frame[IM6014_REQUEST_SIZE]);
wire_result_t im6014_take(unsigned channel, uint8_t id, im6014_feedback_t *feedback,
                          im6014_decode_t *decode, bool *tx_complete, uint32_t *rx_ms);
void im6014_cancel(unsigned channel);
wire_status_t im6014_status(unsigned channel, bool *ready);
#endif
