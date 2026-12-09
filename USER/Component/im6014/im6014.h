#ifndef IM6014_H
#define IM6014_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { IM6014_REQUEST_SIZE = 20, IM6014_RESPONSE_SIZE = 26, IM6014_MAX_ID = 14,
       IM6014_TORQUE_COUNTS_PER_NM = 2560 };
typedef enum { IM6014_STOP = 0, IM6014_FOC = 1 } im6014_mode_t;
typedef enum {
    IM6014_OK, IM6014_LENGTH, IM6014_HEADER, IM6014_CRC, IM6014_ID, IM6014_MODE
} im6014_decode_t;

/* All angular quantities and torque are on the rotor side. */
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

typedef enum {
    IM6014_PENDING, IM6014_RECEIVED, IM6014_TIMEOUT, IM6014_IO, IM6014_ABORTED
} im6014_transfer_t;

typedef struct {
    void *context;
    bool (*begin)(void *context, const uint8_t *tx, size_t tx_size, size_t rx_size);
    im6014_transfer_t (*take)(void *context, uint8_t *rx, size_t rx_size, bool *tx_complete);
} im6014_link_t;

/* CRC32/MPEG-2 over little-endian words, each word consumed MSB first. */
uint32_t im6014_crc32(const uint8_t *bytes, size_t words);
bool im6014_encode(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE]);
im6014_decode_t im6014_decode(const uint8_t *frame, size_t length, uint8_t id,
                             im6014_feedback_t *feedback);
bool im6014_write(const im6014_link_t *link, const im6014_command_t *command);
bool im6014_write_limited(const im6014_link_t *link, const im6014_command_t *command, uint16_t max_abs_counts);
im6014_transfer_t im6014_read(const im6014_link_t *link, uint8_t id, im6014_feedback_t *feedback,
                              im6014_decode_t *decode, bool *tx_complete);
#endif
