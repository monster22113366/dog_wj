#ifndef SBUS_H
#define SBUS_H
#include <stdbool.h>
#include <stdint.h>
enum { SBUS_CHANNELS=16, SBUS_FRAME_LEN=25 };
typedef struct {
    uint16_t ch[SBUS_CHANNELS];
    bool ch17, ch18, lost, failsafe;
} sbus_frame_t;
typedef struct {
    uint8_t bytes[SBUS_FRAME_LEN], used;
    uint32_t bad;
} sbus_parser_t;

bool sbus_decode(const uint8_t bytes[SBUS_FRAME_LEN], sbus_frame_t *out);
bool sbus_feed(sbus_parser_t *parser, uint8_t byte, sbus_frame_t *out);
#endif
