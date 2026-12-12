#ifndef SBUS_STREAM_H
#define SBUS_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { SBUS_UART_CAPACITY=128 };
typedef struct {
    uint32_t bytes, idle, half, full, errors, overwritten;
} sbus_uart_stats_t;

#endif
