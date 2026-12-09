#ifndef SBUS_UART_H
#define SBUS_UART_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { SBUS_UART_CAPACITY=128 };
typedef struct {
    uint32_t bytes, idle, half, full, errors, overwritten;
} sbus_uart_stats_t;

void sbus_uart_init(void (*notify)(void));
size_t sbus_uart_read(uint8_t bytes[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms);
sbus_uart_stats_t sbus_uart_stats(void);
/* Called from the common HAL UART error callback. */
void sbus_uart_error(void);
#endif
