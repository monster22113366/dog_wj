#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { RS485_BUS_COUNT = 2, RS485_BUFFER_SIZE = 32 };
typedef struct rs485_bus rs485_bus_t;
typedef enum {
    RS485_PENDING, RS485_RECEIVED, RS485_TIMEOUT, RS485_IO, RS485_CANCELLED
} rs485_result_t;
typedef enum { RS485_IDLE, RS485_ACTIVE, RS485_ABORTING, RS485_WAIT_TC, RS485_QUIET, RS485_LOCKED } rs485_status_t;

/* One thread owns both buses. The notification runs in an IRQ or the owner. */
void rs485_init(void (*notify)(void), uint32_t (*clock_ms)(void));
rs485_bus_t *rs485_bus(unsigned index);
bool rs485_ready(rs485_bus_t *bus);
bool rs485_begin(rs485_bus_t *bus, const uint8_t *tx, size_t tx_size, size_t rx_size);
rs485_result_t rs485_take(rs485_bus_t *bus, uint8_t *rx, size_t rx_size, bool *tx_complete);
void rs485_cancel(rs485_bus_t *bus);
void rs485_reject_response(rs485_bus_t *bus);
rs485_status_t rs485_status(const rs485_bus_t *bus);
uint32_t rs485_rx_ms(const rs485_bus_t *bus);

#endif
