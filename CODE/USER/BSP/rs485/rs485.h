#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "usart.h"
#include "wire_transfer.h"

enum { RS485_BUS_COUNT = 2, RS485_BUFFER_SIZE = 32 };

typedef struct {
    uint8_t tx[RS485_BUFFER_SIZE], rx[RS485_BUFFER_SIZE];
} rs485_dma_t;

typedef struct {
    UART_HandleTypeDef *uart;
    rs485_dma_t *dma;
} rs485_channel_config_t;

typedef struct {
    rs485_channel_config_t channel[RS485_BUS_COUNT];
    uint32_t timeout_us, quiet_us, abort_us, tc_us;
} rs485_config_t;

typedef struct {
    wire_status_t state;
    wire_result_t result;
    uint32_t since;
    volatile uint32_t events, tx_stamp, rx_stamp, rx_ms;
    size_t rx_size;
    bool tx_complete;
} rs485_transaction_t;

typedef struct rs485 rs485_t;
typedef struct {
    bool (*ready)(rs485_t *self, unsigned channel);
    bool (*begin)(rs485_t *self, unsigned channel, const uint8_t *tx, size_t tx_size, size_t rx_size);
    wire_result_t (*take)(rs485_t *self, unsigned channel, uint8_t *rx, size_t rx_size, bool *tx_complete);
    void (*cancel)(rs485_t *self, unsigned channel);
    void (*reject_response)(rs485_t *self, unsigned channel);
    wire_status_t (*status)(const rs485_t *self, unsigned channel);
    uint32_t (*rx_ms)(const rs485_t *self, unsigned channel);
} rs485_ops_t;

struct rs485 {
    const rs485_ops_t *ops;
    const rs485_config_t *config;
    rs485_transaction_t bus[RS485_BUS_COUNT];
    void (*notify_owner)(void);
    uint32_t (*receive_clock)(void);
    uint32_t timeout_cycles, quiet_cycles, abort_cycles, tc_cycles;
};

/* 单个线程管理两个通道。通知来自中断或总线线程。 */
bool rs485_register(void (*notify)(void), uint32_t (*clock_ms)(void));
bool rs485_ready(unsigned channel);
bool rs485_begin(unsigned channel, const uint8_t *tx, size_t tx_size, size_t rx_size);
wire_result_t rs485_take(unsigned channel, uint8_t *rx, size_t rx_size, bool *tx_complete);
void rs485_cancel(unsigned channel);
void rs485_reject_response(unsigned channel);
wire_status_t rs485_status(unsigned channel);
uint32_t rs485_rx_ms(unsigned channel);

void rs485_uart_error(UART_HandleTypeDef *uart);

#endif
