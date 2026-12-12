#ifndef SBUS_UART_H
#define SBUS_UART_H

#include "sbus_stream.h"
#include "usart.h"

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t *dma;
    uint32_t overrun_ms;
} sbus_uart_config_t;

typedef struct sbus_uart sbus_uart_t;
typedef struct {
    size_t (*read)(sbus_uart_t *self, uint8_t data[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms);
    sbus_uart_stats_t (*stats)(const sbus_uart_t *self);
} sbus_uart_ops_t;

struct sbus_uart {
    const sbus_uart_ops_t *ops;
    const sbus_uart_config_t *config;
    void (*notify_owner)(void);
    volatile uint32_t wraps, at_ms, announced, idle_count, half_count, full_count, error_count;
    volatile bool restart;
    uint32_t consumed, last_read, bytes_read, overwritten;
    bool running;
};

/* 注册只绑定唤醒，接收线程首次读取时启动 DMA。 */
bool sbus_uart_register(void (*notify)(void));
size_t sbus_uart_read(uint8_t bytes[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms);
sbus_uart_stats_t sbus_uart_stats(void);
/* 公共 HAL UART 错误回调的 UART5 分支。 */
void sbus_uart_error(void);

#endif
