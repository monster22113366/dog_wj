#include "sbus_uart.h"

_Alignas(32) static uint8_t sbus_dma[SBUS_UART_CAPACITY] __attribute__((section(".dma_buffer.sbus")));
static const sbus_uart_config_t sbus_uart_config = {
    .uart = &huart5,
    .dma = sbus_dma,
    .overrun_ms = 15U,
};
static sbus_uart_t sbus_uart = { .config = &sbus_uart_config };

static bool start(sbus_uart_t *self)
{
    uint32_t saved=__get_PRIMASK();
    __disable_irq();
    bool ready = HAL_DMA_GetState(self->config->uart->hdmarx) == HAL_DMA_STATE_READY &&
                 self->config->uart->RxState == HAL_UART_STATE_READY;
    if (ready) {
        self->wraps=self->consumed=0;
        self->announced=0;
        __HAL_UART_SEND_REQ(self->config->uart, UART_RXDATA_FLUSH_REQUEST);
        self->running=HAL_UARTEx_ReceiveToIdle_DMA(self->config->uart,self->config->dma,SBUS_UART_CAPACITY)==HAL_OK;
        self->restart=!self->running;
    }
    __set_PRIMASK(saved);
    return self->running;
}

static uint32_t dma_head(const sbus_uart_t *self)
{
    uint32_t wraps_now=self->wraps;
    DMA_HandleTypeDef *dma=self->config->uart->hdmarx;
    uint32_t n=__HAL_DMA_GET_COUNTER(dma);
    if (__HAL_DMA_GET_FLAG(dma,__HAL_DMA_GET_TC_FLAG_INDEX(dma))) {
        ++wraps_now;
        n=__HAL_DMA_GET_COUNTER(dma);
    }
    return wraps_now*SBUS_UART_CAPACITY + (SBUS_UART_CAPACITY-n)%SBUS_UART_CAPACITY;
}

static size_t stream_read(sbus_uart_t *self, uint8_t data[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms)
{
    uint32_t now=HAL_GetTick();
    *discontinuity=false;
    if (self->restart || !self->running) {
        self->running=false;
        *discontinuity=true;
        start(self); /* DMA 释放接收后，HAL 才调用错误回调。 */
        self->last_read=now;
        return 0;
    }
    uint32_t saved=__get_PRIMASK();
    __disable_irq();
    uint32_t head=dma_head(self);
    uint32_t release=self->announced;
    *rx_ms=self->at_ms;
    __set_PRIMASK(saved);
    uint32_t gap=now-self->last_read;
    self->last_read=now;
    /* 100 kbaud 8E2 接收 128 字节需 15.36 ms。消费者久未运行可能错过环回中断。 */
    if (head-self->consumed>SBUS_UART_CAPACITY || gap>=self->config->overrun_ms || self->restart) {
        ++self->overwritten;
        self->consumed=head;
        *discontinuity=true;
        return 0;
    }
    uint32_t count=release-self->consumed;
    if (!count || count>SBUS_UART_CAPACITY) return 0;

    uint32_t start=self->consumed;
    __DMB();
    for (uint32_t i=0; i<count; ++i) {
        data[i]=self->config->dma[(start+i)%SBUS_UART_CAPACITY];
    }
    saved=__get_PRIMASK();
    __disable_irq();
    uint32_t after=dma_head(self);
    __set_PRIMASK(saved);
    if (after-start > SBUS_UART_CAPACITY || self->restart) {
        ++self->overwritten;
        self->consumed=head;
        *discontinuity=true;
        return 0;
    }
    self->consumed=release;
    self->bytes_read+=count;
    return count;
}

static sbus_uart_stats_t stream_stats(const sbus_uart_t *self)
{
    return (sbus_uart_stats_t){self->bytes_read,self->idle_count,self->half_count,self->full_count,self->error_count,self->overwritten};
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart,uint16_t size)
{
    sbus_uart_t *self = &sbus_uart;
    (void)size;
    if (uart!=self->config->uart) return;
    switch (HAL_UARTEx_GetRxEventType(uart)) {
    case HAL_UART_RXEVENT_TC: ++self->wraps; ++self->full_count; break;
    case HAL_UART_RXEVENT_HT: ++self->half_count; break;
    default: ++self->idle_count; break;
    }
    self->announced=dma_head(self);
    self->at_ms=HAL_GetTick();
    self->notify_owner();
}

void sbus_uart_error(void)
{
    sbus_uart_t *self = &sbus_uart;
    ++self->error_count;
    self->restart=true;
    if (self->notify_owner != NULL) self->notify_owner();
}

static const sbus_uart_ops_t sbus_uart_ops = { .read = stream_read, .stats = stream_stats };

bool sbus_uart_register(void (*notify)(void))
{
    if (!notify) return false;
    sbus_uart.ops = &sbus_uart_ops;
    sbus_uart.notify_owner = notify;
    return true;
}

size_t sbus_uart_read(uint8_t data[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms)
{
    return sbus_uart.ops->read(&sbus_uart, data, discontinuity, rx_ms);
}

sbus_uart_stats_t sbus_uart_stats(void)
{
    return sbus_uart.ops->stats(&sbus_uart);
}
