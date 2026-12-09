#include "sbus_uart.h"

#include "usart.h"

_Alignas(32) static uint8_t sbus_dma[SBUS_UART_CAPACITY] __attribute__((section(".dma_buffer.sbus")));
static volatile uint32_t wraps, at_ms, announced, idle_count, half_count, full_count, error_count;
static volatile bool restart;
static uint32_t consumed, last_read, bytes_read, overwritten;
static bool running;
static void (*notify_owner)(void);

void sbus_uart_init(void (*notify)(void))
{
    notify_owner=notify;
}

static bool start(void)
{
    uint32_t saved=__get_PRIMASK();
    __disable_irq();
    bool ready = HAL_DMA_GetState(huart5.hdmarx) == HAL_DMA_STATE_READY &&
                 huart5.RxState == HAL_UART_STATE_READY;
    if (ready) {
        wraps=consumed=0;
        announced=0;
        __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
        running=HAL_UARTEx_ReceiveToIdle_DMA(&huart5,sbus_dma,SBUS_UART_CAPACITY)==HAL_OK;
        restart=!running;
    }
    __set_PRIMASK(saved);
    return running;
}

static uint32_t dma_head(void)
{
    uint32_t wraps_now=wraps;
    DMA_HandleTypeDef *dma=huart5.hdmarx;
    uint32_t n=__HAL_DMA_GET_COUNTER(dma);
    if (__HAL_DMA_GET_FLAG(dma,__HAL_DMA_GET_TC_FLAG_INDEX(dma))) {
        ++wraps_now;
        n=__HAL_DMA_GET_COUNTER(dma);
    }
    return wraps_now*SBUS_UART_CAPACITY + (SBUS_UART_CAPACITY-n)%SBUS_UART_CAPACITY;
}

size_t sbus_uart_read(uint8_t data[SBUS_UART_CAPACITY], bool *discontinuity, uint32_t *rx_ms)
{
    uint32_t now=HAL_GetTick();
    *discontinuity=false;
    if (restart || !running) {
        running=false;
        *discontinuity=true;
        start(); /* HAL only calls the error callback after DMA relinquishes RX. */
        last_read=now;
        return 0;
    }
    uint32_t saved=__get_PRIMASK();
    __disable_irq();
    uint32_t head=dma_head();
    uint32_t release=announced;
    *rx_ms=at_ms;
    __set_PRIMASK(saved);
    uint32_t gap=now-last_read;
    last_read=now;
    /* 128 bytes take 15.36 ms at 100 kbaud 8E2. A stalled observer can lose wrap IRQs. */
    if (head-consumed>SBUS_UART_CAPACITY || gap>=15U || restart) {
        ++overwritten;
        consumed=head;
        *discontinuity=true;
        return 0;
    }
    uint32_t count=release-consumed;
    if (!count || count>SBUS_UART_CAPACITY) return 0;

    uint32_t start=consumed;
    __DMB();
    for (uint32_t i=0; i<count; ++i) {
        data[i]=sbus_dma[(start+i)%SBUS_UART_CAPACITY];
    }
    saved=__get_PRIMASK();
    __disable_irq();
    uint32_t after=dma_head();
    __set_PRIMASK(saved);
    if (after-start > SBUS_UART_CAPACITY || restart) {
        ++overwritten;
        consumed=head;
        *discontinuity=true;
        return 0;
    }
    consumed=release;
    bytes_read+=count;
    return count;
}

sbus_uart_stats_t sbus_uart_stats(void)
{
    return (sbus_uart_stats_t){bytes_read,idle_count,half_count,full_count,error_count,overwritten};
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart,uint16_t size)
{
    (void)size;
    if (uart!=&huart5) return;
    switch (HAL_UARTEx_GetRxEventType(uart)) {
    case HAL_UART_RXEVENT_TC: ++wraps; ++full_count; break;
    case HAL_UART_RXEVENT_HT: ++half_count; break;
    default: ++idle_count; break;
    }
    announced=dma_head();
    at_ms=HAL_GetTick();
    notify_owner();
}

void sbus_uart_error(void)
{
    ++error_count;
    restart=true;
    if (notify_owner != NULL) notify_owner();
}
