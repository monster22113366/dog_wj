#include "rs485.h"

#include "dwt.h"

#include <string.h>

enum { TX_DONE = 1, RX_DONE = 2, IO_ERROR = 4, ABORT_DONE = 8 };

_Static_assert(RS485_BUFFER_SIZE % 32 == 0, "Both DMA buffers must be individually aligned");
static rs485_dma_t buffers[RS485_BUS_COUNT] __attribute__((aligned(32), section(".dma_buffer.rs485")));

static const rs485_config_t rs485_config = {
    .channel = {
        { .uart = &huart2, .dma = &buffers[0] },
        { .uart = &huart3, .dma = &buffers[1] },
    },
    .timeout_us = 240U,
    .quiet_us = 250U,
    .abort_us = 1000U,
    .tc_us = 3000U,
};
static rs485_t rs485 = { .config = &rs485_config };

static void flush_rx(UART_HandleTypeDef *uart)
{
    __HAL_UART_SEND_REQ(uart, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
}

static void abort_transaction(rs485_transaction_t *bus, UART_HandleTypeDef *uart, wire_result_t result)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    bus->tx_complete = (bus->events & TX_DONE) != 0U;
    bus->since = dwt_get_cycles();
    bus->state = WIRE_ABORTING;
    bus->result = result;
    HAL_UART_Abort_IT(uart);
    /* 清除 TDR 待发字节，移位器内的字节仍可能发完。 */
    __HAL_UART_SEND_REQ(uart, UART_TXDATA_FLUSH_REQUEST);
    __set_PRIMASK(saved);
}

static void advance(rs485_t *self, unsigned channel)
{
    rs485_transaction_t *bus = &self->bus[channel];
    UART_HandleTypeDef *uart = self->config->channel[channel].uart;
    if (bus->state == WIRE_ACTIVE) {
        uint32_t saved = __get_PRIMASK();
        __disable_irq();
        uint32_t events = bus->events;
        if ((events & IO_ERROR) != 0U) {
            abort_transaction(bus, uart, WIRE_IO);
        } else if ((events & (TX_DONE | RX_DONE)) == (TX_DONE | RX_DONE) &&
                   bus->tx_stamp - bus->since <= self->timeout_cycles &&
                   bus->rx_stamp - bus->since <= self->timeout_cycles) {
            bus->tx_complete = true;
            bus->result = WIRE_RECEIVED;
            bus->state = WIRE_IDLE;
        } else if (dwt_elapsed_cycles(bus->since) >= self->timeout_cycles) {
            abort_transaction(bus, uart, WIRE_TIMEOUT);
        }
        __set_PRIMASK(saved);
    }

    if (bus->state == WIRE_ABORTING) {
        if ((bus->events & ABORT_DONE) != 0U &&
            HAL_DMA_GetState(uart->hdmarx) == HAL_DMA_STATE_READY &&
            HAL_DMA_GetState(uart->hdmatx) == HAL_DMA_STATE_READY) {
            bus->since = dwt_get_cycles();
            bus->state = WIRE_WAIT_TC;
        } else if (dwt_elapsed_cycles(bus->since) >= self->abort_cycles) {
            /* DMA 未释放缓冲区，复位前不得复用。 */
            bus->state = WIRE_LOCKED;
        }
    }

    if (bus->state == WIRE_WAIT_TC) {
        if (dwt_elapsed_cycles(bus->since) >= self->tc_cycles) {
            bus->state = WIRE_LOCKED;
        } else if (__HAL_UART_GET_FLAG(uart, UART_FLAG_TC)) {
            bus->since = dwt_get_cycles();
            bus->state = WIRE_QUIET;
        }
    }

    if (bus->state == WIRE_QUIET) {
        if (!__HAL_UART_GET_FLAG(uart, UART_FLAG_TC)) {
            bus->since = dwt_get_cycles();
            bus->state = WIRE_WAIT_TC;
        } else if ((uart->Instance->ISR & (USART_ISR_RXNE_RXFNE | USART_ISR_ORE | USART_ISR_FE |
                                        USART_ISR_NE)) != 0U) {
            flush_rx(uart);
            bus->since = dwt_get_cycles();
        } else if (dwt_elapsed_cycles(bus->since) >= self->quiet_cycles) {
            bus->state = WIRE_IDLE;
        }
    }
}

static bool bus_ready(rs485_t *self, unsigned channel)
{
    rs485_transaction_t *bus = &self->bus[channel];
    advance(self, channel);
    return bus->state == WIRE_IDLE && bus->result == WIRE_PENDING;
}

static bool bus_begin(rs485_t *self, unsigned channel, const uint8_t *tx, size_t tx_size, size_t rx_size)
{
    rs485_transaction_t *bus = &self->bus[channel];
    if (tx_size == 0U || rx_size == 0U || tx_size > RS485_BUFFER_SIZE || rx_size > RS485_BUFFER_SIZE ||
        !bus_ready(self, channel)) {
        return false;
    }
    const rs485_channel_config_t *config = &self->config->channel[channel];
    UART_HandleTypeDef *uart = config->uart;
    memcpy(config->dma->tx, tx, tx_size);
    bus->rx_size = rx_size;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    flush_rx(uart);
    bus->events = 0U;
    bus->tx_complete = false;
    bus->since = dwt_get_cycles();
    bus->state = WIRE_ACTIVE;
    __DMB();

    /* 验收后的板配置须在 DE 有效时关闭接收。 */
    if (HAL_UART_Receive_DMA(uart, config->dma->rx, (uint16_t)rx_size) != HAL_OK ||
        HAL_UART_Transmit_DMA(uart, config->dma->tx, (uint16_t)tx_size) != HAL_OK) {
        abort_transaction(bus, uart, WIRE_IO);
    }
    __set_PRIMASK(saved);
    return true; /* 总线线程须读取结果，包括立即发生的 I/O 失败。 */
}

static void bus_reject_response(rs485_t *self, unsigned channel);

static wire_result_t bus_take(rs485_t *self, unsigned channel, uint8_t *rx, size_t rx_size, bool *tx_complete)
{
    rs485_transaction_t *bus = &self->bus[channel];
    advance(self, channel);
    wire_result_t result = bus->result;
    if (result != WIRE_PENDING) {
        *tx_complete = bus->tx_complete;
        if (result == WIRE_RECEIVED) {
            if (rx_size != bus->rx_size) {
                result = WIRE_IO;
                bus_reject_response(self, channel);
            } else {
                __DMB();
                memcpy(rx, self->config->channel[channel].dma->rx, rx_size);
            }
        }
        bus->result = WIRE_PENDING;
    }
    return result;
}

static void bus_cancel(rs485_t *self, unsigned channel)
{
    rs485_transaction_t *bus = &self->bus[channel];
    if (bus->state == WIRE_ACTIVE) {
        abort_transaction(bus, self->config->channel[channel].uart, WIRE_CANCELLED);
    }
}

static void bus_reject_response(rs485_t *self, unsigned channel)
{
    rs485_transaction_t *bus = &self->bus[channel];
    if (bus->state == WIRE_IDLE) {
        bus->since = dwt_get_cycles();
        bus->state = WIRE_QUIET;
    }
}

static wire_status_t bus_status(const rs485_t *self, unsigned channel)
{
    return self->bus[channel].state;
}

static uint32_t bus_rx_ms(const rs485_t *self, unsigned channel)
{
    return self->bus[channel].rx_ms;
}

static void uart_event(rs485_t *self, UART_HandleTypeDef *uart, uint32_t event)
{
    for (unsigned i = 0; i < RS485_BUS_COUNT; ++i) {
        if (self->config->channel[i].uart == uart) {
            rs485_transaction_t *bus = &self->bus[i];
            if (event == TX_DONE) {
                bus->tx_stamp = dwt_get_cycles();
            } else if (event == RX_DONE) {
                bus->rx_stamp = dwt_get_cycles();
                bus->rx_ms = self->receive_clock();
            }
            bus->events |= event; /* 两路 USART 及四路 DMA 中断的抢占优先级相同。 */
            if (self->notify_owner != NULL) {
                self->notify_owner();
            }
            break;
        }
    }
}

/* HAL 的 Normal DMA 发送在 USART TC 后通知此回调。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart) { uart_event(&rs485, uart, TX_DONE); }
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) { uart_event(&rs485, uart, RX_DONE); }
void rs485_uart_error(UART_HandleTypeDef *uart) { uart_event(&rs485, uart, IO_ERROR); }
void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *uart) { uart_event(&rs485, uart, ABORT_DONE); }

static const rs485_ops_t rs485_ops = {
    .ready = bus_ready,
    .begin = bus_begin,
    .take = bus_take,
    .cancel = bus_cancel,
    .reject_response = bus_reject_response,
    .status = bus_status,
    .rx_ms = bus_rx_ms,
};

bool rs485_register(void (*notify)(void), uint32_t (*clock_ms)(void))
{
    if (!notify || !clock_ms) return false;
    rs485.ops = &rs485_ops;
    rs485.notify_owner = notify;
    rs485.receive_clock = clock_ms;
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    rs485.timeout_cycles = cycles_per_us * rs485.config->timeout_us;
    rs485.quiet_cycles = cycles_per_us * rs485.config->quiet_us;
    rs485.abort_cycles = cycles_per_us * rs485.config->abort_us;
    rs485.tc_cycles = cycles_per_us * rs485.config->tc_us;
    return true;
}

bool rs485_ready(unsigned channel)
{
    return rs485.ops->ready(&rs485, channel);
}

bool rs485_begin(unsigned channel, const uint8_t *tx, size_t tx_size, size_t rx_size)
{
    return rs485.ops->begin(&rs485, channel, tx, tx_size, rx_size);
}

wire_result_t rs485_take(unsigned channel, uint8_t *rx, size_t rx_size, bool *tx_complete)
{
    return rs485.ops->take(&rs485, channel, rx, rx_size, tx_complete);
}

void rs485_cancel(unsigned channel)
{
    rs485.ops->cancel(&rs485, channel);
}

void rs485_reject_response(unsigned channel)
{
    rs485.ops->reject_response(&rs485, channel);
}

wire_status_t rs485_status(unsigned channel)
{
    return rs485.ops->status(&rs485, channel);
}

uint32_t rs485_rx_ms(unsigned channel)
{
    return rs485.ops->rx_ms(&rs485, channel);
}
