#include "rs485.h"

#include "dwt.h"
#include "usart.h"
#ifdef HAL_UART5_SBUS
#include "sbus_uart.h"
#endif

#include <string.h>

enum {
    DEADLINE_US = 240, QUIET_US = 250, ABORT_LIMIT_US = 1000, TC_LIMIT_US = 3000,
    TX_DONE = 1, RX_DONE = 2, IO_ERROR = 4, ABORT_DONE = 8,
};

typedef struct {
    uint8_t tx[RS485_BUFFER_SIZE];
    uint8_t rx[RS485_BUFFER_SIZE];
} dma_buffers_t;
_Static_assert(RS485_BUFFER_SIZE % 32 == 0, "Both DMA buffers must be individually aligned");
static dma_buffers_t buffers[RS485_BUS_COUNT] __attribute__((aligned(32), section(".dma_buffer.rs485")));

struct rs485_bus {
    UART_HandleTypeDef *uart;
    dma_buffers_t *data;
    rs485_status_t state;
    rs485_result_t result;
    uint32_t since;
    volatile uint32_t events, tx_stamp, rx_stamp, rx_ms;
    size_t rx_size;
    bool tx_complete;
};

static rs485_bus_t buses[RS485_BUS_COUNT] = {
    { .uart = &huart2, .data = &buffers[0] },
    { .uart = &huart3, .data = &buffers[1] },
};
static void (*notify_owner)(void);
static uint32_t (*receive_clock)(void);
static uint32_t timeout_cycles, quiet_cycles, abort_cycles, tc_cycles;

static void flush_rx(UART_HandleTypeDef *uart)
{
    __HAL_UART_SEND_REQ(uart, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
}

void rs485_init(void (*notify)(void), uint32_t (*clock_ms)(void))
{
    notify_owner = notify;
    receive_clock = clock_ms;
    timeout_cycles = SystemCoreClock / 1000000U * DEADLINE_US;
    quiet_cycles = SystemCoreClock / 1000000U * QUIET_US;
    abort_cycles = SystemCoreClock / 1000000U * ABORT_LIMIT_US;
    tc_cycles = SystemCoreClock / 1000000U * TC_LIMIT_US;
}

rs485_bus_t *rs485_bus(unsigned index)
{
    return &buses[index];
}

static void abort_transaction(rs485_bus_t *bus, rs485_result_t result)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    bus->tx_complete = (bus->events & TX_DONE) != 0U;
    bus->since = dwt_get_cycles();
    bus->state = RS485_ABORTING;
    bus->result = result;
    HAL_UART_Abort_IT(bus->uart);
    /* Drop a pending TDR byte. A byte already in the shifter may finish. */
    __HAL_UART_SEND_REQ(bus->uart, UART_TXDATA_FLUSH_REQUEST);
    __set_PRIMASK(saved);
}

static void advance(rs485_bus_t *bus)
{
    if (bus->state == RS485_ACTIVE) {
        uint32_t saved = __get_PRIMASK();
        __disable_irq();
        uint32_t events = bus->events;
        if ((events & IO_ERROR) != 0U) {
            abort_transaction(bus, RS485_IO);
        } else if ((events & (TX_DONE | RX_DONE)) == (TX_DONE | RX_DONE) &&
                   bus->tx_stamp - bus->since <= timeout_cycles &&
                   bus->rx_stamp - bus->since <= timeout_cycles) {
            bus->tx_complete = true;
            bus->result = RS485_RECEIVED;
            bus->state = RS485_IDLE;
        } else if (dwt_elapsed_cycles(bus->since) >= timeout_cycles) {
            abort_transaction(bus, RS485_TIMEOUT);
        }
        __set_PRIMASK(saved);
    }

    if (bus->state == RS485_ABORTING) {
        if ((bus->events & ABORT_DONE) != 0U &&
            HAL_DMA_GetState(bus->uart->hdmarx) == HAL_DMA_STATE_READY &&
            HAL_DMA_GetState(bus->uart->hdmatx) == HAL_DMA_STATE_READY) {
            bus->since = dwt_get_cycles();
            bus->state = RS485_WAIT_TC;
        } else if (dwt_elapsed_cycles(bus->since) >= abort_cycles) {
            /* DMA has not relinquished the buffers. Preserve them until reset. */
            bus->state = RS485_LOCKED;
        }
    }

    if (bus->state == RS485_WAIT_TC) {
        if (dwt_elapsed_cycles(bus->since) >= tc_cycles) {
            bus->state = RS485_LOCKED;
        } else if (__HAL_UART_GET_FLAG(bus->uart, UART_FLAG_TC)) {
            bus->since = dwt_get_cycles();
            bus->state = RS485_QUIET;
        }
    }

    if (bus->state == RS485_QUIET) {
        if (!__HAL_UART_GET_FLAG(bus->uart, UART_FLAG_TC)) {
            bus->since = dwt_get_cycles();
            bus->state = RS485_WAIT_TC;
        } else if ((bus->uart->Instance->ISR & (USART_ISR_RXNE_RXFNE | USART_ISR_ORE | USART_ISR_FE |
                                        USART_ISR_NE)) != 0U) {
            flush_rx(bus->uart);
            bus->since = dwt_get_cycles();
        } else if (dwt_elapsed_cycles(bus->since) >= quiet_cycles) {
            bus->state = RS485_IDLE;
        }
    }
}

bool rs485_ready(rs485_bus_t *bus)
{
    advance(bus);
    return bus->state == RS485_IDLE && bus->result == RS485_PENDING;
}

bool rs485_begin(rs485_bus_t *bus, const uint8_t *tx, size_t tx_size, size_t rx_size)
{
    if (tx_size == 0U || rx_size == 0U || tx_size > RS485_BUFFER_SIZE || rx_size > RS485_BUFFER_SIZE ||
        !rs485_ready(bus)) {
        return false;
    }
    memcpy(bus->data->tx, tx, tx_size);
    bus->rx_size = rx_size;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    flush_rx(bus->uart);
    bus->events = 0U;
    bus->tx_complete = false;
    bus->since = dwt_get_cycles();
    bus->state = RS485_ACTIVE;
    __DMB();

    /* The validated board configuration must disable its receiver during DE. */
    if (HAL_UART_Receive_DMA(bus->uart, bus->data->rx, (uint16_t)rx_size) != HAL_OK ||
        HAL_UART_Transmit_DMA(bus->uart, bus->data->tx, (uint16_t)tx_size) != HAL_OK) {
        abort_transaction(bus, RS485_IO);
    }
    __set_PRIMASK(saved);
    return true; /* The owner must take the result, including immediate I/O failure. */
}

rs485_result_t rs485_take(rs485_bus_t *bus, uint8_t *rx, size_t rx_size, bool *tx_complete)
{
    advance(bus);
    rs485_result_t result = bus->result;
    if (result != RS485_PENDING) {
        *tx_complete = bus->tx_complete;
        if (result == RS485_RECEIVED) {
            if (rx_size != bus->rx_size) {
                result = RS485_IO;
                rs485_reject_response(bus);
            } else {
                __DMB();
                memcpy(rx, bus->data->rx, rx_size);
            }
        }
        bus->result = RS485_PENDING;
    }
    return result;
}

void rs485_cancel(rs485_bus_t *bus)
{
    if (bus->state == RS485_ACTIVE) {
        abort_transaction(bus, RS485_CANCELLED);
    }
}

void rs485_reject_response(rs485_bus_t *bus)
{
    if (bus->state == RS485_IDLE) {
        bus->since = dwt_get_cycles();
        bus->state = RS485_QUIET;
    }
}

rs485_status_t rs485_status(const rs485_bus_t *bus)
{
    return bus->state;
}

uint32_t rs485_rx_ms(const rs485_bus_t *bus) { return bus->rx_ms; }

static void uart_event(UART_HandleTypeDef *uart, uint32_t event)
{
    for (unsigned i = 0; i < RS485_BUS_COUNT; ++i) {
        rs485_bus_t *bus = &buses[i];
        if (bus->uart == uart) {
            if (event == TX_DONE) {
                bus->tx_stamp = dwt_get_cycles();
            } else if (event == RX_DONE) {
                bus->rx_stamp = dwt_get_cycles();
                bus->rx_ms = receive_clock();
            }
            bus->events |= event; /* All six USART/DMA IRQs have the same preemption priority. */
            if (notify_owner != NULL) {
                notify_owner();
            }
            break;
        }
    }
}

/* HAL's Normal DMA TX path invokes this from USART TC, not DMA TC. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart) { uart_event(uart, TX_DONE); }
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) { uart_event(uart, RX_DONE); }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
#ifdef HAL_UART5_SBUS
    if (uart == &huart5) {
        sbus_uart_error();
        return;
    }
#endif
    uart_event(uart, IO_ERROR);
}
void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *uart) { uart_event(uart, ABORT_DONE); }
