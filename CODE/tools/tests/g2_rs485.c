#include "rs485.h"
#include "usart.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static USART_TypeDef uart_regs[2];
static DMA_HandleTypeDef dma[4];
UART_HandleTypeDef huart2 = { .Instance = &uart_regs[0], .hdmarx = &dma[0], .hdmatx = &dma[1] };
UART_HandleTypeDef huart3 = { .Instance = &uart_regs[1], .hdmarx = &dma[2], .hdmatx = &dma[3] };
uint32_t SystemCoreClock = 1000000U, irq_mask;
static uint32_t cycles;
static unsigned notified, fail_tx;

uint32_t dwt_get_cycles(void) { return cycles; }
uint32_t dwt_elapsed_cycles(uint32_t start) { return cycles - start; }
static void wake(void) { ++notified; }

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size)
{
    assert(irq_mask && !uart->rx);
    assert((uintptr_t)buf % 32 == 0);
    uart->rx = buf;
    uart->hdmarx->state = HAL_DMA_STATE_BUSY;
    uart->rx_size = size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t size)
{
    assert(irq_mask && uart->rx && !uart->tx);
    assert((uintptr_t)buf % 32 == 0);
    if (fail_tx) return HAL_ERROR;
    uart->tx = buf;
    uart->hdmatx->state = HAL_DMA_STATE_BUSY;
    uart->tx_size = size;
    uart->Instance->ISR &= ~UART_FLAG_TC;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort_IT(UART_HandleTypeDef *uart)
{
    ++uart->aborts;
    return HAL_OK;
}

void fake_uart_flush(UART_HandleTypeDef *uart, unsigned what)
{
    if (what == UART_RXDATA_FLUSH_REQUEST) {
        uart->Instance->ISR &= ~USART_ISR_RXNE_RXFNE;
    }
}

static void send_tc(UART_HandleTypeDef *uart)
{
    uart->Instance->ISR |= UART_FLAG_TC;
    uart->tx = NULL;
    uart->hdmatx->state = HAL_DMA_STATE_READY;
    HAL_UART_TxCpltCallback(uart);
}

static void receive(UART_HandleTypeDef *uart, uint8_t data)
{
    memset(uart->rx, data, uart->rx_size);
    uart->rx = NULL;
    uart->hdmarx->state = HAL_DMA_STATE_READY;
    HAL_UART_RxCpltCallback(uart);
}

static void abort_complete(UART_HandleTypeDef *uart)
{
    uart->rx = NULL;
    uart->tx = NULL;
    uart->hdmarx->state = HAL_DMA_STATE_READY;
    uart->hdmatx->state = HAL_DMA_STATE_READY;
    uart->Instance->ISR |= UART_FLAG_TC;
    HAL_UART_AbortCpltCallback(uart);
}

int main(void)
{
    assert(!rs485_register(wake, NULL));
    assert(rs485_register(wake, dwt_get_cycles));
    const unsigned a = 0, b = 1;
    uint8_t request[20] = {0x42}, reply[26];
    bool tx;
    cycles = UINT32_MAX - 20;
    assert(!rs485_begin(a, request, 0, sizeof(reply)));
    assert(rs485_begin(a, request, sizeof(request), sizeof(reply)));
    assert(rs485_begin(b, request, sizeof(request), sizeof(reply)));
    assert(!rs485_begin(b, request, sizeof(request), sizeof(reply)));
    assert(huart2.tx != huart3.tx && huart2.rx != huart3.rx);
    request[0] = 0;
    assert(huart2.tx[0] == 0x42 && huart3.tx[0] == 0x42);

    /* RX could be serviced before the USART TC handler; DMA alone never completes TX. */
    cycles += 80;
    receive(&huart2, 3);
    assert(rs485_take(a, reply, sizeof(reply), &tx) == WIRE_PENDING);
    send_tc(&huart2);
    assert(rs485_take(a, reply, sizeof(reply), &tx) == WIRE_RECEIVED && tx && reply[25] == 3);
    assert(rs485_take(a, reply, sizeof(reply), &tx) == WIRE_PENDING);
    assert(rs485_ready(a));

    cycles += 161;
    receive(&huart3, 4); /* A late DMA completion cannot win over the deadline. */
    send_tc(&huart3);
    assert(rs485_take(b, reply, sizeof(reply), &tx) == WIRE_TIMEOUT && tx);
    assert(!rs485_ready(b));
    abort_complete(&huart3);
    assert(!rs485_ready(b));
    cycles += 250;
    huart3.Instance->ISR |= USART_ISR_RXNE_RXFNE; /* Drain late data and restart quiet time. */
    assert(!rs485_ready(b));
    cycles += 250;
    assert(rs485_ready(b));

    for (unsigned failure = 0; failure < 3U; ++failure) {
        fail_tx = failure == 2U;
        assert(rs485_begin(a, request, sizeof(request), sizeof(reply)));
        if (failure == 0U) HAL_UART_ErrorCallback(&huart2);
        if (failure == 1U) rs485_cancel(a);
        assert(rs485_take(a, reply, sizeof(reply), &tx) ==
               (failure == 1U ? WIRE_CANCELLED : WIRE_IO) && !tx);
        abort_complete(&huart2);
        assert(!rs485_ready(a));
        cycles += 250;
        assert(rs485_ready(a));
    }
    fail_tx = 0;
    assert(rs485_begin(b, request, sizeof(request), sizeof(reply)));
    rs485_cancel(b);
    abort_complete(&huart3);
    huart3.Instance->ISR &= ~UART_FLAG_TC;
    assert(rs485_take(b, reply, sizeof(reply), &tx) == WIRE_CANCELLED);
    assert(!rs485_ready(b) && rs485_status(b)==WIRE_WAIT_TC);
    cycles += 1000;
    huart3.Instance->ISR |= UART_FLAG_TC;
    assert(!rs485_ready(b) && rs485_status(b)==WIRE_QUIET);
    cycles += 250;
    assert(rs485_ready(b));
    assert(rs485_begin(b, request, sizeof(request), sizeof(reply)));
    rs485_cancel(b);
    abort_complete(&huart3);
    huart3.Instance->ISR &= ~UART_FLAG_TC;
    assert(rs485_take(b, reply, sizeof(reply), &tx) == WIRE_CANCELLED);
    cycles += 10000000;
    assert(!rs485_ready(b) && rs485_status(b)==WIRE_LOCKED);
    huart3.Instance->ISR |= UART_FLAG_TC;
    assert(!rs485_ready(b) && rs485_status(b)==WIRE_LOCKED);
    assert(rs485_begin(a, request, sizeof(request), sizeof(reply)));
    rs485_cancel(a);
    cycles += 1001; /* No DMA release. The buffer cannot be reused. */
    assert(rs485_take(a, reply, sizeof(reply), &tx) == WIRE_CANCELLED);
    assert(!rs485_ready(a));
    assert(!rs485_ready(b) && notified >= 8U);
    puts("PASS: real BSP with HAL stubs, dual queues absent, TC+RX, time wrap, late data, DMA/UART error, cancel, fail closed");
}
