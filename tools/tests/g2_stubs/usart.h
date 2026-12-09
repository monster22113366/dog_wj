#ifndef HOST_FAKE_USART_H
#define HOST_FAKE_USART_H
#include <stddef.h>
#include <stdint.h>
typedef struct { uint32_t ISR; } USART_TypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef struct { HAL_DMA_StateTypeDef state; } DMA_HandleTypeDef;
typedef struct {
    USART_TypeDef *Instance;
    uint8_t *rx;
    const uint8_t *tx;
    uint16_t rx_size, tx_size;
    unsigned aborts;
    DMA_HandleTypeDef *hdmarx, *hdmatx;
} UART_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
extern UART_HandleTypeDef huart2, huart3;
extern uint32_t SystemCoreClock, irq_mask;
#define USART_ISR_RXNE_RXFNE 1U
#define USART_ISR_ORE 2U
#define USART_ISR_FE 4U
#define USART_ISR_NE 8U
#define UART_FLAG_TC 16U
#define UART_RXDATA_FLUSH_REQUEST 1U
#define UART_TXDATA_FLUSH_REQUEST 2U
#define UART_CLEAR_OREF USART_ISR_ORE
#define UART_CLEAR_NEF USART_ISR_NE
#define UART_CLEAR_PEF 32U
#define UART_CLEAR_FEF USART_ISR_FE
#define __HAL_UART_GET_FLAG(uart, flag) (((uart)->Instance->ISR & (flag)) != 0U)
#define __HAL_UART_CLEAR_FLAG(uart, flag) ((uart)->Instance->ISR &= ~(flag))
#define __HAL_UART_SEND_REQ(uart, req) fake_uart_flush(uart, req)
#define __get_PRIMASK() irq_mask
#define __set_PRIMASK(mask) (irq_mask = (mask))
#define __disable_irq() (irq_mask = 1U)
#define __DMB() ((void)0)
void fake_uart_flush(UART_HandleTypeDef *, unsigned);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Abort_IT(UART_HandleTypeDef *);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *);
static inline HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *dma) { return dma->state; }
#endif
