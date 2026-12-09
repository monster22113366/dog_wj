#ifndef G3_FAKE_UART_H
#define G3_FAKE_UART_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { HAL_OK,HAL_ERROR } HAL_StatusTypeDef;
typedef enum { HAL_DMA_STATE_READY,HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef struct { HAL_DMA_StateTypeDef state; uint32_t left; bool pending_tc; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx; int RxState; int event; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart5;
extern uint32_t irq;
#define __get_PRIMASK() irq
#define __set_PRIMASK(n) (irq=(n))
#define __disable_irq() (irq=1)
#define __DMB() ((void)0)
#define __HAL_DMA_GET_COUNTER(h) ((h)->left)
#define __HAL_DMA_GET_TC_FLAG_INDEX(h) 1U
#define __HAL_DMA_GET_FLAG(h,flag) ((h)->pending_tc)
#define UART_RXDATA_FLUSH_REQUEST 1
#define __HAL_UART_SEND_REQ(h,r) ((void)0)
#define HAL_UART_STATE_READY 0
#define HAL_UART_RXEVENT_TC 0
#define HAL_UART_RXEVENT_HT 1
#define HAL_UART_RXEVENT_IDLE 2
uint32_t HAL_GetTick(void);
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *,uint16_t);
#endif
