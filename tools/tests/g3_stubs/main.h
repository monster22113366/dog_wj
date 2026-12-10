#ifndef G3_FAKE_MAIN_H
#define G3_FAKE_MAIN_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef struct { HAL_DMA_StateTypeDef state; uint32_t left; bool pending_tc; } DMA_HandleTypeDef;
extern uint32_t SystemCoreClock;
uint32_t HAL_GetTick(void);
#endif
