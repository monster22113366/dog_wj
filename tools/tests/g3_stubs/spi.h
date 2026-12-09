#ifndef G3_FAKE_SPI_H
#define G3_FAKE_SPI_H
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef struct { HAL_DMA_StateTypeDef state; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx,*hdmatx; int ready; } SPI_HandleTypeDef;
extern SPI_HandleTypeDef hspi2;
extern uint32_t SystemCoreClock, irq;
#define __get_PRIMASK() irq
#define __set_PRIMASK(n) (irq=(n))
#define __disable_irq() (irq=1)
#define __DMB() ((void)0)
#define HAL_SPI_STATE_READY 1
#define BMI088_ACCEL__SPI_CS_Pin 1U
#define BMI088_GYRO__SPI_CS_Pin 8U
#define BMI088_ACCEL__INTERRUPT_Pin (1U<<10)
#define BMI088_GYRO__INTERRUPT_Pin (1U<<12)
#define SYSCFG_SWITCH_PC2 2U
#define SYSCFG_SWITCH_PC2_CLOSE 0
#define GPIOC 3
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
uint32_t HAL_GetTick(void);
void HAL_SYSCFG_AnalogSwitchConfig(unsigned,int);
void HAL_GPIO_WritePin(int,uint16_t,int);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *,const uint8_t *,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *,const uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *,const uint8_t *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_SPI_Abort_IT(SPI_HandleTypeDef *);
int HAL_SPI_GetState(SPI_HandleTypeDef *);
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *);
void HAL_GPIO_EXTI_Callback(uint16_t);
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *);
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *);
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *);
#endif
