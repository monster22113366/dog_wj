#ifndef G4_FAKE_HAL_H
#define G4_FAKE_HAL_H
#include <stdint.h>
typedef struct {
    uint32_t PLL3M, PLL3N, PLL3P, PLL3Q, PLL3R, PLL3RGE, PLL3VCOSEL;
} PLL3_Config;
typedef struct { uint32_t PeriphClockSelection, UsbClockSelection; PLL3_Config PLL3; } RCC_PeriphCLKInitTypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
enum {
    RCC_PERIPHCLK_USB=1, RCC_USBCLKSOURCE_PLL3=2, RCC_PLL3VCIRANGE_2=3, RCC_PLL3VCOWIDE=4,
    GPIO_PIN_11=1<<11, GPIO_PIN_12=1<<12, GPIO_MODE_AF_PP=2, GPIO_NOPULL=0,
    GPIO_SPEED_FREQ_HIGH=2, GPIO_AF10_OTG1_FS=10, OTG_HS_IRQn=77,
    HAL_OK=0, RCC_RNGCLKSOURCE_HSI48=0, RCC_FLAG_HSI48RDY=1,
    RNG_CR_RNGEN=4, RNG_SR_DRDY=1, RNG_SR_CECS=2, RNG_SR_SECS=4, RNG_SR_CEIS=32, RNG_SR_SEIS=64,
};
typedef struct { uint32_t SR, CR, DR; } g4_rng_t;
extern g4_rng_t rng;
#define RNG (&rng)
#define GPIOA 1
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USB1_OTG_HS_CLK_ENABLE() ((void)0)
#define __HAL_RCC_HSI48_ENABLE() ((void)0)
#define __HAL_RCC_RNG_CONFIG(clk) ((void)(clk))
#define __HAL_RCC_RNG_CLK_ENABLE() ((void)0)
extern unsigned oscillator_ready, rng_resets;
#define __HAL_RCC_GET_FLAG(flag) ((flag) == RCC_FLAG_HSI48RDY && oscillator_ready)
#define __HAL_RCC_RNG_FORCE_RESET() (++rng_resets, RNG->SR = 0, RNG->CR = 0)
#define __HAL_RCC_RNG_RELEASE_RESET() ((void)0)
#define SET_BIT(reg, bits) ((reg) |= (bits))
#define CLEAR_BIT(reg, bits) ((reg) &= ~(bits))
int HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *);
void HAL_GPIO_Init(int, GPIO_InitTypeDef *);
void HAL_PWREx_EnableUSBVoltageDetector(void);
void HAL_NVIC_SetPriority(unsigned, unsigned, unsigned);
uint32_t HAL_GetTick(void);
uint32_t HAL_GetUIDw0(void);
uint32_t HAL_GetUIDw1(void);
uint32_t HAL_GetUIDw2(void);
void rt_interrupt_enter(void);
void rt_interrupt_leave(void);
#endif
