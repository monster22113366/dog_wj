#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>

void dwt_init(void);
uint32_t dwt_get_cycles(void);

/* 适用于小于 2^32 周期的间隔，包含一次回绕。 */
uint32_t dwt_elapsed_cycles(uint32_t start);

/* 用于当前 SystemCoreClock 下的采样。 */
float dwt_cycles_to_us(uint32_t cycles);

#endif
