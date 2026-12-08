#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>

void dwt_init(void);
uint32_t dwt_get_cycles(void);

/* Valid for intervals shorter than 2^32 cycles, including one wrap. */
uint32_t dwt_elapsed_cycles(uint32_t start);

/* Use for samples taken at the current SystemCoreClock. */
float dwt_cycles_to_us(uint32_t cycles);

#endif
