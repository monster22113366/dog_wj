#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

/* Reset-only, before C runtime initialization, with a primed MSP. */
void bsp_system_early_init(void);

/* Once, after SystemClock_Config has established SystemCoreClock. */
void bsp_system_init(void);

#endif
