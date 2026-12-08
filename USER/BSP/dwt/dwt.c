#include "dwt.h"

#include "stm32h7xx.h"

/* CoreSight software lock status; this CMSIS version has no DWT LSR masks. */
#define DWT_LSR_LOCKED (1UL << 1)
#define DWT_LAR_UNLOCK_KEY 0xC5ACCE55UL

void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
    __ISB();
    if ((DWT->LSR & DWT_LSR_LOCKED) != 0U) {
        DWT->LAR = DWT_LAR_UNLOCK_KEY;
    }
    /* Preserve the free-running count, including when a debugger enabled it. */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
}

uint32_t dwt_get_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t dwt_elapsed_cycles(uint32_t start)
{
    return dwt_get_cycles() - start;
}

float dwt_cycles_to_us(uint32_t cycles)
{
    return (float)cycles * (1000000.0f / (float)SystemCoreClock);
}
