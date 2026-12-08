#include "bsp_rtos.h"

#include "main.h"
#include <stdbool.h>
#include <rtthread.h>

_Static_assert(RT_TICK_PER_SECOND == 1000, "RT-Thread uses the 1 kHz HAL SysTick");
_Static_assert(TICK_INT_PRIORITY == 15U, "The Cortex-M port assigns SysTick priority 15");

static volatile bool tick_enabled;

void bsp_rtos_tick(void)
{
    if (tick_enabled) {
        rt_interrupt_enter();
        rt_tick_increase();
        rt_interrupt_leave();
    }
}

_Noreturn void bsp_rtos_start(void)
{
    /* The port enables IRQs after it has pended the first context switch. */
    __disable_irq();
    tick_enabled = true;
    rt_system_scheduler_start();
    Error_Handler();
    for (;;) {}
}
