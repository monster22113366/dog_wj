#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

/* 仅复位时调用。位于 C 运行时初始化之前，MSP 栈已完成首写。 */
void bsp_system_early_init(void);

/* SystemClock_Config 设置 SystemCoreClock 后调用一次。 */
void bsp_system_init(void);

#endif
