#ifndef APP_PERIODIC_H
#define APP_PERIODIC_H

#include <stdint.h>

/* 消费已到的周期，推进到下一个将来的截止时间。
 * 周期须非零，比较区间须小于 Tick 计数范围的一半。 */
uint32_t app_periodic_due(uint32_t now, uint32_t *deadline, uint32_t period);

#endif
