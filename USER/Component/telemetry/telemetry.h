#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*telemetry_write_t)(void *context, const uint8_t *frame, size_t size);

/* 启动期绑定发送和周期计数源，并建立固件身份。 */
bool telemetry_register(telemetry_write_t write, void *context, uint32_t (*cycles)(void), uint32_t core_hz);
/* 仅观察线程调用，releases 包含合并的周期数。 */
void telemetry_poll(uint32_t releases, uint16_t up_free, uint32_t now_ms);

#endif
