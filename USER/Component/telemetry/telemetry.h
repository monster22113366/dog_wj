#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*telemetry_write_t)(void *context, const uint8_t *frame, size_t size);

void telemetry_init(telemetry_write_t write, void *context, uint32_t core_hz);
/* Observer thread only. releases includes coalesced deadlines. */
void telemetry_poll(uint32_t releases, uint16_t up_free, uint32_t now_ms);

#endif
