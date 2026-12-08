#include "app_periodic.h"

uint32_t app_periodic_due(uint32_t now, uint32_t *deadline, uint32_t period)
{
    uint32_t late = now - *deadline;
    if (late >= UINT32_C(0x80000000)) {
        return 0U;
    }
    uint32_t releases = late / period + 1U;
    *deadline += releases * period;
    return releases;
}

