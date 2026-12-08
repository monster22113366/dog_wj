#ifndef APP_PERIODIC_H
#define APP_PERIODIC_H

#include <stdint.h>

/* Consume elapsed releases and advance to the first future deadline.
 * Period must be nonzero. Compare times within half the tick range. */
uint32_t app_periodic_due(uint32_t now, uint32_t *deadline, uint32_t period);

#endif
