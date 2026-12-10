#ifndef DOG_WJ_LWIP_CC_H
#define DOG_WJ_LWIP_CC_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#define BYTE_ORDER LITTLE_ENDIAN
#define LWIP_PLATFORM_DIAG(x) do { } while (0)
#define LWIP_PLATFORM_ASSERT(x) do { (void)(x); abort(); } while (0)
#endif
