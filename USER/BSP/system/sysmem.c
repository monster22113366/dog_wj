#include <errno.h>
#include <stddef.h>
#include <stdint.h>

extern uint8_t __heap_start__[], __heap_end__[];

void *_sbrk(ptrdiff_t increment)
{
    static uint8_t *heap_break = __heap_start__;
    const uintptr_t current = (uintptr_t)heap_break;
    const ptrdiff_t used = (ptrdiff_t)(current - (uintptr_t)__heap_start__);
    const ptrdiff_t available = (ptrdiff_t)((uintptr_t)__heap_end__ - current);

    if (increment < -used || increment > available) {
        errno = ENOMEM;
        return (void *)-1;
    }

    void *previous = heap_break;
    heap_break = (uint8_t *)(current + (uintptr_t)increment);
    return previous;
}
