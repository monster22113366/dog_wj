#include "s01_test.h"

#include <stdbool.h>
#include <stdlib.h>

#include "dwt.h"
#include "main.h"

enum {
    S01_CLOCK = 1U << 0,
    S01_AXI_DATA = 1U << 1,
    S01_AXI_BSS = 1U << 2,
    S01_AXI_HEAP = 1U << 3,
    S01_DTCM_BSS = 1U << 4,
    S01_DTCM_STACK = 1U << 5,
    S01_D2_DMA = 1U << 6,
    S01_D2_RTT = 1U << 7,
    S01_D2_SRAM2 = 1U << 8,
    S01_ITCM = 1U << 9,
    S01_D3_SRAM4 = 1U << 10,
    S01_DWT = 1U << 11,
};

typedef struct {
    uint32_t done;
    uint32_t failures;
    uint32_t hal_core_hz;
    uint32_t cmsis_core_hz;
    uint32_t hclk_hz;
    uint32_t systick_reload;
    uint32_t cycles;
    float elapsed_us;
    float us_per_550000_cycles;
    uintptr_t stack_probe_address;
    uintptr_t heap_probe_address;
    uintptr_t heap_tail_address;
} s01_result_t;

volatile s01_result_t s01_result __attribute__((section(".dtcm_bss.s01")));
static volatile uint32_t axi_data = 0x13579BDFU;
static volatile uint32_t axi_bss;
static volatile uint32_t dtcm_bss __attribute__((section(".dtcm_bss.s01")));
static volatile uint32_t dma_word __attribute__((section(".dma_buffer.s01"), aligned(32)));
static volatile uint32_t rtt_word __attribute__((section(".rtt_buffer.s01"), aligned(32)));
static volatile uint32_t sram2_word __attribute__((section(".s01_sram2")));
static volatile uint64_t itcm_word __attribute__((section(".s01_itcm"), aligned(8)));
static volatile uint32_t sram4_word __attribute__((section(".s01_sram4")));
extern uint8_t __stack_limit__[], _estack[];

static bool check_word(volatile uint32_t *word, uint32_t expected, bool cacheable)
{
    bool initial_ok = *word == expected;
    *word = 0xA5C35A3CU;
    if (cacheable) {
        uintptr_t line = (uintptr_t)word & ~(uintptr_t)31;
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)line, 32);
    }
    return (*word == 0xA5C35A3CU) && initial_ok;
}

static bool check_heap(void)
{
    /* Touch only two words in our allocation, crossing into the second MPU region. */
    const size_t tail = 256U * 1024U / sizeof(uint32_t);
    uint32_t *allocation = malloc((tail + 1U) * sizeof(*allocation));
    if (allocation == NULL) {
        return false;
    }

    s01_result.heap_probe_address = (uintptr_t)allocation;
    s01_result.heap_tail_address = (uintptr_t)&allocation[tail];
    /* malloc may reuse a live free-list block, so start with our own values. */
    volatile uint32_t *first = allocation;
    volatile uint32_t *last = &allocation[tail];
    *first = 0U;
    *last = 0U;
    bool first_ok = check_word(first, 0U, true);
    bool last_ok = check_word(last, 0U, true);
    free(allocation);
    return first_ok && last_ok;
}

void s01_test_run(void)
{
    uint32_t failures = 0U;
    s01_result.hal_core_hz = SystemCoreClock;
    s01_result.hclk_hz = HAL_RCC_GetHCLKFreq();
    SystemCoreClockUpdate();
    s01_result.cmsis_core_hz = SystemCoreClock;
    s01_result.systick_reload = SysTick->LOAD;
    if (s01_result.hal_core_hz != 550000000U || SystemCoreClock != 550000000U ||
        s01_result.hclk_hz != 275000000U || s01_result.systick_reload != 549999U) {
        failures |= S01_CLOCK;
    }

    uint32_t start = dwt_get_cycles();
    volatile uint32_t stack_probe = 0U;
    s01_result.stack_probe_address = (uintptr_t)&stack_probe;
    if (s01_result.stack_probe_address < (uintptr_t)__stack_limit__ ||
        s01_result.stack_probe_address >= (uintptr_t)_estack ||
        !check_word(&stack_probe, 0U, false)) {
        failures |= S01_DTCM_STACK;
    }
    if (!check_word(&axi_data, 0x13579BDFU, true)) {
        failures |= S01_AXI_DATA;
    }
    if (!check_word(&axi_bss, 0U, true)) {
        failures |= S01_AXI_BSS;
    }
    if (!check_heap()) {
        failures |= S01_AXI_HEAP;
    }
    if (!check_word(&dtcm_bss, 0U, false)) {
        failures |= S01_DTCM_BSS;
    }
    if (!check_word(&dma_word, 0U, false)) {
        failures |= S01_D2_DMA;
    }
    if (!check_word(&rtt_word, 0U, false)) {
        failures |= S01_D2_RTT;
    }

    /* These test-only NOLOAD objects are initialized before any read. */
    sram2_word = 0U;
    sram4_word = 0U;
    const uint64_t itcm_pattern = UINT64_C(0x0123456789ABCDEF);
    itcm_word = itcm_pattern;
    __DSB();
    if (!check_word(&sram2_word, 0U, false)) {
        failures |= S01_D2_SRAM2;
    }
    if (!check_word(&sram4_word, 0U, false)) {
        failures |= S01_D3_SRAM4;
    }
    if (itcm_word != itcm_pattern) {
        failures |= S01_ITCM;
    }

    s01_result.cycles = dwt_elapsed_cycles(start);
    s01_result.elapsed_us = dwt_cycles_to_us(s01_result.cycles);
    s01_result.us_per_550000_cycles = dwt_cycles_to_us(550000U);
    if (s01_result.cycles == 0U || s01_result.us_per_550000_cycles < 999.9f ||
        s01_result.us_per_550000_cycles > 1000.1f) {
        failures |= S01_DWT;
    }

    s01_result.failures = failures;
    __DSB();
    s01_result.done = 0x53303121U; /* "S01!" */
    __DSB();
}
