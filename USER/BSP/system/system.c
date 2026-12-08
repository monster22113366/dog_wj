#include "system.h"

#include "dwt.h"
#include "main.h"

extern const uint32_t g_pfnVectors[];
extern uint32_t __dtcm_bss_start__[], __dtcm_bss_end__[];
extern uint32_t __dma_buffer_start__[], __dma_buffer_end__[];
extern uint32_t __rtt_buffer_start__[], __rtt_buffer_end__[];

static const ARM_MPU_Region_t regions[] = {
    /* Flash: executable, read-only, Normal write-through. */
    { ARM_MPU_RBAR(0, D1_AXIFLASH_BASE),
      ARM_MPU_RASR(0, ARM_MPU_AP_RO, 0, 0, 1, 0, 0, ARM_MPU_REGION_SIZE_1MB) },
    /* ITCM and DTCM: Normal non-cacheable, with execution permitted in ITCM. */
    { ARM_MPU_RBAR(1, D1_ITCMRAM_BASE),
      ARM_MPU_RASR(0, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0, ARM_MPU_REGION_SIZE_64KB) },
    { ARM_MPU_RBAR(2, D1_DTCMRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0, ARM_MPU_REGION_SIZE_128KB) },
    /* AXI: Normal write-back, read/write allocate, non-shareable. */
    { ARM_MPU_RBAR(3, D1_AXISRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 1, 1, 0, ARM_MPU_REGION_SIZE_256KB) },
    { ARM_MPU_RBAR(4, D1_AXISRAM_BASE + 256UL * 1024UL),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 1, 1, 0, ARM_MPU_REGION_SIZE_64KB) },
    /* D2 SRAM1/2 and D3 SRAM4: Normal non-cacheable, execute-never. */
    { ARM_MPU_RBAR(5, D2_AHBSRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 1, 0, 0, 0, ARM_MPU_REGION_SIZE_32KB) },
    { ARM_MPU_RBAR(6, D3_SRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0, ARM_MPU_REGION_SIZE_16KB) },
};

static void zero_ecc_words(uint32_t *start, uint32_t *end)
{
    for (uintptr_t address = (uintptr_t)start; address < (uintptr_t)end;
         address += sizeof(uint32_t)) {
        *(volatile uint32_t *)address = 0U;
    }
}

void bsp_system_early_init(void)
{
    /* Stop before using shared AXI RAM or switching to 550 MHz. */
    const uint32_t option_mask = FLASH_OPTSR2_CPUFREQ_BOOST | FLASH_OPTSR2_TCM_AXI_SHARED;
    if ((FLASH->OPTSR2_CUR & option_mask) != FLASH_OPTSR2_CPUFREQ_BOOST) {
        Error_Handler();
    }

    /* RM0468 requires WRHIGHFREQ=11 at 275 MHz AXI. HAL sets LATENCY separately. */
    SET_BIT(FLASH->ACR, FLASH_ACR_WRHIGHFREQ);
    SCB->VTOR = (uint32_t)(uintptr_t)g_pfnVectors;
    __DSB();
    __ISB();

    ARM_MPU_Disable();
    ARM_MPU_Load(regions, sizeof(regions) / sizeof(regions[0]));
    /* Unmapped privileged accesses retain the Arm default map, including MMIO. */
    ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
    SCB->SHCSR |= SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;

    RCC->AHB2ENR |= RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN;
    (void)RCC->AHB2ENR; /* RCC enable propagation before accessing D2 SRAM. */
    zero_ecc_words(__dtcm_bss_start__, __dtcm_bss_end__);
    zero_ecc_words(__dma_buffer_start__, __dma_buffer_end__);
    zero_ecc_words(__rtt_buffer_start__, __rtt_buffer_end__);
    __DSB();
}

void bsp_system_init(void)
{
    /* CMSIS invalidates each cache and issues the required barriers on enable. */
    SCB_EnableICache();
    SCB_EnableDCache();
    dwt_init();
}
