#include "system.h"

#include "dwt.h"
#include "main.h"

extern const uint32_t g_pfnVectors[];
extern uint32_t __dtcm_bss_start__[], __dtcm_bss_end__[];
extern uint32_t __dma_buffer_start__[], __dma_buffer_end__[];
extern uint32_t __rtt_buffer_start__[], __rtt_buffer_end__[];

static const ARM_MPU_Region_t regions[] = {
    /* Flash 可执行，只读，使用普通直写属性。 */
    { ARM_MPU_RBAR(0, D1_AXIFLASH_BASE),
      ARM_MPU_RASR(0, ARM_MPU_AP_RO, 0, 0, 1, 0, 0, ARM_MPU_REGION_SIZE_1MB) },
    /* ITCM 和 DTCM 均使用普通非缓存属性，ITCM 可执行。 */
    { ARM_MPU_RBAR(1, D1_ITCMRAM_BASE),
      ARM_MPU_RASR(0, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0, ARM_MPU_REGION_SIZE_64KB) },
    { ARM_MPU_RBAR(2, D1_DTCMRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0, ARM_MPU_REGION_SIZE_128KB) },
    /* AXI 使用普通回写、读写分配、非共享属性。 */
    { ARM_MPU_RBAR(3, D1_AXISRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 1, 1, 0, ARM_MPU_REGION_SIZE_256KB) },
    { ARM_MPU_RBAR(4, D1_AXISRAM_BASE + 256UL * 1024UL),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 1, 1, 0, ARM_MPU_REGION_SIZE_64KB) },
    /* D2 SRAM1/2 和 D3 SRAM4 使用普通非缓存属性，禁止执行。 */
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
    /* 条件不符时，在访问共享 AXI RAM 或切到 550 MHz 前停机。 */
    const uint32_t option_mask = FLASH_OPTSR2_CPUFREQ_BOOST | FLASH_OPTSR2_TCM_AXI_SHARED;
    if ((FLASH->OPTSR2_CUR & option_mask) != FLASH_OPTSR2_CPUFREQ_BOOST) {
        Error_Handler();
    }

    /* 按 RM0468，275 MHz AXI 需要 WRHIGHFREQ=11。HAL 单独配置 LATENCY。 */
    SET_BIT(FLASH->ACR, FLASH_ACR_WRHIGHFREQ);
    SCB->VTOR = (uint32_t)(uintptr_t)g_pfnVectors;
    __DSB();
    __ISB();

    ARM_MPU_Disable();
    ARM_MPU_Load(regions, sizeof(regions) / sizeof(regions[0]));
    /* 未单独映射的特权访问沿用 Arm 默认属性，包含 MMIO。 */
    ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
    SCB->SHCSR |= SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;

    RCC->AHB2ENR |= RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN;
    (void)RCC->AHB2ENR; /* 访问 D2 SRAM 前等待 RCC 使能生效。 */
    zero_ecc_words(__dtcm_bss_start__, __dtcm_bss_end__);
    zero_ecc_words(__dma_buffer_start__, __dma_buffer_end__);
    zero_ecc_words(__rtt_buffer_start__, __rtt_buffer_end__);
    __DSB();
}

void bsp_system_init(void)
{
    /* CMSIS 在启用缓存时执行失效操作和所需屏障。 */
    SCB_EnableICache();
    SCB_EnableDCache();
    dwt_init();
}
