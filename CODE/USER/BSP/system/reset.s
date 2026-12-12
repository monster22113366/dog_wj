#if !defined(STM32H723xx) || !defined(USE_PWR_LDO_SUPPLY)
#error "S01 reset requires the STM32H723 LDO supply configuration"
#endif

    .syntax unified
    .cpu cortex-m7
    .thumb

    /* 在 C 环境及 SRAM 可用前使用 STM32H723 PWR 寄存器。 */
    .equ PWR_BASE,             0x58024800
    .equ PWR_CSR1,             0x04
    .equ PWR_CR3,              0x0c
    .equ PWR_CR3_SUPPLY_MASK,   0x3f
    .equ PWR_CR3_LDOEN,        0x02
    .equ PWR_CSR1_ACTVOSRDY,   0x2000

    /* CubeMX 提供向量表和弱定义 Reset_Handler。 */
    .section .text.Reset_Handler,"ax",%progbits
    .global Reset_Handler
    .type Reset_Handler, %function
    .thumb_func
Reset_Handler:
    /* Run* 阶段禁止写 SRAM，仅通过寄存器配置供电。 */
    ldr     r0, =PWR_BASE
    ldr     r1, [r0, #PWR_CR3]
    bic     r1, r1, #PWR_CR3_SUPPLY_MASK
    orr     r1, r1, #PWR_CR3_LDOEN
    str     r1, [r0, #PWR_CR3]
.Lwait_run:
    ldr     r1, [r0, #PWR_CSR1]
    tst     r1, #PWR_CSR1_ACTVOSRDY
    beq     .Lwait_run

    ldr     sp, =_estack

    /* 在调用函数或使用栈前首写 DTCM ECC 字。 */
    ldr     r0, =__stack_limit__
    ldr     r1, =_estack
    movs    r2, #0
.Lstack:
    str     r2, [r0], #4
    cmp     r0, r1
    blo     .Lstack
    dsb

    bl      SystemInit
    bl      bsp_system_early_init

    /* D-Cache 关闭时以对齐双字写入初始化 64 位 AXI ECC。
       覆盖 BSS、Heap 及所有缓存行尾部。 */
    ldr     r0, =__axi_start__
    ldr     r1, =__heap_end__
    movs    r2, #0
    movs    r3, #0
.Laxi:
    strd    r2, r3, [r0], #8
    cmp     r0, r1
    blo     .Laxi
    dsb

    /* 在已初始化 ECC 的区域恢复带初值的数据。 */
    ldr     r0, =_sdata
    ldr     r1, =_edata
    ldr     r2, =_sidata
.Ldata:
    cmp     r0, r1
    bhs     .Lruntime
    ldr     r3, [r2], #4
    str     r3, [r0], #4
    b       .Ldata
.Lruntime:
    dsb
    bl      __libc_init_array
    bl      main
.Lhalt:
    b       .Lhalt
    .size Reset_Handler, .-Reset_Handler
    .ltorg

    .section .note.GNU-stack,"",%progbits
