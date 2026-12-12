ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    ITCM  (xrw) : ORIGIN = 0x00000000, LENGTH = 64K
    DTCM  (rw)  : ORIGIN = 0x20000000, LENGTH = 128K
    AXI   (rw)  : ORIGIN = 0x24000000, LENGTH = 320K
    D2    (rw)  : ORIGIN = 0x30000000, LENGTH = 32K
    D3    (rw)  : ORIGIN = 0x38000000, LENGTH = 16K
}

_Min_Heap_Size = 0x200;
_Min_Stack_Size = 0x400;
_estack = ORIGIN(DTCM) + LENGTH(DTCM);
__stack_limit__ = _estack - _Min_Stack_Size;
__axi_start__ = ORIGIN(AXI);

SECTIONS
{
    .isr_vector :
    {
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        *(.text .text.* .glue_7 .glue_7t .eh_frame)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    .rodata : { *(.rodata .rodata.*) } > FLASH
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH

    .preinit_array (READONLY) : ALIGN(4)
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array .preinit_array.*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH

    .init_array (READONLY) : ALIGN(4)
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH

    .fini_array (READONLY) : ALIGN(4)
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH
    __flash_resident_end__ = ADDR(.fini_array) + SIZEOF(.fini_array);

    .data : ALIGN(8)
    {
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(8);
        _edata = .;
    } > AXI AT> FLASH
    _sidata = LOADADDR(.data);

    .bss (NOLOAD) : ALIGN(8)
    {
        _sbss = .;
        __bss_start__ = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(8);
        _ebss = .;
        __bss_end__ = .;
    } > AXI

    .heap (NOLOAD) : ALIGN(8)
    {
        __heap_start__ = .;
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = ABSOLUTE(ORIGIN(AXI) + LENGTH(AXI));
        __heap_end__ = .;
    } > AXI

    .dtcm_bss (NOLOAD) : ALIGN(8)
    {
        __dtcm_bss_start__ = .;
        KEEP(*(.dtcm_bss .dtcm_bss.*))
        . = ALIGN(8);
        __dtcm_bss_end__ = .;
    } > DTCM

    .stack __stack_limit__ (NOLOAD) : ALIGN(8)
    {
        . += _Min_Stack_Size;
    } > DTCM

    .dma_buffer (NOLOAD) : ALIGN(32)
    {
        __dma_buffer_start__ = .;
        KEEP(*(.dma_buffer .dma_buffer.*))
        . = ALIGN(32);
        __dma_buffer_end__ = .;
    } > D2

    .rtt_buffer (NOLOAD) : ALIGN(32)
    {
        __rtt_buffer_start__ = .;
        KEEP(*(.rtt_buffer .rtt_buffer.*))
        . = ALIGN(32);
        __rtt_buffer_end__ = .;
    } > D2

    /* Small scratch objects exist only with S01_SELF_TEST enabled. */
    .s01_itcm (NOLOAD) : ALIGN(8) { *(.s01_itcm) } > ITCM
    .s01_sram2 (ORIGIN(D2) + LENGTH(D2) - 32) (NOLOAD) :
        ALIGN(32) { *(.s01_sram2) } > D2
    .s01_sram4 (NOLOAD) : ALIGN(4) { *(.s01_sram4) } > D3

    .unsupported_ramfunc : { KEEP(*(.RamFunc .RamFunc.*)) } > FLASH
    .ARM.attributes 0 : { *(.ARM.attributes) }
}

ASSERT(ADDR(.isr_vector) == ORIGIN(FLASH), "Flash vector table moved")
ASSERT(_sidata + SIZEOF(.data) <= ORIGIN(FLASH) + LENGTH(FLASH), "Flash overflow")
ASSERT(__heap_start__ >= _ebss && __heap_end__ - __heap_start__ >= _Min_Heap_Size,
       "AXI SRAM overflow or heap below its minimum size")
ASSERT((__axi_start__ & 7) == 0 && (__heap_end__ & 7) == 0,
       "AXI ECC clear requires doubleword-aligned bounds")
ASSERT(__dtcm_bss_end__ <= __stack_limit__ && (__stack_limit__ & 7) == 0,
       "DTCM BSS overlaps stack or stack is misaligned")
ASSERT(ADDR(.stack) + SIZEOF(.stack) == _estack, "Invalid MSP stack bounds")
ASSERT(__dma_buffer_end__ <= __rtt_buffer_start__ &&
       __rtt_buffer_end__ <= ORIGIN(D2) + LENGTH(D2), "D2 buffer bounds")
ASSERT(SIZEOF(.s01_sram2) == 0 || __rtt_buffer_end__ <= ADDR(.s01_sram2),
       "D2 buffers overlap the optional SRAM2 probe")
ASSERT(((__dma_buffer_start__ | __dma_buffer_end__ |
         __rtt_buffer_start__ | __rtt_buffer_end__) & 31) == 0,
       "D2 buffers require 32-byte-aligned bounds")
ASSERT(SIZEOF(.unsupported_ramfunc) == 0, "RamFunc requires an executable RAM layout")
