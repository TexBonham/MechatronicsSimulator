/* STM32 H753 on Renode's reference platform: flash bank 1 and DTCM (platforms/cpus/stm32h7.repl). The constant and
 * debug blocks sit at fixed addresses the runtime reads (ADR 0019 decision 1 load checks, decision 3 debug channel). */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .mechsim_constants 0x08000400 : { KEEP(*(.mechsim_constants)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    /* NOLOAD sections first and .data last, so no section follows the AT > FLASH chain and none emits load bytes. */
    .mechsim_debug (NOLOAD) : { KEEP(*(.mechsim_debug)) . = ALIGN(16); } > DTCM
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > DTCM
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > DTCM AT > FLASH
    _sidata = LOADADDR(.data);
    PROVIDE(end = _edata);
    _estack = ORIGIN(DTCM) + LENGTH(DTCM);
}

ASSERT(ADDR(.mechsim_constants) == 0x08000400, "constant block address (FW-037)")
ASSERT(ADDR(.mechsim_debug) == 0x20000000, "debug block address (FW-037)")
ASSERT(SIZEOF(.isr_vector) <= 0x400, "vector table overlaps the constant block")
