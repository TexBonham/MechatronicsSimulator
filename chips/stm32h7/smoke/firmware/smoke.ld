/* Smoke-test firmware for the overlay feasibility check (ADR 0019 decision 0); not the gantry's. */
ENTRY(smoke_reset)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .mailbox (NOLOAD) : { KEEP(*(.mailbox)) . = ALIGN(256); } > DTCM
    .data : { smoke_data_start = .; *(.data*) smoke_data_end = .; } > DTCM AT > FLASH
    smoke_data_load = LOADADDR(.data);
    .bss (NOLOAD) : { smoke_bss_start = .; *(.bss*) *(COMMON) smoke_bss_end = .; } > DTCM
    smoke_stack_top = ORIGIN(DTCM) + LENGTH(DTCM);
}
