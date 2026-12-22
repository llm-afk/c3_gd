/* N32H473CEU8 App partition, SRAM3 in its reset system-SRAM mapping. */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08016000, LENGTH = 168K
    RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 188K
    STACK (rw) : ORIGIN = 0x2002F000, LENGTH = 4K
}

_estack = ORIGIN(STACK) + LENGTH(STACK);

PHDRS
{
    flash PT_LOAD FLAGS(5);
    ram   PT_LOAD FLAGS(6);
}

SECTIONS
{
    .isr_vector ORIGIN(FLASH) :
    {
        KEEP(*(.isr_vector))
    } > FLASH :flash

    .text :
    {
        *(.text .text.*)
        *(.rodata .rodata.*)
        KEEP(*(.init))
        KEEP(*(.fini))
    } > FLASH :flash

    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH :flash
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH :flash

    .preinit_array : ALIGN(4)
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH :flash
    .init_array : ALIGN(4)
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH :flash
    .fini_array : ALIGN(4)
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH :flash

    .data : ALIGN(4)
    {
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH :ram
    _sidata = LOADADDR(.data);
    __image_end = LOADADDR(.data) + SIZEOF(.data);
    ASSERT(__image_end + 39 <= ORIGIN(FLASH) + LENGTH(FLASH), "App plus BIN trailer exceeds Flash")

    /* Reset_Handler clears .bss in RAM; it has no load image. */
    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(8);
        _ebss = .;
        PROVIDE(end = .);
    } > RAM :NONE

    ASSERT(g_pfnVectors == ORIGIN(FLASH), "Vector table must start at the Flash base")
    ASSERT((_estack & 7) == 0, "MSP must be 8-byte aligned")
}
