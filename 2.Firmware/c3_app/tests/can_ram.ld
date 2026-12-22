/* Standalone simulator. No Flash, no startup code or platform device drivers. */
ENTRY(ram_start)
MEMORY {
    SIM (rwx) : ORIGIN = 0x20010000, LENGTH = 112K
    TRACE (rw) : ORIGIN = 0x2002C000, LENGTH = 4K
}
SECTIONS {
    .text : { *(.text.ram_start) *(.text*) *(.rodata*) } >SIM
    .ARM.exidx : { *(.ARM.exidx*) } >SIM
    .data : { *(.data*) } >SIM
    .bss (NOLOAD) : { . = ALIGN(8); __bss_start__ = .; *(.bss*) *(COMMON) . = ALIGN(8); __bss_end__ = .; } >SIM
    .report (NOLOAD) : { KEEP(*(.report)) } >TRACE
    end = __bss_end__;
}
