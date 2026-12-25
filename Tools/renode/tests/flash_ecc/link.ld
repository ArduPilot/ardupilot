ENTRY(run)
MEMORY { RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 120K }
SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > RAM
    .text : { *(.text*) *(.rodata*) } > RAM
    .data : { *(.data*) } > RAM
    .bss : { *(.bss*) *(COMMON) } > RAM
}
