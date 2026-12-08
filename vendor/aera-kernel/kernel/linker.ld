OUTPUT_FORMAT(elf64-x86-64)
ENTRY(kmain_trampoline)

PHDRS {
    limine_requests PT_LOAD FLAGS(0x06);
    text            PT_LOAD FLAGS(0x05);
    rodata          PT_LOAD FLAGS(0x04);
    data            PT_LOAD FLAGS(0x06);
}

SECTIONS {
    . = 0xffffffff80000000;

    .limine_requests : ALIGN(8) {
        KEEP(*(.limine_requests_start))
        /* Base revision MUST come first. */
        KEEP(*(.limine_requests_base_revision))
        /* Other requests follow in any order. */
        KEEP(*(.limine_requests))
        KEEP(*(.limine_requests_end))
    } :limine_requests

    . = ALIGN(4K);
    .text : { __text_start = .; *(.text .text.*) __text_end = .; } :text

    . = ALIGN(4K);
    .rodata : { __rodata_start = .; *(.rodata .rodata.*) __rodata_end = .; } :rodata

    . = ALIGN(4K);
    .data : { __data_start = .; *(.data .data.*) __data_end = .; } :data

    . = ALIGN(4K);
    .bss : { __bss_start = .; *(.bss .bss.*) *(COMMON) __bss_end = .; } :data
}
