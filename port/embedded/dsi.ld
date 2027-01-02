/* A DSi-mode loader must provide all 16 MiB of main RAM. This is deliberately
 * NOT an NTR linker layout. Reserve upper RAM for stack and mailbox. */
ENTRY(_start)
SECTIONS {
 . = 0x02000000;
 .text : { KEEP(*(.text.boot)) *(.text*) }
 .rodata : { *(.rodata*) }
 .ARM.exidx : { *(.ARM.exidx*) }
 .data : { *(.data*) *(.init_array*) *(.fini_array*) }
 . = ALIGN(8);
 .bss (NOLOAD) : { __bss_start = .; *(.bss*) *(COMMON) . = ALIGN(8); __bss_end = .; }
 /DISCARD/ : { *(.comment*) *(.note*) }
 ASSERT(__bss_end <= 0x02f80000, "16 MiB TWL RAM budget exceeded")
}
