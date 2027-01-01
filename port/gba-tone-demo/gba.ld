ENTRY(_start)
MEMORY {
  ROM (rx) : ORIGIN = 0x08000000, LENGTH = 32M
  IWRAM (rwx) : ORIGIN = 0x03000000, LENGTH = 32K
}
SECTIONS {
  .rom : { KEEP(*(.gba_header)) KEEP(*(.text.boot)) *(.romsymbols) . = ALIGN(4); } > ROM
  .iwram : AT(LOADADDR(.rom) + SIZEOF(.rom)) {
    __iwram_start = .; *(.text*) *(.rodata*) *(.data*) . = ALIGN(4); __iwram_end = .;
  } > IWRAM
  __iwram_load = LOADADDR(.iwram);
  .bss (NOLOAD) : {
    __bss_start = .; *(.bss*) *(COMMON) . = ALIGN(4); __bss_end = .;
  } > IWRAM
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.comment*) *(.note*) }
  ASSERT(__bss_end <= 0x03007000, "IWRAM leaves less than 4 KiB stack")
}
