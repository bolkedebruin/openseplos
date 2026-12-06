/* The OpenSeplos bootloader in a slot (bootloader/DESIGN.md). The memory
   file is generated per slot by build.rs. */
INCLUDE osbl_memory.x

ENTRY(osbl_reset);
EXTERN(OSBL_VECTORS);
EXTERN(OSBL_HEADER);

_stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  /* 16 core vectors, then the slot header at +0x40 (bootimage::slot). */
  .vector_table ORIGIN(FLASH) :
  {
    KEEP(*(.osbl_vectors));
    . = ORIGIN(FLASH) + 0x40;
    KEEP(*(.osbl_header));
    . = ORIGIN(FLASH) + 0x60;
  } > FLASH

  .text : ALIGN(4)
  {
    *(.text.osbl_reset);
    *(.text .text.*);
  } > FLASH

  .rodata : ALIGN(4)
  {
    *(.rodata .rodata.*);
    . = ALIGN(4);
  } > FLASH

  .data : ALIGN(4)
  {
    _sdata = .;
    *(.data .data.*);
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH
  _sidata = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {
    _sbss = .;
    *(.bss .bss.*);
    *(COMMON);
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /DISCARD/ :
  {
    *(.ARM.exidx .ARM.exidx.*);
    *(.ARM.extab .ARM.extab.*);
  }
}

ASSERT(SIZEOF(.vector_table) == 0x60, "vector table and header: 0x60 bytes");
ASSERT(_ebss + 0x500 <= _stack_top, "bootloader: less than 1.25 KB left for the stack");
