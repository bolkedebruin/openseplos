/* Stage 0 (bootloader/DESIGN.md): from the end of the boot window to the
   end of page 3, entered by falling through the window's literal pool.
   No RAM of its own: it runs on the Seplos bootloader's stack. */
MEMORY
{
  STAGE0 : ORIGIN = 0x08001C2C, LENGTH = 980
  NORAM : ORIGIN = 0x20000000, LENGTH = 0
}

ENTRY(stage0_entry);

SECTIONS
{
  .text ORIGIN(STAGE0) :
  {
    KEEP(*(.stage0_entry));
    *(.text .text.*);
    *(.rodata .rodata.*);
    . = ALIGN(4);
  } > STAGE0

  .data : { *(.data .data.*); } > NORAM
  .bss (NOLOAD) : { *(.bss .bss.*); *(COMMON); } > NORAM

  /DISCARD/ :
  {
    *(.ARM.exidx .ARM.exidx.*);
    *(.ARM.extab .ARM.extab.*);
  }
}

ASSERT(ADDR(.text) == 0x08001C2C, "stage 0 must start right after the window");
ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "stage 0 has no RAM of its own");
