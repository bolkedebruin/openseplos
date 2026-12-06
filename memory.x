MEMORY
{
  /* Bootloader occupies first 32K, firmware starts at 0x08008000.
     Ends at 0x0803D000: that page is the Seplos bootloader's "application
     valid" marker (erased by Modbus 0x1519, src/platform/boot.rs), followed by the
     config pages 0x0803E000 / 0x0803F000. Code must never land there. */
  FLASH : ORIGIN = 0x08008000, LENGTH = 212K

  /* STM32F105VC connectivity line: 64K SRAM.
     V1.43l's initial SP is 0x20004570, V1.5D's 0x20004BB8; V1.5D also
     reads a mailbox at 0x2000FFE0-0x2000FFF4 (0x08010070). */
  RAM   : ORIGIN = 0x20000000, LENGTH = 64K
}

/* Initial SP 32 bytes below the end of RAM, not at it: the Seplos
   bootloader's jump (0x08000CC4, firmware/seplos_bootloader.bin) sets MSP
   to the app's initial SP and then pops 16 bytes from the new stack, so
   at 0x20010000 it would read past the end of RAM and fault inside the
   bootloader, with no watchdog and the marker still set: stuck at every
   start (emulator with --seplos-bootloader: fault at 0x08000D00). The 32
   bytes also leave V1.5D's mailbox at 0x2000FFE0 alone. */
_stack_start = ORIGIN(RAM) + LENGTH(RAM) - 32;

/* The boot record, crash record and log ring (`.uninit`) must survive a
   reset: both bootloaders zero 0x20000000-0x2000197F at every start
   (bootloader/DESIGN.md), so `.uninit` must start above it. It does today
   only because `.bss` is large; without this check a smaller `.bss` would
   wipe the failed-start count at every start (no safe mode ever). */
ASSERT(ADDR(.uninit) >= 0x20001980, "memory.x: .uninit inside the RAM the bootloaders zero");
