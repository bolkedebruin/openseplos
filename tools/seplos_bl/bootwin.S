@ Boot window for the Seplos bootloader (firmware/seplos_bootloader.bin,
@ SHA-256 6c90b8fa...50d3): stay in download mode when an update tool asks
@ within WINDOW_MS of every start, so even a firmware that crashes at boot
@ can be replaced.
@
@ The bootloader's main (0x0800179C) sets up its download mode first
@ (0x080002FC: clocks, SysTick 1 kHz, UART4 at 19200), then calls the
@ marker check and jump (0x080002A8), then loops over its frame handlers
@ (0x08000580 bootloader frames, 0x08001714 the other frames) and its 60 s
@ idle timeout. patch.py turns that one call (at 0x080017AA) into a call
@ to `window`, which runs the same frame handlers for WINDOW_MS and then:
@   - a CRC-checked RFL arrived (0x08000580 sets 0x20000006 to 1 only for a
@     valid RFL, and WFE needs it): return into main's download loop;
@   - otherwise: the original marker check and jump, unchanged (it returns
@     when the marker is erased, so download mode follows as before).
@ Time base: 0x2000000C, which the SysTick handler (0x080007BC) increments
@ every ms and 0x08000580 clears on every valid bootloader frame (the 60 s
@ idle counter). Other traffic (Modbus polls from batlog) neither sets the
@ state byte nor stops the window.
@ After WFG the bootloader jumps from its WFG handler (0x08000694), not
@ through main: no window after an update.
@ Both RAM words are initialised at every start by the bootloader's
@ scatter load (0x20000000-0x2000002B from 0x08001A00, all zero).

    .syntax unified
    .cpu cortex-m3
    .thumb
    .text

    .ifndef WINDOW_MS
    .equ WINDOW_MS, 1000            @ patch.py --window-ms (emulator tests only)
    .endif
    .equ BL_RAM, 0x20000000         @ +6 state (1 = RFL seen), +0xC ms counter
    .equ BL_CTX, 0x2000002C         @ the frame handlers' context

    .global window
    .thumb_func
window:
    push    {r4, lr}
    ldr     r4, =BL_RAM
    movs    r0, #0
    str     r0, [r4, #12]           @ count the window from now
1:  ldr     r0, =BL_CTX
    bl      BL_FRAMES               @ 0x08000580, as main's loop
    ldr     r0, =BL_CTX
    bl      BL_OTHER                @ 0x08001714, as main's loop
    ldrb    r0, [r4, #6]
    cbnz    r0, 2f                  @ a valid RFL: stay in download mode
    ldr     r0, [r4, #12]
    cmp     r0, #WINDOW_MS
    blo     1b
    bl      BL_START_APP            @ 0x080002A8: marker check and jump, unchanged
2:  pop     {r4, pc}

    .ltorg
