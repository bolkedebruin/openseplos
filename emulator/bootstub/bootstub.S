@ The OpenSeplos boot stand-in: a clean-room image for 0x08000000-0x08007FFF
@ (the Seplos bootloader's pages) for the emulator and CI. It is not the
@ Seplos bootloader and holds none of its code: it only keeps the contract
@ the applications and the OpenSeplos bootloader's stage 0 rely on, as
@ written down in CLAUDE.md and bootloader/DESIGN.md, with the steps of
@ bootloader/src/hw.rs (the Rust bootloader starts up the same way).
@
@ Start-up: interrupts masked, the 48 MHz PLL (HSE 8 MHz), every MOSFET gate
@ low and the power hold PE9 high, the LED bar off, SysTick at 1 kHz with
@ its interrupt enabled, UART4 at 19200. Then, at 0x080017AA, the call of
@ the window (0x08001C00), which calls the marker check (marker word 0 at
@ 0x0803D000):
@
@   "BOOT"          the application at 0x08008000 with the Seplos contract:
@                   the pre-jump deinit, VTOR 0x08000000, PRIMASK set, MSP
@                   from the application's table and 16 bytes popped from it
@                   (ldmia sp!, {r4-r6, lr}), its reset vector;
@   anything else   the window's `pop {r4, pc}` (0x08001C26): back to the
@                   download loop. Once the OpenSeplos install has zeroed
@                   that half-word (tools/osbl/osbl.py install_ops, step s4;
@                   emulator/bootstub/mkflash.py), the window falls through
@                   into stage 0 (0x08001C2C) with its frame {r4, lr} on the
@                   stack, as on the real pack; stage 0's own fall-back
@                   (`pop {r4, pc}`) returns to the download loop.
@
@ The layout the install and the firmware's update channel check is kept
@ (bootimage::layout, bootimage::install::window_reached): the call at
@ 0x080017AA, the window 0x08001C00-0x08001C2B with its pop at 0x08001C26
@ (and a nop where the real window has its `bcc`, 0x08001C20), erased flash
@ for the landing pad (0x08001B24) and stage 0. Fixed addresses:
@   0x080002A8  marker check: the application on "BOOT", else returns
@               (the window and the landing pad call it)
@   0x080002D8  the pre-jump deinit (AAPCS; stage 0 calls it)
@   0x08000340  the download loop (the emulator logs it)
@   0x080017AA  bl window; then the download loop
@   0x08001C00  the window
@
@ Not modelled: the Seplos download mode (the update protocol on UART4) and
@ the boot window's listening. The download loop only idles; the emulator
@ says so. Unused flash is erased (0xFF).
@
@ Build: emulator/bootstub/build.sh (GNU binutils for arm-none-eabi).
@ SPDX-License-Identifier: MIT

    .syntax unified
    .cpu cortex-m3
    .thumb

    .equ RCC,           0x40021000
    .equ RCC_CR,        0x00
    .equ RCC_CFGR,      0x04
    .equ RCC_CIR,       0x08
    .equ RCC_AHBENR,    0x14
    .equ RCC_APB2ENR,   0x18
    .equ RCC_APB1ENR,   0x1C
    .equ RCC_CFGR2,     0x2C
    .equ FLASH_ACR,     0x40022000
    .equ AFIO_MAPR,     0x40010004
    .equ GPIOA,         0x40010800
    .equ GPIOB,         0x40010C00
    .equ GPIOC,         0x40011000
    .equ GPIOD,         0x40011400
    .equ GPIOE,         0x40011800
    .equ GPIO_BSRR,     0x10
    .equ GPIO_BRR,      0x14
    .equ UART4,         0x40004C00
    .equ USART_SR,      0x00
    .equ USART_DR,      0x04
    .equ USART_BRR,     0x08
    .equ USART_CR1,     0x0C
    .equ USART_CR2,     0x10
    .equ USART_CR3,     0x14
    .equ DMA2_CH5_CCR,  0x40020458
    .equ SYST_CSR,      0xE000E010
    .equ SYST_RVR,      0xE000E014
    .equ SYST_CVR,      0xE000E018
    .equ SCB_VTOR,      0xE000ED08
    .equ SCB_SHPR3,     0xE000ED20
    .equ FLASH_BASE,    0x08000000
    .equ APP_BASE,      0x08008000
    .equ MARKER,        0x0803D000
    .equ BOOT_WORD,     0x424F4F54      @ "BOOT" as the bytes T O O B
    .equ BL_STACK,      0x20001980      @ the Seplos bootloader's initial SP

    @ GPIO CNF|MODE nibbles
    .equ OUT_PP_2MHZ,   0x2
    .equ IN_FLOAT,      0x4
    .equ IN_PULL,       0x8
    .equ AF_PP_50MHZ,   0xB

    .macro PIN_MODE port, pin, cfg
    ldr r0, =\port
    movs r1, #\pin
    movs r2, #\cfg
    bl pin_mode
    .endm

    .macro PIN_LOW port, pin
    ldr r0, =\port
    ldr r1, =(1 << \pin)
    str r1, [r0, #GPIO_BRR]
    .endm

    .macro PIN_HIGH port, pin
    ldr r0, =\port
    ldr r1, =(1 << \pin)
    str r1, [r0, #GPIO_BSRR]
    .endm

    @ Wait (bounded, 0x40000 polls) until (RCC register & mask) == value;
    @ on a timeout branch to fail. r4 = RCC; clobbers r0, r1, r5.
    .macro RCC_WAIT reg, mask, value, fail
    ldr r5, =0x40000
9:  ldr r0, [r4, #\reg]
    and r0, r0, #\mask
    cmp r0, #\value
    beq 8f
    subs r5, r5, #1
    bne 9b
    b \fail
8:
    .endm

    .section .text, "ax"

@ ---------------------------------------------------------------- vectors
vectors:
    .word BL_STACK
    .word reset
    .rept 13                    @ NMI .. PendSV
    .word fault
    .endr
    .word systick               @ SysTick
    .rept 68                    @ the connectivity line's 68 interrupts
    .word fault
    .endr

    .global reset
    .type reset, %function
    .thumb_func
reset:
    b.w init

    .type fault, %function
    .thumb_func
fault:
    b fault

    .type systick, %function
    .thumb_func
systick:
    bx lr

    .balign 4, 0xFF
signature:
    .ascii "OpenSeplos boot stand-in 1\0"

@ ---------------------------------------------------------- marker check
    .org 0x2A8, 0xFF
    .global marker_check
    .type marker_check, %function
    .thumb_func
marker_check:
    ldr r0, =MARKER
    ldr r0, [r0]
    ldr r1, =BOOT_WORD
    cmp r0, r1
    it ne
    bxne lr
    b.w start_app
    .ltorg

@ ------------------------------------------------------- pre-jump deinit
@ UART4's DMA request and the UART off, its DMA channel off, PC10/PC11
@ pulled down, the DMA clocks off; AFIO and PWR clocks on.
    .org 0x2D8, 0xFF
    .global seplos_deinit
    .type seplos_deinit, %function
    .thumb_func
seplos_deinit:
    ldr r2, =UART4
    ldr r0, [r2, #USART_CR3]
    bic r0, r0, #0x80
    str r0, [r2, #USART_CR3]
    ldr r0, [r2, #USART_CR1]
    bic r0, r0, #(1 << 13)
    str r0, [r2, #USART_CR1]
    ldr r2, =DMA2_CH5_CCR
    ldr r0, [r2]
    bic r0, r0, #1
    str r0, [r2]
    ldr r2, =GPIOC
    mov r0, #((1 << 10) | (1 << 11))
    str r0, [r2, #GPIO_BRR]
    ldr r0, [r2, #4]            @ CRH: pins 10 and 11 input with pull
    bic r0, r0, #0xFF00
    orr r0, r0, #((IN_PULL << 8) | (IN_PULL << 12))
    str r0, [r2, #4]
    ldr r2, =RCC
    ldr r0, [r2, #RCC_AHBENR]
    bic r0, r0, #3
    str r0, [r2, #RCC_AHBENR]
    ldr r0, [r2, #RCC_APB2ENR]
    orr r0, r0, #1
    str r0, [r2, #RCC_APB2ENR]
    ldr r0, [r2, #RCC_APB1ENR]
    orr r0, r0, #(1 << 28)
    str r0, [r2, #RCC_APB1ENR]
    bx lr
    .ltorg

@ --------------------------------------------------------- download loop
@ Where the Seplos bootloader would run its download mode. Interrupts as
@ stage 0 leaves them (SysTick ticks into the handler above).
    .org 0x340, 0xFF
    .global download
    .type download, %function
    .thumb_func
download:
    wfi
    b download

@ ------------------------------------------------------------- start-up
    .type init, %function
    .thumb_func
init:
    cpsid i
    ldr r0, =BL_STACK
    msr msp, r0
    bl clocks
    bl safe_outputs
    bl leds
    bl systick_start
    bl uart4_init
    movs r4, #0
    b.w main_call

@ The application with the Seplos contract.
    .type start_app, %function
    .thumb_func
start_app:
    cpsid i
    bl seplos_deinit
    ldr r3, =SCB_VTOR
    ldr r2, =FLASH_BASE
    str r2, [r3]
    ldr r2, =APP_BASE
    ldr r0, [r2]
    ldr r1, [r2, #4]
    msr msp, r0
    ldmia sp!, {r4, r5, r6, lr}
    bx r1
    .ltorg

@ pin_mode(r0 = port, r1 = pin, r2 = CNF|MODE); clobbers r0-r3, r12.
    .type pin_mode, %function
    .thumb_func
pin_mode:
    cmp r1, #8
    itt hs
    addhs r0, r0, #4
    subhs r1, r1, #8
    lsls r1, r1, #2
    ldr r3, [r0]
    mov r12, #0xF
    lsl r12, r12, r1
    bic r3, r3, r12
    lsl r2, r2, r1
    orr r3, r3, r2
    str r3, [r0]
    bx lr

@ CMSIS SystemInit and the 48 MHz PLL: HSE 8 MHz -> PREDIV2 /2 -> PLL2 x10
@ -> PREDIV1 /5 -> PLL x6; HCLK /1, PCLK2 /1, PCLK1 /2; one flash wait
@ state. Skipped when that PLL already is the clock. No HSE, or a PLL that
@ does not lock: HSI 8 MHz.
    .type clocks, %function
    .thumb_func
clocks:
    push {r4, r5, lr}
    ldr r4, =RCC
    ldr r0, [r4, #RCC_CFGR]
    and r1, r0, #0xC
    cmp r1, #8
    bne 1f
    and r1, r0, #0x3F0000
    cmp r1, #0x110000
    bne 1f
    ldr r1, [r4, #RCC_CFGR2]
    ldr r2, =0x10FFF
    and r1, r1, r2
    ldr r2, =0x10814
    cmp r1, r2
    beq clocks_done
1:  ldr r0, [r4, #RCC_CR]           @ SystemInit
    orr r0, r0, #1
    str r0, [r4, #RCC_CR]
    ldr r0, [r4, #RCC_CFGR]
    ldr r1, =0xF0FF0000
    and r0, r0, r1
    str r0, [r4, #RCC_CFGR]
    ldr r0, [r4, #RCC_CR]
    ldr r1, =0xFEF6FFFF
    and r0, r0, r1
    str r0, [r4, #RCC_CR]
    ldr r0, [r4, #RCC_CR]
    bic r0, r0, #(1 << 18)
    str r0, [r4, #RCC_CR]
    ldr r0, [r4, #RCC_CFGR]
    bic r0, r0, #0x7F0000
    str r0, [r4, #RCC_CFGR]
    ldr r0, [r4, #RCC_CR]
    ldr r1, =0x14000000
    bic r0, r0, r1
    str r0, [r4, #RCC_CR]
    mov r0, #0xFF0000
    str r0, [r4, #RCC_CIR]
    movs r0, #0
    str r0, [r4, #RCC_CFGR2]
    ldr r0, [r4, #RCC_CR]           @ HSE on
    orr r0, r0, #(1 << 16)
    str r0, [r4, #RCC_CR]
    ldr r5, =0xFFFF
2:  ldr r0, [r4, #RCC_CR]
    tst r0, #(1 << 17)
    bne 3f
    subs r5, r5, #1
    bne 2b
    ldr r0, [r4, #RCC_CR]           @ no HSE: HSI
    bic r0, r0, #(1 << 16)
    str r0, [r4, #RCC_CR]
    b clocks_done
3:  ldr r1, =FLASH_ACR
    ldr r0, [r1]
    orr r0, r0, #0x10
    bic r0, r0, #3
    orr r0, r0, #1
    str r0, [r1]
    ldr r0, [r4, #RCC_CFGR]
    orr r0, r0, #0x400
    str r0, [r4, #RCC_CFGR]
    ldr r0, [r4, #RCC_CFGR2]
    ldr r1, =0xFFFEF000
    and r0, r0, r1
    ldr r1, =0x10814
    orr r0, r0, r1
    str r0, [r4, #RCC_CFGR2]
    ldr r0, [r4, #RCC_CR]           @ PLL2 on
    orr r0, r0, #(1 << 26)
    str r0, [r4, #RCC_CR]
    RCC_WAIT RCC_CR, (1 << 27), (1 << 27), hsi_fallback
    ldr r0, [r4, #RCC_CFGR]
    bic r0, r0, #0x3F0000
    orr r0, r0, #0x110000
    str r0, [r4, #RCC_CFGR]
    ldr r0, [r4, #RCC_CR]           @ PLL on
    orr r0, r0, #(1 << 24)
    str r0, [r4, #RCC_CR]
    RCC_WAIT RCC_CR, (1 << 25), (1 << 25), hsi_fallback
    ldr r0, [r4, #RCC_CFGR]         @ SW = PLL
    bic r0, r0, #3
    orr r0, r0, #2
    str r0, [r4, #RCC_CFGR]
    RCC_WAIT RCC_CFGR, 0xC, 0x8, hsi_fallback
clocks_done:
    pop {r4, r5, pc}
hsi_fallback:
    ldr r0, [r4, #RCC_CFGR]
    bic r0, r0, #3
    str r0, [r4, #RCC_CFGR]
    RCC_WAIT RCC_CFGR, 0xC, 0x0, 4f
4:  ldr r0, [r4, #RCC_CR]
    ldr r1, =((1 << 24) | (1 << 26) | (1 << 16))
    bic r0, r0, r1
    str r0, [r4, #RCC_CR]
    b clocks_done
    .ltorg

@ The outputs: start-up inputs PE8/PE10/PE11 floating, every MOSFET gate
@ (PE13, PA10, PA11, PD0, PB11, PE12) low, JTAG off (SWD on), the power hold
@ PE9 high, alarm PD11, buzzer PC5 and fault PC4 low.
    .type safe_outputs, %function
    .thumb_func
safe_outputs:
    push {r4, lr}
    ldr r4, =RCC
    ldr r0, [r4, #RCC_APB2ENR]
    orr r0, r0, #0x7D           @ AFIO, GPIOA-E
    str r0, [r4, #RCC_APB2ENR]
    PIN_MODE GPIOE, 11, IN_FLOAT
    PIN_MODE GPIOE, 8, IN_FLOAT
    PIN_MODE GPIOE, 10, IN_FLOAT
    PIN_LOW GPIOE, 13
    PIN_MODE GPIOE, 13, OUT_PP_2MHZ
    PIN_LOW GPIOA, 10
    PIN_MODE GPIOA, 10, OUT_PP_2MHZ
    PIN_LOW GPIOA, 11
    PIN_MODE GPIOA, 11, OUT_PP_2MHZ
    ldr r2, =AFIO_MAPR
    ldr r0, [r2]
    bic r0, r0, #(7 << 24)
    orr r0, r0, #(2 << 24)
    str r0, [r2]
    PIN_LOW GPIOD, 0
    PIN_MODE GPIOD, 0, OUT_PP_2MHZ
    PIN_LOW GPIOB, 11
    PIN_MODE GPIOB, 11, OUT_PP_2MHZ
    PIN_LOW GPIOE, 12
    PIN_MODE GPIOE, 12, OUT_PP_2MHZ
    PIN_HIGH GPIOE, 9
    PIN_MODE GPIOE, 9, OUT_PP_2MHZ
    PIN_LOW GPIOD, 11
    PIN_MODE GPIOD, 11, OUT_PP_2MHZ
    PIN_LOW GPIOC, 5
    PIN_MODE GPIOC, 5, OUT_PP_2MHZ
    PIN_LOW GPIOC, 4
    PIN_MODE GPIOC, 4, OUT_PP_2MHZ
    pop {r4, pc}
    .ltorg

@ The LED bar off (high): PE4-PE6, PC13-PC15.
    .type leds, %function
    .thumb_func
leds:
    push {r4, lr}
    PIN_HIGH GPIOE, 4
    PIN_MODE GPIOE, 4, OUT_PP_2MHZ
    PIN_HIGH GPIOE, 5
    PIN_MODE GPIOE, 5, OUT_PP_2MHZ
    PIN_HIGH GPIOE, 6
    PIN_MODE GPIOE, 6, OUT_PP_2MHZ
    ldr r0, =GPIOC
    ldr r1, =0x22200000
    str r1, [r0, #4]            @ CRH
    mov r1, #0xE000
    str r1, [r0, #GPIO_BSRR]
    pop {r4, pc}
    .ltorg

@ SysTick at 1 kHz (48 MHz core clock), its interrupt enabled (masked by
@ PRIMASK), lowest priority.
    .type systick_start, %function
    .thumb_func
systick_start:
    ldr r0, =SYST_RVR
    ldr r1, =(48000000 / 1000 - 1)
    str r1, [r0]
    ldr r0, =(SCB_SHPR3 + 3)
    movs r1, #0xF0
    strb r1, [r0]
    ldr r0, =SYST_CVR
    movs r1, #0
    str r1, [r0]
    ldr r0, =SYST_CSR
    movs r1, #7
    str r1, [r0]
    bx lr
    .ltorg

@ UART4 at 19200 8N1 on PC10 (TX) / PC11 (RX).
    .type uart4_init, %function
    .thumb_func
uart4_init:
    push {r4, lr}
    PIN_HIGH GPIOC, 10
    ldr r4, =RCC
    ldr r0, [r4, #RCC_APB2ENR]
    orr r0, r0, #0x11
    str r0, [r4, #RCC_APB2ENR]
    PIN_MODE GPIOC, 10, AF_PP_50MHZ
    PIN_MODE GPIOC, 11, IN_FLOAT
    ldr r0, [r4, #RCC_APB1ENR]
    orr r0, r0, #(1 << 19)
    str r0, [r4, #RCC_APB1ENR]
    ldr r2, =UART4
    movs r0, #0
    str r0, [r2, #USART_CR1]
    ldr r0, =(24000000 / 19200)
    str r0, [r2, #USART_BRR]
    movs r0, #0
    str r0, [r2, #USART_CR2]
    str r0, [r2, #USART_CR3]
    ldr r0, =0x200C
    str r0, [r2, #USART_CR1]
    ldr r0, [r2, #USART_SR]
    ldr r0, [r2, #USART_DR]
    pop {r4, pc}
    .ltorg

@ ------------------------------------------------- the call of the window
    .org 0x17AA, 0xFF
main_call:
    bl window
    b.w download

@ ------------------------------------------------------------- the window
@ One pass: the marker check ("BOOT": the application), then the exit.
    .org 0x1C00, 0xFF
    .type window, %function
    .thumb_func
window:
    push {r4, lr}
    bl marker_check
    .rept 16
    nop                         @ over 0x08001C20 (the real window's bcc)
    .endr
    .org 0x1C26, 0xFF
    pop {r4, pc}                @ zeroed by the install: on into stage 0
    .hword 0, 0                 @ 0x08001C28: movs r0, r0 (twice)
    @ 0x08001C2C: stage 0 (erased here; the install writes it)
