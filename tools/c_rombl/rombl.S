@ ST ROM bootloader entry for the C firmware V1.5D (48200_APP_V1.5D[20251118]).
@
@ Modbus FC10 0x1519 = 0xA55A: reply normally, then (after C's own 40-tick
@ reply delay) jump to the STM32F105 system-memory bootloader at 0x1FFFB000
@ (AN2606 section 16: CAN2 remapped PB5/PB6 125 kbit/s, USART1, USART2
@ remapped, USB DFU). 0x1519 = 0x55AA (Seplos bootloader) is unchanged;
@ the other values go to diag.S (diagnostics, else C's own answer).
@
@ Hook points (patch.py writes the branches; the original instructions are
@ checked there before anything is changed):
@   0x08012F66  "strb.w r6,[r4,#0xF2]; b 0x08012CDC" (0x1519, value != 0x55AA)
@               -> b.w hook_a
@   0x08013DD4  "tst.w r0,#1" (deferred reset flag ctx+0x100) -> "tst.w r0,#7"
@               (flags 1 reset, 2 ROM bootloader, 3/4 blwrite.S)
@   0x08013DEA  "strh.w r5,[r4,#0xFB]" (delay over, about to reset)
@               -> b.w hook_b
@ RET_* come from patch.py (--defsym).

    .syntax unified
    .cpu cortex-m3
    .thumb
    .text

    .equ MAGIC, 0xA55A

@ Is the word at 0x1FFFB004 (the ROM's reset vector) one of the three ST
@ bootloader versions AN2606 Table 32 names (V2.0, V2.1, V2.2)? A GD32 clone
@ or an unknown ROM is refused. Inline (no call: lr stays as C left it).
@ Uses r0, r1; ends with Z set when genuine.
    .macro ROM_GENUINE
    ldr     r1, =0x1FFFB004
    ldr     r1, [r1]
    ldr     r0, =0x1FFFE945
    cmp     r1, r0
    beq     9f
    ldr     r0, =0x1FFFE9A1
    cmp     r1, r0
    beq     9f
    ldr     r0, =0x1FFFE9C1
    cmp     r1, r0
9:
    .endm

@ In: r0 = the written value, r4 = the Modbus context, r6 = exception code.
    .global hook_a
    .thumb_func
hook_a:
    movw    r1, #MAGIC
    cmp     r0, r1
    bne     1f
    ROM_GENUINE
    bne     1f
    movs    r0, #2                  @ deferred action 2: ROM bootloader
    strb.w  r0, [r4, #0x100]
    movs    r0, #0                  @ as C's 0x55AA path
    strh    r0, [r4, #6]
    b.w     RET_A
1:  b.w     diag_cmd                @ diag.S: the other values

@ In: r4 = the Modbus context, r5 = 0. Replaces "strh.w r5,[r4,#0xFB]".
    .global hook_b
    .thumb_func
hook_b:
    strh.w  r5, [r4, #0xFB]         @ original instruction
    ldrb.w  r0, [r4, #0x100]
    cmp     r0, #3
    bhs     7f
    cmp     r0, #2
    beq     2f
    b.w     RET_B_RESET             @ flag 1: C's reset, unchanged
    @ flags 3/4: boot-window install / original page back (blwrite.S)
7:  strb.w  r5, [r4, #0x100]        @ consume the flag
    push    {r0, r1, r2, r3, r12, lr}
    bl      blw_run
    pop     {r0, r1, r2, r3, r12, lr}
    b.w     RET_B_CONT
2:  strb.w  r5, [r4, #0x100]        @ consume the flag
    ROM_GENUINE
    beq     rom_jump
    b.w     RET_B_CONT              @ not genuine: carry on as C

rom_jump:
    cpsid   i
    @ All FET gates low (C 0x0801058C pins): PA10 discharge, PA11 charge,
    @ PB11 precharge aid, PD0 precharge, PE12 heater, PE13 current limiter.
    ldr     r0, =0x40010814         @ GPIOA_BRR
    mov.w   r1, #0x0C00
    str     r1, [r0]
    ldr     r0, =0x40010C14         @ GPIOB_BRR
    mov.w   r1, #0x0800
    str     r1, [r0]
    ldr     r0, =0x40011414         @ GPIOD_BRR
    movs    r1, #1
    str     r1, [r0]
    ldr     r0, =0x40011814         @ GPIOE_BRR
    mov.w   r1, #0x3000
    str     r1, [r0]
    @ SysTick off, and SysTick/PendSV no longer pending (ICSR PENDSTCLR,
    @ PENDSVCLR): a SysTick that fired before it was stopped would
    @ otherwise be taken as soon as the ROM runs.
    ldr     r0, =0xE000E010
    movs    r1, #0
    str     r1, [r0]
    ldr     r0, =0xE000ED04
    mov.w   r1, #0x0A000000
    str     r1, [r0]
    @ NVIC: every IRQ disabled and not pending (68 IRQs: 3 words).
    ldr     r0, =0xE000E180
    mov.w   r1, #-1
    str     r1, [r0]
    str     r1, [r0, #4]
    str     r1, [r0, #8]
    ldr     r0, =0xE000E280
    str     r1, [r0]
    str     r1, [r0, #4]
    str     r1, [r0, #8]
    @ DMA channels off, so no transfer writes into the 4 KB of RAM at
    @ 0x20000000 the ROM bootloader uses: DMA1 CCR1..7, DMA2 CCR1..5.
    movs    r1, #0
    ldr     r0, =0x40020008
    movs    r2, #7
3:  str     r1, [r0]
    adds    r0, #20
    subs    r2, #1
    bne     3b
    ldr     r0, =0x40020408
    movs    r2, #5
3:  str     r1, [r0]
    adds    r0, #20
    subs    r2, #1
    bne     3b
    @ Peripheral reset pulses (GPIO ports and AFIO keep their state, so the
    @ FET pins stay low): APB1 TIM2-7, USART2/3, UART4/5, CAN1/2; APB2 TIM1,
    @ ADC1/2, SPI1, USART1.
    ldr     r0, =0x40021000         @ RCC
    movs    r2, #0
    ldr     r1, =0x061E003F
    str     r1, [r0, #0x10]         @ APB1RSTR
    str     r2, [r0, #0x10]
    ldr     r1, =0x00005E00
    str     r1, [r0, #0x0C]         @ APB2RSTR
    str     r2, [r0, #0x0C]
    @ Clocks back to the reset state: HSI on, SYSCLK = HSI, then PLLs, HSE
    @ and CSS off (the ROM starts the HSE itself for CAN/DFU).
    ldr     r1, [r0]
    orr     r1, r1, #1              @ HSION
    str     r1, [r0]
4:  ldr     r1, [r0]
    tst     r1, #2                  @ HSIRDY
    beq     4b
    ldr     r1, [r0, #4]
    bic     r1, r1, #3              @ SW = HSI
    str     r1, [r0, #4]
4:  ldr     r1, [r0, #4]
    tst     r1, #0x0C               @ SWS = HSI
    bne     4b
    str     r2, [r0, #4]            @ CFGR = 0
    ldr     r1, [r0]
    bic     r1, r1, #0x15000000     @ PLLON, PLL2ON, PLL3ON
    bic     r1, r1, #0x00090000     @ HSEON, CSSON
    str     r1, [r0]
    bic     r1, r1, #0x00040000     @ HSEBYP (only with HSE off)
    str     r1, [r0]
    str     r2, [r0, #0x2C]         @ CFGR2
    ldr     r1, =0x00FF0000
    str     r1, [r0, #0x08]         @ CIR: clear ready flags, no interrupts
    @ Into the ROM: its vector table, main stack, privileged thread mode.
    ldr     r0, =0x1FFFB000
    ldr     r1, =0xE000ED08         @ VTOR
    str     r0, [r1]
    ldr     r2, [r0]                @ the ROM's initial SP
    ldr     r3, [r0, #4]            @ the ROM's reset handler (Thumb bit set)
    movs    r1, #0
    msr     control, r1
    isb
    mrs     r1, ipsr
    cbnz    r1, 5f
    msr     msp, r2                 @ thread mode: plain jump
    cpsie   i
    bx      r3
    @ Handler mode. C runs the deferred action from its TIM2 interrupt
    @ (IPSR 44 in the emulator), and a plain jump would leave the ROM in
    @ handler mode with TIM2 active. Instead: an exception return into
    @ thread mode through a frame on the ROM's stack whose return address
    @ is the ROM's reset handler; afterwards MSP is the ROM's initial SP.
5:  subs    r2, #32
    msr     msp, r2
    bic     r3, r3, #1
    movs    r1, #0
    str     r1, [r2, #0]            @ r0
    str     r1, [r2, #4]            @ r1
    str     r1, [r2, #8]            @ r2
    str     r1, [r2, #12]           @ r3
    str     r1, [r2, #16]           @ r12
    mov.w   r1, #-1
    str     r1, [r2, #20]           @ lr
    str     r3, [r2, #24]           @ pc
    mov.w   r1, #0x01000000
    str     r1, [r2, #28]           @ xPSR: Thumb
    cpsie   i
    ldr     r1, =0xFFFFFFF9         @ EXC_RETURN: thread mode, MSP
    bx      r1

    .ltorg
