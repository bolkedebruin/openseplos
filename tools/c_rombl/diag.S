@ Read-only diagnostics for the C firmware V1.5D (with rombl.S; patch.py).
@
@ Modbus FC10 0x1519 (hook_a passes every value but 0xA55A here):
@   0xC000 + i  select read window i (diag_regs.WINDOWS); i = 6 also takes
@               the register snapshot (diag_regs.REGS) into RAM first
@   0xA55B      seed: a tagged word every 256 bytes in 0x20004C00-0x2000EFFF
@               and BKP_DR1..42 = 0xA500 | n, then C's own reset after the
@               reply (ctx+0x100 = 1, as 0x1518): what survives the Seplos
@               bootloader shows in the next boot's RAM window and snapshot
@   other       C's answer, unchanged
@ Modbus FC04 0x8000 + w, count n (1..100): n words from the selected
@ window at byte offset 2w, raw memory order (hook_r, at C's "unknown
@ register group" exit 0x080126EC). Outside the window, or no window: C's
@ exception 2. Reads are bytes (ldrb) from flash, the ROM area or RAM only;
@ registers are read (as words) only into the snapshot.
@
@ diag_gen.inc (patch.py, from diag_regs.py): STATE, SNAP, SEED_*, BKP_TAG,
@ NWIN, the window table wtab and the register list regs.

    .syntax unified
    .cpu cortex-m3
    .thumb
    .text

    .include "diag_gen.inc"
    .equ WMAGIC, 0xB00B0000

@ In: r0 = value, r4 = Modbus context, r6 = C's code for other values.
    .global diag_cmd
    .thumb_func
diag_cmd:
    push    {r2, r3, r5, r7}
    movw    r1, #0xA55B
    cmp     r0, r1
    beq     seed
    movw    r1, #0xB001
    cmp     r0, r1
    beq     blw_install
    movw    r1, #0xB003
    cmp     r0, r1
    beq     blw_restore
    movw    r1, #0xB002
    cmp     r0, r1
    beq     c_reset
    movw    r1, #0xC000
    subs    r2, r0, r1
    cmp     r2, #NWIN - 1
    bhi     other                   @ unsigned: below 0xC000 wraps high
    ldr     r1, =STATE
    ldr     r3, =WMAGIC
    orrs    r3, r2
    str     r3, [r1]
    cmp     r2, #NWIN - 1
    bne     done
    @ Register snapshot. PWR and BKP clocks on first, or BKP reads 0.
    ldr     r1, =0x4002101C         @ RCC_APB1ENR
    ldr     r3, [r1]
    orr     r3, r3, #0x18000000     @ PWREN | BKPEN
    str     r3, [r1]
    ldr     r1, =regs
    ldr     r2, =SNAP
1:  ldr     r5, [r1], #4
    cbz     r5, done
    ldr     r7, [r5]
    str     r7, [r2], #4
    b       1b
done:
    movs    r0, #0                  @ as C's 0x55AA path: plain echo
    strh    r0, [r4, #6]
    pop     {r2, r3, r5, r7}
    b.w     RET_A
other:
    pop     {r2, r3, r5, r7}
    strb.w  r6, [r4, #0xF2]         @ C's original answer
    b.w     RET_A

@ blwrite.S: check now, run in C's deferred slot after the reply. The host
@ reads STATE+0x10 for the outcome (an echo means only "accepted").
blw_install:
    push    {r12, lr}               @ entered with C's lr
    bl      blw_check               @ 0 installable, 1 installed, 2 refused, 3 no image
    pop     {r12, lr}
    ldr     r1, =STATE
    cmp     r0, #1
    beq     5f
    cbnz    r0, 6f
    movs    r0, #1
    str     r0, [r1, #0x10]         @ queued
    movs    r0, #3
    strb.w  r0, [r4, #0x100]
    b       done
5:  movs    r0, #5
    str     r0, [r1, #0x10]         @ already installed
    b       done
6:  cmp     r0, #3
    ite     eq
    moveq   r0, #0xE0
    movne   r0, #0xE1
    str     r0, [r1, #0x10]
    b       done
blw_restore:
    ldr     r1, =STATE
    movs    r0, #1
    str     r0, [r1, #0x10]
    movs    r0, #4
    strb.w  r0, [r4, #0x100]
    b       done
c_reset:
    movs    r0, #1                  @ C's own deferred reset (as 0x1518)
    strb.w  r0, [r4, #0x100]
    b       done

seed:
    ldr     r1, =SEED_LO
    ldr     r2, =SEED_HI
    ldr     r3, =SEED_TAG
2:  lsrs    r5, r1, #8
    uxth    r5, r5
    orrs    r5, r3
    str     r5, [r1]
    add     r1, r1, #SEED_STEP
    cmp     r1, r2
    blo     2b
    ldr     r1, =0x4002101C         @ RCC_APB1ENR: PWR, BKP clocks
    ldr     r3, [r1]
    orr     r3, r3, #0x18000000
    str     r3, [r1]
    ldr     r1, =0x40007000         @ PWR_CR: DBP (backup domain writable)
    ldr     r3, [r1]
    orr     r3, r3, #0x100
    str     r3, [r1]
    ldr     r1, =0x40006C04         @ BKP_DR1
    movs    r2, #1
3:  movw    r5, #BKP_TAG
    orrs    r5, r2
    str     r5, [r1], #4
    adds    r2, #1
    cmp     r2, #11
    bne     4f
    ldr     r1, =0x40006C40         @ BKP_DR11
4:  cmp     r2, #43
    blo     3b
    movs    r0, #1                  @ C's deferred reset after the reply
    strb.w  r0, [r4, #0x100]
    b       done

@ In: r4 = Modbus context (C's FC04 handler 0x08012690, which returns right
@ after: r0-r3, r12 are free). Replaces "movs r0,#2; strb.w r0,[r4,#0xF2]".
    .global hook_r
    .thumb_func
hook_r:
    ldrh    r0, [r4, #0xEC]         @ register address
    cmp.w   r0, #0x8000
    blo     rexc
    ldr     r1, =STATE
    ldr     r1, [r1]
    ldr     r2, =WMAGIC
    eors    r1, r2                  @ window index if the magic matches
    cmp     r1, #NWIN - 1
    bhi     rexc
    ldr     r2, =wtab
    add     r2, r2, r1, lsl #3
    ldr     r1, [r2]                @ base
    ldr     r2, [r2, #4]            @ size
    sub     r0, r0, #0x8000
    lsls    r0, r0, #1              @ byte offset
    ldrh    r3, [r4, #0xEE]         @ word count
    cbz     r3, rexc
    cmp     r3, #100
    bhi     rexc
    lsls    r3, r3, #1              @ bytes
    add     r12, r0, r3
    cmp     r12, r2
    bhi     rexc
    add     r1, r1, r0              @ source
    add     r2, r4, #0x0D           @ reply data (after addr, fc, count)
    movs    r0, #0
5:  ldrb    r12, [r1, r0]
    strb    r12, [r2, r0]
    adds    r0, #1
    cmp     r0, r3
    blo     5b
    strh    r3, [r4, #6]            @ reply data length
    b.w     RET_R
rexc:
    movs    r0, #2                  @ C's original: illegal data address
    strb.w  r0, [r4, #0xF2]
    b.w     RET_R

    .ltorg
