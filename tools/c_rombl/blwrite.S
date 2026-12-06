@ Install the boot window (openseplos tools/seplos_bl) into the Seplos
@ bootloader from the running C V1.5D, with C's own flash routines
@ (StdPeriph, proven on this chip by C's config saves):
@   FLASH_Unlock 0x0800C898, FLASH_ClearFlag 0x0800C7B0,
@   FLASH_ErasePage 0x0800C7BC, FLASH_ProgramWord 0x0800C838
@   (status 4 = FLASH_COMPLETE).
@
@ Modbus FC10 0x1519 (diag.S passes these here):
@   0xB001  check, then queue the install (deferred action 3: runs in C's
@           deferred slot after the reply, like the ROM jump)
@   0xB003  queue writing the ORIGINAL window page back (uninstall/repair)
@   0xB002  C's own reset (deferred action 1), for the host once verified
@ Status (RAM, read with the diag RAM window): STATE+0x10 status,
@ +0x14 attempts, +0x18 hash of the untouched part, +0x1C last C flash
@ status, +0x20 page state, +0x24 code state.
@   1 queued, 2 code area programmed, 4 INSTALLED (page verified),
@   5 already installed, 6 original page written back (0xB003),
@   0xE0 no image in this build, 0xE1 refused (bootloader is not the one
@   this was built for), 0xE2 code area could not be programmed (page
@   untouched: safe), 0xE3 new page failed 3 times, original written back
@   and verified (safe), 0xEF neither the new nor the original page
@   verifies: DO NOT RESET OR POWER OFF -- run 0xB001 or 0xB003 again.
@ Nothing here resets. The host reads the whole bootloader back over the
@ diag window and compares it before it ever sends 0xB002.
@
@ The bootloader is checked in three parts, so a half-done earlier attempt
@ can be repaired: everything outside the window page (0x08001000) and the
@ code area must hash (FNV-1a) as the original; the code area must be
@ blank or the new code; the window page may be anything (it is the part
@ that gets rewritten).
@
@ blw_gen.inc (patch.py --bl-window): BLW_PRESENT, BLW_PAGE, BLW_CODE,
@ BLW_CODE_LEN (multiple of 4), BLW_REST_HASH, and blw_new_page /
@ blw_orig_page (2048 bytes each), blw_code.

    .syntax unified
    .cpu cortex-m3
    .thumb
    .text

    .include "diag_gen.inc"
    .include "blw_gen.inc"

    @ FLASH_UNLOCK, FLASH_CLEARFLAG, FLASH_ERASEPAGE, FLASH_PROGRAMWORD:
    @ linker --defsym (patch.py BLW_CALLS)
    .equ FLASH_CR, 0x40022010
    .equ PAGE_LEN, 0x800
    .equ BL_START, 0x08000000
    .equ BL_END, 0x08008000

@ FNV-1a over [r0, r1), continuing from r2; returns r0. Leaf, uses r0-r3, r12.
fnv:
    ldr     r3, =0x01000193
1:  cmp     r0, r1
    bhs     2f
    ldrb    r12, [r0], #1
    eor     r2, r2, r12
    mul     r2, r2, r3
    b       1b
2:  mov     r0, r2
    bx      lr

@ Compare 2048 bytes at r0 with r1: r0 = 0 equal, 1 not. Leaf.
cmp_page:
    movs    r2, #0
1:  ldr     r3, [r0, r2]
    ldr     r12, [r1, r2]
    cmp     r3, r12
    bne     2f
    adds    r2, #4
    cmp     r2, #PAGE_LEN
    blo     1b
    movs    r0, #0
    bx      lr
2:  movs    r0, #1
    bx      lr

@ The bootloader's state. Returns r0: 0 = installable (rest as original,
@ code area blank or new), 1 = already installed, 2 = refused, 3 = no
@ image. Also stores the hash and the page/code states. AAPCS.
    .global blw_check
    .thumb_func
blw_check:
    .if BLW_PRESENT
    push    {r4, r5, r6, lr}
    ldr     r4, =STATE
    ldr     r2, =0x811C9DC5
    ldr     r0, =BL_START
    ldr     r1, =BLW_PAGE
    bl      fnv
    mov     r2, r0
    ldr     r0, =BLW_PAGE + PAGE_LEN
    ldr     r1, =BLW_CODE
    bl      fnv
    mov     r2, r0
    ldr     r0, =BLW_CODE + BLW_CODE_LEN
    ldr     r1, =BL_END
    bl      fnv
    str     r0, [r4, #0x18]
    ldr     r1, =BLW_REST_HASH
    cmp     r0, r1
    bne     9f
    @ code area: 0 blank, 1 new, 2 other
    ldr     r5, =BLW_CODE
    ldr     r6, =blw_code
    movs    r2, #0                  @ offset
    movs    r3, #3                  @ bit0: still blank, bit1: still new
1:  ldr     r0, [r5, r2]
    adds    r1, r0, #1
    it      ne
    bicne   r3, r3, #1
    ldr     r1, [r6, r2]
    cmp     r0, r1
    it      ne
    bicne   r3, r3, #2
    adds    r2, #4
    cmp     r2, #BLW_CODE_LEN
    blo     1b
    movs    r0, #2
    tst     r3, #1
    it      ne
    movne   r0, #0
    tst     r3, #2
    it      ne
    movne   r0, #1
    str     r0, [r4, #0x24]
    cmp     r0, #2
    beq     9f
    mov     r5, r0                  @ code state
    @ page: 0 original, 1 new, 2 other
    ldr     r0, =BLW_PAGE
    ldr     r1, =blw_new_page
    bl      cmp_page
    cbnz    r0, 2f
    movs    r6, #1
    b       3f
2:  ldr     r0, =BLW_PAGE
    ldr     r1, =blw_orig_page
    bl      cmp_page
    movs    r6, #0
    cbz     r0, 3f
    movs    r6, #2
3:  str     r6, [r4, #0x20]
    movs    r0, #0
    cmp     r6, #1
    bne     4f
    cmp     r5, #1
    bne     4f
    movs    r0, #1                  @ page and code new: installed
4:  pop     {r4, r5, r6, pc}
9:  movs    r0, #2
    pop     {r4, r5, r6, pc}
    .else
    movs    r0, #3
    bx      lr
    .endif

    .if BLW_PRESENT
@ Erase the window page, program r0's 2048 bytes (all but 0xFFFFFFFF
@ words), read it back. r0 = 0 when it matches. Needs r8 = STATE.
write_page:
    push    {r4, r5, r6, lr}
    mov     r5, r0
    movs    r0, #0x35
    bl      FLASH_CLEARFLAG
    ldr     r0, =BLW_PAGE
    bl      FLASH_ERASEPAGE
    str     r0, [r8, #0x1C]
    ldr     r4, =BLW_PAGE
    movs    r6, #0
1:  ldr     r1, [r5, r6]
    adds    r0, r1, #1
    beq     2f                      @ 0xFFFFFFFF: stays erased
    movs    r0, #0x35
    bl      FLASH_CLEARFLAG
    adds    r0, r4, r6
    ldr     r1, [r5, r6]
    bl      FLASH_PROGRAMWORD
    str     r0, [r8, #0x1C]
2:  adds    r6, #4
    cmp     r6, #PAGE_LEN
    blo     1b
    mov     r0, r4
    mov     r1, r5
    bl      cmp_page
    pop     {r4, r5, r6, pc}

@ Up to 3 times write_page(r0). r0 = 0 on success. Needs r8 = STATE.
write_page_3:
    push    {r4, r5, r6, lr}
    mov     r5, r0
    movs    r4, #0
1:  adds    r4, #1
    ldr     r0, [r8, #0x14]
    adds    r0, #1
    str     r0, [r8, #0x14]
    mov     r0, r5
    bl      write_page
    cbz     r0, 2f
    cmp     r4, #3
    blo     1b
    movs    r0, #1
2:  pop     {r4, r5, r6, pc}
    .endif

@ Deferred action 3 (install) or 4 (write the original page back), from
@ hook_b (rombl.S) in C's deferred slot. AAPCS.
    .global blw_run
    .thumb_func
blw_run:
    .if BLW_PRESENT
    push    {r4, r5, r6, r7, r8, lr}
    ldr     r8, =STATE
    mov     r6, r0                  @ 3 install, 4 restore
    movs    r0, #0
    str     r0, [r8, #0x14]
    bl      blw_check
    cmp     r0, #2
    bhs     refused
    cmp     r6, #4
    beq     5f
    cmp     r0, #1
    beq     already
5:  mrs     r7, primask
    cpsid   i
    bl      FLASH_UNLOCK
    cmp     r6, #4
    beq     restore
    @ 1. the code area (blank flash; the window page is untouched so far)
    ldr     r4, =BLW_CODE
    ldr     r5, =blw_code
1:  ldr     r0, [r4]
    ldr     r1, [r5]
    cmp     r0, r1
    beq     2f
    movs    r0, #0x35
    bl      FLASH_CLEARFLAG
    mov     r0, r4
    ldr     r1, [r5]
    bl      FLASH_PROGRAMWORD
    str     r0, [r8, #0x1C]
2:  adds    r4, #4
    adds    r5, #4
    ldr     r0, =BLW_CODE + BLW_CODE_LEN
    cmp     r4, r0
    blo     1b
    ldr     r4, =BLW_CODE
    ldr     r5, =blw_code
3:  ldr     r0, [r4], #4
    ldr     r1, [r5], #4
    cmp     r0, r1
    bne     code_failed
    ldr     r0, =BLW_CODE + BLW_CODE_LEN
    cmp     r4, r0
    blo     3b
    movs    r0, #2
    str     r0, [r8, #0x10]
    @ 2. the window page
    ldr     r0, =blw_new_page
    bl      write_page_3
    movs    r1, #4
    cbz     r0, done
    @ 3. it did not verify: the original page back
    ldr     r0, =blw_orig_page
    bl      write_page_3
    movs    r1, #0xE3
    cbz     r0, done
    movs    r1, #0xEF
    b       done
restore:
    ldr     r0, =blw_orig_page
    bl      write_page_3
    movs    r1, #6
    cbz     r0, done
    movs    r1, #0xEF
    b       done
code_failed:
    movs    r1, #0xE2
done:
    str     r1, [r8, #0x10]
    ldr     r0, =FLASH_CR           @ lock the flash again
    ldr     r1, [r0]
    orr     r1, r1, #0x80
    str     r1, [r0]
    msr     primask, r7
    pop     {r4, r5, r6, r7, r8, pc}
already:
    movs    r1, #5
    str     r1, [r8, #0x10]
    pop     {r4, r5, r6, r7, r8, pc}
refused:
    cmp     r0, #3                  @ 3: no image in this build
    ite     eq
    moveq   r1, #0xE0
    movne   r1, #0xE1
    str     r1, [r8, #0x10]
    pop     {r4, r5, r6, r7, r8, pc}
    .else
    bx      lr
    .endif

    .ltorg
    .balign 4
    .if BLW_PRESENT
blw_new_page:
    .incbin "blw_new_page.bin"
blw_orig_page:
    .incbin "blw_orig_page.bin"
blw_code:
    .incbin "blw_code.bin"
    .endif
