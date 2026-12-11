/* Brick-proof slot-0 chainloader (0xC000 -> 0x1C000) for ASUS Omni (nRF52820).
 * Checks RESETREAS (WDT/LOCKUP) and validates the upper-slot vector table before
 * relocating VTOR to 0x1C000 and booting it. On any error/fault, writes 0xDEADBEEF
 * to 0x20000000 and resets back into the stock USB bootloader (0b05:1acf).
 */
    .syntax unified
    .cpu cortex-m4
    .thumb

    .section .vectors, "a"
    .word 0x20004000
    .word reset
    .rept 46
    .word to_bootloader
    .endr

    .text
    .thumb_func
    .global reset
reset:
    cpsid i
    /* Check NRF_POWER->RESETREAS (0x40000400) for DOG (0x2) or LOCKUP (0x8) */
    ldr r0, =0x40000400
    ldr r1, [r0]
    tst r1, #0x0A
    beq check_upper
    str r1, [r0]
    b to_bootloader

check_upper:
    ldr r0, =0x0001C000
    ldr r2, [r0, #0]        /* upper SP */
    ldr r3, [r0, #4]        /* upper Reset_Handler */

    /* Verify SP in [0x20000000, 0x20008000] */
    ldr r1, =0x20000000
    cmp r2, r1
    blo to_bootloader
    ldr r1, =0x20008000
    cmp r2, r1
    bhi to_bootloader

    /* Verify Reset_Handler in [0x1C000, 0x38000) and Thumb bit set */
    cmp r3, r0
    blo to_bootloader
    ldr r1, =0x00038000
    cmp r3, r1
    bhs to_bootloader
    tst r3, #1
    beq to_bootloader

    /* Relocate VTOR to 0x1C000, set MSP, jump to upper Reset_Handler */
    ldr r1, =0xE000ED08
    str r0, [r1]
    dsb
    isb
    msr msp, r2
    cpsie i
    bx r3

    .thumb_func
to_bootloader:
    cpsid i
    ldr r0, =0x20000000
    ldr r1, =0xDEADBEEF
    str r1, [r0]
    dsb
    ldr r0, =0xE000ED0C
    ldr r1, =0x05FA0004
    str r1, [r0]
    dsb
2:  b 2b
    .ltorg
