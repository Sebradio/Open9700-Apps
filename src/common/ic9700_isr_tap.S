/*
 * ic9700_isr_tap.S - Zero-drop ARMv7-A ISR tap for IC-9700 E 1.50 SSIF3_RX
 *
 * Hooks 0x200E72A0 (right after stock ISR invalidates D-cache for the 576 B
 * DMA half-buffer in r4). Copies the 36 unique 24 kHz samples (odd I2S frames
 * 1, 3, ..., 71) into a 4096-sample (170 ms) ring buffer in icap_heap() in
 * < 2 microseconds, touching ZERO VFP registers, then loads r0 = 0x204811AB
 * (exact effect of replaced instruction) and returns to 0x200E72A4.
 *
 * ic9700_isr_ring_t layout (must match ic9700_audio.h):
 *   +0x0000: int16_t  buf[4096]  (8192 bytes = 0x2000)
 *   +0x2000: uint32_t wr         (0..4095)
 *   +0x2004: uint32_t rd         (0..4095)
 *   +0x2008: uint32_t blocks     (total ISR blocks captured)
 *   +0x200C: uint32_t drops      (ring-full drops)
 *   +0x2010: uint32_t lane       (0 = L, 1 = R)
 *
 * SPDX-License-Identifier: MIT
 */
    .syntax unified
    .arch armv7-a
    .arm

    .data
    .align 2
    .global ic9700_isr_ring_ptr
ic9700_isr_ring_ptr:
    .word 0

    .text
    .align 2
    .global ic9700_ssif3_tap_trampoline
ic9700_ssif3_tap_trampoline:
    push    {r1, r2, r3, r5, r6, lr}

    ldr     r1, =ic9700_isr_ring_ptr
    ldr     r1, [r1]                @ r1 = ic9700_isr_ring_t *
    cmp     r1, #0
    beq     .Ldone

    @ Load wr (+0x2000) and rd (+0x2004)
    add     r6, r1, #0x2000
    ldr     r2, [r6, #0]            @ r2 = wr
    ldr     r3, [r6, #4]            @ r3 = rd

    @ Free slots = (rd - wr - 1) & 4095
    sub     r3, r3, r2
    sub     r3, r3, #1
    movw    r5, #4095
    and     r3, r3, r5
    cmp     r3, #36
    bhs     .Lcopy

    @ Ring full: increment drops (+0x200C)
    ldr     r3, [r6, #12]
    add     r3, r3, #1
    str     r3, [r6, #12]
    b       .Ldone

.Lcopy:
    @ r0 = src = r4 + 8 + (lane << 2)  (first odd frame: i=1 -> byte +8)
    ldr     r3, [r6, #16]           @ lane (0 or 1)
    add     r0, r4, #8
    add     r0, r0, r3, lsl #2

    mov     r3, #36                 @ 36 unique 24 kHz samples
.Lloop:
    ldr     lr, [r0], #16           @ stride = 16 bytes (2 stereo 32-bit frames)
    asr     lr, lr, #16             @ signed int16 sample
    add     r12, r1, r2, lsl #1     @ &ring->buf[wr]
    strh    lr, [r12]
    add     r2, r2, #1
    and     r2, r2, r5              @ wr = (wr + 1) & 4095
    subs    r3, r3, #1
    bne     .Lloop

    dmb     sy
    str     r2, [r6, #0]            @ commit new wr
    ldr     r3, [r6, #8]            @ blocks++
    add     r3, r3, #1
    str     r3, [r6, #8]

.Ldone:
    @ Exact result of replaced instruction at 0x200E72A0 (ldr r0, [pc, #-460])
    ldr     r0, =0x204811AB
    pop     {r1, r2, r3, r5, r6, pc}

/*
 * void ic9700_patch_code_word(uint32_t addr, uint32_t word)
 * Writes 1 ARM instruction to RAM and performs full Cortex-A9 D/I cache sync.
 */
    .global ic9700_patch_code_word
ic9700_patch_code_word:
    str     r1, [r0]
    mcr     p15, 0, r0, c7, c10, 1  @ DCCMVAC (clean D-cache line to PoU/PoC)
    dsb     sy
    mcr     p15, 0, r0, c7, c5, 1   @ ICIMVAU (invalidate I-cache line)
    mcr     p15, 0, r0, c7, c5, 6   @ BPIALL  (flush branch predictor)
    dsb     sy
    isb     sy
    bx      lr
