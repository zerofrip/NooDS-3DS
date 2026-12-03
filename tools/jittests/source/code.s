@ jittests: ARM-state code that the tests rewrite (design 3.4). All functions live in main RAM (.text of the ARM9 binary);
@ each case is in its own 4 KB page and runs a loop, so the JIT translates it (loop bodies are always translated).
    .arm
    .text
    .align 2

@ Case 1: a store inside the running loop block changes an instruction 4 words ahead in the same block
@ r0 = value, r1 = new instruction word
    .balign 4096
    .global sm_inblock
sm_inblock:
    adr     r2, sm_inblock_target
    mov     r12, #4
sm_inblock_loop:
    str     r1, [r2]
    mov     r3, #0
    add     r3, r3, #1
    add     r3, r3, #2
sm_inblock_target:
    add     r0, r0, #1          @ rewritten by the store above
    add     r0, r0, r3
    subs    r12, r12, #1
    bne     sm_inblock_loop
    bx      lr

@ Cases 2 and 3: a loop whose body instruction is rewritten from outside (DMA, a write through the mirror)
    .balign 4096
    .global sm_target
    .global sm_target_patch
sm_target:
    mov     r1, #8
sm_target_loop:
sm_target_patch:
    add     r0, r0, #1          @ rewritten
    subs    r1, r1, #1
    bne     sm_target_loop
    bx      lr

@ Case 4: code and data in one page: the loop updates a counter word in its own page
    .balign 4096
    .global sm_mixed
sm_mixed:
    adr     r2, sm_mixed_counter
    mov     r3, #8
sm_mixed_loop:
    ldr     r1, [r2]
    add     r1, r1, r0
    str     r1, [r2]
    subs    r3, r3, #1
    bne     sm_mixed_loop
    mov     r0, r1
    bx      lr
    .global sm_mixed_counter
sm_mixed_counter:
    .word   0

@ M2 case (a): a linked jump into a block that main rewrites between calls. The target page comes first (lower address), so the
@ jump in the loop page is a backward branch (a loop tail, always translated); the target block is short (translated as a link target)
    .balign 4096
    .global sm_link_b
    .global sm_link_patch
sm_link_b:
sm_link_patch:
    add     r0, r0, #1          @ rewritten by main between calls (never by this code)
    add     r0, r0, r3
    b       sm_link_back
    .balign 4096
    .global sm_link_a
sm_link_a:                      @ r0 = value; this page is never written
    mov     r12, #8
sm_link_loop:
    add     r3, r0, #3
    add     r3, r3, r12
    b       sm_link_b           @ linked to the block in the other page
sm_link_back:
    subs    r12, r12, #1
    bne     sm_link_loop
    bx      lr

@ M2 case (c): a call loop through BX LR, and returns by LDR PC and LDM with PC to a THUMB target
    .balign 4096
    .global sm_calls
sm_calls:                       @ r0 = value
    push    {r4, lr}
    mov     r4, #8
sm_calls_loop:
    bl      sm_leaf             @ returns with bx lr
    adr     r1, sm_thumb_ret + 1
    push    {r1}
    ldr     pc, [sp], #4        @ LDR PC with a THUMB target (bit 0 set)
    .thumb
    .thumb_func
sm_thumb_ret:
    add     r0, #7
    nop
    bx      pc                  @ at a word-aligned address: back to ARM state at that address + 4
    nop
    .arm
    .align  2
sm_arm_again:
    adr     r1, sm_thumb_ret2 + 1
    push    {r1}
    ldmfd   sp!, {pc}           @ LDM with PC, THUMB target
    .thumb
    .thumb_func
sm_thumb_ret2:
    add     r0, #9
    nop
    bx      pc                  @ at a word-aligned address: back to ARM state at that address + 4
    nop
    .arm
    .align  2
sm_arm_back:
    subs    r4, r4, #1
    bne     sm_calls_loop
    pop     {r4, pc}
sm_leaf:
    add     r0, r0, r0, lsl #1
    eor     r0, r0, #0x55
    bx      lr
