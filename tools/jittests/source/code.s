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
