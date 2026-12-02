@ banktests (design 12h V1): banked registers, SPSRs and user-bank transfers on the ARM9 and the ARM7 (ARMv4T code, ARM state).
@ uint32_t banktest(uint32_t *out): runs the tests with IRQ and FIQ disabled and returns the number of words written to out. After every
@ test the whole register file is dumped: r0-r7 and r15-relative nothing, then r8-r14 of SYS, FIQ, IRQ, SVC, ABT, UND and the SPSRs of
@ the five privileged modes, read by switching modes with MSR and plain stores. All banks and SPSRs are saved first and restored last.

    .text
    .arm
    .align 2

    .equ USR, 0x10
    .equ FIQ, 0x11
    .equ IRQ, 0x12
    .equ SVC, 0x13
    .equ ABT, 0x17
    .equ UND, 0x1B
    .equ SYS, 0x1F
    .equ NOINT, 0xC0

@ set the mode with interrupts disabled
.macro setmode m
    msr cpsr_c, #(\m | NOINT)
.endm

@ append register \r to the output (uses r0, r1; \r must not be r0 or r1)
.macro out r
    ldr r0, =outPos
    ldr r1, [r0]
    str \r, [r1], #4
    str r1, [r0]
.endm

@ fill r8-r14 of the current mode and its SPSR with values made of \tag (r2-r7 untouched)
.macro fillmode tag, spsr
    ldr r8, =(\tag << 8) | 8
    ldr r9, =(\tag << 8) | 9
    ldr r10, =(\tag << 8) | 10
    ldr r11, =(\tag << 8) | 11
    ldr r12, =(\tag << 8) | 12
    ldr r13, =(\tag << 8) | 13
    ldr r14, =(\tag << 8) | 14
.if \spsr
    mov r0, #(\tag << 24)
    orr r0, r0, #(SYS | NOINT)
    msr spsr_fsxc, r0
.endif
.endm

@ dump: r2-r7 (the caller's), then r8-r14 of every mode and the SPSRs; returns in SVC mode
dumpall:
    mov r7, lr                @ r7 is shared by all modes
    out r2
    out r3
    out r4
    out r5
    out r6
    setmode SYS
    out r8
    out r9
    out r10
    out r11
    out r12
    out r13
    out r14
    setmode FIQ
    out r8
    out r9
    out r10
    out r11
    out r12
    out r13
    out r14
    mrs r6, spsr
    out r6
    setmode IRQ
    out r13
    out r14
    mrs r6, spsr
    out r6
    setmode ABT
    out r13
    out r14
    mrs r6, spsr
    out r6
    setmode UND
    out r13
    out r14
    mrs r6, spsr
    out r6
    setmode SVC
    out r13
    out r14
    mrs r6, spsr
    out r6
    bx r7

@ fill the scratch area (64 words) with values made of \tag
.macro fillscratch tag
    ldr r3, =scratch
    mov r4, #0
1:
    orr r5, r4, #(\tag << 16)
    str r5, [r3, r4, lsl #2]
    add r4, r4, #1
    cmp r4, #64
    blt 1b
.endm

@ one user-bank store test: mode \m, base \rn (set to scratch + 128, the middle), instruction \insn; then the final base (captured in r7
@ right after the instruction), the whole scratch area and dumpall
.macro stmtest m, rn, insn
    setmode \m
    fillscratch 0x5A
    ldr \rn, =scratch + 128
    \insn
    mov r7, \rn
    setmode SVC
    out r7
    mov r2, #0
    ldr r3, =scratch
3:
    ldr r4, [r3, r2, lsl #2]
    out r4
    add r2, r2, #1
    cmp r2, #64
    blt 3b
    bl dumpall
    b 8f
    .ltorg
8:
.endm

@ one user-bank load test (registers reset first): the final base (r7), the loaded r0 and r1 (kept in SVC r14/r13, which dumpall then
@ overwrites), dumpall with the loaded r2-r6 untouched
.macro ldmtest m, rn, insn, tag
    bl resetall
    setmode \m
    fillscratch \tag
    ldr \rn, =scratch + 128
    \insn
    mov r7, \rn
    setmode SVC
    mov r14, r0
    mov r13, r1
    out r7
    out r14
    out r13
    bl dumpall
    b 8f
    .ltorg
8:
.endm

@ registers of every mode to their initial test values
resetall:
    mov r7, lr
    setmode SYS
    fillmode 0x1F, 0
    setmode FIQ
    fillmode 0x11, 1
    setmode IRQ
    fillmode 0x12, 1
    setmode ABT
    fillmode 0x17, 1
    setmode UND
    fillmode 0x1B, 1
    setmode SVC
    fillmode 0x13, 1
    mov r2, #0x22
    mov r3, #0x33
    mov r4, #0x44
    mov r5, #0x55
    mov r6, #0x66
    bx r7

    .global banktest
    .type banktest, %function
banktest:
    stmfd sp!, {r4-r11, lr}
    ldr r1, =outPos
    str r0, [r1]
    ldr r1, =outStart
    str r0, [r1]
    mrs r0, cpsr
    ldr r1, =savedCpsr
    str r0, [r1]
    ldr r1, =savedSp
    str sp, [r1]

    @ save every bank (r8-r14) and SPSR
    ldr r2, =saveArea
    setmode FIQ
    mrs r0, spsr
    stmia r2!, {r0, r8-r14}
    setmode IRQ
    mrs r0, spsr
    stmia r2!, {r0, r8-r14}
    setmode SVC
    mrs r0, spsr
    stmia r2!, {r0, r8-r14}
    setmode ABT
    mrs r0, spsr
    stmia r2!, {r0, r8-r14}
    setmode UND
    mrs r0, spsr
    stmia r2!, {r0, r8-r14}
    setmode SYS
    stmia r2!, {r8-r14}

    @ T0: the initial values of every bank after MSR to every mode
    bl resetall
    bl dumpall

    @ T1: STM ^ (user bank) from each privileged mode, four addressing modes, with and without writeback, Rn first/middle/last/only/absent
    .irp mode, FIQ, IRQ, SVC, ABT, UND
    bl resetall
    stmtest \mode, r2, "stmia r2, {r0-r14}^"
    bl resetall
    stmtest \mode, r2, "stmib r2, {r2, r8-r14}^"
    bl resetall
    stmtest \mode, r3, "stmda r3, {r1, r3, r13, r14}^"
    bl resetall
    stmtest \mode, r13, "stmdb r13, {r0, r1, r13, r14}^"
    bl resetall
    stmtest \mode, r2, "stmib r2!, {r2-r6}^"
    bl resetall
    stmtest \mode, r3, "stmda r3!, {r1, r3, r5}^"
    bl resetall
    stmtest \mode, r4, "stmdb r4!, {r1, r2, r4}^"
    bl resetall
    stmtest \mode, r5, "stmia r5!, {r5}^"
    bl resetall
    stmtest \mode, r6, "stmib r6!, {r8-r14}^"
    bl resetall
    stmtest \mode, r8, "stmdb r8!, {r8-r14}^"
    bl resetall
    stmtest \mode, r13, "stmia r13!, {r0, r13, r14}^"
    bl resetall
    stmtest \mode, r3, "stmib r3!, {r1, r3, r5}^"
    bl resetall
    stmtest \mode, r4, "stmia r4!, {r2, r4}^"
    .endr

    @ T2: LDM ^ without R15 (user bank), the same forms, from each privileged mode
    .irp mode, FIQ, IRQ, SVC, ABT, UND
    ldmtest \mode, r2, "ldmia r2, {r0-r14}^", 0x71
    ldmtest \mode, r2, "ldmib r2, {r2, r8-r14}^", 0x79
    ldmtest \mode, r3, "ldmda r3, {r1, r3, r13, r14}^", 0x7A
    ldmtest \mode, r13, "ldmdb r13, {r0, r13, r14}^", 0x7B
    ldmtest \mode, r2, "ldmib r2!, {r2-r6}^", 0x72
    ldmtest \mode, r3, "ldmda r3!, {r1, r3, r5}^", 0x73
    ldmtest \mode, r4, "ldmdb r4!, {r1, r2, r4}^", 0x74
    ldmtest \mode, r5, "ldmia r5!, {r5}^", 0x75
    ldmtest \mode, r6, "ldmib r6!, {r8-r14}^", 0x76
    ldmtest \mode, r8, "ldmdb r8!, {r8-r14}^", 0x77
    ldmtest \mode, r13, "ldmia r13!, {r0, r13, r14}^", 0x78
    ldmtest \mode, r3, "ldmib r3!, {r1, r3, r5}^", 0x7C
    ldmtest \mode, r4, "ldmia r4!, {r2, r4}^", 0x7D
    .endr

    @ T3: exception returns: MOVS PC, LR from SVC (SPSR = SYS) and LDM with PC ^ from IRQ (SPSR = SVC)
    bl resetall
    setmode SVC
    mov r0, #(SYS | NOINT)
    msr spsr_fsxc, r0
    ldr lr, =t3a
    movs pc, lr
t3a:
    mrs r6, cpsr
    setmode SVC
    mov r2, r6
    bl dumpall
    bl resetall
    setmode IRQ
    mov r0, #(SVC | NOINT)
    msr spsr_fsxc, r0
    ldr r3, =scratch
    mov r4, #0x99
    ldr r5, =t3b
    stmia r3, {r4, r5}           @ [scratch] = 0x99 (to r9), [scratch + 4] = t3b (to pc)
    ldmia r3, {r9, pc}^
t3b:
    mrs r6, cpsr
    mov r2, r6
    mov r3, r9
    bl dumpall

    @ T4: an unknown mode value (0x00) between writes, then a known mode again
    bl resetall
    setmode SVC
    msr cpsr_c, #(0x00 | NOINT)
    mov r13, #0x4D
    mov r14, #0x4E
    mov r8, #0x48
    setmode IRQ
    mov r13, #0x4F
    setmode SVC
    bl dumpall

    @ restore every bank and SPSR, the mode and the stack
    ldr r2, =saveArea
    setmode FIQ
    ldmia r2!, {r0, r8-r14}
    msr spsr_fsxc, r0
    setmode IRQ
    ldmia r2!, {r0, r8-r14}
    msr spsr_fsxc, r0
    setmode SVC
    ldmia r2!, {r0, r8-r14}
    msr spsr_fsxc, r0
    setmode ABT
    ldmia r2!, {r0, r8-r14}
    msr spsr_fsxc, r0
    setmode UND
    ldmia r2!, {r0, r8-r14}
    msr spsr_fsxc, r0
    setmode SYS
    ldmia r2!, {r8-r14}
    ldr r1, =savedCpsr
    ldr r0, [r1]
    msr cpsr_fsxc, r0
    ldr r1, =savedSp
    ldr sp, [r1]
    ldr r1, =outPos
    ldr r0, [r1]
    ldr r1, =outStart
    ldr r1, [r1]
    sub r0, r0, r1
    lsr r0, r0, #2
    ldmfd sp!, {r4-r11, lr}
    bx lr

@ void stayInIrqMode(void): IRQ mode with interrupts disabled, distinctive banked registers, forever (the save-state test)
    .global stayInIrqMode
    .type stayInIrqMode, %function
stayInIrqMode:
    setmode IRQ
    fillmode 0x92, 1
1:
    add r8, r8, #1
    b 1b

    .ltorg

    .data
    .align 2
outPos: .word 0
outStart: .word 0
savedCpsr: .word 0
savedSp: .word 0
saveArea: .space 4 * 48
scratch: .space 4 * 64
