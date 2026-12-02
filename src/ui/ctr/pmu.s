@ ARM11 performance monitor of the calling core (measurement option pmu=, src/ui/ctr/main_3ds.cpp). The monitor registers
@ (CP15 c15, c12) are privileged: the functions run through Rosalina's svcCustomBackdoor (svc 0x80, Luma3DS), which calls
@ the given function in supervisor mode with the caller's r1 as r0, the way pcsx_rearmed's frontend/3ds/utils.S uses it.

  .text
  .arm
  .balign 4

@ void pmuSetup(uint32_t pmnc): write the Performance Monitor Control Register (event selection, enable, counter reset)
  .global pmuSetup
  .type pmuSetup, %function
pmuSetup:
  mov r1, r0
  adr r0, pmuSetupKernel
  svc 0x80
  bx lr

pmuSetupKernel:
  mcr p15, 0, r0, c15, c12, 0
  bx lr

@ void pmuRead(uint32_t *out): out[0] cycle counter, out[1] count register 0, out[2] count register 1
  .global pmuRead
  .type pmuRead, %function
pmuRead:
  mov r1, r0
  adr r0, pmuReadKernel
  svc 0x80
  bx lr

pmuReadKernel:
  mrc p15, 0, r1, c15, c12, 1
  str r1, [r0]
  mrc p15, 0, r1, c15, c12, 2
  str r1, [r0, #4]
  mrc p15, 0, r1, c15, c12, 3
  str r1, [r0, #8]
  bx lr

@ uint32_t pmuL1Desc(void *ptr): the first-level page table entry of a virtual address (bits 1:0: 1 coarse page table, 2 section,
@ with bit 18 a 16 MB supersection), read like pcsx_rearmed's ctr_get_tlbe_k: TTBR0 masked by TTBCR.N, the kernel's FCRAM view at 0xE0000000
  .global pmuL1Desc
  .type pmuL1Desc, %function
pmuL1Desc:
  mov r1, r0
  adr r0, pmuL1DescKernel
  svc 0x80
  bx lr

pmuL1DescKernel:
  mrc p15, 0, r1, c2, c0, 0
  mrc p15, 0, r2, c2, c0, 2
  and r2, r2, #7
  mvn r3, #0x3F00
  bic r3, r3, #0xFF
  asr r3, r3, r2
  and r1, r1, r3
  orr r1, r1, #0xE0000000
  lsr r0, r0, #20
  ldr r0, [r1, r0, lsl #2]
  bx lr
