// jittests: self-modifying code cases of docs/JIT_M1_DESIGN.md 3.4 in one ROM (ARM state). Each case prints a checksum;
// the JIT run must give the same trace as the interpreter run (T-J). Real hardware would need cache maintenance
// (DC_FlushRange, IC_InvalidateRange); they are called so the ROM is also correct there.
#include <nds.h>
#include <stdio.h>

extern u32 sm_inblock(u32 value, u32 instr);
extern u32 sm_target(u32 value);
extern u32 sm_mixed(u32 value);
extern u32 sm_mixed_counter;
extern u32 sm_target_patch[];
extern u32 sm_link_a(u32 value);
extern u32 sm_link_patch[];
extern u32 sm_calls(u32 value);

static u32 addImm(u32 imm) { return 0xE2800000u | (imm & 0xFF); }   // add r0, r0, #imm

static void sync(void *p) {
    DC_FlushRange(p, 32);
    IC_InvalidateRange(p, 32);
}

int main(void) {
    consoleDemoInit();
    u32 c1 = 0, c2 = 0, c3 = 0, c4 = 0, c5 = 0, c6 = 0;
    for (int round = 0; round < 1000000; round++) {
        // Case 1: in-block store
        c1 = c1 * 31 + sm_inblock(round, addImm(round));
        // Case 2: DMA into the target's first word
        static u32 word;
        word = addImm(round * 3);
        DC_FlushRange(&word, 4);
        dmaCopyWords(3, &word, sm_target_patch, 4);
        sync(sm_target_patch);
        c2 = c2 * 31 + sm_target(round);
        // Case 3: a write through the main RAM mirror (+4 MB)
        *(volatile u32 *)((u32)sm_target_patch + 0x400000) = addImm(round * 5);
        sync(sm_target_patch);
        c3 = c3 * 31 + sm_target(round);
        // Case 4: code and data in one page
        c4 = c4 * 31 + sm_mixed(round);
        // M2 case (a): rewrite the linked target block between calls (the linking page is never written)
        sm_link_patch[0] = addImm(round * 7);
        sync(sm_link_patch);
        c5 = c5 * 31 + sm_link_a(round);
        // M2 case (c): BX LR calls and LDR PC / LDM PC returns to THUMB code
        c6 = c6 * 31 + sm_calls(round);
        if ((round & 0x3FF) == 0)
            iprintf("\x1b[0;0Hround %d\n1 %08lx\n2 %08lx\n3 %08lx\n4 %08lx\na %08lx\nc %08lx\n", round, (unsigned long)c1, (unsigned long)c2,
                    (unsigned long)c3, (unsigned long)c4, (unsigned long)c5, (unsigned long)c6);
    }
    while (1) swiWaitForVBlank();
    return 0;
}
