// banktests (docs/PICA3D_M3_DESIGN.md 12h V1): the ARM9 and the ARM7 run banktest.s (banked registers, SPSRs, LDM/STM with ^, exception
// returns, an unknown mode value) and dump the whole register file after every test; the ARM9 shows the word counts and checksums of both
// CPUs and of each 1024-word part. The ARM7 writes its results to main RAM at 0x02300000 and its word count to 0x022FFFF0, then stays in
// IRQ mode with interrupts disabled (the save-state test of 12h V2).
#include <nds.h>
#include <stdio.h>

uint32_t banktest(uint32_t *out);
static uint32_t out9[12288];
#define OUT7 ((volatile uint32_t *)0x02300000)
#define COUNT7 (*(volatile uint32_t *)0x022FFFF0)

static uint32_t sum(const volatile uint32_t *p, uint32_t n) {
    uint32_t c = 0x811C9DC5;
    for (uint32_t i = 0; i < n; i++) c = (c ^ p[i]) * 0x01000193;
    return c;
}

int main(void) {
    consoleDemoInit();
    printf("banktests (design 12h)\n");
    uint32_t n9 = banktest(out9);
    uint32_t n7 = 0;
    for (int f = 0; f < 120 && !n7; f++) {
        swiWaitForVBlank();
        DC_InvalidateRange((void *)0x022FFFE0, 32);
        n7 = COUNT7;
    }
    DC_InvalidateRange((void *)0x02300000, 0x8000 * 4);
    printf("ARM9: %lu words, %08lX\n", (unsigned long)n9, (unsigned long)sum(out9, n9));
    printf("ARM7: %lu words, %08lX\n", (unsigned long)n7, (unsigned long)sum(OUT7, n7));
    for (uint32_t i = 0; i < n9; i += 1024) printf("9 %4lu %08lX\n", (unsigned long)i, (unsigned long)sum(out9 + i, (n9 - i < 1024) ? n9 - i : 1024));
    for (uint32_t i = 0; i < n7; i += 1024) printf("7 %4lu %08lX\n", (unsigned long)i, (unsigned long)sum(OUT7 + i, (n7 - i < 1024) ? n7 - i : 1024));
    while (1) swiWaitForVBlank();
    return 0;
}
