// busyrom: M1b speed gate of docs/JIT_M1_DESIGN.md. The ARM9 runs a register-only loop (ALU, multiply, branch: all
// translated in M1b) without waiting for VBlank; the libnds ARM7 idles in swiWaitForVBlank. The top screen shows a counter.
#include <nds.h>
#include <stdio.h>

static volatile u32 sink;

int main(void) {
    consoleDemoInit();
    u32 a = 1, b = 2, c = 3, n = 0;
    while (1) {
        for (int i = 0; i < 4000000; i++) {   // about one second per print, so the interpreted iprintf (THUMB) is a small share
            a = a * 3 + b;
            b ^= a >> 3;
            c += a - b;
        }
        sink = c;
        n++;
        iprintf("\x1b[0;0Hbusyrom %lu %08lx\n", (unsigned long)n, (unsigned long)c);
    }
    return 0;
}
