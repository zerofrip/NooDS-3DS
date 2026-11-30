// Gate G1 of the NooDS-3DS JIT design: does rewriting generated code at the same address take effect?
// For block sizes of 4, 16 and 64 words and N iterations: each iteration overwrites the block with "mov r0, #k; nops; bx lr"
// for a new k, flushes the data cache (and optionally invalidates the instruction cache by one of four methods), calls the block
// and checks the result. Methods: 0 = data-cache flush only, 1 = flush + PROT again, 2 = Luma svc 0x93 (invalidate I-cache range),
// 3 = Luma svc 0x94 (invalidate entire I-cache). Result: sdmc:/jit_bench/g1.txt.
#include <3ds.h>
#include <malloc.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static FILE *g_out;
static void report(const char *fmt, ...) {
    char buf[400];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    printf("%s", buf);
    if (g_out) { fputs(buf, g_out); fflush(g_out); }
}

static Handle g_dup;

// Luma3DS custom SVCs (installed in its SVC table: 0x93 invalidateInstructionCacheRange, 0x94 invalidateEntireInstructionCache)
static Result luma_icache_range(uint32_t addr, uint32_t size) {
    register uint32_t r0 __asm__("r0") = addr;
    register uint32_t r1 __asm__("r1") = size;
    __asm__ volatile("svc 0x93" : "+r"(r0) : "r"(r1) : "r2", "r3", "r12", "memory", "cc");
    return (Result)r0;
}
static Result luma_icache_all(void) {
    register uint32_t r0 __asm__("r0");
    __asm__ volatile("svc 0x94" : "=r"(r0) :: "r1", "r2", "r3", "r12", "memory", "cc");
    return (Result)r0;
}

static void sync_code(int method, uint32_t *blk, int nbytes, Result *svcResult) {
    svcFlushProcessDataCache(CUR_PROCESS_HANDLE, (u32)blk, nbytes);
    if (method == 1) *svcResult = svcControlProcessMemory(g_dup, (u32)blk & ~0xFFFu, 0, 0x1000, MEMOP_PROT, MEMPERM_READ | MEMPERM_WRITE | MEMPERM_EXECUTE);
    else if (method == 2) *svcResult = luma_icache_range((u32)blk, nbytes);
    else if (method == 3) *svcResult = luma_icache_all();
}

static int run_method(uint32_t *base, int method, int iters, const char *name) {
    static const int sizes[3] = {4, 16, 64};
    int total_fail = 0;
    Result last = 0;
    for (int si = 0; si < 3; si++) {
        uint32_t *blk = base + si * 256;              // one 1 KB slot per size, fixed address for the whole run
        int n = sizes[si], fail = 0;
        for (int it = 0; it < iters; it++) {
            uint32_t k = (uint32_t)(it * 7 + si) & 0xFF;
            blk[0] = 0xE3A00000u | k;                 // mov r0, #k
            for (int w = 1; w < n - 1; w++) blk[w] = 0xE1A00000u;   // nop
            blk[n - 1] = 0xE12FFF1Eu;                 // bx lr
            sync_code(method, blk, n * 4, &last);
            int v = ((int (*)(void))blk)();
            if (v != (int)k) { if (fail < 3) report("  %s %d words, iteration %d: expected %u, got %d\n", name, n, it, (unsigned)k, v); fail++; }
        }
        report("%s: %d words, %d iterations at one address, %d wrong results (last svc result %08lx)\n", name, n, iters, fail, (unsigned long)last);
        total_fail += fail;
    }
    return total_fail;
}

int main(void) {
    gfxInitDefault();
    consoleInit(GFX_TOP, NULL);
    osSetSpeedupEnable(true);
    g_out = fopen("sdmc:/jit_bench/g1.txt", "w");
    report("G1: instruction cache and rewritten code\n");
    uint32_t *buf = (uint32_t *)memalign(0x1000, 0x10000);
    Result rd = svcDuplicateHandle(&g_dup, CUR_PROCESS_HANDLE);
    Result rp = svcControlProcessMemory(g_dup, (u32)buf, 0, 0x10000, MEMOP_PROT, MEMPERM_READ | MEMPERM_WRITE | MEMPERM_EXECUTE);
    report("duplicate handle %08lx, PROT RWX %08lx\n", (unsigned long)rd, (unsigned long)rp);
    if (rd >= 0 && rp >= 0) {
        const int iters = 1000000;
        const char *names[4] = {"method 0 (data flush only)", "method 1 (flush + PROT again)", "method 2 (Luma svc 0x93)", "method 3 (Luma svc 0x94)"};
        for (int m = 0; m < 4; m++) {
            int f = run_method(buf, m, m == 0 ? iters : iters / 10, names[m]);
            report("RESULT method %d: %s\n", m, f == 0 ? "PASS" : "FAIL");
            if (f == 0) break;
        }
    }
    report("done; press START to exit\n");
    if (g_out) fclose(g_out);
    while (aptMainLoop()) {
        hidScanInput();
        if (hidKeysDown() & KEY_START) break;
        gfxFlushBuffers(); gfxSwapBuffers(); gspWaitForVBlank();
    }
    gfxExit();
    return 0;
}
