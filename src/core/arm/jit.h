/*
    Copyright 2026 NooDS-3DS contributors

    This file is part of NooDS.

    NooDS is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    NooDS is distributed in the hope that it will be useful, but
    WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
    General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with NooDS. If not, see <https://www.gnu.org/licenses/>.
*/


// ARM recompiler (docs/JIT_M1_DESIGN.md). A block starts at the address of the next ARM-state instruction (R15 - 4 between
// instructions) and lies inside one 4 KB page.
// - On a 3DS (native) the ARM9 blocks are translated host code (M1b: data processing, multiplies, B, BL). A block is the
//   longest run of translatable instructions from its address (at most 64, ending after a branch); an address whose first
//   instruction is not translatable is interpreted. ARM7 code is interpreted until M1e.
// - Elsewhere (PC tests) a block is a list of calls of the slice-loop body (the M1a form), which exercises cache and dispatcher.
// Exactness against B(Q): a translated block runs only when the remaining budget of the slice is at least the block's maximum
// cost, so B(Q) cannot stop inside it; translated instructions touch no memory, so no task can become due inside it.

#pragma once

#include <cstdint>
#include <cstdio>

class Interpreter;

struct JitStats {
    uint32_t compiled = 0;   // blocks generated
    uint32_t replaced = 0;   // compiles that evicted a valid block of another address (table conflicts)
    uint32_t runs = 0;       // block entries
    uint32_t steps = 0;      // instructions executed by jitStep inside call blocks (portable form)
    uint32_t units = 0;      // cycle units executed in translated code
    uint32_t noBudget = 0;   // translated blocks skipped because the slice budget was below their maximum cost
    uint32_t interp = 0;     // dispatches to an address whose first instruction is not translatable
    uint32_t negHits = 0;    // of these, answered by the negative table (M2 D1)
    uint32_t interpShort = 0;// dispatches to a block below minCost (an entry without code), interpreted
    uint32_t slowExits = 0;  // blocks left before a load or store that needs the interpreter (I/O, protected or unmapped page)
    uint32_t interpArm[2] = {}, interpThumb[2] = {};   // instructions interpreted in runSlice per CPU (J(Q) only)
    uint32_t interpOnlyPages = 0; // pages switched to interpretation (code and data mixed: 8 invalidations)
    uint32_t invalidated = 0;// blocks found stale (their page was written or remapped)
    uint32_t exits = 0;      // call-block runs ended by the stop condition or a PC that left the straight line
    uint32_t flushes = 0;    // whole-cache flushes (code buffer full)
    uint32_t linked = 0;     // M2c: slots linked
    uint32_t slotExits = 0;  // M2c: static exits that returned to the dispatcher (unlinked slots)
    uint32_t unlinks = 0;    // M2c: unlink-all events that found links
    uint32_t chained = 0;    // M2c: link entries taken (blocks entered without the dispatcher)
    uint32_t runs7 = 0, noBudget7 = 0;   // M1e W3: ARM7 block entries and budget skips
    uint32_t failed = 0;     // 1 if the RWX buffer could not be set up (the JIT then stays off)
};

// State block shared with translated code (r10 points to it)
struct JitCtx {
    uint32_t r[16];   // guest registers of the current mode (r0-r14 copied in and out by the dispatcher)
    uint32_t flags;   // guest CPSR in, host CPSR (NZCV) out
    uint32_t next;    // address of the next guest instruction at exit
    uint32_t cost;    // cycle units of the executed instructions
    uint32_t budget;  // units the block may execute (a self-loop repeats while cost + maximum block cost <= budget)
    uint32_t tmp;     // scratch word (post-indexed writeback value)
    uint32_t flagTmp; // guest flags kept during a multiple-transfer page check
    uint32_t slow;    // set when the block left before a memory access it could not do (the interpreter runs it next)
    uint8_t **readMap, **writeMap;   // the ARM9 maps (TCM view)
    uint32_t thumb;   // M2 C2: 1 when an indirect exit targets THUMB code (bit 0 of the target)
    uint32_t cpsrLow; // M2 C3: guest CPSR bits 27-0 (MRS reads them, MSR CPSR_f writes bits 27-24)
    uint32_t lastSlot;// M2 L1: address of the slot of the static exit the block left through (0: another exit)
    uint32_t chained; // M2 V3: link entries taken (counter)
};

class Jit {
public:
    static JitStats stats;
    static int minCost;                       // shortest block worth a call (units); shorter blocks that are not self-loops are interpreted
    static int mutation;                      // test only: 1 flips the condition of translated instructions, 2 flips the shift type
    static bool init();                       // sets up the code buffer once; false when no executable memory is available
    static void flushAll();                   // drops every block of both CPUs
    static void unlinkAll();                  // M2 L5: restores every linked slot of both CPUs to its exit
    static void unlink(int cpu);              // M1e E4: the same for one CPU (0 ARM9, 1 ARM7)
    static uint32_t bufferLimit;              // M2 V2: bytes of the code buffer in use (jitbuf=, at most 8 MB)
    static bool native();                     // true when blocks are generated host code

    // Runs the block at `addr` (the next ARM-state instruction of `cpu`), compiling it first if needed. Returns RUN_DONE
    // when a block ran, RUN_STEP when the next instruction must be interpreted, RUN_REST when the rest of the slice must be
    // interpreted (the budget is below the block's maximum cost; it only shrinks, and interpreting is B(Q) itself)
    enum { RUN_STEP = 0, RUN_DONE = 1, RUN_REST = 2, RUN_UNTRANSLATABLE = 3 };
    int run(Interpreter *cpu, uint32_t addr);

    // Opcode test of design 3.1: random translatable instructions and states, translated single-instruction block
    // against the interpreter. Returns the number of mismatches; writes a summary and the first mismatches to `log`.
    static int selfTest(Interpreter *cpu, int count, uint32_t seed, FILE *log, bool wram7 = false);   // M1e: wram7 = ARM7 WRAM variant
    // Loop test: a three-instruction self-loop in main RAM run by Interpreter::runSlice with Settings::jit 1 and 2 from the
    // same state and budget; compares registers, CPSR, cycles and R15
    static int selfTestLoops(Interpreter *cpu, int count, uint32_t seed, FILE *log, bool wram7 = false);
    // Speed of the busyrom loop block on its own: raw units per second with a large budget, and the time of one
    // block entry and exit (one iteration per call); `ticksPerUs` converts the host timer
    static void selfBench(Interpreter *cpu, FILE *log, uint64_t (*now)(), double ticksPerUs);

    // Classification shared by the translator and the tests: 0 = not translatable, else the kind; `cost` is the CPU's cost
    // when executed (a failed condition costs 1)
    enum Kind { K_NONE = 0, K_DP, K_MUL, K_MULL, K_B, K_LS, K_LSH, K_LDM, K_LDRD, K_DSP, K_BX, K_DPPC, K_PSR };
    static bool exitsBlock(uint32_t op, int kind);   // M2 C2: an indirect exit (the block ends after it)
    static uint8_t **rmapOf(Interpreter *cpu);   // M1e E1: the CPU's read map (the ARM9 TCM view or the ARM7 map)
    static uint8_t **wmapOf(Interpreter *cpu);
    uint32_t runs = 0;   // M1e W1: block entries of this CPU (counter)
    static int classify(uint32_t op, int &cost, bool arm7 = false);   // M1e: the ARM7's rules and costs

private:
    struct Entry { uint32_t addr = 0xFFFFFFFF; uint32_t gen = 0; uint32_t *code = nullptr; uint32_t *link = nullptr; uint32_t count = 0; uint32_t maxCost = 0; uint32_t regMask = 0;
                   uint8_t *page = nullptr; int pageIndex = -1; uint32_t version = 0; };
    static const int TABLE_BITS = 15;
    uint8_t lru[1 << (TABLE_BITS - 1)] = {};   // per set: 1 = way 0 was used last
    Entry table[1 << TABLE_BITS];
    Entry *lookup(Interpreter *cpu, uint32_t addr, bool force = false);
    static void compileCalls(Interpreter *cpu, uint32_t addr, Entry *e);
    static void translate(const uint32_t *words, uint32_t n, uint32_t addr, Entry *e, bool arm7 = false);
    static bool execute(Interpreter *cpu, Entry *e, uint32_t budget);   // true when the block left before a slow access
    uint8_t invalCount[4128] = {}, interpOnly[4128] = {};   // per protectable page (Memory::jitPageIndex)
    // M2 D1: addresses whose first instruction is untranslatable (or whose page is not translated), valid while the address maps
    // the same page and holds the same word; separate from the block table so it cannot evict blocks
    struct NegEntry { uint32_t addr = 0xFFFFFFFF; uint8_t *page = nullptr; uint32_t word = 0; };
    NegEntry neg[4096];
    static bool endsBlock(uint32_t op);
};
