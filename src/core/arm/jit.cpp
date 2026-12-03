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


#include <algorithm>
#include <cstdlib>
#include <cstring>
#include "jit.h"
#include "interpreter.h"
#include "../core.h"

#ifdef __3DS__
#include <3ds.h>
#include <malloc.h>
#endif

JitStats Jit::stats;
int Jit::mutation = 0;
// CHOICE (measured on the console, 2026-11-30): a block call costs about 0.5 us, interpreting about 0.03 us per unit
int Jit::minCost = 16;
uint32_t Jit::bufferLimit = 8 << 20;

namespace {
    const uint32_t BUFFER_BYTES = 8 << 20;    // CHOICE (design 2.8): 8 MB on the console
    const uint32_t MAX_BLOCK_WORDS = 1024;    // upper bound of one block's code (64 instructions)
    uint32_t *buffer = nullptr;               // code buffer (RWX on the 3DS, plain memory elsewhere)
    uint32_t used = 0;                        // words allocated since the last wrap
    uint32_t generation = 1;                  // bumped by flushAll(); table entries of older generations are stale
    bool ready = false, tried = false;
    JitCtx ctx[2];                            // per CPU (index = arm7)
    // M2 L5: linked slots (address and exit value) per CPU; a full list is unlinked as a whole
    struct LinkRec { uint32_t *slot; uint32_t exitVal; };
    const int MAX_LINKS = 16384;
    LinkRec links[2][16384];
    int nLinks[2] = {};

#ifdef __3DS__
    // Luma3DS svc 0x94 (invalidate the entire instruction cache). Design 4, G1: needed once per buffer wrap and, because
    // blocks share cache lines, after every newly written block.
    void invalidateIcache() {
        __asm__ volatile("svc 0x94" ::: "r0", "r1", "r2", "r3", "r12", "memory", "cc");
    }
#endif

    // Host registers: r0-r8 guest r0-r8, r9/r12/lr scratch, r10 JitCtx*, r11 executed cost
    const int S1 = 9, S2 = 12, S3 = 14;
    const uint32_t OFF_FLAGS = 64, OFF_NEXT = 68, OFF_COST = 72, OFF_BUDGET = 76, OFF_TMP = 80, OFF_FLAGTMP = 84, OFF_SLOW = 88, OFF_RMAP = 92, OFF_WMAP = 96,
                   OFF_THUMB = 100, OFF_CPSRLOW = 104, OFF_LASTSLOT = 108, OFF_CHAINED = 112;
    uint32_t dp(uint32_t opc, int rd, int rn, uint32_t op2, bool imm) { return 0xE0000000 | (imm << 25) | (opc << 21) | (rn << 16) | (rd << 12) | op2; }
    const uint32_t OPC_AND = 0, OPC_SUB = 2, OPC_ADD = 4, OPC_MOV = 13, OPC_BIC = 14;
    const uint32_t AL = 0xE;

    // Small ARM assembler with a literal pool and forward branches
    struct Emitter {
        uint32_t *base, *p;
        uint32_t litPos[200], litVal[200]; int nLit = 0;
        uint32_t brPos[400]; int brLabel[400]; int nBr = 0;
        uint32_t label[180] = {};

        explicit Emitter(uint32_t *b) : base(b), p(b) {}
        uint32_t pos() const { return (uint32_t)(p - base); }
        void w(uint32_t v) { *p++ = v; }
        void ldrLit(uint32_t cond, int rd, uint32_t value) {   // ldr{cond} rd, =value
            litPos[nLit] = pos(); litVal[nLit++] = value;
            w((cond << 28) | 0x059F0000 | (rd << 12));
        }
        void b(uint32_t cond, int lab) {                        // b{cond} label
            brPos[nBr] = pos(); brLabel[nBr++] = lab;
            w((cond << 28) | 0x0A000000);
        }
        void bind(int lab) { label[lab] = pos(); }
        void finish() {
            for (int i = 0; i < nBr; i++)
                base[brPos[i]] |= ((label[brLabel[i]] - brPos[i] - 2) & 0xFFFFFF);
            for (int i = 0; i < nLit; i++) {
                uint32_t at = pos();
                w(litVal[i]);
                base[litPos[i]] |= (at - litPos[i] - 2) * 4;   // offset from the ldr's PC (its address + 8)
            }
        }
    };

    const uint32_t PUSH_R4_R11_LR = 0xE92D4FF0, POP_R4_R11_PC = 0xE8BD8FF0;
    const uint32_t MOV_R10_R0 = 0xE1A0A000, MOV_R11_0 = 0xE3A0B000;
    const uint32_t LDM_R10_R0_R8 = 0xE89A01FF, STM_R10_R0_R8 = 0xE88A01FF;
    const uint32_t MSR_CPSR_F_R9 = 0xE128F009, MRS_R9_CPSR = 0xE10F9000;
    uint32_t ldrCtx(int rd, uint32_t off) { return 0xE59A0000 | (rd << 12) | off; }   // ldr rd, [r10, #off]
    uint32_t strCtx(int rd, uint32_t off) { return 0xE58A0000 | (rd << 12) | off; }   // str rd, [r10, #off]
    uint32_t addCost(uint32_t cond, uint32_t c) { return (cond << 28) | 0x028BB000 | c; } // add{cond} r11, r11, #c

    // Cost accounting before an instruction (its condition is evaluated on the flags before it): cost when executed, 1 when not
    void emitCost(Emitter &e, uint32_t cond, int cost) {
        if (cond == AL || cost == 1) { e.w(addCost(AL, cost)); return; }
        e.w(addCost(cond, cost));
        e.w(addCost(cond ^ 1, 1));
    }

    // M2 C2: leave the block to the address in `reg` (s1): with interworking, JitCtx::thumb = bit 0 and the address without it;
    // without, the address as computed (the refill masks it as flushPipeline does in ARM state)
    void emitIndirect(Emitter &e, int reg, int exitLabel, bool interwork) {
        if (interwork && Jit::mutation != 3) {
            e.w(dp(OPC_AND, S2, reg, 1, true));                                     // and s2, reg, #1
            e.w(strCtx(S2, OFF_THUMB));
            e.w(dp(OPC_BIC, reg, reg, 1, true));                                     // bic reg, reg, #1
        }
        if (reg != S1) e.w(dp(OPC_MOV, S1, 0, reg, false));
        e.b(AL, exitLabel);
    }
}

bool Jit::init() {
    if (tried) return ready;
    tried = true;
#ifdef __3DS__
    buffer = (uint32_t *)memalign(0x1000, BUFFER_BYTES);
    Handle dup = 0;
    if (buffer && R_SUCCEEDED(svcDuplicateHandle(&dup, CUR_PROCESS_HANDLE)) &&
        R_SUCCEEDED(svcControlProcessMemory(dup, (u32)buffer, 0, BUFFER_BYTES, MEMOP_PROT, MEMPERM_READ | MEMPERM_WRITE | MEMPERM_EXECUTE)))
        ready = true;
    if (dup) svcCloseHandle(dup);
    if (ready) invalidateIcache();   // the buffer's addresses may still have lines of earlier code in the instruction cache
#else
    buffer = (uint32_t *)malloc(BUFFER_BYTES);
    ready = buffer != nullptr;
#endif
    stats.failed = ready ? 0 : 1;
    return ready;
}

// M1e E1: the maps of a CPU (the ARM9's TCM view, the ARM7's maps); mutation 12 gives the ARM7 the ARM9 maps
uint8_t **Jit::rmapOf(Interpreter *cpu) { return (cpu->arm7 && Jit::mutation != 12) ? cpu->core->memory.readMap7 : cpu->core->memory.readMap9A; }
uint8_t **Jit::wmapOf(Interpreter *cpu) { return (cpu->arm7 && Jit::mutation != 12) ? cpu->core->memory.writeMap7 : cpu->core->memory.writeMap9A; }

bool Jit::native() {
#ifdef __3DS__
    return true;
#else
    return false;
#endif
}

void Jit::unlink(int c) {
    // M1e E4: every linked slot of one CPU jumps to its block's exit again
    if (!nLinks[c]) return;
    for (int i = 0; i < nLinks[c]; i++) links[c][i].slot[0] = links[c][i].exitVal;
    nLinks[c] = 0;
    stats.unlinks++;
}

void Jit::unlinkAll() {
    // M2 L5: every linked slot of both CPUs jumps to its block's exit again
    unlink(0);
    unlink(1);
}

void Jit::flushAll() {
    // Blocks are never rewritten in place; after a flush the allocator restarts at the start of the buffer (M2 L5: the links
    // are undone first, so no list entry points into reused space)
    if (mutation != 9) unlinkAll();   // mutation 9 (V4): not
    generation++;
    used = 0;
    stats.flushes++;
#ifdef __3DS__
    invalidateIcache();
#endif
}

bool Jit::endsBlock(uint32_t op) {
    // Conservative end test of the call-block form: the block ends after anything that is not a plain data-processing,
    // multiply or single load/store instruction that leaves R15 alone; condition 0xF also ends it
    if ((op >> 28) == 0xF) return true;
    uint32_t rd = (op >> 12) & 0xF;
    switch ((op >> 25) & 7) {
        case 0:
            if ((op & 0x0FFFFFF0) == 0x012FFF10 || (op & 0x0FFFFFF0) == 0x012FFF30) return true;
            if ((op & 0x0F900000) == 0x01000000) return true;
            if ((op & 0x0E000090) == 0x00000090) return ((op >> 16) & 0xF) == 15 || rd == 15;
            return rd == 15 && ((op >> 23) & 3) != 2;
        case 1:
            if ((op & 0x0F900000) == 0x03000000) return true;
            return rd == 15 && ((op >> 23) & 3) != 2;
        case 2: case 3:
            return rd == 15 || ((op & 0x02000010) == 0x02000010);
        default:
            return true;
    }
}

int Jit::classify(uint32_t op, int &cost, bool arm7) {
    uint32_t cond = op >> 28;
    if (cond == 0xF) return K_NONE;
    if (arm7) {   // M1e E2: ARM9-only forms (BLX, CLZ, the DSP multiplies, LDRD/STRD) and the multiplies (data-dependent cost)
        if ((op & 0x0FFFFFF0) == 0x012FFF30) return K_NONE;                                   // BLX Rm
        if ((op & 0x0FFF0FF0) == 0x016F0F10) return K_NONE;                                   // CLZ
        if ((op & 0x0F900090) == 0x01000080 || (op & 0x0F900FF0) == 0x01000050) return K_NONE; // DSP multiplies, QADD family
        if ((op & 0x0E1000D0) == 0x000000D0) return K_NONE;                                   // LDRD, STRD
        if ((op & 0x0FC000F0) == 0x00000090 || (op & 0x0F8000F0) == 0x00800090) return K_NONE; // MUL, MLA, long multiplies
    }
    int regs[4], n = 0;   // registers the instruction uses
    int kind = K_NONE;

    if ((op & 0x0E000000) == 0x0A000000) {            // B, BL
        cost = 3;
        return K_B;
    }
    if ((op & 0x0FFFFFD0) == 0x012FFF10) {            // M2 C2: BX, BLX register (Rm != R15)
        if ((op & 0xF) == 15) return K_NONE;
        cost = 3;
        return K_BX;
    }
    if ((op & 0x0FFF0FFF) == 0x010F0000) {            // M2 C3: MRS Rd, CPSR (Rd != R15)
        if (((op >> 12) & 0xF) == 15) return K_NONE;
        cost = arm7 ? 1 : 2;
        return K_PSR;
    }
    if ((op & 0x0FFFFFF0) == 0x0128F000) {            // M2 C3: MSR CPSR_f, Rm (Rm != R15)
        if ((op & 0xF) == 15) return K_NONE;
        cost = 1;
        return K_PSR;
    }
    if ((op & 0x0FFFF000) == 0x0328F000) {            // M2 C3: MSR CPSR_f, #imm
        cost = 1;
        return K_PSR;
    }
    if ((op & 0x0FC000F0) == 0x00000090) {            // MUL, MLA
        kind = K_MUL;
        cost = (op & BIT(20)) ? 4 : 2;
        regs[n++] = (op >> 16) & 0xF; regs[n++] = op & 0xF; regs[n++] = (op >> 8) & 0xF;
        if (op & BIT(21)) regs[n++] = (op >> 12) & 0xF;
    }
    else if ((op & 0x0F8000F0) == 0x00800090) {       // UMULL, UMLAL, SMULL, SMLAL
        kind = K_MULL;
        cost = (op & BIT(20)) ? 5 : 3;
        regs[n++] = (op >> 16) & 0xF; regs[n++] = (op >> 12) & 0xF; regs[n++] = op & 0xF; regs[n++] = (op >> 8) & 0xF;
        if (regs[0] == regs[1]) return K_NONE;        // RdHi == RdLo is unpredictable on the host
    }
    else if ((op & 0x0FFF0FF0) == 0x016F0F10) {       // CLZ
        kind = K_DSP; cost = 1;
        regs[n++] = (op >> 12) & 0xF; regs[n++] = op & 0xF;
    }
    else if ((op & 0x0F900090) == 0x01000080) {       // ARMv5TE signed multiplies
        uint32_t o = (op >> 21) & 3;
        if (o == 0 || (o == 1 && !(op & BIT(5)))) return K_NONE;   // SMLAxy, SMLAWy set Q (the host Q is not the guest's)
        kind = K_DSP;
        cost = (o == 2) ? 2 : 1;
        regs[n++] = (op >> 16) & 0xF; regs[n++] = op & 0xF; regs[n++] = (op >> 8) & 0xF;
        if (o == 2) { regs[n++] = (op >> 12) & 0xF; if (regs[0] == regs[3]) return K_NONE; }
        else if (op & 0xF000) return K_NONE;
    }
    else if ((op & 0x0E1000D0) == 0x000000D0) {       // LDRD, STRD: offset form, even Rd up to r12
        if (!(op & BIT(24)) || (op & BIT(21))) return K_NONE;
        int rd = (op >> 12) & 0xF;
        if ((rd & 1) || rd > 12) return K_NONE;
        kind = K_LDRD; cost = 2;
        regs[n++] = (op >> 16) & 0xF;
        if (!(op & BIT(22))) { if (op & 0xF00) return K_NONE; regs[n++] = op & 0xF; }
    }
    else if ((op & 0x0E000090) == 0x00000090 && (op & 0x60)) {   // LDRH, STRH, LDRSB, LDRSH (not LDRD, STRD, SWP)
        bool load = op & BIT(20), pre = op & BIT(24), wb = op & BIT(21);
        uint32_t sh = (op >> 5) & 3;
        if (!load && sh != 1) return K_NONE;
        if (!pre && wb) return K_NONE;
        int rn = (op >> 16) & 0xF, rd = (op >> 12) & 0xF;
        if ((!pre || wb) && rd == rn) return K_NONE;     // the interpreter's order (writeback, then the load) is kept out
        kind = K_LSH;
        cost = arm7 ? (load ? 3 : 2) : 1;   // M1e: ARM7 loads 3, stores 2
        // M2 C1: a literal load (Rn = R15, pre-indexed immediate offset, no writeback, Rd != R15) reads a constant address
        bool literal = rn == 15 && load && pre && !wb && (op & BIT(22)) && rd != 15;
        if (!literal) regs[n++] = rn;
        regs[n++] = rd;
        if (!(op & BIT(22))) { if (op & 0xF00) return K_NONE; regs[n++] = op & 0xF; }
    }
    else if ((op & 0x0E000000) == 0x08000000) {       // LDM, STM without R15, without ^
        uint32_t list = op & 0xFFFF;
        int rn = (op >> 16) & 0xF;
        bool pc = list & BIT(15);   // M2 C2: LDM with R15 (a load, without ^): an indirect exit with ARM9 interworking
        if ((op & BIT(22)) || (pc && !(op & BIT(20))) || !list || rn == 15) return K_NONE;
        if ((op & BIT(21)) && (list & BIT(rn))) return K_NONE;     // writeback with Rn in the list: the interpreter's rules
        int m = __builtin_popcount(list);
        cost = pc ? m + 4 : arm7 ? ((op & BIT(20)) ? m + 2 : m + 1) : m + (m < 2);   // M1e: ARM7 LDM m + 2, STM m + 1
        return K_LDM;
    }
    else if ((op & 0x0C000000) == 0x04000000) {       // LDR, STR, LDRB, STRB
        bool reg = op & BIT(25), pre = op & BIT(24), wb = op & BIT(21);
        if (reg && (op & 0x10)) return K_NONE;           // media and undefined space
        if (!pre && wb) return K_NONE;                   // LDRT, STRT
        int rn = (op >> 16) & 0xF, rd = (op >> 12) & 0xF;
        if ((!pre || wb) && rd == rn) return K_NONE;
        kind = K_LS;
        bool load = op & BIT(20), word = !(op & BIT(22));
        cost = arm7 ? (load ? 3 : 2) : 1;   // M1e: ARM7 loads 3, stores 2
        // M2 C1: a literal load (Rn = R15, pre-indexed immediate offset, no writeback, Rd != R15) reads a constant address
        bool literal = rn == 15 && load && pre && !wb && !reg && rd != 15;
        // M2 C2: LDR (word) to R15 with Rn != R15: an indirect exit with ARM9 interworking, cost 5
        bool toPc = rd == 15 && load && word && rn != 15;
        if (toPc) cost = 5;
        if (!literal) regs[n++] = rn;
        if (!toPc) regs[n++] = rd;
        if (reg) regs[n++] = op & 0xF;
    }
    else if ((op & 0x0C000000) == 0) {                // data processing
        bool imm = op & BIT(25);
        if (!imm && (op & 0x90) == 0x90) return K_NONE;   // multiply space and extra loads/stores
        uint32_t opc = (op >> 21) & 0xF;
        bool s = op & BIT(20);
        if (opc >= 8 && opc <= 11 && !s) return K_NONE;   // MRS, MSR, BX and other miscellaneous instructions
        kind = K_DP;
        cost = (!imm && (op & BIT(4))) ? 2 : 1;
        // M2 C2: no S, Rd = R15 (MOV PC, LR; ADD PC, ...): an indirect exit without interworking, cost 3 (+1 register shift)
        if (((op >> 12) & 0xF) == 15 && !s && (opc < 8 || opc > 11)) { kind = K_DPPC; cost += 2; }
        else if (opc < 8 || opc > 11) regs[n++] = (op >> 12) & 0xF;   // Rd (not for TST, TEQ, CMP, CMN)
        if (opc != 13 && opc != 15) regs[n++] = (op >> 16) & 0xF; // Rn (not for MOV, MVN)
        if (!imm) {
            regs[n++] = op & 0xF;
            if (op & BIT(4)) regs[n++] = (op >> 8) & 0xF;
        }
    }
    else return K_NONE;

    // No R15 anywhere (reads of R15 and writes to it stay interpreted); at most three distinct registers of r9-r14
    int high[4], nh = 0;
    for (int i = 0; i < n; i++) {
        if (regs[i] == 15) return K_NONE;
        if (regs[i] >= 9) {
            bool seen = false;
            for (int j = 0; j < nh; j++) seen |= high[j] == regs[i];
            if (!seen) high[nh++] = regs[i];
        }
    }
    if (nh > 3) return K_NONE;
    if (kind == K_DPPC && nh > 2) return K_NONE;   // the result needs a free scratch register
    return kind;
}

bool Jit::exitsBlock(uint32_t op, int kind) {
    // M2 C2: indirect exits end a block (as a branch does)
    if (kind == K_BX || kind == K_DPPC) return true;
    if (kind == K_LDM) return (op & BIT(15)) && (op & 0x0E000000) == 0x08000000;
    if (kind == K_LS) return ((op >> 12) & 0xF) == 15;
    return false;
}

void Jit::translate(const uint32_t *words, uint32_t n, uint32_t addr, Entry *ent, bool arm7) {
    // Code for n translatable ARM9 instructions starting at guest address `addr`
    if (used + MAX_BLOCK_WORDS > std::min<uint32_t>(bufferLimit, BUFFER_BYTES) / 4) flushAll();
    Emitter e(buffer + used);
    enum { L_END = 0, L_TAKEN = 1, L_COMMON = 2, L_HEAD = 3, L_TEXIT = 4, L_RET = 5, L_LINK = 6, L_LFAIL = 7, L_ENTRY = 8 };
    uint32_t maxCost = 0, takenTarget = 0, alCost = 0;
    bool branchAtEnd = false;
    uint32_t alFrom[65] = {};   // alFrom[i]: prepaid cost of the unconditional instructions i..n-1 (refund of an exit before i)
    for (uint32_t i = 0; i < n; i++) {
        int c = 0; classify(words[i], c, arm7);
        maxCost += c;
        if ((words[i] >> 28) == AL) alCost += c;
    }
    for (int i = (int)n - 1; i >= 0; i--) { int c = 0; classify(words[i], c, arm7); alFrom[i] = alFrom[i + 1] + (((words[i] >> 28) == AL) ? c : 0); }
    struct Slow { int label; uint32_t refund, addr; bool flagsInCtx; } slow[64]; int nSlow = 0;

    // M2 L1: two slots of three words at the block start (jump target, guest target, exit value), filled after finish()
    uint32_t *slotBase = buffer + used;
    for (int k = 0; k < 6; k++) e.w(0);

    // M2 L2: link entry (a linked jump from another block of the chain: host r0-r8, r10 and r11 are live, the guest registers
    // and flags are in JitCtx). The budget check equals the dispatcher's rule; the flags are reloaded after it
    e.bind(L_LINK);
    if (mutation != 5) {
        e.w(ldrCtx(S2, OFF_BUDGET));
        e.w(dp(OPC_SUB, S2, S2, 11, false));                                     // s2 = budget - units of the chain
        e.ldrLit(AL, S3, maxCost);
        e.w(0xE1500000 | (S2 << 16) | S3);                                       // cmp s2, s3
        e.b(0x3, L_LFAIL);                                                       // blo: no budget for this block
    }
    e.w(ldrCtx(S2, OFF_CHAINED));
    e.w(dp(OPC_ADD, S2, S2, 1, true));
    e.w(strCtx(S2, OFF_CHAINED));
    e.w(ldrCtx(S1, OFF_FLAGS));
    e.w(MSR_CPSR_F_R9);
    e.b(AL, L_HEAD);

    e.bind(L_ENTRY);
    e.w(PUSH_R4_R11_LR);
    e.w(MOV_R10_R0);
    e.w(LDM_R10_R0_R8);
    e.w(ldrCtx(S1, OFF_FLAGS));
    e.w(MSR_CPSR_F_R9);
    e.w(MOV_R11_0);

    // Loop head: the unconditional instructions' costs in one sum (no exit lies between the head and the block end);
    // each conditional instruction adds its own cost before it
    e.bind(L_HEAD);
    for (uint32_t left = alCost; left; ) { uint32_t c = std::min<uint32_t>(left, 255); e.w(addCost(AL, c)); left -= c; }

    for (uint32_t i = 0; i < n; i++) {
        uint32_t op = words[i], a = addr + 4 * i;
        int cost = 0, kind = classify(op, cost, arm7);
        uint32_t cond = op >> 28;
        if (cond != AL) emitCost(e, cond, cost);

        if (kind == K_B) {
            // R15 reads as the address + 8; BL stores the address + 4 in R14 (kept in the JitCtx)
            takenTarget = a + 8 + ((int32_t)(op << 8) >> 6);
            if (op & BIT(24)) {
                e.ldrLit(AL, S1, a + 4);
                e.w((cond << 28) | 0x058A0000 | (S1 << 12) | (14 * 4));   // str{cond} r9, [r10, #56]
            }
            e.b(cond, L_TAKEN);
            branchAtEnd = true;
            break;
        }

        if (kind == K_LDM || kind == K_LDRD) {
            // Several words from one page (LDM/STM: the list in ascending order; LDRD/STRD: Rd, Rd + 1 at the address and
            // the address + 4, as the interpreter reads them). The interpreter handles a range that crosses a page.
            bool load, isLdm = kind == K_LDM;
            int rn = (op >> 16) & 0xF, regsList[16], m = 0;
            uint32_t list;
            if (isLdm) { load = op & BIT(20); list = op & 0xFFFF; }
            else { load = ((op >> 5) & 3) == 2; int r0 = (op >> 12) & 0xF; list = BIT(r0) | BIT(r0 + 1); }
            for (int r = 0; r < 16; r++) if (list & BIT(r)) regsList[m++] = r;
            int skip = 100 + i;
            if (cond != AL) e.b(cond ^ 1, skip);
            int base = rn;
            if (rn >= 9) { e.w(ldrCtx(S1, rn * 4)); base = S1; }
            if (isLdm) {   // start address: IA rn, IB rn + 4, DA rn - 4m + 4, DB rn - 4m
                bool pre = op & BIT(24), up = op & BIT(23);
                int startOff = up ? (pre ? 4 : 0) : (pre ? -4 * m : -4 * m + 4);
                if (startOff > 0) e.w(dp(OPC_ADD, S1, base, startOff, true));
                else if (startOff < 0) e.w(dp(OPC_SUB, S1, base, -startOff, true));
                else if (base != S1) e.w(dp(OPC_MOV, S1, 0, base, false));
            }
            else {
                int addOpc = (op & BIT(23)) ? OPC_ADD : OPC_SUB;
                if (op & BIT(22)) {
                    uint32_t imm = ((op >> 4) & 0xF0) | (op & 0xF);
                    if (imm) e.w(dp(addOpc, S1, base, imm, true)); else if (base != S1) e.w(dp(OPC_MOV, S1, 0, base, false));
                }
                else {
                    int mreg = op & 0xF; if (mreg >= 9) { e.w(ldrCtx(S2, mreg * 4)); mreg = S2; }
                    e.w(dp(addOpc, S1, base, mreg, false));
                }
            }
            e.w(0xE10F0000 | (S3 << 12));                                            // mrs s3, cpsr
            e.w(strCtx(S3, OFF_FLAGTMP));
            e.w(dp(OPC_MOV, S3, 0, (12 << 7) | (1 << 5) | S1, false));             // mov s3, s1, lsr #12
            e.w(ldrCtx(S2, load ? OFF_RMAP : OFF_WMAP));
            e.w(0xE7900000 | (S2 << 16) | (S2 << 12) | (2 << 7) | S3);             // ldr s2, [s2, s3, lsl #2]
            e.w(dp(OPC_MOV, S3, 0, (20 << 7) | S1, false));                         // offset in the page, word aligned
            e.w(dp(OPC_MOV, S3, 0, (20 << 7) | (1 << 5) | S3, false));
            e.w(dp(OPC_BIC, S3, S3, 3, true));
            e.w(0xE3500000 | (S2 << 16));                                            // cmp s2, #0
            slow[nSlow] = { 12 + nSlow, alFrom[i] + (cond != AL ? (uint32_t)cost : 0), a, true };
            e.b(0x0, slow[nSlow].label);
            e.w(dp(OPC_ADD, S2, S2, S3, false));                                     // add s2, s2, s3: the first word
            if (m > 1) e.w(dp(OPC_ADD, S3, S3, 4 * (m - 1), true));
            e.w(0xE3100A01 | (S3 << 16));                                            // tst s3, #0x1000: the last word in the next page
            e.b(0x1, slow[nSlow].label);                                             // bne slow
            nSlow++;
            e.w(ldrCtx(S3, OFF_FLAGTMP));
            e.w(0xE128F000 | S3);                                                    // msr cpsr_f, s3
            for (int k = 0; k < m; k++) {
                int r = regsList[k];
                if (load) {
                    if (r < 9) e.w(0xE5900000 | (S2 << 16) | (r << 12) | (4 * k));
                    else { e.w(0xE5900000 | (S2 << 16) | (S3 << 12) | (4 * k)); e.w(strCtx(S3, r == 15 ? OFF_TMP : r * 4)); }   // R15: kept for the exit
                }
                else {
                    if (r < 9) e.w(0xE5800000 | (S2 << 16) | (r << 12) | (4 * k));
                    else { e.w(ldrCtx(S3, r * 4)); e.w(0xE5800000 | (S2 << 16) | (S3 << 12) | (4 * k)); }
                }
            }
            if (isLdm && (op & BIT(21))) {   // writeback rn +/- 4m (rn is not in the list)
                int opc = (op & BIT(23)) ? OPC_ADD : OPC_SUB;
                if (rn < 9) e.w(dp(opc, rn, rn, 4 * m, true));
                else { e.w(ldrCtx(S3, rn * 4)); e.w(dp(opc, S3, S3, 4 * m, true)); e.w(strCtx(S3, rn * 4)); }
            }
            if (isLdm && (list & BIT(15))) {   // M2 C2: exit to the loaded R15 with ARM9 interworking (M1e: none on the ARM7)
                e.w(ldrCtx(S1, OFF_TMP));
                emitIndirect(e, S1, L_COMMON, !arm7);
            }
            if (cond != AL) e.bind(skip);
            continue;
        }

        if (kind == K_BX) {   // M2 C2: BX/BLX Rm: read Rm, then (BLX) R14 = a + 4, then exit with interworking
            int skip = 100 + i, rm = op & 0xF;
            bool link = op & BIT(5);
            if (cond != AL) e.b(cond ^ 1, skip);
            if (link && mutation == 4) { e.ldrLit(AL, S2, a + 4); e.w(strCtx(S2, 14 * 4)); }
            if (rm < 9) e.w(dp(OPC_MOV, S1, 0, rm, false)); else e.w(ldrCtx(S1, rm * 4));
            if (link && mutation != 4) { e.ldrLit(AL, S2, a + 4); e.w(strCtx(S2, 14 * 4)); }
            emitIndirect(e, S1, L_COMMON, true);
            if (cond != AL) e.bind(skip);
            continue;
        }

        if (kind == K_PSR) {   // M2 C3: MRS Rd, CPSR; MSR CPSR_f, Rm / #imm
            int skip = 100 + i;
            if (cond != AL) e.b(cond ^ 1, skip);
            if ((op & 0x0FFF0FFF) == 0x010F0000) {
                int rd = (op >> 12) & 0xF, dst = rd < 9 ? rd : S1;
                e.w(MRS_R9_CPSR);                                                    // mrs s1, cpsr: the guest NZCV
                e.w(dp(OPC_AND, S1, S1, (4 << 8) | 0xF0, true));                     // and s1, s1, #0xF0000000
                e.w(ldrCtx(S2, OFF_CPSRLOW));
                e.w(dp(12 /*ORR*/, dst, S1, S2, false));
                if (rd >= 9) e.w(strCtx(S1, rd * 4));
            }
            else {
                if (op & BIT(25)) {
                    uint32_t v = op & 0xFF, sh = (op >> 7) & 0x1E;
                    e.ldrLit(AL, S1, sh ? ((v >> sh) | (v << (32 - sh))) : v);
                }
                else { int rm = op & 0xF; if (rm < 9) e.w(dp(OPC_MOV, S1, 0, rm, false)); else e.w(ldrCtx(S1, rm * 4)); }
                e.w(dp(OPC_AND, S2, S1, (4 << 8) | 0xF0, true));                     // and s2, s1, #0xF0000000
                e.w(0xE128F000 | S2);                                                // msr cpsr_f, s2: NZCV
                e.w(dp(OPC_AND, S1, S1, (4 << 8) | 0x0F, true));                     // and s1, s1, #0x0F000000
                e.w(ldrCtx(S2, OFF_CPSRLOW));
                e.w(dp(OPC_BIC, S2, S2, (4 << 8) | 0x0F, true));                     // bic s2, s2, #0x0F000000
                e.w(dp(12 /*ORR*/, S2, S2, S1, false));
                e.w(strCtx(S2, OFF_CPSRLOW));
            }
            if (cond != AL) e.bind(skip);
            continue;
        }

        if (kind == K_LS || kind == K_LSH) {
            // Single load or store through the CPU's map (2.4). A null page pointer (I/O, unmapped, protected for the JIT)
            // leaves the block before the instruction with the flags restored; the interpreter executes it next.
            bool load = op & BIT(20), pre = op & BIT(24), up = op & BIT(23), wb = !pre || (op & BIT(21));
            int rn = (op >> 16) & 0xF, rd = (op >> 12) & 0xF, rm = op & 0xF;
            int size;   // 0 word, 1 byte, 2 halfword, 3 signed byte, 4 signed halfword
            if (kind == K_LS) size = (op & BIT(22)) ? 1 : 0;
            else size = (((op >> 5) & 3) == 1) ? 2 : (((op >> 5) & 3) == 2 ? 3 : 4);
            int skip = 100 + i;
            if (cond != AL) e.b(cond ^ 1, skip);

            // s1 = base (+ offset for pre-indexing); post-indexing keeps the new base in JitCtx::tmp
            int base = rn;
            if (rn == 15) { e.ldrLit(AL, S1, a + 8); base = S1; }   // M2 C1: a literal load (R15 reads as the address + 8)
            else if (rn >= 9) { e.w(ldrCtx(S1, rn * 4)); base = S1; }
            int addOpc = up ? OPC_ADD : OPC_SUB;
            auto emitOffset = [&](int dstReg, int baseReg) {
                if (kind == K_LS && (op & BIT(25))) {            // register, shifted by an immediate
                    int m = rm; if (rm >= 9) { e.w(ldrCtx(S2, rm * 4)); m = S2; }
                    e.w(dp(addOpc, dstReg, baseReg, (op & 0xFF0) | m, false));
                }
                else if (kind == K_LS) {                          // 12-bit immediate in up to two parts
                    uint32_t imm = op & 0xFFF, lo = imm & 0xFF, hi = imm >> 8;
                    if (!imm) { if (dstReg != baseReg) e.w(dp(OPC_MOV, dstReg, 0, baseReg, false)); }
                    else {
                        int from = baseReg;
                        if (lo) { e.w(dp(addOpc, dstReg, from, lo, true)); from = dstReg; }
                        if (hi) { e.w(dp(addOpc, dstReg, from, (12 << 8) | hi, true)); }
                    }
                }
                else if (op & BIT(22)) {                          // halfword forms, 8-bit immediate
                    uint32_t imm = ((op >> 4) & 0xF0) | (op & 0xF);
                    if (imm) e.w(dp(addOpc, dstReg, baseReg, imm, true));
                    else if (dstReg != baseReg) e.w(dp(OPC_MOV, dstReg, 0, baseReg, false));
                }
                else {                                            // halfword forms, register
                    int m = rm; if (rm >= 9) { e.w(ldrCtx(S2, rm * 4)); m = S2; }
                    e.w(dp(addOpc, dstReg, baseReg, m, false));
                }
            };
            if (pre) emitOffset(S1, base);
            else {
                emitOffset(S1, base);
                e.w(strCtx(S1, OFF_TMP));
                if (rn >= 9) e.w(ldrCtx(S1, rn * 4)); else e.w(dp(OPC_MOV, S1, 0, rn, false));
            }

            // Page pointer; the null test is bracketed (the guest flags are kept in s3 meanwhile)
            e.w(dp(OPC_MOV, S3, 0, (12 << 7) | (1 << 5) | S1, false));             // mov s3, s1, lsr #12
            e.w(ldrCtx(S2, load ? OFF_RMAP : OFF_WMAP));
            e.w(0xE7900000 | (S2 << 16) | (S2 << 12) | (2 << 7) | S3);             // ldr s2, [s2, s3, lsl #2]
            e.w(0xE10F0000 | (S3 << 12));                                            // mrs s3, cpsr
            e.w(0xE3500000 | (S2 << 16));                                            // cmp s2, #0
            slow[nSlow] = { 12 + nSlow, alFrom[i] + (cond != AL ? (uint32_t)cost : 0), a, false };
            e.b(0x0, slow[nSlow].label);                                             // beq slow_i
            nSlow++;
            e.w(0xE128F000 | S3);                                                    // msr cpsr_f, s3
            // Offset in the page, aligned as the interpreter's Memory::read/write<T> do (0xFFC, 0xFFE, 0xFFF)
            e.w(dp(OPC_MOV, S3, 0, (20 << 7) | S1, false));                         // mov s3, s1, lsl #20
            e.w(dp(OPC_MOV, S3, 0, (20 << 7) | (1 << 5) | S3, false));              // mov s3, s3, lsr #20
            if (size == 0) e.w(dp(OPC_BIC, S3, S3, 3, true));
            else if (size == 2 || size == 4) e.w(dp(OPC_BIC, S3, S3, 1, true));
            e.w(dp(OPC_ADD, S2, S2, S3, false));                                     // add s2, s2, s3

            if (load) {
                int dst = (rd >= 9) ? S3 : rd;
                static const uint32_t ldOps[5] = { 0xE5900000, 0xE5D00000, 0xE1D000B0, 0xE1D000D0, 0xE1D000F0 };
                e.w(ldOps[size] | (S2 << 16) | (dst << 12));
                if (arm7 && (size == 2 || size == 4) && !(size == 2 && mutation == 11)) {
                    // M1e E3: an ARM7 halfword load at an odd address: LDRH rotates by 8, LDRSH shifts the sign-extended value by 8
                    e.w(dp(OPC_AND, S2, S1, 1, true));                                   // and s2, s1, #1
                    e.w(dp(OPC_MOV, S2, 0, (3 << 7) | S2, false));                       // mov s2, s2, lsl #3
                    e.w(dp(OPC_MOV, dst, 0, (S2 << 8) | ((size == 2 ? 3 : 2) << 5) | 0x10 | dst, false));   // ror / asr dst, s2
                }
                if (size == 0) {   // the interpreter rotates a misaligned word by 8 x (address & 3)
                    e.w(dp(OPC_AND, S2, S1, 3, true));
                    e.w(dp(OPC_MOV, S2, 0, (3 << 7) | S2, false));                   // mov s2, s2, lsl #3
                    e.w(dp(OPC_MOV, dst, 0, (S2 << 8) | (3 << 5) | 0x10 | dst, false)); // mov dst, dst, ror s2
                }
                if (rd >= 9 && rd != 15) e.w(strCtx(S3, rd * 4));
                if (rd == 15) e.w(strCtx(S3, OFF_FLAGTMP));   // M2 C2: LDR PC, kept for the exit after the writeback (OFF_TMP may hold the new base)
            }
            else {
                int val = rd;
                if (rd >= 9) { e.w(ldrCtx(S3, rd * 4)); val = S3; }
                static const uint32_t stOps[3] = { 0xE5800000, 0xE5C00000, 0xE1C000B0 };
                e.w(stOps[size] | (S2 << 16) | (val << 12));
            }
            if (wb) {   // writeback after the access (Rd != Rn here)
                if (!pre) e.w(ldrCtx(S1, OFF_TMP));
                if (rn >= 9) e.w(strCtx(S1, rn * 4)); else e.w(dp(OPC_MOV, rn, 0, S1, false));
            }
            if (load && rd == 15) {   // M2 C2: exit to the loaded value with ARM9 interworking (M1e: none on the ARM7; mutation 10: with)
                e.w(ldrCtx(S1, OFF_FLAGTMP));
                emitIndirect(e, S1, L_COMMON, !arm7 || mutation == 10);
            }
            if (cond != AL) e.bind(skip);
            continue;
        }

        // Map guest registers r9-r14 to scratch registers; load them all first (a conditional instruction leaves its
        // destination unchanged, so a destination is loaded too), then store the written ones back
        const int scratch[3] = { S1, S2, S3 };
        int mapG[3], nMap = 0;
        auto host = [&](int g) -> int {
            if (g < 9) return g;
            for (int j = 0; j < nMap; j++) if (mapG[j] == g) return scratch[j];
            mapG[nMap] = g;
            e.w(ldrCtx(scratch[nMap], g * 4));
            return scratch[nMap++];
        };

        uint32_t h = op;
        int dst[2] = { -1, -1 };
        auto field = [&](int shift) { int g = (op >> shift) & 0xF; h = (h & ~(0xFu << shift)) | ((uint32_t)host(g) << shift); return g; };
        if (kind == K_DP || kind == K_DPPC) {
            uint32_t opc = (op >> 21) & 0xF;
            bool imm = op & BIT(25);
            if ((opc < 8 || opc > 11) && kind == K_DP) dst[0] = field(12);
            if (opc != 13 && opc != 15) field(16);
            if (!imm) { field(0); if (op & BIT(4)) field(8); }
            if (mutation == 2 && !imm) h ^= 0x20;
        }
        else if (kind == K_MUL) {
            dst[0] = field(16); field(0); field(8);
            if (op & BIT(21)) field(12);
        }
        else if (kind == K_DSP) {
            if ((op & 0x0FFF0FF0) == 0x016F0F10) { dst[0] = field(12); field(0); }          // CLZ
            else if (((op >> 21) & 3) == 2) { dst[0] = field(16); dst[1] = field(12); field(0); field(8); }   // SMLALxy
            else { dst[0] = field(16); field(0); field(8); }                                 // SMULxy, SMULWy
        }
        else { // K_MULL
            dst[0] = field(16); dst[1] = field(12); field(0); field(8);
        }
        if (mutation == 1 && cond != AL) h ^= 0x10000000;
        if (kind == K_DPPC) {   // M2 C2: the result into a free scratch register, then the exit (no interworking)
            int skip = 100 + i, res = scratch[nMap];
            if (cond != AL) e.b(cond ^ 1, skip);
            e.w(((h & ~(0xFu << 12)) & 0x0FFFFFFF) | (AL << 28) | ((uint32_t)res << 12));
            if (res != S1) e.w(dp(OPC_MOV, S1, 0, res, false));
            emitIndirect(e, S1, L_COMMON, false);
            if (cond != AL) e.bind(skip);
            continue;
        }
        e.w(h);
        for (int d = 0; d < 2; d++) {
            if (dst[d] >= 9) e.w(strCtx(host(dst[d]), dst[d] * 4));
        }
    }

    // M2 L1: a static exit stores the state, records its slot and jumps through it (to the return stub, or linked to a block)
    auto slotExit = [&](int k, uint32_t target) {
        e.ldrLit(AL, S1, target);
        e.w(strCtx(S1, OFF_NEXT));
        e.w(STM_R10_R0_R8);
        e.w(MRS_R9_CPSR);
        e.w(strCtx(S1, OFF_FLAGS));
        e.w(strCtx(11, OFF_COST));
        e.ldrLit(AL, S2, (uint32_t)(uintptr_t)(slotBase + 3 * k));
        e.w(strCtx(S2, OFF_LASTSLOT));
        e.w(0xE590F000 | (S2 << 16));                                            // ldr pc, [s2]
    };

    // Fall-through exit: the instruction after the last translated one (slot 0)
    e.bind(L_END);
    slotExit(0, addr + 4 * n);
    e.bind(L_TAKEN);
    if (branchAtEnd && takenTarget == addr) {
        // Self-loop: run the block again while the executed cost plus its maximum cost fits the budget (the dispatcher's
        // rule, so B(Q) cannot stop inside the next iteration); the compare is bracketed to keep the guest flags
        e.w(MRS_R9_CPSR);
        e.w(ldrCtx(S2, OFF_BUDGET));
        e.ldrLit(AL, S3, maxCost);
        e.w(0xE08EE00B);              // add lr, lr, r11
        e.w(0xE15E000C);              // cmp lr, r12
        e.b(0x8, L_TEXIT);            // bhi: no budget for another iteration
        e.w(MSR_CPSR_F_R9);
        e.b(AL, L_HEAD);
        e.bind(L_TEXIT);
        e.w(MSR_CPSR_F_R9);
        // M2 L1: the self-loop's budget failure takes the common exit (lastSlot = 0), not a slot: a slot to the block itself
        // would be linked to its own link entry
        e.ldrLit(AL, S1, addr);
        e.b(AL, L_COMMON);
    }
    slotExit(1, branchAtEnd ? takenTarget : addr + 4 * n);   // the taken branch (slot 1)
    // Exits before a load or store that needs the interpreter: flags back, refund of the prepaid costs, slow flag
    for (int k = 0; k < nSlow; k++) {
        e.bind(slow[k].label);
        if (slow[k].flagsInCtx) e.w(ldrCtx(S3, OFF_FLAGTMP));
        e.w(0xE128F000 | S3);                                                        // msr cpsr_f, s3
        for (uint32_t left = slow[k].refund; left; ) { uint32_t c = std::min<uint32_t>(left, 255); e.w(0xE24BB000 | c); left -= c; }
        e.w(0xE3A00001 | (S1 << 12));                                                // mov s1, #1
        e.w(strCtx(S1, OFF_SLOW));
        e.ldrLit(AL, S1, slow[k].addr);
        e.b(AL, L_COMMON);
    }
    e.bind(L_COMMON);   // indirect and slow exits (no slot: lastSlot = 0)
    e.w(strCtx(S1, OFF_NEXT));
    e.w(STM_R10_R0_R8);
    e.w(MRS_R9_CPSR);
    e.w(strCtx(S1, OFF_FLAGS));
    e.w(strCtx(11, OFF_COST));
    e.w(0xE3A00000 | (S1 << 12));                                                // mov s1, #0
    e.w(strCtx(S1, OFF_LASTSLOT));
    e.bind(L_RET);      // the return stub of the slots (the state is stored)
    e.w(POP_R4_R11_PC);
    e.bind(L_LFAIL);    // link entry without budget: back to the dispatcher at this block (r0-r8 and the flags are stored)
    e.ldrLit(AL, S1, addr);
    e.w(strCtx(S1, OFF_NEXT));
    e.w(0xE3A00000 | (S1 << 12));
    e.w(strCtx(S1, OFF_LASTSLOT));
    e.w(strCtx(11, OFF_COST));
    e.w(POP_R4_R11_PC);
    e.finish();
    uint32_t ret = (uint32_t)(uintptr_t)(e.base + e.label[L_RET]);
    slotBase[0] = ret; slotBase[1] = addr + 4 * n; slotBase[2] = ret;
    slotBase[3] = ret; slotBase[4] = branchAtEnd ? takenTarget : addr + 4 * n; slotBase[5] = ret;

    uint32_t words_used = e.pos();
    ent->code = buffer + used + e.label[L_ENTRY];
    ent->link = buffer + used + e.label[L_LINK];
    used += words_used;
#ifdef __3DS__
    svcFlushProcessDataCache(CUR_PROCESS_HANDLE, (u32)(ent->code - e.label[L_ENTRY]), words_used * 4);   // from the block start: the slots and the link entry lie before ent->code
    invalidateIcache();
#endif
    ent->count = n;
    ent->maxCost = maxCost;
    // Guest registers to copy in and out: every register field of every instruction (conservative), R14 for BL
    uint32_t mask = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t op = words[i];
        if ((op & 0x0E000000) == 0x0A000000) { if (op & BIT(24)) mask |= BIT(14); continue; }
        if ((op & 0x0FFFFFF0) == 0x012FFF30) mask |= BIT(14);   // BLX Rm
        if ((op & 0x0E000000) == 0x08000000) { mask |= (op & 0xFFFF) | BIT((op >> 16) & 0xF); continue; }   // LDM, STM: the list
        if ((op & 0x0E1000D0) == 0x000000D0) mask |= BIT(((op >> 12) & 0xF) + 1);                         // LDRD, STRD: Rd + 1
        mask |= BIT(op & 0xF) | BIT((op >> 8) & 0xF) | BIT((op >> 12) & 0xF) | BIT((op >> 16) & 0xF);
    }
    ent->regMask = mask & 0x7FFF;
    stats.compiled++;
}

void Jit::compileCalls(Interpreter *cpu, uint32_t addr, Entry *ent) {
    // M1a form: up to 64 instructions, the end of the page or the first instruction that may change the control flow; the
    // block stores the expected R15 after each instruction (the next straight-line instruction plus 4)
    if (used + 64 > BUFFER_BYTES / 4) flushAll();
    uint32_t limit = std::min<uint32_t>(64, (0x1000 - (addr & 0xFFF)) >> 2);
    uint8_t *page = (cpu->arm7 ? cpu->core->memory.readMap7 : cpu->core->memory.readMap9A)[addr >> 12];
    uint32_t count = 0;
    while (count < limit) {
        count++;
        if (!page || endsBlock(U8TO32(page, (addr + 4 * (count - 1)) & 0xFFC))) break;
    }
    ent->code = buffer + used;
    for (uint32_t i = 0; i < count; i++) ent->code[i] = addr + 4 * i + 8;
    used += count;
    ent->count = count;
    ent->maxCost = 0;
    stats.compiled++;
}

Jit::Entry *Jit::lookup(Interpreter *cpu, uint32_t addr, bool force) {
    // Two-way set chosen by Fibonacci hashing of the word address
    uint32_t set = (((addr >> 2) * 2654435761u) >> (32 - (TABLE_BITS - 1))) << 1;
    Entry *e = &table[set];
    if (e->addr != addr || e->gen != generation) {
        if (table[set + 1].addr == addr && table[set + 1].gen == generation) e = &table[set + 1];
        else if (e->gen == generation && table[set + 1].gen != generation) e = &table[set + 1];
        else if (e->gen == generation && table[set + 1].gen == generation && (lru[set >> 1] & 1)) e = &table[set + 1];
    }
    lru[set >> 1] = (e == &table[set]) ? 1 : 0;
    Memory &mem = cpu->core->memory;
    if (e->addr == addr && e->gen == generation) {
        // Valid while the address still maps the same backing page and the page was not written since translation
        bool valid = !native() || (rmapOf(cpu)[addr >> 12] == e->page && (e->pageIndex < 0 || mem.jitVersion[e->pageIndex] == e->version));
        if (valid && (!force || e->code)) return e;
        if (valid) e->gen = 0;   // M2 L4: a short block that becomes a link target is translated now
        else {
            stats.invalidated++;
            if (e->pageIndex >= 0 && ++invalCount[e->pageIndex] >= 8 && !interpOnly[e->pageIndex]) { interpOnly[e->pageIndex] = 1; stats.interpOnlyPages++; }   // code and data share the page
            e->gen = 0;
        }
    }
    if (native()) {
        // On a miss, an address whose first instruction is not translatable gets no table entry (such entries filled the
        // table in SM64DS and evicted real blocks: about 1300 recompiles per second)
        uint8_t *page = rmapOf(cpu)[addr >> 12];
        int c;
        if (cpu->core->dsiMode) return nullptr;   // protection covers NDS mode only (no DSi main RAM mirror, 16 MB RAM)
        if (!page || !classify(U8TO32(page, addr & 0xFFC), c, cpu->arm7)) return nullptr;
        int index = mem.jitPageIndex(page);
        if (index == -1 || (index >= 0 && interpOnly[index])) return nullptr;   // VRAM and other memories; mixed pages
    }
    if (e->gen == generation) stats.replaced++;

    uint32_t gen = generation;
    if (native()) {
        // The longest run of translatable instructions (ending after a branch) within 64 and the page
        uint32_t limit = std::min<uint32_t>(64, (0x1000 - (addr & 0xFFF)) >> 2), n = 0, words[64], size = 0;
        uint8_t *page = rmapOf(cpu)[addr >> 12];
        while (page && n < limit) {
            int cost, kind = classify(words[n] = U8TO32(page, (addr + 4 * n) & 0xFFC), cost, cpu->arm7);
            if (kind == K_NONE) break;
            size += (kind == K_LS || kind == K_LSH) ? 48 : (kind == K_LDM || kind == K_LDRD) ? 70 : (kind == K_BX || kind == K_DPPC || kind == K_PSR) ? 20 : 10;   // upper bound of the host words (the literal pool must stay in reach)
            if (size > 640) break;
            n++;
            if (kind == K_B || exitsBlock(words[n - 1], kind)) break;
        }
        // Short blocks cost more as a call than interpreted, unless they loop on themselves
        uint32_t cost = 0;
        for (uint32_t i = 0; i < n; i++) { int c; classify(words[i], c, cpu->arm7); cost += c; }
        // Blocks ending in a branch back to or before their start are loop bodies or loop tails (a slice that ended inside
        // a loop resumes in its middle): translated whatever their length
        bool loopTail = n && (words[n - 1] & 0x0E000000) == 0x0A000000 && addr + 4 * (n - 1) + 8 + ((int32_t)(words[n - 1] << 8) >> 6) <= addr;
        if (n && (loopTail || force || cost >= (uint32_t)minCost)) {
            translate(words, n, addr, e, cpu->arm7);
            // Protect the backing page before the block can run (2.7); the block records the page and its version
            int index = mem.jitPageIndex(page);
            mem.jitProtect(index, page);
            e->page = page;
            e->pageIndex = index;
            e->version = index >= 0 ? mem.jitVersion[index] : 0;
        }
        else { e->code = nullptr; e->link = nullptr; e->count = 0; e->maxCost = 0; e->page = page; e->pageIndex = -1; }
    }
    else compileCalls(cpu, addr, e);
    (void)gen;
    e->addr = addr;
    e->gen = generation;   // a flush inside the compile bumped the generation; the new entry belongs to the new one
    return e;
}

bool Jit::execute(Interpreter *cpu, Entry *e, uint32_t budget) {
    // Copy the guest state in, run the block, copy it out and refill the pipeline at the next instruction
    JitCtx &c = ctx[cpu->arm7];
    // Only the registers the block names are copied (the others keep their values on both sides)
    // M2 L0: all of r0-r14 (a linked block of the chain may name registers this block does not); mutation 6: the old regMask copy
    if (mutation == 6) { for (uint32_t m = e->regMask; m; m &= m - 1) { int i = __builtin_ctz(m); c.r[i] = cpu->regs[i]; } }
    else for (int i = 0; i < 15; i++) c.r[i] = cpu->regs[i];
    c.lastSlot = 0;
    c.flags = cpu->cpsr & 0xF0000000;
    c.cpsrLow = cpu->cpsr & 0x0FFFFFFF;
    c.thumb = 0;
    c.budget = budget;
    c.slow = 0;
    c.readMap = rmapOf(cpu);
    c.writeMap = wmapOf(cpu);
    typedef void (*BlockFn)(JitCtx *);
    ((BlockFn)(void *)e->code)(&c);
    if (mutation == 6) { for (uint32_t m = e->regMask; m; m &= m - 1) { int i = __builtin_ctz(m); cpu->regs[i] = c.r[i]; } }
    else for (int i = 0; i < 15; i++) cpu->regs[i] = c.r[i];
    cpu->cpsr = (cpu->cpsr & 0x00FFFFFF) | (c.flags & 0xF0000000) | (c.cpsrLow & 0x0F000000);   // M2 C3: bits 27-24 from MSR
    cpu->cycles += c.cost << cpu->sliceShift;
    stats.chained += c.chained;
    c.chained = 0;
    stats.units += c.cost << cpu->sliceShift;

    // Pipeline refill at c.next, as flushPipeline() does (R15 = next + 4, pipeline[0] = word at next, pipeline[1] and the
    // fetch pointer for next + 4, both through the instruction read map); the general path handles unmapped pages and the
    // last word of a page
    uint32_t next = c.next & ~3u;
    uint8_t *page = rmapOf(cpu)[next >> 12];
    if (c.thumb) {   // M2 C2: an indirect exit to THUMB code
        cpu->cpsr |= BIT(5);
        cpu->regs[15] = c.next;
        cpu->flushPipeline();
    }
    else if (page && (next & 0xFFC) != 0xFFC) {
        cpu->regs[15] = next + 4;
        cpu->pipeline[0] = U8TO32(page, next & 0xFFC);
        cpu->pcData = page + ((next + 4) & 0xFFC);
        cpu->pipeline[1] = U8TO32(cpu->pcData, 0);
    }
    else {
        cpu->regs[15] = c.next;
        cpu->flushPipeline();
    }
    if (c.slow) stats.slowExits++;
    return c.slow;
}

int Jit::run(Interpreter *cpu, uint32_t addr) {
    if (!init()) return RUN_STEP;
    if (native() && cpu->arm7 && !Settings::jitArm7) return RUN_REST;   // M1e: the ARM7 is translated only with jit7=1
    // M2 D1: a known untranslatable address with the same page and word needs no probe of the block table
    NegEntry &ng = neg[(addr >> 2) & 0xFFF];
    uint8_t *page = native() ? rmapOf(cpu)[addr >> 12] : nullptr;
    if (page && ng.addr == addr && ng.page == page && ng.word == U8TO32(page, addr & 0xFFC)) {
        stats.interp++;
        stats.negHits++;
        return RUN_UNTRANSLATABLE;
    }
    Entry *e = lookup(cpu, addr);
    if (!e) {
        stats.interp++;
        if (page && !cpu->core->dsiMode) { ng.addr = addr; ng.page = page; ng.word = U8TO32(page, addr & 0xFFC); }
        return RUN_UNTRANSLATABLE;
    }

    if (!native()) {
        stats.runs++;
        int stopped = 0;
        for (uint32_t n = 0; n < e->count && !stopped; n++) stopped = Interpreter::jitStep(cpu, e->code[n]);
        if (stopped) stats.exits++;
        return RUN_DONE;
    }

    if (!e->count) { stats.interpShort++; return RUN_STEP; }
    // B(Q) stops after the instruction at which cycles reaches min(target, next task); with a budget of at least the
    // block's maximum cost it cannot stop before the block's last instruction
    uint32_t limit = std::min<uint32_t>(cpu->sliceTarget, cpu->core->events[0].cycles);
    if (limit <= cpu->cycles || ((limit - cpu->cycles) >> cpu->sliceShift) < e->maxCost) { stats.noBudget++; if (cpu->arm7) stats.noBudget7++; return RUN_REST; }
    stats.runs++;
    runs++;
    if (cpu->arm7) stats.runs7++;
    // A block that left before a load or store hands that instruction to the interpreter
    if (execute(cpu, e, (limit - cpu->cycles) >> cpu->sliceShift)) return RUN_UNTRANSLATABLE;
    // M2 L3: the chain left through an unlinked slot: link it to the block at its target
    JitCtx &c = ctx[cpu->arm7];
    if (c.lastSlot) {
        stats.slotExits++;
        uint32_t *slot = (uint32_t *)(uintptr_t)c.lastSlot;
        if (slot[0] == slot[2] && slot[1] == c.next) {
            uint32_t gen = generation;
            Entry *y = lookup(cpu, c.next, true);
            if (generation == gen && y && y->code && y->count && y->link) {
                int k = cpu->arm7;
                if (nLinks[k] >= MAX_LINKS) unlinkAll();
                links[k][nLinks[k]++] = { slot, slot[2] };
                slot[0] = (uint32_t)(uintptr_t)y->link;
                stats.linked++;
            }
        }
    }
    return RUN_DONE;
}

int Jit::selfTest(Interpreter *cpu, int count, uint32_t seed, FILE *log, bool wram7) {
    // Design 3.1: per case a random translatable ARM9 instruction and random registers and flags; the interpreter
    // (Interpreter::jitStep on the instruction placed in the pipeline) against a translated one-instruction block
    // from the same state. Compared: r0-r15, CPSR, cost, both pipeline words.
    if (!native() || !init()) { if (log) fprintf(log, "jit selftest: needs native code\n"); return -1; }
    uint32_t x = seed ? seed : 1;
    auto rnd = [&]() { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; };
    auto val = [&]() -> uint32_t {
        switch (rnd() % 8) {
            case 0: return 0; case 1: return 0xFFFFFFFF; case 2: return 0x80000000; case 3: return 0x7FFFFFFF;
            case 4: return rnd() % 300;   // shift amounts around 0, 31, 32, 33 and above 255 through the low byte
            default: return rnd();
        }
    };
    // main RAM: the address of the tested instruction (M1e: the ARM7 WRAM variant uses 0x03808000 with WRAMCNT 0, where the ARM9
    // maps shared WRAM, so a test that reads through the ARM9 maps sees other contents)
    const uint32_t A = wram7 ? 0x03808000 : 0x02100000;
    int fails = 0, done = 0, skipped = 0, kinds[16] = {};
    Memory &mem = cpu->core->memory;
    const uint32_t W = wram7 ? 0x0380C800 : 0x02180800, WN = 0x1000;  // data window for loads and stores (two pages, own range)
    uint8_t oldWram = mem.readWramCnt();
    if (wram7) mem.writeWramCnt(0);
    int inWindowSlow = 0;   // M1e W1: slow exits of in-window accesses (the ARM7 WRAM variant must have none)
    static uint8_t before[0x1000], afterI[0x1000];
    uint32_t saveRegs[16], saveCpsr = cpu->cpsr, saveCycles = cpu->cycles;
    for (int i = 0; i < 16; i++) saveRegs[i] = cpu->regs[i];
    uint32_t oldTarget = cpu->sliceTarget, oldGlobal = cpu->core->globalCycles; int oldShift = cpu->sliceShift;
    cpu->sliceShift = 0;
    cpu->sliceTarget = 0xFFFFFFFF;

    while (done < count) {
        // Instruction
        uint32_t cond = (rnd() & 1) ? AL : rnd() % 15, op;
        int r[5]; for (int i = 0; i < 5; i++) r[i] = rnd() % 15;
        switch (rnd() % 21) {
            case 16: // M2 C2: BX, BLX register (Rm = R14 included)
                op = (cond << 28) | 0x012FFF10 | ((rnd() & 1) << 5) | ((rnd() & 3) ? r[3] : 14);
                break;
            case 17: // M2 C3: MRS Rd, CPSR; MSR CPSR_f, Rm; MSR CPSR_f, #imm
                switch (rnd() % 3) {
                    case 0: op = (cond << 28) | 0x010F0000 | (r[0] << 12); break;
                    case 1: op = (cond << 28) | 0x0128F000 | r[3]; break;
                    default: op = (cond << 28) | 0x0328F000 | (rnd() & 0xFFF); break;
                }
                break;
            case 18: { // M2 C2: data processing without S to R15
                uint32_t opc = rnd() & 0xF; if (opc >= 8 && opc <= 11) opc ^= 4;
                uint32_t form = rnd() % 3, op2;
                if (form == 0) op2 = rnd() & 0xFFF;
                else if (form == 1) op2 = (rnd() & 0xF80) | ((rnd() & 3) << 5) | r[3];
                else op2 = (r[4] << 8) | ((rnd() & 3) << 5) | 0x10 | r[3];
                op = (cond << 28) | ((form == 0) << 25) | (opc << 21) | (r[1] << 16) | (15 << 12) | op2;
                break;
            }
            case 19: // M2 C2: LDR PC (immediate, pre/post, writeback), LDM with R15
                if (rnd() & 1) op = (cond << 28) | 0x04100000 | ((rnd() & 1) << 24) | ((rnd() & 1) << 23) | ((rnd() & 1) << 21) | (r[1] << 16) | (15 << 12) | (rnd() & 0x3FC);
                else op = (cond << 28) | 0x08100000 | ((rnd() & 3) << 23) | ((rnd() & 1) << 21) | (r[1] << 16) | 0x8000 | (rnd() & 0x7FFF);
                break;
            case 20: // M2 C1: literal loads (LDR, LDRB with an offset up to 0x3FF; LDRH, LDRSB, LDRSH with an 8-bit offset)
                if (rnd() & 1) op = (cond << 28) | 0x051F0000 | ((rnd() & 1) << 23) | ((rnd() & 1) << 22) | (r[0] << 12) | (rnd() & 0x3FF);
                else { uint32_t imm8 = rnd() & 0xFF; op = (cond << 28) | 0x015F0090 | ((rnd() & 1) << 23) | ((1 + rnd() % 3) << 5) | (r[0] << 12) | ((imm8 >> 4) << 8) | (imm8 & 0xF); }
                break;
            case 0: case 1: case 2: case 3: { // data processing
                uint32_t opc = rnd() & 0xF, s = (opc >= 8 && opc <= 11) ? 1 : (rnd() & 1), form = rnd() % 3, op2;
                if (form == 0) op2 = rnd() & 0xFFF;                                             // immediate (I set below)
                else if (form == 1) op2 = (rnd() & 0xF80) | ((rnd() & 3) << 5) | r[3];        // shift by immediate
                else op2 = (r[4] << 8) | ((rnd() & 3) << 5) | 0x10 | r[3];                     // shift by register
                op = (cond << 28) | ((form == 0) << 25) | (opc << 21) | (s << 20) | (r[1] << 16) | (r[0] << 12) | op2;
                break;
            }
            case 4: // MUL, MLA
                op = (cond << 28) | 0x90 | ((rnd() & 1) << 21) | ((rnd() & 1) << 20) | (r[0] << 16) | (r[1] << 12) | (r[2] << 8) | r[3];
                break;
            case 5: case 6: // long multiplies
                op = (cond << 28) | 0x00800090 | ((rnd() & 7) << 20) | (r[0] << 16) | (r[1] << 12) | (r[2] << 8) | r[3];
                break;
            case 7: // B, BL with a small offset
                op = (cond << 28) | 0x0A000000 | ((rnd() & 1) << 24) | ((rnd() % 0x4000 - 0x2000) & 0xFFFFFF);
                break;
            case 8: case 9: case 10: { // LDR, STR, LDRB, STRB: immediate up to 0x3FF or register with LSL #0-2
                bool reg = rnd() & 1;
                uint32_t off = reg ? (((rnd() % 3) << 7) | r[2]) : (rnd() & 0x3FF);
                op = (cond << 28) | 0x04000000 | (reg << 25) | ((rnd() & 0x1F) << 20) | (r[1] << 16) | (r[0] << 12) | off;
                break;
            }
            case 12: case 13: { // LDM, STM (no R15, no ^)
                op = (cond << 28) | 0x08000000 | ((rnd() & 3) << 23) | ((rnd() & 3) << 20) | (r[1] << 16) | ((rnd() & 0x7FFF) | 1u << (rnd() % 15));
                break;
            }
            case 14: { // LDRD, STRD offset form, CLZ
                if (rnd() & 1) { op = (cond << 28) | 0x016F0F10 | (r[0] << 12) | r[2]; break; }
                bool imm = rnd() & 1; uint32_t imm8 = rnd() & 0xFF;
                op = (cond << 28) | 0x01000000 | ((rnd() & 1) << 23) | (imm << 22) | (r[1] << 16) | ((2 * (rnd() % 7)) << 12) |
                     (2 + (rnd() & 1)) << 5 | 0x90 | (imm ? (((imm8 >> 4) << 8) | (imm8 & 0xF)) : r[2]);
                break;
            }
            case 15: { // SMULWy, SMLALxy, SMULxy
                uint32_t o = 1 + rnd() % 3, xy = (rnd() & 3) << 5;
                if (o == 1) xy |= 0x20;
                op = (cond << 28) | 0x01000080 | (o << 21) | (r[0] << 16) | ((o == 2 ? r[3] : 0) << 12) | (r[2] << 8) | xy | r[4];
                break;
            }
            default: { // LDRH, STRH, LDRSB, LDRSH
                bool load = rnd() & 1, imm = rnd() & 1;
                uint32_t sh = load ? 1 + rnd() % 3 : 1, imm8 = rnd() & 0xFF;
                op = (cond << 28) | 0x90 | (sh << 5) | ((rnd() & 1) << 24) | ((rnd() & 1) << 23) | (imm << 22) | ((rnd() & 1) << 21) |
                     (load << 20) | (r[1] << 16) | (r[0] << 12) | (imm ? (((imm8 >> 4) << 8) | (imm8 & 0xF)) : r[2]);
                break;
            }
        }
        int cost, kind = classify(op, cost, cpu->arm7);
        if (!kind) { skipped++; continue; }
        if (log && (done % 500) == 0) { fprintf(log, "jit selftest progress: case %d op %08x mutation %d\n", done, (unsigned)op, mutation); fflush(log); }

        // State
        uint32_t regs[15];
        for (int i = 0; i < 15; i++) regs[i] = val();
        uint32_t flags = rnd() & 0xF0000000;
        bool ls = kind == K_LS || kind == K_LSH || kind == K_LDM || kind == K_LDRD, protect = false, inWindow = false;
        if (kind == K_BX) {   // targets: ARM and THUMB code in main RAM, ARM with bit 1 set
            uint32_t t = A + 0x4000 + 4 * (rnd() % 64);
            regs[op & 0xF] = t | ((rnd() % 3) == 0 ? 1 : (rnd() % 3) == 0 ? 2 : 0);
        }
        if (ls && ((op >> 16) & 0xF) == 15) {   // M2 C1: literal: the address is A + 8 +/- offset (up to 0x3FF), in main RAM
            // random words around A, read by both runs (loads without writeback: nothing to restore)
            for (uint32_t k = A - 0x400; k < A + 0x408; k += 4) mem.write<uint32_t>(cpu->arm7, k, rnd());
            inWindow = true;
            for (uint32_t k = 0; k < WN; k++) before[k] = mem.read<uint8_t>(cpu->arm7, W + k);   // the window comparison below needs a current copy
        }
        else if (ls) {
            int rn = (op >> 16) & 0xF, rm = op & 0xF;
            bool regOff = (kind == K_LS) ? (op & BIT(25)) : (kind == K_LDM) ? false : !(op & BIT(22));
            if (regOff && rm == rn) { skipped++; continue; }
            // Mostly the data window; one in eight an unmapped address (the slow exit), one in eight next to the page end
            // (multiple transfers that cross a page); stores sometimes into a protected page
            uint32_t pick = rnd() % 8;
            inWindow = pick >= 2;   // not the unmapped address, not the range next to the page end
            regs[rn] = pick == 0 ? 0x08000000 + (rnd() & 0xFF) : pick == 1 ? W + 0x800 - 4 * (rnd() % 12) : W + 0x400 + (rnd() % 0x200) - 0x100;
            if (regOff) regs[rm] = (rnd() % 129) - 64;
            bool store = (kind == K_LDRD) ? ((op >> 5) & 3) == 3 : !(op & BIT(20));
            protect = store && !(rnd() % 4);
            for (uint32_t k = 0; k < WN; k += 4) mem.write<uint32_t>(cpu->arm7, W + k, rnd());
            for (uint32_t k = 0; k < WN; k++) before[k] = mem.read<uint8_t>(cpu->arm7, W + k);
        }
        uint8_t *wpage = rmapOf(cpu)[(W + 0x400) >> 12];

        // Interpreter
        for (int i = 0; i < 15; i++) cpu->regs[i] = regs[i];
        cpu->cpsr = (saveCpsr & 0x0FFFFFFF) | flags;
        cpu->regs[15] = A;
        cpu->flushPipeline();                 // R15 = A + 4, pipeline and fetch pointer valid
        cpu->pipeline[0] = op;
        cpu->cycles = 0;
        if (protect) mem.jitProtect(mem.jitPageIndex(wpage), wpage);
        Interpreter::jitStep(cpu, 0);
        if (ls) for (uint32_t k = 0; k < WN; k++) { afterI[k] = mem.read<uint8_t>(cpu->arm7, W + k); mem.write<uint8_t>(cpu->arm7, W + k, before[k]); }
        uint32_t iRegs[16], iCpsr = cpu->cpsr, iCost = cpu->cycles, iPipe[2] = { cpu->pipeline[0], cpu->pipeline[1] };
        for (int i = 0; i < 16; i++) iRegs[i] = cpu->regs[i];

        // Translated block
        for (int i = 0; i < 15; i++) cpu->regs[i] = regs[i];
        cpu->cpsr = (saveCpsr & 0x0FFFFFFF) | flags;
        cpu->regs[15] = A;
        cpu->flushPipeline();
        cpu->cycles = 0;
        Entry ent;
        translate(&op, 1, A, &ent, cpu->arm7);
        if (protect) mem.jitProtect(mem.jitPageIndex(wpage), wpage);
        if (execute(cpu, &ent, 0)) {
            if (inWindow && !protect) inWindowSlow++;
            cpu->pipeline[0] = op; Interpreter::jitStep(cpu, 0);
        }   // the slow-exit path (the tested word is not in memory)
        uint32_t jRegs[16], jCpsr = cpu->cpsr, jCost = cpu->cycles, jPipe[2] = { cpu->pipeline[0], cpu->pipeline[1] };
        for (int i = 0; i < 16; i++) jRegs[i] = cpu->regs[i];

        bool ok = iCpsr == jCpsr && iCost == jCost && iPipe[0] == jPipe[0] && iPipe[1] == jPipe[1];
        for (int i = 0; i < 16; i++) ok &= iRegs[i] == jRegs[i];
        int memDiff = -1;
        if (ls) for (uint32_t k = 0; k < WN; k++) if (afterI[k] != mem.read<uint8_t>(cpu->arm7, W + k)) { memDiff = k; ok = false; break; }
        if (!ok) {
            if (fails < 12 && log) {
                fprintf(log, "jit selftest mismatch: op %08x flags %08x | interp cpsr %08x cost %u | jit cpsr %08x cost %u\n", op, flags, iCpsr, iCost, jCpsr, jCost);
                for (int i = 0; i < 16; i++)
                    if (iRegs[i] != jRegs[i]) fprintf(log, "  r%d: in %08x interp %08x jit %08x\n", i, i < 15 ? regs[i] : A, iRegs[i], jRegs[i]);
                if (memDiff >= 0) fprintf(log, "  memory differs at %08x\n", (unsigned)(W + memDiff));
            }
            fails++;
        }
        kinds[kind]++;
        done++;
    }

    for (int i = 0; i < 16; i++) cpu->regs[i] = saveRegs[i];
    cpu->cpsr = saveCpsr;
    cpu->cycles = saveCycles;
    cpu->sliceTarget = oldTarget; cpu->sliceShift = oldShift;
    cpu->core->globalCycles = oldGlobal;
    cpu->regs[15] = saveRegs[15] - 4;
    cpu->flushPipeline();
    if (wram7) mem.writeWramCnt(oldWram);
    if (wram7 && inWindowSlow) fails += inWindowSlow;   // M1e W1: the variant must run translated
    if (log) fprintf(log, "jit selftest: ARM%d%s %d cases (dp %d mul %d mull %d branch %d ls %d lsh %d ldm %d ldrd %d dsp %d bx %d dppc %d psr %d), %d skipped, in-window slow exits %d, %d mismatches, mutation %d\n",
                     cpu->arm7 ? 7 : 9, wram7 ? " WRAM" : "", done, kinds[K_DP], kinds[K_MUL], kinds[K_MULL], kinds[K_B], kinds[K_LS], kinds[K_LSH], kinds[K_LDM], kinds[K_LDRD], kinds[K_DSP],
                     kinds[K_BX], kinds[K_DPPC], kinds[K_PSR], skipped, inWindowSlow, fails, mutation);
    if (log) fflush(log);
    return fails;
}

int Jit::selfTestLoops(Interpreter *cpu, int count, uint32_t seed, FILE *log, bool wram7) {
    if (!native() || !init()) { if (log) fprintf(log, "jit loop test: needs native code\n"); return -1; }
    uint32_t x = seed ? seed : 1;
    auto rnd = [&]() { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; };
    const uint32_t A = wram7 ? 0x03808000 : 0x02100000;   // M1e: the ARM7 WRAM variant (WRAMCNT 0 meanwhile)
    int fails = 0, done = 0, oldJit = Settings::jit;
    uint32_t runs0 = cpu->jit.runs;
    uint8_t oldWramL = cpu->core->memory.readWramCnt();
    if (wram7) cpu->core->memory.writeWramCnt(0);
    uint32_t saveRegs[16], saveCpsr = cpu->cpsr, saveCycles = cpu->cycles, oldGlobal = cpu->core->globalCycles;
    for (int i = 0; i < 16; i++) saveRegs[i] = cpu->regs[i];
    const uint32_t g = cpu->core->globalCycles;

    while (done < count) {
        // body: one random unconditional data-processing instruction on r1-r3, then subs r0, r0, #1; bne A; b . (exit)
        uint32_t opc = rnd() & 0xF, s = (opc >= 8 && opc <= 11) ? 1 : (rnd() & 1);
        uint32_t body = 0xE0000000 | (opc << 21) | (s << 20) | ((1 + rnd() % 3) << 16) | ((1 + rnd() % 3) << 12) |
                        ((rnd() & 0xF80) | ((rnd() & 3) << 5) | (1 + rnd() % 3));
        int c; if (!classify(body, c, cpu->arm7)) continue;
        const uint32_t code[4] = { body, 0xE2500001, 0x1AFFFFFC, 0xEAFFFFFE };
        // M2 V1: every other case a two-block loop with disjoint registers, linked through the slots: X = A: body on r1-r3,
        // b Y (Y below X: X is a loop tail and translated); Y = A - 0x100: body on r4-r6, subs r0, r0, #1, bne X, b . (Y is a
        // short block, translated as a link target)
        bool two = (done % 3) == 1;
        if (log && (done % 500) == 0) { fprintf(log, "jit loop test progress: case %d mutation %d\n", done, mutation); fflush(log); }
        // M2 V2 (b): every third case a remap: X = A: 15 bodies on r1-r3 and b W (a translated block, cost 18); W = 0x03F00000 in
        // shared WRAM holds add r5, r5, #1 in the half the ARM9 sees with WRAMCNT 1 and add r5, r5, #2 in the other half, then
        // subs r0, r0, #1, bne X, b . (a short block, linked from X). The slice runs with WRAMCNT 1, then WRAMCNT 2 (updateMap9 must
        // unlink X's slot) and runs again
        bool remap = (done % 3) == 2 && !wram7;
        // ARM9: a shared WRAM mirror away from the DTCM; M1e: the ARM7 sees the WRAMCNT halves at 0x03000000 (no DTCM)
        const uint32_t W = cpu->arm7 ? 0x03000000 : 0x03F00000;   // a shared WRAM mirror away from the DTCM (a ROM may place the DTCM at 0x03000000)
        uint32_t body2 = 0xE0000000 | (opc << 21) | (s << 20) | ((4 + rnd() % 3) << 16) | ((4 + rnd() % 3) << 12) |
                         ((rnd() & 0xF80) | ((rnd() & 3) << 5) | (4 + rnd() % 3));
        if (two && !classify(body2, c, cpu->arm7)) continue;
        const uint32_t Y = A - 0x100;
        Memory &mm = cpu->core->memory;
        uint8_t oldWram = mm.readWramCnt();
        if (remap) {
            for (int i = 0; i < 15; i++) mm.write<uint32_t>(cpu->arm7, A + 4 * i, body);
            mm.write<uint32_t>(cpu->arm7, A + 60, 0xEA000000 | (((W - (A + 60) - 8) >> 2) & 0xFFFFFF));                   // b W
            for (int v = 1; v <= 2; v++) {
                mm.writeWramCnt(v);
                mm.write<uint32_t>(cpu->arm7, W, 0xE2855000 | v);                                                          // add r5, r5, #v
                mm.write<uint32_t>(cpu->arm7, W + 4, 0xE2500001);                                                          // subs r0, r0, #1
                mm.write<uint32_t>(cpu->arm7, W + 8, 0x1A000000 | (((A - (W + 8) - 8) >> 2) & 0xFFFFFF));                 // bne X
                mm.write<uint32_t>(cpu->arm7, W + 12, 0xEAFFFFFE);                                                         // b .
            }
        }
        else if (two) {
            cpu->core->memory.write<uint32_t>(cpu->arm7, A, body);
            cpu->core->memory.write<uint32_t>(cpu->arm7, A + 4, 0xEA000000 | (((Y - (A + 4) - 8) >> 2) & 0xFFFFFF));   // b Y
            cpu->core->memory.write<uint32_t>(cpu->arm7, Y, body2);
            cpu->core->memory.write<uint32_t>(cpu->arm7, Y + 4, 0xE2500001);                                            // subs r0, r0, #1
            cpu->core->memory.write<uint32_t>(cpu->arm7, Y + 8, 0x1A000000 | (((A - (Y + 8) - 8) >> 2) & 0xFFFFFF));    // bne X
            cpu->core->memory.write<uint32_t>(cpu->arm7, Y + 12, 0xEAFFFFFE);                                           // b .
        }
        else for (int i = 0; i < 4; i++) cpu->core->memory.write<uint32_t>(cpu->arm7, A + 4 * i, code[i]);
        flushAll();   // the code at A changed (invalidation by writes is M1c)
        // the test rewrites its own code pages every case: keep them translatable (8 stale blocks would make them interpret-only)
        memset(cpu->jit.invalCount, 0, sizeof(cpu->jit.invalCount));
        memset(cpu->jit.interpOnly, 0, sizeof(cpu->jit.interpOnly));

        uint32_t regs[15]; for (int i = 0; i < 15; i++) regs[i] = rnd();
        regs[0] = 1 + rnd() % 40;   // at least one iteration (with r0 = 0 a chain without the budget check, mutation 5, would run 2^32 times)
        uint32_t flags = rnd() & 0xF0000000, budget = 1 + rnd() % 600;
        // the remap case spans both parts (each iteration costs 23 units): at least 100 iterations, a first part long enough to link
        if (remap) { regs[0] = 100 + rnd() % 40; budget = 30 + rnd() % 200; }
        uint32_t out[2][19];
        for (int mode = 0; mode < 2; mode++) {
            for (int i = 0; i < 15; i++) cpu->regs[i] = regs[i];
            cpu->cpsr = (saveCpsr & 0x0FFFFFFF) | flags;
            cpu->regs[15] = A;
            cpu->flushPipeline();
            cpu->cycles = g;
            cpu->core->globalCycles = g;
            Settings::jit = mode ? 2 : 1;
            if (remap) mm.writeWramCnt(1);
            cpu->runSlice(g, g + budget, cpu->arm7 ? 1 : 0);
            if (remap) {   // the second part with the other code at W
                mm.writeWramCnt(2);
                // refetch the two prefetched words in both modes: a remap of the next two instruction words is the pipeline case that
                // M1 2.2 excludes (the interpreter would run the old words, a block the new ones)
                cpu->regs[15] -= 4;
                cpu->flushPipeline();
                uint32_t g2 = cpu->cycles;
                cpu->core->globalCycles = g2;
                cpu->runSlice(g2, g2 + budget, cpu->arm7 ? 1 : 0);
                mm.writeWramCnt(oldWram);
            }
            for (int i = 0; i < 16; i++) out[mode][i] = cpu->regs[i];
            out[mode][16] = cpu->cpsr; out[mode][17] = cpu->cycles; out[mode][18] = cpu->pipeline[0];
        }
        if (memcmp(out[0], out[1], sizeof(out[0]))) {
            if (fails < 8 && log) {
                fprintf(log, "jit loop test mismatch: body %08x r0 %u budget %u flags %08x\n", (unsigned)body, (unsigned)regs[0], (unsigned)budget, (unsigned)flags);
                for (int i = 0; i < 19; i++)
                    if (out[0][i] != out[1][i]) fprintf(log, "  word %d: interp %08x jit %08x\n", i, (unsigned)out[0][i], (unsigned)out[1][i]);
            }
            fails++;
        }
        done++;
    }

    Settings::jit = oldJit;
    flushAll();
    for (int i = 0; i < 16; i++) cpu->regs[i] = saveRegs[i];
    cpu->cpsr = saveCpsr;
    cpu->cycles = saveCycles;
    cpu->core->globalCycles = oldGlobal;
    cpu->regs[15] = saveRegs[15] - 4;
    cpu->flushPipeline();
    if (wram7) cpu->core->memory.writeWramCnt(oldWramL);
    uint32_t entries = cpu->jit.runs - runs0;
    if (wram7 && mutation == 0 && !entries) fails++;   // M1e W1: the ARM7 WRAM variant must enter blocks
    if (log) { fprintf(log, "jit loop test: ARM%d%s %d cases, %d mismatches, block entries %u\n", cpu->arm7 ? 7 : 9, wram7 ? " WRAM" : "", done, fails, (unsigned)entries); fflush(log); }
    return fails;
}

void Jit::selfBench(Interpreter *cpu, FILE *log, uint64_t (*now)(), double ticksPerUs) {
    if (!native() || !init() || !log) return;
    const uint32_t A = 0x02100000;
    const uint32_t code[8] = { 0xE0844084, 0xE0844005, 0xE02551A4, 0xE0442005, 0xE2533001, 0xE0866002, 0x1AFFFFF8, 0xEAFFFFFE };
    // add r4, r4, r4, lsl #1; add r4, r4, r5; eor r5, r5, r4, lsr #3; sub r2, r4, r5; subs r3, r3, #1; add r6, r6, r2; bne A; b .
    for (int i = 0; i < 8; i++) cpu->core->memory.write<uint32_t>(false, A + 4 * i, code[i]);
    flushAll();
    uint32_t saveRegs[16], saveCpsr = cpu->cpsr, saveCycles = cpu->cycles;
    for (int i = 0; i < 16; i++) saveRegs[i] = cpu->regs[i];
    Entry ent, *e = &ent;
    uint32_t words[7]; for (int i = 0; i < 7; i++) words[i] = code[i];
    translate(words, 7, A, e);

    // Raw: one call, budget 9 M units (a 1 M-iteration loop)
    cpu->regs[3] = 1000000;
    uint64_t t = now();
    execute(cpu, e, 9000000);
    double rawUs = (now() - t) / ticksPerUs;
    uint32_t rawUnits = ctx[0].cost;

    // Entry and exit: 100000 calls of one iteration each
    cpu->regs[3] = 0x7FFFFFFF;
    t = now();
    for (int i = 0; i < 100000; i++) execute(cpu, e, 9);
    double callUs = (now() - t) / ticksPerUs / 100000;
    fprintf(log, "jit bench: raw %.1f M units/s (%u units in %.0f us); one block call with one iteration %.3f us\n",
            rawUnits / rawUs, (unsigned)rawUnits, rawUs, callUs);

    flushAll();
    for (int i = 0; i < 16; i++) cpu->regs[i] = saveRegs[i];
    cpu->cpsr = saveCpsr;
    cpu->cycles = saveCycles;
    cpu->regs[15] = saveRegs[15] - 4;
    cpu->flushPipeline();
}
