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

namespace {
    const uint32_t BUFFER_BYTES = 8 << 20;    // CHOICE (design 2.8): 8 MB on the console
    uint32_t *buffer = nullptr;               // code buffer (RWX on the 3DS, plain memory elsewhere)
    uint32_t used = 0;                        // words allocated since the last wrap
    uint32_t generation = 1;                  // bumped by flushAll(); table entries of older generations are stale
    bool ready = false, tried = false;

#ifdef __3DS__
    // Luma3DS svc 0x94 (invalidate the entire instruction cache). G1 (design 4): data-cache flush per block plus this call
    // once per buffer wrap is the only tested correct scheme; svc 0x93 faults on user addresses.
    void invalidateIcache() {
        __asm__ volatile("svc 0x94" ::: "r0", "r1", "r2", "r3", "r12", "memory", "cc");
    }
#endif

    // ARM encodings used by the M1a block (A32, ARMv6K)
    const uint32_t PUSH_R4_R6_LR = 0xE92D4070;   // push {r4, r5, r6, lr}  (16 bytes, keeps the stack 8-byte aligned)
    const uint32_t MOV_R4_R0     = 0xE1A04000;   // mov r4, r0   (Interpreter*)
    const uint32_t MOV_R5_R1     = 0xE1A05001;   // mov r5, r1   (Interpreter::jitStep)
    const uint32_t MOV_R0_R4     = 0xE1A00004;   // mov r0, r4
    const uint32_t LDR_R1_PC     = 0xE59F1000;   // ldr r1, [pc, #imm12]
    const uint32_t BLX_R5        = 0xE12FFF35;   // blx r5
    const uint32_t CMP_R0_0      = 0xE3500000;   // cmp r0, #0
    const uint32_t BNE           = 0x1A000000;   // bne <imm24>
    const uint32_t POP_R4_R6_PC  = 0xE8BD8070;   // pop {r4, r5, r6, pc}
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

bool Jit::native() {
#ifdef __3DS__
    return true;
#else
    return false;
#endif
}

void Jit::flushAll() {
    // Blocks are never rewritten in place; after a flush the allocator restarts at the start of the buffer, which reuses
    // addresses, so the instruction cache is invalidated once here (G1 method 4)
    generation++;
    used = 0;
    stats.flushes++;
#ifdef __3DS__
    invalidateIcache();
#endif
}

bool Jit::endsBlock(uint32_t op) {
    // Conservative end test (design 2.2): the block ends after anything that is not a plain data-processing, multiply or
    // single load/store instruction that leaves R15 alone; condition 0xF also ends it
    if ((op >> 28) == 0xF) return true;
    uint32_t rd = (op >> 12) & 0xF;
    switch ((op >> 25) & 7) {
        case 0: // data processing (register), multiplies, misc
            if ((op & 0x0FFFFFF0) == 0x012FFF10 || (op & 0x0FFFFFF0) == 0x012FFF30) return true;   // BX, BLX register
            if ((op & 0x0F900000) == 0x01000000) return true;                                        // MRS, MSR, misc without S
            if ((op & 0x0E000090) == 0x00000090) return ((op >> 16) & 0xF) == 15 || rd == 15;      // multiplies, halfword transfers, SWP
            return rd == 15 && ((op >> 23) & 3) != 2;                                              // TST/TEQ/CMP/CMN do not write Rd
        case 1: // data processing (immediate)
            if ((op & 0x0F900000) == 0x03000000) return true;                                        // MSR immediate and hints
            return rd == 15 && ((op >> 23) & 3) != 2;
        case 2: case 3: // single load/store
            return rd == 15 || ((op & 0x02000010) == 0x02000010);                                    // R15 destination, undefined space
        default: // LDM/STM, branches, coprocessor, SWI
            return true;
    }
}

Jit::Entry *Jit::compile(Interpreter *cpu, uint32_t addr, Entry *slot) {
    // Instructions up to 64, the end of the 4 KB page or the first instruction that may change the control flow (inclusive).
    // The words are read through the instruction read map; an unmapped page gives a block of one instruction.
    uint32_t limit = std::min<uint32_t>(64, (0x1000 - (addr & 0xFFF)) >> 2);
    uint8_t *page = (cpu->arm7 ? cpu->core->memory.readMap7 : cpu->core->memory.readMap9A)[addr >> 12];
    uint32_t count = 0;
    while (count < limit) {
        count++;
        if (!page || endsBlock(U8TO32(page, (addr + 4 * (count - 1)) & 0xFFC))) break;
    }
    uint32_t words = 3 + count * 5 + 1 + count;  // prologue, per instruction 5, epilogue, literal pool
    if (used + words > BUFFER_BYTES / 4) flushAll();
    uint32_t *code = buffer + used;
    used += words;

    if (native()) {
        uint32_t *p = code, *lits = code + 3 + count * 5 + 1, *exitInstr = lits - 1;
        *p++ = PUSH_R4_R6_LR;
        *p++ = MOV_R4_R0;
        *p++ = MOV_R5_R1;
        for (uint32_t i = 0; i < count; i++) {
            // jitStep(cpu, expected R15 after instruction i): the next straight-line instruction plus 8
            lits[i] = addr + 4 * i + 12;
            *p++ = MOV_R0_R4;
            uint32_t ldrAt = (uint32_t)(p - code);
            *p++ = LDR_R1_PC | ((uint32_t)((lits + i) - (code + ldrAt) - 2) * 4);
            *p++ = BLX_R5;
            *p++ = CMP_R0_0;
            *p = BNE | ((uint32_t)(exitInstr - p - 2) & 0xFFFFFF);
            p++;
        }
        *p++ = POP_R4_R6_PC;
#ifdef __3DS__
        svcFlushProcessDataCache(CUR_PROCESS_HANDLE, (u32)code, words * 4);
        // Console crash (2026-11-30, undefined instruction at the second word of the second block): blocks share 32-byte
        // cache lines and the CPU fetches ahead past the end of a block, so a line can be cached before the next block is
        // written into it. G1 kept its slots 1 KB apart and did not see this. The whole instruction cache is therefore
        // invalidated after every new block (about 12 us; compiles are rare after start-up).
        invalidateIcache();
#endif
    }
    else {
        // Portable form: the literal pool only (expected R15 per instruction)
        for (uint32_t i = 0; i < count; i++) code[i] = addr + 4 * i + 12;
    }

    // Entry may have been invalidated by a flush above; it is filled now with the current generation
    slot->addr = addr;
    slot->gen = generation;
    slot->code = code;
    slot->count = count;
    stats.compiled++;
    return slot;
}

bool Jit::run(Interpreter *cpu, uint32_t addr) {
    if (!init()) return false;
    // Two-way set chosen by Fibonacci hashing of the word address (neighbouring words and aliased regions spread over all sets)
    uint32_t set = (((addr >> 2) * 2654435761u) >> (32 - (TABLE_BITS - 1))) << 1;
    Entry *e = &table[set];
    if (e->addr != addr || e->gen != generation) {
        if (table[set + 1].addr == addr && table[set + 1].gen == generation) e = &table[set + 1];
        else if (e->gen == generation && table[set + 1].gen != generation) e = &table[set + 1];
        else if (e->gen == generation && table[set + 1].gen == generation && (lru[set >> 1] & 1)) e = &table[set + 1];
    }
    lru[set >> 1] = (e == &table[set]) ? 1 : 0;
    if (e->addr != addr || e->gen != generation) {
        if (e->gen == generation) stats.replaced++;
        e = compile(cpu, addr, e);
    }
    stats.runs++;
    int stopped = 0;
    if (native()) {
        typedef int (*BlockFn)(Interpreter *, int (*)(Interpreter *, uint32_t));
        stopped = ((BlockFn)(void *)e->code)(cpu, &Interpreter::jitStep);
    }
    else {
        const uint32_t *lits = e->code;
        for (uint32_t n = 0; n < e->count && !stopped; n++) stopped = Interpreter::jitStep(cpu, lits[n]);
    }
    if (stopped) stats.exits++;
    return true;
}
