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


// M1a scaffolding of the ARM recompiler (docs/JIT_M1_DESIGN.md): code buffer, block cache and dispatcher.
// A block covers up to 64 ARM-state instructions from one address inside one 4 KB page. In M1a every instruction of a block
// is a call of Interpreter::jitStep (the body of the slice loop), so J(Q) equals B(Q) by construction; M1b..M1d replace
// the calls by translated code. On a 3DS the block is generated ARM code in an RWX buffer; elsewhere (PC tests) the same
// block is walked by a C loop, which exercises the cache and the dispatcher but no generated code.

#pragma once

#include <cstdint>

class Interpreter;

struct JitStats {
    uint32_t compiled = 0;   // blocks generated
    uint32_t runs = 0;       // block entries
    uint32_t steps = 0;      // instructions executed inside blocks
    uint32_t exits = 0;      // block runs ended by the stop condition of the slice loop or by a PC that left the straight line
    uint32_t replaced = 0;   // compiles that evicted a valid block of another address (table conflicts)
    uint32_t flushes = 0;    // whole-cache flushes (code buffer full)
    uint32_t failed = 0;     // 1 if the RWX buffer could not be set up (the JIT then stays off)
};

class Jit {
public:
    static JitStats stats;
    static bool init();                       // sets up the code buffer once; false when no executable memory is available
    static void flushAll();                   // drops every block of both CPUs
    static bool native();                     // true when blocks are generated host code

    // Runs the block at the current ARM-state address of `cpu`, compiling it first if needed.
    // Executes at least one instruction. Returns false (nothing executed) when the JIT is unavailable.
    bool run(Interpreter *cpu, uint32_t addr);

private:
    struct Entry { uint32_t addr = 0xFFFFFFFF; uint32_t gen = 0; uint32_t *code = nullptr; uint32_t count = 0; };
    static const int TABLE_BITS = 15;
    uint8_t lru[1 << (TABLE_BITS - 1)] = {};   // per set: 1 = way 0 was used last
    Entry table[1 << TABLE_BITS];
    Entry *compile(Interpreter *cpu, uint32_t addr, Entry *slot);
    static bool endsBlock(uint32_t op);
};
