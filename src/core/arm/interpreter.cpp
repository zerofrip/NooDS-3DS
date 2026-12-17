/*
    Copyright 2019-2026 Hydr8gon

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

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include "../core.h"
#include "../profile.h"

// The cached next event time of the jit=0 inner loops (design 12j), checked against the queue in NOODS_EVENT_CHECK builds
#ifdef NOODS_EVENT_CHECK
#define NEXT_EVENT(core) ((core).checkedNextEvent())
#else
#define NEXT_EVENT(core) ((core).nextEvent)
#endif

Interpreter::Interpreter(Core *core, bool arm7): core(core), arm7(arm7) {
#ifdef NOODS_FN_DISPATCH
    initFns(this);
#endif
    // The registers start in user mode (regs and the banks are zero)
}

void Interpreter::saveState(FILE *file) {
    syncBanks();   // the state format keeps the banks
    // Write state data to the file
    fwrite(pipeline, 4, sizeof(pipeline) / 4, file);
    fwrite(registersUsr, 4, sizeof(registersUsr) / 4, file);
    fwrite(registersFiq, 4, sizeof(registersFiq) / 4, file);
    fwrite(registersSvc, 4, sizeof(registersSvc) / 4, file);
    fwrite(registersAbt, 4, sizeof(registersAbt) / 4, file);
    fwrite(registersIrq, 4, sizeof(registersIrq) / 4, file);
    fwrite(registersUnd, 4, sizeof(registersUnd) / 4, file);
    fwrite(&cpsr, sizeof(cpsr), 1, file);
    fwrite(&spsrFiq, sizeof(spsrFiq), 1, file);
    fwrite(&spsrSvc, sizeof(spsrSvc), 1, file);
    fwrite(&spsrAbt, sizeof(spsrAbt), 1, file);
    fwrite(&spsrIrq, sizeof(spsrIrq), 1, file);
    fwrite(&spsrUnd, sizeof(spsrUnd), 1, file);
    fwrite(&cycles, sizeof(cycles), 1, file);
    fwrite(&halted, sizeof(halted), 1, file);
    fwrite(&dsiCycle, sizeof(dsiCycle), 1, file);
    fwrite(&ime, sizeof(ime), 1, file);
    fwrite(&ie, sizeof(ie), 1, file);
    fwrite(&irf, sizeof(irf), 1, file);
    fwrite(&postFlg, sizeof(postFlg), 1, file);
}

void Interpreter::loadState(FILE *file) {
    // Read state data from the file
    fread(pipeline, 4, sizeof(pipeline) / 4, file);
    fread(registersUsr, 4, sizeof(registersUsr) / 4, file);
    fread(registersFiq, 4, sizeof(registersFiq) / 4, file);
    fread(registersSvc, 4, sizeof(registersSvc) / 4, file);
    fread(registersAbt, 4, sizeof(registersAbt) / 4, file);
    fread(registersIrq, 4, sizeof(registersIrq) / 4, file);
    fread(registersUnd, 4, sizeof(registersUnd) / 4, file);
    fread(&cpsr, sizeof(cpsr), 1, file);
    fread(&spsrFiq, sizeof(spsrFiq), 1, file);
    fread(&spsrSvc, sizeof(spsrSvc), 1, file);
    fread(&spsrAbt, sizeof(spsrAbt), 1, file);
    fread(&spsrIrq, sizeof(spsrIrq), 1, file);
    fread(&spsrUnd, sizeof(spsrUnd), 1, file);
    fread(&cycles, sizeof(cycles), 1, file);
    fread(&halted, sizeof(halted), 1, file);
    fread(&dsiCycle, sizeof(dsiCycle), 1, file);
    fread(&ime, sizeof(ime), 1, file);
    fread(&ie, sizeof(ie), 1, file);
    fread(&irf, sizeof(irf), 1, file);
    fread(&postFlg, sizeof(postFlg), 1, file);

    // Update mapped registers (as swapRegisters: an unknown mode keeps the previous mapping)
    switch (cpsr & 0x1F) {
        case 0x10: case 0x1F: spsr = nullptr; bankMode = cpsr & 0x1F; break;
        case 0x11: spsr = &spsrFiq; bankMode = 0x11; break;
        case 0x12: spsr = &spsrIrq; bankMode = 0x12; break;
        case 0x13: spsr = &spsrSvc; bankMode = 0x13; break;
        case 0x17: spsr = &spsrAbt; bankMode = 0x17; break;
        case 0x1B: spsr = &spsrUnd; bankMode = 0x1B; break;
        default: LOG_CRIT("Unknown ARM%d CPU mode: 0x%X\n", arm7 ? 7 : 9, cpsr & 0x1F); break;
    }
    loadBanks();
    pcData = nullptr;
}

void Interpreter::init() {
    // Prepare to boot the BIOS
    setCpsr(0x000000D3); // Supervisor, interrupts off
    regs[15] = arm7 ? 0x00000000 : 0xFFFF0000;
    flushPipeline();

    // Reset the I/O registers
    ime = 0;
    ie = irf = 0;
    postFlg = 0;
}

void Interpreter::directBoot() {
    // Prepare to directly boot a ROM
    setCpsr(0x000000DF); // System, interrupts off
    regs[15] = core->gbaMode ? 0x8000000 : entryAddr;
    regs[14] = regs[15];
    regs[12] = regs[15];
    regs[13] = arm7 ? (core->gbaMode ? 0x3007F00 : 0x380FD80) : 0x3002F7C;
    registersIrq[0] = arm7 ? (core->gbaMode ? 0x3007FA0 : 0x380FF80) : 0x3003F80;
    registersSvc[0] = arm7 ? (core->gbaMode ? 0x3007FE0 : 0x380FFC0) : 0x3003FC0;
    flushPipeline();
}

void Interpreter::resetCycles() {
    // Adjust CPU cycles for a global cycle reset
    cycles -= std::min(core->globalCycles, cycles);
}

void Interpreter::runCoreNone(Core &core) {
    // Run the core with no active CPUs
    while (core.running.exchange(true)) {
        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

template void Interpreter::runCoreSingle<false, 0>(Core &core);
template void Interpreter::runCoreSingle<true, 0>(Core &core);
template void Interpreter::runCoreSingle<true, 1>(Core &core);
template <bool _arm7, int shift> void Interpreter::runCoreSingle(Core &core) {
    // Run the core with one active CPU
    Interpreter &arm = core.interpreter[_arm7];
    while (core.running.exchange(true)) {
        // Run a CPU until the next scheduled task
        // Design 37: the CPU's position in a local (no instruction reads or writes it: halt() sets it, but this loop overwrites
        // that as the original did) and the global time in a local stored once per instruction (handlers read it, none writes it)
        uint32_t cyc = arm.cycles, global = std::max(core.globalCycles, cyc);
        core.globalCycles = global;
        core.nextEvent = core.events[0].cycles;
        while (NEXT_EVENT(core) > cyc) {
            cyc = (global += arm.runOpcode() << shift);
            core.globalCycles = global;
        }
        arm.cycles = cyc;

        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

template void Interpreter::runCoreSingleSliced<false, 0>(Core &core);
template void Interpreter::runCoreSingleSliced<true, 1>(Core &core);
template <bool _arm7, int shift> void Interpreter::runCoreSingleSliced(Core &core) {
    // runCoreSingle with the slice loop (Settings::jit >= 1): the CPU runs slices of at most Q units, each ending early at
    // the next task, exactly like the instruction loop of runCoreSingle when Q = 1 (T-A); the JIT runs inside runSlice
    Interpreter &arm = core.interpreter[_arm7];
    const uint32_t quantum = std::max(1, Settings::jitQuantum);
    while (core.running.exchange(true)) {
        core.globalCycles = std::max(core.globalCycles, arm.cycles);
        while (core.events[0].cycles > arm.cycles) {
            const uint32_t base = core.globalCycles;
            arm.runSlice(base, std::max<uint32_t>(base + 1, std::min<uint32_t>(core.events[0].cycles, base + quantum)), shift);
            core.globalCycles = arm.cycles;
        }

        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

void Interpreter::runCoreNds(Core &core) {
    // Run the core with both CPUs active in NDS mode
    Interpreter &arm9 = core.interpreter[0];
    Interpreter &arm7 = core.interpreter[1];
    while (core.running.exchange(true)) {
        // Run the ARM9 and half-speed ARM7 until the next scheduled task
        core.nextEvent = core.events[0].cycles;
        // Design 37: the global time in a local, stored when it changes (handlers read it, none writes it). The CPU positions
        // stay in memory: an instruction of one CPU can wake the other (unhalt() sets its position to 0)
        uint32_t global = core.globalCycles;
        while (NEXT_EVENT(core) > global) {
            if (global >= arm9.cycles)
                arm9.cycles = global + arm9.runOpcode();
            if (global >= arm7.cycles)
                arm7.cycles = global + (arm7.runOpcode() << 1);
            core.globalCycles = global = std::min<uint32_t>(arm9.cycles, arm7.cycles);
        }

        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

// Slice scheduler (JIT milestone M1a): each CPU runs for a slice up to a target instead of one instruction per global step.
// With a quantum of 1 it executes exactly the same instructions in the same order as runCoreNds.
void Interpreter::runSlice(uint32_t base, uint32_t target, int shift) {
    // A CPU that woke up (cycles = 0) starts at the global time of this step
    if (cycles < base) cycles = base;

    if (Settings::jit >= 2) {
        uint64_t t0 = Prof::sliceTimer ? Prof::now() : 0;   // time in runSlice: the denominator of the M1b speed gate
        // J(Q): the same loop, with ARM-state runs handed to blocks (each block executes the loop body per instruction)
        sliceTarget = target;
        sliceShift = shift;
        // mode 0: dispatch each ARM-state instruction; 1: interpret up to the next change of the control flow (one dispatch
        // per basic block); 2: interpret the rest of the slice (the budget is below the next block's maximum cost and only
        // shrinks). Interpreting is B(Q)'s own loop body, so every mode gives B(Q)'s result.
        int mode = 0;
        uint32_t nArm = 0, nThumb = 0;   // M2 D3: interpreted instructions, counted once per slice
        do {
            if (mode == 0 && !(cpsr & BIT(5))) {
                int r = jit.run(this, regs[15] - 4);   // R15 is the next instruction + 4 between instructions
                if (r == Jit::RUN_DONE) continue;
                mode = (r == Jit::RUN_REST) ? 2 : 1;   // M2 D2: after an untranslatable address as after a short block
            }
            uint32_t expect = regs[15] + 4;
            if (cpsr & BIT(5)) nThumb++; else nArm++;
            uint32_t start = cycles;
            core->globalCycles = start;
            cycles = start + (runOpcode() << shift);
            if (mode == 1 && (regs[15] != expect || (cpsr & BIT(5)))) mode = 0;
        } while (cycles < target && cycles < core->events[0].cycles);
        Jit::stats.interpArm[arm7] += nArm;
        Jit::stats.interpThumb[arm7] += nThumb;
        if (Prof::sliceTimer) { Prof::ticks[arm7 ? P_SLICE7 : P_SLICE9] += Prof::now() - t0; Prof::counts[arm7 ? P_SLICE7 : P_SLICE9]++; }
        return;
    }

    // Execute instructions until the slice target, a due task or a halt; at least one instruction when the CPU is due.
    // The global time seen by devices (schedule(), timers) is the position of the instruction being executed.
    do {
        // Like runCoreNds, assign the new position from the start position (halt() and unhalt() inside the instruction
        // change `cycles`; the original loop overwrites that result, and so does this one)
        uint32_t start = cycles;
        core->globalCycles = start;
        cycles = start + (runOpcode() << shift);
    } while (cycles < target && cycles < core->events[0].cycles);
}

int Interpreter::jitStep(Interpreter *cpu, uint32_t expectedPc) {
    uint32_t start = cpu->cycles;
    cpu->core->globalCycles = start;
    cpu->cycles = start + (cpu->runOpcode() << cpu->sliceShift);
    Jit::stats.steps++;
    return !(cpu->cycles < cpu->sliceTarget && cpu->cycles < cpu->core->events[0].cycles) || cpu->regs[15] != expectedPc || (cpu->cpsr & BIT(5));
}

void Interpreter::runCoreNdsSliced(Core &core) {
    Interpreter &arm9 = core.interpreter[0];
    Interpreter &arm7 = core.interpreter[1];
    const uint32_t quantum = std::max(1, Settings::jitQuantum);
    while (core.running.exchange(true)) {
        while (core.events[0].cycles > core.globalCycles) {
            // The ARM9 runs first, then the ARM7 with a target recomputed after the ARM9 slice (the ARM9 may have scheduled a task)
            const uint32_t base = core.globalCycles;
            if (base >= arm9.cycles)
                arm9.runSlice(base, std::max<uint32_t>(base + 1, std::min<uint32_t>(core.events[0].cycles, base + quantum)), 0);
            if (base >= arm7.cycles)
                arm7.runSlice(base, std::max<uint32_t>(base + 1, std::min<uint32_t>(core.events[0].cycles, base + quantum)), 1);
            core.globalCycles = std::min<uint32_t>(arm9.cycles, arm7.cycles);
        }

        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

uint32_t Interpreter::debugHash() {
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) { h = (h ^ v) * 16777619u; };
    for (int i = 0; i < 16; i++) mix(regs[i]);
    mix(cpsr);
    mix(halted);
    mix(ime);
    mix((uint32_t)ie);
    mix((uint32_t)irf);
    return h;
}

void Interpreter::runCoreDsi(Core &core) {
    // Run the core in DSi mode
    Interpreter &arm9 = core.interpreter[0];
    Interpreter &arm7 = core.interpreter[1];
    while (core.running.exchange(true)) {
        // Run both CPUs until the next scheduled task
        while (core.events[0].cycles > core.globalCycles) {
            // Run the ARM9 twice as fast as usual
            if (core.globalCycles >= arm9.cycles) {
                int cycles = arm9.runOpcode() + arm9.dsiCycle;
                arm9.cycles = core.globalCycles + (cycles >> 1);
                arm9.dsiCycle = (cycles & 0x1);
            }

            // Run the ARM7 at half speed and advance to the next opcode cycle
            if (core.globalCycles >= arm7.cycles)
                arm7.cycles = core.globalCycles + (arm7.runOpcode() << 1);
            core.globalCycles = std::min<uint32_t>(arm9.cycles, arm7.cycles);
        }

        // Jump to the next task and run all that are scheduled now
        core.globalCycles = core.events[0].cycles;
        while (core.events[0].cycles <= core.globalCycles) {
            if (Prof::taskTimer) {
                int task = core.events[0].task;
                uint64_t t = Prof::now();
                core.tasks[task]();
                Prof::taskTicks[task & 63] += Prof::now() - t;
                Prof::taskCounts[task & 63]++;
            }
            else core.tasks[core.events[0].task]();
            core.events.erase(core.events.begin());
        }
    }
}

#ifdef NOODS_FN_DISPATCH
static_assert(!std::is_polymorphic<Interpreter>::value, "the function-pointer dispatch needs non-virtual handlers");
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpmf-conversions"
Interpreter::ArmFn Interpreter::armFns[0x1000];
Interpreter::ThumbFn Interpreter::thumbFns[0x400];

void Interpreter::initFns(Interpreter *any) {
    // Fill the tables once (thread-safe initialisation of a function-local static). The conversion drops the `this` adjustment of
    // a member pointer, so every entry must have a zero adjustment word (no base-class offset; under the ARM ABI also the virtual flag); the message does not depend on LOG_LEVEL
    static const bool filled = [any]() {
        static_assert(sizeof(armInstrs[0]) == 2 * sizeof(ptrdiff_t) && sizeof(thumbInstrs[0]) == 2 * sizeof(ptrdiff_t), "member pointer layout");
        ptrdiff_t words[2];
        for (int i = 0; i < 0x1000; i++) {
            memcpy(words, &armInstrs[i], sizeof(words));
            if (words[1] != 0) { fprintf(stderr, "ARM handler %d: member pointer adjustment %d\n", i, (int)words[1]); abort(); }
            armFns[i] = (ArmFn)(any->*armInstrs[i]);
        }
        for (int i = 0; i < 0x400; i++) {
            memcpy(words, &thumbInstrs[i], sizeof(words));
            if (words[1] != 0) { fprintf(stderr, "THUMB handler %d: member pointer adjustment %d\n", i, (int)words[1]); abort(); }
            thumbFns[i] = (ThumbFn)(any->*thumbInstrs[i]);
        }
        return true;
    }();
    (void)filled;
}
#pragma GCC diagnostic pop
#endif

FORCE_INLINE int Interpreter::runOpcode() {
    // Push the next opcode through the pipeline
    uint32_t opcode = pipeline[0];
    pipeline[0] = pipeline[1];

    // Execute an instruction
    if (cpsr & BIT(5)) { // THUMB mode
        // Increment the program counter and fill the pipeline from pointer or fallback
        pipeline[1] = (((regs[15] += 2) & 0xFFE) && pcData) ? U8TO16(pcData += 2, 0) : getOpcode16();

        // Execute a THUMB instruction
#ifdef NOODS_FN_DISPATCH
        return thumbFns[(opcode >> 6) & 0x3FF](this, opcode);
#else
        return (this->*thumbInstrs[(opcode >> 6) & 0x3FF])(opcode);
#endif
    }
    else { // ARM mode
        // Increment the program counter and fill the pipeline from pointer or fallback
        pipeline[1] = (((regs[15] += 4) & 0xFFC) && pcData) ? U8TO32(pcData += 4, 0) : getOpcode32();

        // Execute an ARM instruction based on its condition (AL, the common case, without the condition table)
        if ((opcode >> 28) == 0xE) {
#ifdef NOODS_FN_DISPATCH
            return armFns[((opcode >> 16) & 0xFF0) | ((opcode >> 4) & 0xF)](this, opcode);
#else
            return (this->*armInstrs[((opcode >> 16) & 0xFF0) | ((opcode >> 4) & 0xF)])(opcode);
#endif
        }
        switch (condition[((opcode >> 24) & 0xF0) | (cpsr >> 28)]) {
            case 0: return 1; // False
            case 2: return handleReserved(opcode); // Reserved
#ifdef NOODS_FN_DISPATCH
            default: return armFns[((opcode >> 16) & 0xFF0) | ((opcode >> 4) & 0xF)](this, opcode);
#else
            default: return (this->*armInstrs[((opcode >> 16) & 0xFF0) | ((opcode >> 4) & 0xF)])(opcode);
#endif
        }
    }
}

uint16_t Interpreter::getOpcode16() {
    // Set the opcode pointer or fall back to a regular 16-bit opcode read
    if (!(pcData = (arm7 ? core->memory.readMap7 : core->memory.readMap9A)[regs[15] >> 12]))
        return core->memory.read<uint16_t>(arm7, regs[15]);
    pcData += (regs[15] & 0xFFE);
    return U8TO16(pcData, 0);
}

uint32_t Interpreter::getOpcode32() {
    // Set the opcode pointer or fall back to a regular 32-bit opcode read
    if (!(pcData = (arm7 ? core->memory.readMap7 : core->memory.readMap9A)[regs[15] >> 12]))
        return core->memory.read<uint32_t>(arm7, regs[15]);
    pcData += (regs[15] & 0xFFC);
    return U8TO32(pcData, 0);
}

void Interpreter::halt(int bit) {
    // Set a halt bit and disable the CPU if newly halted
    bool before = halted;
    halted |= BIT(bit);
    if (before) return;
    core->schedule(UPDATE_RUN, 0);
    cycles = 0xFFFFFFFF;
}

void Interpreter::unhalt(int bit) {
    // Clear a halt bit and enable the CPU if newly halted
    bool before = halted;
    halted &= ~BIT(bit);
    if (!before) return;
    core->schedule(UPDATE_RUN, 0);
    cycles = 0;
}

void Interpreter::sendInterrupt(int bit) {
    // Set the interrupt's request bit
    irf |= BITL(bit);

    // Trigger an interrupt if the conditions are met, or unhalt the CPU even if interrupts are disabled
    // The ARM9 additionally needs IME to be set for it to unhalt, but the ARM7 doesn't care
    if (ie & irf) {
        if (ime && !(cpsr & BIT(7)))
            core->schedule(SchedTask(ARM9_INTERRUPT + arm7), (arm7 && !core->gbaMode) + 1);
        else if (ime || arm7)
            unhalt(0);
    }
}

void Interpreter::interrupt() {
    // Trigger an interrupt and unhalt the CPU if the conditions still hold
    if (ime && (ie & irf) && !(cpsr & BIT(7))) {
        exception(0x18);
        unhalt(0);
    }
}

int Interpreter::exception(uint8_t vector) {
    // Forward the call to HLE BIOS if enabled, unless on ARM9 with the exception address changed
    if (bios && (arm7 || core->cp15.exceptionAddr))
        return bios->execute(vector, regs);

    // Switch the CPU mode, save the return address, and jump to the exception vector
    static const uint8_t modes[] = { 0x13, 0x1B, 0x13, 0x17, 0x17, 0x13, 0x12, 0x11 };
    setCpsr((cpsr & ~0x3F) | BIT(7) | modes[vector >> 2], true); // ARM, interrupts off, new mode
    regs[14] = regs[15] + ((*spsr & BIT(5)) >> 4);
    regs[15] = (arm7 ? 0 : core->cp15.exceptionAddr) + vector;
    flushPipeline();
    return 3;
}

void Interpreter::flushPipeline() {
    // Adjust the program counter and refill the pipeline after a jump
    if (cpsr & BIT(5)) { // THUMB mode
        regs[15] = (regs[15] & ~0x1) + 2;
        pipeline[0] = core->memory.read<uint16_t>(arm7, regs[15] - 2);
        pipeline[1] = getOpcode16();
    }
    else { // ARM mode
        regs[15] = (regs[15] & ~0x3) + 4;
        pipeline[0] = core->memory.read<uint32_t>(arm7, regs[15] - 4);
        pipeline[1] = getOpcode32();
    }
}

uint32_t *Interpreter::bankReg(int mode, int i) {
    // Storage of banked register i (8..14) in a mode (user and system share the user bank)
    switch (mode) {
        case 0x11: return &registersFiq[i - 8];
        case 0x12: return (i >= 13) ? &registersIrq[i - 13] : &registersUsr[i];
        case 0x13: return (i >= 13) ? &registersSvc[i - 13] : &registersUsr[i];
        case 0x17: return (i >= 13) ? &registersAbt[i - 13] : &registersUsr[i];
        case 0x1B: return (i >= 13) ? &registersUnd[i - 13] : &registersUsr[i];
        default: return &registersUsr[i];
    }
}

void Interpreter::syncBanks() {
    // Write the flat registers back to their storage (the shared ones to the user bank)
    for (int i = 0; i < 8; i++) registersUsr[i] = regs[i];
    for (int i = 8; i < 15; i++) *bankReg(bankMode, i) = regs[i];
    registersUsr[15] = regs[15];
}

void Interpreter::loadBanks() {
    // Read the flat registers from their storage
    for (int i = 0; i < 8; i++) regs[i] = registersUsr[i];
    for (int i = 8; i < 15; i++) regs[i] = *bankReg(bankMode, i);
    regs[15] = registersUsr[15];
}

void Interpreter::swapRegisters(uint32_t value) {
    // Swap banked registers based on a CPU mode value
    uint8_t mode = value & 0x1F;
    switch (mode) {
        case 0x10: case 0x1F: spsr = nullptr; break;   // User, System
        case 0x11: spsr = &spsrFiq; break;              // FIQ
        case 0x12: spsr = &spsrIrq; break;              // IRQ
        case 0x13: spsr = &spsrSvc; break;              // Supervisor
        case 0x17: spsr = &spsrAbt; break;              // Abort
        case 0x1B: spsr = &spsrUnd; break;              // Undefined
        default:
            LOG_CRIT("Unknown ARM%d CPU mode: 0x%X\n", arm7 ? 7 : 9, value & 0x1F);
            return;
    }
    for (int i = 8; i < 15; i++) *bankReg(bankMode, i) = regs[i];
    for (int i = 8; i < 15; i++) regs[i] = *bankReg(mode, i);
    bankMode = mode;
}

void Interpreter::setCpsr(uint32_t value, bool save) {
    // Update registers if the CPU mode changed
    if ((value & 0x1F) != (cpsr & 0x1F))
        swapRegisters(value);

    // Set the CPSR, saving the old value if requested
    if (save && spsr) *spsr = cpsr;
    cpsr = value;

    // Trigger an interrupt if the conditions are met
    if (ime && (ie & irf) && !(cpsr & BIT(7)))
        core->schedule(SchedTask(ARM9_INTERRUPT + arm7), (arm7 && !core->gbaMode) + 1);
}

int Interpreter::handleReserved(uint32_t opcode) {
    // The ARM9-exclusive BLX instruction uses the reserved condition code, so let it run
    if ((opcode & 0xE000000) == 0xA000000)
        return blx(opcode); // BLX label

    // If the special HLE BIOS opcode was jumped to, return from an HLE interrupt
    if (bios && opcode == 0xFF000000)
        return finishHleIrq();

    // If a DLDI function was jumped to, HLE it and return
    if (core->dldi.isPatched()) {
        uint32_t *r = regs;
        switch (opcode) {
            case DLDI_START: r[0] = core->dldi.startup(); break;
            case DLDI_INSERT: r[0] = core->dldi.isInserted(); break;
            case DLDI_READ: r[0] = core->dldi.readSectors(arm7, r[0], r[1], r[2]); break;
            case DLDI_WRITE: r[0] = core->dldi.writeSectors(arm7, r[0], r[1], r[2]); break;
            case DLDI_CLEAR: r[0] = core->dldi.clearStatus(); break;
            case DLDI_STOP: r[0] = core->dldi.shutdown(); break;
        }
        return bx(14);
    }

    // Treat anything else as an unknown opcode
    return unkArm(opcode);
}

int Interpreter::handleHleIrq() {
    // Switch to IRQ mode, save the return address, and push registers to the stack
    setCpsr((cpsr & ~0x3F) | BIT(7) | 0x12, true);
    regs[14] = regs[15] + ((*spsr & BIT(5)) ? 2 : 0);
    stmdbW((13 << 16) | BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(12) | BIT(14));

    // Set the return address to the special HLE BIOS opcode amd jump to the interrupt handler
    regs[14] = arm7 ? 0x00000000 : 0xFFFF0000;
    regs[15] = core->memory.read<uint32_t>(arm7, arm7 ? 0x3FFFFFC : (core->cp15.dtcmAddr + 0x3FFC));
    flushPipeline();
    return 3;
}

int Interpreter::finishHleIrq() {
    // Update the wait flags if in the middle of an HLE IntrWait function
    if (bios->shouldCheck())
        bios->checkWaitFlags();

    // Pop registers from the stack, jump to the return address, and restore the mode
    ldmiaW((13 << 16) | BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(12) | BIT(14));
    regs[15] = regs[14] - 4;
    if (spsr) setCpsr(*spsr);
    flushPipeline();
    return 3;
}

int Interpreter::unkArm(uint32_t opcode) {
    // Handle an unknown ARM opcode
    LOG_CRIT("Unknown ARM%d ARM opcode: 0x%X\n", arm7 ? 7 : 9, opcode);
    return 1;
}

int Interpreter::unkThumb(uint16_t opcode) {
    // Handle an unknown THUMB opcode
    LOG_CRIT("Unknown ARM%d THUMB opcode: 0x%X\n", arm7 ? 7 : 9, opcode);
    return 1;
}

void Interpreter::writeIme(uint8_t value) {
    // Write to the IME register
    ime = value & 0x01;

    // Trigger an interrupt if the conditions are met
    if (ime && (ie & irf) && !(cpsr & BIT(7)))
        core->schedule(SchedTask(ARM9_INTERRUPT + arm7), (arm7 && !core->gbaMode) + 1);
}

void Interpreter::writeIe(int i, uint32_t mask, uint32_t value) {
    // Write to one of the IE registers
    uint64_t mask2 = (uint64_t(mask) << (i * 32)) & (arm7 ? (core->gbaMode ? 0x3FFF : 0x7FF7FFFFFFFF) : 0xFFFFFF7F);
    ie = (ie & ~mask2) | ((uint64_t(value) << (i * 32)) & mask2);

    // Trigger an interrupt if the conditions are met
    if (ime && (ie & irf) && !(cpsr & BIT(7)))
        core->schedule(SchedTask(ARM9_INTERRUPT + arm7), (arm7 && !core->gbaMode) + 1);
}

void Interpreter::writeIrf(int i, uint32_t mask, uint32_t value) {
    // Clear bits in one of the IF registers
    irf &= ~(uint64_t(value & mask) << (i * 32));
}

void Interpreter::writePostFlg(uint8_t value) {
    // Write to the unclearable POSTFLG bit (with an extra writable bit on ARM9)
    postFlg |= value & 0x01;
    if (!arm7) postFlg = (postFlg & ~0x02) | (value & 0x02);
}
