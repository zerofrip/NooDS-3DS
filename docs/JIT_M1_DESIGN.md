# NooDS-3DS: ARM9/ARM7 JIT, milestone M1 design

Status: proposal, for review. Labels: FACT = read in this tree or measured on the owner's New 3DS; INFERENCE; UNVERIFIED.
Scope: a dynamic recompiler from ARM (guest, ARMv5TE / ARMv4T) to ARM (host, ARM11 / ARMv6K) inside the NooDS core, ARM state first.

## 1. Facts this design rests on

Measured (FACT):
- Interpreter on the console: SM64DS 6-8 fps at idle, core 105-130 ms per frame; NooDS-3DS M0 is bit exact with the PC build (CRC equal).
- Executable memory: `svcDuplicateHandle(CUR_PROCESS_HANDLE)` + `svcControlProcessMemory(dup, buf, 0, size, MEMOP_PROT, RWX)`; no kernel
  code, no svcBackdoor (EQ-8c). Rewritten code ran at once without cache maintenance in a one-word test (T1, T2). It does not hold in
  Azahar, whose translation cache keeps old code at an address (EQ-8b).
- A one-loop prototype (guest r0-r9 in host r0-r9, region check, cycle budget) ran at 377-412 M guest cycles/s (EQ-8b); the DS needs
  about 100 M. This is an upper bound.

Read in the source (FACT):
- Memory: `Memory::readMap9A/9B/7` and `writeMap9A/9B/7`, 1 M entries each, one `uint8_t*` per 4 KB page; a null entry sends the access to
  `readFallback/writeFallback` (MMIO, and anything unmappable). Everything mappable (main RAM, WRAM, TCM, BIOS, VRAM mappings,
  palettes) is behind the same table, so one inline check covers all fast regions. `readMap9A` is used with TCM enabled, `9B` without.
- Timing: `runOpcode()` returns a fixed cycle count per instruction (ALU 1, +1 for a register-specified shift, branch 3, LDR
  `(arm7 << 1) + 1`, STR `arm7 + 1`, pipeline flushes 5, ...); there are no memory wait states. Block cost is a compile-time sum.
- Scheduler: `runCoreNds` runs ARM9 and ARM7 in lock step per instruction until `events[0].cycles`; the ARM7 runs at half speed
  (`runOpcode() << 1`). Tasks (scanlines, DMA, timers, interrupts) run between instructions, in `core.tasks[...]`.
- Banked registers are pointer indirections (`registers[16]` points into the user / FIQ / SVC / IRQ / ABT / UND arrays); `swapRegisters()`
  retargets them on a mode change.
- The pipeline is real state: R15 reads as the instruction address plus 8 (ARM) or 4 (Thumb); `pipeline[2]`, `pcData` (a pointer into
  the page being fetched) and `flushPipeline()` rebuild it after any jump.
- ARM9 is the only CPU with CP15 (`mcr/mrc`), CLZ, QADD, BLX, LDRD/STRD, saturating and halfword multiplies (the interpreter checks `arm7`).
- DSi mode and GBA mode use other run loops (`runCoreDsi`, `runCoreSingle`); M1 does not touch them.

## 2. Architecture

### 2.1 Where the JIT plugs in
`Interpreter::runCoreNds` stays the scheduler. Its inner loop (per instruction, both CPUs) becomes a loop over two CPU slices:
```
while (events[0].cycles > globalCycles) {
    slice = min(events[0].cycles - globalCycles, QUANTUM);     // QUANTUM: start with 128 ARM9 cycles, tunable
    arm9.runSlice(slice);        // JIT blocks, interpreter fallback; advances arm9.cycles
    arm7.runSlice(slice / 2);    // same for the ARM7 (its cycles count double)
    globalCycles = min(arm9.cycles, arm7.cycles);
}
```
`runSlice(budget)` executes whole guest instructions until the cycle budget is used up, a task becomes due earlier (see 2.6) or the CPU
halts. Interrupts are taken at slice boundaries (`ARM9_INTERRUPT` tasks already run between slices). With the JIT switched off the existing
loop is untouched (`Settings::jit = 0`; default off until M1 passes its tests).

Accuracy cost: ARM9 and ARM7 see each other's stores up to one slice late (IPC FIFO registers go through MMIO helpers that schedule events
with their own latency, so they are unaffected; busy-wait handshakes in shared RAM are delayed by up to a slice). INFERENCE: acceptable at
128-512 cycles; it is a measured setting, not a guess to keep.

### 2.2 Blocks
A block is a straight run of guest ARM instructions from a start address, ending at the first of: a taken or untaken branch, a write to R15,
an instruction handled by the interpreter (CP15, SWI, MSR/MRS, SWP, coprocessor, undefined, `ldm/stm` with R15 or user bank, BLX register
to Thumb, anything not yet translated), a page boundary, or 64 instructions. Key: (guest address, Thumb bit, CPU); value: host code
pointer and metadata (guest instruction count, cycle cost, page, list of blocks that jump to it).

Mode (user, IRQ, SVC ...) is not part of the key: guest registers are read through `registers[i]` once at entry and written back at exit
(2.3), so the same code serves every mode. Instructions whose effect depends on the mode (MSR with the control field, `ldm` with `^`, writes to
R15 with S set) end the block and run in the interpreter.

### 2.3 Registers and flags
Host assignment (fixed for all blocks, so blocks can be chained without shuffling registers):

| host | use |
|---|---|
| r0-r8 | guest r0-r8 |
| r9, r12, lr | scratch |
| r10 | pointer to the JIT context of the running CPU (`JitCtx`) |
| r11 | remaining cycle budget (signed) |
| sp | host stack, untouched |

Guest r9-r12, sp, lr, pc live in `JitCtx::reg[16]`, a flat copy of the registers of the current mode, accessed with a scratch register
(`ldr scratch, [r10, #4*n]`). PC is never kept: instructions that read it are translated with the constant (address + 8 / + 4) known at
translation time (the block is keyed by address). Guest NZCV live in the host CPSR flags during a block; the Q flag and the rest of the guest
CPSR are in `JitCtx::cpsr`.

Entry (from the dispatcher): copy `*registers[i]` into `JitCtx::reg`, load r0-r8 and the flags. Exit: store r0-r8 back, merge flags into the guest
CPSR, copy `JitCtx::reg` back through `registers[i]`, set R15 and call `flushPipeline()` (two fetches) before the interpreter runs. Chained jumps
between blocks do none of that.

Conditions: the guest condition maps to the same host condition code; the instruction is emitted conditionally. Conditional instructions
that need more than one host instruction use a skip branch on the inverse condition. Condition 0xF (`blx` immediate on the ARM9) is translated
or sent to the interpreter.

### 2.4 Memory access
Inline fast path for word, halfword and byte loads and stores on the ARM9 and the ARM7 (maps chosen at translation time: `9A` when TCM is enabled
at translation time, see 2.7):
```
add   scratch1, rn, offset           ; effective address
mov   scratch2, scratch1, lsr #12
ldr   scratch2, [map, scratch2, lsl #2]   ; map = absolute address, loaded via a literal or JitCtx
cmp   scratch2, #0
beq   slow                           ; MMIO, unmapped, protected code page
and   scratch1, scratch1, #0xFFC     ; word: also handles unaligned LDR rotate after the load
ldr   rd, [scratch2, scratch1]
```
about 7 host instructions per access, no calls. The `slow` path calls `Memory::read/write<T>` (which has the MMIO dispatch) through a stub and
re-checks the scheduler (2.6). Unaligned word loads rotate (`ror`) after the access; halfword and byte forms use `ldrh/ldrb` and sign-extension
variants. Little-endian host and guest: no byte swapping.

### 2.5 Cycle accounting
Each block subtracts its static cost at its head (`subs r11, r11, #cost; bmi exit`), exactly the EQ-8b scheme; the cost table is copied from
the interpreter (one function, `jitCycles(opcode, arm7)`, tested against `runOpcode()` return values for every opcode class). Taken-branch and
pipeline-flush costs are added on the taken path. A block that exits for lack of budget returns the cycles of the unexecuted block.

### 2.6 Events that appear inside a block
A store through the slow path can schedule a task earlier than the block end (IME, DMA, timers, IPC). The slow-path stub returns to the block
only if `events[0].cycles` is still beyond the end of the block; otherwise it sets the budget to zero so the block exits after the current
instruction (state written back, PC of the next instruction). This preserves the interpreter's rule that tasks run between instructions.
Inline fast stores cannot schedule anything, by construction (a null map entry is the only way into a device).

### 2.7 Invalidation and mode changes
- Self-modifying code and DMA/cartridge writes into code pages: for every 4 KB page that holds translated code, set `writeMap*[page] = nullptr`
  (remembering the real pointer in a side table). The next store goes to `writeFallback`, which, for such a page, discards all blocks on that page
  and restores the map entry before storing. `updateMap9/updateMap7` (VRAM, WRAM, TCM remapping) rebuild the maps and must re-apply the protection
  for pages with code and flush blocks whose backing changed (INFERENCE: flushing the whole cache on any `updateMap*` is correct and cheap enough).
- CP15 changes (TCM base, TCM enable, exception base): flush the cache (they pass through the interpreter, which already calls `updateMap9`).
- Writes by other agents that bypass the maps (cartridge loader, GPU2D/3D reads do not write guest memory): audit `memory.cpp`, `cartridge.cpp`,
  `dma.cpp` for direct `ram[]`/`wram[]` writes and route them through one `Memory::notifyWrite(address, size)`.

### 2.8 Fallback
Any instruction the translator does not handle ends the block and is executed by the existing `Interpreter` function (`armInstrs[...]` on the same
`Interpreter` object, after writing the state back and flushing the pipeline). A counter per fallback opcode class (`jitFallback[class]`) goes to
the log, so coverage is driven by data from real games, not by guess.

## 3. Verification

1. Opcode unit tests on the console and in Azahar: for each translated opcode class, random operands and flags, compare JIT output (registers,
   CPSR flags, memory) with `armInstrs[]` on the same state (the interpreter is the reference). Mutation check: flip one condition or shift
   type in the translator and see the test fail.
2. Whole-core lock step in Azahar (the 3dsx runs there; EQ-9a): two `Core` objects, one interpreter, one JIT, same ROM; at every scheduler event and at
   frame ends compare R0-R15 and CPSR of both CPUs, the global cycle counter and a hash of main RAM, WRAM, VRAM; on the first difference stop
   and print the block start and the guest instruction. UNVERIFIED: whether two cores fit in the Azahar guest's memory (the core uses about
   50 MB; New 3DS apps get about 120 MB).
3. Frame CRCs of both screens at fixed frames against the interpreter for homebrew and for the commercial ROMs the owner has (as in EQ-9a).
4. Speed on the console: frames per second and core milliseconds per frame, log line per second (existing instrumentation).

Azahar specifics: write each block once at a fresh address (never rewrite a block in place); the cache is a bump allocator that is cleared as a whole.

## 4. Milestones and exit criteria

| step | content | exit criterion |
|---|---|---|
| M1a | JIT buffer (RWX via the duplicated handle), block cache, dispatcher hook, interpreter fallback for everything, per-class fallback counters | CRCs of `helloworld` equal; no speed change expected |
| M1b | ARM data-processing (all shifter forms), MUL, branches, conditions, cycle accounting, entry/exit | opcode tests pass; busy-loop ROM runs at or above real time |
| M1c | LDR/STR/LDRH/LDRB/signed forms with the inline map check, page protection and invalidation | lock step in Azahar on `helloworld` and a libnds 3D example for 10 s without difference |
| M1d | LDM/STM, SWP, ARM9 extras (CLZ, Q, halfword multiplies, BLX immediate) | the owner's three commercial ROMs run their title screens with equal frame CRCs |
| M1e | ARM7 in the same scheme (`arm7` flag in the key and cost table) | both CPUs JIT, quantum set from measurements |
| M2 | Thumb | separate design note |

M1 is accepted when SM64DS at its title screen reaches at least 30 frames per second on the console with frame CRCs equal to the interpreter.
If M1b's busy-loop result is below real time, or M1d does not reach 30 fps, the route is stopped and reported with the numbers (the design is
built so the interpreter remains the only path when `Settings::jit` is 0).

## 5. Risks

- Block-boundary state: the pipeline and `pcData` are rebuilt through `flushPipeline()` only at exits; every fallback must start with a fresh
  pipeline. Any path that forgets it corrupts execution silently (the lock step in 3.2 exists for this).
- Cycle accuracy of the quantum scheme; games that depend on exact ARM9/ARM7 interleaving.
- The flag-liveness assumption: memory fast paths use `cmp`, which clobbers the host flags. Instructions between a flag-setting guest instruction
  and its consumer must not clobber them. The translator tracks flag liveness per block and brackets live flags (`mrs/msr`) around the check.
- Thumb is deferred; many games are mostly Thumb on the ARM7 and in some libraries on the ARM9. Speed claims for whole games are not
  justified until M2.
- Luma3DS plus the Homebrew Launcher is required (duplicated handle route, EQ-8c).
