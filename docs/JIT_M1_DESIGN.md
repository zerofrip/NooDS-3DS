# NooDS-3DS: ARM9/ARM7 JIT, milestone M1 design (revision 2, after review)

Status: proposal. Labels: FACT = read in this tree or measured on the owner's New 3DS; INFERENCE = derived, not measured; UNVERIFIED = open.
Scope: dynamic recompiler from ARM state (guest ARMv5TE / ARMv4T) to ARM state (host ARM11, ARMv6K, no UBFX/BFC/MOVW) inside the NooDS core.
Thumb, DSi mode and GBA mode are out of scope for M1 (Thumb is M2). Revision 2 answers the 31 findings of the first review (see section 7).

## 1. Facts

Measured (FACT):
- Interpreter on the console: SM64DS 6-8 real frames per second at idle, core 105-130 ms per frame (up to 245 ms); NooDS-3DS M0 is bit exact with the PC build (EQ-9a).
- Executable memory without kernel code: `svcDuplicateHandle(CUR_PROCESS_HANDLE)` + `svcControlProcessMemory(dup, buf, 0, size, MEMOP_PROT, RWX)` (EQ-8c).
  A one-word rewrite ran at once on the console (T1, T2); multi-word blocks and reused addresses are UNVERIFIED (see gate G1). In Azahar a rewritten address
  keeps the old code (its translation cache).
- Prototype loop (guest r0-r9 in host r0-r9, region check, cycle budget): 377-412 M units/s where one unit is one instruction-cost unit as in section 2.5 (EQ-8b).
  It is an upper bound for one hot block.

Read in the source (FACT):
- `Memory::readMap9A/9B/7`, `writeMap9A/9B/7`: one `uint8_t*` per 4 KB page, null = go to `readFallback/writeFallback` (MMIO, unmappable). `Memory::read<T>(arm7, addr, tcm = true)`
  picks `9A` when `tcm` is true (the default, used by the CPU for data and by `getOpcode16/32` for fetches) and `9B` only for `tcm = false` (DMA and other agents).
  The JIT therefore uses `9A` for guest code and for CPU data accesses, the write map `9A`/`7`.
- `runOpcode()` returns fixed costs: ALU 1 (+1 for a register-specified shift), branch 3, LDR `(arm7 << 1) + 1` (5 when PC is the target), STR `arm7 + 1`, a failed condition 1.
  No wait states. Block cost is a translation-time sum (section 2.5).
- Scheduler `runCoreNds`: per instruction, ARM9 then ARM7 (`runOpcode() << 1`), until `events[0].cycles`; `halt()` sets `cycles = 0xFFFFFFFF`, `unhalt()` sets `cycles = 0`;
  `Core::updateRun()` swaps the run loop and clears `running`.
- A frame is 263 scanlines x 355 dots x 6 = 560,190 units (the `NDS_SCANLINE355` event spacing x lines), 33.5 M units per second at 59.83 fps.
- `registers[16]` are pointers into per-mode arrays (`swapRegisters`); R15 reads as address + 8 (ARM) / + 4 (Thumb); `pipeline[2]`, `pcData`, `flushPipeline()`.
- Only the ARM9 has CP15, CLZ, Q-flag operations, BLX, LDRD/STRD; condition 0xF takes the `handleReserved` path.

## 2. Architecture

### 2.1 Slice scheduler
`runCoreNds` stays the scheduler; its per-instruction loop becomes a slice loop. Units are the interpreter's `globalCycles`.
```
while (events[0].cycles > globalCycles) {
    target = min(events[0].cycles, globalCycles + Q);                 // Q = 256 units at the start
    if (!arm9.halted) arm9.runSlice(target);                          // runs until arm9.cycles >= target
    target = min(events[0].cycles, globalCycles + Q);                 // recomputed: the ARM9 may have scheduled a task
    if (!arm7.halted) arm7.runSlice(target);
    globalCycles = min(arm9.cycles, arm7.cycles);                     // a halted CPU has cycles = 0xFFFFFFFF and is ignored
}
```
- Each CPU is driven by its own target (`target - cpu.cycles` is its budget), so a CPU that is ahead does not get a free slice.
- Halting: `halt()`/`unhalt()` are unchanged. A CPU that wakes (`cycles = 0`) is clamped to `cycles = globalCycles` before its next slice.
- Time base inside a slice: when a slow-path stub runs for the instruction that has consumed `k` units of the current slice, it first publishes
  `cpu.cycles = sliceBase + k` and `core->globalCycles = max(globalCycles, cpu.cycles)` so that `schedule()` and cycle-derived register reads (timers) see the position of that instruction.
  Whether this is exact enough for timers and the scanline counter is INFERENCE; the reference test (section 3.2) measures it.
- With `Settings::jit = 0` the original loop runs unchanged (default 0 until M1b's exit criterion is met).
- Cross-CPU visibility: stores of one CPU become visible to the other at its next slice, up to Q units late. INFERENCE for IPC FIFO and busy-wait handshakes; Q is a tunable and
  the test in 3.3 measures its effect against the per-instruction interpreter.

### 2.2 Blocks and the dispatcher
A block is a straight run of guest ARM instructions starting at an address, ending at the first of: any branch (taken or not), a write to R15, `bx`/`blx` (any form), an
instruction that is not translated yet, a page boundary, or 64 instructions. Key: (address, CPU); value: host entry point, cost, guest instruction count, page.
The CPU state at slice entry is ARM state in any mode (code is mode independent, 2.3). If the CPU is in Thumb state, `runSlice` executes single instructions with the interpreter
(`runOpcode()`) until the target is reached or the state returns to ARM; `bx` to Thumb therefore ends a JIT run in M1 (M2 adds Thumb blocks).
Untranslated instructions and instructions needing the interpreter in M1: CP15 `mcr/mrc`, SWI, MSR/MRS, SWP, coprocessor, undefined, `ldm/stm` with R15 or the `^` form,
data-processing with S and Rd = R15, BLX (both forms), BX, CLZ and every Q-flag operation (QADD, QSUB, QDADD, QDSUB, SMLAxy, SMLAWy, SMULxy, SMULWy: the host Q flag is not the guest Q flag),
condition 0xF.

Fallback for one instruction: write the state back (2.3), set R15 to the instruction address, `flushPipeline()`, then call `runOpcode()`; this is the same entry the
interpreter uses, so condition evaluation, PC increment and pipeline are not skipped. The same path is the reference in the tests.

Forward progress: if the remaining budget of the slice is smaller than the cost of the next block, the dispatcher interprets single instructions (`runOpcode()`) until the target is
reached. Slices therefore end exactly where the interpreter's loop would end for the same target.

### 2.3 Registers and flags
Host registers (fixed for all blocks so blocks can be chained without shuffling):

| host | use |
|---|---|
| r0-r7 | guest r0-r7 |
| r8 | guest r8 |
| r9, r12, lr | scratch s1, s2, s3 |
| r10 | `JitCtx*` of the running CPU |
| r11 | remaining cycle budget (signed) |
| sp | host stack, untouched |

Guest r9-r12, sp, lr live in `JitCtx::reg[16]` (a flat copy of the registers of the current mode) and are used through scratch registers. PC is never stored: it is a translation-time
constant (address + 8). Entry from the dispatcher: copy `*registers[i]` into `JitCtx::reg`, load r0-r8 and set the host flags from the guest CPSR; the host Q flag is cleared (no
Q-setting instruction is translated). Exit: store r0-r8, merge NZCV into the guest CPSR, copy `JitCtx::reg` back through `registers[i]`, set R15, `flushPipeline()`.
Chained jumps between blocks do none of that.

Flags: guest NZCV live in the host flags during and across blocks (live-out at every exit and every chained jump). Rule: every host instruction the translator emits
between a guest flag definition and its last consumer must not modify the host flags unless it brackets them (`mrs s, cpsr` ... `msr cpsr_f, s`). Flag liveness is computed
per block from the guest instructions (a flag is live-in at the block head when the first guest instruction that sets it is preceded by a conditional instruction or a branch
condition that reads it; otherwise dead) and conservatively live at exits.
Flag-clobbering sequences (the budget check, the page check `cmp`, slow-path calls) therefore appear in two forms: bare when the flags are dead, bracketed otherwise.
Conditions: the guest condition is the host condition (same encoding); multi-instruction conditional sequences use a skip branch on the inverse condition.

### 2.4 Memory access
Layout of the context so that one base register reaches the maps: `JitCtx` holds `readMap`, `writeMap` (pointers to the 4 MB tables of this CPU, `9A` or `7`), the guest registers
and the exit flag. Word load, aligned fast path (three scratch registers, no flag bracket when flags are dead):
```
  add   s1, rn, #off                    ; or rn, rm shifted: effective address
  tst   s1, #3 ; bne slow               ; unaligned: the slow path does the interpreter's rotate (this clobbers the flags)
  ldr   s2, [r10, #READMAP]
  mov   s3, s1, lsr #12
  ldr   s2, [s2, s3, lsl #2]            ; page pointer
  cmp   s2, #0 ; beq slow               ; MMIO, unmapped, code-protected page
  mov   s3, s1, lsl #20
  mov   s3, s3, lsr #20                 ; offset in page (0xFFF is not an encodable immediate; 0xFFC is not either)
  ldr   rd, [s2, s3]                    ; rd = host register of the guest destination, or s1 when the guest register is spilled (then str into JitCtx)
```
About 11 host instructions for an aligned word load with guest registers held in host registers (INFERENCE: not measured; the prototype's 6 was without the alignment test and the map load). Stores use the same
sequence; when the source register is spilled it is loaded into s1 after the address is no longer needed (this is why three scratch registers suffice). Halfword accesses test bit 0, byte accesses
do not. Little-endian on both sides: no swapping.

Slow path: `bl stub_{ld,st}{8,16,32}`; the stub (hand-written assembly) saves r0-r3, r12, lr and the flags into `JitCtx`, loads the arguments, publishes the time base (2.1),
calls the C++ `Memory::read/write<T>(arm7, address, value)`, reloads the saved registers and flags, puts a read result in s1 and returns. Return convention: the stub returns to `lr + 4`
when execution may continue, to `lr` when the block must be left; the call site is `bl stub ; b exit_i`, so the normal path costs no test. `exit_i` is a short per-site trampoline that loads the
guest address of the next instruction and the refund (2.5) and jumps to the shared block exit.

### 2.5 Cycle accounting
Each block subtracts its static cost at its head (`sub r11, r11, #cost` followed by `cmp`/`bmi` when flags are dead, or the bracketed form when live-in), taken-branch and pipeline-flush costs
are added on the taken path. The cost of every opcode comes from one function `jitCost(opcode, arm7)` that is tested against the return value of `runOpcode()` for every opcode class
(unit test, section 3.1). A conditional non-branch instruction costs 1 when its condition fails and its full cost when it executes; the translator emits `add{inverse cond} r11, r11, #(cost-1)`
(no flag change) after it. On a block exit before the end (slow-path exit, budget), `exit_i` adds back the cost of the unexecuted instructions (a per-site constant).

### 2.6 Events that appear inside a block
Only the slow path can schedule anything (a null map entry is the only way into a device: INFERENCE, to be checked by the audit in 2.7). The stub returns to `lr` (leave the block after the
current instruction) when at least one of the following holds after the access: `events[0].cycles` is at or before the position of the next instruction; the CPU halted (`halted != 0`);
the translation cache was flushed or the running block's page was invalidated; the state of the CPU other than registers changed (CPSR written by a device, mode, IRQ pending that would be
taken, i.e. `ime && (ie & irf) && !(cpsr & BIT(7))`). The block then returns to the slice loop with state written back, and the scheduler runs the due tasks before the next instruction.

### 2.7 Invalidation, aliases, mode and map changes
- Code pages: a 4 KB guest page that holds translated code is protected by nulling every write-map entry (`9A`, `9B`, `7`) that reaches the same backing page, not only the entry of the page
  that was translated: main RAM is mirrored, the ARM7 and ARM9 see the same memory through different maps. `Memory::updateMap9/updateMap7` already enumerate the mappings when
  they build the maps; they additionally record, per backing 4 KB page, the list of (map, guest page) entries (`aliasTable`). UNVERIFIED: the cost of maintaining it; gate G2 measures
  `updateMap*` calls per frame on the owner's ROMs before the design is frozen.
- A store reaching `writeFallback` for a protected backing page discards all blocks on that page, restores the map entries, and then performs the store; the stub reports "cache changed" (2.6)
  if the page contains the running block.
- Mixed code and data on one page: after 8 invalidations of the same page within one second the page is marked interpret-only (its blocks are not translated; entries stay restored).
- `updateMap9`, `updateMap7` (VRAM, WRAM, TCM, CP15 changes), save-state load and core reset flush the whole cache. Frequency is measured by gate G2; if a ROM calls them often, only the
  affected address range is flushed.
- Writers that bypass the maps (cartridge loader into RAM, direct `ram[]`, `wram[]` writes in `memory.cpp`, `cartridge.cpp`, `dma.cpp`) are audited and routed through
  `Memory::notifyWrite(address, size)`; the audit result is part of M1c's exit criterion.

### 2.8 Code buffer and linking without patching
The buffer is a bump allocator in one RWX region (32 MB reserved in Azahar, 8 MB on the console). Code is never rewritten in place: chaining goes through link slots in a data table
(`ldr pc, [pc, #slot]` to the successor's entry, or to the dispatcher stub when unlinked), and updating a link changes data only. When the buffer is full the whole cache is dropped and the
allocator restarts at the beginning; this reuses addresses, which is exactly the case that Azahar does not support and the console has not been tested for. Therefore: in Azahar the
buffer is large enough for every test and the test fails if it wraps; on the console gate G1 (below) tests wrap-around before M1b can claim a result.

## 3. Verification

3.1 Opcode unit tests (console and Azahar): for each translated opcode class, random operands, flags and conditions; compare registers, flags and memory of the JIT block with
`runOpcode()` on the same state; `jitCost()` against the return value of `runOpcode()`. Mutation check: flip one condition code or shift type in the translator; the test must fail.

3.2 Reference for exactness: the interpreter driven by the same slice loop (same Q, same targets) is the reference; the JIT must match it exactly: R0-R15, CPSR of both CPUs, `cycles`,
`globalCycles`, and a hash of main RAM, WRAM and VRAM at every scheduler event for the first 600 frames of each test ROM. Whole-core lock step: two `Core` objects (UNVERIFIED that two fit in
the guest memory in Azahar: about 50 MB each against about 120 MB); fallback if they do not: record the interpreter's state hashes to a file on the first run and compare the second run against it.
On the first difference the tool prints the block address and the guest instruction.

3.3 Quantum effect (separate from 3.2): compare the sliced interpreter with the original per-instruction interpreter on the same ROMs: frame CRCs and the first difference; report, do not require equality.

3.4 Self-modifying code, DMA into code, mirror writes: three small homebrew ROMs built with libnds (a routine copied to RAM and run, then overwritten and run again; a DMA copy over
a running routine's page; a write through a mirror address of main RAM into translated code); expected result is that the JIT matches the interpreter. Also a code-and-data-on-one-page ROM
to exercise the interpret-only rule.

3.5 Console tests: frame CRCs against the interpreter for `helloworld`, a libnds 3D example and the owner's commercial ROMs (named in the log: SM64DS, NSMB); the log line per second (loops,
real frames, picture changes, core / upload / draw milliseconds) is the speed instrument.

## 4. Gates and milestones

Gates before M1b can claim results:
- G0 (profile): measure the split of the 105-130 ms frame between CPU interpretation, the 2D engines, the 3D renderer and the SPU by timing the calls in a profile build (`svcGetSystemTick`
  around the core calls). The acceptance target of M1 is derived from the measured CPU share s: required speed-up = (CPU time per frame) / (16.7 ms - non-CPU time). If the non-CPU
  part alone exceeds 16.7 ms, the route is stopped and reported before any JIT work.
- G1 (instruction cache): a console test that generates, runs and overwrites blocks of many words at the same addresses 10^6 times and compares results; and a wrap-around of the buffer.
- G2 (map updates): count `updateMap9`, `updateMap7`, VRAMCNT and WRAMCNT writes per frame on the owner's ROMs.

| step | content | exit criterion (input, number, tool) |
|---|---|---|
| M1a | RWX buffer, block cache, dispatcher, slice scheduler with all instructions via the interpreter, fallback counters, G0, G1, G2 | with `Settings::jit = 1` and no translated opcode, frame CRCs of `helloworld` and of SM64DS frames 1..600 equal the interpreter's (EQ-9a log lines, PC vs console) |
| M1b | ARM data-processing (all shifter forms), MUL, MLA, branches, conditions, cost table, entry/exit, flags rules | 3.1 passes for these classes with the mutation check; `busyrom.nds` (14-instruction ARM9 loop, EQ-7) reaches at least 33.5 M units per host second, measured as `globalCycles` delta per second in the log |
| M1c | LDR/STR/LDRH/LDRB/LDRSB/LDRSH, inline map check, slow-path stub, exit protocol, protection, aliases, invalidation, audit | 3.4 passes; 3.2 reference equality for `helloworld` and a libnds 3D example for 600 frames in Azahar; audit list of direct RAM writers committed |
| M1d | LDM/STM (no R15, no `^`), CLZ stays interpreted, the remaining ARM9 forms that do not set Q | 3.2 equality for SM64DS and NSMB frames 1..600 (title screens) in Azahar; frame CRCs equal to the interpreter on the console |
| M1e | ARM7 in the same scheme | both CPUs JIT; Q chosen from 3.3 as the largest value with the same frame CRCs on the three ROMs |
| M2 | Thumb | separate design note |

M1 is accepted when SM64DS at its title screen runs at the frame rate derived in G0 (and not less than 20 real frames per second) with frame CRCs equal to the interpreter's. The route is
stopped, with the numbers reported, if `busyrom.nds` in M1b is below 33.5 M units/s, if G0 shows the non-CPU part above 16.7 ms, or if M1d does not reach the G0 target.

## 5. Risks
- The pipeline and `pcData` are rebuilt through `flushPipeline()` at every exit and fallback; a path that forgets it corrupts execution silently (3.2 exists for this).
- Interleaving of ARM9 and ARM7 and the position of MMIO accesses inside a slice; some games depend on exact ARM9/ARM7 timing.
- Flag rules (2.3) are subtle; the opcode tests randomise flags and conditions for this reason.
- Thumb is deferred; speed for whole games is not justified before M2 (many libraries and most ARM7 code are Thumb, INFERENCE: not measured).
- Luma3DS and the Homebrew Launcher are required (EQ-8c).

## 6. Not decided here
Register allocation beyond the fixed mapping (a block-local allocator would reduce spills of guest r9-r12), the Thumb translator, 3D and 2D output through the PICA.

## 7. Review log
First review (Fable 5.2 through `claude-review`): 31 defects, all addressed above: flag-preserving budget check and flag liveness rules (2.3, 2.5), encodable address masks and scratch
register budget (2.4), explicit exit protocol after slow-path calls (2.4, 2.6), time base and per-CPU targets and halted handling (2.1), forward progress and failed-condition cost (2.2, 2.5),
reference definition separating exactness from the quantum effect (3.2, 3.3), alias protection and code/data pages (2.7), linking without patching and buffer reuse (2.8, G1), instruction-cache
UNVERIFIED label (1, G1), `updateMap*` frequency gate and more flush triggers (2.7, G2), fallback through `runOpcode()` (2.2), BX/BLX/SWP/cond 0xF handling (2.2), map selection rule (1),
Q flag (2.2, 2.3), labels (1), testable exit criteria (4), G0 for the 30 fps target, memory fallback of the lock step (3.2).
