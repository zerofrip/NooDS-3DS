# NooDS-3DS: ARM9/ARM7 JIT, milestone M1 design (revision 4)

Status: proposal. Labels: FACT = read in this tree or measured on the owner's New 3DS; INFERENCE = derived, not measured; UNVERIFIED = open;
CHOICE = a parameter picked here, to be tuned.
Scope: dynamic recompiler from ARM state (guest ARMv5TE / ARMv4T) to ARM state (host ARM11, ARMv6K: CLZ and the DSP multiplies exist, UBFX/BFC/MOVW do not)
inside the NooDS core. Thumb (M2), DSi mode and GBA mode are out of scope. Revision 4 answers the third review (section 7).

## 1. Facts

Measured (FACT):
- Interpreter on the console: SM64DS 6-8 real frames per second at idle, core 105-130 ms per frame (up to 245 ms); NooDS-3DS M0 is bit exact with the PC build (EQ-9a).
- Executable memory without kernel code: `svcDuplicateHandle(CUR_PROCESS_HANDLE)` + `svcControlProcessMemory(dup, buf, 0, size, MEMOP_PROT, RWX)` (EQ-8c).
  A one-word rewrite ran at once on the console (T1, T2); multi-word blocks and reused addresses were tested in gate G1 (FACT, console, 2026-11-30): see 4, G1 result. In Azahar a rewritten address keeps the old code.
- Prototype loop (guest r0-r9 in host r0-r9, region check, cycle budget): 377-412 M units per second, where a unit is the cost unit of section 2.5 and the loop costs 19 units per
  pass (EQ-8b). It is an upper bound for one hot block.

Read in the source (FACT):
- `Memory::readMap9A/9B/7`, `writeMap9A/9B/7`: one `uint8_t*` per 4 KB page, null = go to `readFallback/writeFallback` (MMIO, unmappable). `Memory::read<T>(arm7, addr, tcm = true)`
  picks `9A` when `tcm` is true (default; used for CPU data and by `getOpcode16/32`) and `9B` only for `tcm = false` (DMA and other agents). The JIT uses `9A` (ARM9) and `7` (ARM7) for guest code and data.
- `runOpcode()` returns fixed costs: ALU 1 (+1 for a register-specified shift), branch 3, LDR `(arm7 << 1) + 1` (5 when PC is the target), STR `arm7 + 1`, a failed condition 1.
  `runCoreNds` adds `runOpcode()` for the ARM9 and `runOpcode() << 1` for the ARM7 (the ARM7 runs at half speed in the same units). No wait states.
- `runCoreNds`: per instruction, ARM9 then ARM7, until `events[0].cycles`; `halt()` sets `cycles = 0xFFFFFFFF`, `unhalt()` sets `cycles = 0`; `Core::updateRun()` clears `running`.
- A frame is 263 scanlines x 355 dots x 6 = 560,190 units, 33.5 M units per second at 59.83 fps.
- `registers[16]` are pointers into per-mode arrays; R15 reads as address + 8 (ARM) / + 4 (Thumb); `pipeline[2]`, `pcData`, `flushPipeline()`.
- Only the ARM9 has CP15, CLZ, QADD/QSUB/QDADD/QDSUB, SMLAxy, SMLAWy, SMULxy, SMULWy, SMLALxy, BLX, LDRD/STRD; condition 0xF takes `handleReserved`.

## 2. Architecture

### 2.1 Slice scheduler
Definitions. `A` = the original loop (`Settings::jit = 0`, untouched). `B(Q)` = the slice loop below with every instruction executed by the interpreter. `J(Q)` = the slice loop with the JIT.
```
while (events[0].cycles > globalCycles) {
    target = min(events[0].cycles, globalCycles + Q);
    if (!arm9.halted) arm9.runSlice(target);
    target = min(events[0].cycles, globalCycles + Q);       // recomputed: the ARM9 may have scheduled a task
    if (!arm7.halted) arm7.runSlice(target);
    globalCycles = min(arm9.cycles, arm7.cycles);           // a halted CPU has cycles = 0xFFFFFFFF and is ignored
}
```
`runSlice(target)`: repeat { execute one guest instruction (interpreter) or one block (JIT); }, stop when `cpu.cycles >= target` or `cpu.cycles >= events[0].cycles` or the CPU halts.
**The stop test `events[0].cycles` is evaluated after every interpreted instruction and after every slow-path call inside a block (2.6), in B and in J alike**, so a store that schedules an earlier
task ends the slice at the same instruction in both. With Q = 1 the loop equals A (this is test T-A, 3.2).
Each CPU has its own target (`target - cpu.cycles` is its budget), so a CPU that is ahead gets no free slice. A CPU that wakes (`cycles = 0`) is clamped to `cycles = globalCycles`.
Time base inside a slice: a slow-path stub for the instruction that has consumed `k` units publishes `cpu.cycles = sliceBase + k` and `core->globalCycles = max(globalCycles, cpu.cycles)` before the call, so `schedule()` and
cycle-derived register reads see the position of that instruction. INFERENCE that this is exact enough for timers and the scanline counter; 3.2 measures it.
ARM7 units: `jitCost(opcode, arm7)` returns the interpreter's cost already doubled for the ARM7 (`runOpcode() << 1`); r11 and `target` are in global units. A block's cost is capped at Q
(a block ends when the accumulated cost would exceed Q), so every block can pass its head check on a fresh slice.
Cross-CPU visibility: stores of one CPU become visible to the other at its next slice, up to Q units late (INFERENCE for IPC FIFO and busy-wait handshakes; measured by 3.3). Q starts at 256 (CHOICE).

### 2.2 Blocks, dispatcher, opcode classes
A block is a straight run of ARM-state guest instructions from an address, ending at the first of: any branch (taken or not), a write to R15, an untranslated instruction, a page boundary, 64 instructions,
or the cost cap. Key: (address, CPU); value: host entry, cost, instruction count, page.
If the CPU is in Thumb state `runSlice` interprets single instructions (`runOpcode()`) until the target or until ARM state returns (M2 adds Thumb blocks).

Instruction classes per milestone (everything else is interpreted):
- M1b: AND EOR SUB RSB ADD ADC SBC RSC TST TEQ CMP CMN ORR MOV BIC MVN (all nine shifter forms, including register-specified shifts, S forms that do not write PC), MUL, MLA, UMULL, UMLAL, SMULL, SMLAL,
  B, BL, conditions on all of them. UMULL/UMLAL/SMULL/SMLAL read four registers; when more than three of them are spilled guest registers (r9-r12, sp, lr) the instruction is interpreted
  (only three scratch registers exist). Non-S data-processing with Rd = R15 (`mov pc, lr`, `add pc, ...`): the value is computed into s1, the block exits to the dispatcher with target s1 & ~3 (no interworking on these).
- M1c: LDR STR LDRB STRB LDRH STRH LDRSB LDRSH with immediate or register offsets, pre/post indexing and writeback, Rd and Rn not R15 (LDR with Rd = R15 stays interpreted: ARM9 bit-0 interworking and the cost 5).
- M1d: LDM, STM (no R15, no `^`), LDRD, STRD, CLZ, SMULxy, SMULWy, SMLALxy (no Q effect; they exist on the ARMv6K host). 
- Interpreted in M1 and never translated here: CP15 `mcr/mrc`, SWI, MSR/MRS, SWP, coprocessor, undefined, BX, BLX (both forms), LDR with Rd = R15, `ldm/stm` with R15 or `^`, S forms writing PC, condition 0xF,
  and the Q-setting operations QADD QSUB QDADD QDSUB SMLAxy SMLAWy (the host Q flag is not the guest Q flag).
Fallback for one instruction: write the state back, set R15 to the instruction address, `flushPipeline()`, call `runOpcode()` (condition evaluation, PC increment and pipeline are the interpreter's own); the same path is the reference in tests.
Forward progress: if the remaining budget is smaller than the cost of the next block, `runSlice` interprets single instructions until the stop test fires.
Pipeline difference (excluded case): the interpreter executes the two instruction words it already prefetched even if a store changes them; JIT exits and fallbacks refetch after `flushPipeline()`. They differ only when any writer (a store, a DMA transfer, the other CPU) modifies one of the
next two instruction words at the resume point. This case is excluded from the equality criteria; the tests of 3.4 (self-modifying, DMA, mirror) keep every write at least 3 instructions beyond the next instruction to execute (in guest instruction count, not time). The self-modifying ROM contains both cases: a store into the page of the running block that changes an instruction 3 or more ahead inside the same block (exercises the in-block exit of 2.6), and a store into another block.

### 2.3 Registers and flags
| host | use |
|---|---|
| r0-r8 | guest r0-r8 |
| r9, r12, lr | scratch s1, s2, s3 |
| r10 | `JitCtx*` of the running CPU |
| r11 | remaining budget (signed, global units) |
| sp | host stack, untouched |
Guest r9-r12, sp, lr live in `JitCtx::reg[16]` (flat copy for the current mode), used through scratch registers; PC is a translation-time constant (address + 8). Entry from the dispatcher: copy `*registers[i]` into `JitCtx::reg`,
load r0-r8 and the host flags from the guest CPSR. Exit: store r0-r8, merge NZCV into the guest CPSR, copy `JitCtx::reg` back, set R15, `flushPipeline()`. Chained jumps do none of that.
Flags: guest NZCV live in the host flags during and across blocks (live-out at every exit and chained jump). A host instruction emitted between a guest flag definition and its last consumer must not change the host flags unless
bracketed (`mrs s, cpsr` ... `msr cpsr_f, s`). Liveness per block: a flag is live-in at the head unless the first guest instruction that reads any flag is preceded by an instruction that defines all of N, Z, C, V;
exits are conservatively live. Flag-clobbering sequences (budget check, page check, slow-path calls) come in two forms: bare when the flags are dead, bracketed when live.

### 2.4 Memory access
`JitCtx` holds `readMap`, `writeMap` (the 4 MB tables of this CPU), the guest registers, the exit flag. Aligned word load (three scratch registers):
```
  add   s1, rn, #off            ; or rn + rm shifted
  tst   s1, #3 ; bne slow       ; unaligned: the slow path performs the interpreter's rotate
  ldr   s2, [r10, #READMAP]
  mov   s3, s1, lsr #12
  ldr   s2, [s2, s3, lsl #2]    ; page pointer
  cmp   s2, #0 ; beq slow       ; MMIO, unmapped or code-protected page
  mov   s3, s1, lsl #20
  mov   s3, s3, lsr #20         ; offset in page (0xFFC and 0xFFF are not ARM immediates)
  ldr   rd, [s2, s3]
```
11 host instructions plus the flag bracket when needed (INFERENCE, to be measured in M1c). A store with a spilled source loads it into s1 after the address is no longer needed. Halfword accesses test bit 0, byte accesses do not.
Slow path: `bl stub_{ld,st}{8,16,32}`; the hand-written stub saves r0-r3, r12, lr and the flags in `JitCtx`, publishes the time base (2.1), calls `Memory::read/write<T>(arm7, address, value)`, reloads registers and flags,
returns a read result in s1. Exit protocol: the call site is `bl stub ; b exit_i`; the stub returns to `lr + 4` (skipping the `b`) when execution continues and to `lr` when the block must be left, so the normal path costs no test.
`exit_i` is a short per-site trampoline: it loads the guest address of the next instruction and the refund (2.5) and jumps to the shared exit.

### 2.5 Cycle accounting
A block subtracts its static cost at its head (`sub r11, r11, #cost`; `cmp`/`bmi` or `subs`/`bmi` when flags are dead; bracketed when live-in); taken-branch and flush costs are added on the taken path. All costs come from
`jitCost()`, tested against `runOpcode()` (doubled for the ARM7) for every opcode class. A conditional non-branch instruction costs 1 when its condition fails; the translator emits
`add{inverse cond} r11, r11, #(cost-1)` after it (no flag change). A block exit before the end adds back the cost of the unexecuted instructions (a constant per exit site).

### 2.6 Events that appear inside a block
Only the slow path can schedule anything (a null map entry is the only way into a device; INFERENCE, checked by the audit in 2.7). After every slow-path access the stub returns to `lr` (leave the block after this
instruction) when any of: `events[0].cycles` is at or before the position of the next instruction; `halted != 0`; the translation cache was flushed or the running block's page was invalidated; an interrupt would be taken now
(`ime && (ie & irf) && !(cpsr & BIT(7))`). The scheduler then runs the due tasks before the next instruction, as in B.

### 2.7 Invalidation, aliases, map changes
- A 4 KB guest page that holds translated code is protected by nulling every write-map entry (`9A`, `9B`, `7`) that reaches the same backing page, not only the translated entry (mirrors; the ARM9 and ARM7 view the same memory
  through different maps). `updateMap9/updateMap7` already enumerate the mappings; they also record per backing page the (map, guest page) list (`aliasTable`). UNVERIFIED: its cost; gate G2.
- A store reaching `writeFallback` for a protected backing page discards all blocks on that page, restores the entries, then stores; the stub reports "cache changed" (2.6) when the running block is on that page.
- Mixed code and data: after 8 invalidations of one page within 60 guest frames (the GPU frame counter, deterministic) the page becomes interpret-only; counter `jitInterpretOnlyPages` is logged.
- `updateMap9`, `updateMap7`, save-state load and core reset flush the whole cache. If gate G2 fails the cheaper design is a generation counter per map change plus a per-block check of the recorded backing pointer at dispatcher entry (chained
  jumps are unlinked on a generation change).
- Writers that bypass the maps (cartridge loader into RAM, direct `ram[]`/`wram[]` writes in `memory.cpp`, `cartridge.cpp`, `dma.cpp`) are audited and routed through `Memory::notifyWrite(address, size)`; the audit list is part of M1c.

### 2.8 Code buffer and linking
One bump-allocated RWX region (CHOICE: 32 MB in Azahar, 8 MB on the console; INFERENCE that this suffices for the tests, checked by a counter). Code is never rewritten in place: chaining uses link slots in a data table
(`ldr pc, [pc, #slot]`), so linking changes data only. When the buffer is full the whole cache is dropped, Luma's `svcInvalidateEntireInstructionCache` (0x94) is called once and the allocator restarts at the start of the buffer (G1 method 4,
PASS on the console). Every new block is written at a never-used address since the last wrap; a dropped block's space is not reused before the wrap. Azahar's translation cache does not follow a wrap, so in Azahar
a wrap fails the test (tests there use a buffer large enough not to wrap).

## 3. Verification
3.1 Opcode tests (console and Azahar): per translated class, random operands, flags and conditions; JIT block against `runOpcode()` from the same state (registers, flags, memory); `jitCost()` against `runOpcode()`. Mutation check: flip a condition
code or a shift type in the translator, the test must fail.
3.2 Exactness references. T-A: B(1) equals A on frames 1..600 (CRC of both screens and the state trace) - this validates the slice loop itself (M1a). T-J: J(Q) equals B(Q) with the same Q (registers and cycles of both CPUs at every scheduler event,
CRC of main RAM, WRAM and VRAM at every frame end, for frames 1..600). Primary method: record the trace of B(Q) to a file (per event a 64-bit hash of R0-R15, CPSR and cycles of both CPUs; per frame the RAM CRCs; 10 MB per ROM or more (INFERENCE, section 4)) and compare J(Q)'s run
against it; the first difference prints the block address and the guest instruction. A two-core lock step is optional (UNVERIFIED: memory). 3.3 Quantum effect, reported only: B(Q) against A for Q = 64..1024, frame CRCs and first difference.
3.4 Self-modifying code (distance >= 3 instructions), DMA into running code, a write through a main-RAM mirror, and a code-and-data page: four libnds ROMs; expected: J equals B; for the last, `jitInterpretOnlyPages == 1` after 60 guest frames.
3.5 Console: frame CRCs against B(Q) and A (reported) for `helloworld`, a libnds 3D example, SM64DS and NSMB; the per-second log (loops, frames, picture changes, core/upload/draw ms, plus `jitUnits` executed in JIT code and the time spent in `runSlice`) is the speed instrument.

## 4. Gates and milestones
- G0 (profile, before any JIT work): time the calls of CPU interpretation, 2D engines, 3D renderer and SPU per frame in a profile build. Let T_other be the non-CPU time per frame: 2D engines, 3D renderer, SPU, plus the texture upload and the drawing and vsync wait that the log reports. If T_other > 40 ms the route is stopped and reported;
  otherwise the JIT needs a CPU time per frame below 50 ms - T_other for the 20 fps acceptance.
- G1 (instruction cache): console test with blocks of 4, 16 and 64 words, 10^6 iterations, each iteration overwriting the block with different constant-returning code at the same address and running it; also a buffer wrap. Pass: every result
  correct. If it fails, in this order: (1) `svcFlushProcessDataCache` plus a repeated `PROT` call per new block; (2) Luma3DS's own SVCs `svcInvalidateInstructionCacheRange` (0x93) and `svcInvalidateEntireInstructionCache` (0x94), which `k11_extension/source/svc.c` installs in its SVC table (FACT, read in the Luma3DS tree; whether a homebrew process may call them is UNVERIFIED, they were not tried); repeat the test. If none passes the JIT stops. svcBackdoor is not used (it crashed twice in four runs, EQ-8c).
  G1 result (FACT, console, `jit-3ds-g1` v1 and v2, 2026-11-30): data-cache flush only: FAIL (16 and 64 words: 996,090 of 10^6 results came from the old code; 4 words: 0 wrong, not relied on);
  flush + repeated `PROT`: FAIL (74,103 and 99,606 of 10^5 wrong); svc 0x93 on a user address: kernel data abort with an instruction-cache maintenance fault (FSR 0x804, FAR = block address), never used;
  svc 0x94 after every rewrite at one address: PASS (3 x 10^5, 0 wrong); fresh address per block in a 64-slot ring with svc 0x94 once per wrap: PASS (3 x 10^6, 0 wrong); the same ring without svc 0x94:
  FAIL (11,615 wrong), so the wrap invalidation is required. svc 0x94 costs 3,298 ticks (about 12 us) per call. Consequence: section 2.8 policy (fresh addresses, svc 0x94 per wrap); G1 passes.
  Correction from the first JIT run on the console (M1a, 2026-11-30): with blocks packed back to back, the console stopped with an undefined-instruction exception at the second word of the second block.
  Blocks share 32-byte cache lines and the CPU fetches past the end of a block, so a line can be cached before the next block is written into it (the G1 slots were 1 KB apart). Policy since then:
  svc 0x94 after every newly written block and once after the buffer is set up (about 12 us per block; compiles are rare after start-up). With it, J(256) on the console equals B(256) on the PC for 600 frames of SM64DS.
- G2 (map updates): count `updateMap9`, `updateMap7`, VRAMCNT and WRAMCNT writes per frame on SM64DS and NSMB for frames 1..600. Pass: at most 50 per frame on average; otherwise the generation-counter design of 2.7 replaces the whole flush.

| step | content | exit criterion |
|---|---|---|
| M1a | RWX buffer, cache, dispatcher, slice loop with all instructions interpreted, counters, G0, G1, G2 | T-A passes: B(1) equals A (frames 1..600) for `helloworld` and SM64DS on the PC and the console |

M1a measurements (FACT, 2026-11-30). T-A: B(1) equals A for 600 frames of SM64DS on the PC, and the console B(1) trace equals the PC A trace for all 600 frames when the app passes no input to the
core (`input=0` in `sdmc:/noods/options.txt`); with input passed, a touch on the console made the run diverge at frame 281, which is expected (input reaches the core at host-loop boundaries).
The RTC can be fixed with `rtc=<unix time>` (`RTC=` in the PC bench); two fixed times one hour apart gave equal traces. Azahar with the same 3DSX equals the PC trace for 366 frames.
G0 (SM64DS start and title, console): 2D 4.8 to 21.8 ms, SPU 0.4 ms, 3D and GX below 0.1 ms per frame, against 105 to 130 ms per frame in the core: the CPUs dominate, G0 passes; 2D (up to 22 ms) must be
reduced later for 20 fps. G2: at most 62 `updateMap9` and 30 `updateMap7` calls per second at 6 to 8 frames per second (about 10 per frame), below the 50 per frame threshold: G2 passes.
M1a scaffolding (FACT, 2026-11-30): `src/core/arm/jit.cpp` (8 MB code buffer, two-way block cache of 2 x 16384 entries per CPU with Fibonacci hashing, dispatcher in `runSlice` for `Settings::jit = 2`, counters). Every
instruction of an M1a block calls `Interpreter::jitStep` (the slice-loop body); a block ends after 64 instructions, at the page end or after the first instruction that may change the control flow. T-J: J(Q) equals
B(Q) for 600 frames of SM64DS and NSMB at Q = 1 and Q = 256 on the PC (portable form), for 337 (Q = 1) and 356 (Q = 256) frames in Azahar (generated code) and for 600 frames at Q = 256 on the console.
Console speed of this form: 5.7 frames per second at the SM64DS title (core 160 ms per frame), slower than the interpreter (105 to 130 ms) as expected for call-only blocks. M1a is complete.

M1b (FACT, console and Azahar, 2026-11-30). Translated (ARM9 only; ARM7 stays interpreted until M1e): data processing with all shifter forms except RSCS, MUL, MLA, UMULL, UMLAL, SMULL, SMLAL (with S), B and BL;
not translated: any use of R15, more than three of r9-r14, RdHi = RdLo, condition 0xF. A block is the longest translatable run (at most 64, ending after a branch); it runs only when the slice budget is at least
its maximum cost (else the rest of the slice is interpreted), and a block ending in a branch to its own start loops inside the generated code while executed cost plus maximum cost fits the budget
(bracketed compare). An address whose first instruction is not translatable is interpreted up to the next change of the control flow and gets no table entry; blocks below 16 units that are not loop
bodies or tails are interpreted (a call costs about 0.5 us, interpreting about 0.03 us per unit). Findings: the interpreter's RSCS ORs the old C and V into the new ones (kept interpreted, the reference
is not changed); the single-CPU run functions bypassed the slice loop (`runCoreSingleSliced` added; T-A passes on SM64DS, NSMB and busyrom, 600 frames each).
3.1: 100,000 random cases on the console (50,000 in Azahar), 0 mismatches; both mutations (condition flip, shift-type flip) detected; loop test (runSlice with the interpreter against the JIT on a random
self-loop and budget) 10,000 cases, 0 mismatches. T-J on the console: SM64DS J(256) = B(256) for 600 frames, busyrom J(256) = B(256) and J(4096) = B(4096) for 600 frames.
Speed gate: busyrom at Q = 4096, 107.4 M units per second of ARM9 `runSlice` time (timer included; one timer read costs 70 ticks): PASS. Raw speed of the busyrom block alone 326 M units/s.
At Q = 256 the same figure was 37.8 M before the exit and dispatch reductions (not re-measured); Q is chosen in M1e. SM64DS at its title: 5.3 frames per second with the JIT (interpreter 5.7, slice loop 5.5):
its ARM blocks average 3.5 units, so loads and stores (M1c) and chaining are needed before games gain. M1b is complete.

M1c (FACT, Azahar, 2026-11-30). Translated in addition: LDR, STR, LDRB, STRB (immediate, register with immediate shift; pre and post indexing, writeback), LDRH, STRH, LDRSB, LDRSH (immediate,
register); not: Rd, Rn or Rm = R15, Rd = Rn with writeback, LDRT/STRT, LDRD/STRD, SWP. The access follows 2.4 with these choices: the page pointer comes from `readMap9A`/`writeMap9A` (the maps the
interpreter uses for ARM9 data accesses), the null test is bracketed by `mrs`/`msr` with the flags in s3, the offset is aligned like `Memory::read/write<T>` (0xFFC, 0xFFE, 0xFFF) and a word load is
rotated by 8 x (address & 3) like the interpreter. A null pointer leaves the block before the instruction (flags restored, prepaid costs refunded, `slow` set) and the dispatcher interprets from there
to the next change of the control flow; there is no slow-path call (this replaces the stub protocol of 2.4 for M1c: every device access is the interpreter's own, so 2.6 holds trivially).
Protection (2.7, implemented in `Memory`): protectable backing pages are main RAM (4 MB, NDS mode), shared WRAM, ITCM and ARM7 WRAM; the ARM9 BIOS is never written; other memories are not translated.
Protecting a page nulls every entry of `writeMap9A`, `writeMap9B` and `writeMap7` in 0x00000000-0x03FFFFFF that points to it; `updateMap9/updateMap7` null new entries of protected pages; a write that
finds no write pointer while its read pointer is a protected page (any CPU, DMA, any mirror) restores the entries (ITCM only where writable), bumps the page version and writes. A block records its page
pointer and version and is stale when `readMap9A` or the version differs (so map changes need no flush); after 8 stale blocks a page is interpreted. Save-state load bumps every version and drops all protection.
Audit of writers that bypass the maps (2.7): `ram`, `wram`, `instrTcm`, `wram7` are private to `Memory`; inside `memory.cpp` only `loadState` writes them directly (handled above); the BIOS loaders write
`bios9`/`bios7` before any block exists; no other core file writes these arrays (`memcpy`/`memset` users are the ROM, save, firmware, AES and SPU buffers). DSi mode is not translated.
3.1 with loads and stores: 30,000 cases in Azahar (7,737 transfers: data window, unmapped addresses for the slow exit, stores into a protected page), 0 mismatches; mutations detected.
3.4: one ROM (`tools/jittests`) instead of four, with the four cases each in its own page as a loop: a store rewriting an instruction four words ahead in the running loop block, DMA into a loop body,
a write through the main RAM mirror (+4 MB), and a loop updating a counter in its own page. J(256) equals B(256) (B(1) equals A on the PC) for 254 frames in Azahar; 27 stale blocks, 3 pages interpreted.
T-J in Azahar for 600 frames: `helloworld`, the libnds `Textured_Cube` example and (352 frames) SM64DS. On the console (automated through InputRedirection and the netloader):
3.1 100,000 cases, 0 mismatches; T-J for jittests (507 frames), Textured_Cube, helloworld and SM64DS (600 frames each). M1c is complete.

M1d (FACT, 2026-11-30). Translated in addition: LDM/STM (no R15, no `^`, no writeback with Rn in the list; one page check for the whole range, the interpreter handles a range that crosses a page),
LDRD/STRD (offset form, even Rd up to r12, two words at the address and the address + 4 as the interpreter reads them), CLZ, SMULxy, SMULWy, SMLALxy (not SMLAxy, SMLAWy: Q). After an untranslatable
instruction or a slow exit the dispatcher interprets until the next change of the control flow or the first translatable instruction. 3.1: 100,000 cases on the console (10,450 LDM/STM, 3,496 LDRD/STRD,
10,547 DSP multiplies and CLZ), 0 mismatches, mutations detected. T-J: Azahar SM64DS 356, NSMB 525, jittests 221, Textured_Cube 585 frames; console SM64DS and NSMB 600 frames each. M1d is complete.
Measured with this build (console): the ARM9 of SM64DS and NSMB runs ARM code only (THUMB below 1,000 instructions per second), so M2 brings little for them. The frame rate did not change (SM64DS 5.0
to 5.3, NSMB 4.7 frames per second) because the CPUs are not the bottleneck: in the SM64DS demo scene a frame costs 101 ms of software 3D rendering, 29.5 ms of 2D rendering and about 30 ms in both CPUs'
slices (`sliceprof=1`). The next speed work is the 3D renderer on the PICA200 and the 2D compositing, not M1e or M2.
| M1b | M1b classes of 2.2, cost table, entry/exit, flag rules | 3.1 passes with the mutation check; on `busyrom.nds` (ARM9 loop; the libnds ARM7 idles in `swiWaitForVBlank`) JIT code executes at least 100 M units per second of `runSlice` time (`jitUnits` / ticks, 3x the 33.5 M needed) |
| M1c | M1c classes, inline map check, stub and exit protocol, protection, aliases, invalidation, audit | 3.4 passes; T-J for `helloworld` and the libnds 3D example for frames 1..600 in Azahar; audit list committed |
| M1d | M1d classes | T-J for SM64DS and NSMB frames 1..600 in Azahar; console frame CRCs equal B(256); fps of SM64DS reported (ARM7 still interpreted) |
| M1e | ARM7 translated | T-J holds for both CPUs; Q = the largest of {64, 128, 256, 512, 1024} whose B(Q) frame CRCs equal A's on `helloworld`, the 3D example, SM64DS and NSMB for frames 1..600 (64 if none); T-J is re-run at that Q |
| M2 | Thumb | separate note |
M1 is accepted when SM64DS at its title screen runs at 20 real frames per second or more on the console with CRCs equal to B(Q) (secondary target: 60). The route is stopped, with numbers, if M1b's 100 M units/s is not met, if G0 or G1 stops it, or if after M1e SM64DS at its title screen is below 20 real frames per second (measured: Q chosen in M1e, 60 s after the title appears, mean of the per-second log values, `Settings::jit = 1`). G2 has no stop condition: its failure selects the generation-counter design. M1d reports the same measurement at Q = 256 without a stop rule.

CHOICE values in this document (all to be tuned or revisited by data): Q = 256, the 64-instruction block limit, the buffer sizes, 8 invalidations in 60 frames for interpret-only pages, 50 map updates per frame for G2, 40 ms for the G0 stop,
100 M units per second for M1b, 20 fps for acceptance. The trace size (section 3.2) is INFERENCE: at least two scanline events per line x 263 lines x 600 frames x 8 bytes = 2.5 MB plus timer, SPU, DMA and interrupt events; expect 10 MB per ROM or more.

## 5. Risks
- The pipeline and `pcData` are rebuilt through `flushPipeline()` at every exit and fallback; a path that forgets it corrupts execution silently (T-J exists for this).
- ARM9/ARM7 interleaving; flag rules (2.3); Thumb deferred (speed for whole games is not justified before M2; much library and ARM7 code is Thumb, INFERENCE); Luma3DS and the Homebrew Launcher are required (EQ-8c).

## 6. Not decided here
Block-local register allocation (fewer spills of guest r9-r12), the Thumb translator, the PICA 3D and 2D output.

## 7. Review log
Review 3: 6 defects, fixed in revision 4: four-register long multiplies, the fps stop moved after M1e with measurement conditions and G2 without a stop condition, the pipeline exclusion for any writer, Luma's instruction-cache SVCs as G1 fallbacks (read in the Luma3DS tree),
T_other includes upload and draw, CHOICE labels and the trace size.
Review 1 (Fable 5.2 via `claude-review`): 31 defects, fixed in revision 2. Review 2: 11 defects, fixed here: the stop test shared by interpreted and JIT paths (2.1), ARM7 units and the cost cap (2.1), the pipeline difference excluded (2.2), writes to R15
enumerated (2.2), per-milestone opcode lists (2.2), named references A, B(Q), J(Q), T-A, T-J (2.1, 3.2, 4), Q selection with candidates and ROMs (M1e), one acceptance target and one stop threshold (G0, 4), testable G1/G2 with thresholds and consequences, the
M1b speed metric on JIT-executed units, deterministic interpret-only rule, trace-file method as primary, labels for sizes and the unused "6" figure removed.
