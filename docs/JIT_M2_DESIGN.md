# NooDS-3DS: ARM9/ARM7 JIT, milestone M2 design (revision 7)

Status: proposal. Labels as in `JIT_M1_DESIGN.md`: FACT = read in this tree or measured; INFERENCE = derived, not measured; CHOICE = a
parameter picked here. Scope: make `jit=2` faster than `jit=0` on the console while keeping J(Q) = B(Q) (M1 section 3.2). Sections 3
and 4 design and verify M2a-M2c, section 5 M1e (ARM7 translation); M2d (superblocks) and M2t (Thumb) are outlined in section 6;
section 7 is the review log; section 8 measures where `jit=2` loses time (2026-12-14).

## 1. Facts

Measured on the console (FACT, 2026-12-02, build 6ea7445 = after designs 12h-12j, SM64DS gameplay state and the dark part of the
SM64DS transition, `speed.sh`):

| mode | SM64DS state | transition, dark core time |
|---|---|---|
| `jit=0` (A) | 16.43 loops/s | 100.5 ms per loop |
| `jit=1` (B(256), slice loop, all interpreted) | 15.92 | 106.7 |
| `jit=2` (J(256)) | 12.46 | 126.2 |
| `jit=2 q=4096` | 12.69 | 126.8 |

`jit=2`, SM64DS state, per second (`sliceprof=1`; the dispatch counter split by a measurement build): ARM9 slice time 349 ms, ARM7
86 ms; block entries (`execute`) 42,461 with 470,155 translated units; dispatches to an address whose first instruction is
untranslatable 25,889; dispatches to a table entry without code (a block below `minCost` = 16 units that is not a loop tail) 82,448;
blocks skipped for budget 4,062; slow exits 3,411; compiles 102; table conflicts 179; stale blocks 0; ARM9 instructions interpreted
by `runSlice` 762,625 ARM and 1,758 Thumb; ARM7 instructions interpreted 314,863. Every interpreted instruction costs at least one
unit, so translated code executes at most 470,155 / (470,155 + 762,625) = 38 % of the ARM9 units (INFERENCE from FACTs).

Dynamic instruction mix (FACT, PC bench, `jit=0`, every executed ARM9 instruction classified with `Jit::classify`, 300 frames):
- SM64DS state: 26.8 M ARM9 instructions, Thumb 0.2 %; of the ARM-state ones 92.0 % are translatable one by one. The untranslatable
  ones, in % of ARM-state instructions: literal loads and stores (`ldr rd, [pc, #imm]`) 3.27, `bx lr` 3.12, `blx reg` 0.41, MCR/MRC
  0.34, `bx reg` (not lr) 0.27, MSR 0.24, MRS 0.24, data processing writing R15 0.04, all others below 0.03 each.
- SM64DS transition: 41.2 M ARM9 instructions, Thumb 0.0 %, 95.7 % translatable (`bx lr` 1.64, literal 1.59, MCR/MRC 0.36, others
  below 0.25).
- Pokemon B2 scene: 40.2 M ARM9 instructions, Thumb 49.9 % (M2t).
- The ARM9 time of the transition is dominated by two loops: a 15-instruction decompression loop (about 18 % of ARM9
  instructions, all translatable) and a cartridge data polling loop (about 5 %, reads `ROMCTRL` and the data port: slow path).

Read in the source (FACT, `jit.cpp`, `interpreter.cpp`, `memory.cpp`):
- `Jit::lookup` gives an address whose first instruction is untranslatable no table entry: every visit repeats the hash probe, the
  map read and `classify` (it returns before `jitPageIndex`). The comment there records why: such entries in the two-way table
  evicted real blocks in SM64DS (about 1,300 recompiles per second). A short block gets an entry without code and is interpreted
  on each visit (`stats.interp` counted both cases until the measurement build split them).
- In `runSlice` mode 3 (after such an address or a slow exit) every interpreted instruction calls `Jit::classify(pipeline[0])`, and
  every interpreted instruction updates `Jit::stats.interpArm/interpThumb`.
- A block ends after any branch (taken or not). Only the 42,461 block entries per second go through `Jit::execute`: copy of the
  block's named guest registers (`regMask`) into `JitCtx`, the call (prologue `push {r4-r11, lr}`, `ldm` of r0-r8, flags in;
  epilogue the reverse), copy out, merge of CPSR bits 31-28, cycle update, pipeline refill. The other 108,337 dispatches end in
  `lookup` and return to the interpreter.
- Translated loads and stores use `readMap9A/writeMap9A`; a null entry leaves the block before the instruction (`slow`).
- Page versions change only in `Memory::jitUnprotect` (a write that hits a protected page; it returns at once for an unprotected
  page) and in save-state loading; `readMap9A` changes only inside `updateMap9` (`mapPage9`, `fastVram9`, `checkVram9`).
- `Jit::flushAll` bumps the generation and restarts the 8 MB buffer at 0; `translate` calls it when the buffer is full. Each newly
  written block costs one `svc 0x94` (about 12 us, M1 G1); data in the code buffer that is only read by `ldr` needs no cache
  maintenance (M1 2.8).
- Interpreter semantics used below: `blxReg` reads Rm, then sets R14 = address + 4; ARM9 `ldr` (word) and `ldm` with R15 interwork on
  bit 0 (`ldrb` to R15 also does, LDRH/LDRSB/LDRSH do not); data processing with Rd = R15 does not interwork; `msrRc`/`msrIc` with the
  f field write CPSR bits 31-24 (including Q); `mrsRc` returns the whole CPSR; MRS costs 2 on the ARM9, MSR 1.

INFERENCE from these: the limits are the short blocks (82,448 interpreted dispatches per second: a call costs more than
interpreting them), the blocks cut at every branch and every untranslatable instruction, and the repeated miss path of untranslatable
addresses; the translated fraction one by one (92 %) is not the limit.

## 2. Targets
- M2a: `jit=2` at least as fast as `jit=1` on the SM64DS state and the transition (removes the dispatcher's own losses).
- M2c: `jit=2` faster than `jit=0` by at least 15 % on the SM64DS state (CHOICE).
- Always: J(Q) = B(Q) as in M1 3.2 (the console trace of `jit=2` equals the PC trace of B(Q) = `jit=1` at the same Q).

## 3. Design

### 3.1 M2a: dispatcher
- D1 Negative table: a separate direct-mapped table per CPU (CHOICE: 4,096 entries, indexed by bits 2-13 of the address) of
  (address, page pointer, first instruction word). A lookup miss whose first instruction is untranslatable, whose page is not
  protectable or interpret-only stores an entry there; the block table is not touched. A hit needs the same `readMap9A` page pointer
  and the same word at the address (one load, no `classify`), else the entry is ignored and the normal miss path runs. So code
  loaded over such an address (a different word) is looked at again. `run` returns `RUN_UNTRANSLATABLE` on a hit.
- D2 Mode 3 of `runSlice` ends at the next change of the control flow only (`regs[15] != expect` or Thumb), as mode 1 does; the
  per-instruction `classify` is removed. Interpreting is B(Q)'s own loop body, so B(Q) semantics are unchanged.
- D3 The per-instruction `Jit::stats.interpArm/interpThumb` updates in `runSlice` are replaced by one update per slice from an
  instruction count kept in a local variable.

### 3.2 M2b: coverage (ARM9; the ARM7 stays interpreted until M1e)
- C1 Literal loads: LDR, LDRB, LDRH, LDRSB, LDRSH with Rn = R15, an immediate offset, no writeback, Rd != R15: the address
  `a + 8 + off` is a translation-time constant and goes through the normal translated access (M1 2.4: page check, slow exit on a
  null entry). Stores with Rn = R15 stay untranslated.
- C2 Indirect exits, each ending the block with a computed next address in `JitCtx::next` and a new `JitCtx::thumb` (0 or 1);
  `Jit::execute` sets CPSR bit 5 from `thumb` before the pipeline refill (`flushPipeline` for Thumb):
  - `bx rm` (Rm != R15): next = Rm & ~1, thumb = Rm & 1; cost 3.
  - `blx rm` (Rm != R15): read Rm, then R14 = a + 4, then next and thumb as for `bx`; cost 3.
  - data processing without S, Rd = R15 (`mov pc, lr`, `add pc, ...`): next = result & ~3, thumb = 0 (no interworking); cost 3, plus 1
    for a register-specified shift (the interpreter's wrapper).
  - `ldr pc, [rn, #off]` and `ldr pc, [rn, rm, shift]` (word only, Rn != R15, no writeback of Rn = R15): ARM9 interworking, next =
    value & ~1, thumb = value & 1; cost 5. LDRB to R15 stays untranslated.
  - `ldm rn{!}, {..., pc}` without `^`: the list loaded as in M1d, then R15 from the last word with ARM9 interworking; cost as
    `runOpcode` returns it for that instruction (from `jitCost`, tested in V1).
  `bx`/`blx` with Rm = R15 stay untranslated. All costs come from `jitCost()` and are tested against `runOpcode()` in V1. An ARM
  target keeps bit 1 in `next`; the refill in `execute` masks it with ~3 as `flushPipeline` does in ARM state.
- C3 MRS and MSR on the CPSR: `JitCtx` gets `cpsrLow` (guest CPSR bits 27-0), set by `execute` before the call and merged back
  (bits 27-24 only; the others cannot change inside a block) after it. `mrs rd, cpsr` (Rd != R15): Rd = `cpsrLow` OR the host NZCV;
  cost 2. `msr cpsr_f, rm` and `msr cpsr_f, #imm` (field mask exactly `f`, Rm != R15): bits 31-28 to the host flags, bits 27-24 to
  `cpsrLow`; cost 1. MRS of the SPSR, MSR with any other field and all SPSR writes stay interpreted.

### 3.3 M2c: linking
- L0 Registers: with M2c `Jit::execute` copies r0-r14 into `JitCtx` and back for every block (15 words each way), so every block of a
  chain sees and leaves the current guest registers in `JitCtx` and the host r0-r8; `regMask` is no longer used for the copy.
- L1 Slots: every exit with a static target (the taken branch of B/BL, the fall-through) ends, after the epilogue's register, flag
  and cost stores, in: `ldr s2, =slot`, `str s2, [JitCtx::lastSlot]`, `ldr pc, [s2]`. A block has two slots of three words at its
  start, before its code: the jump target (initially the block's return stub, `pop {r4-r11, pc}`), the guest target address and the
  exit value (the return stub address, kept for the link conditions and the unlinking). The words are only read by `ldr`, so writing
  them needs no instruction-cache maintenance (M1 2.8). Indirect exits (C2), slow exits, the self-loop budget failure (a slot to the
  block itself would link to its own link entry) and the link-entry budget failure leave with `lastSlot = 0`.
- L2 Link entry: a second entry of every block, after the slots and before the normal entry (which does the host `push`): a linked
  jump arrives with the host r0-r8 (the guest r0-r8, also stored), r10 and r11 (the units of the chain so far, also stored in
  `JitCtx::cost`) live. It compares `JitCtx::budget - r11` with its maximum cost; when the budget does not suffice it leaves through
  its own exit (`next` = its own address, `lastSlot = 0`, `cost` = r11, `pop`), so the dispatcher interprets the rest as B(Q) does;
  this exit does not store r0-r8 and the flags (the previous block stored them, and the compare has clobbered the host flags).
  Otherwise it counts the entry (`JitCtx::chained`), reloads the guest flags from `JitCtx` and runs the block. Because the slots and
  the link entry lie before the normal entry, the data cache is flushed from the block start.
- L3 Linking protocol: `execute` zeroes `lastSlot`, `thumb` and `slow` before the call. After a block returns, `run` links the slot
  `lastSlot` to block Y when all hold: `lastSlot != 0`; `!slow`; `next` equals the slot's guest target; the slot's jump word still
  holds its exit value (not yet linked); Y is a valid translated block of the same CPU at `next`; the generation did not change
  while Y was looked up or compiled. Then it writes Y's link entry into the jump word and appends the slot to the CPU's link list (so
  every list entry is a distinct linked slot).
- L4 Short targets: a static target that is a short block (below `minCost`, not a loop tail, translatable) is translated when a slot
  is about to be linked to it (the entry gets code); entry from the dispatcher keeps the `minCost` rule for unlinked use, so such a
  block runs as a call only as a link target (it is entered from the dispatcher only if it already has code). V3 reports the share
  of static exits that are linked.
- L5 Unlinking: every event that can make a linked target invalid restores the jump word of every slot in both CPUs' link lists to
  its exit value and empties the lists before the next block runs: a page version bump (`jitUnprotect`, save-state load), a
  protection restore, any `updateMap9` (since M1e: the ARM9 links; `updateMap7` the ARM7 links), a flush. `flushAll` unlinks and
empties the lists before it sets `used = 0`, so no list entry
  can point into reused buffer space. Each list entry keeps the slot's address and its exit value (also the slot's third word). The
unlink on every `updateMap9` is coarse (VRAM-range updates cannot hold blocks); V3's linked
  share shows whether a range filter is needed later. Capacity: 16,384 slots per CPU (CHOICE); a link that would exceed it first
unlinks everything
  and empties the list (blocks that are evicted from the table keep their code and slots, so the buffer, not the table, bounds the
  number of slots).
- L6 Stop conditions: translated instructions touch no device (a device access is a slow exit, which leaves the chain with
  `lastSlot = 0`), so no task can become due inside a chain; the link entry's budget check equals the dispatcher's rule and the
  limit is fixed during a chain, so a chain stops where B(Q) stops.

## 4. Verification
- V1 Opcode tests (M1 3.1, `jittest=N`) extended to C1-C3 with their costs (`jitCost()` against `runOpcode()`): C2 with Rm = R14 for
  `blx`, targets with bit 0 set and clear; C3 with operands that have bits 27-24 set. Loop test extended with a two-block loop whose
  blocks use disjoint registers (linked through L3) against `runSlice` with `jit=1`; C2 targets include one with bit 1 set and
  bit 0 clear. Mutations, each must fail V1: the condition flip
  and the shift-type flip (as before); a C2 exit ignoring bit 0; `blx` writing R14 before reading Rm; a link entry without the
budget check; L0 reverted to the `regMask` copy; the remap case of V2 (b) also checks mutation 7 of V4.
- V2 T-J: the console trace of `jit=2` equals the PC trace of `jit=1` at Q = 256 for 600 frames of SM64DS from boot, the SM64DS
  state, the transition state, NSMB, `tools/banktests` and `tools/jittests` extended by:
  (a) a linking block in a page that is never written (a loop tail: the target page lies below it), jumping into a short block in
      another page that `main` rewrites between calls;
  (c) a `bx lr` call loop and an `ldr pc` / `ldm {..., pc}` return with a Thumb target.
  (b) is a case of the V1 loop test instead of the ROM (revision 3): the default ARM7 of the toolchain (calico `ds7_maine`) keeps
  its code in shared WRAM (`.wram` at 0x037F8000, 39 KB), so a ROM cannot switch WRAMCNT. Every third loop-test case: X in main RAM
  (15 bodies on r1-r3, then `b W`, a translated block) links into W in a shared WRAM mirror away from the DTCM (0x03F00000; a ROM
  may place the DTCM at 0x03000000), which holds `add r5, r5, #1` in the half the ARM9 sees with WRAMCNT 1 and `add r5, r5, #2` in
  the other, then `subs r0, r0, #1`, `bne X`, `b .`; the slice runs with WRAMCNT 1, then with WRAMCNT 2, each part with a budget of
30-229 units (the first part runs X, cost 18, and links it to W; an iteration costs 23 units, so with at least 100 iterations both
parts run inside the loop), against `jit=1`.
  And one run of SM64DS from boot, 600 frames, with a 256 KB code buffer (CHOICE; option `jitbuf=`) so the buffer wraps with live
  links; the run must log at least one flush.
- V3 Speed on the console after each milestone: SM64DS state, transition, `sliceprof=1` counters including negative-table hits,
  compiles and table conflicts per second (not above today's 102 and 179 after M2a), and the linked share of static exits (M2c).
- V4 Mutations of L5, each must fail its check: 7, no unlink on `updateMap9` (the remap case of the V1 loop test); 8, no unlink on
  a version bump (V2 jittests (a)); 9, `flushAll` without unlink (the 256 KB buffer run).

Status of M2a (FACT, 2026-12-03, console): implemented as designed (`jit.h`, `jit.cpp`, `Interpreter::runSlice`, the counters in
`main_3ds.cpp`). V2: the console trace of `jit=2` matches the PC trace of `jit=1` (Q = 256) by CPU state (CPU hashes and cycles of
both CPUs) on every console line for SM64DS from boot (600 frames), NSMB from boot (600), `tools/banktests` (491 lines),
`tools/jittests` (321 lines, the M1c version without the M2 cases), the SM64DS state (302) and the Pokemon B2 state (290); the screen
CRCs differ as on every console run (PICA 3D and the threaded 2D against the PC). The transition state with its key script cannot be
compared with the PC (the console `jit=1` trace differs from the PC in the same way: the key input reaches the core at host-loop
boundaries); there the console traces of `jit=1` (323 lines) and `jit=2` (298 lines) are equal on the 298 common lines. V3 (SM64DS
state, seconds 10-38): compiles 101 and table conflicts 161 per
second against 112 and 193 of the previous build (two runs each); negative-table hits 29,336, short-block dispatches 76,030 per
second; `jit=2` 12.46 -> 13.02 loops/s, transition 126.2 -> 117.9 ms (q=4096: 110.5 ms); `jit=1` 16.14 loops/s, 102.1 ms. The M2a
target (`jit=2` at least as fast as `jit=1`) is not met. PMU per loop on the SM64DS state, `jit=1` against `jit=2`: cycles 42.9 M
-> 50.6 M, instructions 19.9 M -> 22.6 M, instruction-cache misses 0.175 M -> 0.238 M, mispredicted branches 0.129 M -> 0.155 M.
In seconds of equal frame count, block runs fell from about 49,400 to 42,300 and translated units from about 547,000 to 501,000 per
second against the previous build: the designed effect of D2 (no new dispatch inside a straight run after an untranslatable
instruction). INFERENCE (not measured by kind): with about 11,000 dispatches per loop the net difference is about 250 host
instructions per dispatch of all kinds; it also holds the per-instruction overhead of the J(Q) loop in `runSlice`, the `execute`
round trips of the block runs and the instructions that translated code saves. The hypothesis for M2c is that the round trips and
the dispatches that run nothing (short blocks, negative hits) dominate, which linking (L1-L4) removes inside chains; M2c's V3 tests
it.

Status of M2b (FACT, 2026-12-03, console): implemented as designed (`jit.h`: kinds `K_BX`, `K_DPPC`, `K_PSR`, `JitCtx::thumb` and
`cpsrLow`, `Jit::exitsBlock`; `jit.cpp`: `classify`, the block builder, `translate`, `execute`, `emitIndirect`; self-test cases and
mutations 3 and 4; `main_3ds.cpp`: the jittest loop over mutations 1-4). LDR to R15 keeps the loaded value in `JitCtx::flagTmp`
(`tmp` holds the new base of a post-indexed access); an LDM with R15 keeps it in `tmp`. V1 (`jittest=50000`): the literal cases
read random words written around the tested address (`A - 0x400` to `A + 0x408`; both runs read the same contents); 50,000 cases
with 0 mismatches, among them 2,640 BX/BLX, 2,612 data processing to R15 and 2,661 MRS/MSR (literal loads and LDR/LDM to R15 are
counted under ls, lsh and ldm); mutations 1-4 detected (950, 346, 140 and 41 mismatches in 5,000 cases each); loop test 5,000
cases, 0 mismatches. A one-off build with the literal base at the address + 12 instead of + 8 gave 2,087 mismatches in the 50,000
cases (the C1 cases are checked by their values). V2: the console trace of `jit=2` matches the PC trace of `jit=1` (Q = 256) by CPU
state on every console line for SM64DS from boot (600 frames), NSMB from boot (600), `tools/banktests` (490 lines),
`tools/jittests` (323 lines; still the M1c version: cases (a)-(c) of V2 are outstanding and come with M2c), the SM64DS state
(310), Pokemon B2 (290) and SM64DS from boot in the state set (321); the transition state (key script) against the console `jit=1`
trace of M2a: equal on all 297 common lines (323 and 297 lines). V3 (SM64DS state, Q = 256): dispatches to untranslatable addresses
29,642 -> 4,065 per second, short-block dispatches 76,030 -> 94,433 (blocks now end at BX), block entries 42,261 -> 50,341,
translated units 499,057 -> 613,988, compiles 162 and conflicts 304 per second (one second); speed unchanged: 13.02 -> 12.95
loops/s, transition 117.9 -> 126.3 ms (q=4096: 116.7 ms); `jit=1` 16.11 loops/s, 102.8 ms. INFERENCE: the gain of the wider
coverage is eaten by the round trips of the now shorter blocks; M2c links them.

Status of M2c (FACT, 2026-12-03, console): implemented as designed in revision 4 (`jit.h`: `JitCtx::lastSlot`, `chained`,
`Entry::link`,
`Jit::unlinkAll`, `bufferLimit`, counters; `jit.cpp`: two slots of three words at each block start, the link entry with the budget
check, `slotExit`, the common exit with `lastSlot = 0`, the self-loop budget failure through the common exit, linking in `run`,
`lookup(force)` for short link targets, the unlink list and `unlinkAll` (before the buffer restarts in `flushAll`), L0 in
`execute`; `memory.cpp`: unlink in `jitUnprotect`, the save-state load and `updateMap9`; the loop test with the two-block and the
remap cases, mutations 5-9; `main_3ds.cpp`: `jitbuf=`, the jittest loop over mutations 1-7, the link counters; `tools/jittests`:
cases (a) and (c)). Defects found on the way: the data cache was flushed from the normal entry, so the slots and the link entry of a
new block could stay in the data cache while the instruction cache fetched older code at the reused address (a console crash in
the mutation 6 loop test, not visible in Azahar, which has no caches; now flushed from the block start); the self-loop budget
failure went through a slot that linked to the block itself (an endless chain under mutation 5; now the common exit, as L1 says);
in the test, the remap case refetches the two prefetched words after the switch (the excluded pipeline case of M1 2.2), cases start
with r0 >= 1, the test pages are kept translatable, and W lies at 0x03F00000 (with SM64DS loaded the DTCM covers 0x03000000).
V1 (`jittest=50000`, 162.6 s): 50,000 cases with 0 mismatches; mutations 1-4: 950, 346, 140, 41 mismatches in 5,000 cases; loop
test mutations 5, 6, 7: 2,086, 3,060, 1,623 mismatches in 5,000 cases; loop test without mutation: 5,000 cases, 0 mismatches; PASS,
7 of 7. V2: the console trace of `jit=2` matches the PC trace of `jit=1` (Q = 256) by CPU state on every console line for SM64DS from
boot (600 frames), NSMB from boot (600), `tools/banktests` (468), `tools/jittests` with cases (a) and (c) (330), the SM64DS state
(309), Pokemon B2 (289), SM64DS from boot in the state set (359); the transition state against the console `jit=1` trace of M2a:
equal on all 307 common lines; SM64DS from boot with `jitbuf=256`: 600 frames equal, 1,156 flushes. V4: mutation 7 fails the loop
test (above); mutation 8 makes jittests diverge (1 of 600 lines matched); mutation 9 with `jitbuf=256` crashed the console (a linked
slot into reused buffer space), so the run fails. V3 (speed, seconds 10-38): SM64DS state `jit=0` 16.09, `jit=1` 15.95, `jit=2`
13.88 (q=4096: 14.38) loops/s; transition, dark core time `jit=0` 100.1, `jit=1` 108.3, `jit=2` 92.1 (q=4096: 91.0) ms per loop.
Compiles and table conflicts per second (mean of seconds 10-38 of the same run): 115 and 177, so the compiles exceed the bound of
102 that V3 names after M2a and the conflicts stay at its 179 (INFERENCE: short link targets are now translated, L4, and about 100
new links per second come with recompiles of evicted blocks). `jit=2` on the SM64DS state per second: chained entries 75,382, slot
exits 3,604 (95 % of the static exits linked), translated units
1,135,176 (M2b: 613,988), block entries 31,877, short-block dispatches 50,464, negative-table hits 7,503, slow exits 6,176, ARM9
instructions interpreted 429,663, ARM7 instructions interpreted 366,200 (the ARM7 is not translated). The M2c target (15 % faster
than `jit=0` on the SM64DS state) is not met: `jit=2` is 14 % slower there and 8 % faster in the transition. INFERENCE for the next
step: the ARM7 (all interpreted, about as many instructions as the interpreted ARM9 rest), the short blocks entered from the
dispatcher (50,464 per second, interpreted under `minCost`) and the slow exits are the remaining losses.

## 5. M1e: ARM7 translation (revision 7)

Facts (FACT, 2026-12-03):
- After M2c the console's SM64DS state runs `jit=2` at 13.88 loops/s against 16.09 for `jit=0`; per second the ARM9 slice takes 288
  ms and the ARM7 slice 95 ms, and the ARM7 executes all its 366,200 instructions in the interpreter (`Jit::run` returns `RUN_REST`
  for the ARM7).
- Dynamic mix (PC bench, `jit=0`, 300 frames, `Jit::classify` with the ARM9 rules): SM64DS state, ARM7 7.86 M instructions in ARM
  state, 1.9 % untranslatable (MSR 1.15, data processing reading R15 0.25, writing R15 0.21, LDM/STM with `^` 0.10, MRS 0.09);
  Pokemon B2, ARM7 6.46 M, 1.4 % (MSR 0.88). Thumb on the ARM7 below 0.2 %.
- The interpreter's ARM7 differences in the translated classes (`interpreter_alu.cpp`, `interpreter_transfer.cpp`,
  `interpreter_branch.cpp`): loads cost `(arm7 << 1) + 1` = 3, stores `arm7 + 1` = 2, LDM `m + 2` (with R15 `m + 4`), STM `m + 1`,
  MRS `2 - arm7` = 1; the multiplies cost by the magnitude of Rs on the ARM7 (m = its significant bytes): MUL `m + 1`, MLA `m + 2`,
  UMULL and SMULL `m + 2`, UMLAL and SMLAL `m + 3`; LDRH at an odd address rotates the value by 8 (`(v << 24) | (v >> 8)`), LDRSH at
an
  odd address returns the sign-extended high byte (`(int16_t)v >> 8`); LDR and LDM to R15 do not interwork
  (`cpsr |= (value & !arm7) << 5`), BX does; BLX, CLZ, the DSP multiplies and LDRD/STRD are ARM9 only (the ARM7 handlers return cost 1
  without effect). The ARM7 runs with `sliceShift` 1 (units doubled; at Q = 256 its slice budget is at most 128 units), the ARM7 maps
  are `readMap7`/`writeMap7` (no TCM), and `Memory::jitProtect` already nulls `writeMap7` entries.
- Today every map read of the JIT uses the ARM9 maps: the negative-table probe and store in `Jit::run`, the validity check, the miss
  path and the translation reads in `Jit::lookup`, `JitCtx::readMap/writeMap` and the pipeline refill in `Jit::execute`.
  `Memory::updateMap7` does not unlink (L5 names `updateMap9` only), and `Jit::unlinkAll` undoes the links of both CPUs. The callers
  of `updateMap7` (`grep` of `src/core`): `Memory::writeWramCnt`, `writeMbk1`, `writeMbk23`, `writeMbk45` (each also calls
  `updateMap9`), `writeMbk6/7/8` (`updateMap7` or `updateMap9` by CPU), `Memory::updateVram` (also calls `updateMap9`,
0x06000000-0x07000000), `Memory::loadState` (also calls
`updateMap9`, whole range), `Rtc::writeGpControl` (GBA cartridge RTC, `updateMap7` only), `CartridgeGba::loadRom` (also calls
`updateMap9`), the `Core` constructor (also calls `updateMap9`, whole range) and `Core::enterGbaMode` (`updateMap7` only, whole
range).

Design:
- E1 `Jit::run` translates for the ARM7 as for the ARM9. Every map read listed above uses the CPU's map (`readMap7`/`writeMap7` for
  the ARM7, `readMap9A`/`writeMap9A` for the ARM9): the negative-table probe and store in `run`, the validity check, the miss path and
  the translation reads in `lookup`, `JitCtx::readMap/writeMap` and the refill in `execute`. `classify(op, cost, arm7)` and
  `translate(..., arm7)` take the CPU.
- E2 `classify` for the ARM7: not translatable are BLX, CLZ, the DSP multiplies, LDRD/STRD (ARM9 only) and MUL, MLA, UMULL, UMLAL,
  SMULL, SMLAL (data-dependent cost; CHOICE: left interpreted, their share is reported by W3); costs as listed above.
- E3 Translation for the ARM7: LDR and LDM to R15 exit without interworking (`emitIndirect(..., false)`); BX as on the ARM9; LDRH and
  LDRSH rotate or shift the loaded value by `8 * (address & 1)` without touching the flags, with s2 (the free scratch after the load;
  s1 holds the address for the writeback, s3 the value when Rd is r9-r14): `and s2, s1, #1`, `mov s2, s2, lsl #3`, `mov dst, dst, ror
  s2` (LDRH) or `asr s2` (LDRSH), before the value is stored to `JitCtx`.
- E4 The table, `ctx`, the slots and the link list are already per CPU. Unlinking becomes per CPU where the event belongs to one CPU:
  `Jit::unlink(cpu)` undoes one CPU's links; `updateMap9` unlinks the ARM9 list and `updateMap7` the ARM7 list (a map of one CPU
  cannot change the other CPU's targets); a version bump (`jitUnprotect`), the save-state load and a flush still unlink both (L5 is
  changed accordingly).

Verification:
- W1 `jittest=N` also runs the opcode test and the loop test on the ARM7 (`interpreter[1]`; the loop test calls `runSlice(..., 1)`),
  once with code and data in main RAM and once in ARM7 WRAM (0x03800000 region) with WRAMCNT 0 during that variant (the ARM9 then
  maps shared WRAM at 0x03800000, so the ARM9 maps hold other contents there; WRAMCNT is restored afterwards). The ARM7 WRAM variant
  must show translated execution: ARM7 block entries above 0 in its loop test and no slow exit for its in-window loads and stores in
  its opcode test. The ARM7 cases include halfword loads at odd addresses with Rd in r0-r8 and in r9-r14, LDR/LDM to R15 with bit 0
set,
  and the ARM9-only forms (`classify` must reject them). The ARM7 loop test has a remap case: a main-RAM block linked into
  0x03000000, which the ARM7 sees as a shared WRAM half chosen by WRAMCNT (1 and 2 give the ARM7 different halves), switched between
  the two parts as in V2 (b). Mutations, each must fail its ARM7 test: 10, ARM7 LDR to R15 with interworking (opcode test); 11, no
  rotation of an ARM7 LDRH at an odd address (opcode test); 12, the ARM7 uses the ARM9 maps (judged on the ARM7 WRAM variant alone);
13, no ARM7 unlink in `updateMap7` (the ARM7 remap case).
  With the per-CPU unlink of E4 each of mutations 7 (ARM9, `updateMap9`) and 13 (ARM7, `updateMap7`) is checked by its own CPU's
  remap case, and the other function's unlink cannot hide it.
- W2 T-J as V2 of M2 (SM64DS and NSMB from boot, `tools/banktests`, `tools/jittests`, the SM64DS and B2 states, the transition
  against the console `jit=1`).
- W3 Speed and counters on the console (SM64DS state, transition): ARM7 block entries, ARM7 budget skips (`noBudget` of the ARM7,
  which shows whether the 128-unit slice budget matters), interpreted ARM7 instructions and the share of interpreted ARM7
  multiplies.

Status of M1e (FACT, 2026-12-03, console): implemented as designed (`jit.h/.cpp`: `classify` and `translate` with the ARM7's rules and
costs, `Jit::rmapOf/wmapOf` for every map read, the ARM7 halfword rotation, LDR/LDM to R15 without interworking on the ARM7,
`Jit::unlink(cpu)`, the ARM7 tests and mutations 10-13; `memory.cpp`: `updateMap9` unlinks the ARM9 list, `updateMap7` the ARM7 list;
`main_3ds.cpp`: the ARM7 tests in the jittest, the ARM7 counters). Because the ARM7 translation measured slower in gameplay, it is
switched by an option, `jit7=1` (`Settings::jitArm7`, default 0: `Jit::run` returns `RUN_REST` for the ARM7 as before M1e); the
jittest switches it on for its ARM7 tests. W1 (`jittest=50000`, 268.8 s): ARM9 50,000 cases, ARM7 25,000 in main RAM and 25,000 in
ARM7 WRAM, 0 mismatches and 0 in-window slow exits each; loop tests ARM9, ARM7 and ARM7 WRAM 5,000 cases each, 0 mismatches (block
entries 19,120, 17,236, 11,045); mutations 1-13 except 8 and 9 (game runs) detected, 11 of 11 (10: 53, 11: 30, 12: 4,677 opcode and
4,930 loop mismatches, 13: 1,357). W2 with `jit7=1` (the build before the option): the console trace of `jit=2` matches the PC trace
of
`jit=1` (Q = 256) by CPU state on every line for SM64DS from boot (600), NSMB from boot (600), `tools/banktests` (600),
`tools/jittests` (338), the SM64DS state (320), Pokemon B2 (288), SM64DS from boot in the state set (348); the transition equal to
the console `jit=1` trace of M2a on all 310 common lines. With the option (final build): the SM64DS state (317) and B2 (282) with
`jit7=0`, SM64DS from boot (600) with `jit7=1`, all matched. W3 (seconds 10-38): with `jit7=1`, Q = 256, per second ARM7 block entries
19,577, ARM7 budget skips 4,504, interpreted ARM7 instructions 167,486 (before: 366,200), slot exits 10,587, slow exits 9,664; the
ARM7 multiplies are 1.24 % (SM64DS) and 1.54 % (B2) of the ARM7's ARM-state instructions (PC count). Speed in one session (final
build): SM64DS state / transition dark core time: `jit=2` 14.61 loops/s / 91.3 ms, `jit=2 jit7=1` 14.14 / 93.8, `jit=2 q=4096` 15.04 /
88.3, `jit=2 q=4096 jit7=1` 14.62 / 83.1 (an earlier session gave `jit=0` 16.30 / 98.1 and `jit=2 jit7=1` 13.59 / 112.7: sessions
differ
by several percent, so only figures of one session are compared). INFERENCE: the ARM7's translated code is dominated by short
I/O loops (slow exits, budget skips at its 128-unit slice budget and returns to the dispatcher), so the ARM7 translation gains only
with a long quantum in the transition and loses in gameplay; it stays off by default.

## 6. Later milestones (outline)
- M2d Superblocks: a conditional branch does not end the block; its taken side is a side exit (a slot as in L1).
- M2t Thumb translation (Pokemon B2: 50 % of ARM9 instructions).

## 7. Review log
Fable reviews (claude-review, model claude-fable-5-2): revision 1 FAIL (10: register copy mask in chains, the slot protocol for
non-slot exits, flush between exit and link, MRS/MSR bits 27-24 and costs, BLX order and the LDR-to-PC forms, negative entries in
the block table, the link-list bound, tests that could not fail, counter facts, short link targets), revision 2 PASS (notes applied:
ARM targets with bit 1 set, the coarse `updateMap9` unlink, the flush assertion of the 256 KB run, the exit value kept in the list).
Revision 5-7 (M1e): section 5; revision 5 FAIL (6: the scratch register of E3, ARM7 maps not exercised, map reads of the negative
table, no unlink in `updateMap7`, multiply costs, cross-references), revision 6 FAIL (3: mutation 7 masked by an unlink of both CPUs,
the ARM7 WRAM variant could not fail mutation 12 under WRAMCNT 3, the caller list), revision 7 FAIL (1: the caller marks). Revision
4 (during M2c, after the implementation
review): L1, L2 and L5 describe the slots and the link entry as implemented
(three-word slots at the block start, the link entry before the normal entry with its own budget-failure exit). Revision 3 (during
M2c): V2 (b) moved into the V1 loop test (the ROM cannot switch WRAMCNT under the default ARM7) and the mutations
of V4 numbered; revision 3 PASS (notes applied: the part budgets, the V1 cross-reference).

## 8. Where `jit=2` loses time (measurements of 2026-12-14, before M2d)

Status: measurement and assessment; no code change. Build fcdc0c1 (designs 26 and 27, `lag2d=191`), console, `speed.sh` seconds
10-38. The measurement code is on `scratch/jitprof` (6a67736, not for merge).

Speed (FACT, loops/s, one session):

| scene | `jit=0` | `jit=1` | `jit=2` |
|---|---|---|---|
| SM64DS state | 22.29 | 21.40 | 18.06 |
| SM64DS transition | 20.46 | 19.36 | 16.23 |
| NSMB | 35.64 | 34.80 | 32.29 |
| DQ9 v2 | 10.17 | 9.62 | 8.78 |

Counters of `jit=2` per second, SM64DS state (FACT): block entries from the dispatcher 39,385, chained entries 105,538, translated
units 1.50 M, dispatches to short blocks 60,651, negative-table hits 9,182, budget skips 9,753, slow exits 6,234, ARM9 instructions
interpreted 517,666, compiles 142 (with no flush; 89 of 132 are recompiles of an address compiled before, at 55 us each, 7.6 ms).

Time per phase (FACT, phase sampler: the emulation thread stores a phase number, a thread on core 2 reads it every 50 us; about
19,000 samples per second; percent of wall time, `jit=2`, SM64DS state at 17.2 loops/s with the sampler):

| phase | SM64DS state | DQ9 v2 |
|---|---|---|
| ARM9 interpreted instructions | 14 | 19 |
| translated block code (chains included) | 6.5 | 10 |
| dispatcher: `run` entry and negative probe | 2.5 | 3.5 |
| dispatcher: `lookup` | 5.5 | 7.5 |
| dispatcher: `execute` before and after the call, linking | 2.5 | 4.5 |
| dispatcher: `runSlice` loop between dispatches | 5 | 6.3 |
| translation | 0.8 | 1.0 |
| ARM7 slice (interpreted) | 12.5 | 3.9 |
| everything else (tasks, frontend, waits) | 50 | 44 |

INFERENCE from these:
- The translated code is fast: 1.5 M units in 6.5 % of the time. The dispatcher costs about 16 % (SM64DS) and 23 % (DQ9), which is
  about the whole gap to `jit=1`. Per dispatch (about 106,000 per second in SM64DS) that is about 1.5 us, three times the 0.5 us the
  `minCost` choice assumed.
- Timing single dispatcher parts with `svcGetSystemTick` is not reliable: every read costs about 0.5 us and evidently disturbs the
  caches (a part of three instructions measured 0.57 us). Only the phase sampler and loops/s are used for decisions.
- The block table (32,768 entries of 40 bytes per CPU, 2.6 MB for both) does not fit the 2 MB L2 cache; a direct-mapped 1,024-entry
  front cache of the table (experiment `jithot=1`) gave SM64DS +0.5 % and DQ9 +3.7 %, so the table walk is a part of the lookup cost,
  not all of it.

Parameter experiments (FACT, loops/s, `jit=2`, the measurement build):

| variant | SM64DS state | DQ9 v2 |
|---|---|---|
| `minCost` 16 (default), Q = 256 | 17.59 | 8.57 |
| `minCost` 1 (every block translated: interpreted ARM9 instructions 197 K instead of 519 K) | 17.82 | 8.83 |
| `minCost` 4 | 18.02 | 8.94 |
| `minCost` 8 | 17.80 | 8.80 |
| `minCost` 9999 (loop tails only) | 17.28 | 8.23 |
| Q = 1024 | 18.22 | 8.97 |
| Q = 4096 | 18.20 | 9.00 |
| `minCost` 4 and Q = 4096 | 19.07 | 9.37 |

Assessment:
- No parameter choice reaches `jit=0` (22.29 and 10.17 in the same session). Translating all blocks removes 60 % of the interpreted
  ARM9 instructions and gains 1 %: the cost of entering, leaving and finding blocks eats the gain.
- Upper bound (INFERENCE): in `jit=1` the ARM9 takes about 25-30 % of the wall time in SM64DS. A JIT that runs that work four times
  faster with no dispatch cost would gain about 20-25 % over `jit=1`; with the present coverage (74 % of the ARM9 units) and a dispatch
  cost of a few percent, about 10 %, i.e. roughly the level of `jit=0` plus 5-10 %.
- M2d as outlined in section 6 (superblocks) reduces the chain transitions, which are already the cheap path (link entry), and does
  not touch the dispatcher cost that dominates. A useful M2d has to remove dispatches instead: a dispatcher in generated code that
  looks blocks up in a small cache without returning to C++, the slice loop moved out of the per-instruction path, and translation of
  the short blocks only where they can be linked. That is a redesign of M2a/M2c with its own verification (jittest, the T-J traces),
  estimated at several sessions, for an expected gain of about 5-10 % over `jit=0` in ARM9-heavy scenes and none where the ARM7, the
  tasks or the frontend dominate (the "everything else" share is 44-50 %).
