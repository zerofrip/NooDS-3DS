# NooDS-3DS: ARM9/ARM7 JIT, milestone M2 design (revision 2)

Status: proposal. Labels as in `JIT_M1_DESIGN.md`: FACT = read in this tree or measured; INFERENCE = derived, not measured; CHOICE = a
parameter picked here. Scope: make `jit=2` faster than `jit=0` on the console while keeping J(Q) = B(Q) (M1 section 3.2). This
revision designs M2a-M2c in detail; M2d (superblocks), M1e (ARM7) and M2t (Thumb) are outlined in section 5 and get their own
revisions. Revision 2 answers the first review (section 6).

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
- L1 Slots: every exit with a static target (the taken branch of B/BL, the fall-through, the self-loop exit) ends, after the
  epilogue's register and flag stores, in: store the slot's address into `JitCtx::lastSlot`, then `ldr pc, [pc, #off]` reading the
  slot's first word. A slot is two words in the block's literal area: the jump target (initially the block's common exit, the return
  to `execute`) and the guest target address. The words are only read by `ldr`, so writing them needs no instruction-cache
  maintenance (M1 2.8). Indirect exits (C2), slow exits and the self-loop exit's budget failure take the common exit with
  `lastSlot = 0`.
- L2 Link entry: a second entry of every block, after the host `push`: it reloads `r11` (the units of the chain so far) from
  `JitCtx::cost`, loads r0-r8 and the flags from `JitCtx`, and compares `JitCtx::budget - r11` with its maximum cost (bracketed when
  the flags are live). When the budget does not suffice it stores `next` = its own address, `lastSlot = 0` and takes the common
  exit, so the dispatcher interprets the rest as B(Q) does. A linked jump stores `r11` into `JitCtx::cost` before jumping.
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
  protection restore, any `updateMap9`, a flush. `flushAll` unlinks and empties the lists before it sets `used = 0`, so no list entry
  can point into reused buffer space. Each list entry keeps the slot's address and its exit value (the slot itself holds only the
  jump word and the guest target). The unlink on every `updateMap9` is coarse (VRAM-range updates cannot hold blocks); V3's linked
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
  and the shift-type flip (as before); a C2 exit ignoring bit 0; `blx` writing R14 before reading Rm; a link entry without the budget
  check; L0 reverted to the `regMask` copy.
- V2 T-J: the console trace of `jit=2` equals the PC trace of `jit=1` at Q = 256 for 600 frames of SM64DS from boot, the SM64DS
  state, the transition state, NSMB, `tools/banktests` and `tools/jittests` extended by:
  (a) a linking block in a page that is never written, jumping into a block in another page that a store rewrites three
      instructions ahead of execution, both in a loop;
  (b) a remap: a loop in main RAM calls code in shared WRAM at 0x03000000 and switches WRAMCNT between 1 and 2 (ARM9 sees the other
      16 KB half, holding different code at the same address);
  (c) a `bx lr` call loop and an `ldr pc` / `ldm {..., pc}` return with a Thumb target.
  And one run of SM64DS from boot, 600 frames, with a 256 KB code buffer (CHOICE; option `jitbuf=`) so the buffer wraps with live
  links; the run must log at least one flush.
- V3 Speed on the console after each milestone: SM64DS state, transition, `sliceprof=1` counters including negative-table hits,
  compiles and table conflicts per second (not above today's 102 and 179 after M2a), and the linked share of static exits (M2c).
- V4 Mutations of L5, each must fail V2: no unlink on a version bump (fails jittests (a)); no unlink on `updateMap9` (fails jittests
  (b)); `flushAll` without unlink (fails the 256 KB buffer run).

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

## 5. Later milestones (outline)
- M2d Superblocks: a conditional branch does not end the block; its taken side is a side exit (a slot as in L1).
- M1e ARM7 translation (ARMv4T rules: no BLX, no interworking on LDR/LDM to R15; ARM7 maps; costs doubled).
- M2t Thumb translation (Pokemon B2: 50 % of ARM9 instructions).

## 6. Review log
Fable reviews (claude-review, model claude-fable-5-2): revision 1 FAIL (10: register copy mask in chains, the slot protocol for
non-slot exits, flush between exit and link, MRS/MSR bits 27-24 and costs, BLX order and the LDR-to-PC forms, negative entries in
the block table, the link-list bound, tests that could not fail, counter facts, short link targets), revision 2 PASS (notes applied:
ARM targets with bit 1 set, the coarse `updateMap9` unlink, the flush assertion of the 256 KB run, the exit value kept in the list).
