# Profile-guided optimisation of the 3DS build

The 3DS build (`Makefile.ctr`) is compiled with GCC profile-guided optimisation: a profile of the emulator running real games on a
New 3DS, kept in `pgo/3ds/`, tells GCC which branches are taken, which loops are hot and which indirect calls go where. The emulator's
behaviour does not change (the same source, the same results); only the generated code is laid out and inlined differently.

## Build modes

`make -f Makefile.ctr PGO=<mode>`; each mode has its own build directory, so switching modes never mixes objects.

| Mode | Output | Build directory | What it does |
|---|---|---|---|
| `use` (default) | `noods-3ds.3dsx` | `build-3ds` | `-fprofile-use` with `pgo/3ds`, `-fprofile-partial-training` |
| `gen` | `noods-3ds-pgogen.3dsx` | `build-3ds-pgogen` | instrumented build that writes the profile to `sdmc:/pgo` |
| `off` | `noods-3ds-nopgo.3dsx` | `build-3ds-nopgo` | no profile (the build before PGO) |

- `-fprofile-prefix-path=<build directory>` makes the profile names the object names (`main_3ds.gcda`).
- The makefile hands sources and include directories to the compiler relative to the build directory (`../src/...`). GCC hashes
  the source path into each function's line checksum and into the id of static functions, so with absolute paths the profile
  matched only the checkout it was taken in (another path: 3067 `coverage-mismatch` warnings and different code). With relative
  paths a `PGO=use` build at another path prints no warning and produces identical code (checked, same devkitPro install path;
  inline code from the libctru and libstdc++ headers still carries the toolchain's absolute path, so another install path may
  print harmless `source locations` warnings).
- A stale profile never fails the build (`-Wno-error=coverage-mismatch`). Two warnings, both `-Wcoverage-mismatch`:
  - `source locations for function '...' have changed, the profile data may be out of date`: lines moved (any edit above the
    function in its file); the profile is still used.
  - `number of counters ... does not match` / `the control flow of function '...' does not match its profile data`: the function's
    code changed; it is compiled without its profile.
  A source file without a profile is compiled without one, silently (`-Wno-missing-profile`): `src/core/profile.cpp` has no
  functions and therefore no `.gcda`. Code without a profile is not compiled exactly like `PGO=off` (`-fprofile-use` also enables
  unrolling, peeling and tracer).
- In `PGO=use` every object depends on the `.gcda` files, so a new or changed profile rebuilds everything; after deleting a
  profile file, `make -f Makefile.ctr clean` first. The rule goes by modification time: `.gcda` files copied with older
  timestamps do not trigger it, hence the `clean` in the regeneration procedure. `clean` cleans one mode only
  (`make -f Makefile.ctr PGO=gen clean` / `PGO=off clean` for the others).
- `-fprofile-correction` smooths counters made inconsistent by unsynchronised updates (`-fprofile-update=single` with more
  than one thread running profiled code, here the watchdog).
- `-fprofile-partial-training`: code the training never ran is optimised as without a profile instead of for size. Without it, the
  untrained paths (another game's hot code, the JIT, `trace=1`) were compiled small and slow; with it every measured scene is
  faster, the untrained ones most (see the measurements).
- The makefile is not a dependency of the objects: after changing flags in `Makefile.ctr`, `make -f Makefile.ctr clean` first.

## The instrumented build (`PGO=gen`)

- `tools/pgo/pgo_gen.cpp` is linked into this build only. `main_3ds.cpp` references its `noodsPgoDump` weakly, so `main_3ds.cpp` is
  the same source in every mode (a profile taken from different source would not match) and the hook is null in `use` and `off`.
- The app ends without running static destructors, so libgcov's own exit hook never writes the counters: `main()` calls
  `noodsPgoDump()` after the `exit` log line (log `PGO profile written` when done). It makes `sdmc:/pgo` and calls `__gcov_dump()`.
  Writing and merging the 36 files takes longer than 5 s, so the watchdog is paused around it (without that it ended the process
  mid-dump on the console, leaving a 0-byte `.gcda` and an error screen).
- The gen build forces `thread2d=0` (the 2D scanlines on the main thread): with the core 2 worker the instrumented build took a
  data abort in `__gcov_indirect_call_profiler_body` on that core (seen on the console). The indirect-call profiler keeps its
  state in thread-local storage, which is the likely cause; two threads updating the same counters (`-fprofile-update=single`)
  is not ruled out. The scanline functions are profiled on the main thread instead, but the worker's own entry and hand-off code
  (used by every `use` build, which defaults to `thread2d=1`) is not trained.
- Successive runs add up: libgcov merges each run's counters into the `.gcda` files already on the SD card.
- On the console the gen build does not return to the Homebrew Launcher after the dump: it ends on the HOME menu (no Luma crash
  dump, the profile complete: `PGO profile written` in the log). Not reproduced in Azahar; the cause is open. It affects the gen
  build only (the `use` and `off` builds exit normally), so each training run ends with a manual restart of the console.
  During one of those restarts Rosalina itself took a data abort (Luma dump, process rosalina, core 1); whether it is related is
  not known.

## Regenerating the profile

Regenerate it when `does not match its profile data` warnings appear for hot code (the interpreter, memory, the GPU), when a
speed measurement against `PGO=off` shows the gain shrinking, after a devkitARM (GCC) update (`.gcda` files are tied to the
GCC version; another version ignores them file by file without failing the build), and before a release. `source locations ... have changed` warnings
alone are harmless.

1. `make -f Makefile.ctr PGO=gen`
2. On the console, with the profile directory `sdmc:/pgo` emptied first, one restart after each run, run `noods-3ds-pgogen.3dsx` on each training scene with
   `jit=0` (normal play), each run leaving the app through `exitafter=<s>` so that the dump runs (the log shows
   `PGO=gen build` and `exit`):
   - Super Mario 64 DS, gameplay state, 60 s
   - Super Mario 64 DS, state before a level transition with the key script `1-130:6`, 40 s
   - New Super Mario Bros., gameplay state, 60 s
   - Pokemon Black 2, scene state, 60 s
3. Replace `pgo/3ds/*.gcda` with every `sdmc:/pgo/*.gcda` except `pgo_gen.gcda`, then `make -f Makefile.ctr clean` and
   `make -f Makefile.ctr` (the default `use` mode); it must print no `coverage-mismatch` warning.
4. Verify before committing: traces equal to the `off` build, the CPU test ROMs, and speed against the `off` build on every game.

The profile files hold counters of the emulator's own code (branch and call counts, indirect-call targets as function ids, a few
sampled operand values such as divisors); no ROM, save or state content.

## Training set and measurements

Training set: the four scenes above (three games; no other game is available on the test console). Measured on a New 3DS
(2026-12-08; loops per second, mean of two rounds, profiling off): `off`, the profile without `-fprofile-partial-training`, and the
default `use` build (with it), all from the same tree and profile:

| Scene | off | profile only | use (default) | Gain of `use` |
|---|---|---|---|---|
| Super Mario 64 DS gameplay, jit=0 | 20.37 | 21.53 | 21.83 | +7.2 % |
| Super Mario 64 DS level transition, jit=0 | 18.39 | 19.79 | 20.28 | +10.3 % |
| New Super Mario Bros., jit=0 | 32.89 | 34.31 | 34.52 | +5.0 % |
| Pokemon Black 2 scene, jit=0 | 15.63 | 16.88 | 16.97 | +8.6 % |
| Pokemon Black 2, another scene (not trained), jit=0 | 14.54 | 14.68 | 15.28 | +5.1 % |
| Super Mario 64 DS gameplay, jit=2 (not trained) | 18.35 | 18.74 | 18.91 | +3.1 % |

- A first profile from Super Mario 64 DS alone gave +5 % there but made New Super Mario Bros. 2.5 % slower; the four-scene profile
  has no loss in any measured scene.
- Behaviour, for both profiled builds: the traces (`trace=1`) of SM64DS gameplay and transition, objtests, gx3dtests and
  dmagxtests are equal to the `off` build line by line, and the CPU test ROMs (armwrestler, rockwrestler; jit=0 and jit=2) are
  equal to the PC baseline (34 of 34).
- `trace=1` is slower in the profiled builds than in `off` (the trace code is cold: the profile was taken with tracing off): a
  50 s trace run covers about 70 % of the `off` build's frames without `-fprofile-partial-training` and 83-89 % with it, so a
  time-limited trace run covers fewer frames. For long trace work use `PGO=off`.

## Regeneration attempts of 2026-12-09 (profile kept)

After the texture offset and texscale changes, a `PGO=use` build of `3ds-port` (8da22fa) printed 19 `does not match its profile
data` warnings, all in `pica3d.cpp` (`renderFrame`, `texture`, `decode`, `evictTextures`, `updateToon`, `Pica3D::init`, static
initialisers); nothing in the interpreter, memory or 2D code. Two new profiles were trained with the procedure above and compared
with the kept profile, all three builds from the same tree and measured in one session (New 3DS, loops per second, mean of two
rounds, profiling off; * = in no training set):

| Scene | off | kept profile | four scenes, new | six scenes, new |
|---|---|---|---|---|
| Super Mario 64 DS gameplay | 20.74 | 21.55 | 21.55 (-0.4 %) | 21.41 (-0.7 %) |
| Super Mario 64 DS level transition | 18.81 | 19.73 | 20.28 (+0.6 %) | 19.88 (+0.8 %) |
| New Super Mario Bros. | 33.41 | 34.37 | 34.44 (±0) | 33.53 (-2.4 %) |
| Pokemon Black 2 scene | 15.93 | 16.78 | 16.99 (+1.0 %) | 16.59 (-1.1 %) |
| Pokemon Black 2, another scene* | 14.81 | 15.41 | 14.80 (-3.4 %) | 15.03 (-2.4 %) |
| Super Mario 64 DS gameplay, jit=2* | 18.64 | 18.82 | 18.88 (±0) | 18.78 (-0.2 %) |
| Dragon Quest IX state v0 | 12.10 | 12.39 | - | 12.15 (-1.9 %) |
| Dragon Quest IX state v2* | 7.48 | 7.51 | - | 7.46 (-0.6 %) |
| Solatorobo state v1 | 11.32 | 11.43 | - | 11.37 (-0.5 %) |
| Solatorobo state v3* | 5.88 | 5.90 | - | 5.95 (+0.8 %) |

The percentages compare each new profile with the kept one; the four-scene column was measured in a separate session against its
own `off` and kept builds (same scenes; the kept profile measured 0.0..2.1 % higher there than above), so its percentages are from that
session. "Six scenes" is the training set above plus Dragon Quest IX v0 and Solatorobo v1 (60 s each, jit=0).

- Neither new profile is faster overall: the four-scene one loses 3.4 % on the untrained Pokemon Black 2 scene, the six-scene one
  loses up to 2.4 % on five scenes, including Dragon Quest IX v0, which it was trained on. The kept profile stays.
- The mismatch warnings alone are not a reason to regenerate: the functions they name are a small share of the CPU time of the
  measured scenes, so the stale counters cost nothing measurable. Regenerate when hot code (the interpreter, memory, 2D) warns or
  a measurement against `off` shows the gain shrinking, and judge a new profile by a same-session comparison against the kept one
  on untrained scenes as well, not against `off` alone.
- The 3D-heavy games gain little from PGO at all (Dragon Quest IX +0.4..2.4 %, Solatorobo +0.3..1.0 % for the kept profile): they
  are bound by the 3D path rather than by the CPU emulation.
- Both new profiles kept the behaviour: the traces equal to `off` line by line and the CPU test ROMs 34 of 34 (jit=0 and jit=2).
- In these training runs the gen build returned to the Homebrew Launcher after its dump (twelve runs), so no restart was needed;
  the HOME menu ending described above was not seen.

## Regeneration attempt of 2026-12-11 (profile kept)

After design 22 (display draw skip, `main_3ds.cpp`), a `PGO=use` build of `3ds-port` (8700567) printed `does not match its
profile data` warnings for `main()` and `readOptions()` in `main_3ds.cpp` and the eight `pica3d.cpp` functions of 2026-12-09;
nothing in the interpreter, memory or 2D code. The Super Mario 64 DS gameplay scene had measured 0.5 % slower after design 22
(21.38 -> 21.28), and the stale `main()` profile was the suspected cause. A new four-scene profile was trained with the procedure
above, and three builds of the same tree were measured in one session (New 3DS, loops per second, mean of two rounds, profiling
off; * = in no training set; percentages against the kept profile):

| Scene | kept profile | four scenes, new | kept + new `main_3ds` and `pica3d` only |
|---|---|---|---|
| Super Mario 64 DS gameplay | 21.25 | 21.23 (-0.1 %) | 21.29 (+0.2 %) |
| Super Mario 64 DS level transition | 19.72 | 19.54 (-0.9 %) | 19.76 (+0.2 %) |
| New Super Mario Bros. | 34.62 | 34.49 (-0.4 %) | 34.55 (-0.2 %) |
| Pokemon Black 2 scene | 16.80 | 16.82 (+0.1 %) | 16.86 (+0.4 %) |
| Pokemon Black 2, another scene* | 15.05 | 15.03 (-0.2 %) | 15.04 (-0.1 %) |
| Super Mario 64 DS gameplay, jit=2* | 18.49 | 18.46 (-0.2 %) | 18.55 (+0.3 %) |
| Dragon Quest IX state v0* | 16.43 | 16.34 (-0.6 %) | 16.38 (-0.3 %) |
| Dragon Quest IX state v2* | 9.21 | 9.28 (+0.8 %) | 9.23 (+0.2 %) |
| Solatorobo state v1* | 11.83 | 11.76 (-0.6 %) | 11.79 (-0.3 %) |
| Solatorobo state v3* | 8.93 | 8.94 (+0.1 %) | 9.00 (+0.8 %) |

- All differences are within the spread of the two rounds of one build (up to 1.4 %, the transition scene of the kept profile:
  19.58 and 19.86). Neither new profile is faster; the kept profile stays.
- The partial replacement does not bring the gameplay scene back to 21.38 either, so the 0.5 % after design 22 is not explained by
  the stale `main()` profile (INFERENCE: the cost of design 22's code itself, or run-to-run variation between the sessions).
- Both new builds printed no `coverage-mismatch` warning. Behaviour checks (traces, CPU test ROMs) were not run, as neither
  profile is committed.
- The training runs needed the 10 s netloader wait after Y (a 6 s wait failed to start the app in three runs in a row) and up to
  three 3dslink attempts (the attempts of the other runs were not logged).

## Regeneration attempt of 2026-12-13 (profile kept)

After design 24 (low-resolution edge marking, `pica3d.cpp`) and design 25 (2D window mask, sprite tile rows, `gpu_2d.cpp`), a
`PGO=use` build of `3ds-port` (c9ed45e) printed 47 `does not match its profile data` warnings: `main()`, `readOptions()`, ten
`pica3d.cpp` functions (among them `renderFrame`, `texture`, `decode`) and the hot 2D functions `drawScanline`, `drawObjects`,
`drawText`, `drawAffine`, `drawExtended` and `drawLarge`. A new six-scene profile was trained: the four scenes above plus
Dragon Quest IX state v2 and Solatorobo state v3, which stress the 3D path and the 2D worker. Three builds of the same tree were
measured in one session (New 3DS, loops per second, mean of two rounds, profiling off; * = in no training set; percentages
against the kept profile):

| Scene | kept profile | six scenes, new | kept + new `main_3ds`, `pica3d` and `gpu_2d` only |
|---|---|---|---|
| Super Mario 64 DS gameplay | 21.38 | 21.12 (-1.2 %) | 21.29 (-0.4 %) |
| Super Mario 64 DS level transition | 19.75 | 19.30 (-2.3 %) | 19.73 (-0.1 %) |
| New Super Mario Bros. | 34.16 | 34.47 (+0.9 %) | 34.52 (+1.1 %) |
| Pokemon Black 2 scene | 16.94 | 16.81 (-0.7 %) | 16.86 (-0.4 %) |
| Pokemon Black 2, another scene* | 15.27 | 15.22 (-0.3 %) | 14.87 (-2.6 %) |
| Super Mario 64 DS gameplay, jit=2* | 18.71 | 18.66 (-0.3 %) | 18.57 (-0.7 %) |
| Dragon Quest IX state v0* | 17.69 | 17.49 (-1.1 %) | 17.45 (-1.4 %) |
| Dragon Quest IX state v2 | 10.36 | 10.28 (-0.8 %) | 10.23 (-1.3 %) |
| Solatorobo state v4* | 7.96 | 7.97 (+0.1 %) | 7.85 (-1.5 %) |
| Solatorobo state v3 | 10.04 | 10.16 (+1.2 %) | 10.11 (+0.7 %) |

- The two rounds of one build agree within 0.7 % except the transition scene of the kept profile (19.87 and 19.62, 1.3 %).
  Neither new profile is faster overall: the full six-scene profile is slower in seven of ten scenes (four of them by more than
  the 0.7 % spread), the partial one in eight (four beyond it). The kept profile stays, a third time.
- The stale profile of the 2D functions does not cost speed: the kept build, which ignores it, is the fastest in the 2D-heavy
  scenes too (Solatorobo v4, Pokemon Black 2). INFERENCE: GCC falls back to its static heuristics for a function whose profile
  does not match, and these heuristics suit the rewritten 2D loops as well as a fresh profile does.
- Both new builds printed no `coverage-mismatch` warning. Behaviour checks were not run, as neither profile is committed.
- Solatorobo state v4 replaced v1 in the measurement set (v1 and v2 are excluded test states, the ARM7 is dead in them).
