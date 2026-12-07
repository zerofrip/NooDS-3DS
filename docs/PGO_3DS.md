# Profile-guided optimisation of the 3DS build

The 3DS build (`Makefile.ctr`) is compiled with GCC profile-guided optimisation: a profile of the emulator running real games on a
New 3DS, kept in `pgo/3ds/`, tells GCC which branches are taken, which loops are hot and which indirect calls go where. The emulator's
behaviour does not change (the same source, the same results); only the generated code is laid out and inlined differently.

## Build modes

`make -f Makefile.ctr PGO=<mode>`; each mode has its own build directory, so switching modes never mixes objects.

| Mode | Output | Build directory | What it does |
|---|---|---|---|
| `use` (default) | `noods-3ds.3dsx` | `build-3ds` | `-fprofile-use` with `pgo/3ds` |
| `gen` | `noods-3ds-pgogen.3dsx` | `build-3ds-pgogen` | instrumented build that writes the profile to `sdmc:/pgo` |
| `off` | `noods-3ds-nopgo.3dsx` | `build-3ds-nopgo` | no profile (the build before PGO) |

- `-fprofile-prefix-path=<build directory>` makes the profile names the object names (`main_3ds.gcda`), independent of where the
  repository is checked out.
- A function that changed since the profile was taken no longer matches its profile: GCC prints a `coverage-mismatch` warning
  (`-Wno-error=coverage-mismatch`) and compiles that function without the profile. A new source file has no profile at all
  (`-Wno-missing-profile`). The build always succeeds; it only loses the gain where the code changed.
- `-fprofile-correction` accepts the small inconsistencies of a profile from one run that was cut at exit.

## The instrumented build (`PGO=gen`)

- `tools/pgo/pgo_gen.cpp` is linked into this build only. `main_3ds.cpp` references its `noodsPgoDump` weakly, so `main_3ds.cpp` is
  the same source in every mode (a profile taken from different source would not match) and the hook is null in `use` and `off`.
- The app ends without running static destructors, so libgcov's own exit hook never writes the counters: `main()` calls
  `noodsPgoDump()` after the `exit` log line (log `PGO profile written` when done). It makes `sdmc:/pgo` and calls `__gcov_dump()`.
  Writing and merging the 36 files takes longer than 5 s, so the watchdog is paused around it (without that it ended the process
  mid-dump on the console, leaving a 0-byte `.gcda` and an error screen).
- The gen build forces `thread2d=0` (the 2D scanlines on the main thread): libgcov's indirect-call profiler keeps its state in
  thread-local storage and faults on the core 2 worker (data abort in `__gcov_indirect_call_profiler_body`, seen on the console).
  The profiled functions are the same; only the thread they run on differs.
- Successive runs add up: libgcov merges each run's counters into the `.gcda` files already on the SD card.
- On the console the gen build does not return to the Homebrew Launcher after the dump: it ends on the HOME menu (no Luma crash
  dump, the profile complete: `PGO profile written` in the log). Not reproduced in Azahar; the cause is open. It affects the gen
  build only (the `use` and `off` builds exit normally), so each training run ends with a manual restart of the console.

## Regenerating the profile

Regenerate it when many `coverage-mismatch` warnings appear in a `PGO=use` build (the hot code changed), and before a release.

1. `make -f Makefile.ctr PGO=gen`
2. On the console, with the profile directory `sdmc:/pgo` emptied first, one restart after each run, run `noods-3ds-pgogen.3dsx` on each training scene with
   `jit=0` (normal play), each run leaving the app through `exitafter=<s>` so that the dump runs (the log shows
   `PGO=gen build` and `exit`):
   - Super Mario 64 DS, gameplay state, 60 s
   - Super Mario 64 DS, state before a level transition with the key script `1-130:6`, 40 s
   - New Super Mario Bros., gameplay state, 60 s
   - Pokemon Black 2, scene state, 60 s
3. Copy every `sdmc:/pgo/*.gcda` except `pgo_gen.gcda` into `pgo/3ds/`, then `make -f Makefile.ctr` (the default `use` mode).
4. Verify before committing: traces equal to the `off` build, the CPU test ROMs, and speed against the `off` build on every game.

The profile files hold counters of the emulator's own code (branch and call counts, indirect-call targets as function ids, a few
sampled operand values such as divisors); no ROM, save or state content.

## Training set and measurements

Training set: the four scenes above (three games; no other game is available on the test console). Measured on a New 3DS, the
`use` build with this profile against the `off` build of the same tree (2026-12-07; loops per second, two rounds, jit=0, profiling
off):

| Scene | off | use | Gain |
|---|---|---|---|
| Super Mario 64 DS gameplay | 20.36 | 21.47 | +5.4 % |
| Super Mario 64 DS level transition | 18.43 | 19.72 | +7.0 % |
| New Super Mario Bros. | 32.95 | 34.15 | +3.6 % |
| Pokemon Black 2 scene | 15.56 | 16.78 | +7.8 % |
| Pokemon Black 2, another scene (not trained) | 14.44 | 14.58 | +1.0 % |

- A first profile from Super Mario 64 DS alone gave +5 % there but made New Super Mario Bros. 2.5 % slower; the four-scene profile
  has no loss in any measured scene.
- Behaviour: the traces (`trace=1`) of SM64DS gameplay and transition, objtests, gx3dtests and dmagxtests are equal to the `off`
  build line by line, and the CPU test ROMs (armwrestler, rockwrestler; jit=0 and jit=2) are equal to the PC baseline (34 of 34).
- `trace=1` runs about 30 % slower in the `use` build than in `off` (the trace code is cold in the profile, which was taken with
  tracing off), so a time-limited trace run covers fewer frames. For long trace work use `PGO=off`.
