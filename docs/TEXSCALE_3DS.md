# Texture scaling (xBRZ) in the PICA200 3D renderer

`options.txt` line `texscale=1` makes the PICA200 3D renderer (`src/ui/ctr/pica3d.cpp`) draw each texture from a copy scaled 2x
with xBRZ instead of the DS texels. It is an enhancement, off by default (`texscale=0`): the DS draws its textures unfiltered,
and with the option off the renderer does exactly what it did before (same images, same traces).

| Option | Default | Meaning |
|---|---|---|
| `texscale=0\|1` | 0 | 1: xBRZ 2x copies of the textures |
| `texscalems=N` | 3 | scaling time per 3D frame in ms (at least one slice per frame) |

Both are read by `Pica3D::init`, not by `readOptions` in `main_3ds.cpp`: `readOptions` is inlined into `main()`, and the new
option branches would change its control flow far more than the one call `main()` gains for the log line (see PGO). `texscalems`
is clamped to 0..1000.

## How it works

- The texture cache (design 6 in `PICA3D_M3_DESIGN.md`) decodes a texture when its key is new or its bytes changed. With
  `texscale=1` the decode also keeps the texels (ARGB, row-major) with a 2-texel border and queues a scale job. The polygon is
  drawn with the plain decode at once.
- At the start of each 3D frame (`runScaleJobs`, called from `updateToon`) queued jobs run for at most `texscalems`: xBRZ
  (`xbrz::scale`, factor 2) in slices of about 2048 source texels (at least 4 rows), then, as a step of its own, the result is
  swizzled into the entry's second texture `hi` (2w x 2h, RGBA8, nearest sampling). From the next draw on, the entry binds `hi`.
  The texture coordinates are normalised, so no vertex changes.
- A job is dropped when its entry was evicted or its content changed before the job finished (the new content has its own job).
- The border is filled the way the polygon that caused the decode samples the texture (repeat, mirrored repeat for DS flip, or
  clamp), so the scaled edges of a repeating texture continue into the next tile. A later polygon that wraps the same texture
  differently still gets this copy (counted as "wrap differs"; flip counts only with repeat, as the DS ignores it otherwise).
- Alpha: xBRZ in ARGB mode when the texture has a texel with alpha below 255, RGB mode otherwise. In RGB mode xBRZ writes
  alpha 0 into the pixels it blends, so the swizzle sets alpha 255 for every texel of an RGB-mode job (without this, the
  alpha test discarded the blended texels and opaque textures were drawn with holes along every edge). For formats whose texels are
  either transparent or opaque (palette formats with colour 0 transparent, 4x4 compressed, direct colour) the scaled alpha is
  thresholded at 128 back to 0 or 255, so the opaque/translucent passes are the same as without scaling. A3I5 and A5I3 keep
  the scaled alpha levels.
- Not scaled: a texture larger than 512 texels on a side (the 2x copy would exceed the PICA's 1024) or larger than 256 x 256
  texels (time), and a texture that changed again within 30 frames (animated: not scaled by decodes in the next 300 frames). A job is
  only queued by a decode, so a texture that then stays unchanged gets one re-decode once the 300 frames have passed, which queues
  its job (counted as "rescan").
- Memory: the 2x copy is 4 times the decode and counts towards the cache budget (16 MB); eviction frees both. The queued jobs hold
  their source with border and, once started, the 2x result (20 bytes per padded source texel, 1.35 MB for 256 x 256); a decode
  whose job would take the queue above 4 MB is left unscaled ("queue full") and retried by one re-decode 60 frames later. A failed
  allocation of a job's buffers leaves the texture unscaled ("no memory") instead of ending the app (`std::bad_alloc` is caught).

## xBRZ

`src/ui/ctr/xbrz/` is xBRZ 1.8 from the xbrzscale project (GPLv3, like NooDS), with one change, marked in `xbrz.cpp`: the
colour-distance table. The original builds a 256^3 float table (64 MB) on first use, which does not fit the 3DS (the app stops
there). DS colours are RGB555, so the channel differences are taken in steps of 8: a 64^3 table (1 MB), built on first use
(measured: the first 32 x 32 job took 2.9 ms including the build). `xbrz.cpp` reads a 4x4 pixel kernel through a 3x3 kernel reference, so it is compiled with
`-fno-strict-aliasing` (`Makefile.ctr`).

Cost on a New 3DS (core 0, synthetic RGB555 textures, 2x): 64 x 64 1.6 ms (RGB) / 2.7 ms (ARGB), 128 x 128 4.1 / 6.3 ms,
256 x 256 12.4 / 16.5 ms. Games decode few textures after a scene has loaded, so the work comes in bursts at scene changes and
is spread over the following frames by the time budget.

## Measurements

New 3DS, `docs/PGO_3DS.md` scenes, fps, mean of two runs. base: `3ds-port` 77798f1; ts0/ts1: this change with `texscale=0`/`1`.

| Scene | base | ts0 | ts1 |
|---|---|---|---|
| SM64DS gameplay | 21.88 | 21.66 | 20.90 |
| SM64DS transition | 20.24 | 20.25 | 19.31 |
| NSMB | 34.54 | 34.24 | 34.18 |
| B2 scene | 17.00 | 16.83 | 16.78 |
| B2 pk_con (untrained) | 15.26 | 14.95 | 15.00 |
| SM64DS jit=2 (untrained) | 18.96 | 18.93 | 18.16 |

With `texscale=0` the five PGO trace sets are equal to base line by line. The 1-2% loss of ts0 comes from the functions that
lost their PGO profile (`main`, `texture`, `decode`, `Pica3D::init`, `updateToon`, `evictTextures`) and goes away with the next
profile regeneration. With `texscale=1` SM64DS loses about 4% more (scaling time, 2x textures).

## Log

With `texscale=1` the per-second log has a line after the texture line:
`pica3d texscale per second: scaled N unscaled (animated) N dropped N no memory N wrap differs N queue full N rescan N | ms per frame X`.

## PGO

The change keeps the control flow of `renderFrame` and its draw loop as profiled (the bind goes through a non-inlined
`bindTexture`, the job runner is called from `updateToon`). `main()` gains one call for the log line and is compiled without
its profile until the next regeneration (`docs/PGO_3DS.md`).
