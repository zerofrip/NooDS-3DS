# M3: DS 3D on the PICA200 (design, approach A, revision 5)

Status: DESIGN. Approach A approved by the owner (2026-11-30): the PICA200 renders the DS 3D layer at twice the DS resolution; NooDS's 2D engine
keeps compositing in software from native-resolution samples of that output; the final image uses the high-resolution 3D wherever NooDS's own
high-resolution rule would. Approach B (2D compositing on the GPU) is a later milestone, not designed here.
Labels: FACT (read in this repository's source with file:line, or measured), INFERENCE (reasoned, to be measured where stated), CHOICE (a decision),
TEST (decided by a test listed in section 9 before code relies on it). Line numbers refer to commit 2353857.

## 1. Facts
- F1 Profile (console, `sliceprof=1`, SM64DS demo scene 100 s after boot): per frame 101 ms software 3D, 29.5 ms 2D, about 30 ms in both CPUs'
  slices; 5.0 frames per second (`docs/JIT_M1_DESIGN.md`, M1d entry).
- F2 Frame data (`gpu_3d.cpp:403-450` `swapBuffers`, `:377-401` `processVertices`): at V-blank after `SWAP_BUFFERS` the polygons and vertices of a
  frame are frozen in `polygonsOut[polygonCountOut]`, `verticesOut[vertexCountOut]` (double-buffered, replaced at the next swap). After
  `processVertices` with `Settings::highRes3D = 1`: `x` 0..511 (`(x_clip + w) * 2vw / 2w + 2vx`, 10-bit mask), `y` 0..383 from the top (`(-y_clip + w)`,
  9-bit mask), `z` 24-bit depth `(((z << 14) / w) + 0x3FFF) << 9` (smaller is nearer, see F5), `w` the clip w; `s, t` signed 12.4 texel coordinates;
  `color` RGB6 (`gpu_3d_renderer.cpp:855-859` reads 6-bit fields). Polygons have 3..10 vertices after clipping; culling is done in the geometry
  stage (`gpu_3d.cpp:545-549`), so every output polygon is drawn. `crossed` quads have vertices 2 and 3 swapped (`gpu_3d_renderer.cpp:613`).
- F3 Buffer words (`gpu_3d_renderer.cpp:220-231, 1129, 1136`): every pixel of the 3D buffer is `BIT(26) | RGB6 | A6 << 18`, including the clear
  colour (clear alpha may be 0). The 2D engine draws a 3D pixel into BG0 only where its alpha is non-zero (`gpu_2d.cpp:489-498`), sampling
  `getLine(line)[x << highRes3D]`; `getLine(line)` with high resolution returns buffer row `2 * line` of a 512-wide layout (`gpu_3d_renderer.cpp:74-113`).
  Display capture reads `getLine` the same way (`gpu.cpp:391-396, 425-438`).
- F4 High-resolution output rule (`gpu.cpp:150-170, 530-534`): with `highRes3D`, each frame keeps a copy of the 512×384 3D buffer; in the output,
  each composited native pixel that has bit 26 is replaced per high-resolution sub-pixel by the 3D buffer's sub-pixel if that sub-pixel's alpha is
  non-zero, else by the composited native pixel; other pixels are doubled. The 3D belongs to engine A's screen (`buffers.top3D = powCnt1 & BIT(15)`).
- F5 Pixel rules of the software renderer (`gpu_3d_renderer.cpp:217-255, 933-1150`):
  - Order: per scanline, polygons with `alpha < 63` or texture format 1 (A3I5) or 6 (A5I3) are deferred and drawn after the others, both in
    submission order (no sorting; the swap's sort bit is not read).
  - Depth: pass if `stored > depth` (smaller is nearer); `depthTestEqual`: pass if `|stored - depth| <= 0x200` (Z) or `0xFF` (W). Z is interpolated
    linearly in screen space (`:968`); W-buffer depth is the perspective-interpolated `w >> wShift`, shifted back (`:959-966`); margin `:974`.
  - A pixel whose final alpha is 0 is never written (`:1107-1109`). There is no alpha test on `DISP3DCNT` bit 2 (bit 2 is not read in the file).
  - Final alpha 63: written as opaque (colour, depth, attributes). Otherwise translucent: written only if the stored pixel is not translucent or
    has a different polygon ID; with blending (`DISP3DCNT` bit 3) and stored alpha non-zero the colour is `stored + (src - stored) * a / 63` and the
    alpha is `max(src, stored)` (`interpolateColor`, `:395-402`), else the source replaces it; depth is written only with `transNewDepth`.
  - Wireframe: polygon alpha 0 draws only edges (`:933-935`), with alpha 63; opaque writes `:1112-1133`, translucent writes `:1134-1148`.
  - Texture blending formulas for modulate, decal, toon, highlight, shadow are at `:1046-1104` (6-bit maths).
  - Post-processing per scanline: edge marking (polygon IDs and depth of neighbours), fog, anti-aliasing (`:256-351`).
- F7 Polygon alpha is 6-bit: `POLYGON_ATTR` alpha `* 2`, plus 1 if non-zero (`gpu_3d.cpp:1279-1280`); 63 is opaque, 0 is wireframe.
  The 2D engine blends with the 3D pixel's alpha (`gpu_2d.cpp:298`), so the read-back alpha matters as much as the colour.
- F6 PICA facts from TWL-HD (console-verified there, `TWL-HD/docs/PHASE4_HARDWARE_FINDINGS.md`, `PHASE5A_V2_RENDERER_DESIGN.md`): clip-space vertices with a
  pass-through shader work; a vertex layout must declare exactly the stride (a gap caused the Phase 4 failure); the depth convention had to be
  re-derived by test; RGBA8 textures need Morton swizzling (`common/twlhd_pica_tex.c`). PICA texture sides are powers of two (8..1024).

## 2. Interfaces
```
// src/core/gpu/gpu_3d_renderer.h (core, no 3DS code)
struct Render3DFrame {                      // read-only view, valid during renderFrame()
    const _Polygon *polygons; int polygonCount; const Vertex *vertices; int vertexCount;
    uint16_t disp3DCnt; uint32_t clearColor; uint16_t clearDepth; const uint16_t *toonTable;
    const uint16_t *edgeColor; uint32_t fogColor; uint16_t fogOffset; const uint8_t *fogTable;
    uint8_t *(*getTexture)(void *ctx, uint32_t address);   // Gpu3DRenderer::getTexture/getPalette (3D texture slots of VRAM)
    uint8_t *(*getPalette)(void *ctx, uint32_t address); void *ctx;
};
struct Render3DBackend {
    // Renders the frame and writes the native samples into `out` (NooDS layout: word (2y) * 512 + 2x for y < 192, x < 256,
    // format BIT(26) | RGB6 | A6 << 18); returns an id of the high-resolution image it kept for the display (0 = none)
    uint32_t (*renderFrame)(void *user, const Render3DFrame &frame, uint32_t *out);
    void *user;
};
// Gpu3DRenderer::setBackend(Render3DBackend *b); Settings::renderer3D: 0 software (default), 1 backend.
```
- With a backend, `drawScanline(0)` builds the view, calls `renderFrame` (one call per frame, on the emulation thread) and stores the returned id;
  `drawScanline(line > 0)` does nothing; `getLine` returns the buffer rows the backend filled. CHOICE: the backend requires `threaded3D = 0`
  (the ctr frontend already sets it; `main_3ds.cpp:198`).
- `Gpu` keeps the id with the queued frame (`Buffers::id3D`, new) instead of copying a 512×384 buffer (`gpu.cpp:530-534` is skipped when a backend
  is set), and a new accessor `Gpu::getFrameNative(uint32_t *rgb8, uint8_t *mask3D, uint32_t *id3D, bool *top3D)` returns the native composited
  frame (256×384), the bit-26 mask per pixel, the id and the 3D screen. The existing `getFrame` stays for the PC.
- `Settings::highRes3D = 1` is set by the frontend with the backend (so F2's 512×384 coordinates are produced); the output merge of F4 is done on
  the GPU (section 7), so the CPU merge in `getFrame` is not used.

## 3. Timing
- CHOICE: `renderFrame` runs synchronously at `drawScanline(0)`. INFERENCE: textures must be read after V-blank, when games have uploaded them
  (on the DS, texture slots belong to the 3D engine during rendering and are written in V-blank); the 2D engine needs line 0 right then.
- Inside `renderFrame` (ctr): `C3D_FrameBegin(C3D_FRAME_SYNCDRAW)`, `C3D_FrameDrawOn(target[id])`, draw, `C3D_FrameEnd(0)`, wait for the 3D engine
  (`gspWaitForP3D`), `GX_DisplayTransfer` of the target to a linear buffer, wait (`gspWaitForPPF`), convert. The display frame of the frontend
  (`main_3ds.cpp` loop) begins only after `runCore` returns, on the same thread, so the two never overlap (FACT: single-threaded loop, `main_3ds.cpp`).
- Budget per frame (INFERENCE, each term measured in M3a with the `P_3D` timer split into stages): texture hashing and decoding (section 6) under
  1 ms in steady state; vertex and draw-list building 0.1 µs per vertex (6144 vertices: 0.6 ms); draw calls after batching (section 5) about 2 µs
  each, at most 200 in typical scenes (0.4 ms); GPU time for at most 2048 polygons at 512×384 under 4 ms; transfer under 1 ms; conversion of the
  49,152 native samples (only these are needed, F3) about 0.3 ms; waiting is the GPU time. Target: at most 15 ms per frame for the SM64DS demo scene.

## 4. Geometry and depth
- Vertex layout (CHOICE, F6): `float4 position, float4 colour, float2 texcoord` = 40 bytes, three attributes, stride 40, no gap. The vertex shader
  passes position, colour and texcoord0 through and computes texcoord1 for the toon lookup (section 5): `u1 = colour.r * 63/64 + 0.5/64`, `v1 = 0.5`.
- Position (CHOICE): `X = (x / 256 - 1) * w`, `Y = (1 - y / 192) * w`, `Z = -d * w`, `W = w` with `d = z / 2^24` (Z-buffer) — the projection lands
  on NooDS's own screen position; the clip region is the full target. Polygons are fans (`v0, vi, vi+1`) after uncrossing (F2).
- Depth (TEST T1): PICA depth range set so `z_ndc = -d` (in [-1, 0]) maps monotonically; the depth function is chosen so smaller `d` wins
  (`GPU_GREATER` or `GPU_LESS`, whichever T1 shows); the depth buffer is cleared to the DS clear depth (`clearDepth == 0x7FFF ? 2^24 - 1 : clearDepth << 9`).
- W-buffer polygons (TEST T2): `dw = w / 2^24` (NooDS compares `w >> wShift << wShift`, i.e. `w` with low bits cleared; INFERENCE: the cleared bits
  matter only for ties). CHOICE: the PICA's W-buffer mode for their batches with clip `Z = -dw`, `W = w` — INFERENCE (from the PICA's W-buffer
  definition, the depth is taken from clip z without the divide, so the stored depth is `dw` interpolated perspective-correctly, which is F5's
  order); scale 1 and offset 0 in the depth map, the same clear depth as Z polygons. T2 decides, trying both signs of the depth-map scale (citro3d's default
  scale may be negative) before the fallback; if both fail, W polygons use the Z path with
  `Z = -dw * w` (screen-linear) and the difference is counted.
- Depth-equal (TEST T3): a depth bias of ±0x200 / 2^24 is not available as a range test on the PICA; CHOICE: `GPU_EQUAL` is not used; the polygon
  is drawn with `GPU_GEQUAL`-or-`GPU_LEQUAL` (the wider of the two by T1) after the previous polygon at the same depth, plus a polygon offset of
  0x200 / 2^24 toward the viewer; T3 measures the share of pixels that differ from F5 on a decal scene.
- Texture coordinates: `u = s / 16 / sizeS`, `v = t / 16 / sizeT` (TEST T4 fixes the V orientation together with the texture upload row order);
  nearest filtering; wrap repeat, mirrored repeat (`flip`), clamp.
- Fill rule: the PICA's own; differences at polygon edges are measured by 9.3 (not fixed in M3).

## 5. Shading, passes, batching
- Colour: vertex RGB6 / 63; alpha = polygon alpha / 63 (F7; 0 → wireframe, section 8).
- Alpha 0 discard: alpha test `GREATER 0` always on (F5: alpha-0 pixels are never written); no DS alpha test (F5).
- Pass 1 (opaque list of F5): depth test, depth write on, no blending, stencil write 1.
- Pass 2 (deferred list of F5), per batch two draws (stencil marks "stored alpha non-zero"; it is initialised to `clearAlpha != 0`, every write sets it):
  draw A with stencil test `== 1`: blending if `DISP3DCNT` bit 3 (colour `src * a + dst * (1 - a)`, alpha `MAX(src, dst)`), else replace; then draw B
  with stencil test `== 0`: replace, stencil write 1. A pass-2 batch never spans two polygon IDs (the ID is part of its state key, below), so the
  A/B pair runs per ID in submission order and a later polygon with another ID is blended over an earlier one as F5 requires. This reproduces
  F5's "stored alpha 0 → source replaces" (draw A first, so B never blends over its own pixels). Depth write in pass 2 = `transNewDepth`. Deviations (counted, section 8): the same-polygon-ID rule for translucent pixels; texels
  of alpha 63 inside deferred polygons follow the translucent depth rule instead of F5's opaque rule.
- Toon table (CHOICE): uploaded each frame it changes as a 32×8 RGBA8 texture (32 entries, `rgba5ToRgba6` then 8-bit) on texture unit 1, nearest
  filtering, clamp. F5 indexes it with the interpolated vertex red (`toonTable[(color & 0x3F) / 2]`, `gpu_3d_renderer.cpp:1067, 1090`), not with
  a texel, so a lookup at texcoord1 (vertex shader, section 4: `r6 = 2k` and `2k + 1` both land inside texel k) reproduces it per pixel
  (INFERENCE: the PICA interpolates `colour.r` in floating point where NooDS interpolates 9-bit integers; the index can differ by one at
  boundaries).
- Texture environment (CHOICE, F5 formulas, 8-bit maths instead of 6-bit; tex0 = the polygon texture, tex1 = the toon table):
  - modulate: stage 0 `tex0 × colour` (RGB and alpha);
  - decal: stage 0 RGB `mix(colour, tex0, tex0.a)` (interpolate with tex0 alpha), alpha `colour.a`;
  - toon (`DISP3DCNT` bit 1 clear): stage 0 RGB `tex0 × tex1`, alpha `tex0.a × colour.a`;
  - highlight (bit 1 set): stage 0 `tex0 × colour` (RGB and alpha), stage 1 RGB `previous + tex1` (add, saturating), alpha `previous`;
  - untextured: the same stages with tex0 replaced by the constant white (modulate gives the colour, toon gives tex1, highlight `colour + tex1`).
- Batching: consecutive polygons of a pass with the same state key (texture, wrap, mode, blend, depth mode, depth write, stencil; in pass 2 also
  the polygon ID) form one draw call (two in pass 2); counters: draw calls and polygons per frame.

## 6. Textures
- Formats 1-7 (A3I5, 4-colour, 16-colour, 256-colour, 4×4 compressed, A5I3, direct) are decoded on the CPU to RGBA8 by functions ported from
  `readTexture` (`gpu_3d_renderer.cpp:404-602`), applied to a whole texture; transparent-0 gives alpha 0.
- Cache: key = (address, palette address, format, sizeS, sizeT, transparent-0); the entry keeps the PICA texture and a 64-bit hash of the source bytes:
  - formats 1, 6: texels (`sizeS × sizeT` bytes) and palette (32 or 8 colours × 2 bytes);
  - 2, 3, 4: texels (`sizeS × sizeT × bpp / 8`) and palette (4, 16, 256 colours × 2);
  - 7: texels (`sizeS × sizeT × 2`);
  - 5 (4×4): texels (`sizeS × sizeT / 4` bytes), the index block data in slot 1 (`sizeS × sizeT / 8` bytes at the address GBATEK gives, as
    `readTexture` computes it), and the palette from the base up to the highest palette offset used by any block plus 4 colours (found while hashing).
  - Re-decode when the hash changes. Budget 16 MB of textures (CHOICE), least recently used eviction.

## 7. Readback and display
- Targets: two 512×512 RGBA8 colour buffers with D24S8 depth-stencil, used as textures (power-of-two sides, F6); rendering uses the 512×384 top
  part (viewport). The id alternates 1, 2 per frame. CHOICE: with a backend, `Gpu` keeps at most one queued frame (a newer frame replaces an
  unread one), so the queued frame's target is never the one being rendered; the ctr loop takes the frame right after `runCore` (FACT:
  `main_3ds.cpp:312-313`, `getFrame` right after each `runCore` call).
- Transfer: `GX_DisplayTransfer` of 512×384 to a linear RGBA8 buffer (TEST T4 fixes byte order and row flip flags); conversion of the native samples
  `(2x, 2y)` to `BIT(26) | (r >> 2) | (g >> 2) << 6 | (b >> 2) << 12 | (a >> 2) << 18` (F3; the clear colour comes out as cleared, as in F3).
- Display (frontend, F4 on the GPU): for engine A's screen, draw the native composited frame as a 320×240 quad (as now); then draw the target `id`
  as a second quad with two textures: tex0 = high-resolution 3D, tex1 = native frame whose alpha is 255 where `mask3D` is set (uploaded with the
  frame); combiner colour = tex0.rgb, alpha = tex0.a × tex1.a; alpha test `GREATER 0`. This is F4's rule: a 3D-marked pixel shows the high-resolution
  sub-pixel where its alpha is non-zero, else the native composited pixel.
- Dump (`dump3d=<frame>`, for 9.3 and 9.4): the same two-quad composition is drawn once at 1:1 (512×384 viewport) into an off-screen 512×512
  target, transferred and written to `sdmc:/noods/dump_<frame>_final.rgba` together with the native samples (`dump_<frame>_native.rgba6`).

## 8. Scope
- Not in M3a/M3b (each counted per frame and logged, so a game's missing effects are visible): edge marking (needs per-pixel polygon IDs), fog,
  shadow polygons (mode 3, mask and non-mask: not drawn at all, so shadow volumes do not paint over the scene), the three of them designed for M3c;
  anti-aliasing, the rear-plane bitmap, wireframe polygons (not drawn; counted), the translucent same-ID rule, 1-dot polygon culling.

## 9. Verification
- 9.1 CPU exactness: traces of `renderer3D = 0` and `= 1` are equal on SM64DS, NSMB, Textured_Cube, helloworld for frames 1..600 (Azahar and console),
  unless the log shows a display capture with the 3D source (then the first differing frame is reported, and the capture count).
- 9.2 Texture decoders (PC unit test): every texel of the decoded texture equals `readTexture` for each format, sizes 8..1024 per side, random VRAM
  and palettes, both transparent-0 settings.
- T1-T4 (console and Azahar, a libnds test ROM `gx3dtests`, M3a): T1 two overlapping Z polygons with known depths (nearer must win, both orders);
  T2 two W-buffer polygons crossing in depth; T3 a decal on a wall (depth-equal); T4 an asymmetric texture and a corner-marked polygon to fix V and
  row order; T5 translucency: a translucent polygon over clear alpha 0, over clear alpha 31 and over an opaque polygon, two overlapping translucent
  polygons with different IDs, each with `DISP3DCNT` bit 3 on and off and `transNewDepth` on and off. Each test has an expected native image from the software renderer; pass: 9.3 criteria.
- 9.3 Image comparison (native samples): reference = NooDS software renderer with `highRes3D = 1`, same frame (PC bench dumps; same traces by 9.1);
  candidate = the backend's native samples, dumped on the console or in Azahar (`dump3d=<frame>` option: writes the native 256×192 samples and
  the final composited high-resolution image to `sdmc:/noods/`). Denominator: pixels covered (alpha non-zero) in either image. Criteria: coverage
  mismatch at most 2 % of the denominator; colour difference above 4 (any of R, G, B, A in 6 bits, F7) at most 5 %. Applied to Textured_Cube, the SM64DS title
  scene, the NSMB title scene, and T1-T5.
- 9.4 Final image: the composited 512×384 image of the dump (section 7) against NooDS's PC `getFrame` output with
  `highRes3D = 1` for the same frame: the same two criteria over all 512×384 pixels of engine A's screen.
- 9.5 Speed: `P_3D` per frame on the console, SM64DS demo scene; target at most 15 ms (section 3); the stage split is logged.

## 10. Milestones
| Step | Content | Exit criterion |
|---|---|---|
| M3a | Interfaces (2), geometry and depth (4), passes, blending, stencil rule, alpha discard (5), targets, transfer, conversion, display (7), `dump3d`, `gx3dtests` | 9.1; T1-T3, T5 and the readback-orientation part of T4 (untextured corner-marked polygon), and the untextured parts of Textured_Cube by 9.3; 9.5 measured and reported |
| M3b | Textures (6), texture environment (5) | 9.2; T4; 9.3 on Textured_Cube, SM64DS title, NSMB title; 9.4 on the same; 9.5 at most 15 ms |
| M3c | Fog, shadow, edge marking (designed then) | separate design addendum with its own criteria |

## 11. Risks
- Textures streamed during rendering (written between line 0 and line 191) are missed: a debug option hashes the used textures again at line 191
  and counts changes.
- Depth precision and the depth-equal approximation (4) may produce Z-fighting differences; T1-T3 and 9.3 measure them.
- Translucency deviations (5) in scenes with stacked translucency.
- If the conversion or the transfer exceeds the budget, the native samples can come from a second `GX_DisplayTransfer` with 2×2 downscaling into
  a 256×192 buffer (that averages instead of sampling; 9.3 decides whether it is acceptable).

## 12. Implementation status (2026-11-30)
- Done: interfaces (2), geometry and depth with the Z path for all polygons (W-buffer polygons use the fallback `Z = -dw * w`; T2 not run),
  passes, stencil rule, alpha discard (5), textures with the cache and all environments (6), readback and the native samples (7), the display
  merge, `dump3d`. Deviations from 7 (CHOICE after console GPU hangs): one ordinary 512 × 384 render target instead of two texture targets; the
  transfer engine writes the linear buffer and a tiled copy in normal memory; the merge sets that copy's alpha on the CPU (255 where F4's rule
  shows the high-resolution sub-pixel) and draws it with citro2d instead of a two-texture shader; position and texture coordinates in two vertex
  buffers (32 + 8 bytes).
- Console GPU hangs (random step, no recovery but a reboot): the cause was the command list before `C3D_SyncDisplayTransfer` reaching the GPU
  unflushed (`C3D_FrameEnd(GX_CMDLIST_FLUSH)` skips the linear-heap flush, and the transfer's own split does not flush); fixed by
  `C3D_FrameSplit(GX_CMDLIST_FLUSH)` before each transfer. A standalone probe (`hwtest-staging/picaprobe`, the devkitPro textured_cube sample plus
  the backend's pieces) passed every stage on the console, also inside the NooDS process before and after the core was created.
- Results: Azahar, Textured_Cube frame 100: coverage equal to the software renderer (8,464 of 8,464 pixels), colour difference above 4 in 1.25 %
  of the covered pixels (7.3 % of the cube's pixels); SM64DS frame 200: 735 of 755 3D pixels in both, 0.27 % colour difference. Console: CPU traces
  equal to the software renderer's (9.1) for 422 frames of Textured_Cube and 600 frames of SM64DS; SM64DS demo scene: 3D 10.6 ms per frame (101 ms
  before), 9.2 frames per second (5.0 before); 2D (27.9 ms per frame) is now the largest cost.
- T1-T5 (`tools/gx3dtests`, scenes T1, T2, T3, T4, T5a with blending, T5b without; 3D frames 30, 90, ..., 330): native samples equal to
  the software renderer's (coverage and colour, 0 differing pixels) in Azahar and on the console. W-buffer polygons now use the PICA's W-buffer
  mode with clip z = -w / 2^24 (T2 decided it; the Z path gave 30 % of T2's polygon pixels in the wrong order).
- SM64DS title (3D frame 200, Azahar): 725 of 755 polygon pixels in both (the 30 others on right and bottom edges: fill rule, not fixed in M3),
  colour difference above 4 in 0.27 % of the covered pixels. Console with the W-buffer mode: CPU trace equal for 600 frames, 9.2 frames per second.
- Open: 9.2 as a separate unit test (the decoders call the software renderer's own texel function, so only the swizzle and the V orientation
  are new; T4 covers both), 9.4 final-image comparison, fog/shadow/edge marking (M3c).

## 12a. Speed work after M3 (console, SM64DS demo scene, 2026-11-30)
| Step | Frames per second |
|---|---|
| Software 3D, interpreter | 5.0 |
| PICA 3D (renderer3d=1) | 9.2 |
| 2D scanlines on core 2 (thread2d=1), no V-blank wait in the display loop | 11.6 |
| High-resolution merge on the GPU (mask texture and alpha test; the earlier hang was the command-list flush) | 12.9 |
| Memory read/write as one load/store; inlined 2D pixel helpers (gprof) | 13.5 |
| `jit=0` instead of `jit=2` (the JIT is slower in SM64DS: short blocks, many dispatcher exits) | 15.4 |
| Asynchronous 3D: `renderFrame` submits at NooDS's own time (48 scanlines ahead, scanline 215), `finishFrame` waits and converts at the start of scanline 0 on the emulation thread (3.2 ms wait left of 7.3) | 16.6 |
Every step: CPU traces equal (600 frames) and, for 2D changes, frame CRCs equal on six ROMs on the PC. Rejected: an engine B worker on core 1
(`thread2d=2`, 11.5 frames per second: the system core is shared). Defaults since then: `renderer3d=1`, `thread2d=1`, `jit=0`. A GPU 2D compositor (B2) is not
started: per-scanline register effects would have to be reproduced on the GPU.

## 13. Review log
Fable reviews (claude-review, model claude-fable-5-2): revision 1 FAIL (13 defects: the reviewer could not read the sources; contradictions in coverage,
blending, display, conversion, mapping, interfaces, labels, verification), revision 2 FAIL (alpha scale, translucency test, runnable final-image check,
highlight colours, W-buffer clip z, queue length, shadow scope, line numbers), revision 3 FAIL (pass-2 batches across polygon IDs), revision 4 FAIL
(a second vertex colour cannot reach the combiners: toon table as a texture on unit 1), revision 5 PASS (note: the toon index offset can shift the index
by one at fractional reds; 9.3 measures it).
Section 14 (M3c shadow polygons), Fable reviews: revision 1 FAIL (6 defects: missing deviations D1/D3/D5, D2 wording, placement of alpha-63
shadow polygons, T6 could not detect a missing P1 or reach step b), revision 2 FAIL (D2 per scanline with its counter, D1 with a polygon of
another kind between batches), revision 3 PASS (notes: D6's parenthetical does not hold for depth-equal masks, covered by D5; a state with
clear alpha 1..30 may change towards the reference through the new clear code).
Section 16 (M3c fog), Fable reviews: revision 1 FAIL (8: wShift applied twice, shadow fog-0 marks, four missing deviations, the DF1
condition, R1 at step 0, verification gaps), revision 2 FAIL (4: depth-writing deferred batches in G1, the PICA's single stencil reference,
the LUT's 11-bit value, T10 testing almost nothing), revision 3 FAIL (2: fog-0 shadow marks, batches not split by the fog bit),
revision 4 PASS.

## 14. M3c addendum A: shadow polygons (2026-12-01)
Reference semantics (the software renderer, `gpu_3d_renderer.cpp`, mask group tracking and the shadow pixel tests in `drawPolygon`):
- S1 Mask polygon (mode 3, ID 0): never drawn. It sets the pixel's shadow bit where its depth test FAILS (the stored depth is nearer or equal;
  depth-equal polygons: outside the margin). No depth or colour write. The shadow bits are cleared at the start of each group of consecutive
  mask polygons (NooDS per scanline: the previous polygon drawn on that line was not a mask polygon).
- S2 Non-mask shadow polygon (mode 3, ID 1..63): drawn only where its depth test passes, the shadow bit is set, and the ID of the opaque polygon
  stored at the pixel differs from its own ID. Colour: the vertex colour, with a texture the decal formula (texel alpha, polygon alpha kept);
  then the normal write rules (alpha < 63: translucent write with blending and the translucent ID rule; alpha 63: opaque write). NooDS does
  not clear the shadow bit when it draws.
- The anti-aliasing back layer (`depthPass[1]`, shadow bit 1) is not modelled; the backend has no back layer (section 8).

Stencil layout (replaces the one of section 5 and the clear in `renderFrame`): bits 0-6 hold a state code, bit 7 the shadow bit.
Code 0 = stored alpha 0 (clear alpha 0, nothing written yet), 1 = alpha non-zero and no translucent ID, 2 + id = last written by a translucent
polygon with ID `id` (0..63, so at most 65). The old layout (bit 7 alpha non-zero, bits 0-6 ID + 1) had no free bit; the new one keeps the
same states because stored alpha 0 never comes with a translucent ID (a translucent write leaves alpha > 0, F5).
- Clear: code 0 if the clear alpha is 0, 2 + clear polygon ID if it is 1..30 (NooDS's clear sets the translucent bit and both stored IDs to
  the clear ID, `drawScanline1`; the old layout did not model this: a translucent polygon with the clear ID was drawn over such a clear plane),
  1 if it is 31; shadow bit 0.
- Opaque batches: stencil ALWAYS, REPLACE 1 under write mask 0x7F (the shadow bit is kept).
- Translucent batches, code T = 2 + id: Draw B: test EQUAL 0 under mask 0x7F, INVERT under write mask T (0 becomes T); Draw A: test
  NOTEQUAL T under mask 0x7F, REPLACE T under write mask 0x7F. (Same decisions as before; T5 must stay exact.)

Passes for shadow polygons (frames without mode-3 polygons draw exactly as before). Placement: a mode-3 polygon is drawn where the list
puts it, like any other polygon: alpha 63 without a translucent texture format in the opaque pass, otherwise in the deferred pass (section 5;
the software renderer draws the same order). "List order" below is the draw order: the opaque pass, then the deferred pass.
- P1 Group start: before a mask batch whose previous polygon in list order is not a mask polygon (not before the first mask
  polygon of the frame: the clear already gives 0): a full-screen rectangle (6 vertices appended to the vertex buffer, w = 1), depth test
  ALWAYS without depth write, colour kept (blend ZERO, ONE for colour and alpha), alpha test off, stencil ALWAYS, REPLACE 0 under write mask 0x80.
- P2 Mask batch: the polygon's depth function (LESS, or LEQUAL for depth-equal) without depth write, colour kept as in P1, alpha test off,
  stencil ALWAYS with reference 0x80, operations (fail KEEP, depth-fail REPLACE, pass KEEP) under write mask 0x80.
- P3 Non-mask batch (consecutive non-mask polygons with the same ID, depth rule, texture and alpha class), ID N, code T = 2 + N (alpha < 63) or
  T = 1 (alpha 63):
  - a. Opaque ID rule: the opaque-pass batches with ID N are drawn again with depth test EQUAL, no depth write, colour kept, their own
    texture and alpha test, stencil ALWAYS, ZERO under write mask 0x80: a pixel whose stored depth is that of an opaque polygon with ID N loses
    the shadow bit. In frames with shadow polygons the opaque-pass batches are split by polygon ID (they are not otherwise).
  - b. Translucent ID rule (alpha < 63 only): full-screen rectangle as P1, stencil EQUAL (0x80 | T) under mask 0xFF, ZERO under write mask 0x80.
  - c. Draw B: stencil EQUAL 0x80 under mask 0xFF (shadow bit set, stored alpha 0), INVERT under write mask (0x80 | T): the pixel gets code T and
    loses the shadow bit; blend: replace.
  - d. Draw A: stencil NOTEQUAL T under mask 0x80 (the reference's bit 7 is 0, so this passes exactly where the shadow bit is set), REPLACE T
    under write mask 0xFF: code T, shadow bit cleared; blend as Draw A of section 5 (alpha 63: replace).
  - Both draws: the polygon's depth function, depth write when alpha is 63 or `transNewDepth`, alpha test GREATER 0, texture environment: decal
    for a textured mode-3 polygon (S2), vertex colour without a texture.
- Clearing the shadow bit on drawn pixels (c, d) is what keeps two polygons of one batch from blending twice at one pixel without a second
  stencil field.

Deviations from S1/S2 (each counted per frame in the log, so a game that hits them is visible):
- D1 Steps a, b, c and d clear the shadow bit screen-wide for the batch's ID (a: opaque pixels of ID N, b: pixels last written by translucent
  ID N, c/d: drawn pixels), while NooDS keeps it. A later non-mask batch of the same mask group with another ID or another alpha class is
  therefore not drawn on those pixels where NooDS may draw it; so is a later batch with the same ID and alpha class where a polygon of
  another kind drawn in between changed the stored ID (for example a translucent polygon with ID M over a pixel the first batch drew).
  Non-mask batches of one ID and alpha class with no other polygon between them behave as in NooDS (its ID rules stop them on the same
  pixels). Counter: mask groups with non-mask batches of more than one (ID, alpha class), or with a polygon that is not a non-mask shadow
  polygon between two of their non-mask batches.
- D2 P1 clears the shadow bits at every mask group start in list order on the whole screen. NooDS clears a scanline only when a mask
  polygon is drawn on it and the previous polygon drawn on that scanline was not a mask polygon. It keeps an earlier group's bits on
  (i) scanlines the new mask polygon does not cover, and (ii) scanlines where no other polygon lies between the two mask groups. Counter: the
  CPU mirrors NooDS per scanline from the polygons' Y ranges in list order (per line: "bits of a mask group may be present" and "the
  previous polygon on this line was a mask polygon") and counts a P1 when some line holding bits of an earlier group would keep them
  in NooDS.
- D3 The opaque ID rule (a) finds the opaque polygon by equal depth. Not excluded although NooDS excludes: a pixel whose depth was later
  replaced by a translucent polygon with `transNewDepth`, and opaque pixels of deferred polygons (translucent-texture formats with texel
  alpha 31). Excluded although NooDS does not: a pixel where an opaque polygon with another ID stored exactly the same depth over an ID-N
  polygon (a coplanar depth-equal decal). Counter: frames with a non-mask batch of ID N and a depth-equal opaque batch with another ID.
- D4 Anti-aliasing back layer: not modelled (as everywhere in the backend).
- D5 Depth-equal mode-3 polygons use the LEQUAL approximation of T3 instead of NooDS's margin (0x200, W-buffer 0xFF); for masks this can
  invert coverage near the stored depth. Counter: depth-equal mode-3 polygons per frame.
- D6 The clear plane's polygon ID is stored as its opaque ID in NooDS: a non-mask polygon with the clear ID is not drawn over cleared pixels
  there, but step a does not exclude them (a mask can only fail against cleared pixels when the clear depth is below the maximum).
  Counter: frames with a non-mask batch whose ID is the clear ID and a clear depth below 0x7FFF.

Verification:
- V1 `gx3dtests` scene T6 (3D frames 361..420, compared at 390), manual translucent sort, in this order: an opaque floor (ID 1), an opaque
  object with ID 5 (must stay unshadowed: a), an opaque object with ID 2 (shadowed), a translucent quad with ID 5 inside the first volume (must
  stay unshadowed: b); mask 1 (a quad behind everything, also over a part of the clear background, which must stay unshadowed), non-mask 1
  (untextured, ID 5, alpha 16) narrower in x than mask 1 on the same scanlines, so a strip of mask 1's area keeps its shadow bits; mask 2 (a
  second group, right; it covers every scanline of the strip), non-mask 2 (textured, decal, ID 6, alpha 20) over mask 2's area and over the
  strip, which must stay undrawn (P1; on those scanlines mask 2 is drawn and non-mask 1 lies between the groups, so D2 does not apply and
  the D2 counter stays 0). Pass: native samples equal to the software renderer (coverage
  and colour, 0 differing pixels) on the console; T1-T5 still exact.
- V1b `gx3dtests` scene T7 (3D frames 421..480, compared at 450) for the clear code: clear alpha 16 and clear polygon ID 7, then two
  translucent quads over the clear plane, ID 7 (must not be drawn) and ID 8 (blended). Pass as V1.
- V2 Game scenes with shadows (SM64DS, NSMB, Pokemon B2; console states saved by the owner with ZL): 9.3 criteria against the PC software
  renderer; the two states of 2026-12-01 (no shadow polygons) give the same numbers as before (2.7 %, 0.2-0.6 %).
- V3 Speed: SM64DS state check (`tools/statecheck.sh`) not below 16.4 frames per second (16.7 before).

Status (2026-12-01): implemented as designed (`pica3d.cpp`; counters in the log line "pica3d per second", `shadow N (deviations D1 .. D6)`).
- V1/V1b, console: T1-T7 native samples equal to the software renderer (0 differing pixels in each of the eight scenes). Mutation check
  (`p3ddebug=896`: P1, a and b left out): T6 differs in 12.5 % of the pixels, at the ID-5 object (a), the translucent ID-5 quad (b) and the
  strip (P1); the deviation counters stay 0 in T6.
- V2: the two states of 2026-12-01 give the same numbers as before (SM64DS 2.7 %, Pokemon B2 0.2-0.6 %, no coverage mismatch in SM64DS);
  game scenes with shadows are open (states from the owner).
- V3: 16.5-17.0 frames per second in the SM64DS state check (16.7 before).

## 15. Row sampling offset (2026-12-01)
NooDS evaluates polygon edges at the row (y), the PICA at sample centres (y + 0.5). Under nearly horizontal top edges the PICA covered an
extra row whose texture coordinates (with the half-sample correction of section 12) lay outside the polygon: a dark one-row line from the
texture's opposite edge (owner report, Pokemon B2 overworld; hi-res row 74, about 34 samples). The geometry is now moved down by 7/16 row
and the texture correction is 0.5 * d/dx + 1/16 * d/dy. A full half row lost the top rows of axis-aligned polygons (a centre exactly on an
edge is outside for the PICA): T1-T7 differed in 0.2-0.9 % of the pixels; with 7/16 they are exact again. `p3ddebug=1024` restores the old rule.
Console, one-row streaks in the 3D samples of that scene: 128 before, 41 after (the software renderer itself has 33); Pokemon B2 state of
2026-12-01 morning: coverage mismatch 0.32 -> 0.23 %, colour 0.5 -> 0.33 %; SM64DS state unchanged (2.7 %); the overworld scene's colour
difference rose from 1.0 to 1.15 % (mostly single samples along sloped edges).

## 16. M3c addendum B: fog (2026-12-01)
Reference semantics (the software renderer, `finishScanline` fog block and the attribute writes in `drawPolygon` / `drawScanline1`):
- R1 Fog is a post-process when DISP3DCNT bit 7 is set: each pixel whose attribute fog bit (bit 13) is set is blended with the fog colour by
  a density from its FINAL stored depth: `offset = depth / 0x200 - fogOffset`, `step = 0x400 >> shift` (DISP3DCNT bits 8-11),
  `n = step > 0 ? offset / step - 1 : (offset > 0 ? 31 : 0)`; then n >= 31: table[31]; n < 0 or step 0: table[0]; else linear between
  table[n] and table[n + 1] by `offset % step` (so with step 0: table[31] for offset > 0, else table[0]); density 127 counts as 128.
  Colour (6-bit): `(fog * d + pixel * (128 - d)) / 128` per channel, alpha as well; with DISP3DCNT bit 6 ("alpha only") only the alpha.
- R2 Fog bit: the clear plane's from CLEAR_COLOR bit 15; an opaque write sets the polygon's bit; a translucent write ANDs the pixel's bit
  with the polygon's (a fog-0 translucent polygon removes fog from the pixel, a fog-1 one keeps what was there).
- R3 The stored depth is the Z value or, for W-buffer polygons, the interpolated `w >> wShift` shifted back (the real w with low bits
  cleared); translucent polygons change it only with `transNewDepth`. The anti-aliasing back layer is fogged too (not modelled, section 8).

PICA facts used (citro3d `fog.c`, 3dbrew): the fog unit acts on the combiner output before blending, RGB only:
`out = f * combiner + (1 - f) * fogColour`, f from a 128-entry LUT (value + difference, linear inside an entry) indexed by
`depth * 128` with `zFlip` false, depth being the fragment's depth-buffer value in [0, 1]. The backend stores Z as z / 2^24 and W as the
unshifted vertex w / 2^24 (section 12), i.e. R3's depth / 2^24 in both modes, so one LUT serves Z and W. V1 checks the index, the W
case and the colour format on the console.

Design: after all polygons (only if bit 7 is set and bit 6 is clear) a fog post-pass. The stencil is free at this point (no more ID or shadow
tests) and is reused as a per-pixel fog code: 0 none yet, 1 fog bit 0, 2 fog bit 1, 3 fogged. In frames that run the post-pass the batches
are also split by the polygon's fog bit, in both passes, so each batch has one fog bit; other frames batch exactly as before. Mask batches
(mode 3, ID 0) take no part in G1 or G2: they write neither colour nor depth.
- G0 Full-screen rectangle (section 14's): stencil ALWAYS, REPLACE 0 under 0xFF; colour kept, depth ALWAYS without write.
- G1 Fog bit, in list order (R2): first the clear plane (a full-screen rectangle at depth cd / 2^24 - 2^-16 with LEQUAL, cd the 24-bit clear
  depth: it passes where the stored depth is still the clear depth; the 2^-16 margin is representable in the PICA's 24-bit floats, and
  polygons stored within it are overwritten by their own G1 draw below); then every opaque batch with depth EQUAL; stencil ALWAYS with
  reference 2 (fog 1) or 1 (fog 0), REPLACE under 0xFF, so the last owner of the stored depth decides, also for a depth-equal decal on its
  wall. Then the deferred batches in list order:
  - fog 0, translucent (not shadow): LEQUAL, ALWAYS reference 1, REPLACE (the AND; a nearer fog-0 polygon written later still wins);
  - fog 0, non-mask shadow with alpha 63 or `transNewDepth`: EQUAL (they wrote their depth where they were drawn), ALWAYS reference 1,
    REPLACE; other fog-0 non-mask shadow batches: nothing (DF3);
  - fog 1, non-mask shadow with alpha 63 (an opaque write): EQUAL, ALWAYS reference 2, REPLACE (exact);
  - fog 1 with `transNewDepth` (translucent, or non-mask shadow below 63): EQUAL, stencil EQUAL 0 under 0xFF, INVERT under write mask 0x02
    (0 becomes 2): the underlying owner no longer matches the final depth, so its code is unknown and assumed 1 (DF7); a code set by an
    earlier deferred draw stays;
  - other fog-1 deferred batches: nothing (the AND keeps the code).
  All G1 draws: their texture and alpha test, colour kept, no depth write. (The PICA uses one reference value for the test and REPLACE,
  hence the test ALWAYS with the written value as reference, and INVERT where a test value is needed.)
- G2 Apply, once: the clear rectangle (if its fog bit is set), the opaque batches with fog 1, the deferred batches with fog 1 and
  `transNewDepth`, and the non-mask shadow batches with fog 1 and alpha 63 or `transNewDepth`; depth EQUAL (rectangle LEQUAL), no depth
  write, their texture and alpha test (stage 0/1 as drawn, a stage 2 replaces RGB by black and passes alpha), fog unit on with colour white
  and LUT L(z) = 1 - D(z) / 128, so the fog output is D / 128; blend RGB (CONSTANT_COLOR, ONE_MINUS_SRC_COLOR) with the blend colour = the
  DS fog colour (RGB5 to 8 bit): pixel * (1 - D/128) + fog * D/128; alpha (ZERO, ONE); stencil EQUAL 2 under 0xFF, INVERT under write
  mask 0x01 (2 becomes 3: each pixel once, also where two owners share a depth). Only the owner matching the final depth passes EQUAL.
- LUT: built on the CPU from the DS table, offset and shift (R1's D at the 129 entry borders depth = i * 2^17, i = 0..128), rebuilt only
  when they change; one LUT for Z, W and the clear rectangle. The value field is 11-bit: `FogLut_FromArray` clamps L to 0x7FF / 0x800 (it does
  not wrap), so D = 0 leaves a residual fog of 1/2048, below one 8-bit step; the differences are computed from the clamped values.
- Fog off again after the post-pass and in `restoreState` (citro2d does not reset it).

Deviations (counted per frame, logged with the others):
- DF1 Alpha is not fogged (the fog unit is RGB only). Counter: frames with fog where the fog alpha is below 31, or bit 6 is set ("alpha
  only": then nothing is drawn), or the clear plane has the fog bit and a clear alpha below 31, or deferred batches exist (their pixels'
  alpha below 63 rises towards the fog alpha in NooDS).
- DF2 LUT resolution: 128 linear entries against the DS's 32 entries placed at `fogOffset + (n + 1) * step`; where a DS border falls inside a
  PICA entry the density is smoothed (W-buffer scenes, whose w values are small against 2^24, use few entries). Logged: the largest
  |D - LUT| over all depths (of 128), computed when the LUT is rebuilt.
- DF3 Non-mask shadow batches with fog 0 are not marked in G1 (their pixels are known only during the shadow passes). Counter: frames with
  fog-0 non-mask shadow batches.
- DF4 A fog-0 translucent polygon is marked where its depth test passes against the final stored depth: also where the translucent ID rule
  stopped it, and not where a later, nearer `transNewDepth` polygon replaced the depth (NooDS: the AND keeps 0, the backend fogs it).
  Counter: frames with fog-0 deferred batches together with fog-1 `transNewDepth` deferred batches, or with fog-0 deferred batches at all
  (one counter, two causes logged separately).
- DF5 Opaque texels of deferred polygons (translucent-texture formats, polygon alpha 31, no `transNewDepth`): NooDS stores their depth and
  fog bit; the backend writes no depth there, so the pixel keeps the underlying owner's code and depth. Counter: frames with fog and such
  batches.
- DF6 8-bit colour maths instead of 6-bit (`/128` rounding): differences up to 1 (6-bit) per channel.
- DF7 A fog-1 `transNewDepth` deferred polygon over a fog-0 opaque pixel or a clear plane with fog bit 0 is fogged (G1 assumes the lost
  underlying code is 1); NooDS's AND leaves it unfogged. Counter: frames with fog-1 `transNewDepth` deferred batches together with fog-0
  opaque batches or a clear plane with fog bit 0.

Verification (T8-T10 use clear alpha 31; new scenes extend the gx3dtests cycle to 11 scenes, T1-T7 keep their frames):
- V1 `gx3dtests` T8 (3D frames 481..540, compared at 510): orthographic projection with far 2.0; fog on, shift 0 (step 1024), offset 0x400
  (DS borders on PICA entry borders), table rising 0, 4, ..., 124, fog colour (31, 16, 8), alpha 31; clear depth 0x6000 with the clear fog
  bit, and an opaque quad behind the clear depth (hidden). Opaque fog-1 quads at five depths, an opaque fog-0 quad, a fog-1 quad sloped in
  depth, a translucent fog-0 quad over a fog-1 quad (no fog there), a translucent fog-1 quad over the clear plane (fogged at the clear depth),
  a translucent fog-1 `transNewDepth` quad over a fog-1 quad (fogged at its own depth), a depth-equal fog-1 decal on a fog-1 wall (fogged
  once) and a depth-equal fog-0 decal on a fog-1 wall (unfogged), a textured fog-1 quad with transparent texels in front of a fog-1 quad at
  another depth (the far quad fogged at its depth through the holes), and a fog-1 quad at z -0.15 (depth below `fogOffset + step`, D = 0:
  unfogged, catches a wrapped LUT value). Pass: 9.3 colour difference above 4: 0 pixels; coverage mismatch 0.
  Mutation check (debug bits): leaving out the G1 fog-0 marks, the clear rectangle, or the once-only code (G2 test ALWAYS) must each make
  T8 fail at the corresponding quad.
- V1b T9 (3D frames 541..600, at 570): perspective projection, W-buffer, fog-1 quads at distances 0.5, 8, 100 and 1000 (w 0x800, 0x8000,
  0x64000, 0x3E8000: wShift -4, 0, +4, +8), shift 2 (step 256 = one PICA entry), offset 0, table 20 + 3n. Pass: per-channel difference at
  most the logged DF2 maximum * 63 / 128 + 1, coverage mismatch 0.
- V1c T10 (3D frames 601..660, at 630): the T8 geometry with shift 1 (step 512) and offset 0x123 (DS borders inside PICA entries; the
  ramp covers depth / 0x200 = 0x323..0x4123, about 2.5-51 % of the range, where five of the quads lie), table min(n * n / 2, 127) (non-linear,
  so the smoothing inside PICA entries shows). Pass rule as V1b.
- V2 T1-T7 unchanged (0 differing pixels); the saved SM64DS and Pokemon B2 states (no fog) unchanged.
- V2b A game scene with fog (DISP3DCNT bit 7; a state saved on the console by the owner when one is found): 9.3 against the software
  renderer, the DF counters reported. Open until such a state exists.
- V3 Speed: SM64DS state check not below 16.4 frames per second (no fog: the post-pass is skipped); on the V2b state the frames per second
  with the post-pass on and off (debug bit) are reported.

Status of section 16 (2026-12-01): implemented as designed (`pica3d.cpp`, log line "pica3d fog per second" with DF1-DF7).
- V1/V1b/V1c, console: T8 and T9 colour difference above 4: 0 pixels, coverage mismatch 0, largest channel difference 1 (DF6); T10 largest
  channel difference 2 with DF2 maximum 3/128 (allowed 3 * 63 / 128 + 1 = 2.5). Mutation check on T8: leaving out the fog-0 marks
  (`p3ddebug=2048`) fogs the translucent fog-0 quad (1.6 % of the pixels differ), the clear rectangle (4096) leaves the clear plane and the
  translucent quad over it unfogged (38.9 %), the once-only code (8192) fogs the fog-1 decal twice (2.1 %).
- V2: T1-T7 unchanged (0 differing pixels); the SM64DS and Pokemon B2 states unchanged. V2b (a game scene with fog) is open.
- V3: 16.8 frames per second in the SM64DS state check.
