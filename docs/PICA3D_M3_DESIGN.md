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

Speed work in SM64DS gameplay (2026-12-02; the owner's state of 2026-12-02 loaded with `state=1`, no input, `jit=0`, loops per second
averaged over seconds 20-38). Breakdown of a loop before the work (67 ms; `taskprof=1` times every scheduled task by type): CPUs about 36 ms
(the rest of the core time), scanline 256 11.6 ms (8.9 of it waiting for the 2D thread), geometry commands 9.2 ms (729 batches),
scanline 355 5.8 ms (3D submission and the wait for the PICA), GXFIFO DMA 3.9 ms, SPU samples 0.9 ms. The JIT (`jit=2`) is slower here
as well (10.8 against 13.0 loops per second: ARM9 runs average 3.5 units, most instructions are interpreted).
| Step | Loops per second |
|---|---|
| Before (no profiling options) | 13.0 |
| Geometry FIFO as a ring buffer (`std::deque` allocated chunks), command parameters in a fixed array (`std::vector` per command) | 13.6 with task timing off, geometry 9.4 -> 6.7 ms |
| Polygons with every vertex inside all six clip planes skip the clipping passes (the passes return them unchanged); GXFIFO DMA writes call `writeGxFifo` directly | geometry 6.7 -> 5.7 ms |
| Profiling clock reads only with `prof=1`, `taskprof=1` or `sliceprof=1` (on the 3DS each read is a system call; the always-on scopes read it several thousand times per loop) | 13.9 |
Each step: PC frame traces (screen CRCs and CPU state per frame, fixed RTC) equal to the committed build for 600 frames of six ROMs and
three game states (SM64DS, Pokemon B2, NSMB); console 3D dumps of the SM64DS and Pokemon B2 states unchanged.
Found: the GPU takes 6.6 ms per 3D frame in this state (`C3D_GetDrawingTime`, logged as "pica3d gpu ms per frame"; the transfer to the
linear buffer and the copy for the merge about 0.9 ms each), but only about 1 ms of emulation passes between the submission at scanline 215
and `finishFrame` at scanline 0, so the emulation waits about 5.5 ms per 3D frame. Not yet changed (it needs a design): an earlier
submission with the inputs checked at scanline 215, or one frame of 3D latency.

## 12b. Speed: unchanged engine B scanlines and unchanged screens (2026-12-02, revision 2)
Measured first (SM64DS gameplay state, `taskprof=1`): the 2D thread needed 17.3 ms per frame, about two thirds of it for engine B (the
bottom-screen map, unchanged for seconds), and the emulation waited 8.8 ms per loop for it at the H-blank synchronisation; the frontend's
`getFrameNative` took 7.6 ms per loop (both screens converted RGB6 -> RGB8, the 3D mask and the byte-swapped upload copy, every frame);
the CPUs execute only about 90,000 (ARM9) and 26,000 (ARM7) instructions per frame there (PC histogram), so instruction interpretation is
not where the time goes.

A. Engine B scanline skip (`Settings::skipStatic2D`; on in the 3DS frontend, option `skip2d=0` turns it off; off in the desktop builds).
- Inputs of an engine B scanline: its registers 0x4001000-0x400107F, VRAMCNT (bank assignment, extended palettes), POWCNT1, the contents
  of the VRAM banks mapped to engine B BG and OBJ (0x6200000, 0x6600000), palette 0x5000400-0x50007FF, OAM 0x7000400-0x70007FF, the line
  number, and state carried from line to line within a frame: the affine internal reference points (reloaded from BGxX/Y at the end of
  scanline 262, advanced once per drawn affine/extended/large BG line, reloaded by a BGxX/Y write), the window line flags (they carry over
  the frame boundary for a wrapped WINxV), and the OBJ window bit (bit 24) read from the engine's own framebuffer line, which display mode
  0 fills with 0xFFFFFFFF. Nothing else is read (no 3D, no capture into engine B). Precondition: every frame is drawn (`frameskip` 0; with
  frame skipping nothing is skipped).
- Change stamp: `Gpu::lineCount` counts scanlines; `Gpu2D::lastChange` (engine B) is the stamp of the last change, never moved back. An
  ordinary change sets it to the current line; a change that also makes the next frame's lines differ from this frame's is stamped 263
  lines ahead. Changes:
  - ARM9 writes (CPU, DMA, JIT stores) that change bytes of palette B or OAM B (compared before writing in `writeFallback`), or of a VRAM
    page mapped to engine B (these pages get no write pointer in the ARM9 maps while the skip is on, so every write reaches
    `writeFallback`; a page with overlapping banks counts on every write): ordinary.
  - I/O writes that change a byte of the engine B registers, VRAMCNT or POWCNT1 (a shadow of the last written byte, invalidated on state
    load): ahead, also in V-blank (window flags and the OBJ window bit carry over into the next frame; in the visible lines the affine
    trajectory of the rest of the frame differs from the next frame's). Two cases compare the stored state instead of the byte:
    BGxX/Y (`Gpu2D::writeBgX/Y`: a write that changes the register, or in the visible lines the internal point, marks ahead when visible;
    in V-blank an unchanged register leaves the next frame unchanged because the internal point is reloaded before line 0) and
    WIN0H/WIN1H (`Gpu2D::writeWinH` swaps X1/X2 when X1 > X2, so a same-value byte write can change the window: a change of X1, X2 or
    the flip flag marks ahead).
  - State load: ahead (the internal points are not in the state, and the framebuffer lines are from before the load), and the shadows are
    invalidated.
- Skip rule: engine B's line L is drawn at line counter G; it is skipped iff `(int32)(G - lastChange) > 263`, i.e. no change since the
  previous drawing of line L at G - 263 (a stamp ahead is in the future until the next frame has been drawn). A skipped line keeps the
  engine framebuffer's line (the previous drawing) and advances the affine internal points exactly as the BG functions would (BG3 in
  modes 1-5, BG2 in modes 2, 4, 5, 6, when enabled in DISPCNT_B).
- Threads: on the 3DS the 2D thread decides when it draws the line; a write in the same line races with the drawing as before (NooDS's
  threaded 2D already draws the line concurrently with the CPU's dots 0..255).
B. Unchanged screens (`Gpu::getFrameNative`, frontend): the raw frame of each screen is kept; a screen whose raw frame equals the previous
one keeps its converted pixels, 3D mask and upload copy (the frontend keeps those arrays), and the frontend skips its hash, cache flush and
texture transfer. The conversion uses a table of `c * 255 / 63` (64 values) instead of three divisions per pixel.

Verification: PC frame traces (screen CRCs and CPU state per frame, fixed RTC) with the skip off and on equal to the previous commit for six
ROMs and three game states (600 frames each); `tools/skiptests` (engine B: text BG, affine bitmap BG, a sprite; per 120 frames a palette
change at line 96, a tile word at line 50, a raster scroll written every 8 lines for five frames, a same-value BG3X write at line 100, a
sprite move, a bank switched to LCDC and written, a rotation change and back, a sprite tile at line 150, plus same-value writes every
frame): traces with the skip off and on equal for 600 frames, 73 % of engine B lines skipped (revision 2 test ROM); every event changes
the bottom-screen CRC.
The first version (no ahead stamp) failed this test after a BG3X write during the visible lines (the next frame's affine trajectory
differed without a further write). Added after review 1: a wrapped WIN0V changed in V-blank and back, engine B display mode 0 and back with
the OBJ window on (an OBJ-window sprite, WINOUT's OBJ byte differing from the outside byte), same-value 8-bit writes to a wrapped WIN0H's
X2 and X1 bytes, and a state saved during the visible lines (frame 64, line 100, `SAVEMID` in the bench) loaded with the skip off and on:
all equal (600 frames each). Mutations detected: V-blank register changes stamped ordinary (traces differ from frame 14, the WIN0V event)
and `writeWinH` without its comparison (from frame 118). Console (revision 2 build): the SM64DS state's frame trace equals the PC's for the bottom screen in all 565 frames; the revision 1 build's
console trace equalled the previous commit's for both screens in all 525 common frames.
| Step (SM64DS gameplay state, no profiling) | Loops per second |
|---|---|
| Before (section 12a) | 13.9 |
| A: engine B skip (192 of 192 lines skipped per frame; 2D thread 17.3 -> 6.1 ms per frame, wait 8.8 -> 4.2 ms) | 14.2 |
| B: unchanged screens not converted, hashed or uploaded; conversion table | 15.4 |

## 12c. Speed: speculative 3D submission at SWAP_BUFFERS (2026-12-02, design revision 6)
Problem (12a): the PICA needs about 6.6 ms per 3D frame in the SM64DS state, but only about 1 ms of emulation passes between the
submission at scanline 215 and `finishFrame` at the end of scanline 262, so the emulation waits about 5.5 ms per 3D frame. Measured
(PC, SWAP_BUFFERS command executed, by scanline): SM64DS (both states) lines 16-47 in every case; NSMB at boot mostly 16-79, some in
192-240; Pokemon B2's state halts at VCOUNT 192 or later in every overworld frame (corrected, see V1). After SWAP_BUFFERS the geometry engine stops taking new batches until the swap at
the start of scanline 192; commands that follow SWAP_BUFFERS inside the same `runCommands` batch (up to 16 commands) still execute, so the
In lists are final only at the end of that batch.

Reference behaviour that must not change: at scanline 192 `Gpu3D::swapBuffers` processes the remaining vertices (viewport), computes each
polygon's `wShift`, swaps the In/Out lists and invalidates the 3D; at scanline 215 (`Gpu3DRenderer::drawScanline(0)`, only when `frames == 0`,
the 3D is dirty and DISPCNT_A bit 3 is set) the frame is rendered from the Out lists, the 3D registers at that moment (DISP3DCNT, clear
colour and depth, toon table, edge colours, fog colour, offset and table) and the texture and texture-palette VRAM slots at that moment;
`resShift` (= `Settings::highRes3D`, read by `getLine` and `dumpNative`), `backendId` (read at scanline 192 into the frame's `id3D`) and
`backendPending` (finished at the end of scanline 262 or by `getLine`) are set there. There is no rear-plane bitmap and no polygon sorting in this code.

Design:
- P0 Preconditions: `Settings::frameskip == 0` (otherwise no speculation), a backend with the speculation interface (P2) and
  `finishFrame`, `dump3DFull` not 3 or 4 (the dumps taken at render time), option `spec3d` on.
- P1 Speculation point: at the end of `Gpu3D::runCommands` (after its batch loop), once per halt, when the state is `GX_HALTED` and VCOUNT
  is below 160 (the PICA has time before 215; later swaps get no speculation). At most one speculative frame exists: a new speculation and
  a state load cancel an existing one first. Copy the In polygon and vertex lists, apply to the copies exactly what `swapBuffers` will apply
  (one helper used by both: the remaining vertices through the current viewport from `processCount`, then `wShift`; the real state is not
  touched), copy the 3D registers by value (DISP3DCNT, clear colour and depth, fog colour and offset, and the toon table, edge colours and fog
  table, which `Render3DFrame` otherwise passes as pointers into the live renderer arrays: the speculative frame points at the copies),
  record the VRAM generation (P4) and the high-resolution setting, and hand the frame to the backend. Precondition: no frame pending
  (`backendPending == 0`; otherwise no speculation).
- P2 Backend interface: `speculate(user, frame)` builds and submits the PICA work now and returns a handle; it does not write the
  output buffer, does not set `backendId`/`backendPending`, and takes the copy slot the next render would take. Slot invariant: the speculative slot is never the slot of
  `backendId` (`lastId`), which is the only image a not-yet-drawn frame can reference. With 3D frames on consecutive DS frames it holds
  the image of the last drawn frame (with 3D frames two or more DS frames apart, an older one). This is safe because core and frontend run
  on one thread, every pushed frame is fetched and drawn right after scanline 192, and every later `C3D_FrameBegin` (`speculate`,
  `finishFrame`) waits for that draw. The one path that could draw that image again without a new frame, the frontend's draw after its
  guard loop ends without a fetched frame (`gotFrame` false), draws no 3D image (it skips the high-resolution merge and overlay for that
  loop). `commit(handle)` returns the frame id; `cancel(handle)` gives the
  slot back (`nextId`, `lastId` as before the speculation). The core keeps the handle apart from `backendId`.
- P3 Validation at scanline 215, at the point where the frame is rendered today (after the `frames`, dirty and DISPCNT_A gate): a
  speculative frame is committed only if (a) the Out lists equal its copies byte for byte (counts, polygons, vertices), (b) the 3D registers
  equal its copies, (c) the VRAM generation is unchanged, (d) the high-resolution setting is the same. On commit the core runs `frameNo++` and its dumps at the same
  place as today, sets `resShift` to the recorded high-resolution setting, then `backendId = commit(handle)` and `backendPending`; the inputs are the
  ones a 215 build reads, so the PICA work and the result are the same. Otherwise it cancels and renders at 215 as today. A speculative
  frame not committed at the next scanline 215 (no render there: not dirty, BG0 3D off) is cancelled there.
- P4 VRAM generation: a counter in `Memory`, incremented by `updateVram` (called by every VRAMCNT write that changes a value) and by state
  load. Texture and palette slots are not CPU-addressable while mapped to them (MST 3 / texture palette, no CPU map entry), display
  capture writes LCDC-mapped banks through `memory.write`, DMA uses the CPU maps.
- P5 Backend bookkeeping: `speculate` counts its statistics (frames, polygons, triangles, draw calls, texture counters, D/DF/DE deviation
  counters) into a `Pica3DStats` delta kept with the handle; `commit` adds the delta to `Pica3D::stats`, `cancel` drops it (the frontend
  resets `Pica3D::stats` once per second, at scanline 192, which can lie between speculation and validation). The texture cache's
  `frameCounter` advances in `speculate` and is never rewound, so a re-render after a cancel re-hashes every texture it uses. `cancel`
  drains the C3D queue (an empty `C3D_FrameBegin`/`C3D_FrameEnd`, as `finishFrame` does) before returning, so the re-build at 215 does not
  rewrite `vbuf`/`tbuf`, the toon texture or decoded textures while the cancelled work still reads them. `C3D_GetDrawingTime` measures only
  the last C3D frame, which for a committed speculation is the frontend's display frame; the GPU time is therefore logged only for frames
  rendered at 215, and committed frames log the emulation's wait instead.
- P6 Costs and back-off: a speculative frame costs the emulation thread what a 215 render costs (build about 2.6 ms, submit about 1.5 ms
  per 3D frame in the SM64DS state) plus the list copy (about 0.1 ms) and the compare at 215; a cancel also makes the 215 render wait in
  `C3D_FrameBegin` for the cancelled queue. After two consecutive cancels speculation pauses for the next 16 swaps (option `spec3dbackoff=0` disables the pause, for
  the verification runs). Counters (log):
  committed, cancelled by cause (lists, registers, VRAM, resolution, not rendered, state load, replaced), paused swaps.
- P7 Off switch: option `spec3d=0`; the desktop builds have no backend.

Verification:
- V1 PC, stub backend in the bench: `speculate` hashes the inputs it is given (lists, registers, the texture and palette slot contents
  read through `texData`/`palData` for every textured polygon); a 215 render hashes what it reads; `finishFrame` writes an image derived
  from the hash of the committed or rendered frame into the output. Pass: frame traces (screen CRCs and CPU state) equal with speculation
  off and on for six ROMs and three states (600 frames each), and for every committed frame its speculation hash equals the hash a 215
  render computes for that frame.
- V2 Negative tests (a test ROM, PC with V1's stub, off/on traces equal and the expected cancel causes counted): SWAP_BUFFERS, BEGIN_VTXS
  and complete vertices sent in one GXFIFO DMA block (DMA start mode 7), so they are in the FIFO in the same `runCommands` batch, with a
  counter of list-changing commands executed after SWAP_BUFFERS in the same batch that must be above 0 (lists cancel unless P1 waits for the
  batch end); one write between SWAP_BUFFERS and 215 per register group, each in its own frame (DISP3DCNT, clear colour, clear depth, a toon
  table entry, an edge colour, fog colour, fog offset, a fog table entry); a texture bank remapped and written between them; BG0 3D off in one frame (not rendered); a state
  loaded between them (bench hook `LOADMID=frame,line`: loads a state file in the given frame at the given line, after its SWAP_BUFFERS
  batch and before 215, while the speculative frame is outstanding; the file is a state of the same ROM saved by an earlier run with
  `SAVEMID`; on the console the existing `loadat=N` option loads the per-game state at a displayed frame); SWAP_BUFFERS issued at VCOUNT 170 (no speculation); a run with frameskip 1 (no
  speculation, traces equal to frameskip 1 without the feature).
- V2b Bench hooks for the checks no ROM can reach: `HIRESAT=line[,line]` switches `Settings::highRes3D` at the given scanline(s) of one
  frame (the stub hashes the setting). Case R1: switched after the speculation and back between 192 and 215, so `processVertices` at 192
  scales the remaining vertices differently: expected cause "lists". Case R2: switched only between 192 and 215: expected cause
  "resolution". Case R3: switched before a frame's SWAP_BUFFERS and left switched: expected committed, off/on traces equal. The cases are spaced so that at least one committed speculative frame lies between any two cancel cases, and the runs use
  `spec3dbackoff=0` as well; expected "paused swaps": 0 (PC and console). Expected counters per V2 case: packed commands: committed, 0 "lists" cancels, list-changing commands after SWAP_BUFFERS
  above 0; register groups: 8 "registers"; texture remap: 1 "VRAM"; BG0 3D off: 1 "not rendered"; state load: 1 "state load"; swap at
  VCOUNT 170: no speculation; frameskip 1: no speculation.
- V3 Mutation checks (PC): removing each of P3 (a)-(d) (with R1 and R2 for (a) and (d)), the not-rendered cancel, or the batch-end
  placement of P1 (the packed-command case then counts a "lists" cancel instead of a commit), the `resShift` update on commit (R3), or
  copying the tables (toon, edge and fog tables referenced instead: the three table cases commit wrongly and the traces differ) must make
  a V2/V2b check fail.
- V4 Console: gx3dtests T1-T14 and the SM64DS/B2 state dumps unchanged with speculation on; console frame traces, extended by the frame's
  `id3D` and a CRC of the high-resolution copy, equal with speculation off and on for the SM64DS state, for the V2 test ROM (each expected
  cancel cause counted above 0 on the console, including a texture whose content changed between SWAP_BUFFERS and 215, so the real
  backend's cancel, slot give-back, queue drain and re-hash run) and for a run with 3D frames on consecutive DS frames (the V2 ROM draws
  every frame); counters reported; SM64DS speed before/after.

Status (2026-12-02): implemented as designed. Core: `Gpu3D::transformVertices` and `computeWShifts` (shared by `processVertices`/`swapBuffers`
and `copySwapped`), the speculation point at the end of `runCommands`; `Gpu3DRenderer::speculate`, `validateSpec`, `cancelSpec` and the commit
in `drawScanline(0)`; the not-rendered cancel in `Gpu::scanline256`; `Memory::vramGen` in `updateVram`; cancels on state load (`readState`),
GBA mode and renderer destruction. Backend: `speculate`/`commit`/`cancel` in `pica3d.cpp` (statistics delta, queue drain, slot give-back;
`gpuDrawMs` only for frames rendered at 215, `gpuDrawFrames`). Frontend: a loop that ends without a fetched frame draws neither the high-resolution merge nor the overlay (P2; before, it drew the
last `id3D` again, whose slot can hold the speculative image). Options `spec3d`, `spec3dbackoff`; log line "spec3d per second" with two more
counters: `late` (halts at VCOUNT 160 or later) and `busy` (a backend frame still pending). Console traces add a line "t3d" (id3D, CRC-32 of the
high-resolution image). Test ROM `tools/spectests` (V2 cases, plus frames 250..269 of every 300 with a clear-colour write in every frame for
the back-off). Bench (outside the repository): stub backend, `SPEC3D`, `SPECBACKOFF`, `FRAMESKIP`, `HIRESAT`, `LOADMID`, `SPECLOG`.
- V1 (high resolution, off against on with back-off 0 and 1): traces (screens, CPU state, `backendId`) equal for the six ROMs and three
  states; speculation hash equal to the 215 hash for every committed frame (0 mismatches). The SM64DS state commits 300 of its 301 3D frames.
  gx3dtests, the textured cube and NSMB/SM64DS from boot issue SWAP_BUFFERS at line 160 or later in almost every frame (`late`), so they get
  almost no speculation; the NSMB state draws no 3D (0 3D frames in 600). Correction (2026-12-02): the Pokemon B2 state did not load in the V1 runs (wrong
  path in the script; they ran B2 from boot). With the state: traces equal off/on, every halt of the overworld at VCOUNT 192 or later,
  so 12c alone speculates none; with 12d 599 of 600 3D frames committed, 0 hash mismatches.
- V2/V2b (PC, spectests, 600 frames, back-off 0, R1 at 101, R2 at 201, R3 at 301, LOADMID at 401): traces equal; counters: lists 1 (R1),
  resolution 1 (R2), R3 committed, state load 1, registers 215 (each of the 8 groups in every cycle, and the burst), VRAM 23, not rendered
  23, packed case committed with 0 "lists" cancels and 100 list-changing commands after SWAP_BUFFERS, swap at line 170: no speculation (`late`
  24), paused 0. Frameskip 1: no speculation, traces equal. Back-off on: paused 64, traces equal.
- V3: every mutation detected. Removing (a), (b), (c), (d), the `resShift` update on commit, or copying the tables (referenced instead):
  traces differ (stub mismatches 1, 214, 23, 1, 0, 72). Removing the not-rendered cancel: 0 "not rendered", 23 "replaced". Speculating at
  SWAP_BUFFERS instead of the batch end: 26 "lists" cancels instead of 1 (each packed case).
- V4 (console): spectests off/on with the per-game state loaded at displayed frame 150: 296 frames equal, including id3D and the image
  CRC; counted committed 158, registers 97, VRAM 12 (texels changed), not rendered 11, state load 1, late 12. SM64DS state: 328 frames
  equal, 164 of 165 committed. gx3dtests T1-T10 0 coverage mismatches, T11-T14 as before (0, 0, 0.71, 0.72 %); state dumps as before
  (SM64DS 2.7 %, Pokemon B2 0.13-0.36 %). Speed (task timing on): SM64DS state 14.29 -> 14.79 loops/s (wait 5.5 -> 1.5 ms per 3D frame);
  fog state 11.48 -> 12.63 loops/s (wait 22.3 -> 2.2 ms, 3D frames 4 -> 7 per second).
- Open: halts at line 160 or later get no speculation; speculating them after `finishFrame` (line 0) would need a design of its own.

## 12d. Speed: speculation for late SWAP_BUFFERS (2026-12-02, design revision 2)
Problem: 12c speculates only halts before VCOUNT 160. Halts at 160 or later ("late", 12c counter), stub backend, 600 or 1200 frames:
SM64DS from boot (title, menus) 1123 of 1200 frames, NSMB from boot 573 of 1200, gx3dtests and the textured cube every frame, the SM64DS
transition state (owner, 2026-12-02, UP held) 52 of 600; the SM64DS gameplay states 0-2. Programs that call glFlush after
swiWaitForVBlank halt the geometry engine at VCOUNT 192..200: that frame is swapped at the next 192 and rendered at the 215 after it.

Timeline of a halt at VCOUNT H >= 192 in frame k: the Out lists swapped at 192 of frame k are rendered at 215 of frame k and finished at the
end of scanline 262 (`backendPending` until then); the halted In lists become Out at 192 of frame k+1 and are rendered at 215 of frame k+1.

Design (12c's P0, P2, P3, P4, P5, P6, P7 unchanged; P1 extended):
- Q1 Halts at VCOUNT 160..191 are speculated at the batch end as in P1 (P1's limit becomes 192). No frame is pending then (the last one
  finished at the end of 262), and the frame is validated at the coming 215. The lead is short, the cost that of the 215 build.
- Q2 A halt at VCOUNT 192 or later is not speculated at the halt: the frame of 215 of frame k may be rendered or pending, and a second
  outstanding frame would break P2 (one speculative slot besides `lastId`) and P3 (the validation at 215 of frame k would compare the wrong
  frame). The renderer marks the halt "deferred" instead. At the start of the next frame, in `Gpu::scanline355` case 263 right after its
  `finishBackend`, `speculate` runs again for a marked halt if the geometry engine is still halted (it is: the swap is at 192), no
  speculative frame exists and P0 holds; it takes the copies there. Validation at 215 of frame k+1 as P3. The mark is cleared by this
  speculation, by `swapBuffers` and by a state load. Marking does not cancel an outstanding speculative frame (a halt at 192..214 can
  follow an early halt whose speculation is validated at 215 of frame k as before).
- Q3 Slots at line 0: `backendPending` is 0 (finished just before), `lastId` = `backendId` = the frame of 215 of frame k. The other slot
  (`nextId`, taken by the speculation) holds the image of the frame pushed at 192 of frame k; `runCore` returns at every 192
  (`Core::endFrame`), so the frontend fetched and drew that frame in the same loop, and the `C3D_FrameBegin` in `speculate` waits for that
  draw. The frame pushed at 192 of frame k+1 carries `backendId` of 215 of frame k, never the speculative slot. A loop without a fetched
  frame draws no 3D image (12c). So P2's invariant holds unchanged.
- Q4 Inputs written between the halt and line 0 (registers, VRAM in V-blank after glFlush) are in the copies and in the 215 read alike;
  changes after line 0 cancel as in P3.
- Q5 Counters: `late` is replaced by `deferred` (halts marked by Q2); a deferred speculation also counts as speculated. Back-off as P6.

Verification:
- W1 PC, stub backend, V1's six ROMs and three states plus the transition state (UP held in frames 1-130), back-off 0 and 1: traces equal
  off/on, 0 hash mismatches; gx3dtests, the cube and NSMB/SM64DS from boot now commit most 3D frames.
- W2 spectests. c 11 (SWAP_BUFFERS at line 170) is now committed (Q1). Deferred cases c 13..c 18 run in the iteration right after the
  `swiWaitForVBlank` whose 192 swapped the previous iteration's early SWAP_BUFFERS (a scene that differs, it moves with the frame number):
  the case draws its scene and issues SWAP_BUFFERS at line 200 (c 13, c 15..c 18) or 240 (c 14) of that DS frame k, without the waits for
  lines 230 and 5. So the early frame is rendered at 215 of frame k and pending until line 0, and at a halt at 200 its speculation is still
  outstanding. c 13: nothing else; c 14: the halt at 240 (after 215, frame pending); c 15: a register write at line 250 (before line 0); c 16:
  a register write at line 100 of frame k+1; c 17: a texture bank remap at line 100 of frame k+1; c 18: BG0 3D off at line 100 of frame k+1
  (on again at line 230). After the case the program goes on as usual (V-blank, lines 230 and 5), so the next frame is early again. c 19
  keeps the other arrangement: scene at line 5 and SWAP_BUFFERS at line 200 of the same frame (no swap at 192 of frame k, nothing rendered
  at 215 of frame k). Expected (back-off 0, per case): the early frame before c 13..c 18 committed at 215 of frame k; the deferred frame
  committed at 215 of frame k+1 in c 13, c 14, c 15, c 19, cancelled as "registers" (c 16), "VRAM" (c 17), "not rendered" (c 18); `busy` 0,
  "replaced" 0, `deferred` one per case c 13..c 19. Bench LOADMID at line 100 of frame k+1 of a c 13 case: "state load". Off/on traces equal,
  and one run with the back-off on.
- W3 Mutations (PC): (a) speculating a halt at VCOUNT 192 or later at the halt instead of deferring it (P1's pending test kept): c 13 and
  c 15..c 18 count "replaced" (the early frame's speculation) and "lists" (the late frame validated at 215 of frame k against the early
  frame's lists), c 14 counts `busy`, c 19 counts "not rendered" (nothing rendered at 215 of frame k); (b) the deferred speculation run
  before the `finishBackend` of line 0: `busy` in c 13..c 18 and no commit of their deferred frames (c 19 unaffected). Each fails a W2
  expectation. The "still halted" test and the clearing of the mark are defensive (a marked halt is always still halted at the next line 0)
  and get no mutation.
- W4 Console: spectests off/on traces (id3D, image CRC) equal with each new case's cause counted; gx3dtests off/on traces equal and T1-T14
  unchanged; SM64DS from boot off/on traces equal; the SM64DS and B2 state dumps unchanged; speed before/after for gx3dtests, SM64DS from boot
  and the transition state.

Status of 12d (2026-12-02): implemented as designed. `Gpu3DRenderer::speculate(bool deferred)`: P1's limit is 192 (Q1); a halt at 192 or
later sets `specDeferred` and counts `deferred` without touching an outstanding speculative frame (Q2); `speculate(true)` in
`Gpu::scanline355` case 263 right after its `finishBackend`; the mark is cleared by that speculation, `swapBuffers` and state load. The
counter `late` became `deferred`. spectests: c 13..c 19 as W2; the scene's quad edge now moves by more than a pixel every frame (with sub-pixel steps the
early and late frames of a case could produce identical lists, so mutation (a) committed correctly instead of failing).
- W1: traces equal off/on (back-off 0 and 1) for the six ROMs, three states (the Pokemon B2 state: see the correction in 12c V1, run again
  with the right path: 599 of 600 committed) and the transition state, 0 hash mismatches. Committed 3D
  frames of 600: gx3dtests 592 (before: 0), textured cube 598 (0), NSMB from boot 314, SM64DS from boot 350 (1), transition state 274 (223).
- W2 (PC, back-off 0, R1 at 101, R2 at 200, R3 at 301, LOADMID in the c 13 case at frame 417): traces equal; c 11 committed; c 13, c 14, c 15,
  c 19 committed at 215 of frame k+1 after the early frame committed at 215 of frame k; c 16 "registers", c 17 "VRAM", c 18 "not rendered";
  busy 0, replaced 0, deferred 98; R1 "lists", R2 "resolution", R3 committed, LOADMID "state load". Frameskip 1: no speculation, traces
  equal; back-off on: paused 64, traces equal. No c 13..c 18 case missed line 200 (`lateMiss` 0: the ROM's message never appears).
- W3: (a) c 13, c 15..c 18 "lists" and "replaced", c 14 busy, c 19 "not rendered"; (b) busy in c 13..c 18 and no commit of their deferred
  frames. The eight 12c mutations are detected as before.
- W4 (console): spectests off/on (state load at displayed frame 150): 303 frames equal including id3D and the image CRC, every cause
  counted (committed 192, registers 70, VRAM 15, not rendered 15, state load 1, deferred 52); gx3dtests: 408 frames equal, 415 of 420
  committed; SM64DS from boot: 271 frames equal; T1-T14 and the state dumps as before. Speed: gx3dtests 30.87 -> 38.21 loops/s, SM64DS from
  boot 11.93 -> 12.25; the transition state unchanged (CPU-bound: dark part 9 s off and 8 s on, 6.07 and 5.85 loops/s).
- One console run with the earlier spectests ROM showed one frame whose native top screen differed (id3D 0, a frame with BG0 3D switched
  off at line 100). Cause: the threaded 2D renderer draws a line from its start, in parallel with the CPU, while the single-threaded path
  draws it at H-blank; a register write at the start of a line (the test ROM's DISPCNT write) is seen or not depending on host timing,
  which speculation changes. Confirmation: speculation off, threaded 2D against single-threaded 2D: 14 frames differ (the frames with such
  writes); with `thread2d=0`, speculation off and three runs with it on: all frames equal; with threaded 2D, 9 runs off and 8 of 9 runs on
  equal; the differing frame's top-screen CRC is exactly that of the same frame drawn single-threaded. This race of the threaded 2D
  renderer exists without speculation; it is not part of 12c/12d. Console comparisons of spectests are therefore run with `thread2d=0`
  (or the ROM's register writes would have to move into H-blank).

## 12e. Speed: ROM read cache (2026-12-02, design revision 4)
Problem: without `romInRam` (the 3DS: Pokemon B2 is 512 MB) every ROM command loads its window from the ROM file:
`Cartridge::loadRomSection(offset, size)` frees and allocates `rom`, then `fseek` + `fread` of the window (B7 data reads: one 512-byte
block per command; header, secure area and the first-32 KB workaround windows likewise), then `Dldi::patchRom` on the window. On the
console each such read is an SD access. The SM64DS transition state (owner, 2026-12-02, UP held: about 70 DS frames of loading, LZ77 and
ROM reads) takes 9.7 s on the console; with `rominram=1` 7.3 s.

Reference behaviour that must not change: after `loadRomSection(offset, size)` the first `count` bytes of `rom` hold the file bytes at
`offset ..`, `count` being what `fread` returns, followed by the DLDI patch of that window. Bytes past `count` are uninitialised heap today;
the cache changes the heap history, so equality is claimed only up to `count`, and the trace runs must contain no short window (R1).
Nothing else reads the file during the run; `trimRom` (frontend action) rewrites it.

Design:
- E1 `loadRomSection` keeps its window, allocation and DLDI patch (on the `rom` copy; the cache holds unpatched file bytes); only the
  `fseek` + `fread` is replaced by `readRomFile(offset, dst, size)`.
- E2 Scope and lifetime: the cache is a non-static member of `Cartridge`, tied to that object's `romFile` (a `Core` has two cartridges, the
  desktop frontend several `Core`s). It is allocated on the first cached read (an allocation failure leaves it off: direct reads), freed in
  `~Cartridge` and where `romFile` is closed (after the whole-ROM loads of `CartridgeNds::loadRom` with `romInRam` and of the GBA
  cartridge). It is not part of the save state and `loadState` does not touch it.
- E3 Which reads use it: only windows with `0 < size <= 256 KB`, `size != romSize` and `offset + size <= romSize` (computed without
  wrap-around). Every other window takes the unchanged `fseek` + `fread`: size 0, larger windows, windows reaching past the end of the
  file, offsets from the header beyond the file, and the whole-ROM loads (`size == romSize`: `CartridgeNds::loadRom` with `romInRam`,
  `CartridgeGba::loadRom`; no other caller loads the whole file), so today's behaviour there is kept; a window whose `fseek` fails (an
  offset of 2 GB or more from a header, 32-bit `long` on the 3DS) is read from where the previous window ended (`romPos`), the stream
  position it had before the cache, since chunk reads move the real position. Inside the cache: chunk i holds file bytes 64 KB * i .. (its expected length `min(64 KB, romSize - 64 KB * i)`);
  a missing chunk is read with `fseek` + `fread` into the least recently used of at most 32 slots (2 MB). A chunk is valid only if that
  read returns exactly its expected length; otherwise the slot is marked empty (a slot never holds a partly read chunk) and the window is
  read directly (counted as a fallback). The window is copied chunk by chunk (it may cross chunk boundaries); the count is `size`.
- E4 Clearing: when `loadRom` opens a file and in `trimRom` after it rewrote the file. Both are defensive: `loadRom` runs once per
  cartridge object (from `setRom` in the `Core` constructor), and `trimRom` in file mode reads `rom` as if it were the whole ROM (an
  existing out-of-bounds read on the window), so neither can be exercised against the cache in a test; they get no mutation. `romFile` is
  used only in `loadRom` and `loadRomSection`; DLDI writes only the SD image; save states neither read nor write the ROM file.
- E5 Switch: `Settings::romCache` (default 1; 0: the old path for every window). PC bench env `ROMCACHE`; 3DS options.txt `romcache=0|1`.
- Reference: nds-bootstrap's card engine caches ROM reads the same way (fixed blocks, a descriptor per slot, the slot with the lowest
  access counter replaced) and can prefetch the next block asynchronously; a read-ahead thread is left for later (it needs the 3DS file
  access from two threads). pico-loader instead patches the game's card read functions, which this emulator does not do.

Verification:
- R1 PC: frame traces equal with the cache off and on for the six ROMs, the three states, the transition state (UP held) and Pokemon B2
  from boot (600 frames each, `romInRam` 0). Check mode (bench env `ROMCACHECHECK`): every cached `readRomFile` also reads the window
  directly and compares count and bytes; reported per run: windows, cached windows, chunk misses, evictions, short windows (count <
  size, any path), fallbacks, mismatches. Pass in every trace run: cached windows > 0, mismatches 0, short windows 0, fallbacks 0; and
  evictions > 0 in at least one run (B2 from boot, or bench env `ROMCACHECHUNKS=2`, which lowers the slot limit for a second run of the
  transition state).
- R2 Self-test (bench env `ROMCACHETEST`, PC, slot limit 2, a fresh cache per file, check mode): every window's count and bytes equal to
  the direct read, and the counters exactly as listed. File A `tools/gx3dtests/gx3dtests.nds` (133120 = 0x20800 bytes: chunks 0 and 1 of
  64 KB, chunk 2 of 2 KB):
  A1 offset 0, size 0: direct, count 0. A2 0x10, 4: cached, miss chunk 0. A3 0xFF00, 0x200 (crosses into chunk 1): cached, hit 0, miss 1.
  A4 0, 0xC200 (`0x8200 + 0x4000`): cached, hit 0. A5 0x20700, 0x100 (ends at the end): cached, miss 2 (expected length 2 KB), evicts
  chunk 1 (least recently used). A6 0x20700, 0x200 (crosses the end): direct, count 0x100 (short). A7 0x20800, 4 (starts at the end):
  direct, count 0 (short). A8 0x30000, 4 (beyond the end): direct, count 0 (short). A9 0x10000, 4 (re-read of the evicted chunk 1):
  cached, miss, evicts chunk 0. A10 0, 0x20800 (whole ROM): direct. Counters A: windows 10, cached 5, misses 4, evictions 2, fallbacks 0,
  short windows 3, mismatches 0.
  File B SM64DS (16 MB): B1 0x1234, 0x40000 (256 KB, unaligned, chunks 0..4): cached, misses 5, evictions 3. B2 0, 0x40001 (256 KB + 1):
  direct. Counters B: windows 2, cached 1, misses 5, evictions 3, fallbacks 0, short 0, mismatches 0.
- R3 Mutations, each must fail R2 (counters or bytes): a chunk read at the wrong file offset (64 KB * i + 512): A2 mismatches (file bytes
  at 0x10 `00 00 02 00`, at 0x210 `00 08 02 00`), A4 and B1 too, and A5 becomes a fallback (chunk 2 read at 0x20200 returns 0x600 bytes,
  not 0x800: fallbacks 1); an evicted slot keeping its old chunk index: after A5 the slot holding chunk 2 still carries index 1, so A9 is
  a false hit (mismatches; misses 3 instead of 4, evictions 1 instead of 2); the last chunk's expected length taken as a full 64 KB: A5 is
  dropped (fallbacks 1); a wrong split at a chunk boundary, copying from the next chunk one byte early: A3 (bytes at 0xFFFF and 0x10000
  differ) and B1 mismatch.
- R4 Console: the transition state with `romcache=0` and `romcache=1` (time of the dark part; target near `rominram=1`, 7.3 s); frame
  traces equal off/on for the SM64DS state; the Pokemon B2 state and SM64DS speed unchanged or better.

Status of 12e (2026-12-02): implemented as designed (`Cartridge::readRomFile`, `readRomDirect`, `freeRomCache` and the counters in
`cartridge.cpp/.h`; `Settings::romCache`; options.txt `romcache=`; bench `ROMCACHE`, `ROMCACHECHECK`, `ROMCACHECHUNKS`, `ROMCACHETEST`).
- R1: traces equal off/on for the six ROMs, the three states (Pokemon B2 with the right path), the transition state with 32 and with 2 slots
  and Pokemon B2 from boot (512 MB); mismatches 0, fallbacks 0, short windows 0, cached windows > 0 in every run; evictions: B2 from boot 24,
  NSMB 30, the transition state 8 (32 slots) and 96 (2 slots).
- R2: file A windows 10, cached 5, misses 4, evictions 2, fallbacks 0, short 3, mismatches 0; file B windows 2, cached 1, misses 5,
  evictions 3; every window's count and bytes equal to the direct read.
- R3: all four mutations fail R2: wrong chunk offset (A2, A3, A4, A9, B1 mismatches, A5 fallback), stale index on eviction (A9 false hit:
  misses 3, evictions 1, mismatches 1), last chunk taken as 64 KB (A5 fallback), boundary split one byte early (A3, B1 mismatches).
- R4 (console): transition state, dark part (from the last bright second to the last dark second) 8.5 s with the cache, 9.5 s with
  `romcache=0` on the same build, 7.4 s with `rominram=1`: the rest is the SD reading of the chunks themselves (a read-ahead thread could
  hide it; nds-bootstrap and pcsx_rearmed's `cdrom-async.c` do that). SM64DS
  state traces equal off/on (332 frames, id3D and image CRC included), speed 14.53 / 14.57 loops/s; Pokemon B2 state 13.83 (cache off,
  speculation off), 13.82 (cache on), 13.80 loops/s (both on; 14 of 14 3D frames committed per second, its 3D needs about 4 ms of GPU
  time, so speculation hides little; the state is CPU-bound).

## 12f. Speed: ROM read-ahead (2026-12-02, design revision 2, notes applied)
Problem: with the 12e cache the SM64DS transition takes 8.5 s on the console, 7.4 s with the whole ROM in memory. The difference is the
SD reading of the missing chunks themselves (about 40 chunks of 64 KB in that scene), done on the emulation thread at the moment a ROM
command needs them. Games read ROM files mostly in sequence. References: pcsx_rearmed's `libpcsxcore/cdrom-async.c` (a prefetch thread
reads the sectors after the requested one into a ring cache; on the 3DS on by default, thread on core 1 or core 2) and the asynchronous
prefetch of nds-bootstrap's card engine.

Reference behaviour that must not change: everything 12e defines. The cache's contents, its order of misses and evictions and its
counters stay exactly as with 12e; only who reads a missing chunk's bytes from the file changes.

Design:
- A1 Staging buffers: each cartridge with a cache has K = 2 staging buffers of 64 KB, each FREE, REQUESTED or DONE. A request holds the
  chunk index, its file offset, its expected length and a sequence number, all written by the emulation thread under the mutex; DONE adds
  the read count. One mutex and one condition variable protect the states and the stop flag (set and signalled under the mutex). A
  buffer's bytes are written only by the thread, while the buffer is REQUESTED, and read only by the emulation thread, after it saw DONE.
  The thread touches no other `Cartridge` member (not `romSize`, `romFile`, `romPos`, the cache).
- A2 Read-ahead thread: only for a ROM opened by path (`romFd == -1`; with a descriptor, a `dup` would share the file offset with
  `romFile`, so there is no read-ahead: 12e alone). Created with the cache (12e E2) together with its own `FILE` (`fopen` of the path) and
  the staging buffers; if any of the three fails, there is no read-ahead. It takes the REQUESTED buffers in sequence order, reads the
  request's expected length at its offset (`fseek` + `fread` on its own `FILE`; a failed `fseek` gives count 0) and sets DONE. `freeRomCache`
  sets the stop flag under the mutex, signals, joins the thread, closes its `FILE` and then frees the buffers (a pending request is abandoned;
  buffers dropped there count as unused); the next cache creation starts a new thread and reopens the file. `trimRom` stops and joins the
  read-ahead (via `freeRomCache`) before it changes `romSize` or opens the file for writing.
- A3 Use: on a chunk miss (12e E3) the emulation thread first looks for a staging buffer with that index. DONE: if its count is the
  expected length, the bytes are copied into the cache slot exactly as a direct chunk read would have filled it (same slot choice, same
  miss and eviction counts), and the buffer becomes FREE; otherwise the buffer becomes FREE (counted as failed) and the chunk is read on the
  emulation thread as in 12e (its exact-length rule and fallback unchanged). REQUESTED: the emulation thread waits for DONE, then as above.
  No buffer: 12e.
- A4 Requests: after each cached window the emulation thread requests the chunks following the window's last chunk, up to K ahead, that
  are inside the file, not in the cache and not in a staging buffer: in a FREE buffer, else in the DONE buffer with the lowest sequence
  number (counted as unused). REQUESTED buffers are never replaced.
- A5 3DS thread: `threadCreate` on core 0 with the priority of the emulation thread minus one (queried with
  `svcGetThreadPriority(CUR_THREAD_HANDLE)` as pcsx_rearmed's `pcsxr-threads.c` does; the minus one is this design's choice for a thread on
  the same core; at least 0x19, below the watchdog's 0x18). It blocks on the condition variable or in the file
  service (an IPC call; the SD transfer runs in the system's FS process), so it takes little of core 0 and needs neither core 1 nor core 2 (the
  2D thread). Two `FILE`s on one SD file from two threads are safe: each `fopen` gets its own FS file handle and its own offset in libctru's
  sdmc devoptab, reads are positional `FSFILE_Read` calls, and the IPC command buffer and newlib's `_reent` are per thread. PC: `std::thread`.
- A6 Switch: `Settings::romPrefetch` (default 1; 0: 12e alone). PC bench env `ROMPREFETCH`; 3DS options.txt `romprefetch=0|1`. The log
  says once whether the thread and its `FILE` were created.
- A7 Counters (12e statistics): requests, used (DONE with the expected count copied into the cache), waits (the emulation thread waited
  for a REQUESTED buffer), failed (DONE with another count), unused (dropped without use: replaced by A4 or freed by `freeRomCache`).

Verification:
- P1 PC: frame traces equal with read-ahead off and on for the 12e R1 runs (check mode on: mismatches 0, fallbacks 0); with read-ahead on,
  the 12e counters (windows, cached, misses, evictions) equal to the off run in every run; used > 0 in SM64DS, NSMB, B2 from boot and the
  transition state.
- P2 Deterministic self-test (bench env `ROMPREFETCHTEST`, check mode, slot limit 32, a bench-only drain step after each window that
  waits until no buffer is REQUESTED; expected values exact):
  File A `gx3dtests.nds` (chunks 0, 1 of 64 KB, chunk 2 of 2 KB): T1 0x10, 4: miss chunk 0 (no buffer: read directly), requests chunks 1
  and 2. T2 0x10000, 4: miss chunk 1, used. T3 0x20700, 0x100: miss chunk 2, used. T4 0x10, 4: hit. Counters: requests 2, used 2, waits 0,
  failed 0, unused 0; 12e: windows 4, cached 4, misses 3, evictions 0, mismatches 0.
  File B SM64DS with `PREFETCHSHORT=1` (the thread's read of chunk 1 returns half the expected length and inverts the bytes after it in the
  buffer): B1 0, 0x200: miss chunk 0, requests 1 and 2. B2 0x10000, 0x10000 (all of chunk 1): miss chunk 1, failed, read on the emulation
  thread; requests chunk 3. B3 0x20000, 4: miss chunk 2, used; requests chunk 4. B4 `freeRomCache` with chunks 3 and 4 DONE: unused 2.
  Counters: requests 4, used 1, failed 1, waits 0, unused 2, mismatches 0.
  File B again with `PREFETCHDELAY=200000` (the thread sleeps 200 ms before each read) and no drain: W1 0, 0x200; W2 0x10000, 4 at once:
  waits 1, used 1, mismatches 0.
- P3 Lifecycle self-test (bench env `ROMPREFETCHLIFE`, `PREFETCHDELAY`, a plain sleep in the thread before each read): 50 rounds of a
  fresh cache, windows that leave a buffer REQUESTED, `freeRomCache` (busy stop), the windows again (bytes equal to the direct read), a drain
  and `freeRomCache` again (idle stop); then the `Core` deleted. P1 (one run), P2 and P3 also
  run with the bench and core built with `-fsanitize=thread` and with `-fsanitize=address`: no report, no hang (a 120 s timeout).
- P4 Mutations, each must fail P2 or P3: a DONE buffer installed for the next chunk index (T2 mismatch); a REQUESTED buffer used without
  waiting for DONE (W2 mismatch); the count of a DONE buffer not checked (B2 mismatch: the inverted half); a prefetched chunk inserted into
  the cache at request time instead of at the miss (T2: the 12e misses differ); the buffers freed before the join (P3: AddressSanitizer
  report); the stop flag set without signalling (P3: hang, caught by the timeout).
- P5 Console: the transition state with `romprefetch=0` and `1`, trace mode, `rtc=1`: traces equal off/on; the log of the on run says the
  thread and its `FILE` were created, and counts used > 0, failed 0, fallbacks 0; dark part measured as in 12e R4 (target near 7.4 s);
  SM64DS and Pokemon B2 state speed unchanged or better.

Status of 12f (2026-12-02): implemented and verified on branch `work/prefetch-impl`, not adopted (no measurable gain).
- P1: traces equal off/on in 11 runs, the 12e counters equal (the cache behaves as with 12e), mismatches 0; used: SM64DS from boot 18 of
  39 misses, NSMB 20 of 62, B2 from boot 13 of 56, the transition state 11 of 40 (requests 265, unused 252: the games read files at
  scattered places, so the next chunks are rarely the ones missed next).
- P2: file A requests 2, used 2; file B (short read) requests 4, used 1, failed 1, unused 2; the delayed case waits 1, used 1; mismatches 0.
- P3: 50 rounds, every window equal to the direct read, `Core` deleted. P1 (transition), P2 and P3 with ThreadSanitizer and with
  AddressSanitizer: no report. (Deleting the `Core` exposed `SdMmc::~SdMmc` calling `fclose` on null files; fixed.)
- P4: all six mutations detected (next index: counters and mismatches; no wait: counters; count unchecked: B2 mismatch; inserted at
  request time: misses and mismatches; buffers freed before the join: AddressSanitizer; stop without signal: hang).
- P5 (console): thread and `FILE` created; transition traces equal off/on (307 frames, id3D and image CRC); used 11, waits 4-5, failed 0,
  fallbacks 0; dark part 8.6 s with and without read-ahead; SM64DS state 14.45, Pokemon B2 state 13.64 loops/s (as before within noise).
  About 30 ms per 64 KB chunk read; 6-7 chunks read ahead without a wait save about 0.2 s, below the 1 s resolution. The rest of the gap
  to `rominram=1` (7.4 s) needs the chunks before they are asked for, which a next-chunk rule cannot predict here.

## 12g. Speed: VRAM map updates by period (2026-12-02, design revision 4)
Problem: every VRAMCNT write that changes a value (and a state load) runs `Memory::updateVram`, which ends with
`updateMap9(0x6000000, 0x7000000)` and `updateMap7(0x6000000, 0x7000000)`: 4096 pages of 4 KB, each computed by the page loop's
`switch`, for the ARM9 non-TCM maps, again for the TCM maps (`updateMap9` calls itself with `tcm` set) and for the ARM7 maps, about
12,300 page computations per call. The SM64DS transition state writes VRAMCNT 18-212 times per second on the console; on the PC
(`perf`, the dark part) `updateMap9` and `updateMap7` take 8 % of the time, about 15 % of the emulation thread's work there (the PC also
draws 2D and fetches frames on that thread). Console measurement of the transition (`pmu=2`): about 50 M host instructions per loop.

Reference behaviour that must not change: after `updateMap9(0x6000000, 0x7000000)` and `updateMap7(0x6000000, 0x7000000)` the six
arrays `readMap9A`, `writeMap9A`, `readMap9B`, `writeMap9B`, `readMap7`, `writeMap7` hold for every page of the range exactly what the
page loop writes, including `jitMaskWrite`, the engine B write rule of 12b and the TCM overlay; the opcode pointers are updated as today.

Facts (page loop, `memory.cpp`): in the range, every ARM9 page takes the VRAM case: the 2 MB block (`address & 0xFFE00000`) selects
the mapping table, and the entry depends only on `address & 0x7FFFF` (block 0x06000000, engine A BG: period 512 KB = 128 pages),
`& 0x1FFFF` (0x06200000, engine B BG: 32 pages), `& 0x3FFFF` (0x06400000, engine A OBJ: 64 pages), `& 0x1FFFF` (0x06600000, engine B
OBJ: 32 pages), `& 0xFFFFF` (0x06800000 .. 0x06FFFFFF, LCDC: 256 pages). The read pointer is `mapping[...] + (address & 0x3FFF)` or null,
the write pointer the same or null (engine B with `skipStatic2D`), then `jitMaskWrite`, which depends only on the pointer. So the
non-TCM entries repeat with the block's period. The TCM pass computes the same entries, then overlays ITCM (pages below `itcmSize`) and
DTCM (pages with `address - dtcmAddr < dtcmSize`), then `jitMaskWrite` again. ARM7 (not GBA mode): entry from `vram7[(address &
0x3FFFF) >> 17]` and `address & 0x1FFFF`: period 256 KB = 64 pages, then `jitMaskWrite`. TCM sizes (`cp15.cpp`): `itcmSize = max(4 KB,
0x200 << n)`; ITCM reaches the range only for n = 18..21 (128 MB .. 1 GB; from n = 22 the `int` shift overflows and the size falls back
to 4 KB) and then covers every page of it, and main RAM, I/O, palette and OAM: ARM9 CPU accesses cannot reach VRAMCNT while ITCM is
write-enabled at n = 18..21 (except through a JIT-protected ITCM page: its write entries are masked and the write falls through to
the I/O fallback); a DMA armed beforehand (DMA uses the non-TCM maps) could; so these states are set directly in the unit self-test. `dtcmSize = max(4 KB, 0x200 << n)` with a 5-bit n: 4 KB .. 1 GB at any 4 KB base, so a DTCM area may start below
0x06000000, end above 0x07000000 or contain the whole range; the page loop compares `address - dtcmAddr < dtcmSize` with a 64-bit
`address`, without wrap-around. `jitPageIndex` returns -1 for VRAM banks and `dataTcm`, so `jitMaskWrite` never changes a
non-TCM VRAM entry, an ARM7 entry or a DTCM overlay entry of the range; only an ITCM overlay page can be masked. Callers of this exact
range: `updateVram` (non-TCM call) and `Cp15::write` with DTCM base 0x06000000 and size 16 MB (a direct call with `tcm` set).

Design:
- G1 `updateMap9(0x6000000, 0x7000000)` (exactly this range, only the outer call with `tcm == false`; a direct call with `tcm` set, as
  from `Cp15::write`, always takes the loop): for each 2 MB block the first period is computed by the
  existing page code, then copied (`memcpy` of the pointer arrays) to the rest of the block, for `readMap9B` and `writeMap9B`.
- G2 The TCM pass of that call copies the non-TCM entries of the range into `readMap9A` and `writeMap9A`, then runs the existing page code
  (base entry, overlay, both `jitMaskWrite`) only for the pages of the range that ITCM or DTCM cover (the intersections of the range with
  `[0, itcmSize)` and `[dtcmAddr, dtcmAddr + dtcmSize)`, computed without wrap-around).
- G3 `updateMap7(0x6000000, 0x7000000)` outside GBA mode: first period of 64 pages by the page code, copied to the rest.
- G4 Every other range, GBA mode and DSi mode for ranges other than VRAM take the existing loops unchanged. The page code is shared (one
  function per CPU used by the loops and by G1-G3), so the entries cannot drift apart.
- G5 Switch: `Settings::fastVramMap` (default 1; 0: the loops). PC bench env `FASTVRAMMAP`; 3DS options.txt `fastvrammap=0|1`.

Verification:
- V1 Check mode (bench env `MAPCHECK`): after every G1-G3 update the loops also compute the range into scratch arrays; the six arrays
  are compared for the range. Counters: fast updates, compared pages, masked entries, mismatches; on the fast side "TCM pages
  selected" (pages of the range for which the fast TCM pass runs the page code, the union of both intersections); on the loop side
  "ITCM overlay pages" (`address < itcmSize`) and "DTCM overlay pages" (else `address - dtcmAddr < dtcmSize`, 64-bit), counted by the
  reference loop. Rule: after every update, selected equals ITCM plus DTCM overlay pages; a difference counts as a mismatch. Pass:
  mismatches 0 in every run of V2-V3.
- V2 PC traces equal with `FASTVRAMMAP=0` and `1` (check mode on) for the six ROMs, the three states (Pokemon B2 with the right path), the
  transition state (UP held), spectests and skiptests, each with `SKIP2D` 0 and 1; fast updates > 0 where VRAMCNT changes.
- V3 Unit self-test (bench env `MAPTEST`, check mode, on a loaded core): for `SKIP2D` 0 and 1, every bank A-I set alone to each MST and
  OFS value through `Memory::writeVramCnt` (and the combinations bank C on engine B BG (MST 4) with H and I, bank D on engine B OBJ (MST 4),
  banks C/D on ARM7 (MST 2)), each under these TCM states set through `Cp15::write`: TCM off; DTCM 16 KB at 0x06100000, 0x06810000 and
  0x06FFC000; DTCM 1 MB at 0x06200000; DTCM (enabled) 16 MB at 0x05800000, 16 MB at 0x06800000, 64 MB at 0x04000000 (n = 17), 16 MB at
  0x06000000 and 1 GB at 0xC7000000 (n = 21: selected 0 and DTCM overlay pages 0); ITCM n = 18 (128 MB) with each of the four read/write enable
  combinations of the control register; ITCM n = 18 with one ITCM page protected through `Memory::jitProtect`. After each VRAMCNT write the check of V1 runs. Also DTCM base
  0x06000000 with size 16 MB set through `Cp15::write` (the direct `tcm == true` call): fast updates unchanged by it, maps equal to the
  loop. Pass: mismatches 0; DTCM overlay pages > 0, ITCM overlay pages > 0 (loop-side counters), masked entries > 0.
- V4 Mutations in the fast path only (the page code and the loops untouched), each must fail V3 (V1 mismatches) or the counter rule:
  period engine B BG 16 pages (caught with bank C on engine B BG), engine B OBJ 16 pages (caught with bank D on engine B OBJ), engine A
  BG 64, engine A OBJ 32, LCDC 128, ARM7 32; the TCM pass without the overlay pages (DTCM and ITCM cases); the DTCM overlay only when
  `dtcmAddr` lies inside the range (must fail the 0x05800000 and 0x04000000 states: map mismatches); the per-page DTCM selection
  `(uint32_t)(address - dtcmAddr) < dtcmSize` (selects all 4096 pages in the 0xC7000000 state: caught by the selected-pages rule, not
  by a map mismatch); the engine B write rule bypassed by copying `writeMap9B` from `readMap9B` for the
  engine B blocks (caught under `SKIP2D=1` with an engine B bank of count 1); the direct `tcm == true` call taking the fast path (the fast
  update counter changes).
- V5 Console: the transition state with `fastvrammap=0` and `1` (dark part as in 12e R4; VRAMCNT time per second, measured before at
  33-180 ms per second, 0.79 ms per update), SM64DS state traces equal off/on, SM64DS and Pokemon B2 state speed unchanged or better.

Status of 12g (2026-12-02): implemented as designed (`Memory::mapPage9`/`mapPage7`, the page code moved unchanged out of the loops;
`fastVram9`/`fastVram7`; check mode `checkVram9` and in `fastVram7`; `Settings::fastVramMap`, options.txt `fastvrammap=`; with `prof=1`
the log gives the VRAMCNT update time per second; the "updateMap9 per second" count reads one call per VRAM update with the fast path
instead of two). The check mode runs the loops on the real maps and restores the saved fast result afterwards (the same comparison as
scratch arrays).
- V3 (`MAPTEST`, SM64DS core): 4530 ARM9 and 4530 ARM7 fast updates over all banks, MST (bank E up to 4) and OFS values and the
  combinations, under every listed TCM state and `SKIP2D` 0 and 1: 37.11 M entries compared, mismatches 0; selected 9.98 M = ITCM 6.18 M
  + DTCM 3.79 M overlay pages; masked entries 154,624 with the protected ITCM page; the CP15 write with DTCM 0x06000000, 16 MB took the
  loop (no fast update); the 0xC7000000 state selected 0 pages.
- V4: all eleven mutations detected: the six periods (map mismatches already with TCM off), no overlay pages (mismatches with DTCM),
  the engine B write rule bypassed (mismatches under `SKIP2D=1`), DTCM only inside the range (mismatches at 0x05800000), the 32-bit
  selection (selected-pages rule at 0xC7000000), the direct TCM call on the fast path (fast updates 4536 instead of 4530).
- V2: traces equal off/on for the six ROMs, the three states, the transition state, spectests and skiptests, each with `SKIP2D` 0 and
  1; mismatches 0 (fast updates: transition state 873, SM64DS from boot 207, NSMB 191, spectests 58).
- V5 (console): transition state VRAMCNT time per dark second 138.7 ms -> 40.4 ms, core time per loop in the dark part 137.9 -> 117.5 ms
  (-15 %); traces equal off/on for the SM64DS state (327 frames) and the transition state (302 frames), id3D and image CRC included;
  SM64DS state 14.42, Pokemon B2 state 13.63 loops/s (as before).

## 12h. Speed: flat register file of the interpreter (2026-12-02, design revision 5)
Problem: the console runs about 130 host instructions per guest instruction (`pmu=2`: 45.6 M instructions and 94 M cycles per loop in
the dark part of the SM64DS transition, about 0.35 M guest instructions), with 30 % of the cycles in data-dependency stalls (`pmu=3`).
Every register access of the interpreter goes through `uint32_t *registers[32]` (`*registers[n]`): two dependent loads.

Reference behaviour that must not change: the ARM9/ARM7 architectural state and every instruction's effect, the save state format, the
JIT's register copies, the HLE BIOS; with the one accepted exception of F4 (c).

Facts (`interpreter.h/.cpp`): `registers[0..15]` point to the current mode's storage (`registersUsr[0..7, 15]` always; r8-r14 to
`registersUsr`, `registersFiq` (r8-r14), or the IRQ/SVC/ABT/UND banks (r13-r14)); `registers[16..31]` always point to `registersUsr`
(the user bank used by LDM/STM with `^` without R15 in the list); `swapRegisters` (from `setCpsr` and `loadState`) remaps r8-r14 and
`spsr` for the six modes and leaves both unchanged for an unknown mode value (it logs it). `registers` is private (friend: `Jit`).
Direct users of the banks: the eight STM `^` functions (read `registersUsr[i]`), save state, `init`/`directBoot` (write
`registersUsr[15]`, `[12..14]`, `registersIrq[0]`, `registersSvc[0]`), the constructor. Other users of `registers`: the eight LDM `^`
functions (`&registers[16]` as the user view), the handlers that keep a register pointer (`op0 = registers[rd]`, `op0 != registers[15]`),
`handleReserved` (DLDI), the HLE BIOS (`execute(vector, registers)`, `uint32_t **`), the JIT (`*cpu->registers[i]` in `Jit::execute`,
native on the 3DS only; on the PC blocks run through `Interpreter::jitStep`), `debugHash` (current mode's r0-r15 only), `getPC`. In the
writeback forms of the `^` functions the base is read and updated before the transfer loop: `stm*UW` write the ARM7 early writeback
(`if (arm7 && (opcode & (BIT(op0 + 1) - 1)) > BIT(op0)) *registers[op0] = address;`), `ldm*UW` add or subtract `m << 2` first; an ARM9
`ldm*UW` writes the final address after the loop under a condition. Paths that change the mapping inside a handler: `setCpsr` from the
12 ALU-S handlers with Rd = 15, `msrRc`/`msrIc`, `exception`, `handleHleIrq`/`finishHleIrq`, the eight LDM `^` with R15, `init`,
`directBoot`; and an ARM7 store to HALTCNT with bits 7-6 = 01 (`Memory::writeHaltCnt` -> `Core::enterGbaMode` -> `init()` and, without a
real GBA BIOS, `directBoot()`) inside any store handler.

Design:
- F1 `uint32_t regs[16]` holds the current mode's registers; the bank arrays and `spsr` stay as they are. `bankMode` (initially user)
  is the mode whose r8-r14 are in `regs`. `swapRegisters(value)`: for an unknown mode it logs and returns (as before); otherwise it stores
  `regs[8..14]` into `bankMode`'s storage, loads them from the new mode's storage, sets `spsr` and `bankMode`.
- F2 `syncBanks()` writes `regs` to their storage (r0-r7 and r15 to `registersUsr`, r8-r14 to `bankMode`'s storage); `loadBanks()` reads
  them back. In all 16 `^` functions `syncBanks()` comes after the base read and update (after the ARM7 early writeback in `stm*UW`,
  after the `+=`/`-=` in `ldm*UW`) and immediately before the transfer loop; STM `^` then reads `registersUsr` as before; LDM `^` without
  R15 writes `registersUsr` in the loop and `loadBanks()` follows immediately after the loop, before the ARM9 final writeback (which the
  old code wrote after the loop into the same storage). Also: `saveState` syncs before writing; `loadState` sets the mapping as
  `swapRegisters(cpsr)` did (`bankMode` from a known mode, else unchanged) and loads. `init` and `directBoot` write, after their
  `setCpsr`, directly with no sync or load: `init` `regs[15]` (supervisor mode), `directBoot` `regs[12..15]` (system mode, whose r12-r15
  are the user registers the old code wrote) and `registersIrq[0]`, `registersSvc[0]` (storage of modes that are not `bankMode` after
  `setCpsr(0xDF)`).
- F3 Mechanical rewrite: `*registers[n]` -> `regs[n]`, `registers[n]` -> `&regs[n]`; the HLE BIOS takes `uint32_t *`; the JIT copies
  `cpu->regs[i]`; `debugHash`, `getPC` read `regs`; a read-only `getCpsr()` is added (for V2).
- F4 Pointers and bank copies across a mapping change: (a) the `setCpsr` callers are equivalent: the ALU-S handlers write `*op0` (only
  R15 reaches the `setCpsr` branch) before `setCpsr` and do not use `op0` after it; MSR, `exception`, the HLE IRQ entry/exit, `init` and
  `directBoot` access the current mode's registers only through `regs[n]` after the mode change (reads and writes of the new mode, as the
  pointer table gave them after the remap; `directBoot` also writes the IRQ and SVC r13 storage, see F2); the LDM `^` with R15 load into `regs` (the current mode) before `setCpsr`. (b) Handlers that use a kept pointer or
  `registersUsr` after `core->memory.write`: the post-indexed STR/STRH/STRB (`*op1 += op2` after the store), SWP/SWPB (rewrite `*op0`), STRD
  post-indexed (`strdPt`: `*op1 += op2` after both writes) and pre-indexed (`strdPr`: `*op1 + 4` after the first write), the STM `^`
  loop (later iterations read `registersUsr`). They differ only if the write changes the mapping, which only the HALTCNT path can do, and
  only an ARM7 store reaches HALTCNT: `strdPt`/`strdPr` return before any write on the ARM7 (ARM9 exclusive), so they cannot differ.
  Handlers that index the table again after a write (`*registers[n]` in the STM/PUSH loops, the STM and Thumb STMIA writeback, the LR
  of `pushLrT`) read the new mode's register in both versions.
  (c) Accepted exception: an ARM7 store that enters GBA mode through HALTCNT and is (i) a post-indexed STR/STRH/STRB or SWP whose Rn
  or Rd is r8-r14: the writeback lands in the new mode's register instead of the old mode's bank, or (ii) an STM `^` with registers
  after that store in its list: a later stored r15 is the value before the re-initialisation's pipeline flush. NooDS-3DS does not run GBA
  mode, and DS software enters it only through a plain store to HALTCNT.

Verification:
- V1 PC traces (screens, `debugHash`, cycles) equal to the current build for the six ROMs, the three states, the transition state,
  spectests, Pokemon B2 from boot, `JIT=2` runs of SM64DS, the transition state and jittests (600 frames each), and `tools/banktests`
  (150 frames). banktests runs on the ARM9 and the ARM7 (ARMv4T code, interrupts off, all banks and SPSRs saved first and restored last):
  every bank and SPSR set by MSR to every mode; STM `^` and LDM `^` without R15 from FIQ, IRQ, SVC, ABT and UND, 13 forms each: the
  four addressing modes without writeback (`ia r2, {r0-r14}`, `ib r2, {r2, r8-r14}`, `da r3, {r1, r3, r13, r14}`,
  `db r13, {r0, r1, r13, r14}` for STM: r1 is the output pointer, which differs from test to test, so a stale user copy shows;
  `db r13, {r0, r13, r14}` for LDM (unchanged: a missing `loadBanks` shows in the loaded r0, which the test outputs)) and with writeback (`ib r2!, {r2-r6}`, `da r3!, {r1, r3, r5}`, `db r4!, {r1, r2, r4}`, `ia r5!, {r5}`,
  `ib r6!, {r8-r14}`, `db r8!, {r8-r14}`, `ia r13!, {r0, r13, r14}`, `ib r3!, {r1, r3, r5}`, `ia r4!, {r2, r4}`), so every one of the 16
  functions runs with Rn in the list and, for the writeback forms of all four modes, with Rn not first (the ARM7 early writeback); Rn first,
  middle, last, only and absent, banked (r8, r13) and unbanked; the base starts in the middle of a 64-word scratch area that is filled
  with a per-test pattern and dumped completely; the final Rn is copied to r7 right after the instruction (in the test mode) and output;
  the LDM tests also output the loaded r0/r1 and leave r2-r6 for the dump; MOVS PC, LR from SVC and LDM with PC `^` from IRQ; an unknown
  mode value (0x00) between writes, then known modes; after every test all of r2-r6, r8-r14 of SYS and FIQ, r13/r14 of IRQ, ABT, UND, SVC
  and the five SPSRs are dumped (8708 words per CPU); the ARM9 shows the word counts and checksums of both CPUs and of each 1024-word part
  (21 lines); the ARM7 then stays in IRQ mode with distinct banked registers.
- V2 Save states across builds: a state saved by the new build (bench `SAVEMID`, which prints both CPUs' mode from `getCpsr()`) at a
  frame and loaded by the current build continues with traces equal to the saving build's own continuation, and the reverse direction;
  states: banktests frame 100 (ARM7 mode 0x12 with banked r8-r14 live, printed) and SM64DS from boot frame 300 (modes printed). The record
  names ROM, frame and printed modes.
- V3 Mutations, each must fail a named check: STM `^` with `syncBanks` at function entry (banktests: the ARM7 `stm*UW` early writeback;
  `stmibUW` checked separately); `stmibU`, `stmdaU`, `stmdbU` without `syncBanks` and `ldmibU`, `ldmdaU`, `ldmdbU` without `loadBanks`
  (banktests: the non-writeback forms); LDM `^` with `loadBanks` after the ARM9 writeback (banktests, `ldmdbUW`); `swapRegisters`
  without storing the old r8-r14 (banktests); `saveState` without `syncBanks` and `loadState` without `loadBanks` (V2). Prototype (record:
  differing words of the frame-150 result buffers against the current build, in the named form, on the ARM9 and the ARM7): `stmibU`
  no sync: `ib r2` word 35-39 (scratch r8-r12) in SVC mode; `stmdaU`: `da r3` the stored r1/r3 in all five modes; `stmdbU`: `db r13`
  the stored r1 in all five modes; `ldmibU`/`ldmdaU`/`ldmdbU` no load: the final Rn and loaded registers of their forms in all modes;
  `ldmdbUW` late load: `db r8!` (ARM9 only: the ARM9 final writeback); `stmibUW` early sync: `ib r3!, {r1, r3, r5}` the stored r3
  (ARM7 only: the early writeback). Before revision 4 the `stmdbU` mutant changed the trace only through calico's `armContextSave`
  (`stmdb r0, {r4-r14}^`, thread switch), not through the test form. With `init`/`directBoot` as in F2 the 15 V1 runs and banktests are
  equal to the current build.
- V4 Console: traces (`trace=1`, `rtc=1`, id3D and image CRC) equal to the current build for the SM64DS state and the transition state,
  with `jit=0` and with `jit=2` (`Jit::execute` and its register copies run natively only there); `jittest=N` with 0 mismatches and both
  translator mutations detected, as before; speed. Prototype figures (console): SM64DS state 14.46 -> 15.21 loops/s; dark part of the
  transition 123.2 -> 113.4 ms core time per loop, data-dependency stalls 28.9 M -> 25.1 M, cycles 94.3 M -> 87.8 M per loop.

Status of 12h (2026-12-02): implemented as designed (`interpreter.h/.cpp`, `interpreter_alu/branch/transfer.cpp`, `jit.cpp`,
`hle_bios.h/.cpp`; `getCpsr()` added; the source equals the verified prototype). V1: the 15 bench runs (600 frames, incl. the three
`JIT=2` runs) and banktests (150 frames, 8708 words per CPU) equal to the current build. V2 (bench `SAVEMID`, the new build prints the
modes: banktests frame 100 arm9 0x1f arm7 0x12, SM64DS boot frame 300 arm9 0x1f arm7 0x1f): the state files of both builds are
byte-identical; each state loaded by either build equals the other build's load for all 120 frames and the saving build's
continuation from the third frame (the first two frames after a mid-frame load differ from the continuation in the current build as
well: partial screens of frame 1, ARM9 cycles of frame 2). V3: the eight banktests mutations of the record above (prototype, same
source) and, on this source, `swapRegisters` without storing the old r8-r14 (banktests trace from frame 1), `saveState` without
`syncBanks` (state file differs, its load differs from the continuation) and `loadState` without `loadBanks` (the current build's state
loaded differs from the continuation) are detected. V4 (console): traces equal to the current build with 0 differing lines for the
SM64DS state and the transition state, `jit=0` and `jit=2`; `jittest=50000` PASS with both mutations detected; SM64DS state 14.43 ->
15.18 loops/s, dark part of the transition 123.2 -> 113.3 ms core time per loop.

## 12i. Speed: handler dispatch through plain function pointers (2026-12-02, design revision 3)
Problem: after 12h the interpreter still spends about 125 host instructions per guest instruction in the dark part of the SM64DS
transition (`pmu=2`: 44.1 M instructions, 88.1 M cycles per loop). Every guest instruction is dispatched in `Interpreter::runOpcode`
through a pointer to member function: `(this->*armInstrs[i])(opcode)` / `(this->*thumbInstrs[i])(opcode)`. Under the ABI of every
target (Itanium C++ ABI; its ARM variant keeps the virtual flag in the adjustment word) such a call loads the two-word table entry, tests
the virtual flag, adds the `this` adjustment and only then branches: a dependent load, a test and a branch more than a call through a
plain function pointer.

Reference behaviour that must not change: every guest instruction runs the same handler with the same `this` and opcode as now; nothing
else changes (handlers, `armInstrs`/`thumbInstrs`, `condition`, JIT, save states).

Facts (`interpreter.h/.cpp`, `interpreter_lookup.cpp`): `armInstrs[0x1000]` and `thumbInstrs[0x400]` are static tables of
`int (Interpreter::*)(uint32_t / uint16_t)`, constant-initialised in `interpreter_lookup.cpp` with `&Interpreter::name` entries; their
only use is `runOpcode` (one ARM and one Thumb call site). `Interpreter` has no virtual functions and no base class. Interpreters are
built only as `Core::interpreter[2]`. Compilers: devkitPro GCC (3DS, Switch, Wii U), the Vita SDK GCC, the host compiler for the
desktop and console `Makefile` (GCC on Linux and MinGW, clang on macOS), clang in Xcode (macOS/iOS) and the Android NDK. GCC supports extracting a plain function pointer from a bound pointer to member function
(`(Fn)(obj->*pmf)`, warning `-Wpmf-conversions`; no build passes `-pedantic` or `-fno-threadsafe-statics`); the result is the member
function's address, called with the object as its first argument. Two premises make that call equal to the member call: (P1) the
member function's calling convention passes `this` as the first argument (true for the Itanium C++ ABI and its ARM variant on every
GCC target here except 32-bit x86 Windows, where GCC gives member functions `thiscall`: `this` in ECX); (P2) the member pointer's
`this` adjustment is zero, which the conversion drops (the two-word entry: function address and adjustment; under the ARM ABI the
adjustment word is twice the offset plus the virtual flag, under x86-64 the virtual flag is bit 0 of the address word). Clang does not
support this extension.

Design:
- G1 Under `NOODS_FN_DISPATCH` (defined in `interpreter.h` when `__GNUC__`, not `__clang__` and not `_WIN32` with `__i386__`, for P1): `static ArmFn armFns[0x1000]` and
  `static ThumbFn thumbFns[0x400]` (`int (*)(Interpreter*, uint32_t / uint16_t)`), filled once by `initFns(any)`:
  `armFns[i] = (ArmFn)(any->*armInstrs[i])`, `thumbFns[i] = (ThumbFn)(any->*thumbInstrs[i])` inside the initialiser of a
  function-local static (thread-safe one-time initialisation; the values do not depend on `any`), with `-Wpmf-conversions` suppressed
  locally; the constructor calls `initFns(this)`. P2 is checked for every entry during the fill: the entry is copied into two
  `ptrdiff_t` words (a `static_assert` checks that size) and a non-zero adjustment word prints the handler index to `stderr` with
  `fprintf` (independent of `LOG_LEVEL`, which is 0 in every repository build; visible on the desktop only, no console frontend
  attaches `stderr`) and aborts;
  `static_assert(!std::is_polymorphic<Interpreter>::value)` also rejects virtual handlers at compile time (the x86-64 virtual flag is
  not in the adjustment word). Targets: built and tested are x86-64 Linux GCC (bench, W1/W2) and the 3DS (W3); the Switch (AArch64),
  Wii U (PowerPC) and Vita (ARM) builds and the other GCC hosts of the desktop `Makefile` (Windows x86-64 with MinGW-w64, Linux on
  other architectures) also enable it and are not built here (P1 holds for their ABIs, P2 is checked at start-up).
- G2 `runOpcode` calls `armFns[index](this, opcode)` and `thumbFns[index](this, opcode)` with the same index expressions; without
  `NOODS_FN_DISPATCH` (clang) the member-function-pointer calls stay as they are.
- G3 Nothing else changes.

Verification:
- W1 PC traces (screens, `debugHash`, cycles) equal to the 12h build for the 15 runs of 12h V1 (600 frames, incl. the three `JIT=2`
  runs) and banktests (150 frames), with the GCC build; a clang build of 12i equal to a clang build of 12h for the same 16 runs (the
  fallback path; GCC and clang builds of the same source differ from each other on several commercial ROMs already in 12h, so the
  clang comparison is clang against clang); `nm` shows `armFns` in the GCC build and not in the clang build.
- W2 Mutations on the PC GCC build, each must fail W1 (banktests and SM64DS boot, 300 frames): `armFns` filled from the next entry
  (`(i + 1) & 0xFFF`); `thumbFns` filled from `i ^ 1`; one `armFns` entry (0x1A0, `MOV Rd, Rm, LSL #imm`) left empty; the P2 check of
  the ARM loop reading the address word only for the last entry (`i == 0xFFF`) and, run separately, that of the Thumb loop only for
  its last entry (`i == 0x3FF`): each must abort at start and print exactly that index (shows both loops reach and check their last entry).
- W3 Console: traces (`trace=1`, `rtc=1`, id3D and image CRC) equal to the 12h build for the SM64DS state and the transition state with
  `jit=0` and `jit=2`; `jittest=50000` PASS, including its own two translator mutations (the self-test of 12h V4); speed and
  `pmu=2`/`pmu=3` in the dark part of the transition. The W2 mutations are not run on the console.

Prototype (the source of G1-G2 applied to 12h; revision 3 for W1 GCC and the two check mutations, revision 2, which differs only in the
abort message, for the rest; all repeated on the final source): W1 GCC 16 of 16 equal, clang-12i equal to clang-12h 16 of 16, `armFns`
only in the GCC build; W2 all five detected (the first two change both traces, the third crashes on the empty entry; the two check
mutations abort at start with "ARM handler 4095" and "THUMB handler 1023"); W3 0 differing lines in the four console runs, `jittest` PASS with its two mutations detected, SM64DS state 15.27 -> 15.66
loops/s, dark part of the transition 112.9 -> 103.8 ms core time per loop, cycles 87.9 M -> 81.9 M, instructions 44.0 M -> 42.2 M,
data-dependency stalls 25.0 M -> 23.4 M per loop.

Status of 12i (2026-12-02): implemented as designed (`interpreter.h`, `interpreter.cpp`; the source equals the revision 3 prototype).
On this source: W1 GCC 16 of 16 equal to the 12h build, clang-12i equal to clang-12h 16 of 16, `armFns` in the GCC build only; W2 all
five detected (the two table mutations change the banktests and SM64DS traces, the empty entry crashes, the check mutations abort at
start with "ARM handler 4095" and "THUMB handler 1023"); W3 (console) 0 differing lines for the SM64DS state and the transition state
with `jit=0` and `jit=2`, `jittest=50000` PASS with its two mutations detected, SM64DS state 15.27 -> 15.64 loops/s, dark part of the
transition 113.0 -> 106.5 ms core time per loop, cycles 88.3 M -> 82.8 M, instructions 44.1 M -> 42.3 M, data-dependency stalls
25.0 M -> 23.9 M per loop.

## 12j. Speed: run loop of the interpreter (2026-12-02, design revision 2)
Problem: after 12i the run loop around each guest instruction (fetch, condition, dispatch, the scheduler check) costs about as much as
the handlers: on the PC (`perf`, SM64DS transition, 3D stubbed) the `jit=0` run loops with the inlined `runOpcode` take 13.6 % of the
time against about 12 % for all handlers together; on the 3DS the ARM9 ARM-state path of `runCoreNds` is about 50 instructions
including the dispatch. The JIT is no alternative yet: `jit=2` runs the SM64DS state at 12.60 loops/s against 15.63 with `jit=0`.

Reference behaviour that must not change: every guest instruction, event and task in the same order with the same cycles; save states.

Facts: `runOpcode` looks up every ARM instruction in `condition[((opcode >> 24) & 0xF0) | (cpsr >> 28)]` (0 false, 1 true, 2 reserved:
`handleReserved`); in `interpreter_lookup.cpp` the row of condition AL (0xE) is 1 for all 16 flag values, that of 0xF is 2.
Writers of the event queue `Core::events` (sorted `std::vector`): `Core::schedule` (sorted insert; also from inside an instruction,
e.g. a timer or DMA register write), the task loops of the six run functions (`erase(begin())`), `Core::loadState` (clear and refill;
called between `runCore` calls), `Core::resetCycles` (a task: subtracts from every event, then `schedule`), `Core::enterGbaMode` (from an
ARM7 HALTCNT store inside an instruction, or from the `Core` constructor for a direct GBA boot: clear, then four `schedule` calls;
its last queue change is `schedule`), the `Core` constructor (`schedule`). Readers of `events[0]`: the per-instruction loop
conditions of `runCoreSingle` (`while (events[0].cycles > arm.cycles)`), `runCoreNds` and `runCoreDsi` (`while (events[0].cycles > globalCycles)`); the slice loops
(`runCoreSingleSliced`, `runCoreNdsSliced`: loop condition and the `std::min` slice targets; both `do ... while` loops of `runSlice`;
`jitStep`; the slice limit in `jit.cpp`); `globalCycles = events[0].cycles`, `while (events[0].cycles <= globalCycles)` and the task
index in all six task loops; `Core::saveState`. Each loop condition reads the first event through the vector (two dependent loads per
instruction in the `jit=0` loops).

Design:
- H1 `runOpcode`: an ARM instruction whose condition field is 0xE dispatches directly (`armFns`, or the member table without
  `NOODS_FN_DISPATCH`) before the condition table; other conditions take the existing switch.
- H2 `uint32_t Core::nextEvent` holds `events[0].cycles` while one of the two `jit=0` per-instruction loops runs: `runCoreSingle` and
  `runCoreNds` set it right before their inner loop (every outer iteration, after the task loop), and `Core::schedule` sets it after
  its insert. Inside an inner loop only instructions run, and an instruction changes the queue only through `schedule` (including
  `enterGbaMode`, whose last change is a `schedule`); erases, `loadState` and the task `resetCycles` happen outside the inner loops,
  and the next inner loop starts with a fresh value. The two loop conditions compare against `nextEvent`; every other reader, including
  `runCoreDsi` (DSi mode, not run by any check here) and the slice functions, keeps `events[0]`. Not saved: the state format is
  unchanged.
- H3 `NOODS_EVENT_CHECK` (bench builds only, off in every repository build): the two loop conditions read the cache through
  `Core::checkedNextEvent()`, which compares it with `events[0].cycles` at every evaluation, including the one that ends the loop, and
  aborts with both values on a mismatch.

Verification:
- X1 PC traces equal to the 12i build for the 15 runs of 12h V1, banktests and a mid-run load (SM64DS from boot, at frame 400 line 100
  the frame-300 boot state of 12h V2 is loaded into the running core, 500 frames): with GCC, with a GCC build with `NOODS_EVENT_CHECK`
  (no abort), and clang-12j against clang-12i.
- X2 Mutations, each must change a trace (banktests 150 frames, SM64DS boot 300 frames, the SM64DS state 300 frames, the mid-run load,
  against the 12i build): `schedule` without setting the cache; the set before the inner loop of `runCoreSingle` removed; that of
  `runCoreNds` removed; the fast path for condition 0xD instead of 0xE; the fast path for conditions >= 0xE (0xF dispatched as AL).
  The three cache mutations must also abort a `NOODS_EVENT_CHECK` build on SM64DS boot (shows that H3 sees a stale value).
- X3 Console: traces equal to the 12i build for the SM64DS state and the transition state with `jit=0` and `jit=2`; `jittest=50000`
  PASS including its two translator mutations; speed.

Prototype (revision 2 source): X1 16 of 16 equal with GCC, with the check build (no abort) and clang against clang, the mid-run load
equal with all three (check build: no abort). X2: all five change every one of the four traces; the three cache mutations abort the
check build. X3: 0 differing lines in the four console runs, `jittest` PASS with its two mutations detected; 12i 103.9 -> 100.4 ms dark
core time per loop and 15.68 -> 16.46 loops/s, cycles 82.4 M -> 77.1 M, instructions 42.2 M -> 40.1 M, data-dependency stalls
23.5 M -> 20.3 M per loop. Revision 1 measured H1 alone at 104.8 ms and 16.17 loops/s against 106.6 ms and 15.64 loops/s.

Status of 12j (2026-12-02): implemented as designed (`interpreter.cpp`, `core.h`, `core.cpp`; with the notes of the design review:
`<cstdio>`/`<cstdlib>` in `core.h`, the `NEXT_EVENT` macro below the includes). On this source: X1 16 of 16 equal to the 12i build
with GCC, the check build (no abort) and clang against clang, the mid-run load equal with all three; X2 all five change all four traces,
the three cache mutations abort the check build; X3 (console) 0 differing lines in the four runs, `jittest=50000` PASS with its two
mutations detected, SM64DS state 15.66 -> 16.46 loops/s, dark part of the transition 104.0 -> 101.3 ms core time per loop, cycles
82.2 M -> 77.3 M, instructions 42.2 M -> 40.1 M, data-dependency stalls 23.5 M -> 20.3 M per loop.

## 12m. Speed: 2D fast paths for objects and the 3D layer (2026-12-04, design revision 7)
Problem: in the SM64DS gameplay state the emulation waits 4.45 ms per frame for the 2D thread (console, `jit=0`, 16.27 loops/s). The wait
happens on lines 64..191, where both CPUs are halted, so the frame time there is the 2D thread's time per line. Engine A (engine B
is skipped as unchanged, 12b) costs per frame: objects 1.97 ms, backgrounds 2.59 ms, blending and output 1.80 ms, the layer clear
0.57 ms (console counters; each section includes its timer reads). Measured on the console (scratch counters): DISPCNT A = 0x08011108
(mode 0, BG0 = 3D, OBJ on, no BG1-3, no windows), no object passes the line test on any line, and all 49152 pixels per frame are 3D
pixels with alpha 31 (the 6-bit alpha field bits 18-23 = 63). BG0's time is mostly the conversion of the 3D frame on line 0 (pica3d `convert` 2.61 ms per frame), not changed
here. So the objects cost is the scan of 128 OAM entries per line, and blending is the per-pixel rule chain for pixels that never
blend.

Reference behaviour that must not change: every pixel of both engines' framebuffers in every line, in every mode (DS and GBA),
including the object window bits.

Facts (`gpu_2d.cpp`): `drawObjects<gbaMode>(line, window)` loops over the 128 entries; it skips an entry whose attribute 0 bits 8-9 are
2 (disabled) or whose type does not match `window`, then the line test `spriteY = (mosaic ? line - line % (V + 1) : line) - y`,
`0 <= spriteY < height2` (y = bits 0-7, minus 256 when >= 192; height2 = the height, doubled for rotscale with double size, bits 8-9
= 3; the mosaic V size is at most 15). Objects are drawn in OAM order and the first one drawn wins at equal priority. `drawScanline`
(DS) clears both layers to the backdrop, priorities to 4 and blend bits to 5, draws the objects (window first), then the BGs from 3 to
0 (BG0 is always drawn last; mode 6 has none), then blends. BG0 with 3D (`drawText`, `dispCnt` bit 3) puts every 3D pixel with alpha
> 0 through `drawBgPixel`, which applies the windows and the two-layer priority rule. Blending: a 3D pixel whose second layer is a
second target and whose alpha is 31 is not changed; one whose second layer is not a second target is not changed in modes 0 and 1.

Design:
- O1 Object candidates (DS mode): `Gpu2D` keeps a copy of its OAM (`objOam`) and per line a 128-bit set of the entries whose Y range
  `[y, y + height2 + (mosaic ? 15 : 0))` contains the line (`objLines`, `objAny`), built from the copy (never from the live OAM, which
  the emulation thread may write meanwhile: the sets always match what the compare checks) for entries that are not disabled.
  `drawObjects` builds them on its first call (`objValid` false: the zero-initialised copy may equal a zero OAM) and on every later
  call compares the OAM with the copy (1 KB `memcmp`) and rebuilds when it differs, so any OAM write,
  also mid-frame, a state load or a reset, is seen before the line is drawn. It returns when the line has no candidate, else runs the
  unchanged loop body for the candidates in ascending OAM order. The range is a superset of the lines where the line test can pass
  (with mosaic, `line - line % m` lies in `[line - 15, line]`), and the body still applies every test, so the drawn pixels are the
  same. GBA mode loops over all 128 entries as before.
- O2 BG0 3D copy: when no object passed the line test on this line (`objSeen`, set by the body after the line test, also for window
  objects; reset at the start of `drawScanline`), BG1-3 and all windows are off (`dispCnt & 0xEE00` = 0), every pixel of both layers
  still holds the clear values; `drawBgPixel` would then move the backdrop to the second layer (no change) and store the pixel, BG0's
  priority and blend bit 0 in the top layer. O2 does exactly these three stores per pixel with alpha > 0. The OBJ-window bit 15 belongs
  to the condition although a window object sets `objSeen` on its own lines: `drawBgPixel` reads bit 24 of the framebuffer line, which
  on a line without objects still holds the previous output there (display mode 0 fills it with 0xFF, bit 24 included).
- O3 Blend skip: in blend modes 0 and 1 a pixel of the top layer with bit 26 (3D) and alpha 31 (`& 0x4FC0000 == 0x4FC0000`) is left as
  it is, before the rule chain (which leaves it unchanged in both modes, see the facts).

Verification:
- X1 PC traces (screen CRCs and CPU state per frame) equal to the 3ds-port head (51c42b7) for the nine runs of `traces.sh` (six ROMs from
  boot, three game states, 600 frames), `skiptests`, `spectests` and the new `tools/objtests` (600 frames).
- `tools/objtests` (engine A, 3D on BG0 at priority 1 with an opaque and a translucent quad, 28 sprites; five more 3D quads over the backdrop with polygon alpha 30, 29, 27, 23 and 15, 6-bit fields 61, 59, 55, 47 and 31,
  each clearing one of alpha bits 19..23): before the cycle three
  frames with the OAM all zero and sprites on (the sets must be built although the OAM equals the initial zero copy); two overlapping
  priority-0 sprites in OAM word 0 and two overlapping across words 0 and 2 (entries 2 and 64), a priority-2 sprite under the translucent quad, a sprite at Y 240 (wraps to lines 0..15), a rotscale
  sprite with double size, an 8x8 sprite at Y 153 with vertical mosaic 16 (its row 7 on lines 160..175: needs the full widening of
  15), a 32x8, an 8x32 and a 64x64 sprite (the last on lines 176..191); the sprites use OAM entries in all four 32-entry words (0-2,
  33, 40-43, 64, 70, 71, 100-102, 110, 127; 10..21 in phase 13), an 8x8 sprite at Y 191 (the highest Y that does not wrap), a
  rotscale sprite without double size (entry 43). 14 phases of 30 frames: BG1 on, BG2 on, BG3 on, window 0 and window 1 (each alone) without BG0
  inside, brightness increase and decrease on BG0, the base scene (phase 0), all twelve shape/size combinations alone and fully on
  the screen (phase 13, entries 10..21), alpha blending of sprites, an OAM write at line 100 to entry 127 that moves it below
  that line, only the wrapping sprite and a double-size 64x64 rotscale sprite at Y 192 (wraps to -64, drawn on lines 0..31), OBJ off, and an OBJ-window phase (only a type-2 sprite, WINOUT's OBJ-window byte without BG0,
  display mode 0 on even frames).
- X2 Mutations, each must change the objtests trace against the head: A no mosaic widening; A14 widening 14; B height instead of
  height2; C no wrap of Y >= 192; C2 the wrap at Y >= 193; C3 the wrap at Y >= 191; D the OAM compared on line 0 only; D2 only its first 256 bytes compared; E candidates in descending
  order; E2 the words in descending order (bits ascending); V without `objValid`; W1 only the first word of the sets; N the heights table holding the widths; P the range cut at line 191; F O2 without
  `objSeen`; G9/G10/G11 O2 without BG1/BG2/BG3's bit; H13/H14/H15 O2 without window 0/window 1/OBJ window's bit; I O3 also in mode 2;
  T0..T11 one entry of the heights table reduced by 8 (each); I3 O3 in every mode but 2; I4 O3 without the alpha test (bit 26 only); I5 O3 for alpha fields >= 60; I6/I7/I8/I9 O3's mask without bit 23/20/21/22; Q O2 without the alpha > 0 test; J bits 8-9 & 2 taken as disabled (drops double size); J2 bits 8-9 = 1 taken as disabled (drops plain rotscale); L O2 storing blend bit 5.
  Equivalent (no output change, not tests): a missing `objSeen` reset (only disables O2 on later lines); O2 without the priority
  store (nothing reads priorities after BG0).
  Same-line race (threaded 2D, the class accepted in 12b): O2 reads DISPCNT when BG0 is drawn; a DISPCNT write that clears a BG1-3 or
  window bit while the 2D thread draws that line can let O2 draw BG0 over a BG drawn earlier on the line (one line, next frame
  correct). The same holds for an OAM write between the compare and the loop body (one line with old candidates and new attributes).
  Not mutation-tested: the `!gbaMode` guard (no GBA ROM with sprites among the traced runs; GBA mode keeps all 128 entries by code); O3's mask without bit 18
  (field 62, the only value that separates it, needs fog or anti-aliasing); O2's `data[i << resShift]` index (differs only with
  `highRes3D` on).
- X3 Console: traces of the head and the 12m build equal line by line (screens and CPU state) for the SM64DS state, the transition
  state and objtests (`jit=0`, 50 s); speed and the 2D wait, two rounds.

Prototype (scratch, revision 1 logic with file-scope state and the first objtests): X1 the nine runs and objtests equal; X2 eleven
mutations changed 60..539 of 600 frames;
console SM64DS state 16.27 -> 16.75 loops/s, wait 4.45 -> 2.69 ms, objects 1.97 -> 0.90 ms, BG 2.59 -> 1.67 ms, blend 1.80 ->
1.34 ms per frame (timer reads included); the transition state 14.8-15.2 -> 15.6 loops/s.

Status of 12m (2026-12-04): implemented as designed (`gpu_2d.h`, `gpu_2d.cpp`, `tools/objtests`). On this source: X1 the twelve runs
equal to the head (51c42b7); X2 all 45 mutations change the objtests trace (3..536 of 600 frames; V only the three zero-OAM frames; T3, T4, T6, T7, T8, T10, T11 the 30 frames of phase 13). X3 (console, this source and ROM): 0
differing lines between the head and the 12m build (SM64DS state 343, transition 327, objtests 417 lines, screens and CPU state);
speed with this source's code (two rounds each): SM64DS state 16.26 / 16.29 -> 16.65 / 16.65 loops/s, 2D wait 4.45 / 4.46 -> 2.63 ms,
objects 1.97 -> 0.83 ms, BG 2.59 -> 1.66 / 1.67 ms, blending and output 1.80 -> 1.31 ms per frame; transition state 15.24 / 15.23 ->
15.23 / 15.21 loops/s (no change: its CPUs are busy on most lines, so the 2D thread is rarely the critical path).

## 12o. Speed: frame fetch of the 3DS frontend (2026-12-06, design revision 2)
Problem: in SM64DS gameplay the frame handover costs about 5 ms per loop on the console (scratch timers, profiling on, per second at
17.4 loops/s: compare 30 ms, copy 5.5 ms, convert 22 ms, push 29 ms). `Gpu::getFrameNative` compares each half of every fetched frame
with the previous one by `memcmp` (192 KiB; the static bottom screen is always equal, so it is always read to the end) and the V-blank
push allocates a new 384 KiB frame buffer per frame. With the measured fetch work removed (a scratch build) SM64DS gameplay ran
17.76 -> 18.29 loops/s and the transition 16.7 -> 17.0 (profiling off, the old gameplay state).

Reference behaviour that must not change: the outputs of `getFrameNative` (`rgb8`, `mask3D`, `texOrder`, `changed`) for every fetched
frame, and everything else of the core.

Facts: `Gpu2D::framebuffer` is private; it is written only by `drawScanline` (the final copy, display modes 0-2, master brightness,
the OBJ-window bit 24 set by `drawObjects` inside it) and `drawGbaScanline`; the engine B skip of 12b returns from `drawScanline`
before anything is written; `loadState` does not touch it. The push (`scanline355` at V-blank, `frames == 0`, fewer than two queued)
copies the engine shown on each half (`POWCNT1` bit 15) or fills both halves with 0 (LCDs off, bit 0 = 0); the GBA push builds a
frame of its own. `getFrameNative` keeps the previous raw frame per half in function statics and skips an equal half (`changed` bit
0: the caller keeps its previous outputs). A `POWCNT1` byte change marks engine B changed (memory.cpp, 12b's register shadow), so
engine B draws its next 526 line counts (`noteIoB` marks it changed ahead); engine A draws every scanline.

Design:
- F1 Draw version: `Gpu2D::drawVersion` counts the scanlines drawn into the framebuffer (incremented in `drawScanline` after the 12b
  skip and in `drawGbaScanline`).
- F2 Key: the push records per half `(drawVersion << 2) | (engine + 1)` of the engine it copies, or 3 for a half filled because the
  LCDs are off; the GBA push leaves 0 (unknown). Two frames whose half has the same non-zero key hold the same pixels there: no
  scanline of that engine was drawn in between (F1), so its framebuffer is unchanged.
- F3 Fetch: a half whose key is non-zero and equals the key of the previous raw frame kept for that half is skipped without reading
  it; otherwise the halves are compared word by word (four words per step, stopping at the first difference) instead of `memcmp`; an
  equal half takes the new key. The previous raw frame, its validity and keys are members of `Gpu` (a new core starts without one).
- F4 Buffers: `getFrameNative` returns a 256 x 384 buffer of the NDS push (`Buffers::full`) to a pool of at most four (under the
  queue mutex) and deletes others (the GBA push's buffer is 256 x 160); the NDS push takes one from it. Every word of a pushed
  buffer is written (two engine copies or the zero fill). (Since the GBA addendum below, a GBA frame is expanded into a full
  buffer first, so every fetched buffer is full size.)

Verification:
- X1 PC (noods-bench option `NATIVE=1`: frames through `getFrameNative` with `changed`, the 3DS frontend's call): traces of 12o equal to
  d60b8f2 for `tools/fetchtests` with the engine B skip on and off, objtests, skiptests, spectests, SM64DS and NSMB from boot, the
  SM64DS gameplay state and the B2 scene (600 frames); the twelve plain traces of 12m's X1 (`getFrame`) unchanged.
- `tools/fetchtests` (new): engine A changes only on its last tile row (lines 184..191) and only on its first one in two phases,
  `POWCNT1` display swap toggled every six frames while engine B is static, the LCDs off for ten frames after the swap state settled,
  engine B's palette changed every eight frames, and the LCDs switched off and on in the H-blank of line 191 (after the last
  scanline, before the V-blank push: engine B is marked changed by the write but draws no line before the push).
- X2 Mutations (fetchtests through getFrameNative, skip on), each must change the trace: V no increment in `drawScanline`; H the halves
  keyed with the other engine's version; P no zero fill for LCDs off (a recycled buffer keeps an old frame); C1 the compare stops at
  line 144; C2 the compare starts at line 48; L LCDs-off halves keyed like lit ones (needs the line-191 switch: a `POWCNT1` write in
  V-blank makes engine B draw before the next push, so its key changes anyway).
  Equivalent: the key update after an equal compare (it only saves a later compare). Not mutation-tested:
  the GBA rules (key 0 never skipped, the increment in `drawGbaScanline`): no GBA ROM is traced (the GBA addendum below tests the GBA fetch, not these rules); the key update together with the
  copy (it matters only for LCDs off, then a top screen changing every frame, then LCDs off again, which fetchtests does not do); the
  engine-id bits of the key (they matter only for a swap written in the H-blank of line 191 of the first frame engine B is skipped);
  the `fetchValid` reset for calls without `changed` (the bench always passes it). Accepted output change: the first fetch of a
  second `Core` in one process now reports both halves changed (the draw counters restart with the core); the pixels are the same.
- X3 Console: traces of d60b8f2 and 12o equal line by line (screens and CPU state) for the SM64DS gameplay and transition states,
  objtests and fetchtests (`jit=0`); speed with profiling off, two rounds.

Status of 12o (2026-12-06, revision 2): implemented as designed (`gpu_2d.h`, `gpu_2d.cpp`, `gpu.h`, `gpu.cpp`, `tools/fetchtests`).
X1: the nine `NATIVE=1` traces and the twelve plain traces equal to d60b8f2 (fetchtests: 54 distinct top and 18 bottom screens, engine
B skipped on 102210 of 115200 lines). X2: V 324, H 204, L 4, P 50, C1 105, C2 99 of 600 frames changed. X3: 0 differing lines
(SM64DS gameplay 348, transition 319, objtests 426, fetchtests 600 lines); SM64DS gameplay (the gameplay state of 2026-12-06: the
transition state run past the door into the castle, saved at frame 400) 18.30 / 18.25 -> 18.87 / 18.91 loops/s, transition
16.52 / 16.41 -> 17.01 / 16.98 loops/s (profiling off).

12o addendum, GBA frames (2026-12-06): the GBA push queues 256 x 160 RGB5 words, but `getFrameNative` read and converted 256 x 384
RGB6 words from it (a heap over-read since before 12o; the 3DS frontend reaches it with `renderer3D=1` and a GBA ROM, and the PC
bench crashed on the first frame). Now a GBA frame is first built into a full-size pool buffer the way `getFrame` builds it without
cropping (the picture centred in the current VRAM border on the displayed screen, the other screen black, `gbaBlock` toggled), as
RGB6 words with key 0, so the rest of the fetch is unchanged. Test ROM `tools/gbatests` (mode 3, a moving bar, three 33-frame static
stretches in 300 frames, a drawing pass taking two frames; it sets BG2PA/PD itself because NooDS's direct GBA boot leaves them 0).
Checks: GBA mode (bench `GBA=1 GBAVRAM=1`: VRAM A and B, the border blocks, preloaded with two different non-zero patterns, since
nothing writes them in GBA mode), every frame's RGB screens through `getFrame` and `getFrameNative` equal (300 of 300 frames, 207
distinct; before the fix the native run crashed within the first frames, depending on the heap layout), no AddressSanitizer error (120 frames); the twelve plain traces
equal to d60b8f2 and the `NATIVE=1` fetchtests and objtests traces equal to 70a2bdc. Mutations (in `getFrameNative` only), frames
differing of 300: G1 red channel `(c << 1)` -> `(c << 0)` 300; G2 picture index `x - 8` -> `x` 299; G3 picture rows `y < 176` ->
`y < 175` 300; G4 no GBA branch: the native run crashes (exit 139) after 5 frames; G5 no `gbaBlock` toggle 150; G6 border index
`y * 256 + x` -> `y * 256 + x + 1` 300; G7 border block always 0 150; G8 no other-screen clear 300 (the comparison runs with `MALLOC_PERTURB_=165`: a new buffer is
uninitialised, and glibc otherwise hands back zero pages for this size; on the 3DS heap the clear matters in every GBA run). Not
tested: the displayed half when `POWCNT1` bit 15 is set (direct GBA boot leaves it 0, so the picture is always on the second half;
a forced offset would go unseen); the line is the same as in `getFrame`.

## 12p. Speed: geometry engine polygon clipping (2026-12-07, design revision 2)

Facts (console, SM64DS gameplay state, 261d57e, a scratch build timing each GX command with the timer-pair cost of 85 ticks
subtracted): per frame 6012 commands take 4.45 ms and 9043 GXFIFO writes 1.8 ms. Vertices (VTX_*) are about 1950 at 1.6 us each,
and the polygon set-up (`addPolygon`) takes about 2.5 ms of this (976 calls timed: triangles and triangle strips only). By clip
category per frame (all 1014 polygons of `addPolygon`): 164 polygons inside
(0.04 ms, the existing all-inside path), 408 with every vertex outside one plane (0.8 ms, 1.95 us each: all six Sutherland-Hodgman
passes with their 64-bit-division intersections, ending empty), 32 partly clipped (0.38 ms), 410 culled. The vertex matrix product
is 0.46 ms, the viewport divisions at BEGIN_VTXS 0.45 ms. `addPolygon` also zero-fills a local `Vertex clipped[10]` per polygon
(`Vertex` has member initialisers). `clipPolygon` is also used by BOX_TEST (size only).

- G1 Early empty result (`clipPolygon`, after the all-inside test): if every coordinate of every vertex is within +-(2^30 - 1) and
  for one plane every vertex has value + w <= -6 (value: x, -x, y, -y, z or -z), the result is size 0, clip false, without the
  passes. Proof: before that plane's pass at most five passes run. Each output vertex of a pass is an input vertex or an
  intersection of an inside vertex (d1 >= 0) and an outside one (d2 < 0); its exact coordinates are the convex combination with
  weights d2 / (d2 - d1) and -d1 / (d2 - d1), so value + w of the plane is at most the larger of the two endpoints'; truncation
  toward zero moves each of value and w by less than 1, so value + w rises by less than 2, i.e. by at most 1 (integers). After at
  most five passes every vertex has value + w <= -1 < 0 for the plane, its pass outputs nothing, and the later passes keep 0. The
  bound keeps value + w below 2^31 in the passes' 32-bit sums, the negations within range, and the intersection products (|d| < 2^31,
  |coordinate| < 2^30) within 64 bits; truncated combinations stay between their endpoints, so the bound holds for every pass. For
  size 0 the callers do not use clip or the output vertices (`addPolygon` discards, BOX_TEST tests the size).
- G2 `addPolygon`'s clipped vertices are a member array `clipOut[10]` (written before read; the geometry engine runs on the
  emulation thread only), so no per-polygon zero fill.
- G3 Array bound (`clipPolygonSlow`, the old passes): a non-convex quad (four vertices not in one plane) can make a pass output more
  than 10 vertices; the old code then wrote past `clipped[10]` / `vertices[10]` (a stack overflow, found by tools/cliptest under
  AddressSanitizer). Before a write that would exceed 10 the result becomes size 0, clip false. Behaviour changes only where the old
  code wrote past its arrays. For a BOX_TEST face (planar, convex) G3 can fire only through rounding pathologies; the face then
  counts as not visible, where the old undefined behaviour in practice reported it visible.

Verification:
- X1 PC: the twelve standard traces equal to d60b8f2 (SM64DS, NSMB and B2 states, gx3dtests, jittests, objtests, skiptests,
  spectests and the others). Host test `tools/cliptest` (built against the core sources like the PC bench, with AddressSanitizer):
  2^24 random triangles and quads with one chosen plane whose value + w is -12 .. +2 (a quarter -40 .. +2) for every vertex; w
  signed including 0 (mixed signs within a polygon, vertices behind the camera), large (2^1 .. 2^30) or small (|.| <= 8); the
  first review's seed polygon (1,0,0,0) (0,0,0,-1) (2,0,0,1) on plane -x, where a margin of 1 is wrong; boundary values
  +-(2^30 - 2), +-(2^30 - 1), +-2^30, INT32_MIN and INT32_MAX on random components (beyond 32 bits wrapped). Checks: (1) an early
  empty result implies an empty result of the full passes; (2) otherwise the same size and clip flag and, with the flag, the same
  vertices; (3) the full passes equal the original passes with 64-entry arrays when no pass holds more than 10 vertices, and give
  the empty polygon when one does; (4) `Gpu3D::clipEarly` (the count of early results; a static counter, one increment on the
  emulation thread) changes exactly when a test-side predicate of G1's condition holds. Result: 0 wrong of 16777216 (13003559 in
  G1's range; 3500328 early results; 6609 with a pass above 10 vertices; built with `-fwrapv`, so out-of-range inputs wrap
  alike in both copies). Polygons in range that are not empty after the full passes
  although every vertex has value + w <= -m on the chosen plane: 1178849 for m = 1, none for m = 2 .. 6; the margin of 6 is from
  the proof.
- X2 Mutations (tools/cliptest, 2^22 polygons, AddressSanitizer, without `-fwrapv`; wrong results by check): C1 margin -6 -> 0: 2071978 (check 1
  332158, check 4 1739820); C2 no coordinate range check: 408363 (check 1 61926); C4 plane coordinate `i < 2` -> `i < 3`: 116242
  (check 4 only: fewer early results, the output stays right); C5 bound 10 -> 11 and C6 no bound: AddressSanitizer aborts on the
  write past the arrays; C7 margin -6 -> -1: 1750466 (check 1 293806); C8 range `lim = 1 << 30`: 57412 (check 1 1070).
  Equivalent: C3 the plane sign swapped (the six planes are the same set in another order).
- X3 Console: traces of 261d57e and 12p equal line by line for the SM64DS gameplay and transition states, objtests and gx3dtests
  (`jit=0`); speed with profiling off, two rounds (figures in the status below).

Status of 12p (2026-12-07, revision 2): implemented as designed (`gpu_3d.cpp`, `gpu_3d.h`, `tools/cliptest`). X1 and X2 as above.
X3: 0 differing lines (SM64DS gameplay 352, transition 330, objtests 432, gx3dtests 461 lines); SM64DS gameplay 18.71 / 18.66 ->
19.29 / 19.29 loops/s, transition 17.08 / 16.74 -> 17.72 / 17.70 loops/s (profiling off). The gain (about 1.7 ms per loop) is more
than the 0.8 ms of the early-empty polygons in the Facts; G2's zero fill (1014 x 280 bytes per frame) and the timed build's own
overhead are not in that figure, and the parts were not measured separately. Margins 2 .. 5 are not told apart from 6 by check 1
(only check 4 pins the constant); the proof gives 6.

## 12q. Speed: DMA of any start mode into the GXFIFO window (2026-12-07, design revision 2)

Facts (console, SM64DS gameplay state, aaefd1a, a scratch build timing each DMA transfer by kind with one timer pair per transfer):
per loop the ARM9 DMA into the I/O region moves 7804.5 words in 76.5 transfers and takes 4.69 ms (0.60 us per word, about 480
ARM11 cycles at 804 MHz); no transfer runs in GXFIFO start mode (7). The transition state's gameplay seconds show 6508 words, 3.88 ms. PC
bench (same state, every DMA into the I/O region logged for 120 frames): all are ARM9 channel 3, start mode 0 (immediate), 32-bit,
destination 0x4000400 fixed, source incrementing, 25 .. 118 words. `Dma::transfer` calls `Gpu3D::writeGxFifo` directly only in
GXFIFO start mode (13aecc5), so every SM64DS display-list word takes the generic path: `Memory::write` (write map miss, the JIT
protection check), `writeFallback`, `ioWrite9` (`noteIoB` with `skipStatic2D`, the byte loop over the register switch) and then
`writeGxFifo(0xFFFFFFFF, value)`.

- Q1 `Dma::transfer`, whole-word branch: the direct call is taken for an ARM9 DMA (outside GBA mode) of every start mode whose
  destination word lies in 0x4000400 .. 0x400043F, not only start mode 7. Equivalence, for such a word at address a with value v:
  `Memory::write<uint32_t>(0, a, v, false)` finds no write pointer (`updateMap9` maps no I/O page, read and write stay null), so
  `jitWriteHit` returns false (null read pointer) and `writeFallback` aligns a and calls `ioWrite9<uint32_t>`; `noteIoB` acts only
  on 0x4001000 .. 0x400107F, 0x4000240 .. 0x4000249 and 0x4000304 .. 0x4000305; the loop's first and only step matches one of the
  sixteen `DEF_IO32` entries 0x4000400 .. 0x400043C (all `writeGxFifo`) with base 0 and size 4, i.e. `writeGxFifo(0xFFFFFFFF, v)`, the
  call Q1 makes. The start mode does not enter the write path; its other effects (the 112-word limit and rescheduling of mode 7,
  repeat, the end interrupt) are unchanged. ARM7 DMA (0x4000400 is SOUND0CNT there), GBA mode and half-word transfers keep the
  generic path.

Verification:
- X1 PC: the twelve standard traces equal to aaefd1a. New test ROM `tools/dmagxtests` (immediate-start DMA, channel 3): T1 one
  triangle per frame through a fixed destination 0x4000400 (x and colour change per frame), T2 four words with an incrementing
  destination from 0x4000438 (a packed COLOR and its parameter inside the window, then MTX_MODE and MTX_PUSH at 0x4000440 and
  0x4000444 outside it); the position stack level read from GXSTAT sets the backdrop colour (level 1 on the PC bench). Its trace
  (600 frames) equal to aaefd1a.
- X2 Mutations (PC bench, traces of dmagxtests and the SM64DS gameplay state against the unmutated 12q, 600 frames each): M1 mask
  0xFFFF in the direct call: 598 and 600 differing lines; M2 window 0x4000400 .. 0x400047F: 600 differing lines in dmagxtests, 0 in
  SM64DS (only T2 crosses the window's end); M3 the direct call also for the ARM7: 0 and 0, not detected (no test DMAs from the ARM7
  into 0x4000400; the ARM7 condition is the one 13aecc5 had). Not observable in dmagxtests: the value of T2's COLOR (T1 sets the
  colour again before any vertex), so T2 detects only a lost or extra word in the window and the window's end. Covered by Q1's
  reasoning only, not by a test: unaligned and decrementing destinations, start modes 1 .. 6, DSi mode, `skipStatic2D` on.
- X3 Console: traces of aaefd1a and 12q equal line by line for the SM64DS gameplay and transition states, objtests, gx3dtests and
  dmagxtests (`jit=0`); speed with profiling off, two rounds.

Status of 12q (2026-12-07, revision 2): implemented as designed (`dma.cpp`, `tools/dmagxtests`). X1 and X2 as above. X3: 0
differing lines (SM64DS gameplay 355, transition 336, objtests 443, gx3dtests 471, dmagxtests 456 lines); SM64DS gameplay 19.28 /
19.32 -> 20.49 / 20.47 loops/s, transition 17.49 / 17.40 -> 18.52 / 18.49 loops/s (profiling off). The gain (about 3.0 ms per
gameplay loop, 2.9 .. 3.1 by round) is most of the 4.69 ms the Facts give for these transfers; the remaining per-word cost (`writeGxFifo`, `addEntry`)
was not measured separately.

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
Section 17 (M3c edge marking), Fable reviews: revision 1 FAIL (7: dropping the edge bit marks texture-hole borders, Q6's expectation, clear
ID 0 hides the clear fill / border / strip, no perspective scene, E0's stencil op unspecified, missing deviations (wireframe, DE8, depth-equal
depth), section 12's VRAM-target finding), revision 2 FAIL (3: the code changed during the review, the T13 rule could not fail, no status),
revision 3 PASS (non-blocking notes applied afterwards: no pass without owner batches, `edgeInit` cleanup, text; T11-T14 re-run unchanged).
Section 12b (engine B skip, unchanged screens), Fable reviews: revision 1 FAIL (5: V-blank register changes carry window flags and the
OBJ window bit into the next frame, state load stamped ordinary, WINxH same-value byte writes undo a swap, frameskip, tests lacking these
cases), revision 2 FAIL (3: stale figures in 12b, two comments), revision 3 PASS.
Section 12c (speculative 3D submission, design), Fable reviews: revision 1 FAIL (6: commands after SWAP_BUFFERS in the same batch,
frameskip, backend interface, statistics and dumps, costs and back-off, verification), revision 2 FAIL (5: statistics reset between
speculation and validation, texture cache and queue drain, console cancel path and slot invariant, packed-command test, dump rules),
revision 3 FAIL (2: unreachable mutations for (a)/(d), slot invariant with consecutive 3D frames), revision 4 (no verdict: usage limit),
revision 4 FAIL (2: `resShift` on commit, register tables by value), revision 5 FAIL (2: state load hook, back-off against the expected
counters), revision 6 PASS (notes for the implementation: HIRESAT with a frame number, `usesBackend()` in P0, cancel on Core
destruction and GBA mode, one run with the back-off active).
Section 12c implementation, Fable reviews: revision 1 FAIL (1: the frontend drew the last id3D again in a loop without a fetched frame,
whose slot can hold the speculative image), revision 2 PASS.
Section 12d (speculation for late SWAP_BUFFERS), Fable reviews: design revision 1 FAIL (1: the deferred test cases ran in frames without
a swap at 192, so nothing was pending and the mutations could not fail), revision 2 PASS; implementation revision 1 PASS (notes applied:
spectests comments, status figures, the threaded-2D attribution checked by the single-threaded CRC).
Section 12e (ROM read cache), Fable reviews: design revision 1 FAIL (5: cache scope, the cacheable rule and short reads, tests for
eviction and boundaries, defensive clears, the console switch), revision 2 FAIL (5: partly read chunks, the R2 list, R1 pass rule,
whole-ROM loads), revision 3 FAIL (2: which R2 windows kill two mutations), revision 4 PASS; implementation revision 1 FAIL (2: a stale
B2 sentence in 12c, the stream position after a failed fseek), revision 2 PASS (note applied: a chunk read whose fseek fails returns 0).
Section 12f (ROM read-ahead), Fable reviews: design revision 1 FAIL (5: descriptor-opened ROMs, request fields and trimRom, lifecycle test,
deterministic self-test, console criteria), revision 2 PASS; implemented and verified, not adopted (no measurable gain).
Section 12g (VRAM map updates by period), Fable reviews: design revision 1 FAIL (5: mutations that could not fail, the ITCM test ROM, the
direct TCM call, the JIT claim), revision 2 FAIL (3: DTCM extent, engine B OBJ mutation, ITCM facts), revision 3 FAIL (1: the 32-bit
selection mutation needed the selected-pages rule), revision 4 PASS; implementation revision 1 FAIL (1: the self-test stopped bank E at
MST 3), revision 2 PASS.
Section 12h (flat register file), Fable reviews: design revision 1 FAIL (5: sync placement in the writeback `^` forms, the HALTCNT path,
a bank test ROM, cross-build states, console JIT traces), revision 2 FAIL (5: six `^` functions never run by banktests, 16-word scratch
dump, Rn and r2-r6 lost before the dump, `init`/`directBoot` contradiction, `strdPt`/`strdPr`), revision 3 FAIL (2: the `stmdbU` form
could not show a missing sync), revision 4 FAIL (1: a false reason for the LDM `db` form), revision 5 PASS; implementation revision 1
PASS.
Section 12i (function-pointer dispatch), Fable reviews: design revision 1 FAIL (4: 32-bit Windows thiscall, the zero-adjustment premise,
the clang run count, the jittest mutations), revision 2 FAIL (2: the abort message disabled by `LOG_LEVEL`, a check mutation that
stopped at the first entry), revision 3 PASS; implementation revision 1 PASS.
Section 12j (run loop), Fable reviews: design revision 1 FAIL (3: the check did not see a cache that was too low, four of six erase
refreshes untested, the readers incomplete; revision 2 sets the cache before each inner loop instead), revision 2 PASS;
implementation revision 1 PASS.
Section 12m (2D fast paths), Fable reviews of design and implementation together: revision 1 FAIL (5: the sets built from the live
OAM instead of the copy, sprites only in OAM word 0, the mosaic widening not pinned, no OBJ window, untested shape heights), revision 2
FAIL (3: a stale phase count, the order between words, `objValid`), revision 3 FAIL (3: six heights-table entries, the O1 text on
`objValid`, the revision number), revision 4 FAIL (2: the phase count text, the wrap threshold from above), revision 5 FAIL (3: the
wrap threshold from below, O3's alpha test from 31 to 62, the entry list), revision 6 FAIL (2: O3's mask bits 20-22, plain rotscale),
revision 7 PASS (note applied: the bit-18 reason).
Section 12o (frame fetch), Fable reviews of design and implementation together: revision 1 FAIL (2: the 256 x 160 GBA buffer
recycled into the pool, a heap overflow; L wrongly called equivalent, a POWCNT1 write in line 191's H-blank needs the key-3 rule),
revision 2 PASS (notes applied: the untested conditions listed, the 526 line counts, the second-core output change, the units).
12o addendum (GBA frames), Fable reviews: revision 1 FAIL (2: the border reason false, the VRAM blocks are all zero in the bench;
the mutations not named and partly inconsistent: the script also mutated `getFrame`, the reference), revision 2 PASS (notes applied:
G8 detected with `MALLOC_PERTURB_`, the crash timing, the untested swap half, stale wording in F4, X2 and `gpu.h`).
Section 12p (geometry clipping), Fable reviews of design and implementation together: revision 1 FAIL (6, all in the test and
the doc: w never <= 0 in the generator, so a margin of 1 passed; margin and range mutations caught only by the copied predicate; the
range boundary untested; two figures and a polygon count wrong), revision 2 PASS (notes applied: `%lld`, `-fwrapv`, the speed
figure and the margins 2 .. 5).
Section 12q (DMA into the GXFIFO window), Fable reviews of design and implementation together: revision 1 FAIL (1: the cycle
figure used 268 MHz instead of the console's 804 MHz), revision 2 PASS (notes applied: the gain per round; the transition figures
are session-noisy and not quoted as a gain).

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
  game scenes with shadows: the SM64DS fog state of section 16 V2b (2026-12-08) has 50 shadow polygons; its single 3D frame passes 9.3
  (coverage mismatch 0, colour difference above 4 2.1-2.2 %), deviations D1 0 D2 3 D3 0 D5 0 D6 0.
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
- V2: T1-T7 unchanged (0 differing pixels); the SM64DS and Pokemon B2 states unchanged.
- V2b (2026-12-08, console, `3ds-port` 2c958a9): SM64DS EUR state saved by the owner, DISP3DCNT 0x0699 (fog on, shift 6), 685 polygons, 668
  of them with the fog bit. The game draws one 3D frame after the state load and no further one (the same in the software renderer), so
  the comparison is that first frame (`dump3d=1`). 9.3 against the software renderer: coverage mismatch 0, colour difference above 4
  2.1-2.2 % per sample class (pass). Counters: DF1 1 (alpha not fogged), DF2 max 3/128, DF3-DF7 0. Fog pass off (`p3ddebug=16384`):
  5.2-5.5 %. Fog alone: of the 11.1 % of the samples that fog changes in the reference, those whose unfogged colours agree (reference
  and console both with fog off, 14182 samples) differ by at most 2 per channel after fogging (0 above 4; DF2 bound 2.5); the rest
  differ already without fog (edges and textures, 2.4 % of the samples with fog off).
- V2b, second state (2026-12-08, moving scene in front of the Chain Chomp, same fog setup): 902 polygons, 887 with the fog bit, 246 shadow
  polygons; 3D frames 10 and 20. Coverage mismatch 0; colour difference above 4 7.6-7.9 % with fog, 21.7-22.4 % with the fog pass off,
  and 8.5-8.6 % when the reference and the console both run without fog. So the frame is above the 5 % of 9.3, but not because of fog:
  fog alone (the samples whose unfogged colours agree, 119393 of the 81.5 % that fog changes) differs by at most 3 per channel, 0 above 4.
  The non-fog differences: a third in one area in the lower-left corner (2310 samples), textured polygons very close to the camera
  (w 13296 to 107000 across one polygon), where the console's texels are offset (the error drops with a reference shifted by about
  (-2, +3) samples) - texture-coordinate interpolation on steep perspective, open (section 12); the rest small areas along edges (65 % of
  them match a neighbouring reference sample). Counters per second: DF1 and DF5 2-4 (each fog frame), DF2 max 3/128; shadow deviations D2
  10-20, others 0.
- V3: 16.8 frames per second in the SM64DS state check. Second V2b state, two runs each: 11.39 frames per second with the post-pass, 11.78
  without (`p3ddebug=16384`), a 3.3 % cost.

## 17. M3c addendum C: edge marking (2026-12-01, revision 3; EE revision 4 of 2026-12-09 below)
Reference semantics (the software renderer, `finishScanline` edge block, the attribute writes in `drawPolygon`, the clear in `drawScanline1`):
- R1 With DISP3DCNT bit 5, after all polygons, each pixel p whose attribute edge bit (bit 14) is set takes the edge colour
  `edgeColor[id(p) >> 3]` (RGB5, alpha 31; attribute edge alpha 0x20) if at least one of its four neighbours q has `id(q) != id(p)` and
  `depth(p) < depth(q)` (strict). Neighbours outside the 512 x 384 image count as the clear plane (clear polygon ID, clear depth). `id` is
  the opaque polygon ID (attribute bits 0-5), `depth` the final stored depth of the front layer. All comparisons are per high-resolution
  pixel (the reference dumps use `resShift` 1).
- R2 `id`: the clear plane's is the clear polygon ID (CLEAR_COLOR bits 24-29); an opaque pixel write (final alpha 63) sets the polygon's
  ID; a translucent write keeps it. Edge bit: 0 for the clear plane; an opaque write sets it iff the pixel lies in the polygon's left or
  right edge span (`x <= x2 || x >= x3`) or on its top or bottom line, whatever the texel (alpha-0 texels are not written at all, so a
  pixel beside a texture hole is not on an edge); a translucent write keeps it. Wireframe polygons (alpha 0) write only their edge spans,
  as opaque pixels with ID and edge bit. Depth as in section 16 R3 (translucent polygons change it only with `transNewDepth`; opaque
  pixels always; a depth-equal polygon stores its own depth where it passes within its margin).
- R3 The edge colour replaces the pixel (also a translucent result drawn over it). Fog (section 16) runs after it and fogs the edge colour by
  the pixel's own fog bit and depth; anti-aliasing (bit 4) then blends a marked pixel half with the back layer
  (modelled approximately since 17.2).
- R4 (coverage, not edge marking) With bit 4 or 5 set NooDS does not apply its `hideLeft` / `hideRight` bounds, so a sloped silhouette
  gains the hidden edge span (one high-resolution pixel for Y-major edges, the whole span in x for X-major ones). The backend's coverage is
  unchanged (DE8).

Reformulation. p is marked iff `E(p)` and some neighbour q = p + d has `id(q) != id(p)` and `D(q) > D(p)`.
- `E(p)` is approximated per polygon ID: p is on an edge if at least one neighbour is not covered by the geometry (no texture, no alpha test)
  of an owner batch (below) with p's ID. A neighbour in a texture hole of p's own polygon is covered, so hole borders are not marked (as in
  NooDS); a neighbour outside all owner geometry with p's ID is not. The differences (DE5): "the mesh" is all owner geometry with that ID,
  also separate objects; internal polygon edges inside it count as interior (NooDS: edge), which matters only where such a pixel has a
  different-ID, deeper neighbour inside that geometry (a texture hole, or a translucent texel of a deferred alpha-63 polygon, along an
  internal edge; or a neighbour whose same-ID geometry lies behind a nearer different-ID surface that is still deeper than p).
- `D(q) > D(p)`: in the backend's buffer (LESS/LEQUAL tests that write) the stored depth at q is the minimum over the depth-writing fragments
  that reached q and the clear depth. So it holds iff no depth-writing fragment at q and not the clear plane has a depth `<= D(p)`. The
  backend re-draws every depth-writing batch translated by -d (q's fragments land on p) with depth LEQUAL against the stored depth, plus the
  clear plane; any pass rules d out for p. Whole-pixel translation keeps each fragment's coverage, interpolated depth and texture
  coordinates (so also the alpha-test discards). NooDS's depth-equal polygons store their own depth within the margin instead (DE11).
- `id(q)`: needs q's owner, which the depth buffer does not give at p. The backend renders an ID image T2 (a second colour buffer that shares
  the main depth/stencil buffer) and samples it as a texture at p and at p + d.
- Clear-plane pixels are never marked in NooDS (edge bit 0). In the backend no draw is needed for them: a clear-plane pixel has the clear ID in
  T2, as its clear neighbours and the out-of-image border, and every polygon neighbour q kills it in E1c (q's fragments are not deeper than
  the clear depth). A polygon pixel next to the clear plane is marked unless it is stored at exactly the clear depth (DE7).

Design: only frames with bit 5 (`edgePass`) and at least one owner batch (without one T2 is all clear ID and nothing can be marked); other
frames are drawn and batched exactly as before. In edge frames the opaque batches are split
by polygon ID (as in shadow frames) and the deferred batches by alpha 63 (`opq`, as in fog frames). Owner batches: kind 0 opaque batches and
kind 0 deferred batches with polygon alpha 63 (their full-alpha texels are opaque writes).
- Resources: T2, a 512 x 512 RGBA8 texture in VRAM (1 MB, allocated at the first edge frame; if that fails the frame has no edge marking,
  counted DE9); its first 512 x 384 pixels are the colour buffer of a frame buffer T2fb = the main frame buffer with T2 as colour buffer (the
  shared 8 x 8 tile layout section 7's TextureCopy relies on; row 0 at t = 1). ID encoding: R = G = B = 4 * id (A: the fragment's alpha,
  unused); the clear ID alike. A second shader program instance of `display3d.v.pica` (quad with two texture coordinates, positions in the main
  geometry's clip space through the same clip-fix matrix as its `projection` uniform; the uniform occupies the same registers as the main
  program's, so both are rewritten before use).
- Section 12's console GPU hangs ("one ordinary render target instead of two texture targets") were traced to command lists reaching the GPU
  unflushed before a transfer, not to texture targets; the T2fb switch happens inside one command list, where citro3d writes
  GPUREG_FRAMEBUFFER_FLUSH before binding the other frame buffer (`C3Di_UpdateContext`). The T11-T14 console runs (status below) ran without a
  hang; DE9 remains the fallback.
- citro3d uploads a combiner stage only when `C3D_GetTexEnv` was called for it after the last draw; every change of a stage goes through a
  fresh `C3D_GetTexEnv` (a kept pointer changes the struct but not the GPU; the first console run of E0 wrote ID 0 everywhere that way).
- Stencil during the pass (free after the main passes): bits 0-5 the owner's ID (bits 3-5 = the edge colour group), bit 6 scratch, bit 7 the
  edge flag E; in E1 bits 0-2 and 6 are reused: bit 0 the mark M, bits 6, 1, 2 the kill bits K of the first three directions, bit 6 again
  for the fourth. All stencil-only draws write neither colour nor depth (colour write mask 0; writing the colour back unchanged through the
  blend measured the same speed on T11, the PICA's cost here is the pass count, not the colour traffic).
- E0 (drawing on T2fb). A full-screen rectangle with the constant colour 4 * clear ID, depth ALWAYS without depth write, blend replace,
  stencil ALWAYS REPLACE 0 under 0xFF (reset). Then the owner batches in list order, each with its texture and depth mode, depth EQUAL
  without depth write, alpha test GREATER 0 (opaque batches) or GEQUAL 0xF8 (deferred alpha-63 batches: only full-alpha texels; A5I3 alpha
  30 is 0xF7); a combiner stage after the batch's own ones replaces RGB by the constant 4 * id and passes alpha; blend replace; stencil test
  ALWAYS with reference `id`, write mask 0x3F, ops KEEP / KEEP / REPLACE (written on depth pass only). The last owner matching the stored
  depth wins (a depth-equal decal over its wall, as in NooDS).
- EE (main target), per direction d: a rectangle clears bit 6 (stencil ALWAYS, REPLACE 0 under write mask 0x40); every owner batch, translated
  by -d (E1c), untextured, no alpha test, depth ALWAYS without write, stencil EQUAL `0x40 | id` under input mask 0x3F, REPLACE
  under write mask 0x40 (bit 6: the neighbour is covered by same-ID geometry); a rectangle with stencil EQUAL 0x80 under input mask 0x40,
  REPLACE under write mask 0x80 (E where bit 6 is clear). Then a rectangle clears bits 0-2 and 6 (write mask 0x47); bits 3-5 and E stay.
- E1 per direction d in (-1, 0), (1, 0), (0, -1), (0, 1), with kill bit K = 0x40, 0x02, 0x04, 0x40 (bits 1, 2 and 6 are clear after EE;
  before the fourth direction a rectangle clears bit 6 again):
  - c. Every depth-writing batch: kind 0 opaque, kind 0 deferred with `transNewDepth`, kind 2 with alpha 63 or `transNewDepth`; with its
    texture, depth mode (Z or W) and alpha test GREATER 0, the clip-fix matrix multiplied by a translation of -d (one high-resolution pixel:
    x by -2 dx / 512, y by +2 dy / 384, times w, since DS y runs down and clip y up); depth LEQUAL without depth write, stencil ALWAYS with
    reference K, REPLACE under write mask K on pass. Afterwards K(p) = [D(p + d) <= D(p)] (some fragment of q not behind p).
    Precision: the shader computes `x' = x + tx * w` per vertex in float24 (16-bit mantissa): the error is below 2^-16 of |w|, i.e. below
    2^-16 * 256 = 1/256 pixel after the divide, against the rasterizer's sub-pixel steps; 2/384 itself is not exact in float24 (error about
    2^-17 of a row). Coverage can differ from the unshifted geometry only where a pixel centre lies within that error of an edge;
    horizontal edges are 1/16 row away from pixel centres (section 15). T13/T14 measure it with perspective and rotated polygons.
  - d. One quad with the second program: units 0 and 1 both T2 (nearest, clamp to border, border colour = the clear ID), texture coordinate 0
    at p's texel centre ((x + 0.5) / 512, 1 - (y + 0.5) / 512), coordinate 1 at p + d's (+dx / 512, -dy / 512). Combiner: stage 0 RGB =
    SUBTRACT(tex1, tex0), alpha = SUBTRACT(tex0.g, tex1.g), both scale 4; stages 1 and 2 REPLACE(previous) scale 4 (x64: one ID step, 4/255,
    saturates to 1); stage 3 alpha = ADD(previous alpha, previous R), so alpha is 1 iff `id(q) != id(p)`. Alpha test GEQUAL 0x80; stencil
    EQUAL 0x81 under input mask `0x80 | K` (E set, K clear), REPLACE under write mask 0x01 (M = 1); no colour or depth write. For d = (0, 1)
    the quad covers rows 0..382 and a one-row strip covers row 383 with texture coordinate 1 at t > 1 (border: NooDS's out-of-image
    neighbour; texture rows 384..511 are never rendered). The other directions leave [0, 1] at the image border and get the border colour.
- E2 For each edge colour group g of an owner batch (one rectangle under input mask 0x01 if all eight colours are equal): a full-screen rectangle
  with the constant colour `edgeColor[g]` (RGB5 to 8, alpha 255), blend replace, colour and alpha written, depth ALWAYS without write,
  stencil EQUAL `(g << 3) | 1` under input mask 0x39.
- Then the state of the main passes is restored (main program, unshifted clip-fix matrix, attribute and buffer layout, toon table on unit 1,
  combiner stages 2-5 reset), and the fog post-pass follows (it resets the stencil itself, G0), so the edge colour is fogged (R3).
- Frame buffer switches: citro3d flushes the colour/depth cache when the frame buffer changes after draws (`C3Di_UpdateContext`), and binding a
  texture clears the texture cache, so E1d reads the finished T2.

Deviations (counted per frame, log line "pica3d edge per second"):
- DE1 Deferred batches with `transNewDepth` (translucent pixels, or below-full-alpha texels of alpha-63 polygons): where they replaced the
  depth no owner matches it in E0, so T2 keeps the clear ID or an earlier owner's ID (NooDS keeps the opaque ID under the translucent pixel);
  E1c re-draws them without the translucent-ID rule of the main pass. Such a pixel over the clear plane has stencil group 0 and E from ID-0
  geometry, so it can be marked in group 0's colour (when group 0 has an owner batch); NooDS keeps the clear plane's ID and edge bit 0 there.
  Counter: edge frames with such batches. Since 17.3 E1c compares stored depths in these frames (the re-draw part is gone).
- DE2 Anti-aliasing (bit 4) with bit 5: NooDS blends a marked pixel half with the back layer (edge alpha 0x20); the backend writes the plain
  edge colour. Since 17.2 the backend blends with the colour of the neighbour that marked the pixel (DE2 now: that approximation;
  DE2b: frames with the plain colour because B could not be allocated). Counter: edge frames with bit 4.
- DE3 Opaque texels of deferred polygons without `transNewDepth` (as DF5): NooDS stores their depth and ID, the backend neither. Counter:
  edge frames with such batches.
- DE4 Non-mask shadow polygons (mode 3): NooDS sets the ID where one with alpha 63 is drawn; E0 skips them, and E1c re-draws the depth-writing
  ones over their whole area (the main pass draws them only on shadow-bit pixels). Counter: edge frames with kind-2 batches with alpha 63 or
  `transNewDepth`. Since 17.3 E1c compares stored depths in these frames (the whole-area part is gone).
- DE5 (not counted) The per-ID edge flag (above).
- DE6 (not counted) Two owners with exactly the same stored depth at a pixel without depth-equal polygons: NooDS keeps the first (LESS), E0 the last.
- DE7 (not counted) A polygon pixel stored at exactly the clear depth (only depth-equal polygons can be) is marked against clear-plane
  neighbours; NooDS's strict comparison does not mark it. Likewise a screen-parallel owner at exactly the clear depth: it fails LESS in the
  main pass but passes E0's EQUAL, so that clear-plane pixel takes its ID and can be marked. Since 17.3 only in frames with the
  geometry E1c: the screen-space E1c kills such pixels against clear-plane neighbours (17.3).
- DE8 (not counted; measured by T13/T14) R4: NooDS's silhouettes in edge frames include the hidden spans, so its outline can lie one pixel
  further out than the backend's, and where two silhouettes and the clear plane meet a corner pixel can belong to the other polygon (its
  mark then has the other group's colour).
- DE9 No VRAM for T2: no edge marking. Counter: frames.
- DE10 Wireframe polygons (not drawn by the backend, section 8): NooDS draws their edge spans as opaque edge pixels with ID, so outlines on
  and against them are missing. Counter: edge frames with wireframe polygons.
- DE11 Depth-equal polygons store their own depth in NooDS (within the margin), not the minimum. Counter: edge frames with depth-equal batches.

Verification (the gx3dtests cycle grows to 15 scenes; T1-T10 keep their frames):
- V1 T11 (3D frames 661..720, compared at 690 on the full 512 x 384 dump): orthographic, far 2.0, clear ID 0, clear depth 0x7FFF, clear alpha
  31, eight distinct edge colours; screen-axis-aligned quads only (no hidden spans, R4 out of the way):
  Q1 ID 1 in front of the clear plane (outlined, group 0); Q2 ID 9 behind Q1, overlapping it (Q1 marked along the overlap, Q2 not); Q3 two
  adjacent ID-17 quads sharing an edge at one depth (one outline, none on the seam); Q4 ID 0 (= clear ID) in front of Q5 ID 26 (Q4 marked only
  next to Q5, not next to the clear plane); Q6 ID 33 textured with transparent 2 x 2-texel blocks (marked only on its outer border where an
  opaque texel lies there; not around the holes); Q7 ID 41 sloped in depth across x in front of Q8 ID 49 (no marks inside Q7); Q9 ID 57 at the
  top-left corner, partly outside the image (marked along the image border); Q10 ID 2 at the bottom-right corner covering the last row and
  column (marked there, row 383 through the strip); Q11 ID 10 under a translucent ID-60 quad over one of its edges (edge colour, not the
  blend); Q12 a depth-equal ID-18 decal at exactly the wall's depth on an ID-25 wall, reaching the wall's right edge (no marks between them;
  the outline there in the decal's group 2); Q13 ID 57 at the bottom-left corner (marked along the left column and row 383).
  Pass: 9.3 colour difference above 4: 0 samples; coverage mismatch 0.
- V1b T12 (3D frames 721..780, at 750): T11's geometry with fog (section 16 settings of T8), the fog bit on part of the quads, and clear ID 57:
  the edge colour fogged by the pixel's own fog bit and depth; the clear fill and the border colour non-zero: Q9 and Q13 (ID 57) unmarked
  along the image border, Q10 (ID 2) marked there. Pass as V1.
- V1c T13 (3D frames 781..840, at 810): perspective projection (60 degrees, far 100), four quads with IDs 1, 9, 17, 26 rotated about z,
  three of them also tilted about x or y, overlapping; clear ID 5. T14 (3D frames 841..900, at 870): the same with the W-buffer. Pass, per scene: (1) no
  differing sample (coverage or a channel above 4) farther than one sample from a boundary of the reference image; (2) mark sets: every
  reference edge-colour sample has a backend sample of the same colour at most one sample away, and every backend one a reference one;
  unmatched samples (junction corners of DE8) at most 0.5 % of the reference marks; the exact and the shifted-by-one counts are reported
  (DE8). Rule (1) alone cannot fail for outline errors (outlines lie on reference boundaries); rule (2) can: the mutations without E1c and
  without EE must exceed the 0.5 % on T13 and T14.
- Mutation check (debug bits): leaving out E1c (32768), the ID test (65536, mark by depth only), the row-383 strip (131072), the group bits
  (262144, every mark in group 0's colour), the border colour (33554432, 0 instead of the clear ID) or EE (67108864, E everywhere) must each
  make T11 or T12 fail at the corresponding quad; so must two-pixel translations (268435456); E1c and EE must make T13 and T14 fail rule (2).
- V2 T1-T10 unchanged (0 differing pixels); the SM64DS, Pokemon B2 and NSMB states (no bit 5) unchanged.
- V2b A game scene with edge marking: open until a state exists (none of the three games sets bit 5 in the scenes seen so far).
- V3 Speed: SM64DS state check not below 16.4 frames per second (no edge frames); the T11/T12 seconds with the pass on and off (debug 524288)
  reported (the GPU time of the pass: about one millisecond per full-screen draw at 512 x 384).

Status of section 17 (2026-12-01): implemented as designed (`pica3d.cpp`, log line "pica3d edge per second" with DE1-DE4, DE9-DE11).
Console results on the final code (full 512 x 384 dumps against the software renderer):
- V1/V1b: T11 and T12 0 differing samples; marks 3412 (T11) and 1312 (T12), all at the same position and colour. Counters: DE11 in the
  T11/T12 seconds (the Q12 decal), DE1 at the T10/T11 switch (T10's geometry drawn with the outline bit), the others 0.
- V1c: T13 and T14 (W-buffer): 1400 / 1409 differing samples, all within one sample of a reference boundary; reference marks 1380: 691
  exact, 689 one sample away (DE8), 0 unmatched; backend marks: 1 unmatched in each (a junction corner of the ID-9 and ID-17 quads and
  the clear plane that NooDS's hidden span gives to the other quad), 0.07 %.
- Mutation checks (differing samples T11 / T12; unmatched backend marks T13 / T14): no E1c 3866 / 3831, 735 / 735 (53 %); no ID test
  118094 / 118218 (clear-plane pixels marked as well), 150491; no row-383 strip 44 / 30 (rows 383 of Q10 and Q13); one colour 2876 / 2690;
  border colour 0: T11 0 (clear ID 0), T12 1724 (Q9 and Q13 along the border; T13/T14 with clear ID 5 likewise); no EE 735 / 735 (Q6's
  holes), 99 / 97 (7 %); two-pixel translations 12 / 12 on T11/T12 (fail), 6 / 6 on T13/T14 (0.43 %, below the 0.5 % rule: for large
  flat quads a two-pixel neighbour is mostly decided like a one-pixel one). With the pass off (debug 524288) every reference mark is
  unmatched (3412, 1312, 1380, 1380).
- Found on the console during the work: a combiner stage changed through a kept `C3D_TexEnv` pointer is not uploaded (E0 wrote ID 0 into
  T2 everywhere, E2 painted black); every change now goes through `C3D_GetTexEnv`. The fog pass's last stage reset had the same pattern
  (no visible effect; fixed).
- V2: T1-T10 native samples unchanged (0 differing pixels in all eleven); the SM64DS and Pokemon B2 states unchanged (2.7 % and 0.23 /
  0.33 % against the software renderer, as before); the NSMB state has no 3D (screen and CPU traces equal to the PC for 556 frames).
- V3: SM64DS state check 16.5-16.9 frames per second. T11/T12 seconds: GPU wait 28.8 ms per frame with the pass, 4.3 ms without (14.6 and
  25.1 loops per second). About 23 full-screen draws at roughly 1 ms each (E0 1, EE 9, E1 4 quads and 1 rectangle, E2 one per used colour
  group, eight in T11) plus the owner and depth-writer geometry nine times; a first version with 34 full-screen draws needed 37.9 ms.
  Writing no colour in the stencil-only draws measured the same as writing it back through the blend. Not yet done: restricting the
  full-screen draws to the 3D bounding box, and E2 through the owner geometry instead of one rectangle per group.
- Not measured: the GEQUAL 0xF8 owner path (an alpha-63 polygon with a translucent-format texture; no test scene has one).
- After the PASS of revision 3 (non-blocking notes): no pass in edge frames without owner batches, T2 freed when `edgeInit` fails later,
  the text notes above; T11-T14 re-run on that code (see the review log).
- V2b (a game scene with edge marking) is open.

### 17.1 Revision 4 (2026-12-09): EE with the ID test in the combiner

EE cost 9 full-screen rectangles (two per direction plus the clear) and the stencil held the owner's ID. Revision 4 moves EE's ID test
into the combiner, as E1d's, which frees stencil bits for one "uncovered" bit per direction. It replaces the E0 stencil and EE bullets
above; E1, E2 and the deviations stay, except as noted.
- Stencil: bits 3-5 the owner's edge colour group, bit 7 E; in EE bits 0, 1, 2, 6 the per-direction bits U_d (0x01, 0x02, 0x04, 0x40,
  "neighbour d not covered by same-ID owner geometry"); E1 as before (bit 0 M, bits 6, 1, 2, 6 the kill bits; clear when E1 starts).
- E0: the rectangle resets the stencil to 0 (all U_d clear, group 0, E clear). The owner batches write `0x47 | (id & 0x38)` under write
  mask 0x7F on depth pass (U_d set, the group); T2 as before. A pixel no owner writes keeps all U_d clear and so never gets E: the clear
  plane (NooDS: edge bit 0, so never marked; the backend's E1c killed those pixels anyway, see above), DE1 pixels (below) and
  DE4's depth-writing shadow pixels whose depth no owner matches (likewise never marked now).
- EE, per direction d: the owner batches translated by -d through a third program, `pica3dee.v.pica` (outpos as the main program with the
  translated clip-fix matrix; texture coordinate 0 = (0.5 x' + 0.5 w, 0.375 y' + 0.625 w) with texcoord0w = w, where (x', y') is the
  translated clip position: T2 at the fragment's own pixel, s = (x'/w + 1) / 2, t = 0.625 + 0.375 y'/w); unit 0 is a copy of T2's
  texture with mode `GPU_TEX_PROJECTION` (projection mode works on unit 0 only). Combiner as E1d with TEXTURE0 against the constant
  4 * id of the batch (alpha 0 iff equal), alpha test LESS 0x80 (pass iff the IDs are equal), depth ALWAYS without write, stencil
  ALWAYS, REPLACE 0 under write mask U_d. So U_d(p) is cleared iff the translated geometry of an owner whose ID equals T2(p) covers p.
  Then one rectangle: stencil EQUAL 0x80 under input mask 0x47, write mask 0xC7, ops fail REPLACE / depth-fail KEEP / pass ZERO: E set
  and U cleared where some U_d is set, E and U cleared elsewhere; the group bits stay.
- Equivalence with revision 3 at owner-written pixels: revision 3 tested the batch ID against the stencil ID, which E0 wrote at the same
  pixels and with the same last-owner-wins rule as T2. The texture coordinate is computed per vertex from the same translated position
  as outpos; the T11-T14 dumps are identical byte for byte (below), so its interpolation error stays below half a texel there.
- DE1 changes: revision 3 reset the stencil ID to 0 where no owner wrote, so a transNewDepth pixel took E from ID-0 geometry (marked
  in group 0's colour over the clear plane; and over ID-0 geometry, E clear by coincidence). The first revision 4 build (U set
  everywhere in E0) tested such pixels against T2's clear ID instead: under Solatorobo v1's translucent depth-writing band (ID 62,
  alpha 61, in front of ID-0 geometry) every pixel got E, and the band's top row (T2 clear ID next to ID 0, nearer) was marked across the
  screen (510 samples, row 294); NooDS keeps the opaque ID and its edge bit there and marks nothing. With E only at owner-written pixels
  DE1 pixels are never marked; NooDS marks them only where the opaque pixel under the translucent one is itself on an edge (missed now).
- Debug 67108864 (no EE) now sets E at every owner-written pixel (no longer everywhere). The mutation bullet of revision 3 above ("no EE") reads
  accordingly; its figures are unchanged (below).
- Cost: EE draws 1 full-screen rectangle instead of 9, plus the owner geometry four times as before; E0 unchanged.

Status of revision 4 (2026-12-09): implemented as designed (`pica3d.cpp`, `shaders/pica3dee.v.pica`). Console results, against the
revision 3 build (3ds-port c81dc86, same PGO profile):
- T11-T14 full dumps identical byte for byte (so the marks as recorded above: 3412 / 1312 exact, T13/T14 1 unmatched each); T1-T10 dumps
  identical in all eleven frames.
- Mutation no EE (debug 67108864): T11 / T12 735 / 735 differing samples, T13 / T14 99 / 97 unmatched backend marks (as revision 3).
- Game states (full dumps, frames 10 and 20): DQ9 v0-v3, v5 identical. Solatorobo v1-v4 differ only where revision 3 drew group-0 edge
  colour on DE1 pixels (2, 434, 386-387, 792-797 samples); at all of them the PC software reference (noods-bench, HIRES3D) has no mark.
  Samples differing from that reference by more than 4 per channel, revision 3 / 4: v1 1872 / 1872 and 1530 / 1530, v2 17672 / 17241
  and 17544 / 17113, v3 27221 / 26837 and 27246 / 26862, v4 24559 / 23764 and 24527 / 23739. (Most of the remaining difference is
  outside this revision. Solatorobo's DISP3DCNT is 0x39, anti-aliasing (bit 4) with edge marking: the reference blends its marks 50 %
  with the back layer, the backend writes the plain edge colour (DE2), so a marked sample differs from the reference even where both
  mark it. Of revision 4's marked samples at frame 10, 1098 / 1098, 2425 / 2928, 2008 / 2054 and 2440 / 2571 (v1-v4) have a reference
  value consistent with such a blend (2 * ref - edge colour inside [0, 63] per channel; a necessary condition only). V2b stays open.)
- The first build (U set everywhere in E0) marked Solatorobo v1's row 294 across the screen (DE1 above) and one sample in v3; found by
  this comparison, fixed by the owner-written rule.
- Speed (loops per second, seconds 10-38, jit 0, two rounds, revision 3 / 4): DQ9 v0 12.41-12.42 / 13.06-13.07 (+5 %), DQ9 v2
  7.34-7.38 / 7.63 (+3.7 %), Solatorobo v1 11.44 / 11.87 (+3.8 %), Solatorobo v3 5.92-5.93 / 7.91 (+34 %).
  The Solatorobo v3 gain is not analysed (a scene where the GPU wait dominates the frame would gain most from eight fewer full-screen
  draws; not measured). `renderFrame`'s control flow changed, so it runs without its PGO profile until the profile is regenerated
  (docs/PGO_3DS.md); the figures above include that.

### 17.2 Anti-aliasing blend of the marks (2026-12-09, DE2)

With DISP3DCNT bit 4 (anti-aliasing) NooDS gives a marked pixel edge alpha 0x20 and blends it with its back layer (layer 1, the nearest
surface behind the front one, with its own depth test): colour = (31 back + 32 edge) / 63; where the back alpha is 0 only the alpha is set.
Before this section the backend wrote the plain edge colour (DE2). It now blends with an approximation of the back layer that the edge pass
can produce: the 3D image at the neighbour that marked the pixel.
- Why the neighbour: a pixel p is marked because a neighbour q in direction d holds a different ID at a greater depth (or the clear
  plane), so the surface at q passes behind the surface at p; at an outline the colour at q is the nearest available estimate of the
  back layer at p. On gx3dtests T15 (V5 below) this matches the PC reference at every mark.
- B: a 512 x 512 RGBA8 texture in VRAM (the back image), allocated at the first edge frame with bit 4. If it cannot be allocated the frame
  keeps the plain edge colour and counts DE2b.
- E1 with bit 4 draws on a frame buffer with B as colour and the main depth/stencil buffer. `rtTex` is the main colour buffer as a
  texture: it shares the tiled layout of the first 384 rows of a 512 x 512 texture (section 7, as T2). Its border is the clear colour.
  rtTex is bound on unit 2, which reads texture coordinate 2 by default. The edge quad program is now `pica3dedge.v.pica`, which is
  display3d plus `outtc2 = texcoord1`, so unit 2 samples the translated position q.
- E1d per direction: the ID test as before (alpha test). Stage 3 replaces RGB with TEXTURE2, colour write only, stencil EQUAL 0x80 under
  0x81 | K_d and INVERT under write mask 0x01. M is set, and B written, only at the first direction that marks p (in order -x, +x, -y,
  +y). NooDS stores no direction; with this rule, for a pixel marked from several sides B holds the colour of the first such neighbour.
- The alpha of B records whether the 3D image at q has alpha 0 (NooDS: back alpha 0, no blend). The border of rtTex carries the clear
  alpha. Stage 3 alpha (the ID test result A, 0 or 1: one ID step saturates) is written to the combiner buffer (update bit of stage 3;
  a stage output reaches the buffer input two stages later), stage 4 computes P = sat of 8 alpha(q) (alpha 1 of 31 gives 0.25), and
  stage 5 (P + 0x80) * A from the buffer. So a failing fragment keeps alpha 0 (alpha test GEQUAL 0x80 as before), and B.a is 0x80 where
  alpha(q) is 0 and at least 0xC0 elsewhere. Stages 4 and 5 and the buffer update are reset after each direction.
- After E1: unit 2 is parked on the 32 x 8 toon table, because citro3d cannot unbind units 1 and 2: `C3D_TexBind` with a NULL texture
  reads tex->param and faulted at address 0xC on the console (the first test build; Luma exception screen). `C3D_FrameDrawOn` then
  returns to the main target and flushes B.
- E2 per colour group: the full-screen quad with B on unit 0. Stages 0 and 1: s = sat of 16 (B.a - 0x90), 0 where alpha(q) was 0 and 1
  elsewhere; stage 2: w = s * 125/255; stage 3: RGB = B w + edge (1 - w) (INTERPOLATE), alpha = w + 130/255. So a pixel with an opaque
  or translucent q gets edge * 130/255 + B * 125/255 with alpha 1 (NooDS 32/63 and 31/63; the difference is under one level of 6 bits),
  and a pixel whose q has alpha 0 gets the plain edge colour with alpha 130/255, the edge alpha 0x20 that NooDS sets there.
- Deviations: (a) the back layer is approximated by the final colour of the neighbour, including the blending of that surface; (b) a
  back alpha above 0 counts as opaque: NooDS interpolates the alpha too (31 back + 32 front) / 63, the backend writes 1; (c) fog: NooDS
  fogs both layers, each by its own depth, before the blend; the backend reads q before the fog pass and fogs the blended pixel by the
  depth of p; (d) a pixel marked from several sides takes the neighbour of the first direction. Counters: DE2 now counts edge frames
  with bit 4 (blend approximated); DE2b counts frames where B could not be allocated (plain colour).
- Debug 8388608: plain edge colour with bit 4 (the old behaviour; mutation check and speed comparison). Debug 134217728: s = 1 in E2
  (B always taken as opaque, the first build of this section; mutation check for T16).
- V5 gx3dtests T15 (frames 900-959, GL_ANTIALIAS enabled with edge marking; T1-T14 keep their frames): a far quad (ID 1), a red quad
  (ID 2) and a blue quad (ID 3) in front of it: the red and blue outlines have the far quad as back layer (the far quad is drawn after
  blue and reaches it through the own depth test of layer 1), the outline of the far quad has the opaque clear plane (clear alpha 31).
  T16 (frames 960-1019; the cycle is now 17 scenes, T1-T15 keep their frames) is the same with clear alpha 0 and clear colour (20, 12, 4):
  a green quad (ID 1) and the outline of a far quad (ID 2) over the clear plane, a blue quad (ID 3) inside the far quad. Pass: no
  sample of T15 or T16 differs from the PC reference by more than one level in any channel, alpha included; the plain colour (debug
  8388608) must fail both, debug 134217728 must fail T16.

Status of section 17.2 (2026-12-10): implemented as designed (`pica3d.cpp`, `shaders/pica3dedge.v.pica`, `tools/gx3dtests` T15, T16).
Console results:
- T15 against the PC reference (frame 930): blend 0 samples differing by more than 1 (53696 differ by exactly 1); plain colour (debug
  8388608) 2798 samples differing by more than 4, all of them the unblended edge colour against the reference blend; debug 134217728
  0 (T15 has no back alpha 0).
- T16 (frame 990): blend 0 samples differing by more than 1; plain colour 2350 (1908 over the clear plane with alpha 63 against the
  reference alpha 32, 442 unblended over the far quad); debug 134217728 1908 (blended with the hidden clear colour, alpha 63). Pass.
- T11-T14 full dumps (no bit 4) identical byte for byte to revision 4 with the blend and with debug 8388608 and 134217728; T1-T10
  identical in all eleven frames.
- Game states (full dumps, frames 10 and 20), samples differing from the PC reference by more than 4, revision 4 / 17.2: Solatorobo v1
  1872 / 1708 and 1530 / 1299, v2 17241 / 17029 and 17113 / 16878, v3 26837 / 26641 and 26862 / 26658, v4 23764 / 23217 and 23739 /
  23211; DQ9 v1 10213 / 9846 and 10129 / 9809, v3 10277 / 9603 and 10424 / 9774, v5 12592 / 12349 and 9914 / 9818. DQ9 v0 and v2 have
  no reference (the PC bench stays on one static frame without 3D after loading these states, also after 900 frames). Against the first build of this section (B always opaque) every differing sample differs by
  one level (the weight is now formed in the combiner); so no marked pixel in these states has a back alpha of 0.
- Speed (loops per second, seconds 10-38, jit 0, two rounds; revision 4 / 17.2 blend / 17.2 with debug 8388608): DQ9 v0 13.05-13.08 /
  12.59-12.67 / 13.04-13.10 (blend -3.3 %), DQ9 v2 7.61-7.63 / 7.39-7.44 / 7.61-7.65 (-2.7 %), Solatorobo v1 11.85 / 11.66-11.69 /
  11.85-11.91 (-1.5 %), Solatorobo v3 7.88 / 7.70 / 7.96 (-2.3 %); SM64DS (no edge marking) 21.56-21.57 / 21.53-21.60 / 21.54-21.55.
  The plain colour runs as fast as revision 4 (with debug 8388608 the aa path, parking included, does not run). The cost of the parked
  unit 2 is not separated: it is contained in the blend figures, with the B writes in E1d and the
  texture read in E2. These runs used the first build of this section (B always opaque); the final build, one round: DQ9 v0 12.60,
  v2 7.50, Solatorobo v1 11.69, v3 7.67, SM64DS 21.57 (as the first build).

### 17.3 E1c in screen space, chosen per frame (2026-12-10)

The speed profile of 2026-12-10 (`spec3d=0`, GPU time per frame) showed that the edge pass costs its geometry: E1c drew every
depth-writing batch four times (translated by one pixel per direction) and EE the owner geometry four more times, so the pass filled
the scene eight times. Merging the draws per direction saved little (the cost is the fill, not the number of draws). E1c can instead
read the finished depth buffer.
- K_d is set at p where depth(q) <= depth(p), q = p + d, with the depths stored by the main pass: the rule of NooDS, which compares
  stored depths. The geometry E1c (translated batches, depth LEQUAL) gives the same kill bits wherever every depth-writing fragment
  at q was stored or lost to a nearer one, since the stored depth is then the nearest of them. It differs (Fable review 1 of this
  section) in two cases, and in both the screen-space E1c follows NooDS:
  - DE1 and DE4: a fragment of a depth-writing batch that the main pass did not store (the translucent-ID rule of DE1 batches;
    DE4 shadow polygons, drawn only on shadow-bit pixels) kills in the geometry E1c, not in the screen-space E1c.
  - DE7: p stored at exactly the clear depth is killed by a clear-plane neighbour (whose stored depth is the clear depth) and, with
    clear depth 0xFFFFFF, at the image edge by the border; the geometry E1c draws no clear plane, so it marks such a pixel.
- `depthTex`: the main D24S8 buffer as a 512 x 512 RGBA8 texture with the edge texture's parameters (nearest, clamp to border); it
  shares the tiled layout of the colour buffer. Read as RGBA8, G holds depth bits 16-23, B bits 8-15, A bits 0-7 and R the stencil
  (G and B were confirmed on the console; the full comparison below matches the geometry E1c exactly). The border (q outside the
  image) is 0xFFFFFFFF: the farthest depth, no kill except at p stored at depth 0xFFFFFF (DE7 above).
- Per direction two passes over the E1d quads (unit 0 samples p, unit 1 the translated position q; +y adds its row-383 quad),
  colour and depth write off, stencil REPLACE of K_d on pass. The combiner works on saturated 8-bit channels, so the 24-bit
  comparison is split:
  - Quad A, K_d where hi16(q) < hi16(p). Stage 0: RGB = 4 (p - q) (G > 0 iff Gq < Gp, B > 0 iff Bq < Bp), alpha = 4 (Gq - Gp);
    stages 1 and 2 (previous + previous, scale 4) multiply by 8 each, so every nonzero difference saturates (256 per level):
    t1 = [Gq > Gp], t2 = [Gq < Gp], u2 = [Bq < Bp]. Stage 3: alpha = sat(t2 + u2) (1 - t1); alpha test GEQUAL 0x80.
  - Quad B, K_d where hi16(q) = hi16(p) and lo(q) <= lo(p). Stage 0: RGB = 4 (q - p), written to the combiner buffer, alpha =
    4 (Aq - Ap); stage 1: RGB = 4 (p - q); stage 2: RGB = 4 (previous + buffer) = 16 |q - p| per channel; stage 3 multiplies by 8
    (128 per level); stage 4: R = sat(G + B); stage 5: alpha = sat(R + alpha), 0 exactly where G and B are equal and Aq <= Ap.
    Alpha test LESS 0x80.
- Frames with DE1 or DE4 batches always take the screen-space E1c, so the outline there never depends on the choice. Other frames take
  the cheaper method (they set the same kill bits apart from DE7): the geometry E1c fills four times the area of the depth-writing
  batches (geoArea: their triangles in pixels of the 512 x 384 image, overlaps counted, computed on the CPU from the clip positions;
  a vertex with w <= 0 counts as unbounded), the screen-space E1c a fixed eight full-screen quads. The screen-space E1c is used when
  4 geoArea > 9.6 images (2.4 images of area), the break-even measured below (a screen-space pixel costs about 1.2 geometry pixels: six combiner stages
  and two depth fetches).
- Debug: 16777216 always the geometry E1c, 1073741824 always the screen-space E1c, 536870912 leaves out quad B (comparison on the
  top 16 bits only; mutation check). 32768 still leaves out E1c altogether. 268435456 (translations of two pixels) now applies to EE
  and the geometry E1c only; the screen-space E1c always compares with the neighbour at one pixel. Counter: the per-second edge line adds "E1c screen"
  (frames with the screen-space E1c) and the mean depth-writing area in percent of the image.
- Tried and dropped: restricting the quads of E1c, E1d and the E2 blend to the box of the owner vertices (E can only be set there).
  In every game state the owners (every opaque ordinary batch) covered the whole image (box 100 %), so it saved nothing.

Status of section 17.3 (2026-12-10): implemented (`pica3d.cpp`; counters `pica3d.h`, `main_3ds.cpp`). Console results:
- Calibration, both methods forced (GPU ms per frame, `spec3d=0`, seconds 10-38; depth-writing area in images; geometry / screen
  space): Solatorobo v1 1.30: 17.0 / 20.3; DQ9 v1 2.13: 45.5 / 46.4; DQ9 v5 2.36: 46.1 / 46.4; DQ9 v0 2.48: 48.7 / 48.0;
  Solatorobo v3 2.86: 54.4 / 48.6; DQ9 v3 3.06: 61.6 / 58.7; Solatorobo v4 3.81: 70.4 / 59.4; Solatorobo v2 4.46: 73.1 / 59.8;
  DQ9 v2 4.62: 84.1 / 71.2. The area of DQ9 v0 varies around the break-even between runs (2.33-2.53 images; both methods cost
  the same there). With the area choice alone (build before review 1): DQ9 v0 47.9 (area 2.33 in that run, geometry), v2 71.2,
  Solatorobo v1 17.0 (geometry), v3 48.6. Every Solatorobo frame has DE1 batches (DQ9 none), so with the final rule Solatorobo
  always takes the screen-space E1c (v1 20.3).
- gx3dtests T1-T16 (all frames, full dumps) identical byte for byte to section 17.2 with the choice (the area choice and the final
  rule; T1-T16 use the geometry E1c except in DE1 frames), with debug 1073741824 (screen space in every frame) and with 16777216. Screen space on 16 bits only (debug
  1610612736) differs in 236 samples at frames 690 and 750 (T11). The first 16-bit build also differed in T13 (1) and T14 (10).
- Game states (DQ9 v0-v3, v5, Solatorobo v1-v4, frames 10 and 20, full dumps): identical byte for byte to section 17.2 with the
  choice (both rules) and with the screen-space E1c in every frame. So the DE1 and DE7 differences above do not occur at these
  frames (Solatorobo has DE1 batches in every frame); the dumps do not test them.
- Speed (loops per second, seconds 10-38, jit 0, two rounds; section 17.2 / 17.3 final): DQ9 v0 12.61-12.63 / 12.76-12.80
  (+1.3 %), DQ9 v2 7.40 / 7.77 (+5.0 %), Solatorobo v1 11.67-11.69 / 11.29-11.30 (-3.3 %: screen space in DE1 frames; the
  area choice alone gave 11.63), Solatorobo v3 7.68 / 8.43-8.44 (+9.9 %), SM64DS (no edge marking) 21.59-21.60 / 21.56-21.58.
  The PGO profile is out of date for `renderFrame` (build warnings); it was not regenerated.

## 18. Texture offset per vertex (2026-12-08, revision 3)
The half-sample texture correction of sections 12 and 15 (the PICA samples at sample centres, NooDS at integer positions:
d = (0.5, 0.5 - 7/16) after the 7/16-row geometry shift) was one affine gradient per polygon through its first three vertices, added
to every vertex. Under strong perspective that is wrong away from those vertices: on the SM64DS moving-fog state v7 (the ground in
front of the camera, w 13296 to 107000 across one polygon) the near side was about 3 texels off.
- Per vertex: s / w, t / w and 1 / w are planes in screen space. With q = w0 / w and r = s * q, the coordinate at P - d is
  (r - grad(r).d) / (q - grad(q).d); every vertex gets that value (`texOffsets`). Equal w gives the affine value.
- Between the vertices: the PICA interpolates with its own 1 / w weights, which belong to P, not to P - d, so the per-vertex values
  alone are exact only at the vertices (Fable review of revision 1: at a polygon's middle the old error stays). Each vertex's clip
  position (x, y, z, w) is therefore scaled by q / (q - grad(q).d): the screen position and z / w stay the same, and the PICA's weights
  become those of P - d, which makes the interpolated coordinates exact inside the polygon. The scaled weights apply to every
  interpolated output. Vertex colours keep their vertex values and are only interpolated with the weights of P - d: they stay the
  colour at the sample centre P, as in unscaled polygons, changed by grad(1 / w).d * w / (1 - grad(1 / w).d * w) times (perspective
  minus screen-linear colour), at most about grad(1 / w).d * w times the polygon's colour span, well under one 6-bit level; they are
  not moved to NooDS's position. If P - d lies near or beyond the polygon's horizon at a vertex (q - grad(q).d
  <= q / 2; not reached in the scenes seen) the denominator is held at q / 2 and no vertex is scaled.
- W-buffer polygons are never scaled (revision 3, Fable review of revision 2). Their depth is clip z = -w / 2^24 taken without the
  divide and interpolated with the same weights, so with scaled weights the depth inside the polygon would move by an amount that
  depends on the polygon's own vertices (example: w 13296 / 107000 / 20000 over 200 x 41 pixels, +110 of 22295 at the centroid):
  coplanar polygons with different vertices, or a scaled one beside an unscaled one, would no longer get the same depth (decal order
  with LESS / LEQUAL). Their depth is therefore identical to before, and their texture coordinates are the per-vertex values plus
  the nudge (revision 1's rule): exact at the vertices, the old error class between them. SM64DS draws nearly all its polygons with
  the W-buffer (the moving-fog state v7 included). Not done: scaling the W-buffer z by wk as well would give the depth at P - d
  exactly (NooDS's depth), but then the polygons left unscaled (untextured, fallback, |det| <= 0.5) differ from scaled ones on the
  same plane by the half-sample gradient.
- Nudge: the 1/256-texel nudge stays, plus 1/64 texel per unit of w spread (max / min - 1, at most 1). With exact offsets a sample
  on an edge whose coordinate is a texel boundary is decided by the nudge alone; the PICA's interpolation error under perspective is
  larger than 1/256 texel (Pokemon B2 state v1: a dark row of 92 samples along a ground edge at t = 64 texels, w spread 2; exact
  margin 0.011 texel). A larger nudge for every polygon does not work: 1/64 or 1/32 texel made the Pokemon B2 overworld state differ
  in 3.0 or 6.3 % of the even-row samples instead of 0.33 %, and gx3dtests changed (1/64: T7; 1/32: T4, T7, T11, T12).
- Arithmetic: only grad(.).d is used, so the determinant is inverted once and each vertex's denominator once (with the w
  divides about 10 double divides per quad instead of about 23; 29 cycles each on the VFP11). A polygon whose vertices all have the
  same w takes the affine value directly (the general rule gives the same: q = 1, no scaling, no extra nudge). Against the first
  form on 2 million random polygons (host harness): wk and the scaling decision identical, dS / dT within 1 float ulp.
- Debug: `p3ddebug=1048576` the old affine rule (no scaling, no extra nudge); `p3ddebug=2097152` no clip scaling for any polygon
  (revision 1, with the extra nudge).

Console results (to0 = 3ds-port c2917cc; rev1 = per-vertex values only; rev2 = with clip scaling; final = rev2 with the
spread-dependent nudge, also on W-buffer polygons; to4 = final with the arithmetic above; to5 = revision 3, W-buffer polygons unscaled;
colour > 4 against the software renderer, per sample class). States with W-buffer polygons (log `wbuffer`): SM64DS (all states),
Pokemon B2 recreated v3 and v5; none in DQ9, Solatorobo and B2 recreated v1, v2, v4, v6. gx3dtests T2 / T9 / T14 use the W-buffer
but have no textured W-buffer polygon with a w spread:
- gx3dtests T1-T10 native samples: final and rev2 have 0 coverage and 0 colour differences to to0 in all eleven; 1048576 on the new
  build is byte-identical to to0. T11-T14 against href unchanged (0 / 0 / 0.71 / 0.71 %).
- SM64DS v7 (the state of 2026-12-08 morning, replaced since by the owner's recreated states, so not re-measured on to5; W-buffer
  polygons, so to5 applies rev1's rule plus the nudge there) frames 10 / 20: to0 7.56-7.86 %, rev1 6.68-7.10 %, rev2 6.18-6.63 %,
  final 6.30-6.79 %. Samples differing in frame 10:
  15020 -> 13397 (rev1) -> 12412 (rev2) / 12668 (final); the largest connected area (to0: 2979 samples, lower left) is 93 samples
  with rev2. 2097152 on rev2 is byte-identical to rev1.
- Pokemon B2 states of 2026-12-08 (v1-v5): final within 0.1 point of to0 everywhere (v2 and v3 0.1-0.3 point better; v1, v4
  and v5 0.01-0.07 point worse); the v1 dark row is gone (92 -> 8 samples on that row, to0 3). The overworld state of 2026-12-01 and the SM64DS J state are
  unchanged (0.33 % / 2.7 %).
- States recreated by the owner with the DraStic BIOS (2026-12-08): DQ9 v0-v3 / v5, Solatorobo v1-v4, SM64DS (E) v1-v8 and Pokemon B2
  v1-v6, frames 10 / 20 against the PC renderer: 0 coverage differences on every build; colour within 0.2 point of to0, SM64DS v8
  (strong perspective) 0.5-0.6 point better (4.8-5.4 % -> 4.3-4.8 %). to4 (the arithmetic above) gives the same results as final;
  B2 v3 frame 20 depends on the time of the run (Pokemon reads the RTC): to3 and to4 run back to back are byte-identical.
  to5: gx3dtests T1-T10 0 coverage / 0 colour differences to to0, T11-T14 against href unchanged; SM64DS v1-v8 within 0.05 point
  of to4 (v8 4.27-4.71 %, to4 4.31-4.75 %, to0 4.81-5.38 %); B2 v3 / v5 (run back to back with to4) within 0.06 point; DQ9 v0 and
  Solatorobo v4 (no W-buffer polygons) byte-identical to to4.
- Speed (console, median 3D build ms per frame over about 27 seconds; final = first form, to4 = the arithmetic above; np = no PGO
  profile): SM64DS v2 (about 1000 polygons) to0 3.51, final 5.28, to4 4.38, to0np 3.42, to4np 4.61; SM64DS v8 2.87 / 3.94 / 3.61 /
  2.87 / 3.60; Solatorobo v4 3.55 / 4.69 / 4.23 / 3.18 / 4.64; DQ9 v0 1.95 / 2.44 / 2.28 / 1.76 / 2.27; B2 v3 4.92 / 6.80 / 6.02 /
  4.32 / 7.14. The cost is the computation itself (also without a profile), about 0.9 microseconds per textured perspective polygon
  with to4 (to5 computes the same; only the scaling decision differs). Frames per second (speedts, two runs each, against to0): final -0.1 to -1.8 %; to4 SM64DS gameplay -0.1 %, transition
  -0.3 to -0.6 %, NSMB +0.3 %, B2 scene -0.2 to -0.5 %, B2 pk_con 0 to +0.4 %, SM64DS jit=2 -0.3 to -0.4 %.
  renderFrame loses its PGO profile with this change
  (its control flow changes; pure, noexcept and inline branch-free variants all kept the mismatch); the profile is regenerated with
  the next batch (docs/PGO_3DS.md).


## 19. NooDS's span sampling position (2026-12-10, C2)
The residual analysis of 2026-12-10 (`keep/resid/results.md` A) found that most samples differing from the PC reference by more than
4 match the reference at a neighbour, and more often at x + 1 than at x - 1 (also with an exclusive count, so not an artefact of the
search order), on texture-only boundaries above all (SOL3: x + 1 6844 / x - 1 2547 on texture boundaries), and at y - 1 more than at
y + 1. Sections 12, 15 and 18 assume that NooDS samples a polygon's attributes at the integer pixel position (x, y), so the PICA's
sample centre lies d = (0.5, yc) from it (yc = 0.5 - 7/16 after the row shift). That is not what NooDS does inside a span.
- NooDS (`gpu_3d_renderer.cpp`, `drawPolygon`) computes per row a value for each of the two edges crossing it, at an edge point, and
  interpolates between them from the span's left pixel x1 to one past its right pixel (x4 + 1; "increment the right bound not only
  for drawing, but for interpolation"). The pixel x shows the plane at P_eff = PL + (x - x1) / (x4 + 1 - x1) (PR - PL):
  - vertical edge: the value at (X, y); x1 = X on the left; on the right NooDS reduces the edge by one, so x4 + 1 = X;
  - Y-major edge: the value at the edge's position on the row; x1 = floor XL, x4 + 1 = floor XR + 1, which vary from row to row
    (vertices are integer hi-res samples), the mean over the rows being XL - 0.5 and XR + 0.5;
  - X-major edge: the value at the end pixel of the edge's run on the row, at that pixel's own point of the edge: on the left x1 = the
    edge at y (edge running down to the right) or y + 1 (down to the left); on the right x4 = the edge at y + 1 (down-right) or at
    y (down-left) minus one. These points lie up to a row below y, the source of the y - 1 bias.
  So a span of a sloped polygon lags up to one sample behind (x, y) towards its right end, with a vertical component on X-major edges.
- The lag (x, y) - P_eff is not affine over a polygon (it follows the span fraction row by row), and the backend can only add a per-vertex
  offset that the PICA interpolates. A Python port of NooDS's span rule (`keep/c2/sim`, affine planes s = 64 x and s = 64 y, 120
  pseudo-random triangles and quads) gives the mean |lag| and the error left by each choice:

  | rule | x: mean error | y: mean error |
  |---|---|---|
  | no correction (d = (0.5, yc) as before) | 0.343 | 0.184 |
  | lag at each vertex (first builds) | 0.354-0.371 | |
  | best affine fit (least squares over all pixels) | 0.171 | 0.089 |
  | design: affine fit through 3 x 3 points | 0.196 | 0.101 |

  The lag at the vertices is the wrong value: at a vertex row XR is an integer, where the Y-major lag is largest (one sample), and a
  triangle's vertices miss the lag along its right edge entirely. The console confirmed it: that rule (builds c2a-c2e) improved
  Solatorobo and DQ9 by 5-12 % but made Pokemon B2 up to 28 % worse (x - 1 then outnumbered x + 1 three to one).
- Design (`texOffsets`): per polygon, rows at 1/6, 1/2 and 5/6 of its height, and on each row points at 1/6, 1/2 and 5/6 of the span
  (the two edges crossing the row downwards, as NooDS's scanline picks them); at each point the expected lag from the rules above
  (Y-major span ends at their mean); a least-squares affine fit of each component (Cramer's rule on the 3 x 3 normal equations in single precision,
  x and y relative to vertex 0; a first build in double precision, c2g, cost up to 2.5 % of loops/s). Each vertex gets d_k = (0.5, yc) + the fit at the vertex, and the perspective-correct offsets of section 18
  are computed with d_k instead of the constant d (grad(q).d_k, grad(r).d_k per vertex; the clip scaling with the same d_k). Fewer
  than six points with a span or a singular system keep d = (0.5, yc). `p3ddebug=2` restores the constant d (mutation check).
- Not modelled: NooDS's integer rounding of the edge values and of the span factor (8 bits), and the per-row randomness of the lag
  itself (the remaining error above).
- Result on the console (`keep/c2/eval.sh`, `speed2.sh`; build c2h against de2c = 3ds-port 6ce2701): samples differing from the PC
  reference by more than 4 in the 16 states with a PC reference (labels SOL1-4, DRA1/3/5, POK1/2/4/6, MAR1/2/3/5/8) at frames 10 and
  20: 373977 -> 324230 (-13.3 %). DRA -11 to -24 %, POK -11 to -24 %, SOL2-4 -12 to -15 %, MAR3/5 -15 to -20 %, MAR2/8 -4 to -8 %;
  SOL1 and MAR1 (little texture-boundary residual) stay within 0.4 %. Loops/s against se7 (= 6ce2701; seconds 10-38, two rounds):
  DQ9 v0 -0.9 %, v2 +0.3 %, Solatorobo v1 -0.4 %, v3 -1.4 %, SM64DS -1.1 %. With `p3ddebug=2` the dumps of T1-T16 and of all
  16 states are byte-identical to de2c (`keep/c2/ident.sh`), except POK2 frame 20, where de2c itself differs between two
  runs in the same 5 samples (a second de2c run equals the debug-2 dump).
  With the fit on (debug 0) the T1-T16 dumps are byte-identical to de2c as well.
  Review note (2026-12-10, work/c2clamp): the fit at each vertex is bounded to +-2 samples (the lag itself is at most about one sample), against
  single-precision error on long slivers; build c2i equals c2h byte for byte on T1-T16 and all 18 states (`keep/c2/clamp.sh`), so
  the bound does not trigger there.
  Follow-up (2026-12-11, plan E, not adopted): after the fit the texture-boundary residual still leans to x + 1 (SOL3: 5534 against
  2305 x - 1) and y is over-corrected; the cause is NooDS's truncation of the edge factor (9 bits) and of the span factor (8 bits).
  Modelling it as a constant bias (half a step of each factor for non-flat polygons; builds e2a-e2c) changed the 18-state total only
  from 358436 to 357230 while MAR2 got worse (4589 -> 8118 at frame 10, 5174 -> 12126 at frame 20) and POK6 as well (5146 -> 7017,
  5140 -> 7075; texel-boundary alignment in those scenes), so it was dropped,
  and the y overshoot correction (E3) with it.

## 20. EE only where it can change a mark (2026-12-11, plan G)

EE (17.1) costs four translated draws of every owner batch per edge frame. It decides E(p), NooDS's "pixel lies on its polygon's
edge". Leaving it out (debug 67108864) sets E on every pixel an owner wrote; on the console (one run, c2h against debug 67108864)
that is 3-13 % more loops/s (DQ9 v0 12.57 -> 13.70, v2 7.77 -> 8.75, Solatorobo v1 11.29 -> 11.65, v3 8.37 -> 9.27) but worse marks
(DRA5 frame 20 7754 -> 9781 samples differing from the reference, SOL2 frame 10 14756 -> 15781). So EE is kept per batch where E everywhere can produce a mark NooDS does not make.

- Rule (`eeNeeded`): an owner batch takes EE if it can leave holes (textured with a texel alpha below 255, found by the texture
  decode, or textured without a decoded entry), tests depth EQUAL, or may intersect another surface a neighbour can show: the screen
  boxes (NDC, from the vertices, widened by two samples) and the stored-depth ranges (z / w, clip z for W-buffer batches;
  perspective-correct interpolation stays between the vertex values) overlap with those of a batch of another ID, or of a same-ID
  batch that stores depth without its ID (DE1 translucent new-depth batches, DE4 shadow depth writers: the pixel keeps the clear ID);
  or the clear depth is below the maximum, the batch's ID is not the clear ID and its depth range reaches the clear plane. A vertex
  with w <= 0 makes the box unbounded. More than 1024 owner batches: EE for all. Debug bit 31
  (`p3ddebug=-2147483648`): EE for every owner batch, as before.
- Why the rest needs none (DE12): such a batch writes its ID at every pixel of its geometry. An interior pixel p's neighbour q shows
  either the batch's own ID with its own depth (no mark) or another surface (a different-ID batch, a same-ID depth writer without
  its ID, the clear plane). That surface's depth range lies wholly in front of the owner's (depth(q) < depth(p): no mark, since
  NooDS marks only when p is nearer) or wholly behind it (then it cannot show at q, which the owner covers). Edge pixels of the owner
  have E anyway.
- First build g1 (holes and EQUAL only) was wrong: gx3dtests T13/T14 (tilted quads cutting through each other) got 99 / 97 unmatched
  backend marks along the intersection line (c2h: 1 / 1; no EE in section 17: 99 / 97), where NooDS has no polygon edge, and SOL4
  got worse (19893 -> 20036 at frame 10, 19738 -> 19879 at frame 20). g1's loops/s: DQ9 v0 13.51, v2 8.61, Solatorobo v1 11.47,
  v3 8.86; the intersection test gives up most of that.
- Result on the console (build g3 = this code, `keep/g/eval3.sh`, against c2h, byte-identical to c2i = 3ds-port 6f0ba82): T1-T16 dumps with debug 0 and
  with bit 31 byte-identical to c2h; all 18 states at frames 10 and 20 byte-identical, except POK2 frame 20 with the same residual
  (4656; the known non-determinism of that state, section 19); T13/T14 marks 691 exact, 1 unmatched each, as before. Loops/s (two
  rounds each, against keep/f/use.3dsx = c2i): DQ9 v0 12.60 / 12.60 -> 12.94 / 12.94 (+2.7 %), v2 7.77 / 7.77 -> 7.89 / 7.88
  (+1.5 %), Solatorobo v1 11.27 / 11.27 -> 11.47 / 11.45 (+1.7 %), v3 8.37 / 8.37 -> 8.42 / 8.43 (+0.6 %). The build before the
  clear-plane, same-ID writer and w <= 0 conditions (g2, `eval2.sh`) gave the same dumps and DQ9 v0 12.94 / 12.90.

## 21. One-quad screen-space E1c (2026-12-11, plan S1)

The edge pass is the largest GPU cost left (GPU ms per 3D frame, `spec3d=0`, 3ds-port f9e5c09; with / without the pass, debug
524288): DQ9 v2 67.4 / 22.6, DQ9 v0 44.9 / 12.8, Solatorobo v3 46.6 / 9.2. Parts measured on DQ9 v2 / Solatorobo v3: EE 16.5 / 10.8
(debug 67108864); the anti-aliasing blend of 17.2 9.0 / 8.9 (debug 8388608; of it the frame buffer switch to B about 2, the E2 blend
about 1.5, E1d's colour write none; the rest is not separated); quad B of the screen-space E1c 6.8 / 6.7 (debug 536870912).

- S1: the screen-space E1c (17.3) takes one quad per direction instead of two: K_d where hi16(q) <= hi16(p) (depth bits 16-23 and
  8-15, G and B of the depth buffer read as RGBA8). Stage 0: RGB = 4 (q - p), alpha = 4 (Gp - Gq); stages 1 and 2 x8 as before
  (binary t1 = [Gq > Gp], u1 = [Bq > Bp], t2 = [Gq < Gp]); stage 3: alpha = u1 (1 - t2) + t1 (multiply-add), 1 iff hi16(q) > hi16(p);
  alpha test LESS 0x80 kills. Exact depth ties (decals, 17 Q12) are killed as before, unlike 17.3's 16-bit mutation (debug
  536870912 before this section), which missed them (236 samples on T11).
- DE13: q behind p by less than 256 of 2^24 depth units with equal hi16 is killed (no mark where NooDS marks). Debug 536870912 now
  selects the exact two-quad comparison of 17.3.
- Break-even: the screen-space E1c costs 6-7 ms less per frame, so the geometry E1c is kept only below 0.6 images of depth-writing area
  (SCREEN_E1C_COST 2.4 images; 17.3: 9.6). Calibration on S1 (GPU ms, geometry forced / screen space forced, area in images): DQ9 v1
  2.13: 41.7 / 35.9; DQ9 v5 2.36: 42.2 / 35.8; DQ9 v0 2.46-2.53: 45.6 / 38.5. A linear fit of the difference puts the break-even near
  0.3 images (an extrapolation; the lowest area in 17.3's calibration was 1.30, Solatorobo v1), so 0.6 errs toward the exact geometry E1c.
- Console results (build s2 = this code, `keep/s/eval1.sh`, `eval2.sh`, against g3 = 3ds-port f9e5c09):
  - gx3dtests T1-T16, debug 0: byte-identical to g3; T11/T12 marks 3412 / 1312 exact, T13/T14
    1 unmatched backend mark each, as before. With the screen-space E1c in every frame (debug 1073741824, build s1 = S1 before the
    break-even change): T13 1 and T14 10 samples differ from g3 with the same debug; T14 reference marks 685 exact, 690 shifted, 5
    unmatched (0.36 %, within 17's 0.5 % rule; at (231-234, 108-112), where section 20's g1 had its intersection-line marks); T11/T12
    exact.
  - Game states at frames 10 and 20: 31 of 36 byte-identical; samples differing from the reference by more than 4: SOL3 23387 ->
    23390 and 23261 -> 23263, DRA0 frame 20 8412 -> 8411, SOL4 at both frames changed but with the same count (19893, 19738).
  - Loops/s (two rounds, g3 / s2): DQ9 v0 12.94, 12.93 / 13.76, 13.75 (+6.3 %); DQ9 v2 7.86, 7.88 / 8.40, 8.42 (+6.9 %);
    Solatorobo v1 11.44, 11.44 / 11.81, 11.83 (+3.3 %); v3 8.38, 8.39 / 8.91, 8.90 (+6.2 %).

## 22. Display draw skipped while the GPU runs a 3D frame (2026-12-11, `drawskip`)

Problem (console, task timing on, 3ds-port 4ce18bb, DQ9 v2): with the default `spec3d` on, 7.71 loops/s (seconds 10-38); in the
log line of second 25: core 83.6 ms and draw+vsync 27.4 ms per loop, 4 frames speculated and committed, 0 deferred; with `spec3d=0`, 7.85 loops/s
and the emulation waits 49.3 ms per 3D frame in `finishFrame` (one run each). Task timing off: `spec3d=0` 8.20 (`keep/s/gx.sh`),
default 8.42-8.46 (`wide.sh` below). INFERENCE from these counters:
DQ9's halt comes shortly before VCOUNT 192 (speculated at the halt, not deferred), so the speculative frame (12c P1, 12d Q1) is
submitted shortly before `runCore` returns at 192, and the frontend's screen upload (`C3D_SyncDisplayTransfer` outside a frame) and
`C3D_FrameBegin` of the display draw wait for that 3D frame (about 60 GPU ms, `spec3d=0` figure). Solatorobo v3 (8.52 loops/s with
task timing) spends 2.4 ms per loop in draw+vsync. Before this,
a build that disabled texture unit 2 outside E1d (citro3d keeps it enabled after the first AA frame of 17.2) measured no GPU
difference (spec3d=0, GPU ms per 3D frame, base / that build: DQ9 v2 60.55 / 60.46, Solatorobo v3 39.82 / 39.78), so that change
was dropped.

Design (frontend only, `main_3ds.cpp`, option `drawskip`, default 1; 0 disables):
- After the frame fetch and the screen hashes, a loop has a new picture if it fetched a frame and either screen's raw frame differs
  from the previous fetched frame (`halvesChanged` of `getFrameNative`, an exact comparison of every raw pixel, or the 12o key) or
  the 3D image id (`id3D`) differs from the previous fetched frame's. A loop without a new picture (including a loop that fetched no
  frame) skips the screen upload and the display draw (`continue` before the draw) if the 3D renderer is on, the draw does not wait
  for V-blank (`vsync=1` or view 1) and citro3d's GX command queue is still busy (`gxCmdQueueWait(queue, 0)`, which returns at once;
  the queue is the first member of citro3d's context `__C3D_Context`). The screens then keep showing the same picture, so no picture
  is lost; a loop with a new picture uploads and draws as before, waiting for the GPU as before.
- A skipped loop has no changed half (`halvesChanged` is 0 or no frame was fetched), so there is nothing to upload; the next drawn loop
  uploads its own changes as before.
- The emulation does not change (the skip sits outside `runCore`). The slot rules of 12c P2 hold: a draw that happens still draws the
  frame fetched in the same loop, and a skipped loop draws nothing, like a loop without a fetched frame.
- Log: "display ms per loop: ... | draws skipped S" (per second).
- Rejected rules (console, builds in `keep/aa`): skipping whenever the queue is busy (d1) and skipping after a bounded wait of 5 ms
  (d6, polled every 0.25 ms) also skipped frames with a new picture: Solatorobo v3 lost 4-5 of its 9 pictures per second with d1 and
  117 pictures in a 40 s run with d6 (DQ9 v0 and v2: 0 and 1). d6 measured 5.07-5.08 ms per skipped loop. An earlier form used
  `gxCmdQueueWait(queue, 5000000)` as a 5 ms bound (d3-d5), but libctru's timeout is in system ticks (18.65 ms) and is checked only
  when a GX event or V-blank arrives, so it was no bound at all; its figures are not used here.

Console results (`keep/aa`, builds: base = 3ds-port 4ce18bb, d7 = this code):
- Frame traces (`trace=1`, CRC of both screens and CPU state of every fetched frame, `tr.sh`), `drawskip=0` against the default:
  DQ9 v2 217 lines compared, Solatorobo v3 199, SM64DS state 294, 0 differing.
- Loops/s, default options, task timing off (`run7.sh`, `wide.sh`, two rounds, base / d7): DQ9 v0 13.77, 13.79 / 16.37, 16.44
  (+19 %); DQ9 v2 8.45, 8.41 / 9.26, 9.19 (+9 %); Solatorobo v1 11.87, 11.84 / 11.84, 11.84; Solatorobo v3 8.95, 8.97 / 8.93, 8.93
  (-0.3 %); SM64DS state 21.38, 21.39 / 21.28, 21.29 (-0.5 %, no draw skipped there; INFERENCE: `main` no longer matches the PGO
  profile of `PGO_3DS.md`, the build warns of a coverage mismatch for it).
- Skipped draws over the 40 s runs: DQ9 v0 272, DQ9 v2 178, Solatorobo v1/v3 and SM64DS 0.

## 24. Edge marking at the DS resolution (2026-12-13, `edgelo=1`, default on)

Problem (console, measurement build `scratch/gpuprof`, `spec3d=0` so that `C3D_GetDrawingTime` is measured): the GPU's own time per
3D frame is 60.6 ms in DQ9 v2, 39.8 ms in Solatorobo v3, 7.3 ms in SM64DS. Edge marking (design 17) is about 38 ms of DQ9's frame
and 31 ms of Solatorobo's (debug 524288 off: 10.4 + 12.5 fog / 9.2 ms); fog about 12.5 ms in DQ9. Cut-off builds per stage (ms,
DQ9 / Solatorobo): E0 6.5 / 5.2, EE 16.5 / 11.0 (the owner geometry four times, no depth test, area about 4.6 / 2.9 images), E1
13.3 / 13.0 (about ten full-image quads), E2 1.4 / 1.4. Batching is not the cause: DQ9 has 45 batches per frame (split by texture
190 of 225 per second); the edge passes turn them into about 330 draws. With edge marking off, loops/s rise by 21 % (DQ9 v2) and
7 % (Solatorobo v3), so the GPU bounds these scenes.
- Restricting the passes to a smaller area cannot help: the owner box is 100 % of the image and the owner triangle edges cross
  86-90 % of the 16 x 16 tiles.
- A scissor of a quarter of the image saves only 9 ms (DQ9 60.6 -> 51.6); a viewport of a quarter of the image (a quarter of the
  fragments) saves 21 ms (60.6 -> 39.5; Solatorobo 39.8 -> 24.2). INFERENCE: the PICA discards scissored fragments late; about
  13-15 ms of the edge passes do not depend on the area.

Design: with `edgelo=1` (options.txt, read by `Pica3D::init`) a frame with edge marking draws the main pass a second time into a
256 x 192 target `lrt` (colour and D24S8, cleared with the main target's values by the frame-start memory fill), and the whole
edge pass (E0, EE, E1 with E1c, the anti-aliasing B, E2) runs on `lrt` with its own T2 (`edgeTexL`), B (`edgeBackL`) and edge
quads (`edgeQuadsL`, 256 x 192 in a 256 x 256 texture: the same 3 / 4 height ratio, so the EE shader is unchanged). E2 writes into
a mark image (`markTexL`, cleared to 0 first; E2's alpha is 255 or at least 130 / 255, so alpha 0 means no mark); one full-image
quad then samples it with nearest filtering over the 512 x 384 image (alpha test > 0, RGBA replaced as E2 does). A mark therefore
covers the 2 x 2 samples of its DS pixel: the outline is one DS pixel wide, as on the DS, and follows the DS pixel grid rather than
the 512 x 384 polygon boundary. With `edgelo=0` the code takes the old path (the edge block uses the target, size, T2, B and quads
of the context, the high-resolution ones). The texture coordinates of the second main pass keep their 512 x 384 half-sample
offset (INFERENCE: a quarter of a DS sample, below the alpha-test effects measured here). The VRAM is allocated at the first
frame that needs it; a failure leaves the option off for the run. Log: "low resolution N" at the end of the per-second edge line.

Console results (builds in `keep/el`: base = 3ds-port 682787b, el1 = this code):
- `edgelo=0` against base: frame traces (`trace=1`) DQ9 v2 206 lines, Solatorobo v3 198, Solatorobo v4 171, 0 differing; the
  gx3dtests T11-T14 dumps (frames 690, 750, 810, 870) byte-identical.
- `edgelo=1`, gx3dtests against the PC references (`markmatch.py`): every reference mark exact or one sample away except 24 of 1380
  in frames 810 / 870; backend marks one sample away 1293-3344 (the second sample of each 2 x 2 mark), unmatched 164-375; differing
  pixels 1.4-1.9 %, all but 19 within one sample of a reference boundary.
- `edgelo=1` in the game states (frames 100 and 140 after the state load, 512 x 384 dumps, marks = pixels differing from the dump
  with edge marking off): DQ9 v2 961 -> 1900 marked pixels, Solatorobo v3 about 2040 -> 4030, v4 about 2530 -> 5050; no change
  outside the marks; marks farther than two samples from an `edgelo=0` mark: DQ9 0, Solatorobo v3 0, v4 76 and 94 (1.8 %);
  `edgelo=0` marks farther than two samples from an `edgelo=1` mark: 0-2.
- GPU ms per frame (`spec3d=0`): DQ9 v2 60.6 -> 38.3, Solatorobo v3 39.9 -> 23.0.
- Loops/s, default options, task timing off (two rounds, `edgelo=0` / `edgelo=1`): DQ9 v2 8.36, 8.10 / 9.70, 9.49 (+17 %);
  Solatorobo v3 7.94, 8.22 / 8.51, 8.50 (+5 %); Solatorobo v4 6.35, 6.54 / 6.96, 7.34 (+11 %). Edge marking off (one round): 10.58,
  8.30, 8.02. The rounds took 3D dumps at frames 100 and 140 (before the averaged seconds 20-38).

Default: on (owner approval of 2026-12-13); `edgelo=0` in options.txt restores the 512 x 384 edge marking. The measurements
above were taken with the option set explicitly, so they hold for the new default.

## 25. 2D scanline work: window mask, BLDY 0, sprite tile rows (2026-12-13)

Measured first (console, `prof=1`, 3ds-port 4b48cad): the 2D thread needs per frame 24.7 ms in Solatorobo v3 (objects 8.4, backgrounds
5.2, blend and output 10.1; engine B is drawn on every line there, 0 lines skipped) and the emulation waits 11.2 ms per frame for it;
SM64DS 3.8 ms (wait 2.9), DQ9 v2 9.1 ms (wait 5.3). Solatorobo's lines (PC counters, removed again): engine A with windows on every
line, BG mode 5 with text BGs only, blend mode 2 (brightness up); engine B without windows, blend mode 2, 1152 lines of 8-bit and
330 of 4-bit tiled sprites per frame (about 52,000 sprite pixels); no rotscale, bitmap or extended BGs.

Changes (`Gpu2D`, DS lines only; the GBA path keeps the per-pixel tests):
- Window mask: with windows enabled, the window enable byte of every pixel is built once per line (`winMask`, `winMaskPtr`) after
  the OBJ-window sprite pass, the only writer of the OBJ window bit 24 of the framebuffer line before the final copy; the BG pixel,
  sprite pixel and blend tests read it instead of evaluating windows 0, 1, the OBJ window and the outside per pixel. The objects
  are therefore drawn as before, the OBJ-window pass first, then the mask, then the other sprites.
- BLDY 0: a brightness mode (2 or 3) with BLDY 0 changes no pixel (both cases are no-ops), so the blend loop takes mode 0's tests;
  forced alpha blending (3D pixels, semi-transparent sprites) is the same in every mode.
- Tiled sprites (not rotscale, 8-bit and 4-bit): when the ARM9 map has the pages of the line's tile rows, one lookup per tile row
  (8 or 4 bytes, aligned, inside one 4 KB page) replaces a `Memory::read` per pixel; a row of index 0 or wholly off screen draws
  nothing and is skipped; the other pixels keep the order and tests of the per-pixel loop, which stays for unmapped pages.
  The two page pointers (first and last tile row; the rows of a line span at most two pages) are read once per sprite line and
  never again after the test: the emulation thread can change the ARM9 map while the 2D worker draws (review 1).
Rejected: one lookup per tile row inside the per-pixel loop (a tile check per pixel): slower on the PC (objects 0.199 -> 0.224 ms).

Verification: PC frame traces (screen CRCs and CPU state per frame, RTC fixed, 600 frames) equal to 3ds-port for the standard set
(`traces.sh`: six ROMs, the SM64DS, B2 and NSMB states, objtests, skiptests, spectests) and, with `SKIP2D=1` as on the console,
Solatorobo v3/v4, DQ9 v0/v2, SM64DS, NSMB and B2 states (19 sets). PC 2D time per frame (`PROF2D`, 300 frames): Solatorobo v3
0.558 -> 0.441 ms (blend 0.204 -> 0.108, backgrounds 0.115 -> 0.098), DQ9 v2 0.297 -> 0.287, SM64DS 0.130 -> 0.121.
Console (one round, `cur` = 3ds-port 4b48cad, `f1` = this code): 2D per frame Solatorobo v3 24.7 -> 13.6 ms (objects 6.3,
backgrounds 3.8, blend 3.6), wait 11.2 -> 1.9; v4 25.0 -> 13.4, wait 10.2 -> 2.8; DQ9 v2 9.1 -> 8.5, wait 5.3 -> 4.9; SM64DS
unchanged (wait 2.9: the per-line synchronisation, not the amount of 2D work). Loops/s, default options: Solatorobo v3 9.31 -> 9.71
(+4 %), v4 7.64 -> 7.93 (+4 %), DQ9 v2 10.34 -> 10.32, SM64DS 21.23 -> 21.36. INFERENCE: with the wait mostly gone, Solatorobo is
now bound by the emulation thread and the GPU.

## 26. 2D worker lag (2026-12-14, `lag2d=N`, default 191)

Measured first: after design 25 SM64DS still waited 2.9 ms per frame for the 2D worker with little 2D work (3.8 ms per frame): the
line-by-line handshake (the worker may draw line L only between scanline 355 of L-1 and scanline 256 of L) costs a wait on every line.
Writes to 2D inputs during the visible lines are rare (PC counter over 300 frames, ARM9 interpreter: SM64DS 1.0 line per frame with a
2D register or palette write, DQ9 v2 2.7 lines with register writes, NSMB, B2 scene and Solatorobo v3 none; no VRAM or OAM writes in
the visible lines in any of them), so the worker can run behind the emulation and the emulation waits only when an input changes.

Design (`Gpu`, `thread2d=1`, NDS mode; GBA and `thread2d=2` keep their protocol):
- Line L is queued at scanline 256 of L, where the single-thread path draws it (`lagReq`), so a write before that point reaches line
  L and a later one line L+1, as with one thread. A first version queued at scanline 355 (the worker's old start): writes made after
  `waitLine(L)` then reached line L+1 instead of L (skiptests: 41 frames differed from one thread).
- The emulation waits at scanline 256 only when the worker is more than `lag2d` lines behind, or for line L itself when it is
  captured (display capture reads the drawn line). At line 192 it helps draw the remaining lines, then joins the worker.
- Barrier (`Gpu::sync2D`, all queued lines drawn) before every write to an input of the 2D drawing: `ioWrite9` for 0x4000000-0x400006F
  (not DISPSTAT/VCOUNT), 0x4001000-0x400107F (the range of the engine B skip's `noteIoB`), VRAMCNT and POWCNT; `writeFallback` for
  palette, OAM and VRAM. While the worker lags the ARM9 write maps hold no VRAM entries (`Memory::guardVram`, kept in
  `vramSaveA/B` and put back at line 192; a remap of the VRAM range is guarded again), so every VRAM write from the CPU, the JIT
  (it reloads the map entry and takes the slow path on null) or DMA reaches the barrier.
- Per-line inputs that the emulation advances every line are snapshots: the window V flags (`Gpu2D::winVLine`, read as `curWinV`)
  and the engine B skip stamp (`Gpu::lineStamp`, the `lineCount` of the line). The affine internal points are only advanced by the
  drawing, in line order per engine.
- Drawing is shared: per engine the next line (`lagNext`) and a busy flag (`lagBusy`); the worker and the waiting emulation thread
  (engine B first, as the line-by-line path where the emulation takes over engine B) draw any engine's next queued line, so each
  engine's lines stay in order and the two engines run in parallel. A first version let only the worker draw: NSMB dropped 8 %.
- Lag mode ends with the worker drawing its lines and stopping (`Gpu::stopWorkers`) before a state load, before GBA mode and when a
  TCM is mapped into the VRAM range (the guard would take its write entries; lag mode does not start while one is there); a state
  save waits for the queued lines (review 1 found the GBA hang, the TCM case and the narrower engine B range).

Verification: PC frame traces (the 19 sets of section 25) with lag 1, 2, 8 and 191 equal to the single-thread build, and with lag 0
equal to 3ds-port; the existing line-by-line threaded mode is not deterministic itself (jittests, spectests, NSMB boot, skiptests
differ between runs and from one thread). A mid-frame state save (frame 100, line 100) and load (frame 150, line 100) in the SM64DS
state: the saved files are identical and all frames equal to one thread.

Console (loops/s, mean of two rounds, default options otherwise; `base` = 3ds-port 3fff949):

| Scene | base | lag2d=0 | lag2d=32 | lag2d=191 |
|---|---|---|---|---|
| Super Mario 64 DS gameplay | 21.43 | 21.22 (-1.0 %) | 22.03 (+2.8 %) | 22.13 (+3.3 %) |
| Super Mario 64 DS level transition | 19.80 | 19.64 (-0.8 %) | 20.32 (+2.6 %) | 20.37 (+2.9 %) |
| New Super Mario Bros. | 34.19 | 34.21 (+0.1 %) | 35.83 (+4.8 %) | 35.69 (+4.4 %) |
| Pokemon Black 2 scene | 16.91 | 16.72 (-1.1 %) | 18.19 (+7.6 %) | 18.20 (+7.6 %) |
| Dragon Quest IX state v2 | 10.37 | 10.25 (-1.1 %) | 10.17 (-1.9 %) | 10.21 (-1.5 %) |
| Solatorobo state v3 | 10.03 | 9.78 (-2.5 %) | 9.94 (-0.9 %) | 9.94 (-0.9 %) |

- The code costs 1-1.5 % with lag off, also without PGO (`PGO=off`: SM64DS 20.44 -> 20.12, B2 16.28 -> 16.12, DQ9 v2 9.81 -> 9.70);
  the new members were moved to the ends of `Memory`, `Gpu` and `Gpu2D` (first placed between `writeMap9A` and `writeMap9B`) without
  a change. The added work is a few instructions per line and per non-mapped write; INFERENCE: code placement.
- DQ9 and Solatorobo are bound by the GPU and the emulation thread (section 25), so the lag gains nothing there and the cost above
  remains. A lag of the whole frame was 6 % slower in NSMB until the emulation helped at line 192 instead of waiting for the join.
- Default `lag2d=191` (up to the whole frame); `lag2d=0` restores the line-by-line handshake.

## 27. GX vertex transform: exact division through VFP, in-place clip transform (2026-12-14)

The emulation thread spends roughly 9 ms per frame on GX commands in DQ9 (measured with a
temporary per-command timer build; the timer itself costs about 0.27 µs per read, so earlier
estimates were too high). Two cheap parts of that cost are changed, without changing any timing:

- `transformVertices`: the three 64-bit integer divisions per vertex (`x`, `y`, `z`) go through
  `divTrunc`, which divides in double precision and then corrects the quotient by one with the
  integer remainder, so the result is exactly C's truncating `int64_t` division. When the double
  quotient is outside ±2^30, the integer division is used. `w*2` is the 32-bit product, as before
  (the 8980605 object sign-extends `w << 1`); it is 0 only for `w = -2^31`, where the former build
  called `__aeabi_ldivmod` with a zero divisor at run time. That branch keeps the same call: an
  empty `asm` hides the zero from the compiler, which would otherwise turn a division by a known
  zero into a trap at -O3. The new object has no `udf` in `transformVertices`.
- `addVertex`: the vertex is multiplied by the clip matrix in place, with `w = 4096` folded in as
  `m[12..15] * 4096`, instead of building a temporary vertex through `operator*`.

Verification:

- `divTrunc` against `/` on 40,000,000 random and edge-case inputs: 0 differences.
- `w = -2^31` cannot be compared on PC (both builds divide by zero); covered by the disassembly above.
- PC traces of 19 scenes: equal to the previous build with `THREAD2D=0` and with `THREAD2D=1 LAG2D=191`.

Console (fps, 2 rounds, 8980605 → this change):

| Scene | before | after |
|---|---|---|
| SM64 | 22.07 / 22.14 | 22.37 / 22.36 (+1.2%) |
| Transition | 20.37 / 20.33 | 20.55 / 20.77 (+1.5%) |
| NSMB | 35.55 / 35.71 | 35.56 / 35.57 (±0) |
| B2 | 18.20 / 18.12 | 18.21 / 18.22 (+0.3%) |
| DQ9 v2 | 10.17 / 10.16 | 10.23 / 10.24 (+0.7%) |
| Solatorobo v3 | 9.91 / 9.93 | 10.13 / 10.13 (+2.1%) |

## 28. Lazy divider/square root, GXFIFO word writes (2026-12-15)

A phase sampler (temporary build: a core-2 thread reads a phase byte set by the emulation thread
every 50 µs, and the ARM9 PC while it runs instructions) showed two I/O hot loops with `jit=0`:
B2 saves and restores the divider registers 0x4000280-0x40002BC (every write recomputed the
64-bit division), and Solatorobo and DQ9 send GX commands with `ldm r0!,{r2}; str r2,[r1]` to the
GXFIFO (each store went through the whole `ioWrite9` register switch).

- `DivSqrt`: a write to DIVCNT, DIVNUMER, DIVDENOM, SQRTCNT or SQRTPARAM sets `divDirty` or
  `sqrtDirty` instead of computing. The result is computed when DIVCNT (division-by-zero bit),
  DIV_RESULT, DIVREM_RESULT or SQRT_RESULT is read, and before `saveState`; `loadState` clears the
  flags (the saved results are already current). The results depend only on the current
  registers, so every read sees the same value as before. No other code reads the result fields.
- `writeFallback` (ARM9, I/O): a 32-bit write to 0x4000400-0x400043F calls
  `writeGxFifo(0xFFFFFFFF, value)` directly, outside GBA mode. Every word in that window is
  `writeGxFifo` with the full mask in the register switch, as in the DMA path of design 12q; it is
  neither a 2D register (no design 26 sync) nor an engine B register (no `noteIoB`).

Verification:

- PC traces of 19 scenes: equal to the previous build with `THREAD2D=0` and with `THREAD2D=1 LAG2D=191`.
- B2 state, save in the middle of a frame: the saved states are byte-identical; 300 frames after
  the save and 300 frames after loading it: 0 differences.

Console (fps, 2 rounds, b969367 → this change):

| Scene | before | after |
|---|---|---|
| SM64 | 22.29 / 22.23 | 22.32 / 22.33 (+0.3%) |
| Transition | 20.66 / 20.53 | 20.48 / 20.46 (−0.6%, noise range) |
| NSMB | 35.63 / 35.63 | 35.97 / 35.96 (+0.9%) |
| B2 | 18.15 / 18.19 | 18.36 / 18.40 (+1.2%) |
| DQ9 v2 | 10.20 / 10.12 | 10.32 / 10.32 (+1.6%) |
| Solatorobo v3 | 10.07 / 10.12 | 10.16 / 10.24 (+1.0%) |

## 29. Divider/square root word writes (2026-12-15)

After design 28 the B2 scene still sends every divider save/restore word through the `ioWrite9` register switch (6 % of the wall
time in `io9write`). `writeFallback` (ARM9, I/O, outside GBA mode) now passes a 32-bit write to a writable word of
0x4000280-0x40002BF straight to `DivSqrt`, with the masks the switch passes: DIVCNT and SQRTCNT (16-bit) get `0xFFFF` and the low
half (the switch has no register at +2), DIVNUMER/DIVDENOM/SQRTPARAM get the full mask. The result words and the words with no
register keep the switch path (unknown-write warning). The block is neither a 2D register (no design 26 sync) nor an engine B
register (no `noteIoB`).

A matching read path (word reads of the same block straight from `DivSqrt`) was measured and dropped: B2 +0.3 %, Solatorobo v3
-2.3 % / -3.3 % (10.23 / 10.22 -> 9.99 / 9.88; with the write path as well -2.1 %), a scene that barely reads the block; INFERENCE: code placement in `readFallback`.

Verification:

- PC traces of 19 scenes: equal to the previous build with `THREAD2D=0`, and with `THREAD2D=1` in the lag mode (lag 191) equal to
  the previous build and to one thread.
- B2 state, save in the middle of a frame: the saved states are byte-identical; 300 frames after the save and after the load: 0
  differences.

Correction to the trace runs of sections 26-28: the PC bench (`noods-bench/bench.cpp`) never set `Settings::lag2D`, whose core
default is 0, so its `THREAD2D=1 LAG2D=191` runs were the line-by-line threaded mode, not the lag mode. That mode is not
deterministic (section 26: jittests, spectests, NSMB boot, skiptests); ThreadSanitizer shows the cause (the ARM9 writes BG VRAM
through the write map while `drawThreaded` reads it). A copy of the bench that sets `lag2D` from `LAG2D`
(`keep/mkbench_lag.sh`, measurement only) gives the lag-mode traces above; design 28 there is also equal to one thread in all 19.

Console (fps, 2 rounds, design 28 → this change):

| Scene | before | after |
|---|---|---|
| SM64 | 22.27 / 22.26 | 22.36 / 22.31 (+0.3%) |
| Transition | 20.41 / 20.41 | 19.64 / 20.59 (round 1 outlier; round 2 +0.9%) |
| NSMB | 35.84 / 35.86 | 34.69 / 35.94 (round 1 outlier; round 2 +0.2%) |
| B2 | 18.37 / 18.41 | 18.60 / 18.54 (+1.0%) |
| DQ9 v2 | 10.29 / 10.33 | 10.33 / 10.31 (±0) |
| Solatorobo v3 | 10.23 / 10.22 | 10.25 / 10.22 (±0) |

## 30. Speculative frame built on core 2 (2026-12-15)

The phase sampler (scratch measurement build, not merged) put `Gpu3DRenderer::speculate` -> pica3d `renderFrame` at 4.4 % (SM64),
3.2 % (DQ9) and 6.7 % (Solatorobo) of the wall time, almost all of it the build (3.5-4.7 ms per 3D frame: polygon conversion,
texture hashing and decoding, vertex/texture buffers); the GPU submission is 0.25-2.8 ms. The speculative frame's build now runs
on a worker on the 2D core (`Settings::thread2DCore`, priority 0x2E, above the 2D worker's 0x2F); the GPU commands stay on the
emulation thread.

- `renderFrame` is split into `buildFrame` (everything up to the vertex/texture buffer flush; statistics into a given
  `Pica3DStats`, its outputs in a struct) and `submitFrame` (the rest from `C3D_FrameBegin`). The synchronous path calls both.
  `buildFrame` issues no GPU command and does not touch the citro3d context; the calls it keeps are texture allocation and
  setup (`C3D_TexInit`, `C3D_TexSetFilter`, `C3D_TexFlush` in `decode`, `C3D_TexFlush` of the toon texture), `FogLut_FromArray`
  and `GSPGPU_FlushDataCache`. `edgeInit` (render targets) moved out of it into `renderFrame` and `speculate`.
- `speculate` (when `asyncReady`: `build3d=1`, the default; no `texscale`, no full dump, a 2D core configured) copies the frame,
  records the VRAM generation, hands the frame to the worker and returns the id at once. `edgeInit` stays on the emulation thread.
- The built frame is submitted from the emulation thread by the backend's new `poll` hook: once per scanline (`Gpu::scanline355`)
  and in every iteration of `Gpu::waitLag` (the emulation thread drawing or waiting for the lagging 2D worker; without this the
  submission waited 9 ms on average in DQ9, which ran 7 % slower than design 29). `commit` waits for the build and submits if
  `poll` has not; `cancel` waits for it and drains the queue only if it was submitted.
- Texture memory: texture/palette slots change only through VRAMCNT (design 12c P4), which bumps `vramGen`. If the generation
  changed during a cancelled speculation, the texture cache entries the build touched are marked `stale` and decoded again at the
  next use (the hash alone would not see a decode taken from the other mapping).
- What the worker writes: the texture cache and its byte count, `frameCounter`, the vertex/texture buffers, the toon texture, the
  fog table, `batches`, the build outputs and `curSt` (its own statistics, `buildSt`). While it builds, the emulation thread enters
  pica3d only through `poll` (a non-blocking check; the submission follows the build), `commit`/`cancel` (they wait for the worker
  first) and the frontend calls between `runCore` calls (`drawHiRes`, `image`, `overlay`, the per-second statistics and
  `Pica3D::debug`/`stage`), which use the image copies, the display state and `Pica3D::stats`, not the build state. The build
  reads `Pica3D::debug` through a copy taken in `renderFrame`/`speculate` (the frontend rewrites the word every loop). `finishFrame`
  and texture eviction do not overlap a build (a speculation needs `backendPending == 0`); a state load cancels first.
- `Pica3D::stage` (read by the watchdog) is written by the build only on the synchronous path.
- At exit `Pica3D::quiesce` waits for a build still running before `C2D_Fini` and `C3D_Fini`.
- The linear heap of libctru has no lock: the display state (`initDisplay`, lazy in `drawHiRes` before) is allocated in `init`,
  and every runtime pica3d heap call (texture allocation in `decode` and for the `texscale` copies, eviction, `edgeInit`,
  `lowInit`, the edge AA buffer, `initDisplay`) holds one `LightLock`.
- The worker reads the texture/palette slot tables and VRAM through `Gpu3DRenderer::getTexture`/`getPalette`/`readTexture`
  without synchronisation against `Memory::updateVram`. A VRAMCNT write during the build bumps `vramGen` first; such a
  speculation is cancelled by the existing validation, and the entries it decoded are marked stale (the texture memory bullet above), so a torn read
  never reaches a committed frame.
- `build3d=0` keeps the synchronous build; a PGO instrumented build (`noodsPgoDump`) also uses it.

Measured on the console (DQ9 v2, same binary, `build3d=0` / `1`): 10.2 / 10.2 loops/s. DQ9 is bound by the GPU itself (39-62 ms
from the submission to `finishFrame` including the wait), which this change does not shorten. SM64 22.0 / 22.8 in the same run.

Verification:

- PC traces of 19 scenes: equal to the previous build (the PC bench has no backend; `pollSpec` returns at once).
- Console `trace=1` (frame CRCs including the 3D image CRC, CPU state per fetched frame) against design 29: SM64 297 3D frames,
  transition 271, NSMB 526, B2 278, DQ9 v2 216, Solatorobo v3 212 / v4 182: 0 differences. All speculations commit in these scenes.

Console (fps, 2 rounds, design 29 → this change):

| Scene | before | after |
|---|---|---|
| SM64 | 22.30 / 22.30 | 24.44 / 24.43 (+9.6%) |
| Transition | 20.35 / 20.36 | 22.18 / 22.09 (+8.7%) |
| NSMB | 35.85 / 35.85 | 35.90 / 35.85 (±0) |
| B2 | 18.59 / 18.57 | 18.74 / 18.72 (+0.8%) |
| DQ9 v2 | 10.29 / 10.28 | 10.27 / 10.27 (-0.1%) |
| Solatorobo v3 | 10.20 / 10.20 | 10.51 / 10.49 (+2.9%) |

Earlier builds of this change measured between +8.9 % and +10.3 % (SM64) and +2.8 % to +3.6 % (Solatorobo); the spread is not
attributed.

## 31. Late finish of the 3D frame with a lagging 2D worker (2026-12-16)

DQ9 v2 is bound by the GPU: the frame submitted at scanline 215 was finished (`finishBackend`, `C3D_FrameBegin` waits for the GPU)
at scanline 263, before line 0, on the emulation thread; the wait was 13-15 ms per 3D frame (`p3ddebug` with fog or edge marking off:
0.6-2.6 ms, 11.2-11.4 loops/s). With a lagging 2D worker (design 26) the 3D lines are read only when the worker composes them, so
the emulation thread now finishes the frame once the GPU has run it, overlapping the wait with the emulation of the next lines.

- The backend gets an optional `gpuDone` hook (pica3d: `C3D_FrameBegin(C3D_FRAME_NONBLOCK)`; on success an empty frame is closed at
  once, so `finishFrame`'s `C3D_FrameBegin` does not wait). Without it (PC, `late3d=0` in options.txt) nothing changes.
- At scanline 263 the 2D worker is started first; then `deferFinish` sets `finishLate` instead of calling `finishBackend` when a frame
  is pending, the backend has `gpuDone` and lag mode is on.
- `pollSpec` (each scanline and each `waitLag` iteration, emulation thread) finishes the frame once `gpuDone` reports it.
- The emulation thread also finishes it (blocking) when it needs it: `getLine` on the emulation thread (lines it draws itself, display
  capture), and at scanline 192 before `waitLag(191)`. `runCore` also returns at CPU halts and wakes, so a late frame can be pending
  between those calls; but the frame is queued in the 192 handler after the finish, and the frontend's image draw, state save/load and
  exit happen only once it has fetched a frame, so they see a finished frame.
- The 2D worker never calls the backend: its `getLine` spins (`yield`) until the emulation thread has finished the frame. The
  emulation thread cannot wait for the worker without polling: `waitLag` (also from `sync2D`, `stopWorkers`) calls `pollSpec`, and
  the GPU finishes the frame on its own, so the spin always ends.
- A speculation (design 12c) needs `backendPending == 0`. A halt during a late frame is marked (`specDeferred`, as at VCOUNT >= 192,
  12d Q2) and runs when the late frame is finished (`finishLateNow(true)`, on every finish path of a late frame: `pollSpec`,
  `getLine` on the emulation thread, scanline 192); the deferred call at 263 keeps the mark while the frame is pending.

Verification:

- Console `trace=1` against design 29 (SM64, transition, NSMB, B2, DQ9 v2; Solatorobo v3/v4 as well, excluded states since
  2026-12-15): 0 differences, including the 3D image CRCs.
- PC: no backend `gpuDone`, the path is not taken.

Console (loops/s, 2 rounds, same binary `late3d=0` / `1`):

| Scene | late3d=0 | late3d=1 |
|---|---|---|
| SM64 | 24.32 / 24.25 | 24.26 / 24.23 (-0.2%) |
| Transition | 22.09 / 22.04 | 22.04 / 22.00 (-0.2%) |
| NSMB | 35.88 / 35.56 | 35.76 / 35.72 (+0.1%) |
| B2 | 18.65 / 18.62 | 18.72 / 18.66 (+0.3%) |
| DQ9 v2 | 10.32 / 10.31 | 11.22 / 11.23 (+8.8%) |

DQ9 v2 GPU wait per 3D frame: 13.35 / 12.79 ms (late3d=0) → 0.60 / 0.60 ms.

Follow-up (review notes): `Gpu::stopWorkers` (state load, GBA mode, a TCM moved into VRAM) finishes a late frame after the join,
before lag mode ends (`sync2D` polls only while lines are outstanding, and a late frame needs lag mode); `Core::enterGbaMode` now
cancels the speculative frame after `stopWorkers`, whose late finish may start one (state load already used this order). Console
traces: equal to design 29 in 7 scenes.

## 32. Frame queue without a copy for the 3DS frontend (2026-12-16)

A phase sampler with sub-phases of `Gpu::scanline355` (scratch measurement build, not merged) put the V-blank copy of the two 2D
framebuffers into the frame queue (2 x 192 KB `memcpy` per frame) at 2.0-3.4 % of the wall time in every scene. The 3DS frontend
fetches the frame (`getFrameNative`, or `getFrame` without the 3D backend) on the emulation thread right after the `runCore` call that
queued it, and the 2D framebuffers are written only by `drawScanline`/`drawGbaScanline`, i.e. not between the V-blank at 192 and
scanline 263.

- `Gpu::inlineFetch` (set by the 3DS frontend after creating the core; other frontends fetch from another thread and keep the copy):
  with the LCDs on, the frame queued at 192 has no buffer of its own; `borrowTop` names the engine of the first half and the halves
  are read from `gpu2D[borrowTop]` and `gpu2D[!borrowTop]`.
- `Gpu::materialize` copies every queued borrowed frame into a (recycled, design 12o) buffer: at scanline 263 before the next frame is
  drawn, on entering GBA mode (its scanlines draw into the same framebuffers), on a state load (the loaded `vCount` or GBA mode may
  draw before the fetch) and at the start of `getFrame`. A frame fetched in time by `getFrameNative` (the 3D backend's path) is never
  copied; `getFrame` (3DS without the backend) still copies every frame, as before.
- `getFrameNative` reads a borrowed half from its engine (the comparison with the previous frame and the conversion are unchanged)
  and recycles only a buffer of its own. The draw-version keys (design 12o) are computed at 192 as before.
- The queue is shared with the frontend under the existing mutex (the 3DS frontend
  uses it from the emulation thread only).

Verification: console `trace=1` (the CRCs of the fetched frames and the 3D images) against design 29 in 7 scenes: 0 differences.
PC: the bench frontend does not set `inlineFetch`.

Console (loops/s, 2 rounds, 3ds-port 6827995 → this change):

| Scene | before | after |
|---|---|---|
| SM64 | 24.31 / 24.35 | 25.77 / 25.76 (+5.9%) |
| Transition | 22.30 / 22.36 | 23.81 / 23.91 (+6.9%) |
| NSMB | 35.66 / 35.67 | 37.70 / 37.71 (+5.7%) |
| B2 | 18.70 / 18.69 | 19.55 / 19.55 (+4.6%) |
| DQ9 v2 | 11.22 / 11.21 | 11.44 / 11.44 (+2.0%) |

The gain is larger than the sampled share of the copy; the copy also evicted 384 KB of the shared L2 cache each frame (not measured).

## 33. Native samples of the 3D frame converted per line on use (2026-12-16)

`finishFrame` converted the 256 x 192 native samples of the 512 x 384 linear copy into the renderer's buffer (`out`, word
(2y) * 512 + 2x) on the emulation thread: 2.4-2.6 ms per 3D frame. With a lagging 2D worker (design 26) the 3D lines are read by
the worker, so the conversion now happens per line where the line is read.

- Backend hook `convertLine(out, line)` (optional). With it `finishFrame` waits for the GPU, invalidates the copy and converts
  nothing; `Gpu3DRenderer::getLine` calls `convertRow(line)` first. Per native line an atomic state (0 not converted, 1 being
  converted, 2 converted): the first reader converts, a concurrent reader waits. `finishBackend` resets the states before it clears
  `backendPending` (a reader of the new frame waits for that in `getLine`; the readers of the previous frame are done: the 2D
  workers are joined at scanline 192 and the frame is finished at 263 or later). A due native dump converts every line first.
- pica3d keeps two linear copies (`lin`, `lin2`, 1 MB each). A frame is transferred into the one the finished frame (`readLin`) does
  not use, so a speculative frame submitted while the lines of the finished frame are still being read (design 12c/30) does not
  overwrite them; at most one frame is pending, so two copies suffice. `finishFrame` makes the copy it finished `readLin`.
- The thread converting may run on another core than the one that invalidated the copy at the finish (the 2D worker on core 2): each
  core invalidates the copy once per finished frame (`svcInvalidateProcessDataCache`, per processor id) before it converts a line.
- `lazy3d=0` in options.txt, a full diagnostic dump (`dump3d` full modes) and a failed allocation of `lin2` keep the conversion in
  `finishFrame`. The `convert`
  figure of the per-second pica3d line is 0 with the per-line conversion.

Verification: console `trace=1` against design 29 in 7 scenes: 0 differences (fetched frames and 3D image CRCs). PC: no backend.

Console (loops/s, 2 rounds, same binary `lazy3d=0` / `1`):

| Scene | lazy3d=0 | lazy3d=1 |
|---|---|---|
| SM64 | 26.03 / 26.06 | 26.05 / 26.03 (±0) |
| Transition | 24.21 / 24.24 | 24.37 / 24.48 (+0.8%) |
| NSMB | 38.20 / 38.21 | 38.16 / 38.15 (-0.1%) |
| B2 | 19.81 / 19.77 | 21.13 / 21.09 (+6.7%) |
| DQ9 v2 | 11.62 / 11.63 | 11.77 / 11.76 (+1.2%) |

SM64 does not gain (not attributed; its 2D worker may be the limit once the conversion moves there).

## 34. Log lines buffered in the main loop of the 3DS frontend (2026-12-17)

Untimed parts of the 3DS frontend loop (measurement build, timers between the timed phases) showed 3.2-5.9 ms per loop between the
upload of the frame and the draw. The cause was `logf` in `src/ui/ctr/main_3ds.cpp`: it flushed `sdmc:/noods/log.txt` after every
line, and the per-second statistics write about 20 lines, so about 20 SD writes per second were spent on the emulation thread.

- `logf` flushes only while `g_logSync` (volatile) is set. It is set during start-up, cleared before the watchdog thread is created
  just before the main loop, set again for the ZL/ZR (`stateat`/`loadat`) state save and load windows, where the watchdog is paused
  (their step and result lines reach the card at once), and set again after the loop (teardown, PGO dump with the watchdog paused).
- The log file gets a 16 KB fully buffered stream (`setvbuf`), so one second of statistics fits into one write.
- In the main loop the existing `fflush` at the top of every loop writes the buffered lines once (a no-op when nothing was logged);
  the watchdog's own flush and close, the start-up state-load trace and the other explicit flushes are unchanged.
- Trade-off: on a crash inside one loop the log lines of that loop can be lost (at most one loop; on a hang the watchdog flushes
  them). The JIT self-tests at start-up write with `fprintf` directly, so a crash inside them can lose up to 16 KB of results (it
  was the default stream buffer before).

Verification: console `trace=1` against design 29 in 7 scenes: 0 differences (fetched frames and 3D image CRCs).

Console (loops/s, 2 rounds, design 33 binary vs design 34):

| Scene | design 33 | design 34 |
|---|---|---|
| SM64 | 26.08 / 26.01 | 28.01 / 27.98 (+7.5%) |
| Transition | 24.22 / 24.20 | 26.38 / 26.44 (+9.1%) |
| NSMB | 38.13 / 38.11 | 40.86 / 40.77 (+7.1%) |
| B2 | 21.00 / 21.03 | 22.61 / 22.67 (+7.7%) |
| DQ9 v2 | 11.77 / 11.76 | 13.04 / 13.04 (+10.8%) |

## 36. Hot code placed first in the 3DS link (2026-12-17)

Section 35 is the rejected BG experiment on `work/bg` (not merged); the number is kept so the two documents do not clash.

ARM11 performance counters on core 0 (the emulation thread, `pmu=N`, 3ds-port at design 34), per loop:

| | B2 | DQ9 v2 |
|---|---|---|
| cycles | 33.8 M | 59.3 M |
| instructions (IPC) | 16.3 M (0.48) | 32.2 M (0.54) |
| instruction buffer stall | 6.0 M (18%) | 6.2 M (10%) |
| data dependency stall | 7.6 M (22%) | 13.8 M (23%) |
| branches / mispredicted | 2.35 M / 0.13 M (5.5%) | 4.27 M / 0.25 M (5.8%) |
| instruction cache misses | 0.310 M | 0.318 M |
| data cache read misses | 0.080 M | 0.087 M |
| data micro TLB / main TLB misses | 0.29 M / 0.001 M | 0.49 M / 0.001 M |

Data cache and TLB misses are negligible; mispredicts cost about 3%. Data dependency stalls (load-use in the interpreter) are inherent
to interpreting. The instruction fetch stalls follow the instruction cache misses, and the link spread the hot code: with
`-ffunction-sections` and `-fprofile-use` GCC puts the functions the profile marks hot into `.text.hot.*`, but devkitARM's
`3dsx.ld` takes `*(.text) *(.text.*)` per object, so the linked hot functions (270, 207,524 bytes) lay interleaved with the other linked code (1,994 functions,
1,143,488 bytes; sizes of the linked `.text.hot.*` and other `.text.*` input sections in the link map, without the sections
`--gc-sections` discards).

- `Makefile.ctr` generates `$(BUILD)/ld/3dsx.ld` from `$(DEVKITARM)/arm-none-eabi/lib/3dsx.ld` with `*(.text.hot .text.hot.*)`
  inserted before `*(.text)`, and links with `-B$(TOPDIR)/$(BUILD)/ld/` so `3dsx.specs` finds it first. No devkitARM file is copied
  into the repository; the build fails if the `*(.text)` line is missing from a future devkitARM script. The ELF depends on the
  generated script. Hot code now lies in one range directly after `.crt0`/`.init`: the first hot function starts at 0x1000ac, the last at 0x131144.
- `PGO=off` and `PGO=gen` emit no `.text.hot`, so their layout is unchanged.

Effect, core 0 per loop: instruction cache misses B2 0.310 -> 0.282 M (-9%), DQ9 v2 0.318 -> 0.261 M (-18%); instruction buffer
stalls B2 5.98 -> 5.51 M, DQ9 v2 6.21 -> 4.85 M.

Console (loops/s, 2 rounds, design 34 binary vs design 36):

| Scene | design 34 | design 36 |
|---|---|---|
| SM64 | 28.11 / 28.09 | 28.67 / 28.66 (+2.0%) |
| Transition | 27.17 / 27.00 | 26.96 / 26.98 (-0.4%) |
| NSMB | 40.50 / 40.61 | 40.27 / 40.26 (-0.7%) |
| B2 | 22.74 / 22.73 | 22.95 / 22.94 (+0.9%) |
| DQ9 v2 | 12.91 / 12.90 | 13.26 / 13.26 (+2.7%) |

Verification: the build is byte-identical to the measured one; console `trace=1` against design 29 in 5 scenes (SM64, transition,
NSMB, B2, DQ9 v2): 0 differences.

The slowest scene gains most; NSMB and the transition lose under 1% (the layout moves their mix of hot and cold code too).

## 37. Interpreter run loops keep the time in locals (2026-12-18)

Where the emulation thread spends its time with `jit=0` (the 3DS default), measured on the console with a phase sampler on core 2
(50 µs; measurement branch `scratch/ph0`, not merged), percent of samples:

| Scene | ARM9 | ARM7 | memory fallback | GX | scanline tasks | getFrame | frontend |
|---|---|---|---|---|---|---|---|
| SM64 | 43 | 14 | 4 | 10-12 | 9 | 5 | 6 |
| NSMB | 23 | 15 | 2 | 0 | 27 | 18 | 11 |
| B2 | 61-65 | 10 | 7.7 | 1 | 3.5 | 2 | 6-9 |
| DQ9 v2 | 61-66 | 4 | 4.5 | 7-9 | 5-6 | 2.5 | 6-10 |

Instructions per loop (ARM9 / ARM7): SM64 87K / 28K, NSMB 32K / 21K, B2 135K / 21K, DQ9 v2 329K / 17K. One interpreted instruction
costs 160-270 ns (about 130-220 ARM11 cycles at IPC about 0.5). The memory fallback (I/O registers) is dominated by work that has to
be done: GXFIFO writes in DQ9 v2 (about 3,400 per frame), the divider and square root registers in B2 (about 500 each per frame).

Most of the per-instruction cost is inherent to the interpreter (pipeline refill, the handler, the condition and cycle accounting);
the pipeline buffer has to stay for self-modifying code. What the run loops could drop is memory traffic: `runCoreSingle` loaded and
stored `arm.cycles` and `core.globalCycles` per instruction, `runCoreNds` loaded `core.globalCycles` several times per step.

- `runCoreSingle` keeps the CPU's position and the global time in locals. The global time is still stored once per instruction,
  because handlers read it (scheduling); none writes it. The position is stored after the loop: `halt()` sets it, but the loop
  overwrote that value before as well.
- `runCoreNds` keeps the global time in a local and stores it when it changes. The CPU positions stay in memory, because an
  instruction of one CPU can wake the other (`unhalt()` sets its position to 0).

Console (loops/s, 2 rounds, 3ds-port at design 36 vs design 37, PGO):

| Scene | design 36 | design 37 |
|---|---|---|
| SM64 | 28.08 / 27.14 | 27.36 / 27.36 (-0.9%) |
| Transition | 27.07 / 25.88 | 27.37 / 26.25 (+1.3%) |
| NSMB | 40.54 / 39.25 | 40.89 / 39.49 (+0.7%) |
| B2 | 22.85 / 22.87 | 23.07 / 23.07 (+0.9%) |
| DQ9 v2 | 13.12 / 12.73 | 13.48 / 13.36 (+3.8%) |

A first `PGO=off` prototype with only the `runCoreSingle` change gained +0.6% to +2.4% in all 5 scenes against `PGO=off` at
design 36. SM64's design 36 rounds differ by 3.4%, so its -0.9% is within the noise.

Verification: PC traces of 17 scene sets (600 frames each) are identical to design 36; console `trace=1` against design 29 in 5 scenes
(SM64, transition, NSMB, B2, DQ9 v2): 0 differences.

The gain is small, as expected: the loops were a minor part of the per-instruction cost. Larger gains need a JIT tuned for the
ARM11 (M2d, on hold) or a restructured interpreter.

## 38. 3D mask of the GPU merge converted by tiles, only when it changed (2026-12-20)

Background: the JIT (docs/JIT_M3_DESIGN.md section 9 on branch `work/m3`, not merged) and a prototype ARM9 fetch without the pipeline words (`scratch/fx`, +0.7 to
+0.8% in B2/DQ9, below its +3% bar) did not speed up the CPU part; `-O2`/`-Os` instead of `-O3` (hot code 207 -> 155/111 KB) was
slower in all scenes (`scratch/o2`, -1.3 to -4.3%). The frontend timers (`scratch/fe`) showed that most of "draw+vsync" (B2 1.9 ms
per loop) was neither `C2D_Prepare`, `C3D_FrameBegin`, the text nor `C3D_FrameEnd`: it was `Pica3D::drawHiRes` converting the
native 3D mask (256 x 192 bytes) into the Morton-ordered A8 texture pixel by pixel, every drawn loop.

- `src/ui/ctr/mask_morton.h`: `MaskMorton::convert` walks the 8 x 8 tiles with a compile-time table of the 64 source offsets of
  a tile in Morton order (no per-pixel index arithmetic). The output is byte-identical to the old loop (rows 192..255 untouched).
- `drawHiRes` keeps a copy of the native mask last converted; when the new mask is equal (`memcmp`, 48 KB) the texture already
  holds exactly that conversion, so the conversion and its cache flush are skipped.
- The emulation is unchanged; only the CPU work of the display path changes, and the texture contents are the same.

Test: `tools/masktest` (host): `convert` against the old loop for 200 masks (all zero, all one, ramps, sparse, random; rows
192..255 checked untouched) and a negative check (one changed source byte changes the output): PASS. A mutation that swaps x and
y in the offset table fails 198 of 200 cases.

Console (loops/s, 2 rounds, 3ds-port at design 37 vs design 38, PGO):

| Scene | design 37 | design 38 |
|---|---|---|
| SM64 | 28.06 / 28.06 | 28.76 / 28.85 (+2.7%) |
| Transition | 27.04 / 26.66 | 28.05 / 27.95 (+4.3%) |
| NSMB | 40.54 / 40.66 | 40.99 / 40.80 (+0.7%) |
| B2 | 22.87 / 22.89 | 23.68 / 23.67 (+3.5%) |
| DQ9 v2 | 13.07 / 13.10 | 13.44 / 13.44 (+2.7%) |

draw+vsync per loop: SM64 1.22 -> 0.66 ms, transition 1.87 -> 0.98, B2 1.87 -> 0.70, DQ9 v2 1.26 -> 0.62; NSMB (no merged 3D)
unchanged at 0.99.

## 39. Screen uploads queued inside the display frame (2026-12-20)

Background: after design 38, NSMB (no merged 3D) still spent 1.23 ms per loop in "hash+upload" and 0.99 ms in "draw+vsync".
The hash (`quickHash`) is statistics only and cheap; the cost was the two `C3D_SyncDisplayTransfer` calls of the screen uploads,
made outside a citro3d frame. Outside a frame citro3d waits for the whole GPU queue to drain and then for the transfer itself
(`C3Di_SafeDisplayTransfer`); inside a frame it splits the command list and queues the transfer without waiting.

- `src/ui/ctr/main_3ds.cpp`: the upload branch flushes the data cache of each changed half and only records the halves
  (`pendingUpload`); right after `C3D_FrameBegin` of the same loop the transfers are queued ahead of the draw. The transfer
  flags are one constant (`kUploadFlags`).
- The byte-swapped upload copy (`frameLin`) has two buffers used in turn, switched after each loop that queued an upload, so
  `getFrameNative` never writes a buffer whose transfer may still be queued: the buffer it writes was last transferred before
  the `C3D_FrameBegin` (blocking) of the last uploading loop, which waited for the GPU queue. `getFrameNative` decides "changed"
  against its own copy of the previous raw frame (`fetchPrev`), not against the buffer, and a changed half is written in full,
  so alternating buffers cannot upload a stale half. If the second buffer cannot be allocated the uploads stay synchronous.
- The emulation is unchanged; only the order and the waiting of the GPU work of the display path change.

Console (loops/s, 2 rounds, 3ds-port at design 38 vs design 39, PGO, same session):

| Scene | design 38 | design 39 |
|---|---|---|
| SM64 | 28.76 / 28.79 | 29.17 / 29.07 (+1.2%) |
| Transition | 28.06 / 28.04 | 27.73 / 27.68 (-1.2%, noise, see below) |
| NSMB | 40.82 / 40.56 | 41.56 / 41.72 (+2.3%) |
| B2 | 23.70 / 23.71 | 23.74 / 23.75 (+0.2%) |
| DQ9 v2 | 13.44 / 13.44 | 13.49 / 13.50 (+0.4%) |

NSMB per loop: hash+upload 1.23 -> 0.55 ms, draw+vsync 0.99 -> 0.30 ms; draw+vsync also SM64 0.67 -> 0.31, transition
0.98 -> 0.49, DQ9 v2 0.66 -> 0.30. The transition result is within that scene's run-to-run spread: a later session ran the
design 39 binary four more times (two labels, two rounds) and measured 27.76, 28.26, 28.28 and 28.25.

Display check: the top-screen captures taken halfway through each run (cc3dsfs) differ between design 38 and design 39 by a
mean absolute grey level of 0.0 to 1.9 (animation timing; the transition run 1 pair is identical). The bottom screen is not
captured.

## 40. Sound output through the DSP (2026-12-21)

Background: the 3DS frontend ran with `Settings::emulateAudio = 0`, so no channel ever started and nothing was played. The
upstream SPU (`Spu::runSample`, every 1024 cycles, 32768 Hz) mixes on the emulation thread and its sound capture writes the
mixer output into RAM, where the game reads it: with capture writes suppressed the CPU state diverges on the PC in 12 of 43
runs (Yoshi, NSMB, the Mario Kart states, the NSMB and SM64 states). An exact implementation therefore keeps the mixing on the
emulation thread; only the playback moves elsewhere.

- `src/ui/ctr/main_3ds.cpp`: options.txt `audio=1` sets `Settings::emulateAudio` (default 0: unchanged behaviour and speed).
  When the DSP starts (`ndspInit`, needs `sdmc:/3ds/dspfirm.cdc`) a thread on core 1 (`APT_SetAppCpuTimeLimit(30)`; core 0
  if that fails or `thread2d=2` uses core 1; the log names the core used) takes 1024-sample blocks with `Spu::getSamples` and queues them on DSP channel 0
  (stereo PCM16, 32768 Hz, four wave buffers). Without the DSP firmware the sound is emulated and not played.
- `getSamples` waits up to 1/60 s; when the emulation is slower than real time it times out and returns a filler (the last
  sample repeated). options.txt `audiosync=N` chooses what a slow emulation sounds like: 0 plays the fillers (original pitch,
  silent gaps), 1 drops them and sets the playback rate to the smoothed arrival rate of real blocks (no gaps, lower pitch;
  10 % faster while two or more blocks wait), 2 replaces a filler by the last real block (no gaps, original pitch, stutter).
  Mode 2 fades the step at the joins of a replayed block (into it and into the next real block) out over 64 samples;
  consecutive blocks of the emulation join and are queued unchanged. A filler is a block that `getSamples` returned after
  1/70 s or more (its timeout is 1/60 s) with equal samples at 0, 1/4, 1/2 and the end.
- `src/core/io/spu.cpp`: the channel loop of `runSample` visits only the enabled channels (`__builtin_ctz`; the loop clears at
  most the bit of the current channel) and mixes in 32-bit arithmetic: `(data << 7) * mul / 128` is `data * mul` exactly,
  a channel value stays below 2^27 and the mixer below 2^31; only the pan product (34 bits) uses a 64-bit multiply, with
  `(x / 128) >> 3` (division rounded toward zero) computed as `(x + (x < 0 ? 127 : 0)) >> 10`.
- `audio=1` starts the playback after the `jittest` self-test exit, which deletes the core.
- A state saved with `audio=0` has no running channels; games that play through the capture path (NSMB, SM64) stay silent
  after loading it until they start new sounds, which a fresh boot or a state saved with `audio=1` does.

Verification (PC, `keep/eq`): upstream 4cb1439 and this branch, `AUDIO=1 PCMHASH=1`, 43 runs of 600 frames (16 games and
the test ROMs, 26 states): CPU trace and the hash of the mixed samples identical in 43 of 43, before and after the
`runSample` change.

Console (loops/s, same binary `audio=0` vs `audio=1`, 2 rounds, before the `runSample` change):

| Scene | audio=0 | audio=1 |
|---|---|---|
| SM64 | 29.02 / 29.70 | 27.93 / 27.95 (-4.8%) |
| Transition | 28.24 / 28.10 | 26.36 / 26.04 (-7.0%) |
| NSMB | 42.24 / 41.74 | 39.19 / 39.48 (-6.3%) |
| B2 | 23.75 / 23.72 | 20.10 / 20.12 (-15.3%) |
| DQ9 v2 | 13.62 / 13.63 | 12.22 / 12.20 (-10.4%) |

Where the cost is (PC gprof, B2 scene): emulated instructions +9 % (the game's ARM7 sound driver works on running channels,
and the ARM9 and ARM7 run together longer: `runCoreNds` loops +54 %), `runSample` about a third. Console PMU, B2, per loop:
cycles 32.3 M -> 38.9 M, instructions 15.3 M -> 18.3 M. The emulated driver work is part of an exact emulation and stays.

`runSample` change on the console (`audio=1`, loops/s, 2 rounds, same session): B2 19.50 / 19.48 -> 19.80 / 19.81 (+1.6%),
transition 30.33 / 30.39 -> 30.83 / 30.80 (+1.5%), SM64 27.50 / 27.53 -> 27.63 / 27.61 (+0.4%).

`audiosync` on the console (NSMB from boot, 17.6 loops/s, about 29 % of real time; log seconds 10, 20, 30): all modes start
on core 1 and exit cleanly. Mode 0 and 2: 32-34 blocks per second, 23-28 of them fillers. Mode 1: playback rate 8192-10034 Hz.
