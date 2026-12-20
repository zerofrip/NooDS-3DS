/*
    Copyright 2026 NooDS-3DS contributors

    This file is part of NooDS.

    NooDS is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    NooDS is distributed in the hope that it will be useful, but
    WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
    General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with NooDS. If not, see <https://www.gnu.org/licenses/>.
*/


// PICA200 backend of the DS 3D renderer, milestone M3a (docs/PICA3D_M3_DESIGN.md): geometry, vertex colours, depth, the opaque
// and translucent passes with the stencil rule, alpha discard, the 512 x 384 render, the transfer and the native samples.
// Textures (M3b), toon/highlight, shadow polygons (M3c, design 14), fog (design 16); edge marking is not drawn yet; each is counted.

#include <3ds.h>
#include <citro3d.h>
#include <algorithm>
#include <cstring>
#include <unordered_map>
#include "pica3d.h"
#include "xbrz/xbrz.h"
#include "mask_morton.h"
#include <deque>
#include <vector>
#include <new>
#include "../../core/settings.h"
#include "pica3d_shbin.h"
#include "display3d_shbin.h"
#include "pica3dtc0_shbin.h"
#include "pica3dee_shbin.h"
#include "pica3dedge_shbin.h"
#include "../../core/gpu/gpu_3d.h"

Pica3DStats Pica3D::stats;
int Pica3D::debug = 0;
int Pica3D::texScale = 0;
int Pica3D::edgeLow = 1;   // design 24, default on since 2026-12-13 (owner); edgelo=0: the 512 x 384 edge marking
int Pica3D::texScaleBudgetUs = 3000;
volatile int Pica3D::stage = 0;
int Pica3D::asyncBuild = 1;   // design 30: options.txt build3d=0 builds a speculative frame on the emulation thread
int Pica3D::lateFinish = 1;   // design 31: options.txt late3d=0 finishes every frame at the end of the DS frame
int Pica3D::lazyConvert = 1;   // design 33: options.txt lazy3d=0 converts the native samples in finishFrame
extern "C" void noodsPgoDump(void) __attribute__((weak));
// Design 30: libctru's linear (and VRAM) heap has no lock, and the build worker allocates textures (decode). Every pica3d heap call
// that can run while the emulation thread or the worker may be in another one holds this lock (initDisplay runs in init)
static LightLock heapLock;
static int bDebug = 0;   // design 30: Pica3D::debug as of the frame's renderFrame/speculate, read by the build
struct HeapGuard { HeapGuard() { LightLock_Lock(&heapLock); } ~HeapGuard() { LightLock_Unlock(&heapLock); } };

namespace {
    // CHOICE (console GPU hangs with one interleaved 40-byte buffer, 2026-11-30): the layout TWL-HD used on the console,
    // two buffers: position + colour (32 bytes) and texture coordinates (8 bytes), each declaring exactly its stride
    struct Vtx { float x, y, z, w; float r, g, b, a; };
    struct VtxTc { float s, t; };
    const int MAX_VTX = 2048 * 8 * 3;

    DVLB_s *dvlb = nullptr;
    shaderProgram_s program;
    int locClipFix = -1;
    C3D_Tex copies[2];                    // tiled copies of the rendered image in normal memory, sampled by the display merge
    // CHOICE after console GPU hangs with render targets on VRAM textures (2026-11-30, probe: random step): one ordinary
    // 512 x 384 render target (the citro3d path TWL-HD used on the console); the transfer engine copies it out
    C3D_RenderTarget *rt = nullptr;
    const int RTW = 512, RTH = 384;
    Vtx *vbuf = nullptr;
    VtxTc *tbuf = nullptr;
    uint32_t *lin = nullptr;              // linear copy of the 512 x 512 target
    // Design 33 (lazyConvert): a second linear copy; a frame is transferred into the one the finished frame (readLin) does not use,
    // and its native samples are converted per line on first use (convertLine)
    uint32_t *lin2 = nullptr;
    uint32_t *readLin = nullptr;
    uint32_t finishSerial = 0, invSerial[4] = {};
    uint32_t *linTarget() { return !lin2 ? lin : readLin == lin ? lin2 : lin; }
    uint32_t nextId = 1;
    uint32_t lastId = 1;                  // id of the last submitted frame (diagnostic copy dump)
    float clipFix[16] = { 1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1 };

    // Edge marking (design 17): the ID image T2 (VRAM, its first 512 x 384 pixels a colour buffer sharing the main depth/stencil buffer),
    // a second instance of the screen-space quad shader, and its quads: 0..3 for the directions (-1, 0), (1, 0), (0, -1), (0, 1) (quad 3
    // covers rows 0..382), 4 the row-383 strip of (0, 1) with texture coordinate 1 above t = 1 (the border colour, NooDS's out-of-image
    // neighbour). Texture coordinate 0 at the pixel's texel, 1 at the neighbour's; row 0 at t = 1 (section 7's layout)
    struct EVtx { float x, y, z, u0, v0, u1, v1; };
    C3D_Tex edgeTex;
    DVLB_s *edgeDvlb = nullptr;
    shaderProgram_s edgeProgram;
    int locEdgeProj = -1;
    EVtx *edgeQuads = nullptr;
    // Design 17.3: cost of the geometry E1c per pixel of depth-writing area (four translated draws) and the fixed cost of the
    // screen-space E1c. Design 21: four full-screen quads (one per direction), break-even set at 0.6 images of area (the console
    // calibration on DQ9 v0, v1, v5 extrapolates to about 0.3; 17.3's eight quads: 2.4)
    constexpr float GEO_E1C_COST = 4.0f, SCREEN_E1C_COST = 2.4f * 512.0f * 384.0f;
    // Edge quads 0-3 (per direction, unit 1 at q = p + d), 4 (the last-row strip of +y, q outside) over the pixel box x0-x1, y0-y1
    // of a w x h image in the first h rows of a ts x ts texture (512 x 384 in 512 x 512; design 24: 256 x 192 in 256 x 256)
    void fillEdgeQuads(EVtx *dst, float x0, float x1, float y0, float y1, float w = 512, float h = 384, float ts = 512) {
        for (int k = 0; k < 5; k++) {
            static const int ed[4][2] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 } };   // as edgeDirs
            int dx = ed[k < 4 ? k : 3][0], dy = ed[k < 4 ? k : 3][1];
            float yTop = (k == 4) ? std::max(y0, h - 1) : y0, yBot = (k == 3) ? std::min(y1, h - 1) : y1;
            if (yBot < yTop) yBot = yTop;   // empty
            const float xs[4] = { x0, x0, x1, x1 }, ys[4] = { yTop, yBot, yTop, yBot };
            for (int j = 0; j < 4; j++) {
                EVtx &v = dst[k * 4 + j];
                v.x = xs[j] / (w / 2) - 1.0f; v.y = 1.0f - ys[j] / (h / 2); v.z = -0.5f;
                v.u0 = xs[j] / ts; v.v0 = 1.0f - ys[j] / ts;
                v.u1 = v.u0 + dx / ts; v.v1 = (k == 4) ? 1.5f : v.v0 - dy / ts;
            }
        }
    }
    bool edgeReady = false, edgeTried = false;
    // Design 17.2 (anti-aliasing, DE2): the back image B (the 3D image at the neighbour that marked p, written in E1d through a frame
    // buffer sharing the main depth/stencil buffer), allocated at the first edge frame with DISP3DCNT bit 4; rtTex is the main colour
    // buffer as a texture (section 7's layout, as T2), sampled on unit 2 in E1d
    C3D_Tex edgeBack, rtTex;
    C3D_Tex depthTex;   // design 17.3: the main depth/stencil buffer read as an RGBA8 texture by the screen-space E1c
    bool backReady = false, backTried = false;
    const int edgeDirs[4][2] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 } };
    // EE (design 17 revision 4): the owner geometry through pica3dee.v.pica, which gives each fragment its own pixel of T2 as a
    // projective texture coordinate; edgeTexProj is edgeTex in projection mode (unit 0 only), filled in when EE runs
    C3D_Tex edgeTexProj;
    DVLB_s *eeDvlb = nullptr;
    shaderProgram_s eeProgram;
    int locEeClipFix = -1, locEeShift = -1;

    bool edgeInit() {
        if (!C3D_TexInitVRAM(&edgeTex, 512, 512, GPU_RGBA8)) return false;
        C3D_TexSetFilter(&edgeTex, GPU_NEAREST, GPU_NEAREST);
        C3D_TexSetWrap(&edgeTex, GPU_CLAMP_TO_BORDER, GPU_CLAMP_TO_BORDER);
        edgeDvlb = DVLB_ParseFile((u32 *)pica3dedge_shbin, pica3dedge_shbin_size);
        if (!edgeDvlb) { C3D_TexDelete(&edgeTex); return false; }
        shaderProgramInit(&edgeProgram);
        shaderProgramSetVsh(&edgeProgram, &edgeDvlb->DVLE[0]);
        locEdgeProj = shaderInstanceGetUniformLocation(edgeProgram.vertexShader, "projection");
        eeDvlb = DVLB_ParseFile((u32 *)pica3dee_shbin, pica3dee_shbin_size);
        if (!eeDvlb) { shaderProgramFree(&edgeProgram); DVLB_Free(edgeDvlb); C3D_TexDelete(&edgeTex); return false; }
        shaderProgramInit(&eeProgram);
        shaderProgramSetVsh(&eeProgram, &eeDvlb->DVLE[0]);
        locEeClipFix = shaderInstanceGetUniformLocation(eeProgram.vertexShader, "clipfix");
        locEeShift = shaderInstanceGetUniformLocation(eeProgram.vertexShader, "shift");
        edgeQuads = (EVtx *)linearAlloc(20 * sizeof(EVtx));
        if (!edgeQuads) {
            shaderProgramFree(&eeProgram); DVLB_Free(eeDvlb);
            shaderProgramFree(&edgeProgram); DVLB_Free(edgeDvlb); C3D_TexDelete(&edgeTex); return false;
        }
        fillEdgeQuads(edgeQuads, 0, 512, 0, 384);
        GSPGPU_FlushDataCache(edgeQuads, 20 * sizeof(EVtx));
        return true;
    }
    // Design 24 (options.txt edgelo=1): edge marking at the DS resolution. lrt: a 256 x 192 target the main pass is drawn into a
    // second time (depth, stencil and colour at 256 x 192); edgeTexL, edgeBackL, edgeQuadsL: T2, B and the edge quads for it; markTexL:
    // the colour E2 writes (alpha 0 = no mark), drawn over the 512 x 384 image with nearest sampling (each mark covers 2 x 2 pixels)
    C3D_RenderTarget *lrt = nullptr;
    C3D_Tex edgeTexL, edgeBackL, markTexL;
    EVtx *edgeQuadsL = nullptr;
    bool lowReady = false, lowTried = false, backLReady = false, backLTried = false;
    const int LW = 256, LH = 192;
    bool lowInit() {
        lrt = C3D_RenderTargetCreate(LW, LH, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
        if (!lrt) return false;
        if (!C3D_TexInitVRAM(&edgeTexL, 256, 256, GPU_RGBA8)) { C3D_RenderTargetDelete(lrt); lrt = nullptr; return false; }
        C3D_TexSetFilter(&edgeTexL, GPU_NEAREST, GPU_NEAREST);
        C3D_TexSetWrap(&edgeTexL, GPU_CLAMP_TO_BORDER, GPU_CLAMP_TO_BORDER);
        if (!C3D_TexInitVRAM(&markTexL, 256, 256, GPU_RGBA8)) { C3D_TexDelete(&edgeTexL); C3D_RenderTargetDelete(lrt); lrt = nullptr; return false; }
        C3D_TexSetFilter(&markTexL, GPU_NEAREST, GPU_NEAREST);
        C3D_TexSetWrap(&markTexL, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);
        edgeQuadsL = (EVtx *)linearAlloc(20 * sizeof(EVtx));
        if (!edgeQuadsL) { C3D_TexDelete(&markTexL); C3D_TexDelete(&edgeTexL); C3D_RenderTargetDelete(lrt); lrt = nullptr; return false; }
        fillEdgeQuads(edgeQuadsL, 0, LW, 0, LH, LW, LH, 256);
        GSPGPU_FlushDataCache(edgeQuadsL, 20 * sizeof(EVtx));
        return true;
    }
    bool ready = false;
    Render3DBackend be;

    inline uint32_t rgb5To8(uint32_t c5) { return (c5 << 3) | (c5 >> 2); }

    // Leave the GPU state as citro2d expects it: C2D_Prepare resets the combiners and the depth test but not the stencil test,
    // the alpha test or the depth map (left set, they corrupted citro2d's drawing over time: the stencil
    // value incremented each frame; reported on the console 2026-11-30). Texture unit 1 stays bound: C3D_TexBind(1, NULL)
    // dereferences NULL (C3D_TexGetType) and crashed the console; citro2d's modes reset the stages that could read it
    void restoreState() {
        C3D_StencilTest(false, GPU_ALWAYS, 0, 0xFF, 0xFF);
        C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_KEEP);
        C3D_AlphaTest(false, GPU_ALWAYS, 0);
        C3D_DepthMap(true, -1.0f, 0.0f);
        C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA);
        C3D_FogGasMode(GPU_NO_FOG, GPU_PLAIN_DENSITY, false);   // the fog post-pass (design 16); citro2d does not reset it
        for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
    }

    // Fog (design 16): the DS density (R1, of 128) at a 24-bit depth
    int fogDensity(int32_t depth, const uint8_t *table, int fogOffset, int shift) {
        int32_t offset = depth / 0x200 - fogOffset;
        int step = 0x400 >> shift;
        int n = (step > 0) ? (offset / step - 1) : ((offset > 0) ? 31 : 0);
        int d;
        if (n >= 31) d = table[31];
        else if (n < 0 || step == 0) d = table[0];
        else { int m = offset % step; d = (m >= 0) ? ((table[n + 1] * m + table[n] * (step - m)) / step) : table[0]; }
        return (d == 127) ? 128 : d;
    }
    // The fog LUT, L = 1 - D / 128 at the 129 entry borders (depth i * 2^17), clamped to 0x7FF / 0x800 as FogLut_FromArray does; rebuilt
    // when the table, offset or shift change. fogMaxErr: DF2, the largest |D - LUT| over all depth units (of 128)
    C3D_FogLut fogLut;
    uint8_t fogKeyTable[32]; int fogKeyOffset = -1, fogKeyShift = -1, fogMaxErr = 0;
    void updateFogLut(const uint8_t *table, int fogOffset, int shift) {
        if (fogKeyOffset == fogOffset && fogKeyShift == shift && !memcmp(fogKeyTable, table, 32)) return;
        memcpy(fogKeyTable, table, 32); fogKeyOffset = fogOffset; fogKeyShift = shift;
        float l[129], data[256];
        for (int i = 0; i <= 128; i++) {
            int32_t depth = (i == 128) ? 0xFFFFFF : (i << 17);
            l[i] = std::min(1.0f - fogDensity(depth, table, fogOffset, shift) / 128.0f, 2047.0f / 2048.0f);
        }
        for (int i = 0; i < 128; i++) { data[i] = l[i]; data[128 + i] = l[i + 1] - l[i]; }
        FogLut_FromArray(&fogLut, data);
        float err = 0;
        for (int u = 0; u < 0x8000; u++) {
            float x = u / 256.0f; int i = (int)x;
            float lut = (1.0f - (l[i] + (l[i + 1] - l[i]) * (x - i))) * 128.0f;
            err = std::max(err, fabsf(lut - fogDensity(u * 0x200, table, fogOffset, shift)));
        }
        fogMaxErr = (int)(err + 0.5f);
    }

    // Texture cache (design 6): key from the polygon's texture parameters, value the PICA texture and a hash of its source bytes
    // Texture scaling (options.txt texscale=1, docs/TEXSCALE_3DS.md): `hi` is the xBRZ 2x copy of `tex`, used once complete (hiOk);
    // hiWrap the wrap mode its border was built with; lastDecode / noScaleUntil keep textures that change every few frames unscaled
    struct TexEntry { C3D_Tex tex; uint64_t hash = 0; uint32_t seenFrame = 0, lastUse = 0, bytes = 0; bool ok = false;
                      C3D_Tex hi; bool hiAlloc = false, hiOk = false; uint32_t hiWrap = 0, lastDecode = 0, noScaleUntil = 0;
                      bool alpha = true;      // some texel's alpha below 255 (set by every decode; true until the first)
                      bool stale = false; };  // design 30: decoded while the VRAM mapping changed; the next use decodes again
    std::unordered_map<uint64_t, TexEntry> texCache;
    Pica3DStats *curSt = &Pica3D::stats;   // design 30: where texture() counts (the build's statistics while a frame is built)
    uint32_t frameCounter = 0, texBytesTotal = 0;
    const uint32_t TEX_BUDGET = 16 << 20;

    // Scale jobs: the decoded texture with a 2-texel border (ARGB, row-major), scaled in slices of about SCALE_TEXELS source texels
    // (at least 4 rows) within the per-frame time budget, then, as a step of its own, swizzled into the entry's `hi` texture if
    // the entry still holds the same content
    const int SCALE_PAD = 2, SCALE_TEXELS = 2048;
    struct ScaleJob { uint64_t key, hash; int w, h; uint32_t wrap; bool argb, binaryAlpha; int row = 0;
                      std::vector<uint32_t> src, dst; };
    std::deque<ScaleJob> scaleQueue;
    // Bytes the queued jobs hold or will hold (source with border, and the 2x result: 20 bytes per padded source texel); a
    // decode is left unscaled while that would exceed SCALE_QUEUE_CAP, so the queue cannot exhaust the heap
    uint32_t scaleQueuedBytes = 0;
    const uint32_t SCALE_QUEUE_CAP = 4 << 20;
    inline uint32_t jobBytes(int w, int h) { return 20u * (w + 2 * SCALE_PAD) * (h + 2 * SCALE_PAD); }
    void popScaleJob() { scaleQueuedBytes -= jobBytes(scaleQueue.front().w, scaleQueue.front().h); scaleQueue.pop_front(); }
    // The wrap mode a border is built for: the DS ignores flip without repeat (wrapIndex clamps), so flip only counts with repeat
    inline uint32_t borderWrap(const _Polygon &p) {
        return p.repeatS | ((p.repeatS && p.flipS) << 1) | (p.repeatT << 2) | ((p.repeatT && p.flipT) << 3);
    }
    ScaleJob pendingScale;            // set by decode(), queued by texture() with the key and hash
    bool hasPendingScale = false;

    // Border texel index for coordinate x of a size-n axis: repeat, mirrored repeat (DS flip) or clamp, as the polygon samples it
    inline int wrapIndex(int x, int n, bool repeat, bool flip) {
        if (!repeat) return x < 0 ? 0 : x >= n ? n - 1 : x;
        if (!flip) return ((x % n) + n) % n;
        int m = ((x % (2 * n)) + 2 * n) % (2 * n);
        return m < n ? m : 2 * n - 1 - m;
    }
    C3D_Tex toonTex;
    uint16_t toonLast[32]; bool toonValid = false;

    uint64_t texKey(const _Polygon &p) {
        return (uint64_t)(p.textureAddr & 0x7FFFF) | ((uint64_t)(p.paletteAddr & 0x1FFFF) << 19) | ((uint64_t)p.textureFmt << 36) |
               ((uint64_t)(__builtin_ctz(p.sizeS) - 3) << 39) | ((uint64_t)(__builtin_ctz(p.sizeT) - 3) << 42) | ((uint64_t)p.transparent0 << 45);
    }

    inline uint64_t mix(uint64_t h, uint32_t v) { h ^= v; h *= 0x9E3779B97F4A7C15ull; return h ^ (h >> 29); }

    // Hash `len` bytes of texture (pal = false) or palette (pal = true) memory, slot by slot
    uint64_t hashRange(Gpu3DRenderer *r, bool pal, uint32_t addr, uint32_t len, uint64_t h) {
        uint32_t slotSize = pal ? 0x4000 : 0x20000;
        while (len) {
            uint32_t n = std::min(len, slotSize - (addr & (slotSize - 1)));
            uint8_t *d = pal ? r->palData(addr) : r->texData(addr);
            if (!d) { h = mix(h, 0xDEAD); }
            else {
                uint32_t i = 0, w;
                for (; i + 4 <= n; i += 4) { memcpy(&w, d + i, 4); h = mix(h, w); }
                for (; i < n; i++) h = mix(h, d[i]);
            }
            addr += n; len -= n;
        }
        return h;
    }

    uint64_t texHash(Gpu3DRenderer *r, const _Polygon &p) {
        uint32_t texels = p.sizeS * p.sizeT;
        uint64_t h = 0xCBF29CE484222325ull;
        switch (p.textureFmt) {
            case 1: return hashRange(r, true, p.paletteAddr, 64, hashRange(r, false, p.textureAddr, texels, h));
            case 6: return hashRange(r, true, p.paletteAddr, 16, hashRange(r, false, p.textureAddr, texels, h));
            case 2: return hashRange(r, true, p.paletteAddr, 8, hashRange(r, false, p.textureAddr, texels / 4, h));
            case 3: return hashRange(r, true, p.paletteAddr, 32, hashRange(r, false, p.textureAddr, texels / 2, h));
            case 4: return hashRange(r, true, p.paletteAddr, 512, hashRange(r, false, p.textureAddr, texels, h));
            case 7: return hashRange(r, false, p.textureAddr, texels * 2, h);
            case 5: {   // texels, the per-block palette data in slot 1, and the palette up to the highest block offset + 4 colours
                h = hashRange(r, false, p.textureAddr, texels / 4, h);
                uint32_t idx = 0x20000 + (p.textureAddr % 0x20000) / 2 + ((p.textureAddr / 0x20000 == 2) ? 0x10000 : 0);
                h = hashRange(r, false, idx, texels / 8, h);
                uint32_t maxOff = 0;
                for (uint32_t b = 0; b < texels / 16; b++) {
                    uint8_t *d = r->texData(idx + b * 2);
                    if (!d) break;
                    uint32_t off = (d[0] | (d[1] << 8)) & 0x3FFF;
                    if (off > maxOff) maxOff = off;
                }
                return hashRange(r, true, p.paletteAddr, maxOff * 4 + 8, h);
            }
        }
        return h;
    }

    inline uint32_t to8(uint32_t c6) { return (c6 << 2) | (c6 >> 4); }

    // Decode with the software renderer's own texel function (exact) into a Morton-ordered RGBA8 texture;
    // DS row t is stored at texture row t, and the vertex v coordinate is 1 - t / size (as uploadScreen in main_3ds)
    bool decode(Gpu3DRenderer *r, const _Polygon &p, TexEntry &e) {
        if (!e.ok) {
            { HeapGuard g; if (!C3D_TexInit(&e.tex, p.sizeS, p.sizeT, GPU_RGBA8)) return false; }
            C3D_TexSetFilter(&e.tex, GPU_NEAREST, GPU_NEAREST);
            e.ok = true;
            e.bytes = p.sizeS * p.sizeT * 4;
            texBytesTotal += e.bytes;
        }
        uint32_t *dst = (uint32_t *)e.tex.data;
        int w = p.sizeS, hgt = p.sizeT;
        // Texture scaling: a texture that changed within the last 30 frames (animated) stays unscaled for 300 frames; one larger
        // than 512 per side (2x above the PICA's 1024) or 256 x 256 texels is never scaled
        bool scale = Pica3D::texScale && w <= 512 && hgt <= 512 && w * hgt <= 256 * 256;
        if (scale && e.lastDecode && frameCounter - e.lastDecode < 30) e.noScaleUntil = frameCounter + 300;
        e.lastDecode = frameCounter;
        e.hiOk = false;                                   // the old 2x copy no longer matches
        if (scale && frameCounter < e.noScaleUntil) { scale = false; curSt->texScaleSkipped++; }
        // The queue's byte cap (a job queued for this key is replaced in texture(), so its bytes do not count)
        if (scale) {
            uint32_t own = 0;
            for (const ScaleJob &q : scaleQueue) {
                auto f = texCache.find(q.key);
                if (f != texCache.end() && &f->second == &e) own += jobBytes(q.w, q.h);
            }
            // Over the cap: retried by one re-decode after 60 frames (the rescan in texture()), like a once-animated texture
            if (scaleQueuedBytes - own + jobBytes(w, hgt) > SCALE_QUEUE_CAP) {
                scale = false;
                e.noScaleUntil = frameCounter + 60;
                curSt->texScaleQueueFull++;
            }
        }
        ScaleJob job;
        if (scale) {
            // A failed allocation leaves the texture unscaled (counted as no memory) instead of ending the app
            try { job.src.resize((w + 2 * SCALE_PAD) * (hgt + 2 * SCALE_PAD)); }
            catch (const std::bad_alloc &) { scale = false; job.src = std::vector<uint32_t>(); curSt->texScaleNoMem++; }
            if (scale) { job.w = w; job.h = hgt; }
        }
        const int pw = w + 2 * SCALE_PAD;
        bool anyAlpha = false, alphaSeen = false;
        for (int t = 0; t < hgt; t++) {
            for (int s = 0; s < w; s++) {
                uint32_t c = r->texel(&p, s, t);
                uint32_t rgba = (to8(c & 0x3F) << 24) | (to8((c >> 6) & 0x3F) << 16) | (to8((c >> 12) & 0x3F) << 8) | to8((c >> 18) & 0x3F);
                int tile = (t >> 3) * (w >> 3) + (s >> 3);
                int ix = s & 7, iy = t & 7;
                int morton = (ix & 1) | ((iy & 1) << 1) | ((ix & 2) << 1) | ((iy & 2) << 2) | ((ix & 4) << 2) | ((iy & 4) << 3);
                dst[tile * 64 + morton] = rgba;
                alphaSeen |= (rgba & 0xFF) != 0xFF;
                if (scale) {
                    job.src[(t + SCALE_PAD) * pw + s + SCALE_PAD] = (rgba << 24) | (rgba >> 8);   // RGBA -> ARGB
                    anyAlpha |= (rgba & 0xFF) != 0xFF;
                }
            }
        }
        C3D_TexFlush(&e.tex);
        e.alpha = alphaSeen;
        if (scale) {
            // The border repeats the texture as this polygon wraps it, so the scaled edges match the neighbouring tile
            for (int t = -SCALE_PAD; t < hgt + SCALE_PAD; t++)
                for (int s = -SCALE_PAD; s < w + SCALE_PAD; s++) {
                    if (s >= 0 && s < w && t >= 0 && t < hgt) continue;
                    int ss = wrapIndex(s, w, p.repeatS, p.flipS), tt = wrapIndex(t, hgt, p.repeatT, p.flipT);
                    job.src[(t + SCALE_PAD) * pw + s + SCALE_PAD] = job.src[(tt + SCALE_PAD) * pw + ss + SCALE_PAD];
                }
            job.wrap = borderWrap(p);
            job.argb = anyAlpha;
            job.binaryAlpha = p.textureFmt != 1 && p.textureFmt != 6;   // A3I5 and A5I3 keep their alpha levels
            pendingScale = std::move(job);
            hasPendingScale = true;
        }
        return true;
    }

    // Runs queued scale jobs for at most Pica3D::texScaleBudgetUs (at least one slice per frame), completing them into `hi`
    __attribute__((noinline)) void runScaleJobs() {
        Pica3DStats &st = Pica3D::stats;
        if (scaleQueue.empty()) return;
        uint64_t t0 = svcGetSystemTick(), limit = (uint64_t)Pica3D::texScaleBudgetUs * (SYSCLOCK_ARM11 / 1000000);
        Pica3D::stage = 106;
        while (!scaleQueue.empty()) {
            ScaleJob &j = scaleQueue.front();
            auto it = texCache.find(j.key);
            if (it == texCache.end() || it->second.hash != j.hash) { popScaleJob(); st.texScaleDropped++; continue; }
            const int pw = j.w + 2 * SCALE_PAD, ph = j.h + 2 * SCALE_PAD;
            if (j.dst.empty()) {
                try { j.dst.resize(4 * pw * ph); }
                catch (const std::bad_alloc &) { popScaleJob(); st.texScaleNoMem++; continue; }
            }
            if (j.row < ph) {
                int last = std::min(j.row + std::max(4, SCALE_TEXELS / pw), ph);
                xbrz::scale(2, j.src.data(), j.dst.data(), pw, ph, j.argb ? xbrz::ColorFormat::ARGB : xbrz::ColorFormat::RGB,
                            xbrz::ScalerCfg(), j.row, last);
                j.row = last;
            }
            else {
                TexEntry &e = it->second;
                int W = 2 * j.w, H = 2 * j.h;
                bool ok = e.hiAlloc;
                bool hiOk = false;
                if (!ok) { HeapGuard g; hiOk = C3D_TexInit(&e.hi, W, H, GPU_RGBA8); }
                if (hiOk) {
                    C3D_TexSetFilter(&e.hi, GPU_NEAREST, GPU_NEAREST);
                    e.hiAlloc = ok = true;
                    e.bytes += W * H * 4;
                    texBytesTotal += W * H * 4;
                }
                if (ok) {
                    uint32_t *d = (uint32_t *)e.hi.data;
                    const int dw = 2 * pw;
                    for (int t = 0; t < H; t++)
                        for (int s = 0; s < W; s++) {
                            uint32_t c = j.dst[(t + 2 * SCALE_PAD) * dw + s + 2 * SCALE_PAD];   // ARGB
                            // RGB mode (no texel below alpha 255) leaves alpha 0 in the pixels it blends: opaque. ARGB mode:
                            // the scaled alpha, thresholded back to 0 / 255 for the transparent-or-opaque formats
                            uint32_t a = !j.argb ? 0xFF : j.binaryAlpha ? ((c >> 24) >= 0x80 ? 0xFF : 0) : c >> 24;
                            int tile = (t >> 3) * (W >> 3) + (s >> 3);
                            int ix = s & 7, iy = t & 7;
                            int morton = (ix & 1) | ((iy & 1) << 1) | ((ix & 2) << 1) | ((iy & 2) << 2) | ((ix & 4) << 2) | ((iy & 4) << 3);
                            d[tile * 64 + morton] = (c << 8) | a;                            // ARGB -> RGBA
                        }
                    C3D_TexFlush(&e.hi);
                    e.hiOk = true;
                    e.hiWrap = j.wrap;
                    st.texScaled++;
                }
                else st.texScaleNoMem++;
                popScaleJob();
            }
            if (svcGetSystemTick() - t0 >= limit) break;
        }
        st.texScaleTicks += svcGetSystemTick() - t0;
    }

    TexEntry *texture(Gpu3DRenderer *r, const _Polygon &p) {
        Pica3DStats &st = *curSt;
        uint64_t key = texKey(p);
        TexEntry &e = texCache[key];
        e.lastUse = frameCounter;
        if (e.seenFrame != frameCounter || !e.ok) {
            uint64_t t0 = svcGetSystemTick();
            uint64_t h = texHash(r, p);
            st.hashTicks += svcGetSystemTick() - t0;
            e.seenFrame = frameCounter;
            // A texture left unscaled as animated or for a full queue (noScaleUntil) that has not changed since gets one re-decode
            // once that time has passed, which queues its job (a job is only queued by a decode)
            bool rescan = e.ok && h == e.hash && e.noScaleUntil && frameCounter >= e.noScaleUntil && !e.hiOk;
            if (rescan) { e.noScaleUntil = 0; e.lastDecode = 0; st.texScaleRescan++; }   // lastDecode 0: the rescan is not a change (animation check)
            if (!e.ok || h != e.hash || rescan || e.stale) {
                uint64_t t1 = svcGetSystemTick();
                if (curSt == &Pica3D::stats) Pica3D::stage = 105;   // not from the build worker (design 30)
                if (!decode(r, p, e)) return nullptr;
                e.hash = h;
                e.stale = false;
                if (hasPendingScale) {
                    hasPendingScale = false;
                    pendingScale.key = key; pendingScale.hash = h;
                    for (auto q = scaleQueue.begin(); q != scaleQueue.end(); ) {
                        if (q->key != key) { ++q; continue; }
                        scaleQueuedBytes -= jobBytes(q->w, q->h);
                        q = scaleQueue.erase(q);
                    }
                    scaleQueuedBytes += jobBytes(pendingScale.w, pendingScale.h);
                    scaleQueue.push_back(std::move(pendingScale));
                }
                st.texDecoded++;
                st.decodeTicks += svcGetSystemTick() - t1;
            }
            else st.texCached++;
        }
        if (e.hiOk && e.hiWrap != borderWrap(p)) st.texScaleWrapDiff++;
        return &e;
    }

    // Binds an entry's texture with the batch's wrap mode: the xBRZ 2x copy once complete (texscale=1), else the decode.
    // Not inlined, so the draw loop's control flow (and its PGO profile) is the one it had with the plain bind
    __attribute__((noinline)) void bindTexture(TexEntry *e, uint32_t wrap) {
        C3D_Tex *t = e->hiOk ? &e->hi : &e->tex;
        t->param = (t->param & ~(GPU_TEXTURE_WRAP_S(3) | GPU_TEXTURE_WRAP_T(3))) | wrap;
        C3D_TexBind(0, t);
    }

    // Texture-coordinate offsets per vertex (design 18): the vertex's texture coordinates become the ones at its
    // screen position minus d = (0.5, yc), so the PICA, sampling at sample centres, takes NooDS's texel at the integer position.
    // s / w and 1 / w are planes in screen space (through the first three vertices): with q = w0 / w and r = s * q the value
    // at P - d is (r - grad(r).d) / (q - grad(q).d), exact at each vertex. Between the vertices the PICA interpolates with
    // its own 1 / w weights, which belong to P, not P - d; so wk receives per vertex the factor q / (q - grad(q).d) by which
    // the caller scales the whole clip position (x, y, z, w: same screen position and z / w), which makes the weights those
    // of P - d and the interpolated coordinates exact everywhere. The affine gradient used before (one offset for the whole
    // polygon) was several texels off at the near end of a polygon whose w changes a lot (SM64DS, ground beside the camera:
    // w 13296 to 107000, 3 texels). dS/dT receive s - s', t - t' (1/16 texels). If P - d lies near or beyond the polygon's
    // horizon at a vertex (q - grad(q).d <= q / 2; not reached in the scenes seen) the denominator is held at q / 2 and no
    // vertex is scaled. The scaled weights apply to every interpolated output: vertex colours keep their vertex values and
    // are only interpolated with the weights of P - d, so they stay the colour at the sample centre P (as unscaled), changed
    // by about grad(1 / w).d * w times (perspective minus screen-linear colour), well under one 6-bit level; they are not
    // moved to NooDS's position. W-buffer polygons (noScale) are never scaled: their depth is clip z = -w / 2^24 taken without the divide
    // and interpolated with the same weights, so scaling would move the depth inside the polygon by a polygon-dependent
    // amount (coplanar polygons with different vertices, or next to unscaled ones, would no longer agree: decal order); they
    // keep the per-vertex values, exact at the vertices only. The 1/16 nudge grows with the w spread (below). debug 1048576:
    // the affine offset (the old rule, no extra nudge); debug 2097152: no clip scaling (wk = 1) for any polygon.
    // Out of line to keep renderFrame small; renderFrame still loses its PGO profile until the next regeneration (docs/PGO_3DS.md)
    __attribute__((noinline)) void texOffsets(const Vertex *const *v, int n, float yc, float *dS, float *dT, float *wk, bool noScale) {
        double x0 = v[0]->x, y0 = v[0]->y, x1 = v[1]->x - x0, y1 = v[1]->y - y0, x2 = v[2]->x - x0, y2 = v[2]->y - y0;
        // Only grad(a) . d_k is used, d_k = (dxk[k], dyk[k]) per vertex: one reciprocal of the determinant for all planes (the divides
        // are this function's cost: 29 cycles each on the VFP11, about 23 per quad before)
        double id = 1.0 / (x1 * y2 - x2 * y1);
        // Design 19: NooDS interpolates a span from its left pixel x1 to one past its right pixel (x4 + 1) between the values its
        // two edges give for the row, at the edge points PL and PR, so the pixel x shows the plane at
        // P_eff = PL + (x - x1) / (x4 + 1 - x1) (PR - PL), not at (x, y). By the edge (the one crossing the row downwards):
        // vertical: PL = PR = (X, y), x1 = X on the left, x4 + 1 = X on the right (NooDS reduces a vertical right edge by one);
        // Y-major: the edge at the row, x1 = floor XL, x4 + 1 = floor XR + 1, taken at their mean over the rows (XL - 0.5,
        // XR + 0.5); X-major: the edge point at the end pixel of the edge's run on the row: on the left x1 = the edge at y
        // (down-right) or y + 1 (down-left), on the right x4 = the edge at y + 1 (down-right) or y (down-left) minus one. The lag
        // (x, y) - P_eff is not affine over the polygon: its least-squares affine fit through 3 x 3 points (rows at 1/6, 1/2, 5/6 of
        // the height, at 1/6, 1/2, 5/6 of the span) gives d_k = (0.5, yc) (the PICA's sample centre against NooDS's sample
        // position) + the fit at the vertex. debug 2: d = (0.5, yc) (before design 19)
        double dxk[10], dyk[10];
        for (int k = 0; k < n; k++) { dxk[k] = 0.5; dyk[k] = yc; }
        if (!(bDebug & 2)) {
            // Single precision, one reciprocal per edge and per row (the VFP11 divides cost 29 cycles in double, 15 in single)
            float fx0 = (float)x0, fy0 = (float)y0, ymin = (float)v[0]->y, ymax = ymin;
            float ex[10], ey[10], iey[10], ax[10], ay[10];   // edge j from a (above) to b: a, b - a, 1 / (b.y - a.y); ey 0: horizontal
            for (int j = 0; j < n; j++) {
                const Vertex *a = v[j], *b = v[j + 1 < n ? j + 1 : 0];
                if (a->y > b->y) std::swap(a, b);
                ax[j] = (float)a->x; ay[j] = (float)a->y; ex[j] = (float)(b->x - a->x); ey[j] = (float)(b->y - a->y);
                iey[j] = ey[j] ? 1.0f / ey[j] : 0.0f;
                ymin = std::min(ymin, (float)v[j]->y); ymax = std::max(ymax, (float)v[j]->y);
            }
            // Normal equations of lag = c0 x + c1 y + c2 for both components (x, y relative to vertex 0 for the conditioning)
            float m[3][3] = {}, rx[3] = {}, ry[3] = {};
            int ns = 0;
            for (int fy = 0; fy < 3; fy++) {
                float y = ymin + (ymax - ymin) * (float)(1 + 2 * fy) * (1.0f / 6.0f);
                int ea[2] = { -1, -1 };   // the left (0) and right (1) edge crossing row y
                float xs[2] = { 1e30f, -1e30f };
                for (int j = 0; j < n; j++) {
                    if (!ey[j] || y < ay[j] || y >= ay[j] + ey[j]) continue;
                    float xe = ax[j] + (y - ay[j]) * ex[j] * iey[j];
                    if (xe < xs[0]) { xs[0] = xe; ea[0] = j; }
                    if (xe > xs[1]) { xs[1] = xe; ea[1] = j; }
                }
                if (ea[0] < 0) continue;
                float px[2], py[2], pix[2];   // the edge points and the span ends x1, x4 + 1
                for (int e = 0; e < 2; e++) {
                    int j = ea[e];
                    px[e] = xs[e]; py[e] = y;
                    if (ex[j] == 0) pix[e] = xs[e];
                    else if (std::fabs(ex[j]) <= ey[j]) pix[e] = (e == 0) ? xs[e] - 0.5f : xs[e] + 0.5f;
                    else {
                        bool down = ex[j] > 0;   // the edge runs down to the right
                        float xn = xs[e] + ex[j] * iey[j];   // the edge at y + 1
                        if (e == 0) px[e] = down ? xs[e] : xn;
                        else px[e] = (down ? xn : xs[e]) - 1.0f;
                        pix[e] = (e == 0) ? px[e] : px[e] + 1.0f;
                        py[e] = ay[j] + (px[e] - ax[j]) * ey[j] / ex[j];
                    }
                }
                if (pix[1] - pix[0] < 0.5f) continue;
                float ispan = 1.0f / (pix[1] - pix[0]);
                for (int fx = 0; fx < 3; fx++) {
                    float x = xs[0] + (xs[1] - xs[0]) * (float)(1 + 2 * fx) * (1.0f / 6.0f), f = (x - pix[0]) * ispan;
                    float lx = x - (px[0] + f * (px[1] - px[0])), ly = y - (py[0] + f * (py[1] - py[0]));
                    float b3[3] = { x - fx0, y - fy0, 1.0f };
                    for (int r = 0; r < 3; r++) {
                        rx[r] += b3[r] * lx; ry[r] += b3[r] * ly;
                        for (int c = 0; c < 3; c++) m[r][c] += b3[r] * b3[c];
                    }
                    ns++;
                }
            }
            // Cramer's rule; fewer than six points with a span or a singular system (a degenerate sample set): d stays (0.5, yc)
            auto d3 = [](const float a[3][3]) {
                return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                     + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
            };
            float det = d3(m);
            if (ns >= 6 && std::fabs(det) > 1e-3f) {
                float idet = 1.0f / det, cx[3], cy[3];
                for (int col = 0; col < 3; col++) {
                    float tx[3][3], ty[3][3];
                    for (int r = 0; r < 3; r++)
                        for (int c = 0; c < 3; c++) { tx[r][c] = (c == col) ? rx[r] : m[r][c]; ty[r][c] = (c == col) ? ry[r] : m[r][c]; }
                    cx[col] = d3(tx) * idet; cy[col] = d3(ty) * idet;
                }
                for (int k = 0; k < n; k++) {
                    float rxk = (float)v[k]->x - fx0, ryk = (float)v[k]->y - fy0;
                    // The lag itself is at most about one sample; bound the fit (single precision on long slivers, review of design 19)
                    dxk[k] = 0.5 + std::clamp(cx[0] * rxk + cx[1] * ryk + cx[2], -2.0f, 2.0f);
                    dyk[k] = yc + std::clamp(cy[0] * rxk + cy[1] * ryk + cy[2], -2.0f, 2.0f);
                }
            }
        }
        auto gx = [&](double a1, double a2) { return (a1 * y2 - a2 * y1) * id; };
        auto gy = [&](double a1, double a2) { return (x1 * a2 - x2 * a1) * id; };
        bool flat = true;
        for (int k = 1; k < n; k++) flat &= v[k]->w == v[0]->w;
        if (flat || (bDebug & 1048576)) {
            // Affine: with all w equal the rule below gives this (q = 1, no clip scaling, no nudge). debug 1048576: for every polygon
            double sa = v[1]->s - v[0]->s, sb = v[2]->s - v[0]->s, ta = v[1]->t - v[0]->t, tb = v[2]->t - v[0]->t;
            double gsx = gx(sa, sb), gsy = gy(sa, sb), gtx = gx(ta, tb), gty = gy(ta, tb);
            for (int k = 0; k < n; k++) { dS[k] = (float)(gsx * dxk[k] + gsy * dyk[k]); dT[k] = (float)(gtx * dxk[k] + gty * dyk[k]); wk[k] = 1.0f; }
            return;
        }
        // q = w0 / w (relative, so the planes stay well scaled for any w), r = s * q, u = t * q
        double q[10], qmin, qmax;
        for (int k = 0; k < n; k++) q[k] = (double)v[0]->w / v[k]->w;
        qmin = qmax = q[0];
        for (int k = 1; k < n; k++) { qmin = q[k] < qmin ? q[k] : qmin; qmax = q[k] > qmax ? q[k] : qmax; }
        double qa = q[1] - q[0], qb = q[2] - q[0];
        double ra = v[1]->s * q[1] - v[0]->s * q[0], rb = v[2]->s * q[2] - v[0]->s * q[0];
        double ua = v[1]->t * q[1] - v[0]->t * q[0], ub = v[2]->t * q[2] - v[0]->t * q[0];
        double gqx = gx(qa, qb), gqy = gy(qa, qb), grx = gx(ra, rb), gry = gy(ra, rb), gux = gx(ua, ub), guy = gy(ua, ub);
        // Plus 0.25 unit (1/64 texel) per unit of w spread (max / min - 1, at most 1): with the exact offset a sample on an edge
        // whose coordinate is a texel boundary (tiled ground) is decided by the 1/256-texel nudge alone, and the PICA's error
        // in its perspective interpolation is larger (Pokemon B2 state v1: a dark row along a ground edge at t = 64 texels, w
        // spread 2). A larger nudge for every polygon (1/64 or 1/32 texel) made the Pokemon B2
        // overworld state 3-6 % different instead of 0.33 %: there NooDS's own values lie just below texel boundaries
        double spread = qmax / qmin - 1, e = 0.25 * (spread < 1 ? spread : 1);
        // s - s' = (grad(r).d - s * grad(q).d) / (q - grad(q).d), the same as s - (r - grad(r).d) / (q - grad(q).d)
        bool scale = !noScale && !(bDebug & 2097152);
        for (int k = 0; k < n; k++) {
            double gq = gqx * dxk[k] + gqy * dyk[k], gr = grx * dxk[k] + gry * dyk[k], gu = gux * dxk[k] + guy * dyk[k];
            double qq = q[k] - gq, den = qq > 0.5 * q[k] ? qq : 0.5 * q[k], r = 1.0 / den;
            if (qq <= 0.5 * q[k]) scale = false;
            dS[k] = (float)((gr - v[k]->s * gq) * r - e);
            dT[k] = (float)((gu - v[k]->t * gq) * r - e);
            wk[k] = (float)(q[k] * r);
        }
        if (!scale)
            for (int k = 0; k < n; k++) wk[k] = 1.0f;
    }

    void evictTextures() {
        if (texBytesTotal <= TEX_BUDGET) return;
        for (auto it = texCache.begin(); it != texCache.end() && texBytesTotal > TEX_BUDGET * 3 / 4; ) {
            if (frameCounter - it->second.lastUse > 60 && it->second.ok) {
                HeapGuard g;
                C3D_TexDelete(&it->second.tex);
                if (it->second.hiAlloc) C3D_TexDelete(&it->second.hi);
                texBytesTotal -= it->second.bytes;
                it = texCache.erase(it);
            }
            else ++it;
        }
    }

    void updateToon(const uint16_t *table) {
        // Once per frame at the start of renderFrame: the queued texture scaling (texscale=1). Called from here, not from
        // renderFrame, so that function's control flow (and its PGO profile) stays as it was
        runScaleJobs();
        if (toonValid && !memcmp(toonLast, table, sizeof(toonLast))) return;
        memcpy(toonLast, table, sizeof(toonLast));
        toonValid = true;
        uint32_t *dst = (uint32_t *)toonTex.data;
        for (int t = 0; t < 8; t++) {
            for (int s = 0; s < 32; s++) {
                uint32_t c = table[s];
                uint32_t r5 = c & 0x1F, g5 = (c >> 5) & 0x1F, b5 = (c >> 10) & 0x1F;
                uint32_t rgba = (rgb5To8(r5) << 24) | (rgb5To8(g5) << 16) | (rgb5To8(b5) << 8) | 0xFF;
                int tile = (t >> 3) * 4 + (s >> 3);
                int ix = s & 7, iy = t & 7;
                int morton = (ix & 1) | ((iy & 1) << 1) | ((ix & 2) << 1) | ((iy & 2) << 2) | ((ix & 4) << 2) | ((iy & 4) << 3);
                dst[tile * 64 + morton] = rgba;
            }
        }
        C3D_TexFlush(&toonTex);
    }

    // Texture environment per mode (design 5); tex = polygon textured, mode 0 modulate, 1 decal, 2 toon/highlight
    void setTexEnv(bool tex, int mode, bool highlight) {
        C3D_TexEnv *e0 = C3D_GetTexEnv(0), *e1 = C3D_GetTexEnv(1);
        C3D_TexEnvInit(e0);
        C3D_TexEnvInit(e1);   // stage 1 passes the previous result by default
        if (mode == 2 && !highlight) {          // toon
            if (tex) { C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE0, GPU_TEXTURE1, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_RGB, GPU_MODULATE);
                       C3D_TexEnvSrc(e0, C3D_Alpha, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Alpha, GPU_MODULATE); }
            else { C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE1, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_RGB, GPU_REPLACE);
                   C3D_TexEnvSrc(e0, C3D_Alpha, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Alpha, GPU_REPLACE); }
            return;
        }
        if ((mode == 1 || mode == 3) && tex) {  // decal (and textured shadow polygons, design 14 S2)
            C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_TEXTURE0);
            C3D_TexEnvOpRgb(e0, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_ALPHA);
            C3D_TexEnvFunc(e0, C3D_RGB, GPU_INTERPOLATE);
            C3D_TexEnvSrc(e0, C3D_Alpha, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Alpha, GPU_REPLACE);
        }
        else if (tex) {                         // modulate, and the first stage of highlight
            C3D_TexEnvSrc(e0, C3D_Both, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Both, GPU_MODULATE);
        }
        else {
            C3D_TexEnvSrc(e0, C3D_Both, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Both, GPU_REPLACE);
        }
        if (mode == 2 && highlight) {           // highlight: previous + toon colour
            C3D_TexEnvSrc(e1, C3D_RGB, GPU_PREVIOUS, GPU_TEXTURE1, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e1, C3D_RGB, GPU_ADD);
            C3D_TexEnvSrc(e1, C3D_Alpha, GPU_PREVIOUS, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e1, C3D_Alpha, GPU_REPLACE);
        }
    }

    // kind: 0 ordinary, 1 shadow mask (mode 3, ID 0), 2 non-mask shadow (design 14); groupStart: P1 before a mask batch; opq: alpha 63
    struct Batch { int first, count; bool translucent; uint8_t id; bool newDepth; bool equal; TexEntry *tex; uint32_t wrap; uint8_t mode; bool wbuf;
                   uint8_t kind; bool groupStart; bool opq; bool fog; bool holes; };

    // Design 30: the frame is built (batches, vertex buffers, textures; no GPU command) by buildFrame, on the emulation thread or,
    // for a speculative frame, on the build worker, and submitted by submitFrame on the emulation thread. What the submission
    // takes over from the build
    struct BuildOut { int nb, nv, rectFirst; bool hasShadow, fogOn, fogPass, edgePass, wireSeen, edgeDE14; uint64_t nmIds, eqOpaqueIds;
                      uint32_t cdepth, edgeGroups; } bo;
    Batch batches[4096];   // the frame's batches (a static of renderFrame before design 30)

    void buildFrame(const Render3DFrame &f, Pica3DStats &st) {
        bool mainThread = &st == &Pica3D::stats;   // the worker builds into its own statistics and leaves the watchdog's stage alone
        if (mainThread) Pica3D::stage = 100;
        uint64_t t0 = svcGetSystemTick();
        curSt = &st;
        st.frames++;
        frameCounter++;
        updateToon(f.toonTable);

        // Vertex buffer: opaque polygons first, then the deferred ones (F5 order), fans after uncrossing (F2)
        int nb = 0, nv = 0;
        // Shadow polygons (design 14): only frames with mode-3 polygons take the extra passes and split the opaque batches by ID
        bool hasShadow = false;
        for (int i = 0; i < f.polygonCount && !hasShadow; i++) hasShadow = f.polygons[i].mode == 3;
        // Fog post-pass (design 16): DISP3DCNT bit 7 without bit 6 ("alpha only"); debug 16384 leaves it out (speed comparison)
        bool fogOn = (f.disp3DCnt & BIT(7)) && !(bDebug & 16384);
        bool fogPass = fogOn && !(f.disp3DCnt & BIT(6));
        // Edge marking (design 17): DISP3DCNT bit 5; debug 524288 leaves it out (speed comparison)
        bool edgePass = (f.disp3DCnt & BIT(5)) && !(bDebug & 524288);
        if (edgePass && !edgeReady) { st.edgeDE9++; edgePass = false; }   // edgeInit: renderFrame or speculate, before the build
        // Deviation counters D1-D6 (design 14). D2: NooDS's per-scanline mask group state mirrored on the CPU
        static bool lineBits[192], lineMask[192];
        if (hasShadow) { memset(lineBits, 0, sizeof(lineBits)); memset(lineMask, 0, sizeof(lineMask)); }
        bool prevMask = false, maskSeen = false, grpOther = false, grpCounted = false;
        int grpKey = -1;
        uint64_t nmIds = 0, eqOpaqueIds = 0;
        bool wireSeen = false;   // DE10 (design 17)
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < f.polygonCount; i++) {
                const _Polygon &p = f.polygons[i];
                bool deferred = p.alpha < 63 || p.textureFmt == 1 || p.textureFmt == 6;
                if (deferred != (pass == 1)) continue;
                bool mask = p.mode == 3 && p.id == 0, nonMask = p.mode == 3 && p.id != 0;
                bool groupStart = false;
                if (hasShadow) {
                    // List order is the draw order (opaque pass, then deferred pass); every polygon counts as the previous one
                    int y0 = 191, y1 = 0;
                    for (int k = 0; k < p.size; k++) { int y = f.vertices[p.vertices + k].y >> 1; y0 = std::min(y0, y); y1 = std::max(y1, y); }
                    y0 = std::max(y0, 0); y1 = std::min(y1, 191);
                    if (mask && !prevMask) {
                        groupStart = maskSeen;                       // P1; the clear already gives 0 before the first group
                        if (groupStart) {
                            bool dev = false;                        // D2: a line on which NooDS keeps an earlier group's bits
                            for (int y = 0; y < 192 && !dev; y++) dev = lineBits[y] && (y < y0 || y > y1 || lineMask[y]);
                            if (dev) st.shadowD2++;
                            memset(lineBits, 0, sizeof(lineBits));
                        }
                        maskSeen = true; grpKey = -1; grpOther = false; grpCounted = false;
                    }
                    for (int y = y0; y <= y1; y++) { if (mask) lineBits[y] = true; lineMask[y] = mask; }
                    if (nonMask) {                                   // D1: more than one (ID, alpha class), or another polygon between
                        int key = p.id * 2 + (p.alpha == 63);
                        if (grpKey >= 0 && (key != grpKey || grpOther) && !grpCounted) { st.shadowD1++; grpCounted = true; }
                        grpKey = key; grpOther = false;
                        nmIds |= 1ULL << p.id;
                    }
                    else if (!mask && grpKey >= 0) grpOther = true;
                    if (p.mode == 3 && p.depthTestEqual) st.shadowD5++;
                    if (p.mode != 3 && !deferred && p.depthTestEqual) eqOpaqueIds |= 1ULL << p.id;
                    prevMask = mask;
                }
                if (p.mode == 3) st.shadow++;
                if (p.alpha == 0) { st.wireframe++; wireSeen = true; continue; }      // wireframe: not drawn (counted)
                TexEntry *te = nullptr;
                if (p.textureFmt && p.sizeS >= 8 && p.sizeT >= 8 && !mask) { te = texture(f.renderer, p); st.textured++; }
                if (te && Settings::dump3DFull == 4 && (int)p.textureAddr == Settings::dumpTexAddr && f.renderer->dumpDue()) {
                    // Debug: the cached decode (Morton-ordered RGBA8) used for this frame
                    static uint32_t dumped = 0;
                    if (dumped != frameCounter) {
                        dumped = frameCounter;
                        if (FILE *df = fopen("sdmc:/noods/texcache.bin", "wb")) { fwrite(te->tex.data, 4, p.sizeS * p.sizeT, df); fclose(df); }
                    }
                }
                uint32_t wrap = GPU_TEXTURE_WRAP_S(p.repeatS ? (p.flipS ? GPU_MIRRORED_REPEAT : GPU_REPEAT) : GPU_CLAMP_TO_EDGE) |
                                GPU_TEXTURE_WRAP_T(p.repeatT ? (p.flipT ? GPU_MIRRORED_REPEAT : GPU_REPEAT) : GPU_CLAMP_TO_EDGE);
                if (p.wBuffer) st.wbuffer++;
                if (p.depthTestEqual) st.depthEqual++;
                const Vertex *v[10];
                bool bad = false;
                for (int k = 0; k < p.size; k++) { v[k] = &f.vertices[p.vertices + k]; if (v[k]->w <= 0) bad = true; }
                if (bad) { st.skippedW++; continue; }
                if (p.crossed) { const Vertex *tmp = v[2]; v[2] = v[3]; v[3] = tmp; }
                if (nv + (p.size - 2) * 3 > MAX_VTX) break;
                // Batch: pass 2 never spans two polygon IDs or depth rules (design 5)
                bool newDepth = (pass == 0) || p.transNewDepth;
                uint8_t kind = mask ? 1 : nonMask ? 2 : 0;
                bool opq = p.alpha == 63;
                if (!nb || batches[nb - 1].translucent != (pass == 1) || (pass == 1 && (batches[nb - 1].id != p.id || batches[nb - 1].newDepth != newDepth))
                    || batches[nb - 1].equal != p.depthTestEqual || batches[nb - 1].tex != te || (te && batches[nb - 1].wrap != wrap) || batches[nb - 1].mode != p.mode
                    || batches[nb - 1].wbuf != p.wBuffer || batches[nb - 1].kind != kind || groupStart
                    || ((hasShadow || edgePass) && batches[nb - 1].id != p.id)
                    || (kind == 2 && batches[nb - 1].opq != opq) || (fogPass && batches[nb - 1].fog != p.fog)
                    || ((fogPass || edgePass) && pass == 1 && batches[nb - 1].opq != opq)) {
                    if (nb == 4096) break;
                    batches[nb++] = { nv, 0, pass == 1, p.id, newDepth, p.depthTestEqual, te, wrap, p.mode, p.wBuffer, kind, groupStart, opq, p.fog, false };
                }
                // A polygon whose texture has a texel with alpha below 255 can leave pixels unwritten or translucent (NooDS writes no
                // alpha-0 texel, and a translucent texel keeps the pixel's ID); one textured without a decoded entry counts alike
                if (p.textureFmt && (!te || te->alpha)) batches[nb - 1].holes = true;
                float a = p.alpha / 63.0f;
                // Texture coordinates half a sample back along the polygon's screen gradient: the PICA samples them at sample
                // centres, NooDS at integer positions (coverage already matches; Pokemon B2 battle sprites: every other row
                // one texel off). Per vertex, perspective-correct (texOffsets)
                float sOff = 0, tOff = 0, dS[10] = {}, dT[10] = {}, wk[10] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
                // Geometry moved down by 7/16 row: the PICA tests coverage at sample centres (y + 0.5), NooDS at the row (y). Without it
                // the PICA covered an extra row under nearly horizontal top edges, with texture coordinates outside the polygon (Pokemon B2
                // state of 2026-12-01: a dark one-row line, the texture's opposite edge). Not a full half row: a centre exactly on an
                // axis-aligned edge is outside for the PICA, so 0.5 lost the top rows (gx3dtests T1-T7). debug 1024: no shift
                float ys = (bDebug & 1024) ? 0.0f : 7.0f / 16.0f;
                if (te) {
                    float x0 = v[0]->x, y0 = v[0]->y, x1 = v[1]->x - x0, y1 = v[1]->y - y0, x2 = v[2]->x - x0, y2 = v[2]->y - y0;
                    float det = x1 * y2 - x2 * y1;
                    if (det > 0.5f || det < -0.5f) {
                        // (0.5, 0.5 - ys): the geometry is moved down by ys rows (below), so the sample centre lies
                        // (0.5, 0.5 - ys) from NooDS's sample position
                        texOffsets(v, p.size, 0.5f - ys, dS, dT, wk, p.wBuffer);
                    }
                    // Plus 1/256 texel: NooDS lands exactly on texel edges at exact scales (2x sprites) and takes that texel;
                    // the PICA's interpolation error could fall just below it
                    sOff -= 1.0f / 16.0f;
                    tOff -= 1.0f / 16.0f;
                }
                for (int k = 1; k + 1 < p.size; k++) {
                    const Vertex *tri[3] = { v[0], v[k], v[k + 1] };
                    const int ti[3] = { 0, k, k + 1 };
                    for (int j = 0; j < 3; j++) {
                        const Vertex *s = tri[j];
                        // Clip w is the DS w scaled by 2^-12 (x, y and z-buffer z with it, so the projection and the perspective
                        // weights are unchanged): DS w reaches 2^24, and with it the PICA dropped pixels in ragged patches of large
                        // far polygons (SM64DS state of 2026-12-01, P1 and P3; not a depth-test effect). W-buffer z = -w / 2^24 is
                        // taken without the divide, so it keeps the unscaled w; it stays inside [-w', 0] because 2^-24 <= 2^-12
                        // (W-buffer polygons are never scaled by wk, so w' is the 2^-12 one there)
                        // Times wk (design 18): the same screen position and z / w, the texture weights of the NooDS position
                        float w = (float)s->w * (1.0f / 4096.0f) * wk[ti[j]];
                        VtxTc &oc = tbuf[nv];
                        Vtx &o = vbuf[nv++];
                        o.x = (s->x / 256.0f - 1.0f) * w;
                        o.y = (1.0f - (s->y + ys) / 192.0f) * w;
                        // Z polygons: z_ndc = -d (screen-linear, F5); W-buffer polygons (design 4, T2): the PICA's W-buffer mode takes the
                        // depth from clip z without the divide, interpolated perspective-correctly, so clip z = -w / 2^24 gives NooDS's order
                        if (p.wBuffer) o.z = -(float)s->w / 16777216.0f;
                        else {
                            // The DS depth can be negative (nearest; Pokemon B2 battle sprites at z = -512, which the unsigned
                            // conversion put far outside the clip range): clamped to the 24-bit depth range
                            int32_t zc = std::min<int32_t>(std::max<int32_t>(s->z, 0), 0xFFFFFF);
                            o.z = (bDebug & 4) ? -0.5f * w : -((float)zc / 16777216.0f) * w;
                        }
                        o.w = w;
                        o.r = ((s->color >> 0) & 0x3F) / 63.0f;
                        o.g = ((s->color >> 6) & 0x3F) / 63.0f;
                        o.b = ((s->color >> 12) & 0x3F) / 63.0f;
                        o.a = a;
                        oc.s = te ? (s->s - sOff - dS[ti[j]]) / (16.0f * p.sizeS) : 0;
                        oc.t = te ? 1.0f - (s->t - tOff - dT[ti[j]]) / (16.0f * p.sizeT) : 0;
                    }
                    st.triangles++;
                }
                batches[nb - 1].count = nv - batches[nb - 1].first;
                st.polygons++;
            }
        }
        if (hasShadow) {
            // D3: a non-mask ID N together with a depth-equal opaque batch of another ID; D6: the clear ID with a clear depth below the maximum
            if (nmIds && eqOpaqueIds && !(nmIds == eqOpaqueIds && !(nmIds & (nmIds - 1)))) st.shadowD3++;
            if ((nmIds >> ((f.clearColor >> 24) & 0x3F)) & 1 && f.clearDepth < 0x7FFF) st.shadowD6++;
        }
        // Full-screen rectangle of the shadow passes P1 and b (design 14), after the polygons
        // and of the fog post-pass (design 16), plus the clear-plane rectangle at depth cd / 2^24 - 2^-16 (G1, G2)
        int rectFirst = nv;
        uint32_t cdepth = (f.clearDepth == 0x7FFF) ? 0xFFFFFF : ((uint32_t)f.clearDepth << 9);
        if (hasShadow || fogPass || edgePass) {
            static const float q[6][2] = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, -1 }, { 1, 1 }, { -1, 1 } };
            for (int k = 0; k < 6; k++) { vbuf[nv] = { q[k][0], q[k][1], -0.5f, 1, 0, 0, 0, 1 }; tbuf[nv] = { 0, 0 }; nv++; }
            float cz = -((float)cdepth / 16777216.0f - 1.0f / 65536.0f);
            for (int k = 0; k < 6; k++) { vbuf[nv] = { q[k][0], q[k][1], cz, 1, 0, 0, 0, 1 }; tbuf[nv] = { 0, 0 }; nv++; }
        }
        if (fogOn) {
            // Deviation counters DF1-DF7 (design 16)
            st.fogFrames++;
            bool clearFog = f.clearColor & BIT(15);
            uint32_t clearA = (f.clearColor >> 16) & 0x1F, fogA = (f.fogColor >> 16) & 0x1F;
            bool deferred = false, df3 = false, fog0Def = false, fog1NewDef = false, fog0Opq = false, df5 = false;
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (bt.kind == 1) continue;
                if (!bt.translucent) { if (!bt.fog) fog0Opq = true; continue; }
                deferred = true;
                if (bt.kind == 2 && !bt.fog && !bt.opq && !bt.newDepth) df3 = true;
                if (bt.kind == 0 && !bt.fog) fog0Def = true;
                if (bt.fog && bt.newDepth && !(bt.kind == 2 && bt.opq)) fog1NewDef = true;
                if (bt.kind == 0 && bt.opq && !bt.newDepth) df5 = true;
            }
            if (fogA < 31 || !fogPass || (clearFog && clearA < 31) || deferred) st.fogDF1++;
            if (df3) st.fogDF3++;
            if (fog0Def && fog1NewDef) st.fogDF4a++;
            if (fog0Def) st.fogDF4b++;
            if (df5) st.fogDF5++;
            if (fog1NewDef && (fog0Opq || !clearFog)) st.fogDF7++;
            if (fogPass) {
                updateFogLut(f.fogTable, f.fogOffset & 0x7FFF, (f.disp3DCnt >> 8) & 0xF);
                st.fogDF2 = std::max<uint32_t>(st.fogDF2, fogMaxErr);
            }
        }
        uint32_t edgeGroups = 0;   // edge colour groups of the owner batches; without owners nothing can be marked (T2 is all clear ID)
        bool edgeDE14 = false;     // DE1 or DE4 batches: the geometry E1c would kill where the main pass stored no depth (17.3)
        if (edgePass) {
            // Deviation counters DE1-DE4 (design 17)
            st.edgeFrames++;
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (bt.count && bt.kind == 0 && (!bt.translucent || bt.opq)) edgeGroups |= 1u << ((bt.id >> 3) & 7);
            }
            bool de1 = false, de3 = false, de4 = false, de11 = false;
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (!bt.count) continue;
                if (bt.kind == 0 && bt.translucent && bt.newDepth) de1 = true;
                if (bt.kind == 0 && bt.translucent && bt.opq && !bt.newDepth) de3 = true;
                if (bt.kind == 2 && (bt.opq || bt.newDepth)) de4 = true;
                if (bt.equal && bt.kind != 1) de11 = true;
            }
            if (de1) st.edgeDE1++;
            if (f.disp3DCnt & BIT(4)) st.edgeDE2++;
            if (de3) st.edgeDE3++;
            if (de4) st.edgeDE4++;
            edgeDE14 = de1 || de4;
            if (wireSeen) st.edgeDE10++;
            if (de11) st.edgeDE11++;
        }
        if (mainThread) Pica3D::stage = 110;
        GSPGPU_FlushDataCache(vbuf, nv * sizeof(Vtx));
        GSPGPU_FlushDataCache(tbuf, nv * sizeof(VtxTc));
        st.buildTicks += svcGetSystemTick() - t0;
        curSt = &Pica3D::stats;
        bo = { nb, nv, rectFirst, hasShadow, fogOn, fogPass, edgePass, wireSeen, edgeDE14, nmIds, eqOpaqueIds, cdepth, edgeGroups };
    }

    uint32_t submitFrame(const Render3DFrame &f, uint32_t *out, Pica3DStats &st) {
        uint64_t t1 = svcGetSystemTick();
        int nb = bo.nb, nv = bo.nv, rectFirst = bo.rectFirst;
        bool hasShadow = bo.hasShadow, fogOn = bo.fogOn, fogPass = bo.fogPass, edgePass = bo.edgePass, wireSeen = bo.wireSeen, edgeDE14 = bo.edgeDE14;
        uint64_t nmIds = bo.nmIds, eqOpaqueIds = bo.eqOpaqueIds;
        uint32_t cdepth = bo.cdepth, edgeGroups = bo.edgeGroups;
        (void)nv; (void)hasShadow; (void)fogOn; (void)fogPass; (void)edgePass; (void)wireSeen; (void)edgeDE14; (void)nmIds; (void)eqOpaqueIds;
        (void)cdepth; (void)edgeGroups; (void)rectFirst; (void)out;
        uint32_t id = nextId;
        nextId = (nextId == 1) ? 2 : 1;
        lastId = id;
        C3D_RenderTarget *tg = rt;

        Pica3D::stage = 120;
        // Design 24: allocated outside the frame (C3D_RenderTargetDelete on a failure path panics inside one), as edgeInit
        if (edgePass && edgeGroups && Pica3D::edgeLow && !lowTried) { HeapGuard g; lowTried = true; lowReady = lowInit(); }
        C3D_FrameBegin(0);
        // Clear: the DS clear colour and alpha (RGB5, alpha 5), depth, stencil. Stencil (design 14): bits 0-6 a state code, 0 stored
        // alpha 0, 1 alpha non-zero without a translucent ID, 2 + ID last written by a translucent polygon with that ID; bit 7 the shadow
        // bit. NooDS's clear with alpha 1..30 counts as translucent with the clear polygon ID
        uint32_t cc = f.clearColor;
        uint32_t ca = (cc >> 16) & 0x1F;
        uint32_t clr = (rgb5To8(cc & 0x1F) << 24) | (rgb5To8((cc >> 5) & 0x1F) << 16) | (rgb5To8((cc >> 10) & 0x1F) << 8) | rgb5To8(ca);
        uint32_t cd = (f.clearDepth == 0x7FFF) ? 0xFFFFFF : ((uint32_t)f.clearDepth << 9);
        uint32_t code = (ca == 0) ? 0 : (ca < 31) ? 2 + ((cc >> 24) & 0x3F) : 1;
        C3D_RenderTargetClear(tg, C3D_CLEAR_ALL, clr, cd | (code << 24));
        // Design 24: the low-resolution target gets the same clear (a memory fill: it runs before this frame's command list)
        bool lo = edgePass && edgeGroups && Pica3D::edgeLow && lowReady;
        if (lo) C3D_RenderTargetClear(lrt, C3D_CLEAR_ALL, clr, cd | (code << 24));
        C3D_FrameDrawOn(tg);
        C3D_SetViewport(0, 0, RTW, RTH);

        Pica3D::stage = 130;
        C3D_BindProgram(&program);
        // C3D_Mtx keeps each row as (w, z, y, x); clipFix is row-major (x, y, z, w)
        C3D_Mtx m;
        for (int r = 0; r < 4; r++) { m.r[r].x = clipFix[r * 4 + 0]; m.r[r].y = clipFix[r * 4 + 1]; m.r[r].z = clipFix[r * 4 + 2]; m.r[r].w = clipFix[r * 4 + 3]; }
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locClipFix, &m);
        C3D_AttrInfo *ai = C3D_GetAttrInfo();
        AttrInfo_Init(ai);
        AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 4);
        AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 4);
        AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
        C3D_BufInfo *bi = C3D_GetBufInfo();
        BufInfo_Init(bi);
        BufInfo_Add(bi, vbuf, sizeof(Vtx), 2, 0x10);
        BufInfo_Add(bi, tbuf, sizeof(VtxTc), 1, 0x2);

        for (int k = 2; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
        C3D_TexBind(1, &toonTex);
        bool highlight = f.disp3DCnt & BIT(1);
        C3D_CullFace(GPU_CULL_NONE);
        C3D_DepthMap(true, -1.0f, 0.0f);
        bool blend = f.disp3DCnt & BIT(3);
        // Batch state: depth mode, texture, texture environment (smaller depth is nearer, F5; depth-equal approximated, TEST T3)
        auto setup = [&](const Batch &bt) {
            C3D_DepthMap(!bt.wbuf, -1.0f, 0.0f);
            if (bt.tex) bindTexture(bt.tex, bt.wrap);
            setTexEnv(bt.tex != nullptr, bt.mode, highlight);
        };
        auto keepColour = []() { C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ZERO, GPU_ONE, GPU_ZERO, GPU_ONE); };
        // Full-screen rectangle under the stencil test the caller set: depth ALWAYS without depth write, colour kept, no alpha test
        auto drawRect = [&]() {
            setTexEnv(false, 0, false);
            C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
            C3D_AlphaTest(false, GPU_ALWAYS, 0);
            keepColour();
            C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
            st.drawCalls++;
        };
        // The clear-plane rectangle (design 16): LEQUAL passes where the stored depth is still the clear depth
        auto drawClearRect = [&]() {
            C3D_DepthMap(true, -1.0f, 0.0f);
            C3D_DepthTest(true, GPU_LEQUAL, GPU_WRITE_COLOR);
            C3D_AlphaTest(false, GPU_ALWAYS, 0);
            C3D_DrawArrays(GPU_TRIANGLES, rectFirst + 6, 6);
            st.drawCalls++;
        };

        // The main pass (design 24 draws it a second time into the low-resolution target)
        auto mainPass = [&]() {
        for (int b = 0; b < nb; b++) {
            const Batch &bt = batches[b];
            if (!bt.count) continue;
            GPU_TESTFUNC df = (Pica3D::debug & 1) ? GPU_ALWAYS : bt.equal ? GPU_LEQUAL : GPU_LESS;
            Pica3D::stage = 1000 + b;
            if (bt.kind == 1) {
                // P1: a new mask group clears the shadow bits; P2: the mask sets the shadow bit where its depth test fails
                if (bt.groupStart && !(Pica3D::debug & 128)) {   // debug 128/256/512: P1/a/b left out (mutation check of T6)
                    C3D_StencilTest(true, GPU_ALWAYS, 0, 0xFF, 0x80);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                    drawRect();
                }
                setup(bt);
                C3D_DepthTest(true, df, GPU_WRITE_COLOR);
                C3D_AlphaTest(false, GPU_ALWAYS, 0);
                keepColour();
                C3D_StencilTest(true, GPU_ALWAYS, 0x80, 0xFF, 0x80);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE, GPU_STENCIL_KEEP);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls++;
                continue;
            }
            if (bt.kind == 2) {
                uint32_t code = bt.opq ? 1 : 2 + (bt.id & 0x3F);
                // a: pixels whose stored depth is that of an opaque polygon with this ID (drawn so far) lose the shadow bit
                for (int o = 0; o < b && !(Pica3D::debug & 256); o++) {
                    const Batch &ob = batches[o];
                    if (ob.kind != 0 || ob.translucent || ob.id != bt.id || !ob.count) continue;
                    setup(ob);
                    C3D_DepthTest(true, GPU_EQUAL, GPU_WRITE_COLOR);
                    C3D_AlphaTest(true, GPU_GREATER, 0);
                    keepColour();
                    C3D_StencilTest(true, GPU_ALWAYS, 0, 0xFF, 0x80);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_ZERO);
                    C3D_DrawArrays(GPU_TRIANGLES, ob.first, ob.count);
                    st.drawCalls++;
                }
                // b: pixels last written by a translucent polygon with this ID lose it (translucent batches only)
                if (!bt.opq && !(Pica3D::debug & 512)) {
                    C3D_StencilTest(true, GPU_EQUAL, 0x80 | code, 0xFF, 0x80);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_ZERO);
                    drawRect();
                }
                setup(bt);
                C3D_DepthTest(true, df, (bt.opq || bt.newDepth) ? GPU_WRITE_ALL : GPU_WRITE_COLOR);
                C3D_AlphaTest(true, GPU_GREATER, 0);
                // c: shadow bit over stored alpha 0: replace; INVERT under 0x80 | code turns 0x80 into the code
                C3D_StencilTest(true, GPU_EQUAL, 0x80, 0xFF, 0x80 | code);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INVERT);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                // d: shadow bit set (the reference's bit 7 is 0): blend or replace, the code written and the shadow bit cleared
                C3D_StencilTest(true, GPU_NOTEQUAL, code, 0x80, 0xFF);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                if (blend && !bt.opq) C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_MAX, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA, GPU_ONE, GPU_ONE);
                else C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls += 2;
                continue;
            }
            setup(bt);
            C3D_AlphaTest(true, GPU_GREATER, 0);                  // alpha-0 pixels are never written (F5)
            if (!bt.translucent) {
                C3D_DepthTest(true, df, GPU_WRITE_ALL);
                C3D_StencilTest(true, GPU_ALWAYS, 1, 0xFF, 0x7F);      // opaque: code 1 (alpha non-zero, no translucent ID), shadow bit kept
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls++;
            }
            else {
                GPU_WRITEMASK wm = bt.newDepth ? GPU_WRITE_ALL : GPU_WRITE_COLOR;
                C3D_DepthTest(true, df, wm);
                // DS rule: a translucent pixel is not drawn where the stored pixel came from a translucent polygon with the same ID
                // (no double blending inside one translucent mesh); the stencil keeps that ID (SM64DS state of 2026-12-01, ID 22)
                uint32_t tag = 2 + (bt.id & 0x3F);
                // Draw B: over stored alpha 0 (code 0): replace; INVERT under the write mask sets the code to the tag
                C3D_StencilTest(true, GPU_EQUAL, 0, 0x7F, tag);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INVERT);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                // Draw A: over stored alpha non-zero from another ID: blend (colour by source alpha, alpha = max) or replace;
                // the pixels Draw B wrote now carry the tag and fail here, the ones it rejected fail the same depth and alpha tests
                C3D_StencilTest(true, GPU_NOTEQUAL, tag, 0x7F, 0x7F);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                if (blend) C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_MAX, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA, GPU_ONE, GPU_ONE);
                else C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls += 2;
            }
        }
        };
        mainPass();
        if (edgePass && edgeGroups) {
            // Edge-marking post-pass (design 17, revision 4). Stencil: bits 3-5 the owner's edge colour group, bit 7 the edge flag E; in EE
            // bits 0, 1, 2, 6 the per-direction "not covered" bits U_d; in E1 bit 0 the mark M and bits 6, 1, 2, 6 the per-direction kill bits. Debug bits (mutation checks of
            // T11-T14): 32768 no E1c, 65536 no ID test (mark by depth only), 131072 no row-383 strip, 262144 one colour, 33554432 border
            // colour 0 instead of the clear ID, 67108864 no EE (E at every owner-written pixel), 268435456 translations of two pixels instead of one (EE, geometry E1c);
            // 4194304 diagnostic: T2 drawn over the image; 17.2 (T15, T16): 8388608 plain edge colour with anti-aliasing, 134217728 B always opaque;
            // 17.3 (T11-T16): 16777216 geometry E1c, 536870912 the exact two-quad screen-space E1c (design 21), 1073741824 always screen-space E1c
            Pica3D::stage = 132;
            // Design 24: the context the edge passes run on. Low resolution: the main pass again on lrt, then everything below on lrt
            C3D_RenderTarget *ert = lo ? lrt : rt;
            const int EW = lo ? LW : RTW, EH = lo ? LH : RTH, ETS = lo ? 256 : 512;
            C3D_Tex &eTex = lo ? edgeTexL : edgeTex, &eBack = lo ? edgeBackL : edgeBack;
            EVtx *eQuads = lo ? edgeQuadsL : edgeQuads;
            bool &bTried = lo ? backLTried : backTried, &bReady = lo ? backLReady : backReady;
            if (lo) {
                Pica3D::stage = 131;
                C3D_FrameDrawOn(lrt);
                C3D_SetViewport(0, 0, LW, LH);
                mainPass();
                Pica3D::stage = 132;   // the watchdog's last step: the edge passes, not the last main-pass batch
                st.edgeLow++;
            }
            uint32_t cid = (f.clearColor >> 24) & 0x3F;
            auto idColour = [](uint32_t id) { uint32_t g = (id & 0x3F) * 4; return 0xFF000000u | (g << 16) | (g << 8) | g; };
            auto blendReplace = []() { C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO); };
            auto owner = [](const Batch &bt) { return bt.count && bt.kind == 0 && (!bt.translucent || bt.opq); };
            auto writer = [](const Batch &bt) {   // a depth-writing batch (E1c)
                return bt.count && ((bt.kind == 0 && (!bt.translucent || bt.newDepth)) || (bt.kind == 2 && (bt.opq || bt.newDepth)));
            };
            // Design 17.3: the screen-space E1c compares stored depths, as NooDS; the geometry E1c re-draws the depth-writing batches,
            // which gives the same kill bits except where a batch fragment was not stored (DE1, DE4) and at DE7 pixels. Frames with DE1
            // or DE4 batches always take the screen-space E1c; other frames the cheaper one: the screen-space E1c costs a fixed fill (two
            // full-screen quads per direction), the geometry E1c four times the area of the depth-writing batches (geoArea: in pixels
            // of the 512 x 384 image, overlaps counted; a vertex with w <= 0 counts as unbounded). Debug 16777216: always geometry,
            // 1073741824: always screen space
            float geoArea = 0;
            for (int b = 0; b < nb && geoArea < 1e9f; b++) {
                const Batch &bt = batches[b];
                if (!writer(bt)) continue;
                for (int k = bt.first; k + 2 < bt.first + bt.count; k += 3) {
                    const Vtx &v0 = vbuf[k], &v1 = vbuf[k + 1], &v2 = vbuf[k + 2];
                    if (!(v0.w > 0.0f && v1.w > 0.0f && v2.w > 0.0f)) { geoArea = 1e9f; break; }
                    float x0 = v0.x / v0.w, y0 = v0.y / v0.w;
                    float cr = (v1.x / v1.w - x0) * (v2.y / v2.w - y0) - (v2.x / v2.w - x0) * (v1.y / v1.w - y0);
                    geoArea += std::fabs(cr) * (0.5f * 256.0f * 192.0f);
                }
            }
            bool screenE1c = (Pica3D::debug & 1073741824) || (!(Pica3D::debug & 16777216) && (edgeDE14 || geoArea * GEO_E1C_COST > SCREEN_E1C_COST));
            st.edgeArea += (uint32_t)std::min(geoArea * 100.0f / (512.0f * 384.0f), 100000.0f);
            if (screenE1c) st.edgeScreen++;
            // Main program with the clip-fix matrix translated by (tx, ty) in clip units per w, and its vertex layout
            auto bindMain = [&](float tx, float ty) {
                C3D_BindProgram(&program);
                C3D_Mtx m;
                for (int r = 0; r < 4; r++) {
                    m.r[r].x = clipFix[r * 4 + 0]; m.r[r].y = clipFix[r * 4 + 1]; m.r[r].z = clipFix[r * 4 + 2];
                    m.r[r].w = clipFix[r * 4 + 3] + clipFix[r * 4 + 0] * tx + clipFix[r * 4 + 1] * ty;
                }
                C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locClipFix, &m);
                C3D_AttrInfo *ai = C3D_GetAttrInfo();
                AttrInfo_Init(ai);
                AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 4);
                AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 4);
                AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
                C3D_BufInfo *bi = C3D_GetBufInfo();
                BufInfo_Init(bi);
                BufInfo_Add(bi, vbuf, sizeof(Vtx), 2, 0x10);
                BufInfo_Add(bi, tbuf, sizeof(VtxTc), 1, 0x2);
                C3D_TexBind(1, &toonTex);
            };
            // Screen-space quad program with T2 on units 0 and 1
            auto bindQuad = [&]() {
                C3D_BindProgram(&edgeProgram);
                C3D_Mtx m;   // the quads are in the main geometry's clip space (w = 1), so through the same fix matrix
                for (int r = 0; r < 4; r++) { m.r[r].x = clipFix[r * 4 + 0]; m.r[r].y = clipFix[r * 4 + 1]; m.r[r].z = clipFix[r * 4 + 2]; m.r[r].w = clipFix[r * 4 + 3]; }
                C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locEdgeProj, &m);
                C3D_AttrInfo *ai = C3D_GetAttrInfo();
                AttrInfo_Init(ai);
                AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 3);
                AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 2);
                AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
                C3D_BufInfo *bi = C3D_GetBufInfo();
                BufInfo_Init(bi);
                BufInfo_Add(bi, eQuads, sizeof(EVtx), 3, 0x210);
                C3D_TexBind(0, &eTex);
                C3D_TexBind(1, &eTex);
                C3D_DepthMap(true, -1.0f, 0.0f);
            };
            // Full-screen rectangle that only changes the stencil (colour kept, depth ALWAYS without write)
            // Stencil-only draws: no colour or depth write (as fast as writing the colour back through the blend, measured on T11)
            auto stencilOnly = [](GPU_TESTFUNC depthFunc) { C3D_DepthTest(true, depthFunc, (GPU_WRITEMASK)0); };
            float shiftPx = (Pica3D::debug & 268435456) ? 2.0f : 1.0f;
            auto stencilRect = [&](GPU_TESTFUNC func, int ref, int inMask, int wrMask) {
                C3D_StencilTest(true, func, ref, inMask, wrMask);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                setTexEnv(false, 0, false);
                C3D_AlphaTest(false, GPU_ALWAYS, 0);
                stencilOnly(GPU_ALWAYS);
                C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
                st.drawCalls++;
            };
            // E0: the ID image T2 on a frame buffer sharing the main depth/stencil buffer; the stencil gets the owner's ID
            C3D_FrameBuf t2 = ert->frameBuf;
            C3D_FrameBufColor(&t2, eTex.data, GPU_RB_RGBA8);
            C3D_SetFrameBuf(&t2);
            C3D_SetViewport(0, 0, EW, EH);
            // C3D_GetTexEnv marks a stage for upload: every change goes through it (a kept pointer changes nothing on the GPU)
            setTexEnv(false, 0, false);
            C3D_TexEnv *e3 = C3D_GetTexEnv(3);
            C3D_TexEnvInit(e3);
            C3D_TexEnvSrc(e3, C3D_RGB, GPU_CONSTANT, GPU_CONSTANT, GPU_CONSTANT);
            C3D_TexEnvFunc(e3, C3D_RGB, GPU_REPLACE);
            C3D_TexEnvColor(e3, idColour(cid));
            C3D_DepthMap(true, -1.0f, 0.0f);
            C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
            C3D_AlphaTest(false, GPU_ALWAYS, 0);
            blendReplace();
            // Stencil reset to 0: a pixel no owner writes (clear plane; DE1 / DE4: a transNewDepth or depth-writing shadow pixel whose depth
            // no owner matches) keeps every U_d clear and so never gets E (NooDS: the clear plane has edge bit 0)
            C3D_StencilTest(true, GPU_ALWAYS, 0, 0xFF, 0xFF);
            C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
            C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
            st.drawCalls++;
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (!owner(bt)) continue;
                setup(bt);
                C3D_TexEnvColor(C3D_GetTexEnv(3), idColour(bt.id));
                C3D_DepthTest(true, GPU_EQUAL, GPU_WRITE_COLOR);
                if (bt.translucent) C3D_AlphaTest(true, GPU_GEQUAL, 0xF8);   // only the full-alpha texels are opaque writes
                else C3D_AlphaTest(true, GPU_GREATER, 0);
                blendReplace();
                C3D_StencilTest(true, GPU_ALWAYS, 0x47 | (bt.id & 0x38), 0xFF, 0x7F);   // U_d set for EE and the group, on depth pass only
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls++;
            }
            C3D_TexEnvInit(C3D_GetTexEnv(3));
            C3D_FrameDrawOn(ert);   // flushes T2 (citro3d, after draws) and returns to the main target
            // EE: the edge flag E (bit 7) where some neighbour is not covered by the geometry (no texture, no alpha test) of an owner
            // batch with the pixel's ID. Per direction d the owner batches, translated by -d, clear U_d (bit 0x01, 0x02, 0x04, 0x40) where
            // their ID equals T2 at the fragment's own pixel (the ID test in the combiner, as E1d's, against the batch's constant 4 * id);
            // then one rectangle sets E where some U_d is still set and clears the U bits everywhere. Debug 67108864 (no EE) leaves out the
            // translated draws: every U_d stays set, so E is set at every pixel an owner wrote
            // Design 20 (G): EE only for owner batches that can leave holes (a texture with a texel's alpha below 255), that test
            // depth EQUAL (decals over other geometry) or that may intersect another surface q can show (G2: screen boxes, widened by
            // two samples, and stored-depth ranges overlap): a batch of another ID, a same-ID batch that stores depth without its ID
            // (DE1 translucent new-depth, DE4 shadow depth writers: T2 keeps the clear ID there), or the clear plane when the clear
            // depth is below the maximum and the batch reaches it (ID other than the clear ID). Any other owner batch covers every pixel
            // of its geometry with its own ID, and a neighbour q of an interior pixel p showing another surface lies wholly in front of it
            // (depth(q) < depth(p): no mark) or cannot show there; so leaving its U_d set (E everywhere) marks nothing NooDS would not
            // (DE12). Stored depth: z / w, or clip z for W-buffer batches (both interpolate between the vertex values); a vertex with
            // w <= 0 makes the box unbounded. Debug bit 31 (p3ddebug = -2147483648): EE for every owner batch (before design 20)
            static float bbox[4096][6];   // x0, y0, x1, y1 (NDC), d0, d1 (stored depth)
            static bool cross[4096];
            int nOwn = 0;
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                cross[b] = false;
                float *r = bbox[b];
                r[0] = r[1] = r[4] = 1e30f; r[2] = r[3] = r[5] = -1e30f;
                if (!bt.count) continue;
                if (owner(bt)) nOwn++;
                for (int k = bt.first; k < bt.first + bt.count; k++) {
                    const Vtx &v = vbuf[k];
                    if (!(v.w > 0.0f)) { r[0] = r[1] = r[4] = -1e30f; r[2] = r[3] = r[5] = 1e30f; break; }
                    float x = v.x / v.w, y = v.y / v.w, d = bt.wbuf ? v.z : v.z / v.w;
                    r[0] = std::min(r[0], x); r[2] = std::max(r[2], x); r[1] = std::min(r[1], y); r[3] = std::max(r[3], y);
                    r[4] = std::min(r[4], d); r[5] = std::max(r[5], d);
                }
                // Two samples of 512 x 384 in NDC (the EE / E1 translation plus rounding)
                r[0] -= 4.0f / EW; r[2] += 4.0f / EW; r[1] -= 4.0f / EH; r[3] += 4.0f / EH;
            }
            const float clearZ = vbuf[rectFirst + 6].z;   // the clear-plane rectangle's stored depth
            if (nOwn > 1024) for (int b = 0; b < nb; b++) cross[b] = true;   // bounded pair test: many batches take EE everywhere
            else for (int a = 0; a < nb; a++) {
                if (!owner(batches[a])) continue;
                const float *ra = bbox[a];
                if (cdepth < 0xFFFFFF && batches[a].id != cid && ra[4] <= clearZ + 1.0f / 65536) { cross[a] = true; continue; }
                for (int b = 0; b < nb && !cross[a]; b++) {
                    const Batch &bt = batches[b];
                    if (b == a || !bt.count) continue;
                    if (bt.id == batches[a].id && !(writer(bt) && (bt.translucent || bt.kind == 2))) continue;
                    const float *rb = bbox[b];
                    if (ra[0] <= rb[2] && rb[0] <= ra[2] && ra[1] <= rb[3] && rb[1] <= ra[3] && ra[4] <= rb[5] && rb[4] <= ra[5]) cross[a] = true;
                }
            }
            auto eeNeeded = [&](int b) { const Batch &bt = batches[b]; return bt.holes || bt.equal || cross[b] || ((unsigned)Pica3D::debug & 0x80000000u); };
            if (!(Pica3D::debug & 67108864)) {
                static const int uncoveredBit[4] = { 0x01, 0x02, 0x04, 0x40 };
                edgeTexProj = eTex;
                edgeTexProj.param = (eTex.param & ~GPU_TEXTURE_MODE(7)) | GPU_TEXTURE_MODE(GPU_TEX_PROJECTION);
                for (int dir = 0; dir < 4; dir++) {
                    float tx = -2.0f * shiftPx * edgeDirs[dir][0] / EW, ty = 2.0f * shiftPx * edgeDirs[dir][1] / EH;
                    C3D_BindProgram(&eeProgram);
                    C3D_Mtx m;   // the clip-fix matrix translated as in bindMain (the same outpos as the other translated draws)
                    for (int r = 0; r < 4; r++) {
                        m.r[r].x = clipFix[r * 4 + 0]; m.r[r].y = clipFix[r * 4 + 1]; m.r[r].z = clipFix[r * 4 + 2];
                        m.r[r].w = clipFix[r * 4 + 3] + clipFix[r * 4 + 0] * tx + clipFix[r * 4 + 1] * ty;
                    }
                    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locEeClipFix, &m);
                    C3D_FVUnifSet(GPU_VERTEX_SHADER, locEeShift, tx, ty, 0.0f, 0.0f);
                    C3D_AttrInfo *ai = C3D_GetAttrInfo();
                    AttrInfo_Init(ai);
                    AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 4);
                    AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 4);
                    AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
                    C3D_BufInfo *bi = C3D_GetBufInfo();
                    BufInfo_Init(bi);
                    BufInfo_Add(bi, vbuf, sizeof(Vtx), 2, 0x10);
                    BufInfo_Add(bi, tbuf, sizeof(VtxTc), 1, 0x2);
                    C3D_TexBind(0, &edgeTexProj);
                    // RGB = sat(4 (T2 - c)), alpha = sat(4 (c - T2)) (G channels), both x4 twice more, then alpha + R: 0 iff the IDs are equal
                    for (int k = 0; k < 4; k++) {
                        C3D_TexEnv *e = C3D_GetTexEnv(k);
                        C3D_TexEnvInit(e);
                        if (k == 0) {
                            C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE0, GPU_CONSTANT, GPU_PRIMARY_COLOR);
                            C3D_TexEnvFunc(e, C3D_RGB, GPU_SUBTRACT);
                            C3D_TexEnvSrc(e, C3D_Alpha, GPU_CONSTANT, GPU_TEXTURE0, GPU_PRIMARY_COLOR);
                            C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_ALPHA);
                            C3D_TexEnvFunc(e, C3D_Alpha, GPU_SUBTRACT);
                        }
                        if (k == 3) {
                            C3D_TexEnvSrc(e, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                            C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_ALPHA, GPU_TEVOP_A_SRC_R, GPU_TEVOP_A_SRC_ALPHA);
                            C3D_TexEnvFunc(e, C3D_Alpha, GPU_ADD);
                        }
                        else C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                    }
                    C3D_DepthMap(true, -1.0f, 0.0f);
                    C3D_AlphaTest(true, GPU_LESS, 0x80);
                    stencilOnly(GPU_ALWAYS);
                    C3D_StencilTest(true, GPU_ALWAYS, 0, 0xFF, uncoveredBit[dir]);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                    for (int b = 0; b < nb; b++) {
                        const Batch &bt = batches[b];
                        if (!owner(bt) || !eeNeeded(b)) continue;
                        C3D_TexEnvColor(C3D_GetTexEnv(0), idColour(bt.id));
                        C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                        st.drawCalls++;
                    }
                }
                C3D_TexEnvInit(C3D_GetTexEnv(2));
                C3D_TexEnvInit(C3D_GetTexEnv(3));
                bindMain(0, 0);
            }
            // E where some U_d is set (the test EQUAL 0 under 0x47 fails): REPLACE writes 0x80 under 0xC7 (E set, U cleared); where all
            // four are clear ZERO leaves E clear. M (bit 0) and the kill bits 1, 2, 6 of E1 start clear; the group bits 3-5 stay
            C3D_StencilTest(true, GPU_EQUAL, 0x80, 0x47, 0xC7);
            C3D_StencilOp(GPU_STENCIL_REPLACE, GPU_STENCIL_KEEP, GPU_STENCIL_ZERO);
            setTexEnv(false, 0, false);
            C3D_AlphaTest(false, GPU_ALWAYS, 0);
            stencilOnly(GPU_ALWAYS);
            C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
            st.drawCalls++;
            // E1: per direction, kill bit K_d (bits 6, 1, 2, then 6 again) where a depth-writing fragment of q = p + d is not behind p, then
            // M (bit 0) where E, not K_d and id(q) != id(p). Bits 1, 2 and 6 are clear after EE; bit 6 is cleared again before the last
            // direction. The clear plane needs no draw: a clear-plane pixel has the clear ID, like its clear neighbours, and its polygon
            // neighbours kill it in E1c
            static const int killBit[4] = { 0x40, 0x02, 0x04, 0x40 };
            eTex.border = (Pica3D::debug & 33554432) ? 0xFF000000u : idColour(cid);
            // Design 17.2: with anti-aliasing (bit 4; debug 8388608 keeps the plain edge colour) E1 draws on the frame buffer of B, whose
            // colour only E1d writes: at the pixel where M is set first, the 3D image at that direction's neighbour q (rtTex on unit 2)
            bool aa = (f.disp3DCnt & BIT(4)) && !(Pica3D::debug & 8388608);
            if (aa && !bTried) {
                bTried = true;
                { HeapGuard g; bReady = C3D_TexInitVRAM(&eBack, ETS, ETS, GPU_RGBA8); }
                if (bReady) { C3D_TexSetFilter(&eBack, GPU_NEAREST, GPU_NEAREST); C3D_TexSetWrap(&eBack, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE); }
            }
            if (aa && !bReady) { aa = false; st.edgeDE2b++; }
            if (aa) {
                rtTex = eTex;   // the 512 x 512 RGBA8 parameters (nearest, clamp to border); the data is the main colour buffer
                rtTex.data = ert->frameBuf.colorBuf;
                // Border (q outside the image): the clear colour with the clear alpha (ABGR, as the E2 constants)
                uint32_t cc = f.clearColor;
                rtTex.border = (rgb5To8((cc >> 16) & 0x1F) << 24) | (rgb5To8((cc >> 10) & 0x1F) << 16) | (rgb5To8((cc >> 5) & 0x1F) << 8) | rgb5To8(cc & 0x1F);
                C3D_FrameBuf bfb = ert->frameBuf;
                C3D_FrameBufColor(&bfb, eBack.data, GPU_RB_RGBA8);
                C3D_SetFrameBuf(&bfb);
                C3D_SetViewport(0, 0, EW, EH);
            }
            for (int dir = 0; dir < 4; dir++) {
                int dx = edgeDirs[dir][0], dy = edgeDirs[dir][1], kb = killBit[dir];
                if (dir == 3) stencilRect(GPU_ALWAYS, 0, 0xFF, 0x40);
                // c
                if (!(Pica3D::debug & 32768) && screenE1c) {
                    // Design 17.3: E1c in screen space, K_d where depth(q) <= depth(p) on the 24-bit depth buffer read as RGBA8 (G bits
                    // 16-23, B bits 8-15, A bits 0-7, R the stencil). Design 21 (S1): one quad, K_d where hi16(q) <= hi16(p) (DE13: q behind
                    // p by less than 256 units with equal hi16 is killed). Debug 536870912: the exact 24-bit comparison of 17.3 (quad A:
                    // hi16(q) < hi16(p); quad B: hi16 equal and lo(q) <= lo(p))
                    bool exact = (Pica3D::debug & 536870912) != 0;
                    bindQuad();
                    depthTex = eTex;
                    depthTex.data = ert->frameBuf.depthBuf;
                    depthTex.border = 0xFFFFFFFFu;   // q outside the image: the farthest depth, no kill
                    C3D_TexBind(0, &depthTex);
                    C3D_TexBind(1, &depthTex);
                    stencilOnly(GPU_ALWAYS);
                    C3D_StencilTest(true, GPU_ALWAYS, kb, 0xFF, kb);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                    for (int quad = 0; quad < (exact ? 2 : 1); quad++) {
                        for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
                        if (quad == 0 && !exact) {
                            // stage 0: RGB = 4 (q - p) (G: t1 = [Gq > Gp], B: u1 = [Bq > Bp]), alpha = 4 (Gp - Gq) (t2 = [Gq < Gp]);
                            // stages 1, 2: x8 (binary); stage 3: alpha = u1 (1 - t2) + t1, 1 iff hi16(q) > hi16(p); kill where it is 0
                            for (int k = 0; k < 4; k++) {
                                C3D_TexEnv *e = C3D_GetTexEnv(k);
                                if (k == 0) {
                                    C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE1, GPU_TEXTURE0, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_RGB, GPU_SUBTRACT);
                                    C3D_TexEnvSrc(e, C3D_Alpha, GPU_TEXTURE0, GPU_TEXTURE1, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_ALPHA);
                                    C3D_TexEnvFunc(e, C3D_Alpha, GPU_SUBTRACT);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k < 3) {
                                    C3D_TexEnvSrc(e, C3D_Both, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_Both, GPU_ADD);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else {
                                    C3D_TexEnvSrc(e, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PREVIOUS);
                                    C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_B, GPU_TEVOP_A_ONE_MINUS_SRC_ALPHA, GPU_TEVOP_A_SRC_G);
                                    C3D_TexEnvFunc(e, C3D_Alpha, GPU_MULTIPLY_ADD);
                                }
                            }
                            C3D_AlphaTest(true, GPU_LESS, 0x80);
                        }
                        else if (quad == 0) {
                            // stage 0: RGB = 4 (p - q) (G: a-, B: b-), alpha = 4 (Gq - Gp) (a+); stages 1, 2: x8 (binary t2, u2, t1);
                            // stage 3: alpha = sat(t2 + u2) * (1 - t1)
                            for (int k = 0; k < 4; k++) {
                                C3D_TexEnv *e = C3D_GetTexEnv(k);
                                if (k == 0) {
                                    C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE0, GPU_TEXTURE1, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_RGB, GPU_SUBTRACT);
                                    C3D_TexEnvSrc(e, C3D_Alpha, GPU_TEXTURE1, GPU_TEXTURE0, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_ALPHA);
                                    C3D_TexEnvFunc(e, C3D_Alpha, GPU_SUBTRACT);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k < 3) {
                                    C3D_TexEnvSrc(e, C3D_Both, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_Both, GPU_ADD);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else {
                                    C3D_TexEnvSrc(e, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PREVIOUS);
                                    C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_B, GPU_TEVOP_A_ONE_MINUS_SRC_ALPHA);
                                    C3D_TexEnvFunc(e, C3D_Alpha, GPU_ADD_MULTIPLY);
                                }
                            }
                            C3D_AlphaTest(true, GPU_GEQUAL, 0x80);
                        }
                        else {
                            // stage 0: RGB = 4 (q - p), to the combiner buffer; alpha = 4 (Aq - Ap) (c+); stage 1: RGB = 4 (p - q);
                            // stage 2: RGB = 4 (previous + buffer) = 16 |q - p|; stage 3: x8 (128 |q - p|, 512 c+); stage 4: RGB =
                            // sat(G + B); stage 5: alpha = sat(that + alpha), 0 iff hi16 equal and lo(q) <= lo(p), else at least 0x80
                            C3D_TexEnvBufUpdate(C3D_RGB, 1 << 0);
                            for (int k = 0; k < 6; k++) {
                                C3D_TexEnv *e = C3D_GetTexEnv(k);
                                if (k == 0) {
                                    C3D_TexEnvSrc(e, C3D_Both, GPU_TEXTURE1, GPU_TEXTURE0, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_Both, GPU_SUBTRACT);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k == 1) {
                                    C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE0, GPU_TEXTURE1, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_RGB, GPU_SUBTRACT);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k == 2) {
                                    C3D_TexEnvSrc(e, C3D_RGB, GPU_PREVIOUS, GPU_PREVIOUS_BUFFER, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_RGB, GPU_ADD);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k == 3) {
                                    C3D_TexEnvSrc(e, C3D_Both, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvFunc(e, C3D_Both, GPU_ADD);
                                    C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                                }
                                else if (k == 4) {
                                    C3D_TexEnvSrc(e, C3D_RGB, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvOpRgb(e, GPU_TEVOP_RGB_SRC_G, GPU_TEVOP_RGB_SRC_B, GPU_TEVOP_RGB_SRC_COLOR);
                                    C3D_TexEnvFunc(e, C3D_RGB, GPU_ADD);
                                }
                                else {
                                    C3D_TexEnvSrc(e, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                                    C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_R, GPU_TEVOP_A_SRC_ALPHA, GPU_TEVOP_A_SRC_ALPHA);
                                    C3D_TexEnvFunc(e, C3D_Alpha, GPU_ADD);
                                }
                            }
                            C3D_AlphaTest(true, GPU_LESS, 0x80);
                        }
                        C3D_DrawArrays(GPU_TRIANGLE_STRIP, dir * 4, 4);
                        st.drawCalls++;
                        if (dir == 3) { C3D_DrawArrays(GPU_TRIANGLE_STRIP, 16, 4); st.drawCalls++; }
                        C3D_TexEnvBufUpdate(C3D_RGB, 0);
                    }
                    for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
                    bindMain(0, 0);
                }
                else if (!(Pica3D::debug & 32768)) {
                    // Geometry E1c: the depth-writing batches translated by -d, depth LEQUAL
                    bindMain(-2.0f * shiftPx * dx / EW, 2.0f * shiftPx * dy / EH);
                    C3D_StencilTest(true, GPU_ALWAYS, kb, 0xFF, kb);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                    for (int b = 0; b < nb; b++) {
                        const Batch &bt = batches[b];
                        if (!writer(bt)) continue;
                        setup(bt);
                        C3D_AlphaTest(true, GPU_GREATER, 0);
                        stencilOnly(GPU_LEQUAL);
                        C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                        st.drawCalls++;
                    }
                }
                // d: the ID test on T2 (units 0 and 1) in one quad: RGB = sat(4 (q - p)), alpha = sat(4 (p - q)), both x4 twice more,
                // then alpha = alpha + R (one ID step, 4/255, times 64 saturates to 1)
                bindQuad();
                C3D_AlphaTest(!(Pica3D::debug & 65536), GPU_GEQUAL, 0x80);
                if (aa) {
                    // Only where M is still clear (the first marking direction writes B): EQUAL 0x80 under 0x81 | K, INVERT under 0x01 sets M;
                    // the colour (RGB of stage 3: the 3D image at q) is written to B
                    C3D_TexBind(2, &rtTex);
                    C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
                    blendReplace();
                    C3D_StencilTest(true, GPU_EQUAL, 0x80, 0x81 | kb, 0x01);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INVERT);
                }
                else {
                    stencilOnly(GPU_ALWAYS);
                    C3D_StencilTest(true, GPU_EQUAL, 0x81, 0x80 | kb, 0x01);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                }
                for (int k = 0; k < 4; k++) {
                    C3D_TexEnv *e = C3D_GetTexEnv(k);
                    C3D_TexEnvInit(e);
                    if (k == 0) {
                        C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE1, GPU_TEXTURE0, GPU_PRIMARY_COLOR);
                        C3D_TexEnvFunc(e, C3D_RGB, GPU_SUBTRACT);
                        C3D_TexEnvSrc(e, C3D_Alpha, GPU_TEXTURE0, GPU_TEXTURE1, GPU_PRIMARY_COLOR);
                        C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_G, GPU_TEVOP_A_SRC_ALPHA);
                        C3D_TexEnvFunc(e, C3D_Alpha, GPU_SUBTRACT);
                    }
                    if (k == 3) {
                        C3D_TexEnvSrc(e, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PRIMARY_COLOR);
                        C3D_TexEnvOpAlpha(e, GPU_TEVOP_A_SRC_ALPHA, GPU_TEVOP_A_SRC_R, GPU_TEVOP_A_SRC_ALPHA);
                        C3D_TexEnvFunc(e, C3D_Alpha, GPU_ADD);
                        if (aa) {
                            C3D_TexEnvSrc(e, C3D_RGB, GPU_TEXTURE2, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
                            C3D_TexEnvFunc(e, C3D_RGB, GPU_REPLACE);
                        }
                    }
                    else C3D_TexEnvScale(e, C3D_Both, GPU_TEVSCALE_4);
                }
                if (aa) {
                    // The alpha of B: stage 3 alpha A (0 or 1, the ID test) goes to the combiner buffer, which stage 5 reads (a stage
                    // output reaches the buffer input two stages later); stage 4 P = sat(8 alpha(q)); stage 5 (P + 0x80) * A: 0 fails
                    // the alpha test as before, 0x80 where alpha(q) is 0 (NooDS does not blend there), at least 0xC0 elsewhere
                    C3D_TexEnvBufUpdate(C3D_Alpha, 1 << 3);
                    C3D_TexEnv *e4 = C3D_GetTexEnv(4);
                    C3D_TexEnvInit(e4);
                    C3D_TexEnvSrc(e4, C3D_Alpha, GPU_TEXTURE2, GPU_TEXTURE2, GPU_PRIMARY_COLOR);
                    C3D_TexEnvFunc(e4, C3D_Alpha, GPU_ADD);
                    C3D_TexEnvScale(e4, C3D_Alpha, GPU_TEVSCALE_4);
                    C3D_TexEnv *e5 = C3D_GetTexEnv(5);
                    C3D_TexEnvInit(e5);
                    C3D_TexEnvSrc(e5, C3D_Alpha, GPU_PREVIOUS, GPU_CONSTANT, GPU_PREVIOUS_BUFFER);
                    C3D_TexEnvFunc(e5, C3D_Alpha, GPU_ADD_MULTIPLY);
                    C3D_TexEnvColor(e5, 0x80000000u);
                }
                C3D_DrawArrays(GPU_TRIANGLE_STRIP, dir * 4, 4);
                st.drawCalls++;
                if (dir == 3 && !(Pica3D::debug & 131072)) { C3D_DrawArrays(GPU_TRIANGLE_STRIP, 16, 4); st.drawCalls++; }
                C3D_TexEnvInit(C3D_GetTexEnv(2));
                C3D_TexEnvInit(C3D_GetTexEnv(3));
                if (aa) { C3D_TexEnvInit(C3D_GetTexEnv(4)); C3D_TexEnvInit(C3D_GetTexEnv(5)); C3D_TexEnvBufUpdate(C3D_Alpha, 0); }
                bindMain(0, 0);
            }
            if (aa) {
                // citro3d cannot unbind units 1 and 2 (C3D_TexBind reads tex->param: NULL faulted at 0xC on the console), so unit 2 is
                // parked on the 32 x 8 toon table (no combiner stage reads TEXTURE2 outside E1d; its fetches stay in the texture cache)
                C3D_TexBind(2, &toonTex);
                C3D_FrameDrawOn(ert);   // flushes B and returns to the main target (as after E0)
            }
            // E2: the edge colour of the owner's group where M is set; with anti-aliasing (17.2) blended with B as NooDS blends a marked
            // pixel (edge alpha 0x20) with its back layer: (32 edge + 31 back) / 63, here edge * 130 / 255 + B * 125 / 255, alpha 255;
            // where the back alpha was 0 (B.a 0x80) the plain edge colour with alpha 130 / 255 (NooDS: only the edge alpha 0x20)
            if (lo) {
                // Design 24: E2 writes the mark image (the colour buffer of a frame buffer sharing lrt's depth/stencil), cleared to 0 first
                C3D_FrameBuf mfb = lrt->frameBuf;
                C3D_FrameBufColor(&mfb, markTexL.data, GPU_RB_RGBA8);
                C3D_SetFrameBuf(&mfb);
                C3D_SetViewport(0, 0, LW, LH);
                setTexEnv(false, 0, false);
                C3D_TexEnv *z0 = C3D_GetTexEnv(0);
                C3D_TexEnvSrc(z0, C3D_Both, GPU_CONSTANT, GPU_CONSTANT, GPU_CONSTANT);
                C3D_TexEnvFunc(z0, C3D_Both, GPU_REPLACE);
                C3D_TexEnvColor(z0, 0);
                C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
                C3D_AlphaTest(false, GPU_ALWAYS, 0);
                C3D_StencilTest(false, GPU_ALWAYS, 0, 0, 0);
                blendReplace();
                C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
                st.drawCalls++;
            }
            bool oneColour = (Pica3D::debug & 262144) != 0;
            if (!oneColour) {
                oneColour = true;
                for (int g = 1; g < 8; g++) if ((f.edgeColor[g] & 0x7FFF) != (f.edgeColor[0] & 0x7FFF)) oneColour = false;
            }
            for (int g = 0; g < (oneColour ? 1 : 8); g++) {
                if (!oneColour && !(edgeGroups & (1u << g))) continue;   // only the groups of owner batches can be marked
                uint16_t c = f.edgeColor[g];
                uint32_t col = 0xFF000000u | (rgb5To8((c >> 10) & 0x1F) << 16) | (rgb5To8((c >> 5) & 0x1F) << 8) | rgb5To8(c & 0x1F);
                if (aa) {
                    bindQuad();
                    C3D_TexBind(0, &eBack);
                    // s = sat(16 (B.a - 0x90)): 0 where alpha(q) was 0 (B.a 0x80), 1 elsewhere (B.a at least 0xC0); debug 134217728
                    // s = 1 (B taken as opaque, the first 17.2 build); w = s * 125/255; RGB = B w + edge (1 - w), alpha = w + 130/255
                    // (NooDS sets only the edge alpha 0x20 where the back alpha is 0, and blends opaque alphas to opaque)
                    for (int k = 0; k < 4; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
                    C3D_TexEnv *e0 = C3D_GetTexEnv(0);
                    C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
                    C3D_TexEnvFunc(e0, C3D_RGB, GPU_REPLACE);
                    C3D_TexEnvSrc(e0, C3D_Alpha, GPU_TEXTURE0, GPU_CONSTANT, GPU_PRIMARY_COLOR);
                    C3D_TexEnvFunc(e0, C3D_Alpha, GPU_SUBTRACT);
                    C3D_TexEnvScale(e0, C3D_Alpha, GPU_TEVSCALE_4);
                    C3D_TexEnvColor(e0, (Pica3D::debug & 134217728) ? 0u : 0x90000000u);
                    C3D_TexEnvScale(C3D_GetTexEnv(1), C3D_Alpha, GPU_TEVSCALE_4);
                    C3D_TexEnv *e2 = C3D_GetTexEnv(2);
                    C3D_TexEnvSrc(e2, C3D_Alpha, GPU_PREVIOUS, GPU_CONSTANT, GPU_PRIMARY_COLOR);
                    C3D_TexEnvFunc(e2, C3D_Alpha, GPU_MODULATE);
                    C3D_TexEnvColor(e2, 125u << 24);
                    C3D_TexEnv *e3 = C3D_GetTexEnv(3);
                    C3D_TexEnvSrc(e3, C3D_RGB, GPU_PREVIOUS, GPU_CONSTANT, GPU_PREVIOUS);
                    C3D_TexEnvOpRgb(e3, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_COLOR, GPU_TEVOP_RGB_SRC_ALPHA);
                    C3D_TexEnvFunc(e3, C3D_RGB, GPU_INTERPOLATE);
                    C3D_TexEnvSrc(e3, C3D_Alpha, GPU_PREVIOUS, GPU_CONSTANT, GPU_PRIMARY_COLOR);
                    C3D_TexEnvFunc(e3, C3D_Alpha, GPU_ADD);
                    C3D_TexEnvColor(e3, (col & 0x00FFFFFFu) | (130u << 24));
                }
                else {
                    setTexEnv(false, 0, false);
                    C3D_TexEnv *e0 = C3D_GetTexEnv(0);
                    C3D_TexEnvSrc(e0, C3D_Both, GPU_CONSTANT, GPU_CONSTANT, GPU_CONSTANT);
                    C3D_TexEnvFunc(e0, C3D_Both, GPU_REPLACE);
                    C3D_TexEnvColor(e0, col);
                }
                C3D_DepthMap(true, -1.0f, 0.0f);
                C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
                C3D_AlphaTest(false, GPU_ALWAYS, 0);
                blendReplace();
                C3D_StencilTest(true, GPU_EQUAL, (g << 3) | 1, oneColour ? 0x01 : 0x39, 0);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_KEEP);
                if (aa) C3D_DrawArrays(GPU_TRIANGLE_STRIP, 0, 4);   // quad 0: the whole image, texture coordinate 0 at p
                else C3D_DrawArrays(GPU_TRIANGLES, rectFirst, 6);
                st.drawCalls++;
            }
            if (aa) { for (int k = 1; k < 4; k++) C3D_TexEnvInit(C3D_GetTexEnv(k)); bindMain(0, 0); }
            if (Pica3D::debug & 4194304) {
                // Diagnostic: T2 itself over the image (grey 4 * ID)
                bindQuad();
                C3D_TexEnv *e0 = C3D_GetTexEnv(0);
                C3D_TexEnvInit(e0);
                C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
                C3D_TexEnvSrc(e0, C3D_Alpha, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
                C3D_TexEnvInit(C3D_GetTexEnv(1));
                C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
                C3D_AlphaTest(false, GPU_ALWAYS, 0);
                C3D_StencilTest(false, GPU_ALWAYS, 0, 0, 0);
                blendReplace();
                C3D_DrawArrays(GPU_TRIANGLE_STRIP, 0, 4);
                bindMain(0, 0);
            }
            if (lo) {
                // Design 24: the marks over the 512 x 384 image: the full-image quad 0 of the high-resolution edge quads samples the
                // 256 x 256 mark image at (x / 2, y / 2) (nearest); alpha 0 (no mark) fails the alpha test; RGBA replaced as E2 does
                Pica3D::stage = 134;
                C3D_FrameDrawOn(rt);
                C3D_SetViewport(0, 0, RTW, RTH);
                C3D_BindProgram(&edgeProgram);
                C3D_Mtx m;
                for (int r = 0; r < 4; r++) { m.r[r].x = clipFix[r * 4 + 0]; m.r[r].y = clipFix[r * 4 + 1]; m.r[r].z = clipFix[r * 4 + 2]; m.r[r].w = clipFix[r * 4 + 3]; }
                C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locEdgeProj, &m);
                C3D_AttrInfo *ai = C3D_GetAttrInfo();
                AttrInfo_Init(ai);
                AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 3);
                AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 2);
                AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
                C3D_BufInfo *bi = C3D_GetBufInfo();
                BufInfo_Init(bi);
                BufInfo_Add(bi, edgeQuads, sizeof(EVtx), 3, 0x210);
                C3D_TexBind(0, &markTexL);
                for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
                C3D_TexEnv *c0 = C3D_GetTexEnv(0);
                C3D_TexEnvSrc(c0, C3D_Both, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
                C3D_TexEnvFunc(c0, C3D_Both, GPU_REPLACE);
                C3D_DepthMap(true, -1.0f, 0.0f);
                C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_COLOR);
                C3D_AlphaTest(true, GPU_GREATER, 0);
                C3D_StencilTest(false, GPU_ALWAYS, 0, 0, 0);
                blendReplace();
                C3D_DrawArrays(GPU_TRIANGLE_STRIP, 0, 4);
                st.drawCalls++;
                bindMain(0, 0);
            }
        }
        if (fogPass) {
            // Fog post-pass (design 16). Stencil = fog code: 0 none yet, 1 fog bit 0, 2 fog bit 1, 3 fogged. Debug bits (mutation check of
            // T8): 2048 no fog-0 marks, 4096 no clear rectangle, 8192 the once-only code left out (2 and 3 both pass G2)
            Pica3D::stage = 135;
            bool clearFog = f.clearColor & BIT(15);
            // G0
            C3D_StencilTest(true, GPU_ALWAYS, 0, 0xFF, 0xFF);
            C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
            drawRect();
            // G1: the fog bit in list order; draws keep the colour and write no depth
            auto mark = [&](const Batch &bt, GPU_TESTFUNC func) {
                setup(bt);
                C3D_DepthTest(true, func, GPU_WRITE_COLOR);
                C3D_AlphaTest(true, GPU_GREATER, 0);
                keepColour();
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls++;
            };
            auto setCode = [](int code) {   // ALWAYS with the written value as reference (one reference for test and REPLACE)
                C3D_StencilTest(true, GPU_ALWAYS, code, 0xFF, 0xFF);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
            };
            if (!(Pica3D::debug & 4096)) {
                setCode(clearFog ? 2 : 1);
                setTexEnv(false, 0, false);
                keepColour();
                drawClearRect();
            }
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (!bt.count || bt.kind == 1) continue;
                if (!bt.translucent || (bt.kind == 2 && bt.opq)) { setCode(bt.fog ? 2 : 1); mark(bt, GPU_EQUAL); continue; }   // owners
                if (!bt.fog) {
                    if (Pica3D::debug & 2048) continue;
                    if (bt.kind == 0) { setCode(1); mark(bt, GPU_LEQUAL); }                       // the AND
                    else if (bt.newDepth) { setCode(1); mark(bt, GPU_EQUAL); }                   // a depth-writing shadow (else DF3)
                    continue;
                }
                if (bt.newDepth) {                                                                // 0 becomes 2 (DF7)
                    C3D_StencilTest(true, GPU_EQUAL, 0, 0xFF, 0x02);
                    C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INVERT);
                    mark(bt, GPU_EQUAL);
                }
            }
            // G2: apply once. Combiner RGB black, fog colour white: the fog output is D / 128; blend pixel * (1 - D) + fog * D
            uint32_t fc = f.fogColor;
            C3D_BlendingColor(rgb5To8(fc & 0x1F) | (rgb5To8((fc >> 5) & 0x1F) << 8) | (rgb5To8((fc >> 10) & 0x1F) << 16) | 0xFF000000);
            C3D_FogGasMode(GPU_FOG, GPU_PLAIN_DENSITY, false);
            C3D_FogColor(0xFFFFFF);
            C3D_FogLutBind(&fogLut);   // uploaded while fog is on (citro3d), so bound again every frame
            if (Pica3D::debug & 8192) C3D_StencilTest(true, GPU_EQUAL, 2, 0x02, 0x01);
            else C3D_StencilTest(true, GPU_EQUAL, 2, 0xFF, 0x01);
            C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INVERT);
            C3D_TexEnv *e2 = C3D_GetTexEnv(2);
            auto apply = [&](const Batch *bt) {
                if (bt) setup(*bt); else setTexEnv(false, 0, false);
                C3D_TexEnvInit(e2);
                C3D_TexEnvSrc(e2, C3D_RGB, GPU_CONSTANT, GPU_CONSTANT, GPU_CONSTANT);
                C3D_TexEnvFunc(e2, C3D_RGB, GPU_REPLACE);
                C3D_TexEnvColor(e2, 0xFF000000);
                C3D_TexEnvSrc(e2, C3D_Alpha, GPU_PREVIOUS, GPU_PREVIOUS, GPU_PREVIOUS);
                C3D_TexEnvFunc(e2, C3D_Alpha, GPU_REPLACE);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_CONSTANT_COLOR, GPU_ONE_MINUS_SRC_COLOR, GPU_ZERO, GPU_ONE);
                if (!bt) { drawClearRect(); return; }
                C3D_DepthTest(true, GPU_EQUAL, GPU_WRITE_COLOR);
                C3D_AlphaTest(true, GPU_GREATER, 0);
                C3D_DrawArrays(GPU_TRIANGLES, bt->first, bt->count);
                st.drawCalls++;
            };
            if (clearFog && !(Pica3D::debug & 4096)) apply(nullptr);
            for (int b = 0; b < nb; b++) {
                const Batch &bt = batches[b];
                if (!bt.count || bt.kind == 1 || !bt.fog) continue;
                if (!bt.translucent || (bt.kind == 2 && bt.opq) || bt.newDepth) apply(&bt);
            }
            C3D_TexEnvInit(C3D_GetTexEnv(2));   // C3D_GetTexEnv marks the stage for upload
            C3D_FogGasMode(GPU_NO_FOG, GPU_PLAIN_DENSITY, false);
        }
        Pica3D::stage = 140;
        // Transfer the target (tiled) to the linear buffer. The draw commands are split off with GX_CMDLIST_FLUSH first:
        // C3D_SyncDisplayTransfer splits without flushing the command list, and C3D_FrameEnd(GX_CMDLIST_FLUSH) does not flush
        // the linear heap, so the GPU could read stale commands (the random console GPU hangs of 2026-11-30)
        C3D_FrameSplit(GX_CMDLIST_FLUSH); C3D_SyncDisplayTransfer((u32 *)rt->frameBuf.colorBuf, GX_BUFFER_DIM(RTW, RTH), (u32 *)linTarget(), GX_BUFFER_DIM(RTW, RTH),
            GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) |
            GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO));
        // Copy into the texture used by the display merge (rows 0..383 of the 512 x 512 texture). The render buffer and an RGBA8
        // texture share the 8 x 8 tile layout, so this is a raw TextureCopy. The tiled -> tiled DisplayTransfer used before
        // misplaced in-tile rows 3 and 4 on the console (horizontal noise on 3D edges, owner report 2026-11-30; tools/copycmp.py)
        C3D_FrameSplit(GX_CMDLIST_FLUSH); C3D_SyncTextureCopy((u32 *)rt->frameBuf.colorBuf, 0, (u32 *)copies[id - 1].data, 0, RTW * RTH * 4,
            GX_TRANSFER_RAW_COPY(1));
        Pica3D::stage = 150;
        restoreState();
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        st.gpuTicks += svcGetSystemTick() - t1;   // submission; the wait is counted in finishFrame
        return id;
    }

    uint32_t renderFrame(void *, const Render3DFrame &f, uint32_t *out) {
        if (!ready) return 0;
        bool edgePass = (f.disp3DCnt & BIT(5)) && !(Pica3D::debug & 524288);   // edgeInit allocates C3D targets: never on the worker
        if (edgePass && !edgeTried) { HeapGuard g; edgeTried = true; edgeReady = edgeInit(); }
        bDebug = Pica3D::debug;
        buildFrame(f, Pica3D::stats);
        return submitFrame(f, out, Pica3D::stats);
    }

    // Speculative submission (design 12c P2, P5): one speculative frame, the image slot ids before it, and its statistics
    struct Spec { uint32_t id = 0, prevNext = 1, prevLast = 1; Pica3DStats delta; } spec;

    // Design 30: build worker on core 2 (above the 2D worker, which yields while it waits for lines). One frame at a time: speculate
    // hands it the frame (the renderer's speculation copies stay unchanged until commit or cancel), poll submits it once built
    int buildState = 0;            // 0 none, 1 building on the worker, 2 built, 3 submitted
    Thread buildThread = nullptr;
    LightEvent buildGo, buildDone;
    Render3DFrame buildF;
    Pica3DStats buildSt;
    uint32_t buildGen = 0;         // VRAM generation at the speculation

    void buildEntry(void *) {
        for (;;) {
            LightEvent_Wait(&buildGo);
            buildFrame(buildF, buildSt);
            LightEvent_Signal(&buildDone);
        }
    }

    bool asyncReady() {
        if (!Pica3D::asyncBuild || Pica3D::texScale || Settings::dump3DFull || Settings::thread2DCore < 0) return false;
        if (!buildThread) {
            LightEvent_Init(&buildGo, RESET_ONESHOT);
            LightEvent_Init(&buildDone, RESET_ONESHOT);
            buildThread = threadCreate(buildEntry, nullptr, 64 * 1024, 0x2E, Settings::thread2DCore, true);
            if (!buildThread) { Pica3D::asyncBuild = 0; return false; }
        }
        return true;
    }

    void waitBuilt() {
        if (buildState != 1) return;
        LightEvent_Wait(&buildDone);
        buildState = 2;
    }

    void submitBuilt() {
        // The built frame to the GPU; its statistics, the build's included, go to the delta as in speculate
        Pica3DStats saved = Pica3D::stats;
        Pica3D::stats = buildSt;
        submitFrame(buildF, nullptr, Pica3D::stats);
        spec.delta = Pica3D::stats;
        Pica3D::stats = saved;
        buildState = 3;
    }

    void poll(void *) {
        if (buildState == 1 && LightEvent_TryWait(&buildDone)) { buildState = 2; submitBuilt(); }
    }
    bool finishCommitted = false;   // the frame finishFrame finishes is a committed speculation (its queue ran long before)

    void addStats(Pica3DStats &a, const Pica3DStats &d) {
        a.frames += d.frames; a.polygons += d.polygons; a.triangles += d.triangles; a.drawCalls += d.drawCalls;
        a.texDecoded += d.texDecoded; a.texCached += d.texCached; a.hashTicks += d.hashTicks; a.decodeTicks += d.decodeTicks;
        a.texScaled += d.texScaled; a.texScaleSkipped += d.texScaleSkipped; a.texScaleDropped += d.texScaleDropped;
        a.texScaleQueueFull += d.texScaleQueueFull; a.texScaleRescan += d.texScaleRescan;
        a.texScaleNoMem += d.texScaleNoMem; a.texScaleWrapDiff += d.texScaleWrapDiff; a.texScaleTicks += d.texScaleTicks;
        a.textured += d.textured; a.shadow += d.shadow; a.wireframe += d.wireframe; a.wbuffer += d.wbuffer; a.depthEqual += d.depthEqual;
        a.skippedW += d.skippedW;
        a.shadowD1 += d.shadowD1; a.shadowD2 += d.shadowD2; a.shadowD3 += d.shadowD3; a.shadowD5 += d.shadowD5; a.shadowD6 += d.shadowD6;
        a.fogFrames += d.fogFrames; a.fogDF1 += d.fogDF1; a.fogDF2 = std::max(a.fogDF2, d.fogDF2); a.fogDF3 += d.fogDF3;
        a.fogDF4a += d.fogDF4a; a.fogDF4b += d.fogDF4b; a.fogDF5 += d.fogDF5; a.fogDF7 += d.fogDF7;
        a.edgeFrames += d.edgeFrames; a.edgeDE1 += d.edgeDE1; a.edgeDE2 += d.edgeDE2; a.edgeDE2b += d.edgeDE2b; a.edgeDE3 += d.edgeDE3; a.edgeDE4 += d.edgeDE4;
        a.edgeDE9 += d.edgeDE9; a.edgeDE10 += d.edgeDE10; a.edgeDE11 += d.edgeDE11; a.edgeArea += d.edgeArea; a.edgeScreen += d.edgeScreen; a.edgeLow += d.edgeLow;
        a.gpuDrawMs += d.gpuDrawMs; a.gpuDrawFrames += d.gpuDrawFrames;
        a.buildTicks += d.buildTicks; a.gpuTicks += d.gpuTicks; a.convTicks += d.convTicks; a.waitTicks += d.waitTicks;
    }

    uint32_t speculate(void *, const Render3DFrame &f) {
        // The same build and submission as a render at 215, into the slot that render would take; the statistics go to the delta
        // (the frontend resets Pica3D::stats once per second, possibly before the validation). renderFrame does not touch `out`
        uint32_t pn = nextId, pl = lastId;
        if (ready && asyncReady()) {
            // Design 30: edgeInit allocates C3D targets, so it runs here as the build would run it; the id is the one submitFrame takes
            bool edgePass = (f.disp3DCnt & BIT(5)) && !(Pica3D::debug & 524288);
            if (edgePass && !edgeTried) { HeapGuard g; edgeTried = true; edgeReady = edgeInit(); }
            buildF = f;
            bDebug = Pica3D::debug;   // the build reads its own copy (the frontend rewrites the word every loop)
            buildSt = Pica3DStats();
            buildGen = f.renderer->vramGeneration();
            spec.id = pn; spec.prevNext = pn; spec.prevLast = pl;
            buildState = 1;
            LightEvent_Signal(&buildGo);
            return pn;
        }
        Pica3DStats saved = Pica3D::stats;
        Pica3D::stats = Pica3DStats();
        uint32_t id = renderFrame(nullptr, f, nullptr);
        spec.delta = Pica3D::stats;
        Pica3D::stats = saved;
        if (!id) { nextId = pn; lastId = pl; return 0; }
        spec.id = id; spec.prevNext = pn; spec.prevLast = pl;
        return id;
    }

    uint32_t commit(void *, uint32_t handle) {
        if (buildState) {
            waitBuilt();
            if (buildState == 2) submitBuilt();
            buildState = 0;
        }
        addStats(Pica3D::stats, spec.delta);
        finishCommitted = true;
        return handle;
    }

    void cancel(void *, uint32_t) {
        // Drain the queue (as finishFrame does) so the next build does not rewrite vbuf/tbuf, the toon texture or decoded textures
        // while the cancelled work still reads them; give the slot back. The texture cache's frameCounter is not rewound, so the
        // next build hashes every texture it uses again
        bool submitted = true;
        if (buildState) {
            // Design 30: a frame still on the worker is waited for; one not submitted has no GPU work. A VRAM mapping change since the
            // speculation may have changed the slots during the build: what it decoded is decoded again at the next use
            waitBuilt();
            submitted = buildState == 3;
            buildState = 0;
            if (buildF.renderer->vramGeneration() != buildGen)
                for (auto &kv : texCache) if (kv.second.seenFrame == frameCounter) kv.second.stale = true;
        }
        if (submitted) {
            C3D_FrameBegin(0);
            C3D_FrameEnd(GX_CMDLIST_FLUSH);
        }
        nextId = spec.prevNext;
        lastId = spec.prevLast;
    }

    bool gpuDone(void *) {
        // Design 31: the queue of the submitted frame has run (non-blocking). The empty frame that closes a successful check leaves
        // finishFrame's C3D_FrameBegin nothing to wait for (it fires no queue callback: C3D_GetDrawingTime still reports the render)
        if (!C3D_FrameBegin(C3D_FRAME_NONBLOCK)) return false;
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        return true;
    }

    void convertLine(void *, uint32_t *out, int line) {
        // Design 33: native line `line` (row 2 line of the 512 x 384 copy), on the thread that reads it first. Its core's data cache
        // may still hold lines of this copy from two frames ago: each core invalidates the copy once per finished frame
        uint32_t cpu = (uint32_t)svcGetProcessorID() & 3;
        if (invSerial[cpu] != finishSerial) {
            svcInvalidateProcessDataCache(CUR_PROCESS_HANDLE, (u32)readLin, 512 * RTH * 4);
            invSerial[cpu] = finishSerial;
        }
        const uint32_t *s = readLin + line * 2 * RTW;
        uint32_t *d = out + line * 2 * 512;
        for (int x = 0; x < 512; x += 2) {
            uint32_t p = s[x];
            uint32_t r = p >> 24, g = (p >> 16) & 0xFF, b = (p >> 8) & 0xFF, a = p & 0xFF;
            d[x] = BIT(26) | (r >> 2) | ((g >> 2) << 6) | ((b >> 2) << 12) | ((a >> 2) << 18);
        }
    }

    void finishFrame(void *, uint32_t *out) {
        // Wait for the submitted render, transfer and copy, then write the native samples
        Pica3DStats &st = Pica3D::stats;
        uint64_t t1 = svcGetSystemTick();
        C3D_FrameBegin(0);                                    // waits until the queue (render, transfer, copy) is done
        if (!finishCommitted) {
            st.gpuDrawMs += C3D_GetDrawingTime();             // that queue's GPU time (before the empty frame below restarts it)
            st.gpuDrawFrames++;
        }
        finishCommitted = false;
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        Pica3D::stage = 160;
        uint32_t *src = linTarget();   // the copy this frame was transferred into
        GSPGPU_InvalidateDataCache(src, 512 * RTH * 4);
        uint64_t t2 = svcGetSystemTick();
        st.waitTicks += t2 - t1;
        if (lin2) {
            // Design 33: the lines are converted on first use (convertLine); the copy stays until the next finishFrame
            readLin = src;
            finishSerial++;
            evictTextures();
            st.texBytes = texBytesTotal;
            return;
        }

        // Native samples (2x, 2y) of the 512 x 384 image (row order: TEST T4)
        int step = Settings::dump3DFull ? 1 : 2;   // diagnostic full dump: every sample of the 512 x 384 image
        for (int y = 0; y < 384; y += step) {
            for (int x = 0; x < 512; x += step) {
                uint32_t p = src[y * RTW + x];
                uint32_t r = p >> 24, g = (p >> 16) & 0xFF, b = (p >> 8) & 0xFF, a = p & 0xFF;
                out[y * 512 + x] = BIT(26) | (r >> 2) | ((g >> 2) << 6) | ((b >> 2) << 12) | ((a >> 2) << 18);
            }
        }
        st.convTicks += svcGetSystemTick() - t2;
        if (Settings::dump3DFull == 2) {
            // Diagnostic: the n-th finished frame (n = dump3d) as the linear transfer and the raw tiled copy used by the merge
            static int finished = 0;
            if (++finished == Settings::dump3DFrame) {
                GSPGPU_InvalidateDataCache(copies[lastId - 1].data, 512 * 512 * 4);
                if (FILE *f = fopen("sdmc:/noods/copydump.bin", "wb")) {
                    fwrite(src, 4, 512 * 384, f);
                    fwrite(copies[lastId - 1].data, 4, 512 * 512, f);
                    fclose(f);
                }
            }
        }
        evictTextures();
        st.texBytes = texBytesTotal;
    }
}

static void displayInit();

bool Pica3D::init() {
    LightLock_Init(&heapLock);
    // options.txt texscale=0|1 and texscalems=N (docs/TEXSCALE_3DS.md), read here rather than in main_3ds's readOptions: that
    // function is inlined into main(), and new branches there would cost main() its PGO profile
    if (FILE *of = fopen("sdmc:/noods/options.txt", "r")) {
        char line[128];
        int v;
        while (fgets(line, sizeof line, of)) {
            if (sscanf(line, "texscale=%d", &v) == 1) texScale = v;
            else if (sscanf(line, "edgelo=%d", &v) == 1) edgeLow = v;   // design 24: edge marking at 256 x 192 (default 1)
            else if (sscanf(line, "build3d=%d", &v) == 1) asyncBuild = v;   // design 30: speculative frames built on core 2 (default 1)
            else if (sscanf(line, "late3d=%d", &v) == 1) lateFinish = v;   // design 31: late finish with a lagging 2D worker (default 1)
            else if (sscanf(line, "lazy3d=%d", &v) == 1) lazyConvert = v;   // design 33: native samples converted per line on use (default 1)
            else if (sscanf(line, "texscalems=%d", &v) == 1) texScaleBudgetUs = (v < 0 ? 0 : v > 1000 ? 1000 : v) * 1000;
        }
        fclose(of);
    }
    dvlb = DVLB_ParseFile((u32 *)pica3d_shbin, pica3d_shbin_size);
    if (!dvlb) return false;
    shaderProgramInit(&program);
    shaderProgramSetVsh(&program, &dvlb->DVLE[0]);
    locClipFix = shaderInstanceGetUniformLocation(program.vertexShader, "clipfix");
    rt = C3D_RenderTargetCreate(RTW, RTH, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
    if (!rt) return false;
    for (int i = 0; i < 2; i++) {
        if (!C3D_TexInit(&copies[i], 512, 512, GPU_RGBA8)) return false;
    }
    if (!C3D_TexInit(&toonTex, 32, 8, GPU_RGBA8)) return false;
    C3D_TexSetFilter(&toonTex, GPU_NEAREST, GPU_NEAREST);
    C3D_TexSetWrap(&toonTex, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);
    vbuf = (Vtx *)linearAlloc((MAX_VTX + 12) * sizeof(Vtx));       // + the full-screen rectangles of the shadow and fog passes
    tbuf = (VtxTc *)linearAlloc((MAX_VTX + 12) * sizeof(VtxTc));
    if (!tbuf) return false;
    lin = (uint32_t *)linearAlloc(512 * 512 * 4);
    if (!vbuf || !lin) return false;
    if (lazyConvert && !Settings::dump3DFull) lin2 = (uint32_t *)linearAlloc(512 * 512 * 4);   // design 33 (none: eager conversion)
    be.renderFrame = renderFrame;
    be.finishFrame = finishFrame;
    be.speculate = speculate;
    be.commit = commit;
    be.cancel = cancel;
    be.poll = poll;
    be.gpuDone = lateFinish ? gpuDone : nullptr;
    be.convertLine = lin2 ? convertLine : nullptr;
    be.user = nullptr;
    if (noodsPgoDump) asyncBuild = 0;   // PGO=gen: libgcov's thread-local state faults on core 2 (as the 2D worker)
    displayInit();   // design 30: allocates; before any build can run on the worker (it was lazy in drawHiRes)
    ready = true;
    return true;
}

namespace {
    DVLB_s *dispDvlb = nullptr;
    shaderProgram_s dispProgram;
    int locProj = -1;
    C3D_Tex maskTex;
    uint8_t maskLast[256 * 192];   // design 38: the native mask whose conversion maskTex holds (valid once maskValid is set)
    bool maskValid = false;
    struct DVtx { float x, y, z, u0, v0, u1, v1; };   // 28 bytes: float3, float2, float2
    DVtx *dquad = nullptr;
    bool dispReady = false, dispTried = false;
}

static bool initDisplay() {
    dispDvlb = DVLB_ParseFile((u32 *)display3d_shbin, display3d_shbin_size);
    if (!dispDvlb) return false;
    shaderProgramInit(&dispProgram);
    shaderProgramSetVsh(&dispProgram, &dispDvlb->DVLE[0]);
    locProj = shaderInstanceGetUniformLocation(dispProgram.vertexShader, "projection");
    if (!C3D_TexInit(&maskTex, 256, 256, GPU_A8)) return false;
    C3D_TexSetFilter(&maskTex, GPU_NEAREST, GPU_NEAREST);
    memset(maskTex.data, 0, 256 * 256);
    dquad = (DVtx *)linearAlloc(4 * sizeof(DVtx));
    return dquad != nullptr;
}

static void displayInit() {
    if (!dispTried) { dispTried = true; HeapGuard g; dispReady = initDisplay(); }
}

void Pica3D::quiesce() {
    // Design 30: at exit, before C2D_Fini/C3D_Fini, a speculative build still running on the worker finishes (nothing is submitted)
    if (buildState == 1) { LightEvent_Wait(&buildDone); buildState = 2; }
}

void Pica3D::drawHiRes(uint32_t id, const uint8_t *mask, float x, float y, float scale, int screenWidth) {
    if (Pica3D::debug & 8) return;          // debug: no merge
    displayInit();
    C3D_Tex *img = Pica3D::image(id);
    if (!img || !dispReady) return;
    // Mask: A8, 255 where the composited native pixel came from the 3D layer (F4), Morton order, row y at texture row y.
    // Design 38: converted tile by tile, and only when the native mask differs from the one last converted (the texture then
    // already holds exactly this conversion)
    if (!maskValid || memcmp(maskLast, mask, sizeof maskLast)) {
        MaskMorton::convert((uint8_t *)maskTex.data, mask);
        memcpy(maskLast, mask, sizeof maskLast);
        maskValid = true;
        C3D_TexFlush(&maskTex);
    }
    // Quad: the 256 x 192 frame at (x, y) scaled; the 3D image uses rows 0..383 of 512, the mask rows 0..191 of 256 (v = 1 is row 0)
    float w = 256 * scale, h = 192 * scale;
    DVtx q[4] = {
        { x,     y,     0.5f, 0.0f, 1.0f, 0.0f, 1.0f },
        { x,     y + h, 0.5f, 0.0f, 1.0f - 384.0f / 512, 0.0f, 1.0f - 192.0f / 256 },
        { x + w, y,     0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        { x + w, y + h, 0.5f, 1.0f, 1.0f - 384.0f / 512, 1.0f, 1.0f - 192.0f / 256 },
    };
    memcpy(dquad, q, sizeof(q));
    GSPGPU_FlushDataCache(dquad, sizeof(q));
    C3D_BindProgram(&dispProgram);
    C3D_Mtx proj;
    Mtx_OrthoTilt(&proj, 0.0f, (float)screenWidth, 240.0f, 0.0f, 1.0f, -1.0f, true);
    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, locProj, &proj);
    C3D_AttrInfo *ai = C3D_GetAttrInfo();
    AttrInfo_Init(ai);
    AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 3);
    AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 2);
    AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
    C3D_BufInfo *bi = C3D_GetBufInfo();
    BufInfo_Init(bi);
    BufInfo_Add(bi, dquad, sizeof(DVtx), 3, 0x210);
    if (Pica3D::debug & 64) C3D_TexSetFilter(img, GPU_NEAREST, GPU_NEAREST);   // diagnostic view 4
    else C3D_TexSetFilter(img, GPU_LINEAR, GPU_LINEAR);   // 512 -> 320 pixels
    if (!(Pica3D::debug & 32)) C3D_TexBind(0, img); else C3D_TexBind(0, &maskTex);
    if (!(Pica3D::debug & 16)) C3D_TexBind(1, &maskTex);
    C3D_TexEnv *e0 = C3D_GetTexEnv(0);
    C3D_TexEnvInit(e0);
    C3D_TexEnvSrc(e0, C3D_RGB, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
    C3D_TexEnvFunc(e0, C3D_RGB, GPU_REPLACE);
    C3D_TexEnvSrc(e0, C3D_Alpha, GPU_TEXTURE0, (Pica3D::debug & 16) ? GPU_PRIMARY_COLOR : GPU_TEXTURE1, GPU_PRIMARY_COLOR);
    C3D_TexEnvFunc(e0, C3D_Alpha, GPU_MODULATE);
    for (int k = 1; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
    C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
    C3D_StencilTest(false, GPU_ALWAYS, 0, 0, 0);
    C3D_AlphaTest(true, GPU_GREATER, 0);
    C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
    C3D_CullFace(GPU_CULL_NONE);
    C3D_DrawArrays(GPU_TRIANGLE_STRIP, 0, 4);
    restoreState();
    C3D_TexSetFilter(img, GPU_NEAREST, GPU_NEAREST);
}

bool Pica3D::overlay(uint32_t id, const uint8_t *mask, C2D_Image *out) {
    C3D_Tex *img = Pica3D::image(id);
    if (!img) return false;
    static Tex3DS_SubTexture sub = { 512, 384, 0.0f, 1.0f, 1.0f, 1.0f - 384.0f / 512.0f };
    uint8_t *d = (uint8_t *)img->data;
    GSPGPU_InvalidateDataCache(d, 512 * 512 * 4);
    // Tiled 8 x 8 blocks in Morton order, tile rows from the image top (as written by the target), byte 0 of a texel is alpha
    for (int ty = 0; ty < 48; ty++) {
        for (int tx = 0; tx < 64; tx++) {
            uint8_t *tile = d + ((ty * 64 + tx) * 64) * 4;
            for (int m = 0; m < 64; m++) {
                int ix = (m & 1) | ((m >> 1) & 2) | ((m >> 2) & 4), iy = ((m >> 1) & 1) | ((m >> 2) & 2) | ((m >> 3) & 4);
                int sx = tx * 8 + ix, sy = ty * 8 + iy;
                uint8_t &a = tile[m * 4];
                a = (a && mask[(sy >> 1) * 256 + (sx >> 1)]) ? 255 : 0;
            }
        }
    }
    GSPGPU_FlushDataCache(d, 512 * 512 * 4);
    out->tex = img;
    out->subtex = &sub;
    return true;
}

static bool waitGpu(int ms) {
    for (int i = 0; i < ms; i++) {
        if (C3D_FrameBegin(C3D_FRAME_NONBLOCK)) { C3D_FrameEnd(GX_CMDLIST_FLUSH); return true; }
        svcSleepThread(1000000LL);
    }
    return false;
}

int Pica3D::probe(FILE *log) {
    auto note = [&](const char *s) { if (log) { fprintf(log, "probe: %s\n", s); fflush(log); } };
    if (!ready) { note("backend not initialised"); return 0; }
    C3D_RenderTarget *plain = nullptr;
    // one triangle in the middle of the target
    Vtx tri[3] = { { -0.5f, -0.5f, -0.5f, 1, 1, 0, 0, 1 }, { 0.5f, -0.5f, -0.5f, 1, 0, 1, 0, 1 }, { 0.0f, 0.5f, -0.5f, 1, 0, 0, 1, 1 } };
    VtxTc tc[3] = { { 0, 0 }, { 1, 0 }, { 0.5f, 1 } };
    memcpy(vbuf, tri, sizeof(tri));
    memcpy(tbuf, tc, sizeof(tc));
    GSPGPU_FlushDataCache(vbuf, sizeof(tri));
    GSPGPU_FlushDataCache(tbuf, sizeof(tc));
    TexEntry dummy;
    C3D_TexInit(&dummy.tex, 64, 64, GPU_RGBA8);
    memset(dummy.tex.data, 0xFF, 64 * 64 * 4);
    C3D_TexFlush(&dummy.tex);
    DVLB_s *dv0 = DVLB_ParseFile((u32 *)pica3dtc0_shbin, pica3dtc0_shbin_size);
    shaderProgram_s prog0;
    shaderProgramInit(&prog0);
    shaderProgramSetVsh(&prog0, &dv0->DVLE[0]);
    int loc0 = shaderInstanceGetUniformLocation(prog0.vertexShader, "clipfix");
    int done = 0;
    for (int step = 1; step <= 8; step++) {
        // step 4: texture with the texcoord0-only shader; step 5: texture with the backend shader (texcoord0 and texcoord1)
        bool tc0only = (step == 4);
        C3D_RenderTarget *tg = rt;
        C3D_FrameBegin(0);
        C3D_RenderTargetClear(tg, C3D_CLEAR_ALL, 0x000000FF, 0x00FFFFFF);
        C3D_FrameDrawOn(tg);
        C3D_SetViewport(0, 0, RTW, RTH);
        C3D_BindProgram(tc0only ? &prog0 : &program);
        C3D_Mtx m; Mtx_Identity(&m);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, tc0only ? loc0 : locClipFix, &m);
        C3D_AttrInfo *ai = C3D_GetAttrInfo(); AttrInfo_Init(ai);
        AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 4); AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 4); AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
        C3D_BufInfo *bi = C3D_GetBufInfo(); BufInfo_Init(bi); BufInfo_Add(bi, vbuf, sizeof(Vtx), 2, 0x10); BufInfo_Add(bi, tbuf, sizeof(VtxTc), 1, 0x2);
        for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
        C3D_CullFace(GPU_CULL_NONE);
        C3D_DepthTest(true, GPU_ALWAYS, GPU_WRITE_ALL);
        C3D_AlphaTest(false, GPU_ALWAYS, 0);
        C3D_StencilTest(false, GPU_ALWAYS, 0, 0, 0);
        C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
        setTexEnv(false, 0, false);
        if (step >= 3) {   // stencil and the depth map of the backend
            C3D_DepthMap(true, -1.0f, 0.0f);
            C3D_DepthTest(true, GPU_LESS, GPU_WRITE_ALL);
            C3D_StencilTest(true, GPU_ALWAYS, 1, 0xFF, 0xFF);
            C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
            C3D_AlphaTest(true, GPU_GREATER, 0);
        }
        if (step >= 4) { C3D_TexBind(0, &dummy.tex); setTexEnv(true, 0, false); }
        if (step >= 6) { C3D_TexBind(1, &toonTex); setTexEnv(true, 2, true); }
        C3D_DrawArrays(GPU_TRIANGLES, 0, 3);
        if (step >= 2) C3D_FrameSplit(GX_CMDLIST_FLUSH); C3D_SyncDisplayTransfer((u32 *)rt->frameBuf.colorBuf, GX_BUFFER_DIM(RTW, RTH), (u32 *)lin, GX_BUFFER_DIM(RTW, RTH),
            GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) |
            GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO));
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        char buf[96];
        bool ok = waitGpu(300);
        snprintf(buf, sizeof buf, "step %d (%s) %s", step, step == 1 ? "plain target" : step == 2 ? "texture target + transfer" : step == 3 ? "stencil, depth map, alpha test" :
                 step == 4 ? "texture 0, texcoord0-only shader" : step == 5 ? "texture 0, backend shader" : step == 6 ? "toon unit 1, highlight env" : step == 7 ? "texture copy" : "repeat", ok ? "ok" : "GPU did not finish in 300 ms");
        note(buf);
        if (!ok) return done;
        if (step >= 2) {
            GSPGPU_InvalidateDataCache(lin, 512 * 512 * 4);
            int covered = 0; for (int i = 0; i < RTW * RTH; i++) if ((lin[i] >> 8) != 0) covered++;
            snprintf(buf, sizeof buf, "  pixels with colour: %d", covered); note(buf);
        }
        done = step;
    }
    C3D_TexDelete(&dummy.tex);
    if (plain) C3D_RenderTargetDelete(plain);
    return done;
}

Render3DBackend *Pica3D::backend() { return &be; }
C3D_Tex *Pica3D::image(uint32_t id) { return (id == 1 || id == 2) ? &copies[id - 1] : nullptr; }
void Pica3D::setClipFix(const float m[16]) { memcpy(clipFix, m, sizeof(clipFix)); }

const char *Pica3D::texScaleLine(double ticksPerMs, double frames) {
    static char line[256];
    line[0] = 0;
    if (!Pica3D::texScale) return line;
    const Pica3DStats &ps = Pica3D::stats;
    snprintf(line, sizeof line, "pica3d texscale per second: scaled %lu unscaled (animated) %lu dropped %lu no memory %lu wrap differs %lu queue full %lu rescan %lu | ms per frame %.2f\n",
             (unsigned long)ps.texScaled, (unsigned long)ps.texScaleSkipped, (unsigned long)ps.texScaleDropped, (unsigned long)ps.texScaleNoMem,
             (unsigned long)ps.texScaleWrapDiff, (unsigned long)ps.texScaleQueueFull, (unsigned long)ps.texScaleRescan, ps.texScaleTicks / ticksPerMs / frames);
    return line;
}

uint32_t Pica3D::imageCrc(uint32_t id) {
    if (id < 1 || id > 2) return 0;
    GSPGPU_InvalidateDataCache(copies[id - 1].data, 512 * 384 * 4);
    const uint8_t *d = (const uint8_t *)copies[id - 1].data;
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < 512 * 384 * 4; i++) { c ^= d[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}
