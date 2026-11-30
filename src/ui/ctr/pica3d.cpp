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
// Textures (M3b), toon/highlight, fog, shadow, edge marking are not drawn yet; each is counted.

#include <3ds.h>
#include <citro3d.h>
#include <cstring>
#include "pica3d.h"
#include "pica3d_shbin.h"
#include "../../core/gpu/gpu_3d.h"

Pica3DStats Pica3D::stats;
int Pica3D::debug = 0;

namespace {
    struct Vtx { float x, y, z, w; float r, g, b, a; float s, t; };   // 40 bytes, three attributes, no gap (design 4)
    const int MAX_VTX = 2048 * 8 * 3;

    DVLB_s *dvlb = nullptr;
    shaderProgram_s program;
    int locClipFix = -1;
    C3D_Tex images[2];
    C3D_RenderTarget *target[2] = {};
    Vtx *vbuf = nullptr;
    uint32_t *lin = nullptr;              // linear copy of the 512 x 512 target
    uint32_t nextId = 1;
    float clipFix[16] = { 1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1 };
    bool ready = false;
    Render3DBackend be;

    inline uint32_t rgb5To8(uint32_t c5) { return (c5 << 3) | (c5 >> 2); }

    struct Batch { int first, count; bool translucent; uint8_t id; bool newDepth; bool equal; };

    uint32_t renderFrame(void *, const Render3DFrame &f, uint32_t *out) {
        if (!ready) return 0;
        uint64_t t0 = svcGetSystemTick();
        Pica3DStats &st = Pica3D::stats;
        st.frames++;

        // Vertex buffer: opaque polygons first, then the deferred ones (F5 order), fans after uncrossing (F2)
        static Batch batches[4096];
        int nb = 0, nv = 0;
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < f.polygonCount; i++) {
                const _Polygon &p = f.polygons[i];
                bool deferred = p.alpha < 63 || p.textureFmt == 1 || p.textureFmt == 6;
                if (deferred != (pass == 1)) continue;
                if (p.mode == 3) { st.shadow++; continue; }          // shadow polygons are not drawn in M3a/M3b
                if (p.alpha == 0) { st.wireframe++; continue; }      // wireframe: not drawn (counted)
                if (p.textureFmt) st.textured++;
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
                if (!nb || batches[nb - 1].translucent != (pass == 1) || (pass == 1 && (batches[nb - 1].id != p.id || batches[nb - 1].newDepth != newDepth))
                    || batches[nb - 1].equal != p.depthTestEqual) {
                    if (nb == 4096) break;
                    batches[nb++] = { nv, 0, pass == 1, p.id, newDepth, p.depthTestEqual };
                }
                float a = p.alpha / 63.0f;
                for (int k = 1; k + 1 < p.size; k++) {
                    const Vertex *tri[3] = { v[0], v[k], v[k + 1] };
                    for (int j = 0; j < 3; j++) {
                        const Vertex *s = tri[j];
                        float w = (float)s->w;
                        Vtx &o = vbuf[nv++];
                        o.x = (s->x / 256.0f - 1.0f) * w;
                        o.y = (1.0f - s->y / 256.0f) * w;
                        o.z = (Pica3D::debug & 4) ? -0.5f * w : -((float)(uint32_t)s->z / 16777216.0f) * w;
                        o.w = w;
                        o.r = ((s->color >> 0) & 0x3F) / 63.0f;
                        o.g = ((s->color >> 6) & 0x3F) / 63.0f;
                        o.b = ((s->color >> 12) & 0x3F) / 63.0f;
                        o.a = a;
                        o.s = 0; o.t = 0;
                    }
                    st.triangles++;
                }
                batches[nb - 1].count = nv - batches[nb - 1].first;
                st.polygons++;
            }
        }
        GSPGPU_FlushDataCache(vbuf, nv * sizeof(Vtx));
        uint64_t t1 = svcGetSystemTick();
        st.buildTicks += t1 - t0;

        uint32_t id = nextId;
        nextId = (nextId == 1) ? 2 : 1;
        C3D_RenderTarget *tg = target[id - 1];

        C3D_FrameBegin(0);
        // Clear: the DS clear colour and alpha (RGB5, alpha 5), depth, stencil = "stored alpha non-zero" (design 5)
        uint32_t cc = f.clearColor;
        uint32_t ca = (cc >> 16) & 0x1F;
        uint32_t clr = (rgb5To8(cc & 0x1F) << 24) | (rgb5To8((cc >> 5) & 0x1F) << 16) | (rgb5To8((cc >> 10) & 0x1F) << 8) | rgb5To8(ca);
        uint32_t cd = (f.clearDepth == 0x7FFF) ? 0xFFFFFF : ((uint32_t)f.clearDepth << 9);
        C3D_RenderTargetClear(tg, C3D_CLEAR_ALL, clr, cd | ((ca ? 1u : 0u) << 24));
        C3D_FrameDrawOn(tg);
        // Full 512 x 512 viewport; the DS image is rows 0..383 (measured in Azahar: x maps to linear columns, y to rows from the top)
        C3D_SetViewport(0, 0, 512, 512);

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
        BufInfo_Add(bi, vbuf, sizeof(Vtx), 3, 0x210);

        C3D_TexEnv *env = C3D_GetTexEnv(0);
        C3D_TexEnvInit(env);
        C3D_TexEnvSrc(env, C3D_Both, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR);
        C3D_TexEnvFunc(env, C3D_Both, GPU_REPLACE);
        for (int k = 1; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
        C3D_CullFace(GPU_CULL_NONE);
        C3D_DepthMap(true, -1.0f, 0.0f);
        C3D_AlphaTest(true, GPU_GREATER, 0);                  // alpha-0 pixels are never written (F5)
        bool blend = f.disp3DCnt & BIT(3);

        for (int b = 0; b < nb; b++) {
            const Batch &bt = batches[b];
            if (!bt.count) continue;
            GPU_TESTFUNC df = (Pica3D::debug & 1) ? GPU_ALWAYS : bt.equal ? GPU_LEQUAL : GPU_LESS;   // smaller depth is nearer (F5); depth-equal approximated (TEST T3)
            if (!bt.translucent) {
                C3D_DepthTest(true, df, GPU_WRITE_ALL);
                C3D_StencilTest(true, GPU_ALWAYS, 1, 0xFF, 0xFF);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls++;
            }
            else {
                GPU_WRITEMASK wm = bt.newDepth ? GPU_WRITE_ALL : GPU_WRITE_COLOR;
                C3D_DepthTest(true, df, wm);
                // Draw A: over stored alpha non-zero: blend (colour by source alpha, alpha = max) or replace
                C3D_StencilTest(true, GPU_EQUAL, 1, 0xFF, 0x00);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_KEEP);
                if (blend) C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_MAX, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA, GPU_ONE, GPU_ONE);
                else C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                // Draw B: over stored alpha 0: replace, mark the stencil
                // (REPLACE would write the test reference 0, so the stencil is incremented: 0 -> 1)
                C3D_StencilTest(true, GPU_EQUAL, 0, 0xFF, 0xFF);
                C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_INCR);
                C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
                C3D_DrawArrays(GPU_TRIANGLES, bt.first, bt.count);
                st.drawCalls += 2;
            }
        }
        // Transfer the target (tiled) to the linear buffer
        C3D_SyncDisplayTransfer((u32 *)images[id - 1].data, GX_BUFFER_DIM(512, 512), (u32 *)lin, GX_BUFFER_DIM(512, 512),
            GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) |
            GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO));
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        C3D_FrameBegin(0);                                    // waits until the queue (render and transfer) is done
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        GSPGPU_InvalidateDataCache(lin, 512 * 512 * 4);
        uint64_t t2 = svcGetSystemTick();
        st.gpuTicks += t2 - t1;

        // Native samples (2x, 2y) of the 512 x 384 image (row order: TEST T4)
        for (int y = 0; y < 192; y++) {
            for (int x = 0; x < 256; x++) {
                uint32_t p = lin[(2 * y) * 512 + 2 * x];
                uint32_t r = p >> 24, g = (p >> 16) & 0xFF, b = (p >> 8) & 0xFF, a = p & 0xFF;
                out[(2 * y) * 512 + 2 * x] = BIT(26) | (r >> 2) | ((g >> 2) << 6) | ((b >> 2) << 12) | ((a >> 2) << 18);
            }
        }
        st.convTicks += svcGetSystemTick() - t2;
        return id;
    }
}

bool Pica3D::init() {
    dvlb = DVLB_ParseFile((u32 *)pica3d_shbin, pica3d_shbin_size);
    if (!dvlb) return false;
    shaderProgramInit(&program);
    shaderProgramSetVsh(&program, &dvlb->DVLE[0]);
    locClipFix = shaderInstanceGetUniformLocation(program.vertexShader, "clipfix");
    for (int i = 0; i < 2; i++) {
        if (!C3D_TexInitVRAM(&images[i], 512, 512, GPU_RGBA8)) return false;
        target[i] = C3D_RenderTargetCreateFromTex(&images[i], GPU_TEXFACE_2D, 0, GPU_RB_DEPTH24_STENCIL8);
        if (!target[i]) return false;
    }
    vbuf = (Vtx *)linearAlloc(MAX_VTX * sizeof(Vtx));
    lin = (uint32_t *)linearAlloc(512 * 512 * 4);
    if (!vbuf || !lin) return false;
    be.renderFrame = renderFrame;
    be.user = nullptr;
    ready = true;
    return true;
}

Render3DBackend *Pica3D::backend() { return &be; }
C3D_Tex *Pica3D::image(uint32_t id) { return (id == 1 || id == 2) ? &images[id - 1] : nullptr; }
void Pica3D::setClipFix(const float m[16]) { memcpy(clipFix, m, sizeof(clipFix)); }
