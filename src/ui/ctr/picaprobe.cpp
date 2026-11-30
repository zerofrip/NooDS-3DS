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


// The standalone PICA probe (hwtest-staging/picaprobe, stages 4-6, all passed on the console) run inside the NooDS app, to
// tell whether the NooDS process environment makes the backend's GPU work hang (2026-11-30 investigation)

#include <3ds.h>
#include <citro2d.h>
#include <citro3d.h>
#include <cstdio>
#include <cstring>
#include "pica3d_shbin.h"

void picaStandaloneProbe(FILE *log, const char *tag) {
    auto note = [&](const char *s) { if (log) { fprintf(log, "sprobe %s: %s\n", tag, s); fflush(log); } };
    struct PVtx { float x, y, z, w, r, g, b, a; };
    struct PTc { float s, t; };
    C3D_RenderTarget *off = C3D_RenderTargetCreate(512, 384, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
    uint32_t *lin = (uint32_t *)linearAlloc(512 * 384 * 4);
    DVLB_s *dv = DVLB_ParseFile((u32 *)pica3d_shbin, pica3d_shbin_size);
    shaderProgram_s prog; shaderProgramInit(&prog); shaderProgramSetVsh(&prog, &dv->DVLE[0]);
    int loc = shaderInstanceGetUniformLocation(prog.vertexShader, "clipfix");
    PVtx *pv = (PVtx *)linearAlloc(3 * sizeof(PVtx)); PTc *pt = (PTc *)linearAlloc(3 * sizeof(PTc));
    PVtx tri[3] = { { -0.5f, -0.5f, -0.5f, 1, 1, 0, 0, 1 }, { 0.5f, -0.5f, -0.5f, 1, 0, 1, 0, 1 }, { 0.0f, 0.5f, -0.5f, 1, 0, 0, 1, 1 } };
    PTc tc[3] = { { 0, 0 }, { 1, 0 }, { 0.5f, 1 } };
    memcpy(pv, tri, sizeof(tri)); memcpy(pt, tc, sizeof(tc));
    GSPGPU_FlushDataCache(pv, sizeof(tri)); GSPGPU_FlushDataCache(pt, sizeof(tc));
    C3D_Tex tex; C3D_TexInit(&tex, 64, 64, GPU_RGBA8); memset(tex.data, 0xFF, 64 * 64 * 4); C3D_TexFlush(&tex);
    C3D_RenderTarget *top = C2D_CreateScreenTarget(GFX_TOP, GFX_LEFT);
    char b[96];
    snprintf(b, sizeof b, "start (offscreen %s)", off ? "ok" : "FAILED"); note(b);
    for (int f = 0; f < 600 && aptMainLoop(); f++) {
        C3D_FrameBegin(0);
        C3D_RenderTargetClear(off, C3D_CLEAR_ALL, 0x000000FF, 0x00FFFFFF);
        C3D_FrameDrawOn(off);
        C3D_BindProgram(&prog);
        C3D_Mtx m; Mtx_Identity(&m); C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, loc, &m);
        C3D_AttrInfo *ai = C3D_GetAttrInfo(); AttrInfo_Init(ai);
        AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 4); AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 4); AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 2);
        C3D_BufInfo *bi = C3D_GetBufInfo(); BufInfo_Init(bi); BufInfo_Add(bi, pv, sizeof(PVtx), 2, 0x10); BufInfo_Add(bi, pt, sizeof(PTc), 1, 0x2);
        for (int k = 0; k < 6; k++) C3D_TexEnvInit(C3D_GetTexEnv(k));
        C3D_TexBind(0, &tex);
        C3D_TexEnv *e0 = C3D_GetTexEnv(0); C3D_TexEnvSrc(e0, C3D_Both, GPU_TEXTURE0, GPU_PRIMARY_COLOR, GPU_PRIMARY_COLOR); C3D_TexEnvFunc(e0, C3D_Both, GPU_MODULATE);
        C3D_CullFace(GPU_CULL_NONE);
        C3D_DepthMap(true, -1.0f, 0.0f);
        C3D_DepthTest(true, GPU_LESS, GPU_WRITE_ALL);
        C3D_StencilTest(true, GPU_ALWAYS, 1, 0xFF, 0xFF);
        C3D_StencilOp(GPU_STENCIL_KEEP, GPU_STENCIL_KEEP, GPU_STENCIL_REPLACE);
        C3D_AlphaTest(true, GPU_GREATER, 0);
        C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
        C3D_DrawArrays(GPU_TRIANGLES, 0, 3);
        C3D_FrameSplit(GX_CMDLIST_FLUSH);
        C3D_SyncDisplayTransfer((u32 *)off->frameBuf.colorBuf, GX_BUFFER_DIM(512, 384), (u32 *)lin, GX_BUFFER_DIM(512, 384),
            GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) |
            GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO));
        C3D_FrameEnd(GX_CMDLIST_FLUSH);
        int i; for (i = 0; i < 300; i++) { if (C3D_FrameBegin(C3D_FRAME_NONBLOCK)) { C3D_FrameEnd(GX_CMDLIST_FLUSH); break; } svcSleepThread(1000000LL); }
        if (i == 300) { snprintf(b, sizeof b, "frame %d: GPU did not finish in 300 ms", f); note(b); return; }
        C2D_Prepare();
        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C2D_TargetClear(top, 0xFF000000);
        C2D_SceneBegin(top);
        C3D_FrameEnd(0);
        if (f % 100 == 99) { snprintf(b, sizeof b, "frame %d ok", f); note(b); }
    }
    note("done");
    C3D_TexDelete(&tex);
    C3D_RenderTargetDelete(off);
    linearFree(lin); linearFree(pv); linearFree(pt);
    shaderProgramFree(&prog); DVLB_Free(dv);
}
