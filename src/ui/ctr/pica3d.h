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

// PICA200 backend of the DS 3D renderer (docs/PICA3D_M3_DESIGN.md, milestone M3a)
#pragma once

#include <citro2d.h>
#include <citro3d.h>
#include "../../core/gpu/gpu_3d_renderer.h"

struct Pica3DStats {
    uint32_t frames = 0, polygons = 0, triangles = 0, drawCalls = 0;
    uint32_t texDecoded = 0, texCached = 0, texBytes = 0;
    uint64_t hashTicks = 0, decodeTicks = 0;
    // texscale=1 (docs/TEXSCALE_3DS.md): 2x copies completed, decodes left unscaled (animated), jobs dropped (content changed or
    // evicted first), copies without memory, draws whose wrap mode differs from the one the border was built with; decodes left
    // unscaled because the queue held its byte cap; re-decodes of a once-animated texture that stayed unchanged; scaling time
    uint32_t texScaled = 0, texScaleSkipped = 0, texScaleDropped = 0, texScaleNoMem = 0, texScaleWrapDiff = 0;
    uint32_t texScaleQueueFull = 0, texScaleRescan = 0;
    uint64_t texScaleTicks = 0;
    uint32_t textured = 0, shadow = 0, wireframe = 0, wbuffer = 0, depthEqual = 0, skippedW = 0;   // per second, features not (yet) handled
    uint32_t shadowD1 = 0, shadowD2 = 0, shadowD3 = 0, shadowD5 = 0, shadowD6 = 0;   // per second, shadow deviations D1-D6 (design 14)
    uint32_t fogFrames = 0, fogDF1 = 0, fogDF2 = 0, fogDF3 = 0, fogDF4a = 0, fogDF4b = 0, fogDF5 = 0, fogDF7 = 0;   // design 16; DF2: max of 128
    uint32_t edgeFrames = 0, edgeDE1 = 0, edgeDE2 = 0, edgeDE2b = 0, edgeDE3 = 0, edgeDE4 = 0, edgeDE9 = 0, edgeDE10 = 0, edgeDE11 = 0;   // design 17
    uint32_t edgeLow = 0;   // design 24: frames whose edge marking ran at 256 x 192 (edgelo=1)
    uint32_t edgeArea = 0, edgeScreen = 0;   // design 17.3: sum of the depth-writing area in percent of the image, frames with the screen-space E1c
    double gpuDrawMs = 0;   // the GPU's own time for the submitted 3D queue (C3D_GetDrawingTime: queue run to queue finish)
    uint32_t gpuDrawFrames = 0;   // frames gpuDrawMs was measured for (rendered at scanline 215; a committed speculation is not measurable)
    uint64_t buildTicks = 0, gpuTicks = 0, convTicks = 0, waitTicks = 0;   // gpu: submission; wait: the overlap that was left
};

namespace Pica3D {
    extern Pica3DStats stats;
    bool init();                                      // shader, targets, buffers; false on failure
    void quiesce();                                   // design 30: waits for a speculative build still running (exit)
    Render3DBackend *backend();
    C3D_Tex *image(uint32_t id);                      // high-resolution 3D image of a returned id (512 x 512, 512 x 384 used)
    void setClipFix(const float m[16]);               // orientation of the offscreen target (TEST T4)
    // Draws the high-resolution 3D image `id` over a native frame already drawn at (x, y) with the given scale on the current
    // target (screen width w for the projection): sub-pixels whose 3D alpha is non-zero, inside pixels marked in `mask` (256 x 192)
    void drawHiRes(uint32_t id, const uint8_t *mask, float x, float y, float scale, int screenWidth);
    // CHOICE after the console hang of the shader merge (2026-11-30): the copy of the 3D image gets alpha 255 where a
    // high-resolution sub-pixel replaces the native pixel (F4: mask set and 3D alpha non-zero) and 0 elsewhere; the caller
    // draws the returned image with citro2d over the native frame (512 x 384 at scale / 2)
    bool overlay(uint32_t id, const uint8_t *mask, C2D_Image *out);
    // Console probe: draws a synthetic triangle through progressively more of the backend's GPU state, waits for each step with
    // a timeout and logs it, so a GPU hang shows the first failing step in the log (returns the number of steps that completed)
    int probe(FILE *log);
    uint32_t imageCrc(uint32_t id);                   // CRC-32 of the 512 x 384 part of the high-resolution image `id` (console traces, 12c V4)
    extern int debug;
    extern int edgeLow;                               // options.txt edgelo=1 (read by init): edge marking at 256 x 192 (design 24, default 1)
    const char *texScaleLine(double ticksPerMs, double frames);   // the per-second texscale log line ("" when off)
    extern int texScale;                              // options.txt texscale=1 (read by init): xBRZ 2x copies of the textures (default 0: off)
    extern int lateFinish;                            // options.txt late3d=0|1 (read by init): design 31 late finish (default 1)
    extern int lazyConvert;                           // options.txt lazy3d=0|1 (read by init): design 33 per-line conversion (default 1)
    extern int asyncBuild;                            // options.txt build3d=0|1 (read by init): speculative frames built on core 2 (design 30, default 1)
    extern int texScaleBudgetUs;                      // options.txt texscalems=N: scaling time per 3D frame (default 3 ms)
    extern volatile int stage;                        // last step reached (watchdog log)                                 // bit 0: depth test always; bit 1: viewport 512 x 512; bit 2: z = -w / 2
}
