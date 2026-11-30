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

#include <citro3d.h>
#include "../../core/gpu/gpu_3d_renderer.h"

struct Pica3DStats {
    uint32_t frames = 0, polygons = 0, triangles = 0, drawCalls = 0;
    uint32_t textured = 0, shadow = 0, wireframe = 0, wbuffer = 0, depthEqual = 0, skippedW = 0;   // per second, features not (yet) handled
    uint64_t buildTicks = 0, gpuTicks = 0, convTicks = 0;
};

namespace Pica3D {
    extern Pica3DStats stats;
    bool init();                                      // shader, targets, buffers; false on failure
    Render3DBackend *backend();
    C3D_Tex *image(uint32_t id);                      // high-resolution 3D image of a returned id (512 x 512, 512 x 384 used)
    void setClipFix(const float m[16]);               // orientation of the offscreen target (TEST T4)
    extern int debug;                                 // bit 0: depth test always; bit 1: viewport 512 x 512; bit 2: z = -w / 2
}
