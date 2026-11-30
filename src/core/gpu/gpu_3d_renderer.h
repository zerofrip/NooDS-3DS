/*
    Copyright 2019-2026 Hydr8gon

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

#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

class Core;
struct Vertex;
struct _Polygon;

class Gpu3DRenderer;

// External 3D renderer (docs/PICA3D_M3_DESIGN.md section 2): the frontend renders the frame and fills the native samples
struct Render3DFrame {                      // read-only view, valid during renderFrame()
    const _Polygon *polygons; int polygonCount;
    const Vertex *vertices; int vertexCount;
    uint16_t disp3DCnt; uint32_t clearColor; uint16_t clearDepth;
    const uint16_t *toonTable; const uint16_t *edgeColor;
    uint32_t fogColor; uint16_t fogOffset; const uint8_t *fogTable;
    Gpu3DRenderer *renderer;                // texData()/palData() read the 3D texture and palette slots
};
struct Render3DBackend {
    // Renders the frame; writes the native samples into `out` at word (2y) * 512 + 2x for y < 192, x < 256, as
    // BIT(26) | RGB6 | A6 << 18; returns the id of the high-resolution image kept for the display (0 = none)
    uint32_t (*renderFrame)(void *user, const Render3DFrame &frame, uint32_t *out);
    // Optional: when set, renderFrame only submits the GPU work and finishFrame waits for it and writes `out`; the core calls it
    // before the first use of the 3D lines (the GPU then overlaps the 48 scanlines NooDS draws the 3D in advance)
    void (*finishFrame)(void *user, uint32_t *out);
    void *user;
};

class Gpu3DRenderer {
public:
    void setBackend(Render3DBackend *b) { backend = b; }
    bool usesBackend();
    uint32_t backendId = 0;
    std::atomic<int> backendPending{0};     // 1: submitted, not finished; 2: being finished
    void finishBackend();
    int frameNo = 0;                        // 3D frames drawn (drawScanline(0) calls)
    void dumpNative();
    bool dumpDue();                 // id returned by the backend for the frame being displayed
    uint8_t *texData(uint32_t address) { return getTexture(address); }
    uint8_t *palData(uint32_t address) { return getPalette(address); }
    // One texel as the software renderer reads it (RGBA6), for decoding whole textures (s, t inside the texture)
    uint32_t texel(const _Polygon *p, int s, int t) { return readTexture(const_cast<_Polygon*>(p), s, t); }

    Gpu3DRenderer(Core *core);
    ~Gpu3DRenderer();

    void saveState(FILE *file);
    void loadState(FILE *file);

    void drawScanline(int line);
    uint32_t *getLine(int line);

    uint16_t readDisp3DCnt() { return disp3DCnt; }

    void writeDisp3DCnt(uint16_t mask, uint16_t value);
    void writeEdgeColor(int index, uint16_t mask, uint16_t value);
    void writeClearColor(uint32_t mask, uint32_t value);
    void writeClearDepth(uint16_t mask, uint16_t value);
    void writeFogColor(uint32_t mask, uint32_t value);
    void writeFogOffset(uint16_t mask, uint16_t value);
    void writeFogTable(int index, uint8_t value);
    void writeToonTable(int index, uint16_t mask, uint16_t value);

private:
    Core *core;
    Render3DBackend *backend = nullptr;

    bool resShift = false;
    uint32_t framebuffer[2][256 * 192 * 4] = {};
    int32_t depthBuffer[2][256 * 192 * 4] = {};
    uint32_t attribBuffer[2][256 * 192 * 4] = {};
    uint8_t stencilBuffer[256 * 192 * 4] = {};
    bool stencilClear[256 * 2] = {};

    int polygonTop[2048] = {};
    int polygonBot[2048] = {};

    uint8_t activeThreads = 0;
    std::vector<std::thread*> threads;
    std::atomic<int> ready[192 * 2];

    uint16_t disp3DCnt = 0;
    uint16_t edgeColor[8] = {};
    uint32_t clearColor = 0;
    uint16_t clearDepth = 0;
    uint32_t fogColor = 0;
    uint16_t fogOffset = 0;
    uint8_t fogTable[32] = {};
    uint16_t toonTable[32] = {};

    static uint32_t rgba5ToRgba6(uint32_t color);

    uint32_t *getLine1(int line);

    void drawThreaded(int thread);
    void drawScanline1(int line);
    void finishScanline(int line);

    uint8_t *getTexture(uint32_t address);
    uint8_t *getPalette(uint32_t address);

    static uint32_t interpolateLinear(uint32_t v1, uint32_t v2, uint32_t x1, uint32_t x, uint32_t x2);
    static uint32_t interpolateLinRev(uint32_t v1, uint32_t v2, uint32_t x1, uint32_t x, uint32_t x2);
    static uint32_t interpolateFactor(uint32_t factor, uint32_t shift, uint32_t v1, uint32_t v2);
    static uint32_t interpolateColor(uint32_t c1, uint32_t c2, uint32_t x1, uint32_t x, uint32_t x2);

    uint32_t readTexture(_Polygon *polygon, int s, int t);
    void drawPolygon(int line, int polygonIndex);
};
