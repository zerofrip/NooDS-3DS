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
struct Render3DFrame {                      // read-only view, valid during renderFrame(); a speculation's copy until commit/cancel
    const _Polygon *polygons; int polygonCount;
    const Vertex *vertices; int vertexCount;
    uint16_t disp3DCnt; uint32_t clearColor; uint16_t clearDepth;
    const uint16_t *toonTable; const uint16_t *edgeColor;
    uint32_t fogColor; uint16_t fogOffset; const uint8_t *fogTable;
    Gpu3DRenderer *renderer;                // texData()/palData() read the 3D texture and palette slots
    bool highRes;                           // Settings::highRes3D the frame is rendered for (the vertices are scaled by it)
};
struct Render3DBackend {
    // Renders the frame; writes the native samples into `out` at word (2y) * 512 + 2x for y < 192, x < 256, as
    // BIT(26) | RGB6 | A6 << 18; returns the id of the high-resolution image kept for the display (0 = none)
    uint32_t (*renderFrame)(void *user, const Render3DFrame &frame, uint32_t *out);
    // Optional: when set, renderFrame only submits the GPU work and finishFrame waits for it and writes `out`; the core calls it
    // before the first use of the 3D lines (the GPU then overlaps the 48 scanlines NooDS draws the 3D in advance)
    void (*finishFrame)(void *user, uint32_t *out);
    void *user;
    // Optional, speculative submission (design 12c P2, needs finishFrame): `speculate` builds and submits the frame now and returns a
    // handle (0: not submitted); it does not write `out` and takes the image slot the next renderFrame would take. `commit` makes it the
    // frame the next finishFrame finishes and returns its id; `cancel` gives the slot back and waits until the GPU no longer reads
    // the speculative work. The frame passed to `speculate` is valid only during the call
    uint32_t (*speculate)(void *user, const Render3DFrame &frame) = nullptr;
    uint32_t (*commit)(void *user, uint32_t handle) = nullptr;
    void (*cancel)(void *user, uint32_t handle) = nullptr;
    // Optional (design 30): called on the emulation thread once per scanline while a speculative frame is outstanding; a backend
    // that builds the frame on another thread submits it from here once built. With it, the frame passed to `speculate` is read
    // until `commit` or `cancel` (its lists and tables are the renderer's speculation copies)
    void (*poll)(void *user) = nullptr;
    // Optional (design 31): non-blocking, on the emulation thread: true once the GPU has run the submitted frame (finishFrame will not
    // wait). With it, a lagging 2D worker (design 26) lets the frame finish after line 0 instead of at the end of the frame
    bool (*gpuDone)(void *user) = nullptr;
    // Optional (design 33): with it finishFrame writes nothing into `out`; the core calls convertLine(out, line) once per native line
    // (y < 192) of each finished frame before that line is first read, on the thread reading it (the emulation thread or a 2D worker).
    // The backend keeps the finished frame's image until the next finishFrame
    void (*convertLine)(void *user, uint32_t *out, int line) = nullptr;
};

// Speculative 3D submission (design 12c): causes of a cancel, and the counters (since the last reset by the frontend)
enum SpecCause { SPEC_LISTS, SPEC_REGISTERS, SPEC_VRAM, SPEC_RESOLUTION, SPEC_NOT_RENDERED, SPEC_STATE_LOAD, SPEC_REPLACED, SPEC_OTHER, SPEC_CAUSES };
struct SpecCounters {
    uint32_t speculated = 0, committed = 0, cancelled[SPEC_CAUSES] = {}, paused = 0;
    uint32_t afterSwap = 0;                 // list-changing commands executed after SWAP_BUFFERS in its batch (V2)
    uint32_t deferred = 0, busy = 0;        // halts at VCOUNT 192 or later marked for line 0 (12d Q2); halts with a backend frame pending
};

class Gpu3DRenderer {
public:
    void setBackend(Render3DBackend *b) { backend = b; }
    bool usesBackend();
    static SpecCounters spec;
    void speculate(bool deferred = false);  // design 12c P1: once per halt, at the end of the batch that executed SWAP_BUFFERS;
                                            // 12d Q2: deferred = true at the start of line 0 for a halt marked at VCOUNT 192 or later
    void clearDeferred() { specDeferred = false; }
    void cancelSpec(int cause);             // no-op without a speculative frame
    bool specPending() { return specHandle != 0; }
    // Design 30: submits a speculative frame built on another thread; design 31: finishes a late frame once the GPU has run it.
    // Emulation thread, once per scanline and while it waits for the lagging 2D worker
    void pollSpec() {
        if (specHandle && backend->poll) backend->poll(backend->user);
        if (finishLate.load(std::memory_order_relaxed) && backend->gpuDone(backend->user)) finishLateNow(true);
    }
    bool deferFinish();                     // design 31: at the end of the frame, instead of finishBackend; false: not deferrable
    void finishLateNow(bool spec);          // design 31: finishes a late frame (blocking); spec: run a halt marked meanwhile
    std::atomic<bool> finishLate{false};    // design 31: the pending frame finishes after line 0 (set by the emulation thread; finishBackend clears it)
    uint32_t vramGeneration();                                                           // design 30: Memory::vramGen
    Render3DFrame currentFrame();           // the inputs a render at scanline 215 would read now
    uint32_t backendId = 0;
    std::atomic<int> backendPending{0};     // 1: submitted, not finished; 2: being finished
    // Design 33: per native line of the finished frame with a convertLine backend: 0 not converted, 1 being converted, 2 converted
    std::atomic<uint8_t> convState[192];
    void convertRow(int line);
    void convertAll() { for (int i = 0; i < 192; i++) convertRow(i); }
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

    // The speculative frame (design 12c): its handle, copies of the lists and registers, the VRAM generation and resolution
    uint32_t specHandle = 0;
    _Polygon *specPolygons = nullptr;
    Vertex *specVertices = nullptr;
    uint16_t specPolygonCount = 0, specVertexCount = 0;
    uint16_t specDisp3DCnt = 0, specClearDepth = 0, specFogOffset = 0;
    uint32_t specClearColor = 0, specFogColor = 0;
    uint16_t specToonTable[32] = {}, specEdgeColor[8] = {};
    uint8_t specFogTable[32] = {};
    uint32_t specVramGen = 0;
    bool specHighRes = false;
    int specCancelRun = 0, specPause = 0;   // back-off (P6): consecutive cancels, swaps left without speculation
    bool specDeferred = false;              // 12d Q2: a halt at VCOUNT 192 or later waits for line 0
    int validateSpec();                     // P3: -1 if the speculative frame equals the 215 inputs, else the cause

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
