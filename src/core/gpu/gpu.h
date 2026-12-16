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

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <thread>
#include <mutex>
#include <queue>
#include <vector>

#include "../defines.h"

class Core;

class Gpu {
public:
    Gpu(Core *core);
    ~Gpu();

    void init();
    void saveState(FILE *file);
    void loadState(FILE *file);

    bool getFrame(uint32_t *out, bool gbaCrop);
    // Design 32: the frontend fetches frames on the emulation thread between runCore calls. The frame queued at V-blank then refers
    // to the 2D engines' framebuffers (no copy); materialize copies a frame still queued before they are drawn again (scanline 263,
    // GBA mode)
    bool inlineFetch = false;
    void materialize();
    // Native composited frame (256 x 384, RGB8), per pixel 1 where the composited pixel came from the 3D layer, the backend id of the 3D
    // image and the screen it belongs to (true: top). Returns false when no frame is queued.
    // texOrder (optional): the same pixels byte-swapped (0xRRGGBBAA words, the PICA RGBA8 texel order) for a GPU upload
    // changed (optional): bit 0 top, bit 1 bottom screen differs from the previous call's; an unchanged half is not converted again,
    // so the caller must keep rgb8, mask3D and texOrder between calls
    bool getFrameNative(uint32_t *rgb8, uint8_t *mask3D, uint32_t *id3D, bool *top3D, uint32_t *texOrder = nullptr, int *changed = nullptr);
    void invalidate3D() { dirty3D |= BIT(0); }

    void gbaScanline240();
    void gbaScanline308();
    void scanline256();
    void scanline355();

    uint16_t readDispStat(bool cpu) { return dispStat[cpu]; }
    uint16_t readVCount() { return vCount; }
    uint32_t readDispCapCnt() { return dispCapCnt; }
    uint16_t readPowCnt1() { return powCnt1; }

    void writeDispStat(bool cpu, uint16_t mask, uint16_t value);
    void writeDispCapCnt(uint32_t mask, uint32_t value);
    void writePowCnt1(uint16_t mask, uint16_t value);

private:
    Core *core;

    struct Buffers {
        uint32_t *framebuffer = nullptr;
        uint32_t *hiRes3D = nullptr;
        bool top3D = false;
        uint32_t id3D = 0;                  // backend image of the 3D layer (docs/PICA3D_M3_DESIGN.md section 7)
        uint64_t key[2] = {};               // design 12o: per half (engine + 1) | draw version << 2, 3 = LCDs off, 0 = unknown
        bool full = false;                  // design 12o: a 256 x 384 buffer (the NDS push, or a GBA frame expanded by getFrameNative); only these are recycled
        int borrowTop = -1;                 // design 32: >= 0: no copy (framebuffer null), the halves are gpu2D[borrowTop] and gpu2D[!borrowTop]
    };
    bool borrowed = false;                  // design 32: a queued frame may borrow the 2D framebuffers
    std::vector<uint32_t *> pool;           // design 12o: recycled 256 x 384 frame buffers (under mutex)
    uint32_t *fetchPrev = nullptr;          // design 12o: getFrameNative's previous raw frame, its validity and keys per half
    bool fetchValid[2] = {};
    uint64_t fetchKey[2] = {};

    std::queue<Buffers> framebuffers;
    std::atomic<bool> ready;
    std::mutex mutex;

    std::atomic<bool> running;
    std::atomic<int> drawing;
    void *thread = nullptr;               // 2D worker: std::thread on the PC, a libctru thread on core 2 of a New 3DS
    void *threadB = nullptr;              // optional second worker for engine B (Settings::threaded2D == 2; core 1 on the 3DS)
    std::atomic<int> drawingB;            // engine B: 0 idle, 1 requested, 2 the worker draws, 3 the emulation thread took it over

    int frames = 0;
    bool gbaBlock = true;
    bool displayCapture = false;
    uint8_t dirty3D = 0;

    uint16_t dispStat[2] = {};
    uint16_t vCount = 0;

public:
    uint32_t lineCount = 0;   // scanlines since start (NDS), for the engine B skip (Settings::skipStatic2D); not saved

private:
    uint32_t dispCapCnt = 0;
    uint16_t powCnt1 = 0;

    static uint32_t rgb5ToRgb8(uint32_t color);
    static uint32_t rgb6ToRgb8(uint32_t color);
    static uint16_t rgb6ToRgb5(uint32_t color);

    void drawGbaThreaded();
    void drawThreaded();
    void drawThreadedB();
    void drawLagged();

public:
    uint32_t lineStamp[192] = {};   // design 26: lineCount when each visible line was started (the engine B skip of a line drawn later)

    // Design 26: the 2D worker draws up to Settings::lag2D lines behind; an input of the 2D engines is changed only after it caught up
    bool lagMode = false;
    bool lagActive() { return lagMode; }
    bool onWorker();                      // design 31: the calling thread is a 2D worker
    void sync2D() { if (lagMode && lagDoneLine() < lagReq.load()) waitLag(lagReq.load()); }
    void stopWorkers();

private:
    // Design 26: the last visible line requested from the lagging worker (-1: none); per engine the next line to draw and whether a
    // thread draws it (the worker, or the emulation thread while it waits): each engine's lines in order, the two engines in parallel
    std::atomic<int> lagReq;
    std::atomic<int> lagNext[2];
    std::atomic<bool> lagBusy[2];
    int lagDoneLine() { return std::min(lagNext[0].load(), lagNext[1].load()) - 1; }
    bool lagStep(int engine);
    void waitLag(int line);
    void lagReset();
};
