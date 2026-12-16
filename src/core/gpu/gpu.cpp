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

#include <cstring>
#include "../core.h"
#include "../profile.h"
#ifdef __3DS__
#include <3ds.h>
#endif

// The 2D worker thread (B1 of docs/PICA3D_M3_DESIGN.md's follow-up): std::thread on the PC; on the 3DS a libctru thread on its own
// core (std::thread cannot choose one, and a worker that spins on the emulation's core gains nothing)
namespace {
#ifdef __3DS__
    struct WorkerArg { Gpu *gpu; void (Gpu::*fn)(); };
    void workerEntry(void *p) { WorkerArg *a = (WorkerArg *)p; (a->gpu->*(a->fn))(); }
#endif
}

static void *startWorker(Gpu *gpu, void (Gpu::*fn)(), bool second = false) {
#ifdef __3DS__
    static WorkerArg args[2];
    WorkerArg &arg = args[second];
    arg = { gpu, fn };
    int &core = second ? Settings::thread2DCoreB : Settings::thread2DCore;
    if (core < 0) return nullptr;
    Thread t = threadCreate(workerEntry, &arg, 32 * 1024, 0x2F, core, false);
    if (!t) core = -1;   // core unavailable: draw on the main thread from now on
    return t;
#else
    return new std::thread(fn, gpu);
#endif
}

bool Gpu::onWorker() {
#ifdef __3DS__
    Thread t = threadGetCurrent();
    return t && (t == (Thread)thread || t == (Thread)threadB);
#else
    std::thread::id id = std::this_thread::get_id();
    return (thread && ((std::thread *)thread)->get_id() == id) || (threadB && ((std::thread *)threadB)->get_id() == id);
#endif
}

static void joinWorker(void *t) {
#ifdef __3DS__
    threadJoin((Thread)t, U64_MAX);
    threadFree((Thread)t);
#else
    ((std::thread *)t)->join();
    delete (std::thread *)t;
#endif
}

Gpu::Gpu(Core *core): core(core) {
    // Mark the thread as not drawing to start
    ready.store(false);
    running.store(false);
    drawing.store(0);
    drawingB.store(0);
    lagReset();
}

Gpu::~Gpu() {
    // Clean up the thread (a lagging worker first draws its requested lines)
    sync2D();
    if (thread) {
        running.store(false);
        joinWorker(thread);
    }
    if (threadB) joinWorker(threadB);

    // Clean up any queued framebuffers
    while (!framebuffers.empty()) {
        Buffers &buffers = framebuffers.front();
        delete[] buffers.framebuffer;
        delete[] buffers.hiRes3D;
        framebuffers.pop();
    }
    for (uint32_t *p : pool) delete[] p;   // design 12o
    delete[] fetchPrev;
}

void Gpu::init() {
    // Set the new LCD initialization ready flags on DSi
    if (!core->dsiMode) return;
    dispStat[0] |= BIT(6);
    dispStat[1] |= BIT(6);
}

void Gpu::saveState(FILE *file) {
    // Write state data to the file
    fwrite(dispStat, 2, sizeof(dispStat) / 2, file);
    fwrite(&vCount, sizeof(vCount), 1, file);
    fwrite(&dispCapCnt, sizeof(dispCapCnt), 1, file);
    fwrite(&powCnt1, sizeof(powCnt1), 1, file);
}

void Gpu::loadState(FILE *file) {
    // Read state data from the file
    fread(dispStat, 2, sizeof(dispStat) / 2, file);
    fread(&vCount, sizeof(vCount), 1, file);
    fread(&dispCapCnt, sizeof(dispCapCnt), 1, file);
    fread(&powCnt1, sizeof(powCnt1), 1, file);
}

uint32_t Gpu::rgb5ToRgb8(uint32_t color) {
    // Convert an RGB5 value to an RGB8 value, with RGB6 as an intermediate
    uint8_t r = (((color >> 0) & 0x1F) << 1) * 255 / 63;
    uint8_t g = (((color >> 5) & 0x1F) << 1) * 255 / 63;
    uint8_t b = (((color >> 10) & 0x1F) << 1) * 255 / 63;
    return (0xFF << 24) | (b << 16) | (g << 8) | r;
}

uint32_t Gpu::rgb6ToRgb8(uint32_t color) {
    // Convert an RGB6 value to an RGB8 value
    uint8_t r = ((color >> 0) & 0x3F) * 255 / 63;
    uint8_t g = ((color >> 6) & 0x3F) * 255 / 63;
    uint8_t b = ((color >> 12) & 0x3F) * 255 / 63;
    return (0xFF << 24) | (b << 16) | (g << 8) | r;
}

uint16_t Gpu::rgb6ToRgb5(uint32_t color) {
    // Convert an RGB6 value to an RGB5 value
    uint8_t r = ((color >> 0) & 0x3F) / 2;
    uint8_t g = ((color >> 6) & 0x3F) / 2;
    uint8_t b = ((color >> 12) & 0x3F) / 2;
    return BIT(15) | (b << 10) | (g << 5) | r;
}

bool Gpu::getFrame(uint32_t *out, bool gbaCrop) {
    // Check if a new frame is ready
    if (!ready.load())
        return false;

    // Get the next queued buffers (design 32: a borrowed frame is copied first)
    materialize();
    Buffers &buffers = framebuffers.front();

    if (gbaCrop) {
        // Output the frame in RGB8 format, cropped for GBA
        if (Settings::highRes3D || Settings::screenFilter == 1) {
            // GBA doesn't have 3D, but draw the screen upscaled for consistency
            for (int y = 0; y < 160; y++) {
                uint32_t *line = &out[y * 240 * 4];
                for (int x = 0; x < 240; x++)
                    line[x * 2] = line[x * 2 + 1] = rgb5ToRgb8(buffers.framebuffer[y * 256 + x]);
                memcpy(&line[240 * 2], line, 240 * 8);
            }
        }
        else {
            // Draw to a native resolution buffer
            for (int y = 0; y < 160; y++)
                for (int x = 0; x < 240; x++)
                    out[y * 240 + x] = rgb5ToRgb8(buffers.framebuffer[y * 256 + x]);
        }
    }
    else if (core->gbaMode) {
        int offset = (powCnt1 & BIT(15)) ? 0 : (256 * 192); // Display swap
        uint32_t base = 0x6800000 + gbaBlock * 0x20000;
        gbaBlock = !gbaBlock;

        // The DS draws the GBA screen by capturing it to alternating VRAM blocks and then displaying that
        // While not used officially, it's possible to copy images into VRAM before entering GBA mode to use as a border
        // Output the GBA frame, centered, with the current VRAM border around it
        if (Settings::highRes3D || Settings::screenFilter == 1) {
            // GBA doesn't have 3D, but draw the screen upscaled for consistency
            for (int y = 0; y < 192; y++) {
                uint32_t *line = &out[offset * 4 + y * 256 * 4];
                for (int x = 0; x < 256; x++)
                    line[x * 2] = line[x * 2 + 1] = rgb5ToRgb8((x >= 8 && x < 248 && y >= 16 && y < 176) ? buffers.
                        framebuffer[(y - 16) * 256 + x - 8] : core->memory.read<uint16_t>(0, base + (y * 256 + x) * 2));
                memcpy(&line[256 * 2], line, 256 * 8);
            }

            // Clear the secondary display
            memset(&out[(256 * 192 - offset) * 4], 0, 256 * 192 * 4 * sizeof(uint32_t));
        }
        else {
            // Draw to a native resolution buffer
            for (int y = 0; y < 192; y++)
                for (int x = 0; x < 256; x++)
                    out[offset + y * 256 + x] = rgb5ToRgb8((x >= 8 && x < 248 && y >= 16 && y < 176) ? buffers.
                        framebuffer[(y - 16) * 256 + x - 8] : core->memory.read<uint16_t>(0, base + (y * 256 + x) * 2));

            // Clear the secondary display
            memset(&out[256 * 192 - offset], 0, 256 * 192 * sizeof(uint32_t));
        }
    }
    else {
        // Output the full frame in RGB8 format
        if (Settings::highRes3D || Settings::screenFilter == 1) {
            if (buffers.hiRes3D) {
                // Draw the screens upscaled, replacing any 3D pixels with high-res output
                for (int y = 0; y < 192 * 2; y++) {
                    for (int x = 0; x < 256; x++) {
                        uint32_t value = buffers.framebuffer[y * 256 + x];
                        int i = (y * 2) * (256 * 2) + (x * 2);
                        if (value & BIT(26)) { // 3D
                            uint32_t value2 = buffers.hiRes3D[(i + 0) % (256 * 192 * 4)];
                            out[i + 0] = rgb6ToRgb8((value2 & 0xFC0000) ? value2 : value);
                            value2 = buffers.hiRes3D[(i + 1) % (256 * 192 * 4)];
                            out[i + 1] = rgb6ToRgb8((value2 & 0xFC0000) ? value2 : value);
                            value2 = buffers.hiRes3D[(i + 512) % (256 * 192 * 4)];
                            out[i + 512] = rgb6ToRgb8((value2 & 0xFC0000) ? value2 : value);
                            value2 = buffers.hiRes3D[(i + 513) % (256 * 192 * 4)];
                            out[i + 513] = rgb6ToRgb8((value2 & 0xFC0000) ? value2 : value);
                        }
                        else {
                            uint32_t color = rgb6ToRgb8(value);
                            out[i + 0] = out[i + 1] = color;
                            out[i + 512] = out[i + 513] = color;
                        }
                    }
                }
            }
            else {
                // Even when 3D isn't enabled, draw the screens upscaled for consistency
                for (int y = 0; y < 192 * 2; y++) {
                    uint32_t *line = &out[y * 256 * 4];
                    for (int x = 0; x < 256; x++)
                        line[x * 2] = line[x * 2 + 1] = rgb6ToRgb8(buffers.framebuffer[y * 256 + x]);
                    memcpy(&line[256 * 2], line, 256 * 8);
                }
            }
        }
        else {
            // Draw to a native resolution buffer
            for (int i = 0; i < 256 * 192 * 2; i++)
                out[i] = rgb6ToRgb8(buffers.framebuffer[i]);
        }
    }

    // Free the used buffers
    delete[] buffers.framebuffer;
    delete[] buffers.hiRes3D;

    if (Settings::screenGhost) {
        // Get the size of the output framebuffer
        static uint32_t prev[256 * 192 * 8];
        uint32_t width = (gbaCrop ? 240 : 256) << (Settings::highRes3D || Settings::screenFilter == 1);
        uint32_t height = (gbaCrop ? 160 : (192 * 2)) << (Settings::highRes3D || Settings::screenFilter == 1);
        uint32_t size = width * height;

        // Blend output with the previous frame if ghosting is enabled
        for (uint32_t i = 0; i < size; i++) {
            uint8_t r = (((prev[i] >> 0) & 0xFF) + ((out[i] >> 0) & 0xFF)) >> 1;
            uint8_t g = (((prev[i] >> 8) & 0xFF) + ((out[i] >> 8) & 0xFF)) >> 1;
            uint8_t b = (((prev[i] >> 16) & 0xFF) + ((out[i] >> 16) & 0xFF)) >> 1;
            prev[i] = out[i];
            out[i] = 0xFF000000 | (b << 16) | (g << 8) | r;
        }
    }

    // Remove the frame from the queue
    mutex.lock();
    framebuffers.pop();
    ready.store(!framebuffers.empty());
    mutex.unlock();
    return true;
}

void Gpu::gbaScanline240() {
    if (vCount < 160) {
        if (thread) {
            // Wait for the thread to finish the scanline
            while (drawing.load() != 0)
                std::this_thread::yield();
        }
        else if (frames == 0) {
            // Draw the current scanline
            core->gpu2D[0].drawGbaScanline(vCount);
        }

        // Trigger H-blank DMA transfers for visible scanlines
        core->dma[1].trigger(2);
    }

    // Set the H-blank flag
    dispStat[1] |= BIT(1);

    // Trigger an H-blank IRQ if enabled
    if (dispStat[1] & BIT(4))
        core->interpreter[1].sendInterrupt(1);

    // Reschedule the task for the next scanline
    core->schedule(GBA_SCANLINE240, 308 * 4);
}

void Gpu::gbaScanline308() {
    // Clear the H-blank flag
    dispStat[1] &= ~BIT(1);

    // Move to the next scanline
    switch (++vCount) {
    case 160: // End of visible scanlines
        // Stop the thread now that the frame has been drawn
        if (thread) {
            running.store(false);
            joinWorker(thread);
            thread = nullptr;
        }

        // Set the V-blank flag
        dispStat[1] |= BIT(0);

        // Trigger a V-blank IRQ if enabled
        if (dispStat[1] & BIT(3))
            core->interpreter[1].sendInterrupt(0);

        // Trigger V-blank DMA transfers
        core->dma[1].trigger(1);

        // Allow up to 2 framebuffers to be queued, to preserve frame pacing if emulation runs ahead
        if (frames == 0 && framebuffers.size() < 2) {
            // Copy the completed sub-framebuffer to a new framebuffer
            Buffers buffers;
            buffers.framebuffer = new uint32_t[256 * 160];
            memcpy(buffers.framebuffer, core->gpu2D[0].getFramebuffer(), 256 * 160 * sizeof(uint32_t));

            // Add the frame to the queue
            mutex.lock();
            framebuffers.push(buffers);
            ready.store(true);
            mutex.unlock();
        }

        // Update the frame count to skip frames when non-zero
        if (frames++ >= Settings::frameskip)
            frames = 0;

        // Stop execution here in case the frontend needs to do things
        core->endFrame();
        break;

    case 227: // Last scanline
        // Clear the V-blank flag
        dispStat[1] &= ~BIT(0);
        break;

    case 228: // End of frame
        // Start the next frame
        vCount = 0;
        core->gpu2D[0].reloadRegisters();

        // Start the 2D thread if enabled
        if (Settings::threaded2D && frames == 0 && !thread) {
            running.store(true);
            thread = startWorker(this, &Gpu::drawGbaThreaded);
        }
        break;
    }

    // Update window flags for the next scanline
    core->gpu2D[0].updateWindows(vCount);

    // Signal that the next scanline should start drawing
    if (vCount < 160 && thread)
        drawing.store(1);

    // Check if the current scanline matches the V-counter
    if (vCount == (dispStat[1] >> 8)) {
        // Set the V-counter flag
        dispStat[1] |= BIT(2);

        // Trigger a V-counter IRQ if enabled
        if (dispStat[1] & BIT(5))
            core->interpreter[1].sendInterrupt(2);
    }
    else if (dispStat[1] & BIT(2)) {
        // Clear the V-counter flag on the next line
        dispStat[1] &= ~BIT(2);
    }

    // Reschedule the task for the next scanline
    core->schedule(GBA_SCANLINE308, 308 * 4);
}

void Gpu::scanline256() {
    if (vCount < 192) {
        if (lagMode) {
            // Design 26: the line is queued here, where the single-thread path draws it (a write before this point reaches the line, a
            // later one the next line); wait only when the worker is more than lag2D lines behind, or for this line when it is captured
            lagReq.store(vCount);
            bool capture = displayCapture || (vCount == 0 && (dispCapCnt & BIT(31)));
            int need = capture ? vCount : vCount - Settings::lag2D;
            if (lagDoneLine() < need) waitLag(need);
        }
        else if (thread && threadB) {
            PROF_SCOPE(P_2D_WAIT);   // the emulation waiting for (or helping) the 2D threads
            // Engine B: take it over if its worker has not started the line, else wait for it
            int expected = 1;
            if (drawingB.compare_exchange_strong(expected, 3)) {
                core->gpu2D[1].drawScanline(vCount);
                drawingB.store(0);
            }
            while (drawingB.load() != 0)
                std::this_thread::yield();
            // Engine A: wait for its worker (it draws only engine A when the second worker exists)
            while (drawing.load() != 0)
                std::this_thread::yield();
        }
        else if (thread) {
            PROF_SCOPE(P_2D_WAIT);   // the emulation waiting for (or helping) the 2D thread
            // Make sure the thread has started before changing the state
            while (drawing.load() == 1)
                std::this_thread::yield();

            switch (drawing.exchange(3)) {
            case 2:
                // Draw engine B's scanline if it hasn't started yet (and purposely fall through)
                core->gpu2D[1].drawScanline(vCount);

            case 3:
                // Wait for the thread to finish the scanlines
                while (drawing.load() != 0)
                    std::this_thread::yield();
                break;
            }
        }
        else if (frames == 0) {
            // Draw the current scanlines
            core->gpu2D[0].drawScanline(vCount);
            core->gpu2D[1].drawScanline(vCount);
        }

        // Trigger H-blank DMA transfers for visible scanlines (ARM9 only)
        core->dma[0].trigger(2);

        // Start a display capture at the beginning of the frame if one was requested
        if (vCount == 0 && (dispCapCnt & BIT(31)))
            displayCapture = true;

        // Perform a display capture
        if (displayCapture) {
            // Determine the capture size
            static const uint16_t sizes[] = { 128, 128, 256, 64, 256, 128, 256, 192 };
            const uint16_t *size = &sizes[(dispCapCnt >> 19) & 0x6];
            const uint16_t width = size[0];
            const uint16_t height = size[1];

            // Get the VRAM destination address for the current scanline
            uint32_t base = 0x6800000 + ((dispCapCnt & 0x00030000) >> 16) * 0x20000;
            uint32_t writeOffset = ((dispCapCnt & 0x000C0000) >> 3) + vCount * width * 2;

            // Copy the source contents to memory as a 15-bit bitmap
            switch ((dispCapCnt & 0x60000000) >> 29) { // Capture source
            case 0: { // Source A
                // Choose from 2D engine A or the 3D engine
                // In high-res mode, skip every other pixel when capturing 3D
                uint32_t *source = (dispCapCnt & BIT(24)) ? core->gpu3DRenderer.getLine(vCount) : core->gpu2D[0].getRawLine();
                bool resShift = (Settings::highRes3D && (dispCapCnt & BIT(24)));

                // Copy a scanline to memory
                for (int i = 0; i < width; i++)
                    core->memory.write<uint16_t>(0, base + ((writeOffset + i * 2) & 0x1FFFF), rgb6ToRgb5(source[i << resShift]));
                break;
            }

            case 1: { // Source B
                if (dispCapCnt & BIT(25)) {
                    LOG_CRIT("Unimplemented display capture source: display FIFO\n");
                    break;
                }

                // Get the VRAM source address for the current scanline
                uint32_t readOffset = ((dispCapCnt & 0x0C000000) >> 11) + vCount * width * 2;

                // Copy a scanline to memory
                for (int i = 0; i < width; i++) {
                    uint16_t color = core->memory.read<uint16_t>(0, base + ((readOffset + i * 2) & 0x1FFFF));
                    core->memory.write<uint16_t>(0, base + ((writeOffset + i * 2) & 0x1FFFF), color);
                }
                break;
            }

            default: { // Blended
                if (dispCapCnt & BIT(25)) {
                    LOG_CRIT("Unimplemented display capture source: display FIFO\n");
                    break;
                }

                // Choose from 2D engine A or the 3D engine
                // In high-res mode, skip every other pixel when capturing 3D
                uint32_t *source = (dispCapCnt & BIT(24)) ? core->gpu3DRenderer.getLine(vCount) : core->gpu2D[0].getRawLine();
                bool resShift = (Settings::highRes3D && (dispCapCnt & BIT(24)));

                // Get the VRAM source address for the current scanline
                uint32_t readOffset = ((dispCapCnt & 0x0C000000) >> 11) + vCount * width * 2;

                // Get the blending factors for the two sources
                uint8_t eva = std::min((dispCapCnt >> 0) & 0x1F, (uint32_t)16);
                uint8_t evb = std::min((dispCapCnt >> 8) & 0x1F, (uint32_t)16);

                // Copy a scanline to memory
                for (int i = 0; i < width; i++) {
                    // Get colors from the two sources
                    uint16_t c1 = rgb6ToRgb5(source[i << resShift]);
                    uint16_t c2 = core->memory.read<uint16_t>(0, base + ((readOffset + i * 2) & 0x1FFFF));

                    // Blend the color values
                    uint8_t r = std::min((((c1 >> 0) & 0x1F) * eva + ((c2 >> 0) & 0x1F) * evb) / 16, 31);
                    uint8_t g = std::min((((c1 >> 5) & 0x1F) * eva + ((c2 >> 5) & 0x1F) * evb) / 16, 31);
                    uint8_t b = std::min((((c1 >> 10) & 0x1F) * eva + ((c2 >> 10) & 0x1F) * evb) / 16, 31);

                    uint16_t color = BIT(15) | (b << 10) | (g << 5) | r;
                    core->memory.write<uint16_t>(0, base + ((writeOffset + i * 2) & 0x1FFFF), color);
                }
                break;
            }}

            // End the display capture
            if (vCount + 1 == height) {
                displayCapture = false;
                dispCapCnt &= ~BIT(31);
            }
        }
    }

    // Draw 3D scanlines 48 lines in advance, if the current 3D is dirty
    // If the 3D parameters haven't changed since the last frame, there's no need to draw it again
    // Bit 0 of the dirty variable represents invalidation, and bit 1 represents a frame currently drawing
    bool draw3D = frames == 0 && dirty3D && (core->gpu2D[0].readDispCnt() & BIT(3));
    if (vCount == 215 && !draw3D && core->gpu3DRenderer.specPending())
        core->gpu3DRenderer.cancelSpec(SPEC_NOT_RENDERED);   // design 12c P3: no render at this 215
    if (draw3D && ((vCount + 48) % 263) < 192) {
        if (vCount == 215) dirty3D = BIT(1);
        core->gpu3DRenderer.drawScanline((vCount + 48) % 263);
        if (vCount == 143) dirty3D &= ~BIT(1);
    }

    for (int i = 0; i < 2; i++) {
        // Set the H-blank flag
        dispStat[i] |= BIT(1);

        // Trigger an H-blank IRQ if enabled
        if (dispStat[i] & BIT(4))
            core->interpreter[i].sendInterrupt(1);
    }

    // Reschedule the task for the next scanline
    core->schedule(NDS_SCANLINE256, 355 * 6);
}

void Gpu::scanline355() {
    lineCount++;
    core->gpu3DRenderer.pollSpec();   // design 30: a speculative frame built on another thread is submitted once built
    // Move to the next scanline
    switch (++vCount) {
    case 192: // End of visible scanlines
        // Stop the threads now that the frame has been drawn (a lagging worker's remaining lines are drawn first, with this thread's help)
        core->gpu3DRenderer.finishLateNow(true);   // design 31: a late 3D frame is finished by now (the frontend shows its image)
        if (lagMode) waitLag(191);
        if (thread) {
            running.store(false);
            joinWorker(thread);
            thread = nullptr;
        }
        if (threadB) {
            joinWorker(threadB);
            threadB = nullptr;
        }
        lagMode = false;
        core->memory.guardVram(false);

        for (int i = 0; i < 2; i++) {
            // Set the V-blank flag
            dispStat[i] |= BIT(0);

            // Trigger a V-blank IRQ if enabled
            if (dispStat[i] & BIT(3))
                core->interpreter[i].sendInterrupt(0);

            // Trigger V-blank DMA transfers
            core->dma[i].trigger(1);
        }

        // Swap the buffers of the 3D engine if needed
        if (core->gpu3D.shouldSwap())
            core->gpu3D.swapBuffers();

        // With a 3D backend keep one queued frame: a newer frame replaces an unread one (its 3D image would be overwritten otherwise)
        if (core->gpu3DRenderer.usesBackend() && frames == 0 && framebuffers.size() >= 1) {
            mutex.lock();
            while (!framebuffers.empty()) {
                delete[] framebuffers.front().framebuffer;
                delete[] framebuffers.front().hiRes3D;
                framebuffers.pop();
            }
            ready.store(false);
            mutex.unlock();
        }

        // Allow up to 2 framebuffers to be queued, to preserve frame pacing if emulation runs ahead
        if (frames == 0 && framebuffers.size() < 2) {
            // Copy the completed sub-framebuffers to a new framebuffer
            Buffers buffers;
            buffers.full = true;
            // Design 32: with a frontend that fetches on this thread the frame borrows the 2D framebuffers until scanline 263
            bool borrow = inlineFetch && (powCnt1 & BIT(0));
            if (borrow) {
                buffers.borrowTop = (powCnt1 & BIT(15)) ? 0 : 1;
                borrowed = true;
            }
            else {
                // Design 12o: a recycled buffer (every word is written below) and per half the source with its draw version
                mutex.lock();
                if (!pool.empty()) { buffers.framebuffer = pool.back(); pool.pop_back(); }
                mutex.unlock();
                if (!buffers.framebuffer) buffers.framebuffer = new uint32_t[256 * 192 * 2];
            }
            if (powCnt1 & BIT(0)) {
                int top = (powCnt1 & BIT(15)) ? 0 : 1;   // the engine whose framebuffer is copied to the first half
                buffers.key[0] = ((uint64_t)core->gpu2D[top].drawVersion << 2) | (top + 1);
                buffers.key[1] = ((uint64_t)core->gpu2D[!top].drawVersion << 2) | (!top + 1);
            }
            else {
                buffers.key[0] = buffers.key[1] = 3;
            }
            if (borrow) {
                // design 32: no copy
            }
            else if (powCnt1 & BIT(0)) { // LCDs enabled
                if (powCnt1 & BIT(15)) { // Display swap
                    memcpy(&buffers.framebuffer[0], core->gpu2D[0].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
                    memcpy(&buffers.framebuffer[256 * 192], core->gpu2D[1].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
                }
                else {
                    memcpy(&buffers.framebuffer[0], core->gpu2D[1].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
                    memcpy(&buffers.framebuffer[256 * 192], core->gpu2D[0].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
                }
            }
            else {
                memset(buffers.framebuffer, 0, 256 * 192 * 2 * sizeof(uint32_t));
            }

            // Copy the upscaled 3D output to a new buffer if enabled (with a backend only the id of its image)
            buffers.top3D = (powCnt1 & BIT(15));
            if (core->gpu3DRenderer.usesBackend()) {
                buffers.id3D = (core->gpu2D[0].readDispCnt() & BIT(3)) ? core->gpu3DRenderer.backendId : 0;
            }
            else if (Settings::highRes3D && (core->gpu2D[0].readDispCnt() & BIT(3))) {
                buffers.hiRes3D = new uint32_t[256 * 192 * 4];
                memcpy(buffers.hiRes3D, core->gpu3DRenderer.getLine(0), 256 * 192 * 4 * sizeof(uint32_t));
                buffers.top3D = (powCnt1 & BIT(15));
            }

            // Add the frame to the queue
            mutex.lock();
            framebuffers.push(buffers);
            ready.store(true);
            mutex.unlock();
        }

        // Update the frame count to skip frames when non-zero
        if (frames++ >= Settings::frameskip)
            frames = 0;

        // Apply cheats and stop execution in case the frontend needs to do things
        core->actionReplay.applyCheats();
        core->endFrame();
        break;

    case 262: // Last scanline
        // Clear the V-blank flags
        dispStat[0] &= ~BIT(0);
        dispStat[1] &= ~BIT(0);
        break;

    case 263: // End of frame
        // Design 32: a frame still queued gets its own copy before the 2D engines draw the next one
        materialize();

        // Start the next frame
        vCount = 0;
        core->gpu2D[0].reloadRegisters();
        core->gpu2D[1].reloadRegisters();

        // Start the 2D thread if enabled (it draws a line only once scanline 256 has queued it)
        if (Settings::threaded2D && frames == 0 && !thread) {
            running.store(true);
            bool lag = Settings::lag2D > 0 && Settings::threaded2D == 1 && !core->memory.tcmInVram();   // design 26
            lagReset();
            thread = startWorker(this, lag ? &Gpu::drawLagged : &Gpu::drawThreaded);
            lagMode = lag && thread;
            if (lagMode) core->memory.guardVram(true);
            if (thread && Settings::threaded2D == 2) threadB = startWorker(this, &Gpu::drawThreadedB, true);
        }

        // A 3D backend's frame (submitted 48 scanlines ago) is finished here, on the emulation thread, before line 0 is drawn; design 31:
        // with a lagging worker later, once the GPU has run it
        if (core->gpu3DRenderer.backendPending.load() && !core->gpu3DRenderer.deferFinish())
            core->gpu3DRenderer.finishBackend();

        // Design 12d Q2: a halt at VCOUNT 192 or later is speculated now, its pending frame being finished (design 31: or once finished)
        core->gpu3DRenderer.speculate(true);
        break;
    }

    // Update window flags for the next scanline
    core->gpu2D[0].updateWindows(vCount);
    core->gpu2D[1].updateWindows(vCount);

    // Signal that the next scanline should start drawing (design 26: a lagging worker is given the line at scanline 256)
    if (vCount < 192)
        lineStamp[vCount] = lineCount;
    if (vCount < 192 && thread && !lagMode)
        drawing.store(1);
    if (vCount < 192 && threadB)
        drawingB.store(1);

    for (int i = 0; i < 2; i++) {
        // Check if the current scanline matches the V-counter
        if (vCount == ((dispStat[i] >> 8) | ((dispStat[i] & BIT(7)) << 1))) {
            // Set the V-counter flag
            dispStat[i] |= BIT(2);

            // Trigger a V-counter IRQ if enabled
            if (dispStat[i] & BIT(5))
                core->interpreter[i].sendInterrupt(2);
        }
        else if (dispStat[i] & BIT(2)) {
            // Clear the V-counter flag on the next line
            dispStat[i] &= ~BIT(2);
        }

        // Clear the H-blank flag
        dispStat[i] &= ~BIT(1);
    }

    // Reschedule the task for the next scanline
    core->schedule(NDS_SCANLINE355, 355 * 6);
}

void Gpu::drawGbaThreaded() {
    while (running.load()) {
        // Wait until the next scanline should start
        while (drawing.load() != 1) {
            if (!running.load()) return;
            std::this_thread::yield();
        }

        // Draw the current scanline
        core->gpu2D[0].drawGbaScanline(vCount);

        // Signal that the scanline is finished
        drawing.store(0);
    }
}

void Gpu::drawThreaded() {
    while (running.load()) {
        // Wait until the next scanline should start
        while (drawing.load() != 1) {
            if (!running.load()) return;
            std::this_thread::yield();
        }

        // Draw engine A's scanline
        drawing.store(2);
        core->gpu2D[0].drawScanline(vCount);
        if (threadB) { drawing.store(0); continue; }   // engine B has its own worker

        // Draw engine B's scanline if it hasn't started yet
        if (drawing.exchange(3) == 2)
            core->gpu2D[1].drawScanline(vCount);

        // Signal that the scanlines are finished
        drawing.store(0);
    }
}

void Gpu::lagReset() {
    lagReq.store(-1);
    for (int i = 0; i < 2; i++) {
        lagNext[i].store(0);
        lagBusy[i].store(false);
    }
}

bool Gpu::lagStep(int engine) {
    // Design 26: draw the engine's next requested line unless another thread is drawing one of its lines
    bool expected = false;
    if (!lagBusy[engine].compare_exchange_strong(expected, true)) return false;
    int line = lagNext[engine].load();
    bool draw = line <= lagReq.load();
    if (draw) {
        core->gpu2D[engine].drawScanline(line);
        lagNext[engine].store(line + 1);
    }
    lagBusy[engine].store(false);
    return draw;
}

void Gpu::drawLagged() {
    // Design 26: draw the requested lines of both engines; after the stop (V-blank) the remaining requested lines are drawn before leaving
    while (true) {
        bool drew = lagStep(0);
        drew |= lagStep(1);
        if (drew) continue;
        if (!running.load() && lagDoneLine() >= lagReq.load()) return;
        std::this_thread::yield();
    }
}

void Gpu::waitLag(int line) {
    PROF_SCOPE(P_2D_WAIT);   // the emulation waiting for (or helping) the lagging 2D worker: engine B first, as the line-by-line path
    while (lagDoneLine() < line) {
        core->gpu3DRenderer.pollSpec();   // design 30: a speculative frame built on core 2 meanwhile goes to the GPU now
        if (!lagStep(1) && !lagStep(0))
            std::this_thread::yield();
    }
}

void Gpu::stopWorkers() {
    // Design 26: a state load replaces what the lagging worker reads; it finishes its lines and the frame is completed on this thread
    if (!lagMode) return;
    sync2D();
    running.store(false);
    joinWorker(thread);
    thread = nullptr;
    core->gpu3DRenderer.finishLateNow(true);   // design 31: a late frame needs lag mode; it is finished before lag mode ends
    lagMode = false;
    core->memory.guardVram(false);
}

void Gpu::drawThreadedB() {
    // Second worker: engine B's scanline, unless the emulation thread took it over (compare-exchange 1 -> 2)
    while (running.load()) {
        int expected = 1;
        if (drawingB.compare_exchange_strong(expected, 2)) {
            core->gpu2D[1].drawScanline(vCount);
            drawingB.store(0);
        }
        else std::this_thread::yield();
    }
}

void Gpu::writeDispStat(bool cpu, uint16_t mask, uint16_t value) {
    // Write to one of the DISPSTAT registers
    mask &= 0xFFB8;
    dispStat[cpu] = (dispStat[cpu] & ~mask) | (value & mask);
}

void Gpu::writeDispCapCnt(uint32_t mask, uint32_t value) {
    // Write to the DISPCAPCNT register
    mask &= 0xEF3F1F1F;
    dispCapCnt = (dispCapCnt & ~mask) | (value & mask);
}

void Gpu::writePowCnt1(uint16_t mask, uint16_t value) {
    // Write to the POWCNT1 register
    mask &= 0x820F;
    powCnt1 = (powCnt1 & ~mask) | (value & mask);
}

void Gpu::materialize() {
    // Design 32: every queued frame that borrows the 2D framebuffers gets a (recycled) buffer of its own
    if (!borrowed) return;
    mutex.lock();
    for (size_t n = framebuffers.size(); n > 0; n--) {
        Buffers b = framebuffers.front();
        framebuffers.pop();
        if (b.borrowTop >= 0) {
            if (!pool.empty()) { b.framebuffer = pool.back(); pool.pop_back(); }
            else b.framebuffer = new uint32_t[256 * 192 * 2];
            memcpy(&b.framebuffer[0], core->gpu2D[b.borrowTop].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
            memcpy(&b.framebuffer[256 * 192], core->gpu2D[!b.borrowTop].getFramebuffer(), 256 * 192 * sizeof(uint32_t));
            b.borrowTop = -1;
        }
        framebuffers.push(b);
    }
    borrowed = false;
    mutex.unlock();
}

bool Gpu::getFrameNative(uint32_t *rgb8, uint8_t *mask3D, uint32_t *id3D, bool *top3D, uint32_t *texOrder, int *changed) {
    if (!ready.load())
        return false;
    mutex.lock();
    Buffers buffers = framebuffers.front();
    framebuffers.pop();
    ready.store(!framebuffers.empty());
    if (framebuffers.empty()) borrowed = false;
    mutex.unlock();
    if (!buffers.full) {
        // A GBA frame (the GBA push queues 256 x 160 RGB5 words): build both screens the way getFrame does without cropping (the
        // picture centred in its VRAM border on the displayed screen, the other screen black), as RGB6 words in a full-size buffer.
        // Its key stays 0, so the key skip never applies (the word compare still does).
        uint32_t *full = nullptr;
        mutex.lock();
        if (!pool.empty()) { full = pool.back(); pool.pop_back(); }
        mutex.unlock();
        if (!full) full = new uint32_t[256 * 192 * 2];
        int offset = (powCnt1 & BIT(15)) ? 0 : (256 * 192); // Display swap
        uint32_t base = 0x6800000 + gbaBlock * 0x20000;
        gbaBlock = !gbaBlock;
        for (int y = 0; y < 192; y++) {
            for (int x = 0; x < 256; x++) {
                uint32_t c = (x >= 8 && x < 248 && y >= 16 && y < 176) ? buffers.framebuffer[(y - 16) * 256 + x - 8] :
                    core->memory.read<uint16_t>(0, base + (y * 256 + x) * 2);
                full[offset + y * 256 + x] = ((c << 1) & 0x3E) | (((c >> 4) & 0x3E) << 6) | (((c >> 9) & 0x3E) << 12);
            }
        }
        memset(&full[256 * 192 - offset], 0, 256 * 192 * sizeof(uint32_t));
        delete[] buffers.framebuffer;
        buffers.framebuffer = full;
        buffers.full = true;
    }
    // Per screen: the raw frame of the previous call is kept; an equal half keeps the outputs of that call (with changed given).
    // rgb6ToRgb8 through a table of its 64 values
    // Design 12o: the previous raw frame and its keys are members (a new Gpu starts without one)
    static uint8_t lut[64];
    static bool lutReady = false;
    if (!lutReady) { for (int c = 0; c < 64; c++) lut[c] = c * 255 / 63; lutReady = true; }
    if (!fetchPrev) fetchPrev = new uint32_t[256 * 192 * 2];
    if (changed) *changed = 0;
    else fetchValid[0] = fetchValid[1] = false;   // a call without changed does not keep the raw frames: the next comparison must not use them
    for (int half = 0; half < 2; half++) {
        // Design 32: a borrowed half is read from its 2D engine (fetched before scanline 263, so not drawn meanwhile)
        const uint32_t *src = buffers.borrowTop >= 0 ? core->gpu2D[half ? !buffers.borrowTop : buffers.borrowTop].getFramebuffer()
                                                     : &buffers.framebuffer[half * 256 * 192];
        uint32_t *prev = &fetchPrev[half * 256 * 192];
        // Design 12o: the same known source with the same draw version holds the same pixels (key 0: unknown, never skipped)
        if (changed && fetchValid[half] && buffers.key[half] && fetchKey[half] == buffers.key[half]) continue;
        if (changed && fetchValid[half]) {
            bool same = true;
            for (int i = 0; i < 256 * 192 && same; i += 4)
                same = !((src[i] ^ prev[i]) | (src[i + 1] ^ prev[i + 1]) | (src[i + 2] ^ prev[i + 2]) | (src[i + 3] ^ prev[i + 3]));
            if (same) { fetchKey[half] = buffers.key[half]; continue; }
        }
        if (changed) { *changed |= 1 << half; memcpy(prev, src, 256 * 192 * 4); fetchValid[half] = true; fetchKey[half] = buffers.key[half]; }
        for (int j = 0; j < 256 * 192; j++) {
            int i = half * 256 * 192 + j;
            uint32_t v = src[j];
            uint32_t c = 0xFF000000 | (lut[(v >> 12) & 0x3F] << 16) | (lut[(v >> 6) & 0x3F] << 8) | lut[v & 0x3F];
            rgb8[i] = c;
            mask3D[i] = (v >> 26) & 1;
            if (texOrder) texOrder[i] = __builtin_bswap32(c);
        }
    }
    *id3D = buffers.id3D;
    *top3D = buffers.top3D;
    mutex.lock();   // design 12o: recycle the buffer (at most 4 kept)
    if (!buffers.framebuffer) {}   // design 32: borrowed
    else if (pool.size() < 4) pool.push_back(buffers.framebuffer); else delete[] buffers.framebuffer;   // always full size here
    mutex.unlock();
    delete[] buffers.hiRes3D;
    return true;
}
