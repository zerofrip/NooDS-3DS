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

#include <cstdint>
#include <cstdio>

class Core;

class Gpu2D {
public:
    Gpu2D(Core *core, bool engine);
    void saveState(FILE *file);
    void loadState(FILE *file);

    void reloadRegisters();
    // An input of the engine's scanlines changed (engine B skip, Settings::skipStatic2D); ahead: stamped 263 lines in the future, so the
    // rest of this frame and all of the next are drawn (every register, VRAMCNT or POWCNT1 change, also in V-blank; a state load;
    // BGxX/Y and WINxH by their stored state, BGxX/Y ahead only in the visible lines)
    void markChanged(bool ahead = false);
    uint32_t lastChange = 0;
    static uint32_t skippedLines;   // engine B scanlines not drawn (counter for the log)
    void updateWindows(int line);
    void drawGbaScanline(int line);
    void drawScanline(int line);

    uint32_t *getFramebuffer() { return framebuffer; }
    // Design 12o: scanlines drawn into the framebuffer since construction (only drawScanline and drawGbaScanline write it)
    uint32_t drawVersion = 0;
    uint32_t *getRawLine() { return layers[0]; }

    uint32_t readDispCnt() { return dispCnt; }
    uint16_t readBgCnt(int bg) { return bgCnt[bg]; }
    uint16_t readWinIn() { return winIn; }
    uint16_t readWinOut() { return winOut; }
    uint16_t readBldCnt() { return bldCnt; }
    uint16_t readBldAlpha() { return bldAlpha; }
    uint16_t readMasterBright() { return masterBright; }

    void writeDispCnt(uint32_t mask, uint32_t value);
    void writeBgCnt(int bg, uint16_t mask, uint16_t value);
    void writeBgHOfs(int bg, uint16_t mask, uint16_t value);
    void writeBgVOfs(int bg, uint16_t mask, uint16_t value);
    void writeBgPA(int bg, uint16_t mask, uint16_t value);
    void writeBgPB(int bg, uint16_t mask, uint16_t value);
    void writeBgPC(int bg, uint16_t mask, uint16_t value);
    void writeBgPD(int bg, uint16_t mask, uint16_t value);
    void writeBgX(int bg, uint32_t mask, uint32_t value);
    void writeBgY(int bg, uint32_t mask, uint32_t value);
    void writeWinH(int win, uint16_t mask, uint16_t value);
    void writeWinV(int win, uint16_t mask, uint16_t value);
    void writeWinIn(uint16_t mask, uint16_t value);
    void writeWinOut(uint16_t mask, uint16_t value);
    void writeMosaic(uint16_t mask, uint16_t value);
    void writeBldCnt(uint16_t mask, uint16_t value);
    void writeBldAlpha(uint16_t mask, uint16_t value);
    void writeBldY(uint8_t value);
    void writeMasterBright(uint16_t mask, uint16_t value);

private:
    Core *core;
    bool engine;

    uint32_t bgVramAddr, objVramAddr;
    uint8_t *palette, *oam;
    uint8_t **extPalettes;

    uint32_t framebuffer[256 * 192] = {};
    uint32_t layers[2][256] = {};
    int8_t priorities[2][256] = {};
    int8_t blendBits[2][256] = {};
    uint8_t winMask[256] = {};             // design 25: the window enable byte of each pixel of the line being drawn (DS lines)
    const uint8_t *winMaskPtr = nullptr;   // winMask while it is valid for the line, else null (GBA lines: the per-pixel test)

    // Design 12m: per line a bit per object whose Y range (widened by 15 lines for vertical mosaic) contains the line, built from the
    // copy of the OAM in objOam (built on the first call, objValid, and again whenever the OAM differs from the copy); objSeen: an
    // object passed the line test on the current line
    uint8_t objOam[0x400] = {};
    uint32_t objLines[192][4] = {};
    bool objAny[192] = {};
    bool objValid = false;
    bool objSeen = false;

    int internalX[2] = {};
    int internalY[2] = {};
    bool winHFlip[2] = {};
    bool winVFlag[2] = {};

    uint32_t dispCnt = 0;
    uint16_t bgCnt[4] = {};
    uint16_t bgHOfs[4] = {};
    uint16_t bgVOfs[4] = {};
    int16_t bgPA[2] = {};
    int16_t bgPB[2] = {};
    int16_t bgPC[2] = {};
    int16_t bgPD[2] = {};
    int32_t bgX[2] = {};
    int32_t bgY[2] = {};
    uint16_t winX1[2] = {};
    uint16_t winX2[2] = {};
    uint16_t winY1[2] = {};
    uint16_t winY2[2] = {};
    uint16_t winIn = 0;
    uint16_t winOut = 0;
    uint16_t bldCnt = 0;
    uint16_t mosaic = 0;
    uint16_t bldAlpha = 0;
    uint8_t bldY = 0;
    uint16_t masterBright = 0;

    static uint32_t rgb5ToRgb6(uint32_t color);

    void drawBgPixel(int bg, int line, int x, uint32_t pixel);
    void drawObjPixel(int line, int x, uint32_t pixel, int8_t priority);

    template <bool gbaMode> void drawText(int bg, int line);
    template <bool gbaMode> void drawAffine(int bg, int line);
    void drawExtended(int bg, int line);
    void drawExtendedGba(int bg, int line);
    void drawLarge(int bg, int line);
    template <bool gbaMode> void drawObjects(int line, bool window);

    uint8_t winVLine[192] = {};   // design 26: winVFlag of each visible line (bit 0: window 0), set when the line is started
    uint8_t curWinV = 0;          // winVLine of the line being drawn
};
