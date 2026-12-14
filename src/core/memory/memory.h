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
#include <cstring>
#include "../defines.h"

class Core;

struct VramMapping {
    uint8_t *mappings[7] = {};
    uint8_t count = 0;

    void add(uint8_t *mapping);
    template <typename T> T read(uint32_t address);
    template <typename T> void write(uint32_t address, T value);
};

class Memory {
public:
    // 32-bit address space, split into 4KB blocks
    uint8_t *readMap9A[0x100000] = {};
    uint8_t *readMap9B[0x100000] = {};
    uint8_t *readMap7[0x100000] = {};
    uint8_t *writeMap9A[0x100000] = {};
    uint8_t *writeMap9B[0x100000] = {};
    uint8_t *writeMap7[0x100000] = {};

    uint8_t palette[0x800] = {}; // 2KB palette
    uint8_t oam[0x800] = {}; // 2KB OAM
    uint8_t *engAExtPal[5] = {};
    uint8_t *engBExtPal[5] = {};
    uint8_t *tex3D[4] = {};
    uint8_t *pal3D[6] = {};

    // JIT code-page protection (docs/JIT_M1_DESIGN.md 2.7). A 4 KB backing page that holds translated code has every
    // write-map entry that reaches it nulled, so all writes to it (any CPU, DMA, any mirror) reach jitWriteHit(), which
    // restores the entries and bumps the page's version (blocks record the version they were translated from).
    static const int JIT_PAGES = 4096 + 8 + 8 + 16;   // main RAM, shared WRAM, ITCM, ARM7 WRAM
    uint32_t jitVersion[JIT_PAGES] = {};
    uint8_t jitProt[JIT_PAGES] = {};
    uint32_t jitProtCount = 0;
    uint32_t jitUnprotects = 0;                      // statistics: invalidating writes
    int jitPageIndex(const uint8_t *page);           // -1: not protectable (no translation), -2: read-only memory
    void jitProtect(int index, uint8_t *page);
    void jitUnprotect(int index, uint8_t *page);
    void jitMaskWrite(uint8_t *&write) { int k = jitPageIndex(write); if (k >= 0 && jitProt[k]) write = nullptr; }
    bool jitWriteHit(uint8_t **readMap, uint32_t address);

    Memory(Core *core): core(core) {};
    void saveState(FILE *file);
    void loadState(FILE *file);

    bool loadBios9();
    bool loadBios7();
    bool loadGbaBios();
    void copyBiosLogo(uint8_t *logo);

    void updateMap9(uint32_t start, uint32_t end, bool tcm = false);
    void updateMap7(uint32_t start, uint32_t end);
    void updateVram();
    // Design 12g: the page code shared by the loops and the VRAM path, the VRAM path, and the check mode (bench)
    void mapPage9(uint64_t address, bool tcm);
    void mapPage7(uint64_t address);
    void fastVram9();
    void fastVram7();
    void checkVram9(uint32_t selected);
    struct MapStats { uint32_t fast9 = 0, fast7 = 0, compared = 0, mismatches = 0, selected = 0, itcmPages = 0, dtcmPages = 0, masked = 0; };
    static MapStats mapStats;
    static bool mapCheck;
    uint32_t vramGen = 0;   // design 12c P4: incremented by every VRAM mapping update (VRAMCNT changes, state load)

    template <typename T> T read(bool arm7, uint32_t address, bool tcm = true);
    template <typename T> void write(bool arm7, uint32_t address, T value, bool tcm = true);

    uint32_t readDmaFill(int channel) { return dmaFill[channel]; }
    uint8_t readVramCnt(int block) { return vramCnt[block]; }
    uint8_t readVramStat() { return vramStat; }
    uint8_t readWramCnt() { return wramCnt; }
    uint8_t readHaltCnt() { return haltCnt; }

    uint8_t readMbk1(int i) { return mbk1[i]; }
    uint8_t readMbk23(int i) { return mbk23[i]; }
    uint8_t readMbk45(int i) { return mbk45[i]; }
    uint32_t readMbk6(bool arm7) { return mbk6[arm7]; }
    uint32_t readMbk7(bool arm7) { return mbk7[arm7]; }
    uint32_t readMbk8(bool arm7) { return mbk8[arm7]; }

    void writeDmaFill(int channel, uint32_t mask, uint32_t value);
    void writeVramCnt(int index, uint8_t value);
    void writeWramCnt(uint8_t value);
    void writeHaltCnt(uint8_t value);
    void writeGbaHaltCnt(uint8_t value);

    void writeMbk1(int i, uint8_t value);
    void writeMbk23(int i, uint8_t value);
    void writeMbk45(int i, uint8_t value);
    void writeMbk6(bool arm7, uint32_t mask, uint32_t value);
    void writeMbk7(bool arm7, uint32_t mask, uint32_t value);
    void writeMbk8(bool arm7, uint32_t mask, uint32_t value);

private:
    Core *core;
    uint32_t gbaBiosAddr = 0;

    uint8_t bios9[0x10000] = {}; // 64KB ARM9 BIOS
    uint8_t bios7[0x10000] = {}; // 64KB ARM7 BIOS
    uint8_t gbaBios[0x4000] = {}; // 16KB GBA BIOS

    uint8_t ram[0x1000000] = {}; // 16MB main RAM
    uint8_t wram[0x8000] = {}; // 32KB shared WRAM
    uint8_t instrTcm[0x8000] = {}; // 32KB instruction TCM
    uint8_t dataTcm[0x4000] = {}; // 16KB data TCM
    uint8_t wram7[0x10000] = {}; // 64KB ARM7 WRAM
    uint8_t wifiRam[0x2000] {}; // 8KB WiFi RAM

    uint8_t vramA[0x20000] = {}; // 128KB VRAM block A
    uint8_t vramB[0x20000] = {}; // 128KB VRAM block B
    uint8_t vramC[0x20000] = {}; // 128KB VRAM block C
    uint8_t vramD[0x20000] = {}; // 128KB VRAM block D
    uint8_t vramE[0x10000] = {}; // 64KB VRAM block E
    uint8_t vramF[0x4000] = {}; // 16KB VRAM block F
    uint8_t vramG[0x4000] = {}; // 16KB VRAM block G
    uint8_t vramH[0x8000] = {}; // 32KB VRAM block H
    uint8_t vramI[0x4000] = {}; // 16KB VRAM block I

    uint8_t nwramA[0x40000] = {}; // 256KB NWRAM block A
    uint8_t nwramB[0x40000] = {}; // 256KB NWRAM block B
    uint8_t nwramC[0x40000] = {}; // 256KB NWRAM block C

    VramMapping engABg[32];
    VramMapping engBBg[8];
    VramMapping engAObj[16];
    VramMapping engBObj[8];
    VramMapping lcdc[64];
    VramMapping vram7[2];

    uint32_t dmaFill[4] = {};
    uint8_t vramCnt[9] = {};
    uint8_t vramStat = 0;
    uint8_t wramCnt = 0;
    uint8_t haltCnt = 0;

    uint8_t mbk1[4] = {};
    uint8_t mbk23[8] = {};
    uint8_t mbk45[8] = {};
    uint32_t mbk6[2] = {};
    uint32_t mbk7[2] = {};
    uint32_t mbk8[2] = {};

    template <typename T> T readFallback(bool arm7, uint32_t address);
    template <typename T> void writeFallback(bool arm7, uint32_t address, T value);

    template <typename T> T ioRead9(uint32_t address);
    template <typename T> T ioRead7(uint32_t address);
    template <typename T> T ioReadGba(uint32_t address);
    template <typename T> void ioWrite9(uint32_t address, T value);
    // Engine B skip (Settings::skipStatic2D): last written bytes of its registers (0x4001000-0x400107F), VRAMCNT and POWCNT1
    uint8_t shadowB[0x90] = {};
    bool shadowBValid[0x90] = {};
    void noteIoB(uint32_t address, uint32_t size, uint32_t value);
public:
    void resetShadowB() { memset(shadowBValid, 0, sizeof(shadowBValid)); }
private:
    template <typename T> void ioWrite7(uint32_t address, T value);
    template <typename T> void ioWriteGba(uint32_t address, T value);

public:
    // Design 26: while the 2D worker lags, the ARM9 write maps have no VRAM entries (every VRAM write takes writeFallback, which waits
    // for the worker); the entries are kept here and put back at the end of the visible lines
    bool vramGuard = false;
    uint8_t *vramSaveA[4096] = {}, *vramSaveB[4096] = {};
    void guardVram(bool on);
    bool tcmInVram();
};

template uint8_t Memory::read(bool arm7, uint32_t address, bool tcm);
template uint16_t Memory::read(bool arm7, uint32_t address, bool tcm);
template uint32_t Memory::read(bool arm7, uint32_t address, bool tcm);
template <typename T> FORCE_INLINE T Memory::read(bool arm7, uint32_t address, bool tcm) {
    // Look up a pointer to readable memory and read a value from it LSB-first
    uint8_t **readMap = arm7 ? readMap7 : (tcm ? readMap9A : readMap9B);
    if (uint8_t *data = readMap[address >> 12]) {
        T value = 0;
        data += address & (0x1000 - sizeof(T));
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        memcpy(&value, data, sizeof(T));   // one load on little-endian hosts (same value as the byte loop)
#else
        for (uint32_t i = 0; i < sizeof(T); i++)
            value |= data[i] << (i * 8);
#endif
        return value;
    }

    // Handle special read cases that can't be mapped
    return readFallback<T>(arm7, address);
}

template void Memory::write(bool arm7, uint32_t address, uint8_t value, bool tcm);
template void Memory::write(bool arm7, uint32_t address, uint16_t value, bool tcm);
template void Memory::write(bool arm7, uint32_t address, uint32_t value, bool tcm);
template <typename T> FORCE_INLINE void Memory::write(bool arm7, uint32_t address, T value, bool tcm) {
    // Look up a pointer to writable memory and write a value to it LSB-first
    uint8_t **writeMap = arm7 ? writeMap7 : (tcm ? writeMap9A : writeMap9B);
    if (uint8_t *data = writeMap[address >> 12]) {
        data += address & (0x1000 - sizeof(T));
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        memcpy(data, &value, sizeof(T));
#else
        for (uint32_t i = 0; i < sizeof(T); i++)
            data[i] = value >> (i * 8);
#endif
        return;
    }

    // A write to a page protected for the JIT: restore the page's entries (invalidating its blocks) and write normally
    if (jitProtCount && jitWriteHit(arm7 ? readMap7 : (tcm ? readMap9A : readMap9B), address)) {
        if (uint8_t *data = writeMap[address >> 12]) {
            data += address & (0x1000 - sizeof(T));
            for (uint32_t i = 0; i < sizeof(T); i++)
                data[i] = value >> (i * 8);
            return;
        }
    }

    // Handle special write cases that can't be mapped
    return writeFallback<T>(arm7, address, value);
}
