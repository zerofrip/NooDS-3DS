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

#include <string>
#include <vector>

struct Setting {
    std::string name;
    void *value;
    bool isString;

    Setting(std::string name, void *value, bool isString):
        name(name), value(value), isString(isString) {}
};

class Settings {
public:
    static int directBoot;
    static int romInRam;
    static int fpsLimiter;
    static int frameskip;
    static int threaded2D;
    static int lag2D;          // design 26: with one 2D worker (threaded2D 1), the lines it may draw behind the emulation (0: none)
    static int threaded3D;
    static int highRes3D;
    static int screenGhost;
    static int emulateAudio;
    static int audio16Bit;
    static int savesFolder;
    static int statesFolder;
    static int cheatsFolder;
    static int screenFilter;
    static int dsiMode;
    static int arm7Hle;
    static int renderer3D;
    static int thread2DCore;
    static int thread2DCoreB;  // 3DS: CPU core of the engine B worker (1, the system core, needs APT_SetAppCpuTimeLimit; -1: none)   // 3DS: CPU core of the 2D thread (2 on a New 3DS; -1: the 2D thread cannot be placed, draw on the main thread)
    static int dump3DFrame;    // debug: write the native 3D samples of this 3D frame (1-based) to dump3DPath (docs/PICA3D_M3_DESIGN.md 9.3)
    static std::string dump3DPath;
    static int dump3DFull;
    static int debugNoFog;
    static int debugSkipPoly;
    static int dumpTexAddr;   // debug (dump3DFull 4): texture address whose texels are dumped at the dump frame   // debug: the software renderer skips this polygon index (-1: none)   // debug: the software renderer skips fog (comparison with a backend that lacks it)   // debug: with high-resolution 3D, dump all 512 x 384 samples instead of the native ones
    static int dump3DStep, dump3DCount;   // with a step: dump frames first, first + step, ... (count of them), path + "_<frame>"     // 0: software 3D renderer; 1: frontend backend (PICA200 on the 3DS)
    static int jit;            // 0: original scheduler; 1: slice scheduler B(Q); 2: slice scheduler with JIT blocks J(Q)
    static int jitQuantum;     // slice length in global cycle units
    static int jitArm7;        // JIT design M1e: translate the ARM7 too (0 by default: measured slower, see docs/JIT_M2_DESIGN.md 5)
    static int spec3D;         // 1: speculative 3D submission at SWAP_BUFFERS with a backend (design 12c)
    static int spec3DBackoff;  // 1: two consecutive speculation cancels pause speculation for 16 swaps (0: verification runs)
    static int fastVramMap;    // 1: the VRAM range of the memory maps updated by period (design 12g); 0: the page loops
    static int romCache;       // 1: ROM windows read from a cache of 64 KB file chunks (design 12e); 0: fseek + fread per window
    static int skipStatic2D;   // 1: engine B scanlines whose inputs did not change since their last drawing are not drawn again (3DS)
    static int rtcFixed;       // 0: host clock; else the RTC always reads this Unix time (UTC), for reproducible traces

    static std::string gbaBiosPath;
    static std::string ndsBios9Path;
    static std::string ndsBios7Path;
    static std::string ndsFirmPath;
    static std::string dsiBios9Path;
    static std::string dsiBios7Path;
    static std::string dsiFirmPath;
    static std::string dsiNandPath;
    static std::string sdImagePath;
    static std::string basePath;

    static void add(std::vector<Setting> &settings);
    static bool load(std::string path = ".");
    static bool save();

private:
    static std::vector<Setting> settings;
    Settings() {} // Private to prevent instantiation
};
