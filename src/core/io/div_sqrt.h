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

class DivSqrt {
public:
    DivSqrt(Core *core): core(core) {}
    void saveState(FILE *file);
    void loadState(FILE *file);

    // Design 28: a write only marks the result stale; it is computed when a result (or DIVCNT with its division-by-zero bit) is read
    // or the state is saved. The results are a function of the current registers alone, so the values seen are the same.
    uint16_t readDivCnt() { if (divDirty) divide(); return divCnt; }
    uint32_t readDivNumerL() { return divNumer; }
    uint32_t readDivNumerH() { return divNumer >> 32; }
    uint32_t readDivDenomL() { return divDenom; }
    uint32_t readDivDenomH() { return divDenom >> 32; }
    uint32_t readDivResultL() { if (divDirty) divide(); return divResult; }
    uint32_t readDivResultH() { if (divDirty) divide(); return divResult >> 32; }
    uint32_t readDivRemResultL() { if (divDirty) divide(); return divRemResult; }
    uint32_t readDivRemResultH() { if (divDirty) divide(); return divRemResult >> 32; }
    uint16_t readSqrtCnt() { return sqrtCnt; }
    uint32_t readSqrtResult() { if (sqrtDirty) squareRoot(); return sqrtResult; }
    uint32_t readSqrtParamL() { return sqrtParam; }
    uint32_t readSqrtParamH() { return sqrtParam >> 32; }

    // Exact floor(sqrt(value)) for the whole 64-bit range, bit by bit in integers. The hardware result is the floor of the square
    // root; a floating-point sqrt is not exact for large values (sqrtl is a 53-bit double on the 3DS's ARM11).
    static uint32_t isqrt64(uint64_t value) {
        uint64_t root = 0, bit = 1ULL << 62;
        while (bit > value) bit >>= 2;
        while (bit) {
            if (value >= root + bit) { value -= root + bit; root = (root >> 1) + bit; }
            else root >>= 1;
            bit >>= 2;
        }
        return root;
    }

    void writeDivCnt(uint16_t mask, uint16_t value);
    void writeDivNumerL(uint32_t mask, uint32_t value);
    void writeDivNumerH(uint32_t mask, uint32_t value);
    void writeDivDenomL(uint32_t mask, uint32_t value);
    void writeDivDenomH(uint32_t mask, uint32_t value);
    void writeSqrtCnt(uint16_t mask, uint16_t value);
    void writeSqrtParamL(uint32_t mask, uint32_t value);
    void writeSqrtParamH(uint32_t mask, uint32_t value);

private:
    Core *core;

    uint16_t divCnt = 0;
    int64_t divNumer = 0;
    int64_t divDenom = 0;
    int64_t divResult = 0;
    int64_t divRemResult = 0;

    uint16_t sqrtCnt = 0;
    uint32_t sqrtResult = 0;
    uint64_t sqrtParam = 0;

    void divide();
    bool divDirty = false, sqrtDirty = false;   // design 28
    void squareRoot();
};
