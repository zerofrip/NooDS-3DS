// Host test of design 38: MaskMorton::convert against the per-pixel loop it replaced (pica3d.cpp before design 38)
// g++ -O2 -std=c++17 -I../../src/ui/ctr -o masktest masktest.cpp && ./masktest
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "mask_morton.h"

static void reference(uint8_t *dst, const uint8_t *mask) {
    for (int yy = 0; yy < 192; yy++)
        for (int xx = 0; xx < 256; xx++) {
            int tile = (yy >> 3) * 32 + (xx >> 3), ix = xx & 7, iy = yy & 7;
            int morton = (ix & 1) | ((iy & 1) << 1) | ((ix & 2) << 1) | ((iy & 2) << 2) | ((ix & 4) << 2) | ((iy & 4) << 3);
            dst[tile * 64 + morton] = mask[yy * 256 + xx] ? 255 : 0;
        }
}

int main() {
    static uint8_t mask[256 * 192], a[256 * 256], b[256 * 256];
    int fails = 0;
    srand(38);
    for (int t = 0; t < 200; t++) {
        for (int i = 0; i < 256 * 192; i++)
            mask[i] = t == 0 ? 0 : t == 1 ? 1 : t == 2 ? (uint8_t)i : t == 3 ? (uint8_t)(i % 7 == 0) : (uint8_t)(rand() % 3 ? 0 : rand());
        memset(a, 0x5A, sizeof a); memset(b, 0x5A, sizeof b);   // rows 192..255 must stay untouched
        reference(a, mask);
        MaskMorton::convert(b, mask);
        if (memcmp(a, b, sizeof a)) { printf("case %d: mismatch\n", t); fails++; }
    }
    // Negative check: a single changed source byte must change the output
    memset(mask, 0, sizeof mask); MaskMorton::convert(a, mask); mask[191 * 256 + 255] = 9; MaskMorton::convert(b, mask);
    if (!memcmp(a, b, sizeof a)) { printf("negative: no change seen\n"); fails++; }
    printf("masktest: %s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
