// Design 38: the 3D mask of the GPU merge (Pica3D::drawHiRes) in the tiled layout of an A8 texture
#pragma once

#include <cstdint>

namespace MaskMorton {

// Offset in the 256-wide source of texel m (Morton order) of an 8 x 8 tile: bits of m are x0 y0 x1 y1 x2 y2
struct Offsets {
    uint16_t v[64];
    constexpr Offsets(): v() {
        for (int m = 0; m < 64; m++) {
            int ix = (m & 1) | ((m >> 1) & 2) | ((m >> 2) & 4), iy = ((m >> 1) & 1) | ((m >> 2) & 2) | ((m >> 3) & 4);
            v[m] = (uint16_t)(iy * 256 + ix);
        }
    }
};

// dst: tiles of 64 bytes, 32 tiles per tile row, 24 tile rows (rows 0..191 of the 256 x 256 texture); 255 where the source byte
// is nonzero, 0 elsewhere
inline void convert(uint8_t *dst, const uint8_t *mask) {
    static constexpr Offsets off;
    for (int ty = 0; ty < 24; ty++)
        for (int tx = 0; tx < 32; tx++) {
            const uint8_t *s = mask + ty * 8 * 256 + tx * 8;
            uint8_t *d = dst + (ty * 32 + tx) * 64;
            for (int m = 0; m < 64; m++)
                d[m] = s[off.v[m]] ? 255 : 0;
        }
}

} // namespace MaskMorton
