// fetchtests: inputs for design 12o (frame fetch of the 3DS frontend: draw versions per engine, keys per half, word compare,
// recycled frame buffers). The PC frame traces through Gpu::getFrameNative (bench NATIVE=1, SKIP2D=1) of a build must equal those of
// the build before 12o. Engine A (main): text BG0, tile 1 everywhere, tile 2 (colour 5) on the last tile row only (lines 184..191),
// tile 3 (colour 6) on the first tile row only (lines 0..7). Engine B (sub): text BG0, tile 1 on every third entry; static unless
// phase 4 writes its palette (then engine B's scanlines are drawn again).
// Per 210-frame cycle, phase = (frame % 210) / 30, all writes in V-blank except phase 6:
//   0 nothing written; 1 colour 5 (last tile row only) changed every 4 frames; 2 POWCNT1 display swap toggled every 6 frames (engine B
//   static); 3 LCDs off (POWCNT1 bit 0 = 0) for the phase's frames 5..14 (the swap state settled before), on again from frame 15;
//   4 engine B colour 1 changed every 8
//   frames; 5 colour 6 (first tile row only) changed every 4 frames; 6 LCDs off from the phase's frame 5 and on again from frame 15,
//   each written in the H-blank of line 191 (engine B static: it is marked changed but draws no line before the V-blank push).
// The swap is reset to "main on top" at each phase start.
#include <nds.h>

#define POWCNT1 (*(vu16 *)0x04000304)

int main(void) {
    videoSetMode(MODE_0_2D | DISPLAY_BG0_ACTIVE);
    videoSetModeSub(MODE_0_2D | DISPLAY_BG0_ACTIVE);
    vramSetBankA(VRAM_A_MAIN_BG);
    vramSetBankC(VRAM_C_SUB_BG);
    REG_BG0CNT = BG_MAP_BASE(0) | BG_TILE_BASE(1) | BG_COLOR_16;
    REG_BG0CNT_SUB = BG_MAP_BASE(0) | BG_TILE_BASE(1) | BG_COLOR_16;
    u16 *map = (u16 *)BG_MAP_RAM(0), *tiles = (u16 *)BG_TILE_RAM(1);
    u16 *mapS = (u16 *)BG_MAP_RAM_SUB(0), *tilesS = (u16 *)BG_TILE_RAM_SUB(1);
    for (int i = 0; i < 16; i++) { tiles[16 + i] = 0x1212; tiles[32 + i] = 0x5555; tiles[48 + i] = 0x6666; tilesS[16 + i] = (i & 1) ? 0x1111 : 0x0110; }
    for (int i = 0; i < 32 * 32; i++) { int row = i / 32; map[i] = (row == 23) ? 2 : (row == 0) ? 3 : 1; mapS[i] = (i % 3 == 0) ? 1 : 0; }
    for (int i = 0; i < 16; i++) { BG_PALETTE[i] = RGB15(i * 2, 31 - i * 2, 8); BG_PALETTE_SUB[i] = RGB15(8, i * 2, 31 - i); }
    BG_PALETTE[0] = RGB15(2, 2, 6); BG_PALETTE_SUB[0] = RGB15(6, 2, 2);

    for (int frame = 0; ; frame++) {
        swiWaitForVBlank();
        int f = frame % 210, phase = f / 30, k = f % 30;
        if (k == 0) POWCNT1 |= BIT(15) | BIT(0);                  // main on top, LCDs on
        if (phase == 1 && !(k & 3)) BG_PALETTE[5] = RGB15(k, 31 - k, (frame >> 2) & 31);
        if (phase == 2 && k % 6 == 5) POWCNT1 ^= BIT(15);
        if (phase == 3) { if (k == 5) POWCNT1 &= ~BIT(0); if (k == 15) POWCNT1 |= BIT(0); }
        if (phase == 4 && !(k & 7)) BG_PALETTE_SUB[1] = RGB15(k, (frame >> 3) & 31, 31 - k);
        if (phase == 5 && !(k & 3)) BG_PALETTE[6] = RGB15(31 - k, k, (frame >> 2) & 31);
        if (phase == 6 && (k == 5 || k == 15)) {   // in the H-blank of line 191, before the V-blank push
            while (REG_VCOUNT != 191) { }
            while (!(REG_DISPSTAT & DISP_IN_HBLANK)) { }
            if (k == 5) POWCNT1 &= ~BIT(0); else POWCNT1 |= BIT(0);
        }
    }
    return 0;
}
