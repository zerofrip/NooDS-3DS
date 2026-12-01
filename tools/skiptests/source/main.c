// skiptests: engine B inputs changing at known times, for the engine B scanline skip (Settings::skipStatic2D, design section 12b).
// The PC frame traces with the skip off and on must be equal. Engine B (bottom screen): BG0 text, BG3 8-bit affine bitmap, one sprite.
// Per 120-frame cycle (frame f = frame % 120): nothing written in most frames (lines can be skipped); same-value writes every frame
// (BG0HOFS, BG3X in V-blank: no change); f 20: palette entry 1 changed at line 96, restored at f 40 (line 10); f 30: a BG0 tile word
// written at line 50; f 45..49: BG0HOFS set every 8 lines during the visible lines (raster scroll), reset at f 50; f 60: BG3X written
// with its own value at line 100 (the internal point reloads mid-frame); f 70: the sprite moves; f 80: VRAM C to LCDC, 32 bitmap rows
// changed, back to sub BG; f 90: BG3PA changed (rotation), restored at f 100; f 110: a sprite tile word written at line 150.
// Windows (from the review of section 12b): window 0 (WININ: BG0 and OBJ) with a wrapped WIN0V (Y1 100, Y2 50) and a wrapped WIN0H
// (X1 200, X2 100, stored swapped), an OBJ-window sprite (WINOUT: outside all layers, OBJ window BG3 only). f 10: WIN0V 120..160 in
// V-blank, f 15: back; f 55: display mode 0 (off) in V-blank, f 57: mode 1 again; f 115: a same-value 8-bit write to WIN0H's X2 byte
// (undoes the swap), f 118: the same to its X1 byte (swapped again).
#include <nds.h>

static void waitLine(int l) { while (REG_VCOUNT != l); }
static vu16 *WIN0H, *WIN0V;

int main(void) {
    videoSetMode(MODE_0_2D);
    videoSetModeSub(MODE_5_2D | DISPLAY_BG0_ACTIVE | DISPLAY_BG3_ACTIVE | DISPLAY_SPR_ACTIVE | DISPLAY_SPR_1D);
    vramSetBankC(VRAM_C_SUB_BG);
    vramSetBankD(VRAM_D_SUB_SPRITE);
    // BG0: text, map base 0 (2 KB), tiles at 16 KB, 4-bit; BG3: 8-bit bitmap at 32 KB, 256 x 256
    REG_BG0CNT_SUB = BG_MAP_BASE(0) | BG_TILE_BASE(1) | BG_COLOR_16 | BG_PRIORITY(0);
    REG_BG3CNT_SUB = BG_BMP8_256x256 | BG_BMP_BASE(2) | BG_PRIORITY(1);
    u16 *map = (u16 *)BG_MAP_RAM_SUB(0), *tiles = (u16 *)BG_TILE_RAM_SUB(1), *bmp = (u16 *)BG_BMP_RAM_SUB(2);
    for (int i = 0; i < 32 * 32; i++) map[i] = (i % 3 == 0) ? 1 : 0;
    for (int i = 0; i < 16; i++) tiles[16 + i] = (i & 1) ? 0x1111 : 0x0110;
    for (int y = 0; y < 256; y++) for (int x = 0; x < 128; x++) bmp[y * 128 + x] = ((x + y) & 15) * 0x0101 + 0x0202;
    for (int i = 0; i < 256; i++) BG_PALETTE_SUB[i] = RGB15(i & 31, (i * 3) & 31, (i * 7) & 31);
    BG_PALETTE_SUB[0] = RGB15(2, 2, 6);
    REG_BG3PA_SUB = 256; REG_BG3PB_SUB = 32; REG_BG3PC_SUB = -32; REG_BG3PD_SUB = 256; REG_BG3X_SUB = 0; REG_BG3Y_SUB = 0;
    // Sprite 0: 16 x 16, 16 colours, tile 0
    u16 *spr = (u16 *)SPRITE_GFX_SUB;
    for (int i = 0; i < 64; i++) spr[i] = 0x2121;
    SPRITE_PALETTE_SUB[1] = RGB15(31, 31, 0); SPRITE_PALETTE_SUB[2] = RGB15(0, 31, 31);
    OAM_SUB[0] = 40 | ATTR0_COLOR_16; OAM_SUB[1] = 50 | ATTR1_SIZE_16; OAM_SUB[2] = 0;
    for (int i = 1; i < 128; i++) OAM_SUB[i * 4] = ATTR0_DISABLED;
    OAM_SUB[4] = 70 | ATTR0_COLOR_16 | (2 << 10); OAM_SUB[5] = 140 | ATTR1_SIZE_32; OAM_SUB[6] = 0;   // OBJ-window sprite
    REG_DISPCNT_SUB |= DISPLAY_WIN0_ON | DISPLAY_SPR_WIN_ON;
    WIN0H = (vu16 *)0x4001040; WIN0V = (vu16 *)0x4001044;
    *WIN0H = (200 << 8) | 100; *WIN0V = (100 << 8) | 50;
    *(vu16 *)0x4001048 = 0x11; *(vu16 *)0x400104A = 0x081F;

    for (int frame = 0; ; frame++) {
        int f = frame % 120;
        swiWaitForVBlank();
        REG_BG0HOFS_SUB = 0;                      // same value every frame (V-blank)
        REG_BG3X_SUB = 0;                         // same value in V-blank: the internal point reloads before line 0 anyway
        if (f == 20) { waitLine(96); BG_PALETTE_SUB[1] = RGB15(31, 0, 0); }
        if (f == 40) { waitLine(10); BG_PALETTE_SUB[1] = RGB15(1, 3, 7); }
        if (f == 30) { waitLine(50); tiles[17] ^= 0x2222; }
        if (f >= 45 && f < 50) for (int l = 8; l < 192; l += 8) { waitLine(l); REG_BG0HOFS_SUB = l / 8 + f; }
        if (f == 50) { waitLine(192); REG_BG0HOFS_SUB = 0; }
        if (f == 60) { waitLine(100); REG_BG3X_SUB = 0; }
        if (f == 70) OAM_SUB[1] = (50 + frame / 120 * 7) % 200 | ATTR1_SIZE_16;
        if (f == 80) { vramSetBankC(VRAM_C_LCD); for (int i = 0; i < 32 * 128; i++) VRAM_C[32768 / 2 + 64 * 128 + i] ^= 0x0505; vramSetBankC(VRAM_C_SUB_BG); }
        if (f == 90) REG_BG3PA_SUB = 200;
        if (f == 100) REG_BG3PA_SUB = 256;
        if (f == 110) { waitLine(150); spr[5] ^= 0x1010; }
        if (f == 10) *WIN0V = (120 << 8) | 160;
        if (f == 15) *WIN0V = (100 << 8) | 50;
        if (f == 55) REG_DISPCNT_SUB &= ~(3 << 16);
        if (f == 57) REG_DISPCNT_SUB |= 1 << 16;
        if (f == 115) *(vu8 *)0x4001040 = 100;
        if (f == 118) *(vu8 *)0x4001041 = 200;
    }
    return 0;
}
