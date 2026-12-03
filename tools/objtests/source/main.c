// objtests: engine A (top screen) with 3D on BG0 and sprites, for the 2D fast paths of design section 12m (per-line object candidates,
// the BG0 3D copy when nothing else was drawn on the line, the opaque-3D blend skip). The PC frame traces of a build must equal those of
// the build before 12m. 3D: an opaque quad (alpha 31) over the left half, a translucent quad (alpha 16) at x 160..240, y 32..160; the
// clear plane has alpha 0 (the backdrop shows); two small quads over the backdrop with polygon alpha 30 and 15 (6-bit fields 61 and 31)
// at x 131..142 and 144..157, y 168..189 (their lines 178..189 are clear of sprites); three quads over the backdrop with polygon alpha
// 29, 27 and 23 (fields 59, 55, 47: each clears one of alpha bits 20, 21, 22) at x 136..169, 175..209, 215..249, y 4..27. BG0 priority 1; BG1-3: text, priority 0, the same sparse tile map.
// Sprites (16 colours; OAM entries spread over all four 32-entry words of the candidate sets):
//   e0 16x16 at (20, 30) and e1 16x16 at (28, 34), priority 0, overlapping (OAM order decides);
//   e33 32x32 at (180, 60), priority 2, under the translucent quad (seen through the 3D blend);
//   e40 32x32 at Y 240 (wraps: lines 0..15);
//   e43 16x16 rotscale without double size (identity group 0) at (20, 100);
//   e42 8x8 at (200, 191) (the last line; the highest Y that does not wrap);
//   e41 64x64 rotscale with double size at (128, 192) (only in phase 6: Y 192 wraps to -64, drawn on lines 0..31 at X 160..223);
//   e70 16x16 rotscale with double size at (60, 100) (drawn on lines 108..123 of its 32-line box);
//   e71 8x8 at (40, 153) with vertical OBJ mosaic 16: its row 7 shows on lines 160..175 (needs the full 15-line widening);
//   e100 32x8 (horizontal) at (140, 170); e101 8x32 (vertical) at (150, 120); e102 64x64 at (64, 176) (lines 176..191, the last line);
//   e110 32x32 OBJ-window sprite at (200, 140) (only in phase 11);
//   e127 16x16 at (90, 20) (moved in phase 5);
//   e2 16x16 at (220, 100) and e64 16x16 at (226, 104), priority 0, overlapping across words 0 and 2 (OAM order between words decides).
// Before the cycle: the OAM all zero for three frames with sprites on (128 8x8 sprites at (0, 0), tile 0): the candidate sets must be
// built although the OAM equals the initial (zero) copy.
// Per 420-frame cycle, phase = (frame % 420) / 30, set in V-blank: 0 as above; 1 BG1 on; 2 window 0 (X 30..120, Y 40..120) without BG0
// inside; 3 brightness increase on BG0 (BLDY 8); 4 alpha blending of sprites over BG0 and the backdrop; 5 e127 moved to Y 130 at line 100
// (an OAM write in the visible lines); 6 only e40 and e41 enabled; 7 the OBJ layer off; 8 BG2 on; 9 BG3 on; 10 window 1 (X 140..250, Y 20..100)
// without BG0 inside; 11 only the OBJ-window sprite, DISPCNT bit 15, the OBJ window without BG0, and on even frames display mode 0 (the
// white fill leaves bit 24 in the framebuffer, which the next frame's window test reads on lines without objects); 12 brightness
// decrease on BG0; 13 only the twelve shape/size combinations, each fully on the screen and alone (entries 10..21, priority 0): row 1
// at Y 0: 64x64 (X 0), 32x64 (70), 64x32 (110), 32x32 (180), 16x32 (220), 8x32 (240); row 2 at Y 70: 32x16 (0), 32x8 (40), 16x8 (80),
// 8x16 (100), 16x16 (120), 8x8 (140).
#include <nds.h>

#define R16(a) (*(vu16 *)(a))
static void waitLine(int l) { while (REG_VCOUNT != l); }
static void quadf(float x0, float y0, float x1, float y1, float z, int r, int g, int b) {
    glColor3b(r, g, b);
    glBegin(GL_QUADS);
    glVertex3v16(floattov16(x0), floattov16(y0), floattov16(z)); glVertex3v16(floattov16(x1), floattov16(y0), floattov16(z));
    glVertex3v16(floattov16(x1), floattov16(y1), floattov16(z)); glVertex3v16(floattov16(x0), floattov16(y1), floattov16(z));
    glEnd();
}
static void sprite(int i, u16 a0, u16 a1, u16 a2) { OAM[i * 4 + 0] = a0; OAM[i * 4 + 1] = a1; OAM[i * 4 + 2] = a2; }

int main(void) {
    videoSetMode(MODE_0_3D | DISPLAY_SPR_ACTIVE | DISPLAY_SPR_1D);
    vramSetBankA(VRAM_A_MAIN_BG);
    vramSetBankB(VRAM_B_MAIN_SPRITE);
    glInit();
    glEnable(GL_BLEND);
    glClearColor(0, 0, 0, 0);
    glClearPolyID(63);
    glClearDepth(0x7FFF);
    glViewport(0, 0, 255, 191);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrthof32(floattof32(-8), floattof32(8), floattof32(-6), floattof32(6), floattof32(0.1), floattof32(100));
    glMatrixMode(GL_MODELVIEW);
    REG_BG0CNT = BG_PRIORITY(1);
    // BG1-3: text, map base 1 (2 KB), tiles at 16 KB, 16 colours, priority 0; tile 1 on every third map entry
    REG_BG1CNT = BG_MAP_BASE(1) | BG_TILE_BASE(1) | BG_COLOR_16 | BG_PRIORITY(0);
    REG_BG2CNT = BG_MAP_BASE(1) | BG_TILE_BASE(1) | BG_COLOR_16 | BG_PRIORITY(0);
    REG_BG3CNT = BG_MAP_BASE(1) | BG_TILE_BASE(1) | BG_COLOR_16 | BG_PRIORITY(0);
    u16 *map = (u16 *)BG_MAP_RAM(1), *tiles = (u16 *)BG_TILE_RAM(1);
    for (int i = 0; i < 32 * 32; i++) map[i] = (i % 3 == 0) ? 1 : 0;
    for (int i = 0; i < 16; i++) tiles[16 + i] = (i & 1) ? 0x3333 : 0x0330;
    BG_PALETTE[0] = RGB15(4, 4, 12);
    BG_PALETTE[3] = RGB15(31, 31, 0);
    // Sprite tiles 0..63 (enough for 64x64): colour indices 1 and 2; palette p: index 1 and 2 in two shades
    u16 *gfx = (u16 *)SPRITE_GFX;
    for (int i = 0; i < 64 * 16; i++) gfx[i] = (i & 1) ? 0x1121 : 0x2112;
    for (int p = 0; p < 8; p++) { SPRITE_PALETTE[p * 16 + 1] = RGB15(31 - 4 * p, 4 * p, 16); SPRITE_PALETTE[p * 16 + 2] = RGB15(4 * p, 31 - 3 * p, 8); }
    R16(0x0400004C) = 0xF000;   // MOSAIC: OBJ vertical size 16
    for (int i = 0; i < 512; i++) OAM[i] = 0;
    for (int i = 0; i < 3; i++) swiWaitForVBlank();

    for (int frame = 0; ; frame++) {
        int phase = (frame % 420) / 30;
        glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
        quadf(-8, -6, 0, 6, -1.0f, 255, 80, 80);
        glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(2));
        quadf(2, -4, 7, 4, -0.5f, 60, 60, 255);
        glPolyFmt(POLY_ALPHA(30) | POLY_CULL_NONE | POLY_ID(3));
        quadf(0.2f, -4.5f, 0.9f, -5.8f, -0.5f, 255, 255, 0);
        glPolyFmt(POLY_ALPHA(15) | POLY_CULL_NONE | POLY_ID(4));
        quadf(1.0f, -4.5f, 1.8f, -5.8f, -0.5f, 0, 255, 0);
        glPolyFmt(POLY_ALPHA(29) | POLY_CULL_NONE | POLY_ID(5));
        quadf(0.5f, 5.75f, 2.6f, 4.3f, -0.5f, 255, 0, 255);
        glPolyFmt(POLY_ALPHA(27) | POLY_CULL_NONE | POLY_ID(6));
        quadf(2.95f, 5.75f, 5.1f, 4.3f, -0.5f, 0, 255, 255);
        glPolyFmt(POLY_ALPHA(23) | POLY_CULL_NONE | POLY_ID(7));
        quadf(5.45f, 5.75f, 7.6f, 4.3f, -0.5f, 255, 255, 255);
        glFlush(0);
        swiWaitForVBlank();

        u32 disp = MODE_0_3D | DISPLAY_SPR_ACTIVE | DISPLAY_SPR_1D;
        if (phase == 1) disp |= DISPLAY_BG1_ACTIVE;
        if (phase == 2) disp |= DISPLAY_WIN0_ON;
        if (phase == 7) disp &= ~DISPLAY_SPR_ACTIVE;
        if (phase == 8) disp |= DISPLAY_BG2_ACTIVE;
        if (phase == 9) disp |= DISPLAY_BG3_ACTIVE;
        if (phase == 10) disp |= DISPLAY_WIN1_ON;
        if (phase == 11) { disp |= DISPLAY_SPR_WIN_ON; if (!(frame & 1)) disp &= ~(3 << 16); }
        videoSetMode(disp);
        R16(0x04000040) = (30 << 8) | 120;    // WIN0H
        R16(0x04000044) = (40 << 8) | 120;    // WIN0V
        R16(0x04000042) = (140 << 8) | 250;   // WIN1H
        R16(0x04000046) = (20 << 8) | 100;    // WIN1V
        R16(0x04000048) = 0x1212;             // WININ: windows 0 and 1 show BG1 and OBJ (no BG0)
        R16(0x0400004A) = 0x123F;             // WINOUT: outside everything, the OBJ window BG1 and OBJ (no BG0)
        R16(0x04000050) = (phase == 3) ? (0x0001 | (2 << 6)) : (phase == 12) ? (0x0001 | (3 << 6)) :
                          (phase == 4) ? (0x0010 | (1 << 6) | 0x2100) : 0x3000;   // BLDCNT
        R16(0x04000052) = 8 | (8 << 8);       // BLDALPHA
        R16(0x04000054) = 8;                  // BLDY

        for (int i = 0; i < 128; i++) OAM[i * 4] = BIT(9);   // disabled
        if (phase != 6 && phase != 11 && phase != 13) {
            sprite(0, 30, 20 | (1 << 14), (0 << 12));
            sprite(1, 34, 28 | (1 << 14), (1 << 12));
            sprite(33, 60, 180 | (2 << 14), (2 << 12) | (2 << 10));
            sprite(70, 100 | (3 << 8), 60 | (0 << 9) | (1 << 14), (4 << 12));
            sprite(71, 153 | BIT(12), 40, (5 << 12));
            sprite(100, 170 | (1 << 14), 140 | (1 << 14), (6 << 12));   // horizontal, size 1: 32x8
            sprite(101, 120 | (2 << 14), 150 | (1 << 14), (7 << 12));   // vertical, size 1: 8x32
            sprite(102, 176, 64 | (3 << 14), (0 << 12));                 // square, size 3: 64x64
            sprite(127, 20, 90 | (1 << 14), (6 << 12));
            sprite(2, 100, 220 | (1 << 14), (3 << 12));
            sprite(64, 104, 226 | (1 << 14), (5 << 12));
            sprite(42, 191, 200, (2 << 12));
            sprite(43, 100 | (1 << 8), 20 | (0 << 9) | (1 << 14), (3 << 12));
        }
        if (phase != 11 && phase != 13) sprite(40, 240, 100 | (2 << 14), (3 << 12));
        if (phase == 6) sprite(41, 192 | (3 << 8), 128 | (0 << 9) | (3 << 14), (1 << 12));
        if (phase == 11) sprite(110, 140 | (2 << 10), 200 | (2 << 14), 0);   // OBJ-window sprite
        if (phase == 13) {   // shape, size, X, Y
            static const u8 shapes[12][4] = { { 0, 3, 0, 0 }, { 2, 3, 70, 0 }, { 1, 3, 110, 0 }, { 0, 2, 180, 0 }, { 2, 2, 220, 0 },
                { 2, 1, 240, 0 }, { 1, 2, 0, 70 }, { 1, 1, 40, 70 }, { 1, 0, 80, 70 }, { 2, 0, 100, 70 }, { 0, 1, 120, 70 }, { 0, 0, 140, 70 } };
            for (int k = 0; k < 12; k++) sprite(10 + k, shapes[k][3] | (shapes[k][0] << 14), shapes[k][2] | (shapes[k][1] << 14), ((k & 7) << 12));
        }
        OAM[3] = 256; OAM[7] = 0; OAM[11] = 0; OAM[15] = 256;   // rotscale group 0: identity
        if (phase == 5) { waitLine(100); OAM[127 * 4] = 130; }
    }
    return 0;
}
