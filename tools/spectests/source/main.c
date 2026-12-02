// spectests: negative tests of the speculative 3D submission (Settings::spec3D, design 12c V2). The PC frame traces (stub backend) and the
// console traces (id3D and the CRC of the high-resolution image) must be equal with speculation off and on, and the expected cancel
// causes must be counted. Every frame draws a scene that moves with the frame number: an untextured triangle, a textured quad (8 x 8
// texture in VRAM A) and an untextured quad; the frame's commands start at line 5 and its SWAP_BUFFERS follows at once.
// Odd frames run a case (c = (frame / 2) % 19 with 12 skipped, see below), even frames none (a committed speculation between any two cases):
//  c 0: SWAP_BUFFERS, BEGIN_VTXS and a complete triangle in one GXFIFO DMA block (start mode 7), sent with the FIFO empty, so the triangle
//       is executed after SWAP_BUFFERS in its batch: committed, 0 "lists" cancels, list-changing commands after SWAP_BUFFERS above 0
//  c 1..8: one register written at line 100 (between SWAP_BUFFERS and 215): DISP3DCNT, clear colour, clear depth, toon table entry 3,
//       edge colour 2, fog colour, fog offset, fog table entry 5 (word 1): "registers"
//  c 9: VRAM A mapped to LCDC at line 100, the texture's texels inverted, mapped back to the texture slot: "VRAM", the texture changed
//  c 10: BG0 3D off at line 100 (on again at line 230, after 215): "not rendered"
//  c 11: SWAP_BUFFERS issued at line 170: speculated at the halt (12d Q1), committed
//  c 12: frames 250..269 of every 300 (instead of the cases above): the clear colour written at line 100 in every frame, consecutive
//       "registers" cancels (with the back-off on: two cancels, then 16 swaps paused)
// Design 12d W2 (halts at VCOUNT 192 or later, speculated at the next line 0): c 13..c 18 start right after the swiWaitForVBlank whose 192
// swapped the previous (early) frame, so that frame is rendered at 215 of this DS frame k and pending until line 0; scene and SWAP_BUFFERS
// at line 200 (c 14: 240), then c 15: a register write at line 250 (before line 0), c 16: a register write at line 100 of frame k+1, c 17: the
// texture changed through LCDC at line 100 of frame k+1, c 18: BG0 3D off at line 100 of frame k+1. c 19: scene at line 5 and SWAP_BUFFERS at
// line 200 of the same frame (nothing rendered at 215 of that frame). Odd frames: c = (frame / 2) % 19, 12 skipped (the burst).
// lateMiss counts c 13..c 18 cases whose scene ended at line 200 or later (the case would not be the intended arrangement)
// The scene's registers are restored nowhere: each case writes a new value, kept until the case comes again.
#include <nds.h>
#include <stdio.h>

static void waitLine(int l) { while (REG_VCOUNT != l); }
static int tex;
static u16 texels[8 * 8];
static u32 packed[10] __attribute__((aligned(32)));
static u32 clearColor = 0x3F1F0842, fogColor = 0x1F00421F;
static u16 clearDepth = 0x7FFF, toon3 = 0x1234, edge2 = 0x7C1F, fogOffset = 0x0100, disp3D;
static u32 fogWord1 = 0x14131211;
static int lateMiss = 0;

static void quad(int x0, int y0, int x1, int y1, int z) {
    glBegin(GL_QUADS);
    glVertex3v16(x0, y0, z); glVertex3v16(x1, y0, z); glVertex3v16(x1, y1, z); glVertex3v16(x0, y1, z);
}

static void scene(int frame) {
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); gluPerspective(70, 256.0 / 192.0, 0.1, 40);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity(); glTranslatef32(0, 0, floattof32(-3));
    glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
    glBegin(GL_TRIANGLES);
    glColor3b(255, 64, 0); glVertex3v16(floattov16(-1.5f), floattov16(-1.0f), 0);
    glColor3b(0, 255, 64); glVertex3v16(floattov16(-0.5f), floattov16(-1.0f), 0);
    glColor3b(64, 0, 255); glVertex3v16(floattov16(-1.0f) + (frame & 63) * 64, floattov16(0.2f), 0);
    glColor3b(255, 255, 255);
    glBindTexture(0, tex);
    glBegin(GL_QUADS);
    glTexCoord2t16(inttot16(0), inttot16(0)); glVertex3v16(floattov16(0.2f), floattov16(-1.0f), 0);
    glTexCoord2t16(inttot16(8), inttot16(0)); glVertex3v16(floattov16(1.5f), floattov16(-1.0f), 0);
    glTexCoord2t16(inttot16(8), inttot16(8)); glVertex3v16(floattov16(1.5f), floattov16(0.3f), 0);
    glTexCoord2t16(inttot16(0), inttot16(8)); glVertex3v16(floattov16(0.2f), floattov16(0.3f), 0);
    glBindTexture(0, 0);
    glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(2));
    glColor3b(200, 200, 60);
    // The quad's right edge moves by more than one pixel every frame (consecutive frames give different lists, design 12d W2)
    quad(floattov16(-0.8f), floattov16(0.5f), floattov16(0.8f) - (frame & 31) * 128, floattov16(1.2f), floattov16(-0.2f));
}

int main(void) {
    videoSetMode(MODE_0_3D);
    vramSetBankA(VRAM_A_TEXTURE);
    consoleDemoInit();
    glInit();
    glEnable(GL_TEXTURE_2D);
    glViewport(0, 0, 255, 191);
    GFX_CLEAR_COLOR = clearColor;
    GFX_CLEAR_DEPTH = clearDepth;
    GFX_TOON_TABLE[3] = toon3; GFX_EDGE_TABLE[2] = edge2;
    GFX_FOG_COLOR = fogColor; GFX_FOG_OFFSET = fogOffset; *(vu32 *)0x4000364 = fogWord1;
    disp3D = GFX_CONTROL;
    for (int i = 0; i < 64; i++) texels[i] = RGB15((i & 7) * 4, (i >> 3) * 4, 31 - (i & 7) * 4) | BIT(15);
    glGenTextures(1, &tex);
    glBindTexture(0, tex);
    glTexImage2D(0, 0, GL_RGB, TEXTURE_SIZE_8, TEXTURE_SIZE_8, 0, TEXGEN_TEXCOORD, texels);
    glBindTexture(0, 0);
    u16 *texVram = (u16 *)glGetTexturePointer(tex);   // the LCDC address of the texels (libnds uploads through LCDC)
    printf("spectests (design 12c V2)\ntexture at %p\n", texVram);

    // c 0: SWAP_BUFFERS (0x50), BEGIN_VTXS (0x40, triangles), VTX_16 x 3 (0x23), END_VTXS (0x41)
    packed[0] = 0x23234050; packed[1] = 0; packed[2] = 0;
    packed[3] = (floattov16(0.3f) << 16) | (floattov16(0.6f) & 0xFFFF); packed[4] = 0;
    packed[5] = (floattov16(0.3f) << 16) | (floattov16(1.2f) & 0xFFFF); packed[6] = 0;
    packed[7] = 0x00004123; packed[8] = (floattov16(0.9f) << 16) | (floattov16(0.9f) & 0xFFFF); packed[9] = 0;
    DC_FlushRange(packed, sizeof(packed));

    for (int frame = 0; ; frame++) {
        int k = (frame >> 1) % 19;
        int c = (frame % 300 >= 250 && frame % 300 < 270) ? 12 : (frame & 1) ? (k < 12 ? k : k + 1) : -1;
        swiWaitForVBlank();
        if (c >= 13 && c <= 18) {
            scene(frame);
            if (REG_VCOUNT >= 199 || REG_VCOUNT < 192) { lateMiss++; printf("\x1b[10;0Hlate case missed: %d", lateMiss); }
            waitLine(c == 14 ? 240 : 200);
            glFlush(0);
            if (c == 15) { waitLine(250); clearColor ^= 0x1F; GFX_CLEAR_COLOR = clearColor; }
            if (c >= 16) {
                waitLine(100);   // frame k+1
                if (c == 16) { clearColor ^= 0x1F; GFX_CLEAR_COLOR = clearColor; }
                if (c == 17) { vramSetBankA(VRAM_A_LCD); for (int i = 0; i < 64; i++) texVram[i] ^= 0x7FFF; vramSetBankA(VRAM_A_TEXTURE); }
                if (c == 18) REG_DISPCNT &= ~ENABLE_3D;
            }
            continue;
        }
        waitLine(230);
        REG_DISPCNT |= ENABLE_3D;
        waitLine(5);
        scene(frame);
        if (c == 11) { waitLine(170); glFlush(0); }
        else if (c == 19) { waitLine(200); glFlush(0); }
        else if (c == 0) {
            while (GFX_STATUS & BIT(27));   // the scene's commands executed, the FIFO empty
            DMA_SRC(1) = (u32)packed; DMA_DEST(1) = (u32)&GFX_FIFO; DMA_CR(1) = DMA_FIFO | DMA_SRC_INC | 10;
            while (DMA_CR(1) & DMA_BUSY);
        }
        else glFlush(0);
        if (c < 1 || c == 11 || c == 19) continue;
        waitLine(100);
        switch (c) {
            case 1: disp3D ^= BIT(2); GFX_CONTROL = disp3D; break;
            case 2: case 12: clearColor ^= 0x1F; GFX_CLEAR_COLOR = clearColor; break;
            case 3: clearDepth ^= 0x100; GFX_CLEAR_DEPTH = clearDepth; break;
            case 4: toon3 ^= 0x1F; GFX_TOON_TABLE[3] = toon3; break;
            case 5: edge2 ^= 0x3E0; GFX_EDGE_TABLE[2] = edge2; break;
            case 6: fogColor ^= 0x3E0; GFX_FOG_COLOR = fogColor; break;
            case 7: fogOffset ^= 0x40; GFX_FOG_OFFSET = fogOffset; break;
            case 8: fogWord1 ^= 0x0F00; *(vu32 *)0x4000364 = fogWord1; break;
            case 9:
                vramSetBankA(VRAM_A_LCD);
                for (int i = 0; i < 64; i++) texVram[i] ^= 0x7FFF;
                vramSetBankA(VRAM_A_TEXTURE);
                break;
            case 10: REG_DISPCNT &= ~ENABLE_3D; break;
        }
    }
    return 0;
}
