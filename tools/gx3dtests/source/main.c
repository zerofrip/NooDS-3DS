// gx3dtests: test scenes T1-T5 of docs/PICA3D_M3_DESIGN.md section 9. Scene k is shown for 3D frames 60k+1 .. 60k+60
// (k = 0..5), then the cycle repeats; the 3D frame number is counted from the first swap. Compared through dump3d frames 30, 90, ...
// T1 Z order, T2 W-buffer, T3 depth-equal decal, T4 texture orientation, T5a translucency with blending, T5b without blending.
#include <nds.h>

#define POLY_DEPTHTEST_EQUAL   BIT(14)   // POLYGON_ATTR bit 14 (GBATEK), not named in this libnds
#define POLY_DEPTH_TRANSPARENT BIT(11)   // POLYGON_ATTR bit 11: translucent pixels update the depth buffer

static int tex;
static void quad(int x0, int y0, int x1, int y1, int z, int r, int g, int b) {
    glColor3b(r, g, b);
    glBegin(GL_QUADS);
    glVertex3v16(inttov16(x0), inttov16(y0), z); glVertex3v16(inttov16(x1), inttov16(y0), z);
    glVertex3v16(inttov16(x1), inttov16(y1), z); glVertex3v16(inttov16(x0), inttov16(y1), z);
    glEnd();
}
// coordinates in units of the orthographic view (-8..8 x -6..6), z in v16 (negative is farther)

int main(void) {
    videoSetMode(MODE_0_3D);
    glInit();
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_ANTIALIAS);
    glDisable(GL_ANTIALIAS);
    glClearPolyID(63);
    glClearDepth(0x7FFF);
    glViewport(0, 0, 255, 191);
    vramSetBankA(VRAM_A_TEXTURE);
    vramSetBankE(VRAM_E_TEX_PALETTE);
    // asymmetric 8 x 8 texture: red top-left, green top-right, blue bottom-left, white bottom-right, black one-texel border at the top
    static u16 texels[64];
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
        u16 c = (y < 4) ? ((x < 4) ? RGB15(31, 0, 0) : RGB15(0, 31, 0)) : ((x < 4) ? RGB15(0, 0, 31) : RGB15(31, 31, 31));
        if (y == 0) c = RGB15(0, 0, 0);
        texels[y * 8 + x] = c | BIT(15);
    }
    glGenTextures(1, &tex);
    glBindTexture(0, tex);
    glTexImage2D(0, 0, GL_RGB, TEXTURE_SIZE_8, TEXTURE_SIZE_8, 0, TEXGEN_TEXCOORD, texels);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrthof32(floattof32(-8), floattof32(8), floattof32(-6), floattof32(6), floattof32(0.1), floattof32(100));
    glMatrixMode(GL_MODELVIEW);

    for (int frame = 0; ; frame++) {
        int scene = (frame / 60) % 6;
        bool blend = (scene != 5);
        if (blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
        glClearColor(4, 4, 8, (scene >= 4) ? 0 : 31);   // T5: clear alpha 0 (the left half) shows "over clear alpha 0"
        glLoadIdentity();
        glBindTexture(0, 0);
        switch (scene) {
        case 0: // T1: left far then near, right near then far; near must win on both halves
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(-7, -4, -1, 4, -floattov16(0.8), 31, 0, 0);    // far red
            quad(-5, -2, 0, 2, -floattov16(0.4), 0, 31, 0);     // near green
            quad(3, -2, 8, 2, -floattov16(0.4), 0, 31, 0);      // near green
            quad(1, -4, 7, 4, -floattov16(0.8), 31, 0, 0);      // far red
            break;
        case 1: { // T2: two polygons crossing in depth (sloped), W-buffer; perspective-like depth via different w is not set: z only
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            glColor3b(31, 0, 0);
            glBegin(GL_QUADS);
            glVertex3v16(-floattov16(4.0), -floattov16(2.5), -floattov16(0.2)); glVertex3v16(floattov16(4.0), -floattov16(2.5), -floattov16(0.9));
            glVertex3v16(floattov16(4.0), floattov16(2.5), -floattov16(0.9)); glVertex3v16(-floattov16(4.0), floattov16(2.5), -floattov16(0.2));
            glEnd();
            glColor3b(0, 0, 31);
            glBegin(GL_QUADS);
            glVertex3v16(-floattov16(4.0), -floattov16(1.5), -floattov16(0.9)); glVertex3v16(floattov16(4.0), -floattov16(1.5), -floattov16(0.2));
            glVertex3v16(floattov16(4.0), floattov16(1.5), -floattov16(0.2)); glVertex3v16(-floattov16(4.0), floattov16(1.5), -floattov16(0.9));
            glEnd();
            break;
        }
        case 2: // T3: wall, then a decal on the same plane with the depth-equal test
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(-6, -4, 6, 4, -floattov16(0.5), 10, 10, 10);
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(2) | POLY_DEPTHTEST_EQUAL);
            quad(-3, -2, 3, 2, -floattov16(0.5), 31, 31, 0);
            break;
        case 3: // T4: textured quad (texture orientation), plus an untextured corner mark at the top left
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            glBindTexture(0, tex);
            glColor3b(31, 31, 31);
            glBegin(GL_QUADS);
            glTexCoord2t16(inttot16(0), inttot16(0)); glVertex3v16(-floattov16(4.0), floattov16(3.0), -floattov16(0.5));
            glTexCoord2t16(inttot16(8), inttot16(0)); glVertex3v16(floattov16(4.0), floattov16(3.0), -floattov16(0.5));
            glTexCoord2t16(inttot16(8), inttot16(8)); glVertex3v16(floattov16(4.0), -floattov16(3.0), -floattov16(0.5));
            glTexCoord2t16(inttot16(0), inttot16(8)); glVertex3v16(-floattov16(4.0), -floattov16(3.0), -floattov16(0.5));
            glEnd();
            glBindTexture(0, 0);
            quad(-8, 5, -7, 6, -floattov16(0.3), 31, 0, 31);
            break;
        case 4: case 5: // T5a (blend) / T5b (no blend): translucent over clear alpha 0, over an opaque quad, two overlapping IDs
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(1, -5, 7, 5, -floattov16(0.8), 0, 31, 0);                 // opaque green on the right
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(3) | POLY_DEPTH_TRANSPARENT);
            quad(-7, -3, 5, 0, -floattov16(0.5), 31, 0, 0);                // translucent red across clear and green
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(4));
            quad(-5, -1, 6, 3, -floattov16(0.4), 0, 0, 31);                // translucent blue, other ID, overlapping red
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(4));
            quad(-6, 2, 0, 5, -floattov16(0.3), 31, 31, 0);                // same ID as blue, overlapping it at the top
            break;
        }
        glFlush((scene == 1) ? GL_WBUFFERING : 0);
        swiWaitForVBlank();
    }
    return 0;
}
