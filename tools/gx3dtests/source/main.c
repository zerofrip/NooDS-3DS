// gx3dtests: test scenes T1-T5 of docs/PICA3D_M3_DESIGN.md section 9, T6-T7 of section 14, T8-T10 of section 16, T11-T14 of
// section 17 and T15-T16 of 17.2. Scene k is shown for 3D frames 60k+1 .. 60k+60 (k = 0..16), then the cycle repeats; the 3D frame number is counted from the first swap. Compared through
// dump3d frames 30, 90, ... T1 Z order, T2 W-buffer, T3 depth-equal decal, T4 texture orientation, T5a translucency with blending, T5b
// without blending, T6 shadow polygons, T7 a translucent clear plane with a polygon ID, T8 fog, T9 fog with the W-buffer, T10 fog with
// DS table borders inside PICA LUT entries, T11 edge marking, T12 edge marking with fog and clear ID 57, T13 edge marking with perspective
// and rotated quads, T14 the same with the W-buffer.
#include <nds.h>

#define POLY_DEPTHTEST_EQUAL   BIT(14)   // POLYGON_ATTR bit 14 (GBATEK), not named in this libnds
#define POLY_DEPTH_TRANSPARENT BIT(11)   // POLYGON_ATTR bit 11: translucent pixels update the depth buffer

static int tex, texHoles;
static void quad(int x0, int y0, int x1, int y1, int z, int r, int g, int b) {
    glColor3b(r, g, b);
    glBegin(GL_QUADS);
    glVertex3v16(inttov16(x0), inttov16(y0), z); glVertex3v16(inttov16(x1), inttov16(y0), z);
    glVertex3v16(inttov16(x1), inttov16(y1), z); glVertex3v16(inttov16(x0), inttov16(y1), z);
    glEnd();
}
// coordinates in units of the orthographic view (-8..8 x -6..6), z in v16 (negative is farther)
static void quadf(float x0, float y0, float x1, float y1, float z0, float z1, int r, int g, int b) {   // z0 at x0, z1 at x1
    glColor3b(r, g, b);
    glBegin(GL_QUADS);
    glVertex3v16(floattov16(x0), floattov16(y0), floattov16(z0)); glVertex3v16(floattov16(x1), floattov16(y0), floattov16(z1));
    glVertex3v16(floattov16(x1), floattov16(y1), floattov16(z1)); glVertex3v16(floattov16(x0), floattov16(y1), floattov16(z0));
    glEnd();
}
static void fogSetup(int shift, int offset, int kind) {   // fog colour (31, 16, 8), alpha 31; table kind 0: 4n, 1: min(n * n / 2, 127), 2: 20 + 3n
    glEnable(GL_FOG);
    glFogShift(shift);
    glFogOffset(offset);
    glFogColor(31, 16, 8, 31);
    for (int n = 0; n < 32; n++) glFogDensity(n, kind == 0 ? 4 * n : kind == 1 ? ((n * n / 2 < 127) ? n * n / 2 : 127) : 20 + 3 * n);
}
// T8/T10 geometry (design 16 V1); orthographic projection with far 2.0, clear depth 0x6000 with the clear fog bit
static void fogScene(void) {
    const int F = POLY_ALPHA(31) | POLY_CULL_NONE | POLY_FOG;
    float zs[5] = { -0.15f, -0.4f, -0.7f, -1.0f, -1.3f };            // -0.15: D = 0 in T8 (unfogged)
    for (int i = 0; i < 5; i++) { glPolyFmt(F | POLY_ID(1)); quadf(-7 + 2 * i, 2, -5 + 2 * i, 5, zs[i], zs[i], 200, 200, 200); }
    glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));         // fog 0
    quadf(3, 2, 5, 5, -1.0f, -1.0f, 200, 200, 200);
    glPolyFmt(F | POLY_ID(1));
    quadf(5, 2, 7, 5, -1.8f, -1.8f, 255, 0, 0);                       // behind the clear depth: hidden
    quadf(-7, -1, -1, 1.8f, -0.2f, -1.4f, 0, 200, 255);               // sloped in depth
    glPolyFmt(F | POLY_ID(3));
    quadf(-1, -1, 7, 1.8f, -0.9f, -0.9f, 255, 255, 255);              // wall
    glPolyFmt(F | POLY_ID(4) | POLY_DEPTHTEST_EQUAL);
    quadf(-0.5f, -0.5f, 1.5f, 1.5f, -0.9f, -0.9f, 255, 0, 0);         // fog-1 decal: fogged once
    glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(5) | POLY_DEPTHTEST_EQUAL);
    quadf(4, -0.5f, 6, 1.5f, -0.9f, -0.9f, 0, 255, 0);                // fog-0 decal: unfogged
    glPolyFmt(F | POLY_ID(6));
    quadf(-7, -5, -3, -1.5f, -1.2f, -1.2f, 255, 255, 0);
    quadf(-1, -5, 3, -1.5f, -1.2f, -1.2f, 255, 255, 0);
    quadf(3, -5, 7, -1.5f, -1.3f, -1.3f, 0, 255, 255);
    glBindTexture(0, texHoles);                                       // textured, transparent texels: the far quad shows through
    glPolyFmt(F | POLY_ID(7));
    glColor3b(255, 255, 255);
    glBegin(GL_QUADS);
    glTexCoord2t16(inttot16(0), inttot16(0)); glVertex3v16(floattov16(3.5f), floattov16(-2.0f), floattov16(-0.3f));
    glTexCoord2t16(inttot16(8), inttot16(0)); glVertex3v16(floattov16(6.5f), floattov16(-2.0f), floattov16(-0.3f));
    glTexCoord2t16(inttot16(8), inttot16(8)); glVertex3v16(floattov16(6.5f), floattov16(-4.5f), floattov16(-0.3f));
    glTexCoord2t16(inttot16(0), inttot16(8)); glVertex3v16(floattov16(3.5f), floattov16(-4.5f), floattov16(-0.3f));
    glEnd();
    glBindTexture(0, 0);
    glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(10));         // translucent fog 0 over a fog-1 quad: unfogged
    quadf(-6, -4, -4, -2.5f, -0.5f, -0.5f, 0, 0, 255);
    glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(11) | POLY_FOG);   // translucent fog 1 over the clear plane
    quadf(-2.8f, -4, -1.2f, -2.5f, -0.6f, -0.6f, 255, 0, 255);
    glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(12) | POLY_FOG | POLY_DEPTH_TRANSPARENT);   // new depth: fogged at its own
    quadf(-0.5f, -4, 2, -2.5f, -0.3f, -0.3f, 255, 0, 255);
}
// T9: perspective, W-buffer, quads at distances 0.5, 8, 100, 1000 (wShift -4, 0, +4, +8), the same size on the screen
static void fogSceneW(void) {
    const float d[4] = { 0.5f, 8, 100, 1000 }, sx[4] = { -0.55f, -0.18f, 0.18f, 0.55f };
    glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_FOG | POLY_ID(1));
    for (int i = 0; i < 4; i++) {
        glPushMatrix();
        glTranslatef32(floattof32(sx[i] * d[i]), 0, floattof32(-d[i]));
        glScalef32(floattof32(0.15f * d[i]), floattof32(0.15f * d[i]), floattof32(0.15f * d[i]));
        glColor3b(200, 200, 200);
        glBegin(GL_QUADS);
        glVertex3v16(inttov16(-1), inttov16(-1), 0); glVertex3v16(inttov16(1), inttov16(-1), 0);
        glVertex3v16(inttov16(1), inttov16(1), 0); glVertex3v16(inttov16(-1), inttov16(1), 0);
        glEnd();
        glPopMatrix(1);
    }
}
static void quadT(int x0, int y0, int x1, int y1, int z);
// T11/T12 geometry (design 17 V1): screen-axis-aligned quads, orthographic far 2.0, clear ID 0; fog: the fog bit on part of the quads
static void edgeScene(bool fog) {
    int F = fog ? POLY_FOG : 0, O = POLY_ALPHA(31) | POLY_CULL_NONE;
    glPolyFmt(O | F | POLY_ID(1));  quadf(-7, 2.5f, -5, 4.5f, -0.5f, -0.5f, 200, 200, 200);        // Q1 in front of the clear plane
    glPolyFmt(O | POLY_ID(9));      quadf(-5.5f, 2, -3, 4.5f, -1.0f, -1.0f, 120, 120, 160);       // Q2 behind Q1, overlapping it
    glPolyFmt(O | F | POLY_ID(17)); quadf(-2, 3, 0, 5, -0.8f, -0.8f, 160, 200, 120);              // Q3 two quads sharing an edge
    glPolyFmt(O | F | POLY_ID(17)); quadf(0, 3, 2, 5, -0.8f, -0.8f, 160, 200, 120);
    glPolyFmt(O | F | POLY_ID(26)); quadf(3, 2, 7, 5, -1.2f, -1.2f, 120, 160, 200);               // Q5
    glPolyFmt(O | POLY_ID(0));      quadf(2.5f, 3, 5, 4, -0.6f, -0.6f, 220, 160, 100);            // Q4 ID 0 = clear ID, partly over Q5
    glPolyFmt(O | POLY_ID(33) | POLY_MODULATION);                                                 // Q6 transparent texels
    glBindTexture(0, texHoles); quadT(-7, -2, -3, 2, floattov16(-0.7f)); glBindTexture(0, 0);
    glPolyFmt(O | POLY_ID(49));     quadf(-1, -3, 3, 0, -1.8f, -1.8f, 100, 100, 100);             // Q8
    glPolyFmt(O | F | POLY_ID(41)); quadf(-2, -2, 2, 1, -0.3f, -1.6f, 200, 120, 200);             // Q7 sloped in depth across x
    // Q9 (top-left corner) and Q10 (bottom-right corner) reach outside the image: v16 vertices stay inside -8..8, so they are translated
    glPolyFmt(O | POLY_ID(57));     glPushMatrix(); glTranslatef32(floattof32(-8), floattof32(6), 0);
    quadf(-1, -1, 1, 1, -0.4f, -0.4f, 200, 200, 100); glPopMatrix(1);                             // Q9: x -9..-7, y 5..7
    glPolyFmt(O | F | POLY_ID(2));  glPushMatrix(); glTranslatef32(floattof32(8), floattof32(-6), 0);
    quadf(-1, -1, 1, 1, -0.4f, -0.4f, 100, 200, 200); glPopMatrix(1);                             // Q10: x 7..9, y -7..-5
    glPolyFmt(O | POLY_ID(10));     quadf(3, -2, 6, 1, -1.0f, -1.0f, 180, 140, 100);              // Q11
    glPolyFmt(O | F | POLY_ID(25)); quadf(-7, -5.5f, -3, -3, -1.0f, -1.0f, 140, 140, 200);        // Q12 wall
    glPolyFmt(O | POLY_ID(18) | POLY_DEPTHTEST_EQUAL); quadf(-6, -5, -3, -3.5f, -1.0f, -1.0f, 240, 240, 240);   // Q12 decal, to the wall's edge
    glPolyFmt(O | POLY_ID(57));     glPushMatrix(); glTranslatef32(floattof32(-8.25f), floattof32(-6.25f), 0);
    quadf(-0.75f, -0.75f, 0.75f, 0.75f, -0.4f, -0.4f, 200, 100, 200); glPopMatrix(1);             // Q13: x -9..-7.5, y -7..-5.5 (bottom-left)
    glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(60)); quadf(5, -3, 7, 0, -0.4f, -0.4f, 255, 255, 255);   // over Q11's edge
}
// T13 (design 17 V1c): perspective projection, quads rotated about z and tilted, overlapping, four IDs
static void edgeSceneP(void) {
    int O = POLY_ALPHA(31) | POLY_CULL_NONE;
    glTranslatef32(0, 0, floattof32(-6));
    glPolyFmt(O | POLY_ID(9));  glPushMatrix(); glTranslatef32(floattof32(0.5f), 0, floattof32(-1)); glRotateZ(-35); glRotateY(40);
    quadf(-2, -1.5f, 2, 1.5f, 0, 0, 120, 120, 160); glPopMatrix(1);
    glPolyFmt(O | POLY_ID(1));  glPushMatrix(); glTranslatef32(floattof32(-1.5f), floattof32(0.5f), 0); glRotateZ(20); glRotateX(30);
    quadf(-1.5f, -1, 1.5f, 1, 0, 0, 200, 200, 200); glPopMatrix(1);
    glPolyFmt(O | POLY_ID(17)); glPushMatrix(); glTranslatef32(floattof32(1.5f), floattof32(-1), floattof32(0.5f)); glRotateZ(60);
    quadf(-0.8f, -0.8f, 0.8f, 0.8f, 0, 0, 160, 200, 120); glPopMatrix(1);
    glPolyFmt(O | POLY_ID(26)); glPushMatrix(); glTranslatef32(floattof32(-2), floattof32(-1.5f), floattof32(-0.5f)); glRotateZ(10); glRotateY(-50);
    quadf(-1, -1, 1, 1, 0, 0, 120, 160, 200); glPopMatrix(1);
}
static void quadT(int x0, int y0, int x1, int y1, int z) {   // textured, the whole 8 x 8 texture
    glColor3b(255, 255, 255);
    glBegin(GL_QUADS);
    glTexCoord2t16(inttot16(0), inttot16(0)); glVertex3v16(inttov16(x0), inttov16(y1), z);
    glTexCoord2t16(inttot16(8), inttot16(0)); glVertex3v16(inttov16(x1), inttov16(y1), z);
    glTexCoord2t16(inttot16(8), inttot16(8)); glVertex3v16(inttov16(x1), inttov16(y0), z);
    glTexCoord2t16(inttot16(0), inttot16(8)); glVertex3v16(inttov16(x0), inttov16(y0), z);
    glEnd();
}

int main(void) {
    videoSetMode(MODE_0_3D);
    glInit();
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_ANTIALIAS);
    glDisable(GL_ANTIALIAS);
    glClearPolyID(63);
    glClearDepth(0x7FFF);
    static const u16 outline[8] = { RGB15(31, 0, 0), RGB15(0, 31, 0), RGB15(0, 0, 31), RGB15(31, 31, 0), RGB15(31, 0, 31), RGB15(0, 31, 31),
                                    RGB15(31, 31, 31), RGB15(16, 0, 31) };
    for (int i = 0; i < 8; i++) glSetOutlineColor(i, outline[i]);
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
    // T8: 8 x 8 direct-colour texture whose 2 x 2 blocks alternate between transparent (alpha bit 0) and opaque orange
    static u16 holes[64];
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) holes[y * 8 + x] = (((x / 2) + (y / 2)) & 1) ? (RGB15(31, 16, 0) | BIT(15)) : 0;
    glGenTextures(1, &texHoles);
    glBindTexture(0, texHoles);
    glTexImage2D(0, 0, GL_RGBA, TEXTURE_SIZE_8, TEXTURE_SIZE_8, 0, TEXGEN_TEXCOORD, holes);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrthof32(floattof32(-8), floattof32(8), floattof32(-6), floattof32(6), floattof32(0.1), floattof32(100));
    glMatrixMode(GL_MODELVIEW);

    for (int frame = 0; ; frame++) {
        int scene = (frame / 60) % 17;
        bool blend = (scene != 5);
        if (blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
        // T5: clear alpha 0 (the left half) shows "over clear alpha 0"; T7: clear alpha 16 with clear polygon ID 7
        // T16: clear alpha 0 with a clear colour unlike black and the edge colours
        glClearColor((scene == 16) ? 20 : 4, (scene == 16) ? 12 : 4, (scene == 16) ? 4 : 8, (scene == 4 || scene == 5 || scene == 16) ? 0 : (scene == 7) ? 16 : 31);
        glClearPolyID((scene == 7) ? 7 : (scene == 11) ? 0 : (scene == 12) ? 57 : (scene >= 13) ? 5 : 63);
        glClearDepth((scene == 8 || scene == 10) ? 0x6000 : 0x7FFF);
        if (scene == 8 || scene == 10) GFX_CLEAR_COLOR = RGB15(4, 4, 8) | BIT(15) | (31 << 16) | (63 << 24);   // with the clear fog bit
        if (scene < 8 || scene == 11 || scene >= 13) glDisable(GL_FOG);
        if (scene >= 11) glEnable(GL_OUTLINE); else glDisable(GL_OUTLINE);
        if (scene == 15 || scene == 16) glEnable(GL_ANTIALIAS); else glDisable(GL_ANTIALIAS);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        if (scene == 9) gluPerspective(60, 256.0f / 192.0f, 0.1f, 2000);
        else if (scene == 13 || scene == 14) gluPerspective(60, 256.0f / 192.0f, 0.1f, 100);
        else glOrthof32(floattof32(-8), floattof32(8), floattof32(-6), floattof32(6), floattof32(0.1), floattof32((scene == 8 || scene >= 10) ? 2.0f : 100));
        glMatrixMode(GL_MODELVIEW);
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
        case 6: // T6 shadow polygons (design 14 V1), drawn in this order (manual translucent sort)
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(-7, -6, 7, 2, -floattov16(0.8), 80, 160, 80);             // floor (x 8 does not fit a v16); above y = 2 the clear background
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(5));
            quad(-6, -3, -4, 0, -floattov16(0.4), 255, 0, 0);              // object with the shadow's ID: unshadowed (a)
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(2));
            quad(-3, -3, -1, 0, -floattov16(0.4), 0, 0, 255);              // object with another ID: shadowed
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(5));
            quad(-6, -5, -2, -4, -floattov16(0.5), 255, 255, 0);           // translucent, the shadow's ID: unshadowed (b)
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(0) | POLY_SHADOW);
            quad(-7, -5, 1, 4, -floattov16(0.9), 0, 0, 0);                 // mask 1, behind everything, also over the background
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(5) | POLY_SHADOW);
            quad(-7, -5, -1, 4, -floattov16(0.3), 0, 0, 0);                // non-mask 1, narrower: the strip x -1..1 keeps its bits
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(0) | POLY_SHADOW);
            quad(2, -5, 7, 4, -floattov16(0.9), 0, 0, 0);                  // mask 2, a new group on the same scanlines (P1)
            glPolyFmt(POLY_ALPHA(20) | POLY_CULL_NONE | POLY_ID(6) | POLY_SHADOW);
            glBindTexture(0, tex);
            quadT(-1, -5, 7, 4, -floattov16(0.3));                         // non-mask 2, textured (decal), over the strip: undrawn there
            glBindTexture(0, 0);
            break;
        case 7: // T7: translucent quads over a translucent clear plane with clear ID 7 (design 14 V1b)
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(7));
            quad(-6, -3, 0, 3, -floattov16(0.5), 255, 0, 0);               // the clear ID: not drawn
            glPolyFmt(POLY_ALPHA(16) | POLY_CULL_NONE | POLY_ID(8));
            quad(0, -3, 6, 3, -floattov16(0.5), 0, 0, 255);                // another ID: blended
            break;
        case 8: // T8 fog (design 16 V1): shift 0, offset 0x400 (DS borders on PICA LUT borders), table 4n
            fogSetup(0, 0x400, 0);
            fogScene();
            break;
        case 9: // T9 fog with the W-buffer (V1b): shift 2, offset 0, table 20 + 3n
            fogSetup(2, 0, 2);
            fogSceneW();
            break;
        case 10: // T10 (V1c): the T8 geometry, shift 1, offset 0x123, table min(n * n / 2, 127)
            fogSetup(1, 0x123, 1);
            fogScene();
            break;
        case 11: // T11 edge marking (design 17 V1)
            edgeScene(false);
            break;
        case 12: // T12 (V1b): the T11 geometry with fog (T8 settings), the fog bit on part of the quads, clear ID 57
            fogSetup(0, 0x400, 0);
            edgeScene(true);
            break;
        case 13: // T13 (V1c): perspective, rotated quads
        case 14: // T14 (V1d): the same with the W-buffer
            edgeSceneP();
            break;
        case 15: // T15 (design 17.2 V5): edge marking with anti-aliasing, orthographic, clear ID 5. Drawn in this order: blue (ID 3) first,
                 // then the far quad (ID 1; drawn after blue but behind it, so it reaches the back layer under the blue outline through
                 // the own depth test of layer 1), then red (ID 2; its back layer is also the far quad). The outline of the far quad
                 // has the opaque clear plane (clear alpha 31) as back layer
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(3));
            quad(1, -3, 5, 3, -floattov16(0.4), 0, 0, 255);
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(-7, -5, 7, 5, -floattov16(0.8), 120, 160, 80);
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(2));
            quad(-5, -3, -1, 3, -floattov16(0.4), 255, 0, 0);
            break;
        case 16: // T16 (design 17.2 V5): as T15 with clear alpha 0. The green quad (ID 1) and the outline of the far quad (ID 2) lie over
                 // the clear plane (NooDS: back alpha 0, so the plain edge colour with alpha 0x20); the blue quad (ID 3) lies inside the
                 // far quad (back layer the far quad, blended)
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(1));
            quad(-7, -4, -2, 4, -floattov16(0.4), 0, 255, 0);
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(3));
            quad(2, -2, 5, 2, -floattov16(0.4), 0, 0, 255);
            glPolyFmt(POLY_ALPHA(31) | POLY_CULL_NONE | POLY_ID(2));
            quad(0, -5, 7, 5, -floattov16(0.8), 120, 160, 80);
            break;
        }
        glFlush((scene == 1) ? GL_WBUFFERING : (scene == 9 || scene == 14) ? (GL_WBUFFERING | GL_TRANS_MANUALSORT) : (scene >= 6) ? GL_TRANS_MANUALSORT : 0);
        swiWaitForVBlank();
    }
    return 0;
}
