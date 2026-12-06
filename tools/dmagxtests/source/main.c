// dmagxtests: inputs for design 12q (ARM9 DMA of any start mode into the GXFIFO window calls writeGxFifo directly). The PC frame
// traces (screen CRCs and CPU state per frame) of a build must equal those of the build before 12q. Every frame, all with
// immediate-start DMA (start mode 0, 32-bit, channel 3, the way SM64DS sends its display lists):
//   T1 fixed destination 0x4000400: POLYGON_ATTR, BEGIN_VTXS, COLOR and three VTX_16 (one triangle; its x and colour change per
//      frame, so a wrong parameter changes the picture);
//   T2 incrementing destination from 0x4000438, four words: 0x4000438 a packed COLOR, 0x400043C its parameter (inside the window),
//      then 0x4000440 MTX_MODE (1) and 0x4000444 MTX_PUSH (outside the window). The position stack level read from GXSTAT after the
//      geometry engine is idle sets the backdrop colour; the CPU then pops the matrix again. A window that also took 0x4000440 and
//      0x4000444 would read them as packed commands (0x01 and 0x00: no push), so the backdrop would change.
#include <nds.h>

static u32 list1[16] __attribute__((aligned(32)));
static u32 list2[4] __attribute__((aligned(32)));

static void dmaImmediate(const u32 *src, u32 dst, int words, bool fixedDst) {
    DC_FlushRange(src, words * 4);
    DMA3_SRC = (u32)src;
    DMA3_DEST = dst;
    DMA3_CR = DMA_ENABLE | DMA_32_BIT | (fixedDst ? DMA_DST_FIX : DMA_DST_INC) | DMA_SRC_INC | DMA_START_NOW | words;
    while (DMA3_CR & DMA_BUSY) { }
}

static u32 xy(int x, int y) { return (u32)(x & 0xFFFF) | ((u32)(y & 0xFFFF) << 16); }

int main(void) {
    videoSetMode(MODE_0_3D);
    glInit();
    glClearColor(0, 0, 0, 0);       // rear plane transparent: the backdrop (BG palette 0) shows where no polygon is drawn
    glClearPolyID(63);
    glClearDepth(0x7FFF);
    glViewport(0, 0, 255, 191);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    glMatrixMode(GL_POSITION); glLoadIdentity();
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();

    for (int frame = 0; ; frame++) {
        int k = frame % 64;
        // T1: one triangle through a fixed destination
        int n = 0;
        list1[n++] = 0x29 | (0x40 << 8) | (0x20 << 16) | (0x23 << 24);   // POLYGON_ATTR, BEGIN_VTXS, COLOR, VTX_16
        list1[n++] = (31 << 16) | (3 << 6);                                // alpha 31, front and back
        list1[n++] = 0;                                                    // triangles
        list1[n++] = RGB15(k / 2, 31 - k / 2, (frame >> 3) & 31);
        list1[n++] = xy(-3000 + k * 64, -3000); list1[n++] = 0;
        list1[n++] = 0x23 | (0x23 << 8) | (0x41 << 16);                    // VTX_16, VTX_16, END_VTXS
        list1[n++] = xy(3000, -2000 + k * 32); list1[n++] = 0;
        list1[n++] = xy(-1000, 3000 - k * 16); list1[n++] = 0;
        dmaImmediate(list1, 0x4000400, n, true);

        // T2: across the end of the window
        list2[0] = 0x20;                    // 0x4000438: packed COLOR
        list2[1] = RGB15(31, k / 2, 0);     // 0x400043C: its parameter
        list2[2] = 1;                       // 0x4000440: MTX_MODE position
        list2[3] = 0;                       // 0x4000444: MTX_PUSH
        dmaImmediate(list2, 0x4000438, 4, false);
        while (GFX_STATUS & BIT(27)) { }
        u32 level = (GFX_STATUS >> 8) & 0x1F;
        BG_PALETTE[0] = RGB15(level * 6 + 1, 10, 31 - level * 4);
        MATRIX_POP = 1;
        while (GFX_STATUS & BIT(27)) { }

        GFX_FLUSH = 0;
        swiWaitForVBlank();
    }
    return 0;
}
