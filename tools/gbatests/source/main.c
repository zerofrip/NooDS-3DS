// gbatests: GBA-mode frame test ROM for NooDS-3DS (the 3DS frontend's frame fetch of GBA frames). Mode 3 bitmap, 240 x 160:
// red and blue halves, a white 16-pixel bar moving right by 3 pixels per drawing pass, and every 64 passes 32 with the picture unchanged
// (the fetch must still deliver every frame, including equal ones). Runs with the HLE BIOS (NooDS direct boot); the frame wait
// polls VCOUNT (no interrupts).
#include <gba_video.h>

static void draw(int bar) {
    for (int y = 0; y < 160; y++)
        for (int x = 0; x < 240; x++) {
            u16 c = (y < 80) ? RGB5(31, 0, 0) : RGB5(0, 0, 31);
            if (x >= bar && x < bar + 16) c = RGB5(31, 31, 31);
            MODE3_FB[y][x] = c;
        }
}

int main(void) {
    REG_BG2PA = 0x100; REG_BG2PB = 0; REG_BG2PC = 0; REG_BG2PD = 0x100;   // identity (NooDS direct boot leaves them 0)
    SetMode(MODE_3 | BG2_ON);
    int bar = 0;
    draw(bar);
    for (unsigned f = 0;; f++) {
        while (REG_VCOUNT >= 160) ;   // the end of the V-blank, then the start of the next one
        while (REG_VCOUNT < 160) ;
        if ((f & 63) < 32) { bar = (bar + 3) % 224; draw(bar); }
    }
}
