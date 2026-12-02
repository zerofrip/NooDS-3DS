// banktests ARM7: the standard start-up, then banktest.s into main RAM at 0x02300000 (word count at 0x022FFFF0), then IRQ mode forever
#include <calico.h>
#include <nds.h>

uint32_t banktest(uint32_t *out);
void stayInIrqMode(void);

int main() {
    envReadNvramSettings();
    keypadStartExtServer();
    lcdSetIrqMask(DISPSTAT_IE_ALL, DISPSTAT_IE_VBLANK);
    irqEnable(IRQ_VBLANK);
    rtcInit();
    rtcSyncTime();
    pmInit();
    uint32_t n = banktest((uint32_t *)0x02300000);
    *(volatile uint32_t *)0x022FFFF0 = n;
    stayInIrqMode();
    return 0;
}
