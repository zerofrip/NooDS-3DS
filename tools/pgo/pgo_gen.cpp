// Linked into PGO=gen builds only (Makefile.ctr, docs/PGO_3DS.md). main_3ds.cpp references noodsPgoDump weakly, so the source it is
// compiled from is the same in every PGO mode (a profile taken from different source would not match).
// The app ends without running static destructors, so libgcov's own exit hook never writes the counters: main() calls this instead.
// Repeated runs add up: libgcov merges the counters into the files already on the SD card.
#include <sys/stat.h>

extern "C" void __gcov_dump(void);

// libgcov does not create sdmc:/pgo itself (it cannot make the "sdmc:" component), so the directory is made here
extern "C" void noodsPgoDump(void) {
    mkdir("sdmc:/pgo", 0777);
    __gcov_dump();
}
