#include "profile.h"

uint64_t Prof::ticks[P_MAX] = {};
uint64_t Prof::counts[P_MAX] = {};
bool Prof::sliceTimer = false;
