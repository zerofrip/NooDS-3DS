#include "profile.h"

uint64_t Prof::ticks[P_MAX] = {};
uint64_t Prof::counts[P_MAX] = {};
bool Prof::enabled = false;
bool Prof::sliceTimer = false;
bool Prof::taskTimer = false;
uint64_t Prof::taskTicks[64] = {};
uint64_t Prof::taskCounts[64] = {};
