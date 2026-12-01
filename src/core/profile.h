// Lightweight profiling counters for the 3DS port (JIT gate G0 and G2). Cheap enough to stay compiled in.
#pragma once

#include <cstdint>
#ifdef __3DS__
#include <3ds.h>
#else
#include <chrono>
#endif

enum ProfId { P_2D, P_3D, P_SPU, P_GPU3DCMD, P_MAP9, P_MAP7, P_VRAMCNT, P_WRAMCNT, P_SLICE9, P_SLICE7, P_2D_OBJ, P_2D_BG, P_2D_BLEND, P_2D_WAIT, P_MAX };

struct Prof {
    static bool enabled;      // clock reads at all (on the 3DS each is a system call): off unless profiling is requested
    static bool sliceTimer;   // time every runSlice (two timer reads per slice); off unless requested
    static bool taskTimer;    // time every scheduled task by type (two timer reads per task; runCoreNds/runCoreSingle); off unless requested
    static uint64_t taskTicks[64];
    static uint64_t taskCounts[64];
    static uint64_t ticks[P_MAX];
    static uint64_t counts[P_MAX];
    static uint64_t now() {
        if (!enabled) return 0;
#ifdef __3DS__
        return svcGetSystemTick();                  // 268.1 MHz
#else
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
    }
    static double ticksPerMs() {
#ifdef __3DS__
        return SYSCLOCK_ARM11 / 1000.0;
#else
        return 1000000.0;
#endif
    }
};

struct ProfScope {
    int id;
    uint64_t start;
    explicit ProfScope(int id): id(id), start(Prof::now()) {}
    ~ProfScope() { Prof::ticks[id] += Prof::now() - start; Prof::counts[id]++; }
};

#define PROF_SCOPE(id) ProfScope profScope##id(id)
#define PROF_COUNT(id) (Prof::counts[id]++)
