// sqrttest: host test of DivSqrt::isqrt64 (the DS SQRT unit, floor of the square root of an unsigned 64-bit value).
// Build and run: c++ -O2 -o sqrttest sqrttest.cpp && ./sqrttest   (exit code 0 = all checks passed)
// 1. every 32-bit value (the 32-bit mode), also against a double sqrt, which is exact there;
// 2. around every square n * n (n * n - 1, n * n, n * n + 2n) for n below 2^24 and for the top 2^24 values of n up to 2^32 - 1;
// 3. n = 2^k - 1, 2^k, 2^k + 1 for every k, 2^26 pseudo-random 64-bit values and 0 / UINT64_MAX; each result r must satisfy r * r <= v < (r + 1) * (r + 1).
// It also counts where a 53-bit double sqrt (sqrtl on the 3DS) differs, which is the bug the integer version fixes.
#include <cmath>
#include <cstdio>
#include <cstdint>
#include "../../src/core/io/div_sqrt.h"

static uint64_t bad = 0, checks = 0, dbl = 0;
static void check(uint64_t v) {
    uint32_t r = DivSqrt::isqrt64(v); checks++;
    unsigned __int128 lo = (unsigned __int128)r * r, hi = (unsigned __int128)(r + 1ULL) * (r + 1ULL);
    if (!(lo <= v && v < hi)) { if (bad++ < 10) printf("FAIL v=%llu r=%u\n", (unsigned long long)v, r); }
    if ((uint64_t)std::sqrt((double)v) != r) dbl++;   // through uint64_t: the double root of values near 2^64 is 2^32
}
int main() {
    uint64_t d32 = 0;
    for (uint64_t v = 0; v <= 0xFFFFFFFFULL; v++) {
        uint32_t r = DivSqrt::isqrt64(v); checks++;
        if ((uint32_t)std::sqrt((double)(uint32_t)v) != r) d32++;
        if ((uint64_t)r * r > v || (uint64_t)(r + 1) * (r + 1) <= v) { if (bad++ < 10) printf("FAIL v=%llu r=%u\n", (unsigned long long)v, r); }
    }
    for (uint64_t n = 1; n < (1ULL << 24); n++) { check(n * n - 1); check(n * n); check(n * n + 2 * n); }
    for (uint64_t n = 0xFFFFFFFFULL - (1ULL << 24); n <= 0xFFFFFFFFULL; n++) { check(n * n - 1); check(n * n); check(n * n + 2 * n); }
    uint64_t x = 0x9E3779B97F4A7C15ULL;
    for (int i = 0; i < (1 << 26); i++) { x ^= x << 13; x ^= x >> 7; x ^= x << 17; check(x); }
    for (int k = 1; k <= 32; k++) { uint64_t n = 1ULL << k; for (int d = -1; d <= 1; d++) { uint64_t m = n + d; if (m > 0xFFFFFFFFULL) continue;
        check(m * m - 1); check(m * m); check(m * m + 2 * m); } }
    check(0); check(UINT64_MAX);
    printf("sqrttest: %llu checks, %llu wrong; 32-bit range: double sqrt differs %llu times; 64-bit: double sqrt differs %llu times\n",
        (unsigned long long)checks, (unsigned long long)bad, (unsigned long long)d32, (unsigned long long)dbl);
    return bad ? 1 : 0;
}
