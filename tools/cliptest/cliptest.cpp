// cliptest: host test of design 12p G1 (Gpu3D::clipPolygon's early empty result) against the full Sutherland-Hodgman passes
// (Gpu3D::clipPolygonSlow). Built against the core sources like the PC bench:
//   g++ -O2 -fsanitize=address -fwrapv -std=c++17 -pthread -I<src/core> -I<src> -o cliptest cliptest.cpp $(find <src/core> -name '*.cpp')
// Random triangles and quads (2^24 by default, or argv[1]) with one chosen plane whose value + w is -12 .. +2 (a quarter -40 .. +2)
// for every vertex; w signed including 0 (mixed signs, vertices behind the camera), large (2^1 .. 2^30) or small (|.| <= 8); the
// review's seed polygon (1,0,0,0) (0,0,0,-1) (2,0,0,1), where a margin of 1 is wrong; boundary values +-(2^30 - 2), +-(2^30 - 1),
// +-2^30, INT32_MIN and INT32_MAX on random components (values beyond 32 bits wrap, so out-of-range inputs too). Build with
// -fsanitize=address (or a fortified -O2) so that a write past the arrays (mutations of G3) aborts. Checks:
// 1. whenever clipPolygon returns the empty polygon, clipPolygonSlow does too (the design claim);
// 2. otherwise both give the same size and clip flag, and with the flag set the same vertices (without it the callers keep the
//    unclipped vertices, and the original returns before writing any);
// 3. clipPolygonSlow equals the original passes (refClip, 64-entry arrays) when no pass holds more than 10 vertices, and is empty
//    when one does (design 12p G3; the original wrote past its arrays there);
// 4. the early empty result is taken exactly when G1's condition holds (counted with Gpu3D::clipEarly);
// it also reports, for each margin m 1 .. 6 (value + w <= -m on one plane, coordinates in G1's range), how many polygons are not
// empty after the full passes, i.e. whether a smaller margin would be wrong. Exit code 0: all checks passed.
#define private public
#include "gpu/gpu_3d.h"
#undef private
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

static uint64_t rs = 0x243F6A8885A308D3ULL;
static uint64_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return rs; }
// The original passes (before design 12p) with 64-entry arrays: the reference for G3 (results above 10 vertices)
static bool refClip(Vertex *unclipped, Vertex *clipped, int *size, int *maxSize) {   // maxSize: the largest list of any pass
    *maxSize = *size;
    bool inside = true;
    for (int j = 0; j < *size && inside; j++) { Vertex *v = &unclipped[j]; int32_t nw = -v->w;
        inside = v->x >= nw && -v->x >= nw && v->y >= nw && -v->y >= nw && v->z >= nw && -v->z >= nw; }
    if (inside) return false;
    bool clip = false; Vertex vertices[64]; memcpy(vertices, unclipped, *size * sizeof(Vertex));
    for (int i = 0; i < 6; i++) {
        int oldSize = *size; *size = 0;
        for (int j = 0; j < oldSize; j++) {
            Vertex *current = &vertices[j], *previous = &vertices[j ? j - 1 : oldSize - 1];
            int32_t cv, pv;
            switch (i) { case 0: cv = current->x; pv = previous->x; break; case 1: cv = -current->x; pv = -previous->x; break;
                case 2: cv = current->y; pv = previous->y; break; case 3: cv = -current->y; pv = -previous->y; break;
                case 4: cv = current->z; pv = previous->z; break; default: cv = -current->z; pv = -previous->z; break; }
            if (cv >= -current->w) { if (pv < -previous->w) { clipped[(*size)++] = Gpu3D::intersection(current, previous, cv, pv); clip = true; }
                clipped[(*size)++] = *current; }
            else if (pv >= -previous->w) { clipped[(*size)++] = Gpu3D::intersection(current, previous, cv, pv); clip = true; }
        }
        if (*size > *maxSize) *maxSize = *size;
        memcpy(vertices, clipped, *size * sizeof(Vertex));
    }
    return clip;
}

static int64_t range(int64_t lo, int64_t hi) { return lo + (int64_t)(rnd() % (uint64_t)(hi - lo + 1)); }

int main(int argc, char **argv) {
    long n = argc > 1 ? atol(argv[1]) : (1L << 24);
    long bad = 0, badBy[5] = {}, over = 0, nonEmptyAt[8] = {}, inRangeCount = 0;
    uint32_t early0 = Gpu3D::clipEarly;
    static const int64_t edge[] = { (1 << 30) - 2, (1 << 30) - 1, 1 << 30, -((1 << 30) - 2), -((1 << 30) - 1), -(1 << 30), INT32_MIN, INT32_MAX };
    for (long it = 0; it < n; it++) {
        uint8_t size = 3 + (rnd() & 1);
        int plane = rnd() % 6, mode = rnd() % 10;
        Vertex v[4];
        for (int j = 0; j < size; j++) {
            // w signed with 0, mixed signs within a polygon (vertices behind the camera); the chosen plane's value + w in -12 .. +2
            // (the margin band on both sides), sometimes down to -40; modes: 0-3 large w (2^1 .. 2^30), 4-6 small values (|.| <= 8),
            // 7 the review's seed (1,0,0,0) (0,0,0,-1) (2,0,0,1) on plane -x with random offsets on the other axes, 8-9 large w with
            // boundary values (+-(2^30 - 2), +-(2^30 - 1), +-2^30, INT32_MIN, INT32_MAX) on random components
            int k = 1 + rnd() % 30;
            int64_t span = (mode >= 4 && mode <= 6) ? 8 : ((int64_t)1 << k);
            int64_t w = range(-span, span);
            int64_t f = (rnd() % 4) ? range(-12, 2) : range(-40, 2);
            int64_t c[3];
            for (int a = 0; a < 3; a++) c[a] = range(-2 * span - 2, 2 * span + 2);
            int64_t val = f - w;
            c[plane >> 1] = (plane & 1) ? -val : val;
            if (mode == 7) {
                static const int64_t seed[3][4] = { { 1, 0, 0, 0 }, { 0, 0, 0, -1 }, { 2, 0, 0, 1 } };
                int s = j % 3;
                c[0] = seed[s][0]; c[1] = seed[s][1] + range(-2, 2) * (rnd() & 1); c[2] = seed[s][2] + range(-2, 2) * (rnd() & 1); w = seed[s][3];
                if (j == 3) { c[0] = range(0, 3); w = c[0] - range(1, 3); }   // a fourth vertex, -x + w <= -1
            }
            if (mode >= 8) {
                int n = 1 + rnd() % 2;
                for (int e = 0; e < n; e++) { int comp = rnd() % 4; int64_t val2 = edge[rnd() % 8]; if (comp < 3) c[comp] = val2; else w = val2; }
            }
            v[j].x = (int32_t)c[0]; v[j].y = (int32_t)c[1]; v[j].z = (int32_t)c[2]; v[j].w = (int32_t)w;   // above 32 bits: wrapped
            v[j].s = (int16_t)rnd(); v[j].t = (int16_t)rnd(); v[j].color = rnd() & 0x3FFFF;
        }
        if (mode == 7) plane = 1;
        int64_t worst = INT64_MIN;   // the largest value + w on the chosen plane
        for (int j = 0; j < size; j++) { int64_t cc = (plane < 2) ? v[j].x : (plane < 4) ? v[j].y : v[j].z; int64_t ff = ((plane & 1) ? -cc : cc) + v[j].w; if (ff > worst) worst = ff; }
        bool inRange = true;   // every coordinate within +-(2^30 - 1), the range of G1
        for (int j = 0; j < size; j++) for (int32_t c : { v[j].x, v[j].y, v[j].z, v[j].w }) if (c < -((1 << 30) - 1) || c > (1 << 30) - 1) inRange = false;
        Vertex in1[4], in2[4], in3[4], out1[16], out2[16], out3[64];   // 16: a wrong size above 10 shows as a difference
        memcpy(in1, v, sizeof v); memcpy(in2, v, sizeof v); memcpy(in3, v, sizeof v); memset(out3, 0, sizeof out3);
        memset(out1, 0, sizeof out1); memset(out2, 0, sizeof out2);
        uint8_t s1 = size, s2 = size;
        uint32_t e0 = Gpu3D::clipEarly;
        bool c1 = Gpu3D::clipPolygon(in1, out1, &s1);
        // 4. the early empty result is taken exactly when G1's condition holds (in range, not all inside, a plane with value + w
        //    <= -6 for every vertex): the count of a test-side predicate equals Gpu3D::clipEarly
        bool allIn = true, expectEarly = false;
        for (int j = 0; j < size; j++) { int32_t nw = -v[j].w; allIn = allIn && v[j].x >= nw && -v[j].x >= nw && v[j].y >= nw && -v[j].y >= nw && v[j].z >= nw && -v[j].z >= nw; }
        for (int pl = 0; pl < 6 && inRange && !allIn; pl++) { bool o = true;
            for (int j = 0; j < size; j++) { int64_t c = (pl < 2) ? v[j].x : (pl < 4) ? v[j].y : v[j].z; o = o && ((pl & 1) ? -c : c) + v[j].w <= -6; }
            expectEarly = expectEarly || o; }
        if ((Gpu3D::clipEarly != e0) != expectEarly) { badBy[4]++; if (bad++ < 5) printf("FAIL early empty %d, expected %d\n", Gpu3D::clipEarly != e0, expectEarly); }
        bool c2 = Gpu3D::clipPolygonSlow(in2, out2, &s2);
        int s3 = size, m3; bool c3 = refClip(in3, out3, &s3, &m3);   // 3. against the original passes: equal up to 10, empty above
        if (inRange) { inRangeCount++; if (s3 != 0) for (int m = 1; m <= 6; m++) if (worst <= -m) nonEmptyAt[m]++; }
        if (m3 > 10) { over++; if (s2 != 0 || s1 != 0) { badBy[3]++; if (bad++ < 5) printf("FAIL %d vertices in a pass, not empty\n", m3); } continue; }
        if (s2 != s3 || c2 != c3 || (c2 && memcmp(out2, out3, s2 * sizeof(Vertex)))) { badBy[3]++; if (bad++ < 5) { printf("FAIL full passes differ from the original (in range %d, sizes %d %d, clip %d %d)\n", inRange, s2, s3, c2, c3); for (int j = 0; j < s2; j++) printf("  %d %d %d %d %d %d %x | %d %d %d %d %d %d %x\n", out2[j].x, out2[j].y, out2[j].z, out2[j].w, out2[j].s, out2[j].t, out2[j].color, out3[j].x, out3[j].y, out3[j].z, out3[j].w, out3[j].s, out3[j].t, out3[j].color); } continue; }
        if (s1 == 0 && s2 != 0) { badBy[1]++; if (bad++ < 5) { printf("FAIL early empty, full passes give %d vertices (worst %lld, plane %d):", s2, (long long)worst, plane); for (int j = 0; j < size; j++) printf(" (%d %d %d %d)", v[j].x, v[j].y, v[j].z, v[j].w); printf("\n"); } continue; }
        if (s1 == 0) continue;
        if (s1 != s2 || c1 != c2 || (c1 && memcmp(out1, out2, s1 * sizeof(Vertex)))) { badBy[2]++; if (bad++ < 5) printf("FAIL different result\n"); }
    }
    printf("cliptest: %ld polygons (%ld in range), %ld wrong (check 1 %ld, 2 %ld, 3 %ld, 4 %ld), %u early empty results (clipEarly), %ld with a pass above 10 vertices", n, inRangeCount, bad, badBy[1], badBy[2], badBy[3], badBy[4], Gpu3D::clipEarly - early0, over);
    for (int m = 1; m <= 6; m++) printf(" | in range, not empty after the passes with value + w <= -%d: %ld", m, nonEmptyAt[m]);
    printf("\n");
    return bad ? 1 : 0;
}
