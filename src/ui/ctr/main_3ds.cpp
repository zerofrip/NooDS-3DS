/*
    NooDS 3DS port, milestone M0: runs the NooDS core on a New 3DS and shows the two DS screens through the PICA200
    (citro2d textures, 1.25x scale: 320x240 on the top and on the bottom screen).

    This file is part of NooDS and is distributed under the same terms (GNU General Public License v3 or later).

    ROMs:   sdmc:/roms/nds/*.nds (or sdmc:/noods/*.nds), chosen on the bottom screen with the D-pad and A.
    Files:  sdmc:/noods/bios7.bin, bios9.bin (optional: without them ARM7 HLE and HLE BIOS are used),
            sdmc:/noods/firmware.bin (optional).
    States: ZL saves, ZR loads sdmc:/noods/states/<ROM file name without .nds>.state (one per game).
    Exit:   hold L + R + SELECT + START.
    Log:    sdmc:/noods/log.txt (frame rate samples).
*/

#include <3ds.h>
#include <citro2d.h>
#include <citro3d.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <string>
#include <vector>

#include "core.h"
#include "arm/interpreter.h"
#include "profile.h"
#include "pica3d.h"

// Keys in the order the core expects them (A, B, Select, Start, Right, Left, Up, Down, R, L, X, Y)
static const uint32_t keyMap[12] = {
    KEY_A, KEY_B, KEY_SELECT, KEY_START, KEY_DRIGHT, KEY_DLEFT, KEY_DUP, KEY_DDOWN, KEY_R, KEY_L, KEY_X, KEY_Y
};

static FILE *g_log = nullptr;

static void logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Design 34: every line was flushed to the SD card (about 20 writes per second from the statistics, 3-6 ms per loop); in the main
// loop the lines are buffered and written once per loop by the fflush at its top (the statistics once per second). Start-up, the
// state save/load windows (watchdog paused), the teardown after the loop and the watchdog itself still flush every line
static volatile bool g_logSync = true;
static void logf(const char *fmt, ...) {
    if (!g_log) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(g_log, fmt, ap);
    va_end(ap);
    if (g_logSync) fflush(g_log);
}

static uint32_t crc32(const uint8_t *d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

// Cheap hash of one 256 x 192 screen (every 5th pixel): used to count how often the picture really changes
static uint32_t quickHash(const uint32_t *p) {
    uint32_t h = 2166136261u;
    for (int i = 0; i < 256 * 192; i += 5) h = (h ^ p[i]) * 16777619u;
    return h;
}

// sdmc:/noods/options.txt: lines "jit=0|1", "q=<units>", "trace=0|1"
static int g_trace = 0;
static int g_input = 1;        // options.txt input=0: no keys or touches reach the core (reproducible traces)
static int g_jitTest = 0;      // options.txt jittest=N: run the JIT opcode test with N cases after loading, then exit (mut=K selects a mutation)
static int g_p3dProbe = 0;
void picaStandaloneProbe(FILE *log, const char *tag);
static int g_renderer3d = 1;   // options.txt renderer3d=0: software 3D instead of the PICA200 (docs/PICA3D_M3_DESIGN.md; default since 2026-11-30)
static int g_thread2D = 1;     // options.txt thread2d=0: the 2D scanlines on the main thread instead of core 2 of a New 3DS (default 1 since 2026-11-30)
static int g_vsync = 0;        // options.txt vsync=1: wait for V-blank before each display frame
static int g_audio = 0;        // options.txt audio=1: emulate the sound hardware and play it through the DSP (design 40)
static int g_audioSync = 1;    // options.txt audiosync=N: what a slower-than-real-time emulation sounds like (Audio namespace)
// The transfer engine's tiling of a linear RGBA8 screen into a 256 x 256 texture (rows 0..191)
static const u32 kUploadFlags = GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(1) | GX_TRANSFER_RAW_COPY(0) |
    GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO);
static int g_gpuUpload = 1;   // options.txt gpuupload=0: the CPU swizzle for the screen textures instead of the transfer engine
// options.txt view=N: a diagnostic view of the 3D layer (owner A/B test of the 3D noise report, 2026-11-30; ZR cycled it
// until 2026-12-01): 0 normal, 1 V-blank wait, 2 CPU merge, 3 native 3D only (no high-resolution image), 4 high-resolution
// image without filtering
static int g_view = 0;
// ZL writes the game's save state to sdmc:/noods/states/<ROM name>.state (also a console scene for the PC comparison), ZR loads
// it again; options.txt state=1 loads sdmc:/noods/state.bin at start (the automated comparisons)
static int g_loadState = 0;
static char g_statePath[320] = "/noods/states/unknown.state";   // FS:USER path of the running game's state
static int g_stateAt = 0;   // options.txt stateat=N: save the state as ZL does at displayed frame N (automated tests)
static int g_lag2D = 191;   // options.txt lag2d=N: with thread2d=1 the 2D worker may draw N lines behind (design 26, default 191: up to the whole frame; 0: line by line)
static int g_skip2D = 1;    // options.txt skip2d=0: draw every engine B scanline (Settings::skipStatic2D)
static int g_spec3D = 1;    // options.txt spec3d=0: no speculative 3D submission (design 12c)
static int g_spec3DBackoff = 1;   // options.txt spec3dbackoff=0: no pause after two cancels (verification runs)
static int g_loadAt = 0;    // options.txt loadat=N: load the state as ZR does at displayed frame N (automated tests)
static char g_keys[128] = "";
static int g_pmu = 0;   // options.txt pmu=N: ARM11 performance monitor of core 0 logged per second, event pair N (measurement only)
extern "C" void pmuSetup(uint32_t pmnc);
extern "C" void pmuRead(uint32_t *out);
extern "C" uint32_t pmuL1Desc(const void *ptr);   // options.txt keys=f0-f1:k,...: hold DS key k (0 A 1 B 2 select 3 start 4 right 5 left 6 up 7 down 8 R 9 L 10 X 11 Y) in loops f0..f1 (automated tests)
static char g_note[32] = "";
static uint64_t g_noteUntil = 0;
static const char *const kViewName[5] = { "", "  [1 vsync]", "  [2 cpu merge]", "  [3 native 3D]", "  [4 nearest]" };
extern "C" char __C3D_Context[];   // citro3d's context; its first member is the GX command queue (citro3d source/internal.h)
static int g_drawSkip = 1;   // options.txt drawskip=0: draw every loop, also a frame without a new picture while the GPU is busy (design 22)
static int g_gpuMerge = 1;   // options.txt merge=0: the CPU alpha pass instead of the GPU merge (mask texture + alpha test; 1.8 ms against 10.3 ms on the console)
static char g_rom[256] = "";   // options.txt rom=<path>: load this ROM without the chooser (automated tests)
static int g_exitAfter = 0;    // options.txt exitafter=<s>: leave the app after this many seconds (automated tests)
// tools/pgo/pgo_gen.cpp, linked into PGO=gen builds only (Makefile.ctr, docs/PGO_3DS.md): writes the profile counters; null in
// every other build
extern "C" void noodsPgoDump(void) __attribute__((weak));
static void readOptions() {
    FILE *f = fopen("sdmc:/noods/options.txt", "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        int v;
        if (sscanf(line, "jit=%d", &v) == 1) Settings::jit = v;
        else if (sscanf(line, "q=%d", &v) == 1) Settings::jitQuantum = v;
        else if (sscanf(line, "jit7=%d", &v) == 1) Settings::jitArm7 = v;   // JIT design M1e: translate the ARM7 too
        else if (sscanf(line, "rtc=%d", &v) == 1) Settings::rtcFixed = v;
        else if (sscanf(line, "trace=%d", &v) == 1) g_trace = v;
        else if (sscanf(line, "input=%d", &v) == 1) g_input = v;
        else if (sscanf(line, "jittest=%d", &v) == 1) g_jitTest = v;
        else if (sscanf(line, "renderer3d=%d", &v) == 1) g_renderer3d = v;
        else if (sscanf(line, "thread2d=%d", &v) == 1) g_thread2D = v;
        else if (sscanf(line, "audiosync=%d", &v) == 1) g_audioSync = v;
        else if (sscanf(line, "audio=%d", &v) == 1) g_audio = v;
        else if (sscanf(line, "lag2d=%d", &v) == 1) g_lag2D = v < 0 ? 0 : (v > 191 ? 191 : v);
        else if (sscanf(line, "vsync=%d", &v) == 1) g_vsync = v;
        else if (sscanf(line, "merge=%d", &v) == 1) g_gpuMerge = v;
        else if (sscanf(line, "drawskip=%d", &v) == 1) g_drawSkip = v;
        else if (sscanf(line, "state=%d", &v) == 1) g_loadState = v;
        else if (sscanf(line, "stateat=%d", &v) == 1) g_stateAt = v;
        else if (sscanf(line, "loadat=%d", &v) == 1) g_loadAt = v;
        else if (sscanf(line, "view=%d", &v) == 1) g_view = (v >= 0 && v < 5) ? v : 0;
        else if (sscanf(line, "gpuupload=%d", &v) == 1) g_gpuUpload = v;
        else if (sscanf(line, "p3ddebug=%d", &v) == 1) Pica3D::debug = v;
        else if (sscanf(line, "p3dprobe=%d", &v) == 1) g_p3dProbe = v;
        else if (sscanf(line, "dump3d=%d", &v) == 1) { Settings::dump3DFrame = v; Settings::dump3DPath = "sdmc:/noods/dump3d.bin"; }
        else if (sscanf(line, "dump3dstep=%d", &v) == 1) Settings::dump3DStep = v;
        else if (sscanf(line, "dump3dfull=%d", &v) == 1) Settings::dump3DFull = v;
        else if (sscanf(line, "dumptex=%x", &v) == 1) Settings::dumpTexAddr = v;
        else if (sscanf(line, "dump3dcount=%d", &v) == 1) Settings::dump3DCount = v;
        else if (sscanf(line, "rom=%255s", g_rom) == 1) {}
        else if (sscanf(line, "keys=%127s", g_keys) == 1) {}
        else if (sscanf(line, "pmu=%d", &v) == 1) g_pmu = v;
        else if (sscanf(line, "rominram=%d", &v) == 1) Settings::romInRam = v;   // the whole ROM in memory (no SD read per ROM command)
        else if (sscanf(line, "romcache=%d", &v) == 1) Settings::romCache = v;   // ROM read cache of 64 KB chunks (design 12e, default on)
        else if (sscanf(line, "fastvrammap=%d", &v) == 1) Settings::fastVramMap = v;   // VRAM map updates by period (design 12g, default on)
        else if (sscanf(line, "exitafter=%d", &v) == 1) g_exitAfter = v;
        else if (sscanf(line, "mut=%d", &v) == 1) Jit::mutation = v;
        else if (sscanf(line, "mincost=%d", &v) == 1) Jit::minCost = v;
        else if (sscanf(line, "jitbuf=%d", &v) == 1) Jit::bufferLimit = (uint32_t)std::min(std::max(v, 64), 8192) << 10;   // KB (M2 V2)
        else if (sscanf(line, "sliceprof=%d", &v) == 1) { Prof::sliceTimer = v; if (v) Prof::enabled = true; }
        else if (sscanf(line, "taskprof=%d", &v) == 1) { Prof::taskTimer = v; if (v) Prof::enabled = true; }
        else if (sscanf(line, "prof=%d", &v) == 1) Prof::enabled = v;   // the 2D/3D/SPU/GX times of the per-second log
        else if (sscanf(line, "skip2d=%d", &v) == 1) g_skip2D = v;   // engine B scanlines with unchanged inputs not redrawn (default on)
        else if (sscanf(line, "spec3dbackoff=%d", &v) == 1) g_spec3DBackoff = v;
        else if (sscanf(line, "spec3d=%d", &v) == 1) g_spec3D = v;   // speculative 3D submission at SWAP_BUFFERS (default on)
    }
    fclose(f);
}

static bool fileExists(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    fclose(f);
    return true;
}

static std::vector<std::string> listRoms(const std::string &dir) {
    std::vector<std::string> out;
    DIR *d = opendir(dir.c_str());
    if (!d) return out;
    while (dirent *e = readdir(d)) {
        std::string n = e->d_name;
        if (n.size() > 4 && strcasecmp(n.c_str() + n.size() - 4, ".nds") == 0)
            out.push_back(dir + n);
    }
    closedir(d);
    std::sort(out.begin(), out.end());
    return out;
}

static C3D_RenderTarget *g_top = nullptr, *g_bot = nullptr;
static C2D_TextBuf g_textBuf = nullptr;

// Draws one line of text with the system font
static void drawLine(const std::string &text, float x, float y, float scale, uint32_t color) {
    C2D_Text t;
    C2D_TextParse(&t, g_textBuf, text.c_str());
    C2D_TextOptimize(&t);
    C2D_DrawText(&t, C2D_WithColor, x, y, 0.5f, scale, scale, color);
}

// One frame of a simple text screen: a title on the top screen, lines on the bottom screen (the line `mark` highlighted)
static void drawTextScreen(const std::string &title, const std::vector<std::string> &lines, int mark) {
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
    C2D_TextBufClear(g_textBuf);
    C2D_TargetClear(g_top, 0xFF202020);
    C2D_TargetClear(g_bot, 0xFF000000);
    C2D_SceneBegin(g_top);
    drawLine(title, 8.0f, 8.0f, 0.6f, 0xFFFFFFFF);
    C2D_SceneBegin(g_bot);
    for (int i = 0; i < (int)lines.size(); i++) {
        if (i == mark) C2D_DrawRectSolid(0.0f, 4.0f + i * 14.0f, 0.0f, 320.0f, 14.0f, 0xFF804000);
        drawLine(lines[i], 4.0f, 4.0f + i * 14.0f, 0.45f, 0xFFFFFFFF);
    }
    C3D_FrameEnd(0);
}

// Choose a ROM; returns an empty string to quit.
static std::string chooseRom() {
    std::vector<std::string> roms = listRoms("sdmc:/roms/nds/");
    std::vector<std::string> more = listRoms("sdmc:/noods/");
    roms.insert(roms.end(), more.begin(), more.end());
    int index = 0;
    while (aptMainLoop()) {
        hidScanInput();
        uint32_t down = hidKeysDown();
        if (down & KEY_START) return "";
        if ((down & KEY_DDOWN) && index + 1 < (int)roms.size()) index++;
        if ((down & KEY_DUP) && index > 0) index--;
        if ((down & KEY_A) && !roms.empty()) return roms[index];

        std::vector<std::string> lines;
        int first = std::max(0, std::min(index - 8, (int)roms.size() - 16));
        for (int i = first; i < (int)roms.size() && i < first + 16; i++)
            lines.push_back(roms[i].substr(roms[i].find_last_of('/') + 1));
        if (roms.empty()) lines.push_back("No .nds files in sdmc:/roms/nds or sdmc:/noods");
        drawTextScreen("NooDS 3DS (M0)   A: run   START: exit", lines, roms.empty() ? -1 : index - first);
    }
    return "";
}

// Writes an RGBA8 image of 256 x 192 into a 256 x 256 PICA texture (8 x 8 tiles in Morton order, rows bottom to top)
static void uploadScreen(C3D_Tex *tex, const uint32_t *src) {
    uint32_t *dst = (uint32_t *)tex->data;
    for (int y = 0; y < 192; y++) {
        int ty = y;                               // image row 0 = texture row 0; the sub-texture (top = 1) puts it at the top
        for (int x = 0; x < 256; x++) {
            int tile = (ty >> 3) * 32 + (x >> 3);
            int ix = x & 7, iy = ty & 7;
            int morton = (ix & 1) | ((iy & 1) << 1) | ((ix & 2) << 1) | ((iy & 2) << 2) | ((ix & 4) << 2) | ((iy & 4) << 3);
            dst[tile * 64 + morton] = __builtin_bswap32(src[y * 256 + x]);   // core: 0xAABBGGRR, GPU_RGBA8: 0xRRGGBBAA
        }
    }
    GSPGPU_FlushDataCache(tex->data, 256 * 256 * 4);
}

// Watchdog (debug of console hangs): if the main loop does not advance for 5 s, log the last step and leave the process
static volatile uint32_t g_beat = 0;
static volatile bool g_wdPause = false;   // set around long blocking steps (save states)
static volatile bool g_wdRun = true;
// Writes a file on the SD card through FS:USER in 1 MB pieces without a flush per piece (stdio wrote a 5 MB save state at
// about 55 KB/s on the console: 98 s)
static bool writeFileFast(const char *path, const char *data, size_t len) {
    Handle h;
    if (R_FAILED(FSUSER_OpenFileDirectly(&h, ARCHIVE_SDMC, fsMakePath(PATH_EMPTY, ""), fsMakePath(PATH_ASCII, path),
                                         FS_OPEN_WRITE | FS_OPEN_CREATE, 0))) return false;
    bool ok = R_SUCCEEDED(FSFILE_SetSize(h, len));
    for (size_t off = 0; ok && off < len; ) {
        u32 n = (u32)std::min<size_t>(len - off, 1 << 20), done = 0;
        ok = R_SUCCEEDED(FSFILE_Write(h, &done, off, data + off, n, 0)) && done == n;
        off += n;
    }
    ok = R_SUCCEEDED(FSFILE_Flush(h)) && ok;
    FSFILE_Close(h);
    return ok;
}

// Reads a whole file from the SD card through FS:USER (the counterpart of writeFileFast); the caller frees the buffer
static char *readFileFast(const char *path, size_t *len) {
    Handle h;
    if (R_FAILED(FSUSER_OpenFileDirectly(&h, ARCHIVE_SDMC, fsMakePath(PATH_EMPTY, ""), fsMakePath(PATH_ASCII, path),
                                         FS_OPEN_READ, 0))) return nullptr;
    u64 size = 0;
    char *data = nullptr;
    if (R_SUCCEEDED(FSFILE_GetSize(h, &size)) && size > 0 && size < (64u << 20) && (data = (char *)malloc(size))) {
        for (u64 off = 0; off < size; ) {
            u32 n = (u32)std::min<u64>(size - off, 1 << 20), done = 0;
            if (R_FAILED(FSFILE_Read(h, &done, off, data + off, n)) || done != n) { free(data); data = nullptr; break; }
            off += n;
        }
    }
    FSFILE_Close(h);
    if (data) *len = (size_t)size;
    return data;
}

// Loads a state file (FS:USER path) into the core (ZR, options.txt state=1): "ok", "no state" or "failed" (wrong header or size)
static const char *loadStateFast(Core *core, const char *path) {
    size_t len = 0;
    char *buf = readFileFast(path, &len);
    if (!buf) return "no state";
    bool ok = false;
    if (FILE *mf = fmemopen(buf, len, "rb")) {
        ok = core->saveStates.readState(mf);
        fclose(mf);
    }
    free(buf);
    return ok ? "ok" : "failed";
}

static void watchdog(void *) {
    uint32_t last = g_beat, still = 0;
    while (g_wdRun) {
        svcSleepThread(500000000LL);
        if (g_beat != last || g_wdPause) { last = g_beat; still = 0; continue; }
        if (++still == 10) {
            logf("watchdog: no progress for 5 s, last step %d (main loop beat %lu)\n", Pica3D::stage, (unsigned long)g_beat);
            if (g_log) fflush(g_log);
            if (g_log) fclose(g_log);
            g_log = nullptr;
            svcExitProcess();
        }
    }
}

// Design 40: sound output (options.txt audio=1). The core's SPU mixes on the emulation thread (exact: games read the
// captured mixer output, so the mix cannot move to another thread without changing the emulation); this thread takes
// the SPU's 1024-sample buffers (Spu::getSamples: the last sample repeated when the emulation has not produced a new
// buffer within 1/60 s, so a slow emulation gives gaps at the original pitch) and queues them to the DSP at 32768 Hz.
namespace Audio {
// Design 40: the emulated SPU's samples (32768 Hz stereo) played through the DSP. getSamples waits up to 1/60 s for the next
// 1024 samples; when the emulation is slower than real time it times out and returns a filler (the last sample repeated).
// options.txt audiosync=N decides what a slow emulation sounds like:
//   0 gaps: every filler is played (original pitch and tempo, silent gaps)
//   1 pitch: fillers are dropped and the playback rate follows the rate the samples arrive at (no gaps, lower pitch)
//   2 repeat: a filler is replaced by the last real buffer played again (no gaps, original pitch, stutters)
// Mode 2 fades the step at the joins of a replayed block (into it, and into the next block) out over kRamp samples; consecutive
// blocks of the emulation join and are queued unchanged
constexpr int kChunk = 1024, kBufs = 4, kRamp = 64;
static Core *core = nullptr;
static int mode = 1;
static volatile bool run = false;
static Thread thread = nullptr;
static ndspWaveBuf waveBufs[kBufs];
static uint32_t *pcm = nullptr;
static uint32_t last[kChunk];        // the last real buffer (mode 2)
static bool haveLast = false;
static volatile uint32_t chunks = 0, fillers = 0;   // per log second: buffers received, of them fillers
static volatile float rate = 32768.0f;              // mode 1: the playback rate (logged)

static void queue(int &next, const uint32_t *in, int32_t &prevL, int32_t &prevR, bool declick) {
    ndspWaveBuf &wb = waveBufs[next];
    while (run && (wb.status == NDSP_WBUF_QUEUED || wb.status == NDSP_WBUF_PLAYING)) svcSleepThread(2000000LL);
    if (!run) return;
    uint32_t *out = (uint32_t *)wb.data_pcm16;
    memcpy(out, in, kChunk * 4);
    if (declick) {   // fade the step from the previous buffer's last sample out over kRamp samples
        int32_t dL = prevL - (int16_t)(out[0] & 0xFFFF), dR = prevR - (int16_t)(out[0] >> 16);
        for (int i = 0; i < kRamp && (dL || dR); i++) {
            int32_t w = kRamp - i;
            int32_t l = (int16_t)(out[i] & 0xFFFF) + dL * w / kRamp, r = (int16_t)(out[i] >> 16) + dR * w / kRamp;
            l = l < -32768 ? -32768 : (l > 32767 ? 32767 : l);
            r = r < -32768 ? -32768 : (r > 32767 ? 32767 : r);
            out[i] = ((uint32_t)(uint16_t)r << 16) | (uint16_t)l;
        }
    }
    prevL = (int16_t)(out[kChunk - 1] & 0xFFFF); prevR = (int16_t)(out[kChunk - 1] >> 16);
    DSP_FlushDataCache(out, kChunk * 4);
    ndspChnWaveBufAdd(0, &wb);
    next = (next + 1) % kBufs;
}

static void loop(void *) {
    int next = 0;
    int32_t prevL = 0, prevR = 0;
    const double ticksPerS = SYSCLOCK_ARM11;
    uint64_t lastReal = svcGetSystemTick();
    float est = 32768.0f;
    bool replayed = false;   // mode 2: the last queued block was a replay, so the next real block does not join it
    while (run) {
        uint64_t t0 = svcGetSystemTick();
        uint32_t *in = core->spu.getSamples(kChunk);
        uint64_t t1 = svcGetSystemTick();
        // A filler: getSamples timed out (1/60 s) and repeated one sample
        bool filler = (t1 - t0) >= ticksPerS / 70 && in[0] == in[kChunk - 1] && in[0] == in[kChunk / 2] && in[0] == in[kChunk / 4];
        chunks++; fillers += filler;
        if (mode == 0) {
            queue(next, in, prevL, prevR, false);
        }
        else if (!filler) {
            if (mode == 1) {   // the arrival rate of real buffers, smoothed; 2 or more buffers waiting raise it to drain them
                double dt = (t1 - lastReal) / ticksPerS;
                if (dt > 0.0) est = est * 0.8f + 0.2f * (float)(kChunk / dt);
                int waiting = 0;
                for (int i = 0; i < kBufs; i++) waiting += waveBufs[i].status == NDSP_WBUF_QUEUED;
                float r = est * (waiting >= 2 ? 1.1f : 1.0f);
                r = r < 8192.0f ? 8192.0f : (r > 32768.0f ? 32768.0f : r);
                ndspChnSetRate(0, r);
                rate = r;
            }
            lastReal = t1;
            if (mode == 2) { memcpy(last, in, sizeof(last)); haveLast = true; }
            queue(next, in, prevL, prevR, replayed);
            replayed = false;
        }
        else if (mode == 2 && haveLast) {
            queue(next, last, prevL, prevR, true);
            replayed = true;
        }
        delete[] in;
    }
}

// Returns the core the playback thread runs on, or -1 without sound output
static int start(Core *c, bool core1, int syncMode) {
    if (R_FAILED(ndspInit())) return -1;
    pcm = (uint32_t *)linearAlloc(kChunk * 4 * kBufs);
    if (!pcm) { ndspExit(); return -1; }
    memset(pcm, 0, kChunk * 4 * kBufs);
    mode = syncMode;
    ndspSetOutputMode(NDSP_OUTPUT_STEREO);
    ndspChnReset(0);
    ndspChnSetInterp(0, NDSP_INTERP_LINEAR);
    ndspChnSetRate(0, 32768.0f);
    ndspChnSetFormat(0, NDSP_FORMAT_STEREO_PCM16);
    for (int i = 0; i < kBufs; i++) {
        memset(&waveBufs[i], 0, sizeof(ndspWaveBuf));
        waveBufs[i].data_pcm16 = (s16 *)&pcm[i * kChunk];
        waveBufs[i].nsamples = kChunk;
        waveBufs[i].status = NDSP_WBUF_DONE;
    }
    core = c; run = true;
    // Core 1 (the system core, one app thread with APT_SetAppCpuTimeLimit) keeps the copy off the emulation core
    thread = core1 ? threadCreate(loop, nullptr, 16384, 0x18, 1, false) : nullptr;
    if (thread) return 1;
    thread = threadCreate(loop, nullptr, 16384, 0x18, 0, false);
    if (!thread) { run = false; linearFree(pcm); pcm = nullptr; ndspExit(); return -1; }
    return 0;
}

static void stop() {
    if (!thread) return;
    run = false;
    threadJoin(thread, 2000000000ULL);
    threadFree(thread);
    thread = nullptr;
    ndspChnReset(0);
    ndspExit();
    linearFree(pcm); pcm = nullptr;
}
}

int main() {
    gfxInitDefault();
    osSetSpeedupEnable(true);
    mkdir("sdmc:/noods", 0777);
    g_log = fopen("sdmc:/noods/log.txt", "w");
    if (g_log) setvbuf(g_log, nullptr, _IOFBF, 16384);   // design 34: one second of statistics in one write

    C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
    C2D_Init(C2D_DEFAULT_MAX_OBJECTS);
    C2D_Prepare();
    g_top = C2D_CreateScreenTarget(GFX_TOP, GFX_LEFT);
    g_bot = C2D_CreateScreenTarget(GFX_BOTTOM, GFX_LEFT);
    g_textBuf = C2D_TextBufNew(4096);

    readOptions();
    // PGO=gen: the 2D scanlines on the main thread (libgcov's indirect-call profiler faults on core 2: its thread-local state)
    if (noodsPgoDump) { g_thread2D = 0; logf("PGO=gen build: profile to sdmc:/pgo at exit, thread2d=0\n"); }
    std::string rom = g_rom[0] ? std::string(g_rom) : chooseRom();
    if (rom.empty()) { C2D_Fini(); C3D_Fini(); gfxExit(); return 0; }
    logf("rom %s\n", rom.c_str());
    {
        std::string base = rom.substr(rom.find_last_of('/') + 1);
        size_t dot = base.find_last_of('.');
        if (dot != std::string::npos && dot > 0) base = base.substr(0, dot);
        snprintf(g_statePath, sizeof(g_statePath), "/noods/states/%s.state", base.c_str());
        mkdir("sdmc:/noods/states", 0777);
        logf("state file %s\n", g_statePath);
    }

    if (g_p3dProbe == 2) picaStandaloneProbe(g_log, "before core");
    Settings::directBoot = 1;
    Settings::fpsLimiter = 0;
    // options.txt thread2d=1: the 2D scanlines on core 2 (New 3DS). thread2d=2 adds an engine B worker on core 1 (80 % of the system
    // core): measured slower on the console (SM64DS 11.5 against 13.5 fps; 3D 18 against 10.7 ms), kept for experiments only
    Settings::threaded2D = g_thread2D;
    if (g_thread2D == 2) logf("core 1 for the app: %s\n", R_SUCCEEDED(APT_SetAppCpuTimeLimit(80)) ? "80 %" : "refused");
    Settings::threaded3D = 0;
    Settings::emulateAudio = g_audio;
    Settings::skipStatic2D = g_skip2D;
    Settings::lag2D = g_lag2D;
    if (g_lag2D && g_thread2D == 1) logf("2D worker lag: up to %d lines\n", g_lag2D);
    Settings::spec3D = g_spec3D;
    Settings::spec3DBackoff = g_spec3DBackoff;
    Settings::highRes3D = 0;
    Settings::renderer3D = 0;
    if (g_renderer3d) {
        // The PICA backend renders at twice the DS resolution (design section 2)
        if (Pica3D::init()) { Settings::renderer3D = 1; Settings::highRes3D = 1; }
        else logf("pica3d init failed\n");
    }
    Settings::dsiMode = 0;
    bool realBios = fileExists("sdmc:/noods/bios7.bin") && fileExists("sdmc:/noods/bios9.bin");
    Settings::arm7Hle = !realBios;
    if (realBios) {
        Settings::ndsBios7Path = "sdmc:/noods/bios7.bin";
        Settings::ndsBios9Path = "sdmc:/noods/bios9.bin";
        if (fileExists("sdmc:/noods/firmware.bin")) Settings::ndsFirmPath = "sdmc:/noods/firmware.bin";
    }
    logf("bios: %s\n", realBios ? "files" : "HLE");
    logf("options: jit %d, quantum %d, jit7 %d, trace %d, rtc %d, input %d\n", Settings::jit, Settings::jitQuantum, Settings::jitArm7, g_trace, Settings::rtcFixed, g_input);

    Core *core = nullptr;
    try {
        core = new Core(rom);
        core->gpu.inlineFetch = true;   // design 32: frames are fetched below, between runCore calls on this thread
    } catch (CoreError e) {
        logf("core init failed: %d\n", (int)e);
        std::vector<std::string> lines = { "Core init failed (error " + std::to_string((int)e) + ")", "Missing BIOS or a bad ROM?", "Press START." };
        while (aptMainLoop()) {
            hidScanInput();
            if (hidKeysDown() & KEY_START) break;
            drawTextScreen("NooDS 3DS", lines, -1);
        }
        C2D_Fini(); C3D_Fini(); gfxExit();
        return 1;
    }

    if (Settings::renderer3D) core->gpu3DRenderer.setBackend(Pica3D::backend());
    if (g_loadState) {
        SaveStates::trace = [](int step, long pos) { logf("state step %d at %ld\n", step, pos); if (g_log) fflush(g_log); };
        logf("state load: start\n"); if (g_log) fflush(g_log);
        logf("state load: %s\n", loadStateFast(core, "/noods/state.bin"));
    }
    if (g_p3dProbe == 2) {
        // the standalone probe after the core exists (it ran before the core as well, see below)
        picaStandaloneProbe(g_log, "after core");
        if (g_log) fclose(g_log);
        C2D_Fini(); C3D_Fini(); gfxExit();
        return 0;
    }
    if (g_p3dProbe && Settings::renderer3D) {
        int steps = Pica3D::probe(g_log);
        logf("probe result: %d of 8 steps completed\n", steps);
        if (g_log) fclose(g_log);
        C2D_Fini(); C3D_Fini(); gfxExit();
        return 0;
    }
    // Byte-swapped frame for the GPU upload. Design 39: two buffers used in turn, switched after each loop that queues an upload,
    // so getFrameNative never writes a buffer whose transfer may still be queued (the buffer it writes was last transferred
    // before the C3D_FrameBegin of the last uploading loop, which waited for the GPU queue to drain). Without the second
    // buffer the uploads stay synchronous
    static uint32_t *frameLinBuf[2] = { (uint32_t *)linearAlloc(256 * 192 * 2 * 4), (uint32_t *)linearAlloc(256 * 192 * 2 * 4) };
    uint32_t *frameLin = frameLinBuf[0];
    const bool asyncUpload = frameLinBuf[1] != nullptr;
    static uint8_t mask3D[256 * 192 * 2];
    uint32_t id3D = 0;
    bool top3D = true;

    if (g_jitTest > 0) {
        // Design 3.1 opcode test on the ARM9 of the loaded core; the log holds the result
        uint64_t t = svcGetSystemTick();
        int oldJit7 = Settings::jitArm7;
        Settings::jitArm7 = 1;   // the ARM7 tests run the ARM7 translation whatever the option
        // Without mutation every case must match; each mutation of the translator must be detected (design 3.1)
        Jit::mutation = 0;
        int fails = Jit::selfTest(&core->interpreter[0], g_jitTest, 12345, g_log);
        Interpreter *a7 = &core->interpreter[1];   // M1e W1: the ARM7, in main RAM and in ARM7 WRAM
        fails += Jit::selfTest(a7, g_jitTest / 2, 2345, g_log);
        fails += Jit::selfTest(a7, g_jitTest / 2, 3456, g_log, true);
        int caught = 0;
        // 1 condition flip, 2 shift-type flip, 3 (M2 C2) exit ignoring bit 0, 4 BLX writing R14 before reading Rm (opcode test);
        // 5 (M2 L2) link entry without the budget check, 6 (M2 L0) the regMask copy, 7 (M2 L5) no unlink in updateMap9 (loop test
        // with linked blocks and the WRAMCNT remap); 8 and 9 (no unlink on a version bump, in flushAll) are checked by game runs (V4)
        for (int m = 1; m <= 7; m++) {
            Jit::mutation = m;
            caught += (m <= 4 ? Jit::selfTest(&core->interpreter[0], g_jitTest / 10, 777 + m, g_log)
                              : Jit::selfTestLoops(&core->interpreter[0], g_jitTest / 10, 777 + m, g_log)) > 0;
        }
        // M1e: 10 ARM7 LDR PC with interworking, 11 no rotation of an ARM7 LDRH at an odd address (ARM7 opcode test); 12 the ARM7 uses
        // the ARM9 maps (ARM7 WRAM variant); 13 no ARM7 unlink in updateMap7 (ARM7 loop test with the remap case)
        for (int m = 10; m <= 13; m++) {
            Jit::mutation = m;
            int r = 0;
            if (m <= 11) r = Jit::selfTest(a7, g_jitTest / 10, 777 + m, g_log);
            else if (m == 12) r = Jit::selfTest(a7, g_jitTest / 10, 777 + m, g_log, true) + Jit::selfTestLoops(a7, g_jitTest / 10, 777 + m, g_log, true);
            else r = Jit::selfTestLoops(a7, g_jitTest / 10, 777 + m, g_log);
            caught += r > 0;
        }
        Jit::mutation = 0;
        fails += (caught != 11);
        fails += Jit::selfTestLoops(&core->interpreter[0], g_jitTest / 10, 4242, g_log) != 0;
        fails += Jit::selfTestLoops(a7, g_jitTest / 10, 4243, g_log) != 0;
        fails += Jit::selfTestLoops(a7, g_jitTest / 10, 4244, g_log, true) != 0;
        Settings::jitArm7 = oldJit7;
        Jit::selfBench(&core->interpreter[0], g_log, &Prof::now, Prof::ticksPerMs() / 1000.0);
        logf("jit selftest result: %s (mutations detected %d of 11, %.1f s)\n", fails == 0 ? "PASS" : "FAIL", caught, (svcGetSystemTick() - t) / (double)SYSCLOCK_ARM11);
        if (g_log) fflush(g_log);
        std::vector<std::string> lines = { std::string("JIT opcode test: ") + (fails == 0 ? "PASS" : "FAIL"), "See sdmc:/noods/log.txt", "Press START." };
        while (aptMainLoop() && !g_exitAfter) {
            hidScanInput();
            if (hidKeysDown() & KEY_START) break;
            drawTextScreen("NooDS 3DS", lines, -1);
        }
        delete core;
        if (g_log) fclose(g_log);
        C2D_Fini(); C3D_Fini(); gfxExit();
        return 0;
    }
    if (g_audio) {   // design 40 (after the jittest exit, which deletes the core)
        bool core1 = g_thread2D != 2 && R_SUCCEEDED(APT_SetAppCpuTimeLimit(30));
        int on = Audio::start(core, core1, g_audioSync);
        logf("audio: %s\n", on == 1 ? "on (core 1)" : on == 0 ? "on (core 0)" : "no DSP (dspfirm.cdc missing?), emulated without output");
    }

    C3D_RenderTarget *topTarget = g_top, *botTarget = g_bot;

    C3D_Tex tex[2];
    for (int i = 0; i < 2; i++) {
        C3D_TexInit(&tex[i], 256, 256, GPU_RGBA8);
        memset(tex[i].data, 0, 256 * 256 * 4);
        memset(tex[i].data, 0, 256 * 256 * 4);
        C3D_TexSetFilter(&tex[i], GPU_LINEAR, GPU_NEAREST);
        C3D_TexSetWrap(&tex[i], GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);
    }
    Tex3DS_SubTexture sub = { 256, 192, 0.0f, 1.0f, 1.0f, 1.0f - 192.0f / 256.0f };
    C2D_Image img[2] = { { &tex[0], &sub }, { &tex[1], &sub } };

    C2D_TextBuf textBuf = g_textBuf;
    static uint32_t frame[256 * 192 * 2];
    uint64_t t0 = svcGetSystemTick(), tLast = t0;
    int frames = 0, shown = 0, totalFrames = 0, newFrames = 0, updTop = 0, updBot = 0;
    uint32_t lastTop = 0, lastBot = 0;
    uint64_t coreTicks = 0, uploadTicks = 0, drawTicks = 0, overlayTicks = 0, endTicks = 0;
    int skippedDraws = 0;    // design 22: draws skipped in this second
    uint32_t prevId3D = 0;   // design 22: the 3D image id of the last fetched frame
    uint64_t getFrameTicks = 0, runCoreCalls = 0;
    int pendingUpload = 0;   // design 39: screens (bit 0 top, bit 1 bottom) whose transfer is queued in this loop's drawn frame
    int halvesChanged = 3;   // getFrameNative: bit 0 top, bit 1 bottom changed (the software 3D path converts both)
    char fpsText[64] = "";

    if (Prof::sliceTimer) {
        // Cost of one timer read (the slice timer reads it twice per slice), to correct the gate figure
        uint64_t a = svcGetSystemTick();
        for (int i = 0; i < 10000; i++) Prof::now();
        logf("timer read cost: %.1f ticks\n", (svcGetSystemTick() - a) / 10000.0);
    }
    // pmu=N: event pairs of the ARM11 MPCore performance monitor (count register 0, count register 1)
    // ARM11 MPCore event numbers (MPCore TRM; they differ from the ARM1136 table)
    static const uint8_t pmuEvents[][2] = { {0, 0}, {0x00, 0x0B}, {0x08, 0x09}, {0x01, 0x02}, {0x03, 0x04}, {0x0A, 0x0C}, {0x05, 0x07},
                                            {0x10, 0x0F}, {0x0D, 0x0E} };
    static const char *pmuNames[][2] = { {"", ""}, {"icache miss", "dcache read miss"}, {"instructions", "folded instructions"},
        {"ibuffer stall", "data dependency stall"}, {"i-microTLB miss", "d-microTLB miss"}, {"dcache read access", "dcache write access"},
        {"branches", "branch mispredicted"}, {"main TLB miss", "PC changed by software"}, {"dcache write miss", "dcache line eviction"} };
    uint32_t pmuLast[3] = {};
    if (g_pmu > 0 && g_pmu < 9) {
        pmuSetup(1u | 2u | 4u | ((uint32_t)pmuEvents[g_pmu][0] << 20) | ((uint32_t)pmuEvents[g_pmu][1] << 12));
        pmuRead(pmuLast);
        logf("pmu: core 0, count 0 = %s, count 1 = %s\n", pmuNames[g_pmu][0], pmuNames[g_pmu][1]);
    }
    logf("memory: application region %lu KB, heap %lu KB, linear heap %lu KB (free %lu KB)\n", (unsigned long)(osGetMemRegionSize(MEMREGION_APPLICATION) >> 10),
         (unsigned long)(envGetHeapSize() >> 10), (unsigned long)(envGetLinearHeapSize() >> 10), (unsigned long)(linearSpaceFree() >> 10));
    if (g_pmu) {
        // First-level page table entries (bits 1:0: 1 coarse = 4 KB/64 KB pages, 2 section; bit 18 with 2: 16 MB supersection)
        int stackVar = 0;
        void *heapPtr = malloc(64);
        void *linPtr = linearAlloc(64);
        const void *where[] = { (const void *)&main, (const void *)&g_pmu, (const void *)&stackVar, heapPtr, linPtr, (const void *)core,
                                (const void *)&core->memory, (const void *)&core->interpreter[0] };
        const char *names[] = { "code", "static data", "stack", "heap", "linear heap", "core", "core memory", "arm9 interpreter" };
        for (int i = 0; i < 8; i++)
            logf("l1 %s %p: %08lx\n", names[i], where[i], (unsigned long)pmuL1Desc(where[i]));
        free(heapPtr);
        linearFree(linPtr);
    }
    g_logSync = false;   // design 34 (before the watchdog thread starts)
    threadCreate(watchdog, nullptr, 8192, 0x18, -2, true);
    while (aptMainLoop()) {
        g_beat++;
        Pica3D::stage = 1;
        if (g_log) fflush(g_log);
        hidScanInput();
        uint32_t held = hidKeysHeld();
        if ((hidKeysDown() & KEY_ZL) || (g_stateAt && totalFrames == g_stateAt && !(g_stateAt = 0))) {
            g_wdPause = true;
            g_logSync = true;   // design 34: the watchdog is paused, so every step line reaches the card at once
            SaveStates::trace = [](int step, long pos) {
                static uint64_t last = 0; uint64_t now = svcGetSystemTick();
                logf("state step %d at %ld: %.0f ms\n", step, pos, last ? (now - last) / (double)(SYSCLOCK_ARM11 / 1000) : 0.0); last = now;
            };
            uint64_t ts = svcGetSystemTick();
            // The state is written to memory first, then to the card in large pieces
            char *buf = nullptr; size_t len = 0;
            bool ok = false;
            if (FILE *mf = open_memstream(&buf, &len)) {
                core->saveStates.writeState(mf);
                fclose(mf);
                ok = buf && writeFileFast(g_statePath, buf, len);
            }
            free(buf);
            g_wdPause = false;
            logf("state save took %.0f ms\n", (svcGetSystemTick() - ts) / (double)(SYSCLOCK_ARM11 / 1000));
            logf("state save: %s\n", ok ? "ok" : "failed");
            g_logSync = false;
            snprintf(g_note, sizeof g_note, ok ? "  state saved" : "  state save failed");
            g_noteUntil = svcGetSystemTick() + 3ULL * SYSCLOCK_ARM11;
        }
        else if ((hidKeysDown() & KEY_ZR) || (g_loadAt && totalFrames == g_loadAt && !(g_loadAt = 0))) {
            g_wdPause = true;
            g_logSync = true;   // design 34: see the save branch
            SaveStates::trace = nullptr;
            uint64_t ts = svcGetSystemTick();
            const char *res = loadStateFast(core, g_statePath);
            g_wdPause = false;
            logf("state load took %.0f ms: %s\n", (svcGetSystemTick() - ts) / (double)(SYSCLOCK_ARM11 / 1000), res);
            g_logSync = false;
            snprintf(g_note, sizeof g_note, "  state load: %s", res);
            g_noteUntil = svcGetSystemTick() + 3ULL * SYSCLOCK_ARM11;
        }
        if (g_exitAfter && svcGetSystemTick() - t0 > (uint64_t)g_exitAfter * SYSCLOCK_ARM11) break;
        if ((held & (KEY_L | KEY_R | KEY_SELECT | KEY_START)) == (KEY_L | KEY_R | KEY_SELECT | KEY_START)) break;

        if (g_trace && totalFrames < 600 && (held & (KEY_TOUCH | KEY_A | KEY_B | KEY_X | KEY_Y | KEY_L | KEY_R | KEY_SELECT | KEY_START | KEY_DUP | KEY_DDOWN | KEY_DLEFT | KEY_DRIGHT)))
            logf("in %d held %08lx%s\n", totalFrames + 1, (unsigned long)held, g_input ? "" : " (ignored)");
        if (!g_input) held &= ~(uint32_t)KEY_TOUCH;
        for (int i = 0; i < 12; i++) {
            if (!g_input) { core->input.releaseKey(i); continue; }
            if (held & keyMap[i]) core->input.pressKey(i);
            else core->input.releaseKey(i);
        }
        for (const char *p = g_keys; *p; ) {   // scripted keys (keys=): pressed in addition to the pad (also with input=0)
            int a = 0, b = 0, k = 0;
            if (sscanf(p, "%d-%d:%d", &a, &b, &k) == 3 && totalFrames + 1 >= a && totalFrames + 1 <= b && k >= 0 && k < 12) core->input.pressKey(k);
            p = strchr(p, ',');
            if (!p) break;
            p++;
        }
        if (held & KEY_TOUCH) {
            touchPosition t;
            hidTouchRead(&t);
            core->input.pressScreen();
            core->spi.setTouch(std::min(255, t.px * 256 / 320), std::min(191, t.py * 192 / 240));
        }
        else {
            core->input.releaseScreen();
            core->spi.clearTouch();
        }

        uint64_t tc0 = svcGetSystemTick();
        // runCore() also returns whenever a CPU halts or wakes up (Core::updateRun), not only at the end of a frame:
        // keep calling it until the GPU has queued the finished frame.
        bool gotFrame = false;
        for (int guard = 0; guard < 200000 && !gotFrame; guard++) {
            core->runCore();
            uint64_t tg = Prof::taskTimer ? svcGetSystemTick() : 0;   // taskprof=1: the frame fetch and the runCore calls
            gotFrame = Settings::renderer3D ? core->gpu.getFrameNative(frame, mask3D, &id3D, &top3D, g_gpuUpload ? frameLin : nullptr, &halvesChanged)
                                            : core->gpu.getFrame(frame, false);
            if (Prof::taskTimer) { getFrameTicks += svcGetSystemTick() - tg; runCoreCalls++; }
        }
        uint64_t tc1 = svcGetSystemTick();
        coreTicks += tc1 - tc0;
        if (gotFrame) {
            newFrames++;
            if (!Settings::renderer3D) halvesChanged = 3;
            // A screen whose raw frame equals the previous one (getFrameNative) keeps its hash, its converted pixels and its texture
            if (halvesChanged & 1) { uint32_t ht = quickHash(&frame[0]); if (ht != lastTop) { updTop++; lastTop = ht; } }
            if (halvesChanged & 2) { uint32_t hb = quickHash(&frame[256 * 192]); if (hb != lastBot) { updBot++; lastBot = hb; } }
        }
        // Design 22: while the GPU still runs a 3D frame submitted inside runCore (a speculative frame of 12c/12d), the screen
        // upload and C3D_FrameBegin of the draw would wait for it. A loop whose fetched frame shows nothing new (both raw screens
        // equal to the previous fetched frame, getFrameNative's exact comparison, and the same 3D image id) or that fetched no frame
        // skips the draw if citro3d's queue (the first member of its context) is still busy; the screens then keep showing the
        // same picture. A frame with a new picture is drawn as before. The emulation is unchanged
        bool newPicture = gotFrame && (halvesChanged != 0 || (Settings::renderer3D && id3D != prevId3D));
        if (gotFrame && Settings::renderer3D) prevId3D = id3D;
        bool skipDraw = g_drawSkip && Settings::renderer3D && !(g_vsync || g_view == 1) && !newPicture &&
                        !gxCmdQueueWait((gxCmdQueue_s *)__C3D_Context, 0);
        if (skipDraw) skippedDraws++;
        if (gotFrame) {
            if (skipDraw) {}
            else if (Settings::renderer3D && g_gpuUpload) {
                // The transfer engine tiles the linear byte-swapped copy into the textures (rows 0..191 of 256 x 256).
                // Design 39: the cache is flushed here, the transfers are queued after C3D_FrameBegin below (inside the frame
                // citro3d queues them ahead of the draw without waiting; outside a frame each one waited for the whole GPU
                // queue to drain and then for the transfer itself)
                for (int sc = 0; sc < 2; sc++) {
                    if (!(halvesChanged & (1 << sc))) continue;
                    GSPGPU_FlushDataCache(&frameLin[sc * 256 * 192], 256 * 192 * 4);
                    if (!asyncUpload) C3D_SyncDisplayTransfer(&frameLin[sc * 256 * 192], GX_BUFFER_DIM(256, 192), (u32 *)tex[sc].data, GX_BUFFER_DIM(256, 192), kUploadFlags);
                }
                if (asyncUpload) pendingUpload = halvesChanged & 3;
            }
            else {
                uploadScreen(&tex[0], &frame[0]);
                uploadScreen(&tex[1], &frame[256 * 192]);
            }
        }
        uint64_t tc2 = svcGetSystemTick();
        uploadTicks += tc2 - tc1;
        frames++;
        totalFrames++;
        if (g_trace && totalFrames <= 600 && gotFrame)
            logf("t %d top %08x bot %08x arm9 %08x arm7 %08x c9 %u c7 %u global %u\n", totalFrames, crc32((const uint8_t *)&frame[0], 256 * 192 * 4),
                 crc32((const uint8_t *)&frame[256 * 192], 256 * 192 * 4), core->interpreter[0].debugHash(), core->interpreter[1].debugHash(),
                 core->interpreter[0].getCycles(), core->interpreter[1].getCycles(), core->globalCycles);
        if (g_trace && totalFrames <= 600 && gotFrame && Settings::renderer3D)   // design 12c V4: the 3D image of the frame and its CRC
            logf("t3d %d id %lu crc %08lx\n", totalFrames, (unsigned long)id3D, (unsigned long)(id3D ? Pica3D::imageCrc(id3D) : 0));
        if (totalFrames == 1 || totalFrames == 2 || totalFrames == 5 || totalFrames == 10 || totalFrames == 30 || totalFrames == 60 ||
            totalFrames == 120 || totalFrames == 240 || totalFrames == 600)
            logf("frame %d: top crc %08x bottom crc %08x\n", totalFrames, crc32((const uint8_t *)&frame[0], 256 * 192 * 4),
                 crc32((const uint8_t *)&frame[256 * 192], 256 * 192 * 4));

        uint64_t now = svcGetSystemTick();
        if (now - tLast >= SYSCLOCK_ARM11) {
            double s = (double)(now - tLast) / SYSCLOCK_ARM11;
            double msPerTick = 1000.0 / SYSCLOCK_ARM11;
            snprintf(fpsText, sizeof fpsText, "%.1f fps  pic %d/%d  core %.1f ms", frames / s, updTop, updBot, coreTicks * msPerTick / frames);
            if (shown < 300)
                logf("%.1f s: %.1f loops/s, new frames %d, picture changes top %d bottom %d, per loop: core %.2f ms, hash+upload %.2f ms, draw+vsync %.2f ms\n",
                     (double)(now - t0) / SYSCLOCK_ARM11, frames / s, newFrames, updTop, updBot,
                     coreTicks * msPerTick / frames, uploadTicks * msPerTick / frames, drawTicks * msPerTick / frames);
            shown++;
            if (shown <= 300) {
                double tpm = Prof::ticksPerMs();
                double nf = newFrames ? newFrames : 1;
                logf("2D parts per frame ms: objects %.2f backgrounds %.2f blend and output %.2f | emulation waiting for the 2D thread %.2f\n",
                     Prof::ticks[P_2D_OBJ] / tpm / nf, Prof::ticks[P_2D_BG] / tpm / nf, Prof::ticks[P_2D_BLEND] / tpm / nf, Prof::ticks[P_2D_WAIT] / tpm / nf);
                logf("vramcnt ms per second: %.2f\n", Prof::ticks[P_VRAMCNT] / tpm);
                logf("prof per frame ms: 2D %.2f 3D %.2f SPU %.2f GX %.2f | per second: updateMap9 %llu updateMap7 %llu VRAMCNT %llu WRAMCNT %llu\n",
                     Prof::ticks[P_2D] / tpm / nf, Prof::ticks[P_3D] / tpm / nf, Prof::ticks[P_SPU] / tpm / nf, Prof::ticks[P_GPU3DCMD] / tpm / nf,
                     (unsigned long long)Prof::counts[P_MAP9], (unsigned long long)Prof::counts[P_MAP7],
                     (unsigned long long)Prof::counts[P_VRAMCNT], (unsigned long long)Prof::counts[P_WRAMCNT]);
            }
            if (g_pmu > 0 && g_pmu < 9) {
                uint32_t now3[3];
                pmuRead(now3);
                uint32_t dc = now3[0] - pmuLast[0], d0 = now3[1] - pmuLast[1], d1 = now3[2] - pmuLast[2];
                logf("pmu per second: cycles %.1f M | %s %.2f M | %s %.2f M | per loop: %.2f M cycles, %.3f M and %.3f M\n", dc / 1e6, pmuNames[g_pmu][0], d0 / 1e6,
                     pmuNames[g_pmu][1], d1 / 1e6, dc / 1e6 / frames, d0 / 1e6 / frames, d1 / 1e6 / frames);
                memcpy(pmuLast, now3, sizeof(pmuLast));
            }
            if (Settings::renderer3D) {
                Pica3DStats &ps = Pica3D::stats;
                double tpm = Prof::ticksPerMs(), nf3 = ps.frames ? ps.frames : 1;
                logf("pica3d per second: frames %lu polygons %lu triangles %lu draws %lu | ms per frame: build %.2f submit %.2f wait %.2f convert %.2f | not drawn or approximated: textured %lu shadow %lu (deviations D1 %lu D2 %lu D3 %lu D5 %lu D6 %lu) wireframe %lu wbuffer %lu equal %lu badW %lu\n",
                     (unsigned long)ps.frames, (unsigned long)ps.polygons, (unsigned long)ps.triangles, (unsigned long)ps.drawCalls,
                     ps.buildTicks / tpm / nf3, ps.gpuTicks / tpm / nf3, ps.waitTicks / tpm / nf3, ps.convTicks / tpm / nf3, (unsigned long)ps.textured, (unsigned long)ps.shadow,
                     (unsigned long)ps.shadowD1, (unsigned long)ps.shadowD2, (unsigned long)ps.shadowD3, (unsigned long)ps.shadowD5, (unsigned long)ps.shadowD6,
                     (unsigned long)ps.wireframe, (unsigned long)ps.wbuffer, (unsigned long)ps.depthEqual, (unsigned long)ps.skippedW);
                if (ps.fogFrames)
                    logf("pica3d fog per second: frames %lu | deviations DF1 %lu DF2 max %lu/128 DF3 %lu DF4 %lu/%lu DF5 %lu DF7 %lu\n",
                         (unsigned long)ps.fogFrames, (unsigned long)ps.fogDF1, (unsigned long)ps.fogDF2, (unsigned long)ps.fogDF3,
                         (unsigned long)ps.fogDF4a, (unsigned long)ps.fogDF4b, (unsigned long)ps.fogDF5, (unsigned long)ps.fogDF7);
                if (ps.edgeFrames || ps.edgeDE9)
                    logf("pica3d edge per second: frames %lu | deviations DE1 %lu DE2 %lu DE2b %lu DE3 %lu DE4 %lu DE9 %lu DE10 %lu DE11 %lu | E1c screen %lu, depth-writing area %lu %%, low resolution %lu\n",
                         (unsigned long)ps.edgeFrames, (unsigned long)ps.edgeDE1, (unsigned long)ps.edgeDE2, (unsigned long)ps.edgeDE2b, (unsigned long)ps.edgeDE3,
                         (unsigned long)ps.edgeDE4, (unsigned long)ps.edgeDE9, (unsigned long)ps.edgeDE10, (unsigned long)ps.edgeDE11,
                         (unsigned long)ps.edgeScreen, (unsigned long)(ps.edgeFrames ? ps.edgeArea / ps.edgeFrames : 0), (unsigned long)ps.edgeLow);
                logf("pica3d gpu ms per frame: %.2f (%lu frames rendered at 215)\n", ps.gpuDrawFrames ? ps.gpuDrawMs / ps.gpuDrawFrames : 0.0,
                     (unsigned long)ps.gpuDrawFrames);
                SpecCounters &sc = Gpu3DRenderer::spec;
                logf("spec3d per second: speculated %lu committed %lu | cancelled lists %lu registers %lu vram %lu resolution %lu not rendered %lu state load %lu replaced %lu other %lu | paused %lu deferred %lu busy %lu after swap %lu\n",
                     (unsigned long)sc.speculated, (unsigned long)sc.committed, (unsigned long)sc.cancelled[SPEC_LISTS], (unsigned long)sc.cancelled[SPEC_REGISTERS],
                     (unsigned long)sc.cancelled[SPEC_VRAM], (unsigned long)sc.cancelled[SPEC_RESOLUTION], (unsigned long)sc.cancelled[SPEC_NOT_RENDERED],
                     (unsigned long)sc.cancelled[SPEC_STATE_LOAD], (unsigned long)sc.cancelled[SPEC_REPLACED], (unsigned long)sc.cancelled[SPEC_OTHER],
                     (unsigned long)sc.paused, (unsigned long)sc.deferred, (unsigned long)sc.busy, (unsigned long)sc.afterSwap);
                sc = SpecCounters();
                logf("engine B lines skipped per loop: %.1f\n", Gpu2D::skippedLines / (double)frames);
                Gpu2D::skippedLines = 0;
                logf("pica3d textures per second: decoded %lu cached %lu | ms per frame: hash %.2f decode %.2f | cache %lu KB\n%s", (unsigned long)ps.texDecoded,
                     (unsigned long)ps.texCached, ps.hashTicks / tpm / nf3, ps.decodeTicks / tpm / nf3, (unsigned long)(ps.texBytes >> 10),
                     Pica3D::texScaleLine(tpm, nf3));   // the texscale line follows ("" when off)
                ps = Pica3DStats();
            }
            if (Prof::taskTimer) {
                // Scheduled tasks by type (taskprof=1): ms per loop, the rest of the core time is the CPUs (and getFrame)
                static const char *names[] = { "updateRun", "resetCycles", "cart9", "cart7", "dma9_0", "dma9_1", "dma9_2", "dma9_3", "dma7_0",
                    "dma7_1", "dma7_2", "dma7_3", "scanline256", "scanline355", "gba240", "gba308", "gpu3dCommands", "arm9Irq", "arm7Irq",
                    "spuSample", "gbaSpu", "timer9_0", "timer9_1", "timer9_2", "timer9_3", "timer7_0", "timer7_1", "timer7_2", "timer7_3",
                    "wifiMs", "wifiReply", "wifiAck", "aes", "ndma9", "ndma7", "sdRead", "sdWrite" };
                double tpm = Prof::ticksPerMs(), sum = 0;
                for (int i = 0; i < 64; i++) sum += Prof::taskTicks[i] / tpm;
                char buf[512]; int n = snprintf(buf, sizeof buf, "tasks ms per loop: total %.2f, getFrame %.2f, runCore calls %.0f |", sum / frames,
                                                getFrameTicks / tpm / frames, runCoreCalls / (double)frames);
                getFrameTicks = runCoreCalls = 0;
                for (int k = 0; k < 6; k++) {
                    int best = -1;
                    for (int i = 0; i < 37; i++) if (Prof::taskTicks[i] && (best < 0 || Prof::taskTicks[i] > Prof::taskTicks[best])) best = i;
                    if (best < 0) break;
                    n += snprintf(buf + n, sizeof buf - n, " %s %.2f (%llu)", names[best], Prof::taskTicks[best] / tpm / frames,
                                  (unsigned long long)(Prof::taskCounts[best] / frames));
                    Prof::taskTicks[best] = 0;
                }
                logf("%s\n", buf);
                memset(Prof::taskTicks, 0, sizeof Prof::taskTicks);
                memset(Prof::taskCounts, 0, sizeof Prof::taskCounts);
            }
            if (Settings::jit >= 2) {
                JitStats &js = Jit::stats;
                double sliceMs9 = Prof::ticks[P_SLICE9] / Prof::ticksPerMs(), sliceMs7 = Prof::ticks[P_SLICE7] / Prof::ticksPerMs();
                if (Prof::sliceTimer)
                    logf("slice ms per second: arm9 %.1f arm7 %.1f (%llu and %llu slices) | jit units per second of arm9 slice time: %.1f M\n", sliceMs9, sliceMs7,
                         (unsigned long long)Prof::counts[P_SLICE9], (unsigned long long)Prof::counts[P_SLICE7], sliceMs9 > 0 ? js.units / (sliceMs9 * 1000.0) : 0.0);
                logf("jit per second: compiled %lu replaced %lu runs %lu units %lu noBudget %lu interp %lu slow %lu stale %lu | total flushes %lu failed %lu interpOnlyPages %lu unprotects %lu protected %lu\n",
                     (unsigned long)js.compiled, (unsigned long)js.replaced, (unsigned long)js.runs, (unsigned long)js.units, (unsigned long)js.noBudget,
                     (unsigned long)js.interp, (unsigned long)js.slowExits, (unsigned long)js.invalidated, (unsigned long)js.flushes, (unsigned long)js.failed,
                     (unsigned long)js.interpOnlyPages, (unsigned long)core->memory.jitUnprotects, (unsigned long)core->memory.jitProtCount);
                logf("links per second: linked %lu chained entries %lu slot exits %lu unlink events %lu | arm7 block entries %lu budget skips %lu\n", (unsigned long)js.linked, (unsigned long)js.chained,
                     (unsigned long)js.slotExits, (unsigned long)js.unlinks, (unsigned long)js.runs7, (unsigned long)js.noBudget7);
                logf("interpreted per second: negative-table hits %lu short blocks %lu | arm9 ARM %lu THUMB %lu | arm7 ARM %lu THUMB %lu\n", (unsigned long)js.negHits, (unsigned long)js.interpShort, (unsigned long)js.interpArm[0], (unsigned long)js.interpThumb[0],
                     (unsigned long)js.interpArm[1], (unsigned long)js.interpThumb[1]);
                js.interpArm[0] = js.interpArm[1] = js.interpThumb[0] = js.interpThumb[1] = 0;
                js.compiled = js.replaced = js.runs = js.steps = js.exits = js.units = js.noBudget = js.interp = js.negHits = js.interpShort = js.linked = js.chained = js.slotExits = js.unlinks = js.runs7 = js.noBudget7 = js.slowExits = js.invalidated = 0;
            }
            for (int pi = 0; pi < P_MAX; pi++) { Prof::ticks[pi] = 0; Prof::counts[pi] = 0; }
            logf("display ms per loop: overlay %.2f frame end %.2f | draws skipped %d\n", overlayTicks * msPerTick / frames,
                 endTicks * msPerTick / frames, skippedDraws);
            skippedDraws = 0;
            if (Audio::thread) {   // design 40: 32 buffers per second at full speed; fillers are the gaps of a slow emulation
                logf("audio per second: buffers %lu, fillers %lu, rate %.0f\n", (unsigned long)Audio::chunks, (unsigned long)Audio::fillers, (double)Audio::rate);
                Audio::chunks = Audio::fillers = 0;
            }
            frames = 0; newFrames = 0; updTop = 0; updBot = 0;
            coreTicks = uploadTicks = drawTicks = overlayTicks = endTicks = 0;
            tLast = now;
        }

        if (skipDraw) continue;
        uint64_t td0 = svcGetSystemTick();
        Pica3D::stage = 2;
        if (Settings::renderer3D) C2D_Prepare();   // the 3D backend changed the GPU state inside runCore
        // Without C3D_FRAME_SYNCDRAW the loop does not wait for V-blank (up to 16 ms per frame at 10 frames per second); the
        // screens are still swapped at V-blank by citro3d. options.txt vsync=1 restores the wait.
        C3D_FrameBegin((g_vsync || g_view == 1) ? C3D_FRAME_SYNCDRAW : 0);
        if (pendingUpload) {   // design 39: the screen uploads of this loop, ahead of the draw in the GPU queue (queued, not waited for)
            for (int sc = 0; sc < 2; sc++)
                if (pendingUpload & (1 << sc))
                    C3D_SyncDisplayTransfer(&frameLin[sc * 256 * 192], GX_BUFFER_DIM(256, 192), (u32 *)tex[sc].data, GX_BUFFER_DIM(256, 192), kUploadFlags);
            pendingUpload = 0;
            frameLin = frameLin == frameLinBuf[0] ? frameLinBuf[1] : frameLinBuf[0];
        }
        C2D_TargetClear(topTarget, 0xFF000000);
        C2D_TargetClear(botTarget, 0xFF000000);
        C2D_SceneBegin(topTarget);
        C2D_DrawImageAt(img[0], 40.0f, 0.0f, 0.0f, nullptr, 1.25f, 1.25f);
        C2D_Image hi3D;
        uint64_t to0 = svcGetSystemTick();
        bool noHi = (Pica3D::debug & 8) || g_view == 3, mergeOn = g_gpuMerge && g_view != 2;
        if (g_view == 4) Pica3D::debug |= 64; else Pica3D::debug &= ~64;
        // A loop without a fetched frame draws no 3D image (design 12c P2): the slot of the last fetched frame's image can already
        // hold a speculative frame
        bool haveHi3D = gotFrame && !mergeOn && Settings::renderer3D && id3D && !noHi && Pica3D::overlay(id3D, top3D ? mask3D : mask3D + 256 * 192, &hi3D);
        bool gpuMerge = gotFrame && mergeOn && Settings::renderer3D && id3D && !noHi;
        overlayTicks += svcGetSystemTick() - to0;
        if (haveHi3D && top3D) C2D_DrawImageAt(hi3D, 40.0f, 0.0f, 0.0f, nullptr, 0.625f, 0.625f);
        if (gpuMerge && top3D) { C2D_Flush(); Pica3D::drawHiRes(id3D, mask3D, 40.0f, 0.0f, 1.25f, 400); C2D_Prepare(); }
        C2D_TextBufClear(textBuf);
        C2D_Text txt;
        char shown[96];
        snprintf(shown, sizeof shown, "%s%s%s", fpsText, kViewName[g_view], svcGetSystemTick() < g_noteUntil ? g_note : "");
        C2D_TextParse(&txt, textBuf, shown);
        C2D_TextOptimize(&txt);
        C2D_DrawText(&txt, C2D_WithColor, 4.0f, 2.0f, 0.5f, 0.5f, 0.5f, 0xFF00FF00);
        Pica3D::stage = 3;
        C2D_SceneBegin(botTarget);
        C2D_DrawImageAt(img[1], 0.0f, 0.0f, 0.0f, nullptr, 1.25f, 1.25f);
        if (haveHi3D && !top3D) C2D_DrawImageAt(hi3D, 0.0f, 0.0f, 0.0f, nullptr, 0.625f, 0.625f);
        if (gpuMerge && !top3D) { C2D_Flush(); Pica3D::drawHiRes(id3D, mask3D + 256 * 192, 0.0f, 0.0f, 1.25f, 320); C2D_Prepare(); }
        uint64_t te0 = svcGetSystemTick();
        C3D_FrameEnd(0);
        endTicks += svcGetSystemTick() - te0;
        drawTicks += svcGetSystemTick() - td0;
    }

    g_logSync = true;   // design 34: teardown (PGO dump with the watchdog paused) flushes every line
    logf("exit\n");
    Audio::stop();   // design 40
    if (Settings::renderer3D) Pica3D::quiesce();   // design 30: no build on the worker during the heap frees below
    // PGO=gen: writing and merging the profile takes longer than the watchdog's 5 s (it killed the process mid-dump on the console)
    if (noodsPgoDump) { g_wdPause = true; noodsPgoDump(); logf("PGO profile written\n"); }
    if (g_log) fclose(g_log);
    C2D_TextBufDelete(g_textBuf);
    C2D_Fini();
    C3D_Fini();
    gfxExit();
    return 0;
}
