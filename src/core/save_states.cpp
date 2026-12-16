/*
    Copyright 2019-2026 Hydr8gon

    This file is part of NooDS.

    NooDS is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    NooDS is distributed in the hope that it will be useful, but
    WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
    General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with NooDS. If not, see <https://www.gnu.org/licenses/>.
*/

#include "core.h"

void (*SaveStates::trace)(int, long) = nullptr;
const char *SaveStates::stateTag = "NOOD";
const uint32_t SaveStates::stateVersion = 10;

void SaveStates::setPath(std::string path, bool gba) {
    // Set the NDS or GBA state path
    (gba ? gbaPath : ndsPath) = path;
}

void SaveStates::setFd(int fd, bool gba) {
    // Set the NDS or GBA state descriptor
    (gba ? gbaFd : ndsFd) = fd;
}

FILE *SaveStates::openFile(const char *mode) {
    // Open the NDS or GBA state file based on what's running
    FILE *file = nullptr;
    if (gbaFd != -1 && (core->gbaMode || ndsFd == -1))
        file = fdopen(dup(gbaFd), mode);
    else if (ndsFd != -1)
        file = fdopen(dup(ndsFd), mode);
    else if (gbaPath != "" && (core->gbaMode || ndsPath == ""))
        file = fopen(gbaPath.c_str(), mode);
    else if (ndsPath != "")
        file = fopen(ndsPath.c_str(), mode);

    // A large buffer: the components are written and read in many small pieces (on the 3DS SD card the default buffer
    // took more than 5 s for a 5 MB state)
    if (file) setvbuf(file, nullptr, _IOFBF, 1 << 20);
    return file;
}

StateResult SaveStates::checkState() {
    // Try to open the state file, if it exists
    FILE *file = openFile("rb");
    if (!file) return STATE_FILE_FAIL;
    fseek(file, 0, SEEK_END);
    uint32_t size = ftell(file);
    fseek(file, 0, SEEK_SET);
    if (size == 0) return STATE_FILE_FAIL;

    // Get header values from the file for comparison
    uint8_t tag[4];
    uint32_t version;
    fread(tag, sizeof(uint8_t), 4, file);
    fread(&version, sizeof(uint32_t), 1, file);
    fclose(file);

    // Check if the format tag matches
    for (int i = 0; i < 4; i++)
        if (tag[i] != stateTag[i])
            return STATE_FORMAT_FAIL;

    // Check if the state version matches
    if (version != stateVersion)
        return STATE_VERSION_FAIL;
    return STATE_SUCCESS;
}

bool SaveStates::saveState() {
    // Open the state file and write the state
    FILE *file = openFile("wb");
    if (!file) return false;
    writeState(file);
    fclose(file);
    return true;
}

void SaveStates::writeState(FILE *file) {
    core->gpu.sync2D();   // design 26: the lagging 2D worker's lines are drawn first
    // Write the header
    fwrite(stateTag, sizeof(uint8_t), 4, file);
    fwrite(&stateVersion, sizeof(uint32_t), 1, file);

    // Save the state of every component (trace: steps 1000 + n)
    int step = 1000;
    auto t = [&]() { if (trace) trace(step++, ftell(file)); };
    t();
    core->saveState(file); t();
    core->aes.saveState(file); t();
    core->cartridgeGba.saveState(file); t();
    core->cartridgeNds.saveState(file); t();
    core->cp15.saveState(file); t();
    core->divSqrt.saveState(file); t();
    core->dma[0].saveState(file); t();
    core->dma[1].saveState(file); t();
    core->gpu.saveState(file); t();
    core->gpu2D[0].saveState(file); t();
    core->gpu2D[1].saveState(file); t();
    core->gpu3D.saveState(file); t();
    core->gpu3DRenderer.saveState(file); t();
    core->hleArm7.saveState(file); t();
    core->hleBios[0].saveState(file); t();
    core->hleBios[1].saveState(file); t();
    core->hleBios[2].saveState(file); t();
    core->i2c.saveState(file); t();
    core->interpreter[0].saveState(file); t();
    core->interpreter[1].saveState(file); t();
    core->ipc.saveState(file); t();
    core->memory.saveState(file); t();
    core->ndma[0].saveState(file); t();
    core->ndma[1].saveState(file); t();
    core->rtc.saveState(file); t();
    core->sdMmc.saveState(file); t();
    core->spi.saveState(file); t();
    core->spu.saveState(file); t();
    core->timers[0].saveState(file); t();
    core->timers[1].saveState(file); t();
    core->wifi.saveState(file); t();
}

bool SaveStates::loadState() {
    // Open the state file and read the state
    FILE *file = openFile("rb");
    if (!file) return false;
    bool ok = readState(file);
    fclose(file);
    return ok;
}

bool SaveStates::readState(FILE *file) {
    // Check the header; nothing is loaded from a stream with another tag or version
    uint8_t tag[4];
    uint32_t version;
    if (fread(tag, sizeof(uint8_t), 4, file) != 4 || fread(&version, sizeof(uint32_t), 1, file) != 1) return false;
    for (int i = 0; i < 4; i++)
        if (tag[i] != stateTag[i]) return false;
    if (version != stateVersion) return false;

    // Design 26: the lagging 2D worker reads the state being replaced (the frame is completed on the emulation thread)
    core->gpu.stopWorkers();
    core->gpu.materialize();   // design 32: the loaded state may draw (vCount, GBA mode) before a queued frame is fetched

    // A speculative 3D frame (design 12c) was built from the state being replaced
    core->gpu3DRenderer.cancelSpec(SPEC_STATE_LOAD);
    core->gpu3DRenderer.clearDeferred();   // design 12d Q2

    // Load the state of every component (trace: the file position after each one, for states moved between hosts)
    int step = 0;
    auto t = [&]() { if (trace) trace(step++, ftell(file)); };
    core->loadState(file); t();
    core->aes.loadState(file); t();
    core->cartridgeGba.loadState(file); t();
    core->cartridgeNds.loadState(file); t();
    core->cp15.loadState(file); t();
    core->divSqrt.loadState(file); t();
    core->dma[0].loadState(file); t();
    core->dma[1].loadState(file); t();
    core->gpu.loadState(file); t();
    core->gpu2D[0].loadState(file); t();
    core->gpu2D[1].loadState(file); t();
    core->gpu3D.loadState(file); t();
    core->gpu3DRenderer.loadState(file); t();
    core->hleArm7.loadState(file); t();
    core->hleBios[0].loadState(file); t();
    core->hleBios[1].loadState(file); t();
    core->hleBios[2].loadState(file); t();
    core->i2c.loadState(file); t();
    core->interpreter[0].loadState(file); t();
    core->interpreter[1].loadState(file); t();
    core->ipc.loadState(file); t();
    core->memory.loadState(file); t();
    core->ndma[0].loadState(file); t();
    core->ndma[1].loadState(file); t();
    core->rtc.loadState(file); t();
    core->sdMmc.loadState(file); t();
    core->spi.loadState(file); t();
    core->spu.loadState(file); t();
    core->timers[0].loadState(file); t();
    core->timers[1].loadState(file); t();
    core->wifi.loadState(file); t();
    core->memory.resetShadowB();   // engine B skip: draw every line again
    core->gpu2D[1].markChanged(true);   // ahead: the internal points are not saved, the framebuffer is from before
    return true;
}
