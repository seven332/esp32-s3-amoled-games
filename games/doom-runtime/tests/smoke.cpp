// SPDX-License-Identifier: GPL-2.0-or-later
#include "doomgeneric.h"
#include "doomkeys.h"
#include "wad_store.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>

extern "C" {
#include "doomstat.h"
}

namespace {
std::uint32_t ticks;
int frames;
bool queued;
bool keySent;
bool moved;
fixed_t initialX, initialY;
}

extern "C" void DG_Init() {}
extern "C" void DG_SetWindowTitle(const char*) {}
extern "C" void DG_SleepMs(std::uint32_t ms) { ticks += std::max(ms, 1U); }
extern "C" std::uint32_t DG_GetTicksMs() { return ticks; }

extern "C" int DG_GetKey(int* pressed, unsigned char* key)
{
    if (!queued || gamestate != GS_LEVEL || !players[consoleplayer].mo) {
        return 0;
    }
    auto* position = players[consoleplayer].mo;
    initialX = position->x;
    initialY = position->y;
    *pressed = 1;
    *key = KEY_UPARROW;
    queued = false;
    keySent = true;
    return 1;
}

extern "C" void DG_DrawFrame()
{
    if (gamestate != GS_LEVEL || !players[consoleplayer].mo) {
        return;
    }
    ++frames;
    const auto* position = players[consoleplayer].mo;
    if (keySent && (position->x != initialX || position->y != initialY)) {
        moved = true;
    }
}

int main(int argc, char** argv)
{
    if (argc != 2 || !validIwad(argv[1])) {
        std::fputs("A valid IWAD is required for the smoke test\n", stderr);
        return 1;
    }
    char program[] = "doom-smoke";
    char iwad[] = "-iwad";
    char warp[] = "-warp";
    char first[] = "1";
    char memory[] = "-mb";
    char five[] = "5";
    char silent[] = "-nosound";
    char graphics[] = "-gfxmode";
    char rgb565[] = "rgb565";
    char* args[]{program, iwad, argv[1], warp, first, first, memory, five, silent, graphics, rgb565, nullptr};
    doomgeneric_Create(11, args);
    queued = true;
    for (int i = 0; i < 70; ++i) {
        ticks += 29;
        doomgeneric_Tick();
    }
    if (frames < 10 || !keySent || !moved) {
        std::fprintf(stderr, "Expected playable frames and player movement. Frames: %d, moved: %d\n", frames, moved);
        return 1;
    }
    std::printf("Rendered %d frames and moved the player from a key event\n", frames);
}
