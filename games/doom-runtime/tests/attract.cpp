// SPDX-License-Identifier: GPL-2.0-or-later
#include "doomgeneric.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>

extern "C" {
#include "d_loop.h"
#include "doomstat.h"
#include "w_wad.h"
extern char* pagename;
extern char* defdemoname;
}

namespace {
std::uint32_t ticks;

void require(bool condition, const char* message)
{
    if (!condition) {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}
}

extern "C" void DG_Init() {}
extern "C" void DG_SetWindowTitle(const char*) {}
extern "C" void DG_DrawFrame() {}
extern "C" void DG_SleepMs(std::uint32_t ms) { ticks += ms ? ms : 1; }
extern "C" std::uint32_t DG_GetTicksMs() { return ticks; }
extern "C" int DG_GetKey(int*, unsigned char*) { return 0; }

int main(int argc, char** argv)
{
    require(argc == 2 || argc == 3, "Pass an IWAD and an optional attract-demo WAD");
    char program[] = "doom-attract-test";
    char iwad[] = "-iwad";
    char silent[] = "-nosound";
    char file[] = "-file";
    char* args[]{program, iwad, argv[1], silent, file, argc == 3 ? argv[2] : nullptr, nullptr};
    if (argc == 2) {
        args[4] = nullptr;
    }
    doomgeneric_Create(argc == 2 ? 4 : 6, args);

    std::set<std::string> expected{"DEMO1", "DEMO2", "DEMO3", "DEMO4"};
    for (unsigned i = 1; i <= 16; ++i) {
        char name[9];
        std::snprintf(name, sizeof(name), "ATTR%02u", i);
        if (W_CheckNumForName(name) >= 0) {
            expected.emplace(name);
        }
    }
    require(argc != 3 || expected.size() > 4, "Extra demo WAD was not loaded");
    std::set<std::string> seen;
    std::string previous;
    unsigned rounds = 0;
    bool reachedExit = false;
    for (unsigned i = 0; i < 160000; ++i) {
        ticks += 29;
        TryRunTics();
        if (demoplayback && gamestate == GS_INTERMISSION) {
            reachedExit = true;
        }
        if (!demoplayback && gamestate != GS_DEMOSCREEN) {
            continue;
        }
        const std::string current = demoplayback ? defdemoname : pagename;
        if (current == previous) {
            continue;
        }
        if (previous.compare(0, 4, "ATTR") == 0) {
            std::printf("%s reached level exit: %s\n", previous.c_str(), reachedExit ? "yes" : "no");
        }
        if (current == "TITLEPIC") {
            if (!previous.empty()) {
                require(seen == expected, "Title reappeared before a full round of demos");
                if (++rounds == 2) {
                    return 0;
                }
                seen.clear();
            }
        } else if (current == "CREDIT") {
            require(expected.count(previous) && seen.size() < expected.size(), "Unexpected credit page");
        } else {
            require(previous == "TITLEPIC" || previous == "CREDIT", "A static page must precede a demo");
            require(expected.count(current) && seen.insert(current).second, "Unknown or repeated demo");
        }
        reachedExit = false;
        previous = current;
    }
    require(false, "Timed out waiting for two demo rounds");
}
