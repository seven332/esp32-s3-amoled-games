// SPDX-License-Identifier: GPL-2.0-or-later
#include "d_main.h"
#include "doomstat.h"
#include "g_game.h"
#include "w_wad.h"

#include <stdio.h>
#include <stdlib.h>

#ifdef ESP_PLATFORM
#include "esp_random.h"
#endif

extern int demosequence;
extern boolean advancedemo;
void __real_D_DoAdvanceDemo(void);

enum { builtInCount = 4, extraCount = 16, maxDemos = builtInCount + extraCount };
static char names[maxDemos][9] = {"DEMO1", "DEMO2", "DEMO3", "DEMO4"};
static char* bag[maxDemos];
static unsigned remaining;
static boolean playNext;

static void refill(void)
{
#ifdef DOOM_EMBED_DEMOS
    static boolean loaded;
    if (!loaded) {
        W_AddFile("embedded-attract.wad");
        W_GenerateHashTable();
        loaded = true;
    }
#endif
    remaining = 0;
    for (unsigned i = 0; i < maxDemos; ++i) {
        if (i >= builtInCount) {
            snprintf(names[i], sizeof(names[i]), "ATTR%02u", i - builtInCount + 1);
        }
        if (W_CheckNumForName(names[i]) >= 0) {
            bag[remaining++] = names[i];
        }
    }
}

void __wrap_D_DoAdvanceDemo(void)
{
    if (demosequence == -1 || (!playNext && remaining == 0)) {
        refill();
        playNext = remaining != 0;
        demosequence = -1;
        __real_D_DoAdvanceDemo();
        return;
    }
    if (!playNext) {
        playNext = true;
        demosequence = 1;
        __real_D_DoAdvanceDemo(); // The upstream credit page follows its first demo.
        return;
    }

#ifdef ESP_PLATFORM
    const unsigned choice = esp_random() % remaining;
#else
    const unsigned choice = (unsigned)rand() % remaining;
#endif
    char* demo = bag[choice];
    bag[choice] = bag[--remaining];
    playNext = false;

    // Match Doom's attract transition before handing off to the stock demo player.
    players[consoleplayer].playerstate = PST_LIVE;
    advancedemo = false;
    usergame = false;
    paused = false;
    G_DeferedPlayDemo(demo);
}
