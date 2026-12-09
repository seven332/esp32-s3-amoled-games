// SPDX-License-Identifier: GPL-2.0-or-later
#include "doomstat.h"
#include "d_event.h"
#include "p_local.h"

#include <stdio.h>
#include <stdlib.h>

player_t players[MAXPLAYERS];
gamestate_t gamestate = GS_LEVEL;
boolean paused, menuactive, automapactive, netgame, demoplayback, demorecording;
int consoleplayer, messageToPrint;
mobj_t* linetarget;

static mobj_t shooter;
static mobj_t monster = {.health = 20, .flags = MF_SHOOTABLE | MF_COUNTKILL};
static mobj_t barrel = {.health = 20, .flags = MF_SHOOTABLE};
static mobj_t skull = {.health = 20, .flags = MF_SHOOTABLE, .type = MT_SKULL};
static mobj_t* hits[9];
static unsigned traces;
static short actualTurn;

void __wrap_P_PlayerThink(player_t* player);

static void require(int ok, const char* message)
{
    if (!ok) {
        fprintf(stderr, "%s\n", message);
        exit(1);
    }
}

fixed_t P_AimLineAttack(mobj_t* source, angle_t angle, fixed_t distance)
{
    static const short offsets[] = {0, 364, -364, 728, -728, 1092, -1092, 1456, -1456};
    require(traces < sizeof(offsets) / sizeof(offsets[0]), "Exceeded the ray budget");
    require(source == &shooter && angle == shooter.angle + (angle_t)offsets[traces] * 65536u,
            "Unexpected ray direction");
    require(distance == (traces == 0 ? 1024 : 512) * FRACUNIT, "Unexpected ray range");
    linetarget = hits[traces++];
    return 0;
}

void __real_P_PlayerThink(player_t* player)
{
    require(linetarget == &barrel, "Search leaked a target into the engine step");
    actualTurn = player->cmd.angleturn;
}

static void expect(short turn, unsigned rayCount)
{
    traces = 0;
    linetarget = &barrel;
    short input = players[0].cmd.angleturn;
    __wrap_P_PlayerThink(&players[0]);
    require(actualTurn == turn && traces == rayCount, "Unexpected assist result");
    require(players[0].cmd.angleturn == input, "Assist changed the stored input command");
}

int main(void)
{
    players[0].mo = &shooter;
    players[0].playerstate = PST_LIVE;
    players[0].readyweapon = wp_pistol;
    players[0].pendingweapon = wp_nochange;
    players[0].ammo[am_clip] = 1;
    players[0].cmd.buttons = BT_ATTACK;

    hits[0] = &barrel;
    hits[1] = &monster;
    expect(0, 1);
    hits[0] = NULL;
    expect(364, 2);
    hits[1] = &barrel;
    hits[2] = &skull;
    expect(-364, 3);
    skull.health = 0;
    expect(0, 9);
    hits[7] = &monster;
    expect(1456, 8);
    hits[7] = NULL;
    hits[8] = &monster;
    expect(-1456, 9);

    hits[1] = &monster;
    expect(364, 2);
    hits[8] = NULL;
    players[0].ammo[am_clip] = 0;
    expect(0, 0);
    players[0].readyweapon = wp_supershotgun;
    players[0].ammo[am_shell] = 1;
    expect(0, 0);
    players[0].ammo[am_shell] = 2;
    players[0].pendingweapon = wp_pistol;
    expect(0, 0);
    players[0].pendingweapon = wp_nochange;
    expect(364, 2);

    players[0].cmd.angleturn = -640;
    expect(-640, 0);
    players[0].cmd.angleturn = 0;
    players[0].readyweapon = wp_missile;
    expect(0, 0);
    players[0].readyweapon = wp_chaingun;
    players[0].ammo[am_clip] = 1;
    players[0].cmd.buttons = 0;
    expect(0, 0);
    players[0].cmd.buttons = BT_ATTACK;
    demoplayback = true;
    expect(0, 0);
    demoplayback = false;
    automapactive = true;
    expect(0, 0);
    return 0;
}
