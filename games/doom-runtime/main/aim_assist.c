// SPDX-License-Identifier: GPL-2.0-or-later
#include "doomstat.h"
#include "d_event.h"
#include "d_items.h"
#include "p_local.h"

extern int messageToPrint;
void __real_P_PlayerThink(player_t* player);

static short assistedTurn(player_t* player)
{
    mobj_t* mo = player->mo;
    if (gamestate != GS_LEVEL || paused || menuactive || messageToPrint || automapactive ||
        netgame || demoplayback || demorecording || player != &players[consoleplayer] ||
        player->playerstate != PST_LIVE || !mo || mo->reactiontime || (mo->flags & MF_JUSTATTACKED) ||
        player->pendingweapon != wp_nochange ||
        player->cmd.angleturn || !(player->cmd.buttons & BT_ATTACK) ||
        (player->cmd.buttons & (BT_SPECIAL | BT_CHANGE | BT_USE))) {
        return player->cmd.angleturn;
    }

    switch (player->readyweapon) {
    case wp_pistol:
    case wp_shotgun:
    case wp_supershotgun:
    case wp_chaingun:
        break;
    default:
        return 0;
    }

    // The engine's ammo check can switch weapons. Only read the current supply here.
    const ammotype_t ammo = weaponinfo[player->readyweapon].ammo;
    const int ammoPerShot = player->readyweapon == wp_supershotgun ? 2 : 1;
    if (ammo != am_noammo && player->ammo[ammo] < ammoPerShot) {
        return 0;
    }

    // Preserve a center hit across the vanilla bullet-aim range.
    P_AimLineAttack(mo, mo->angle, 1024 * FRACUNIT);
    if (linetarget) {
        return 0;
    }

    // A ticcmd angle unit is 1/65536 of a turn. Try the nearest angles first.
    static const short corrections[] = {364, -364, 728, -728, 1092, -1092, 1456, -1456};
    for (unsigned i = 0; i < sizeof(corrections) / sizeof(corrections[0]); ++i) {
        const short turn = corrections[i];
        const angle_t angle = mo->angle + (angle_t)turn * 65536u;
        P_AimLineAttack(mo, angle, 512 * FRACUNIT);
        const mobj_t* target = linetarget;
        if (target && target->health > 0 && (target->flags & MF_SHOOTABLE) &&
            ((target->flags & MF_COUNTKILL) || target->type == MT_SKULL)) {
            return turn;
        }
    }
    return 0;
}

void __wrap_P_PlayerThink(player_t* player)
{
    const short manualTurn = player->cmd.angleturn;
    mobj_t* previousTarget = linetarget;
    const short turn = assistedTurn(player);
    linetarget = previousTarget;
    player->cmd.angleturn = turn;
    __real_P_PlayerThink(player);
    if (turn != manualTurn) {
        player->cmd.angleturn = manualTurn;
    }
}
