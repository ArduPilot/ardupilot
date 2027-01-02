// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"

WDGDriver WDGD1;
void wdg_lld_init(void) { WDGD1.state = WDG_STOP; }
void wdg_lld_start(WDGDriver *wdgp)
{
    osalDbgAssert(wdgp->config->period_bits == 18, "watchdog period");
    if (wdgp->state == WDG_READY) {
        wdg_lld_reset(wdgp);
        return;
    }
    DL_WWDT_enablePower(WWDT0);
    delay_cycles(32);
    // A warm reset may retain the locked WWDT configuration.
    // Reprogramming an active watchdog causes an immediate violation.
    if (DL_WWDT_isRunning(WWDT0)) {
        DL_WWDT_restart(WWDT0);
        return;
    }
    DL_WWDT_initWatchdogMode(WWDT0, DL_WWDT_CLOCK_DIVIDE_1, DL_WWDT_TIMER_PERIOD_18_BITS,
                            DL_WWDT_RUN_IN_SLEEP, DL_WWDT_WINDOW_PERIOD_0, DL_WWDT_WINDOW_PERIOD_0);
}

void wdg_lld_reset(WDGDriver *)
{
    DL_WWDT_restart(WWDT0);
}


void wdg_lld_stop(WDGDriver *wdgp)
{
    // WWDT0 cannot be stopped after the watchdog is enabled.
    if (wdgp->state == WDG_READY) {
        osalSysHalt("WWDT0 locked");
    }
}
