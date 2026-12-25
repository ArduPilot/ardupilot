// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/Semaphores.h>
#include "ChRT.h"

namespace MSPM0 {

class Semaphore : public AP_HAL::Semaphore {
public:
    Semaphore() { chMtxObjectInit(&mutex); }
    bool take(uint32_t timeout_ms) override
    {
        if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER) {
            chMtxLock(&mutex);
            return true;
        }
        const auto start = chVTGetSystemTimeX();
        do {
            if (take_nonblocking()) {
                return true;
            }
            chThdSleep(1);
        } while (chVTTimeElapsedSinceX(start) < TIME_MS2I(timeout_ms));
        return false;
    }
    bool take_nonblocking() override { return chMtxTryLock(&mutex); }
    bool give() override
    {
        // ChibiOS I-class queries require a kernel lock. The owner
        // cannot change before unlock while this thread holds the mutex.
        chSysLock();
        const bool mine = chMtxGetOwnerI(&mutex) == chThdGetSelfX();
        chSysUnlock();
        if (!mine) {
            return false;
        }
        chMtxUnlock(&mutex);
        return true;
    }
private:
    mutex_t mutex;
};

class BinarySemaphore : public AP_HAL::BinarySemaphore {
public:
    explicit BinarySemaphore(bool initial_state = false) : signalled(initial_state) {}
    bool wait(uint32_t timeout_us) override;
    bool wait_blocking() override;
    void signal() override;

private:
    volatile bool signalled;
};

}
