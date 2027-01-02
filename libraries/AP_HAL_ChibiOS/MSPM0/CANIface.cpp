// SPDX-License-Identifier: GPL-3.0-or-later

#include "Board.h"
#include "CANIface.h"
#include <AP_HAL/system.h>

#include "native.h"

bool MSPM0::CANIface::init(uint32_t bitrate)
{
    static CANConfig cfg;
    if (initialized) {
        canStop(&CAND1);
    }
    cfg.bitrate = bitrate;
    tx_inflight = 0;
    initialized = canStart(&CAND1, &cfg) == MSG_OK;
    bitrate_ = initialized ? bitrate : 0;
    return initialized;
}

int16_t MSPM0::CANIface::send(const AP_HAL::CANFrame &frame, uint64_t deadline, CanIOFlags flags)
{
    if (!initialized || !frame.isExtended() || frame.isErrorFrame() ||
        frame.isRemoteTransmissionRequest() || frame.isCanFDFrame() ||
        frame.dlc > AP_HAL::CANFrame::MaxDataLen) {
        return -1;
    }

    const uint64_t now = AP_HAL::micros64();
    poll_tx(now);
    if (is_busoff()) {
        if (now >= next_recovery) {
            next_recovery = now + 100000U;
            cancel_tx();
            mspm0_can_recover();
            ++stats.num_busoff_err;
            ++errors;
        }
        return 0;
    }
    if (now >= deadline) {
        ++stats.tx_timedout;
        return -1;
    }

    CANTxFrame tx {};
    tx.EID = frame.id & AP_HAL::CANFrame::MaskExtID;
    tx.IDE = 1;
    tx.DLC = frame.dlc;
    memcpy(tx.data8, frame.data, frame.dlc);
    osalSysLock();
    const bool full = canTryTransmitI(&CAND1, CAN_ANY_MAILBOX, &tx);
    const int index = mspm0_can_tx_index();
    osalSysUnlock();
    if (full) {
        ++stats.tx_overflow;
        return 0;
    }
    ++stats.tx_requests;
    if (index < 0) {
        ++stats.tx_rejected;
        return 0;
    }
    tx_deadline[index] = deadline;
    tx_inflight |= 1UL << index;
    return 1;
}

// Account for completed Tx FIFO elements and cancel any that passed their deadline.
// TXBTO for an element stays valid until that element receives a new add request,
// and send() always polls before reusing an element.
void MSPM0::CANIface::poll_tx(uint64_t now)
{
    if (tx_inflight == 0) {
        return;
    }
    const uint32_t pending = mspm0_can_pending();
    const uint32_t transmitted = mspm0_can_sent();
    for (uint8_t i = 0; i < tx_fifo_depth; ++i) {
        const uint32_t bit = 1UL << i;
        if (!(tx_inflight & bit)) {
            continue;
        }
        if (pending & bit) {
            if (now >= tx_deadline[i]) {
                mspm0_can_cancel(i);
            }
            continue;
        }
        tx_inflight &= ~bit;
        if (transmitted & bit) {
            ++stats.tx_success;
            stats.last_transmit_us = now;
        } else {
            ++stats.tx_timedout;
            ++errors;
        }
    }
}

void MSPM0::CANIface::cancel_tx()
{
    for (uint8_t i = 0; i < tx_fifo_depth; ++i) {
        if (tx_inflight & (1UL << i)) {
            mspm0_can_cancel(i);
        }
    }
}

int16_t MSPM0::CANIface::receive(AP_HAL::CANFrame &frame, uint64_t &timestamp, CanIOFlags &flags)
{
    if (!initialized) {
        return 0;
    }
    poll_tx(AP_HAL::micros64());

    CANRxFrame rx {};
    osalSysLock();
    const bool empty = canTryReceiveI(&CAND1, CAN_ANY_MAILBOX, &rx);
    stats.rx_received = mspm0_can_received();
    stats.rx_errors = mspm0_can_errors();
    stats.rx_overflow = mspm0_can_overflows();
    osalSysUnlock();
    if (empty) {
        return 0;
    }
    frame = AP_HAL::CANFrame(rx.EID | AP_HAL::CANFrame::FlagEFF, rx.data8, rx.DLC);
    timestamp = rx.timestamp_us;
    flags = 0;
    return 1;
}

bool MSPM0::CANIface::is_busoff() const
{
    return initialized && mspm0_can_busoff();
}
