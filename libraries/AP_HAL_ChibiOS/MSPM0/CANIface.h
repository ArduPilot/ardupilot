// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/CANIface.h>

namespace MSPM0 {

class CANIface : public AP_HAL::CANIface {
public:
    bool init(uint32_t bitrate) override;
    bool is_initialized() const override { return initialized; }
    int16_t send(const AP_HAL::CANFrame &frame, uint64_t deadline, CanIOFlags flags) override;
    int16_t receive(AP_HAL::CANFrame &frame, uint64_t &timestamp, CanIOFlags &flags) override;
    bool is_busoff() const override;
    uint32_t getErrorCount() const override { return errors + stats.rx_errors; }
    const bus_stats_t *get_statistics(void) const override { return &stats; }


    // Hardware Tx FIFO depth. FIFO mode keeps the frames of a multi-frame transfer in order.
    static constexpr uint8_t tx_fifo_depth = 8;
protected:
    int8_t get_iface_num() const override { return 0; }
    bool add_to_rx_queue(const CanRxItem &item) override { return false; }

private:
    void poll_tx(uint64_t now);
    void cancel_tx();

    bus_stats_t stats;
    uint64_t tx_deadline[tx_fifo_depth];
    uint64_t next_recovery;
    uint32_t tx_inflight;
    uint32_t errors;
    bool initialized;
};

}
