// SPDX-License-Identifier: GPL-3.0-or-later
#include "NativeHealth.h"
#include <cassert>
#include <cstdio>

MSPM0::CanFailure MSPM0::last_can_failure() { return CanFailure::clock; }

struct MockCAN {
    unsigned calls = 0;
    bool init(uint32_t bitrate) {
        assert(bitrate == 1000000U);
        return ++calls == 3;
    }
};

namespace {
struct { unsigned iqueue; } SD1;
constexpr unsigned DL_DMA_INTERRUPT_CHANNEL0 = 1, MSPM0_GNSS_DMA_CHANNEL = 0;
constexpr unsigned DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR = 1, SD_OVERRUN_ERROR = 1;
constexpr unsigned MSPM0_GNSS_UART = 1, DMA = 0;
bool overrun, pending_irq;
unsigned remaining_count, next_count;
bool DL_UART_Main_getRawInterruptStatus(unsigned, unsigned) { return overrun; }
void DL_UART_Main_clearInterruptStatus(unsigned, unsigned) { overrun = false; }
bool DL_DMA_getRawInterruptStatus(unsigned, unsigned) { return pending_irq; }
unsigned DL_DMA_getTransferSize(unsigned, unsigned)
{
    const unsigned value = remaining_count;
    remaining_count = next_count;
    return value;
}
void __DMB() {}
void chnAddFlagsI(void *, unsigned) {}
unsigned iqGetEmptyI(unsigned *q) { return 512 - *q; }
uint64_t mspm0_time_us() { return 1000000; }
void sdIncomingDataI(void *, uint8_t) { ++SD1.iqueue; }
void usb_mirror(uint8_t) {} // No USB peripheral in the host DMA test
#include "serial_rx.inc"
}

int main()
{
    using namespace MSPM0;
    CanStartup state;
    MockCAN iface;
    const uint32_t t = UINT32_MAX - 100;
    assert(!state.attempt(&iface, 1000000, t));
    assert(!state.attempt(&iface, 1000000, t + 999));
    assert(!state.attempt(&iface, 1000000, t + 1000));
    assert(state.attempt(&iface, 1000000, t + 2000));
    assert(state.attempt(&iface, 1000000, t + 4000));
    assert(iface.calls == 3 && state.failures == 2 && state.reason == CanFailure::clock);
    puts("PASS: CAN retry, millisecond wrap, recovery and no reinit after success");

    remaining_count = next_count = rx_size - 200;
    collect(64);
    assert(SD1.iqueue == 64 && rx_seen - rx_tail == 136);
    // 288 bytes at 115200 baud take exactly 25 ms.
    assert(gps_time_bound(last_rx_us, 115200, 88, SD1.iqueue, rx_seen-rx_tail) == 975000);
    collect(64);
    assert(gps_time_bound(last_rx_us, 115200, 88, SD1.iqueue, rx_seen-rx_tail) == 975000);
    assert(gps_time_bound(40, 115200, 88, 0, 0) == 0);
    assert(gps_time_bound(40, 0, 88, 0, 0) == 0);
    puts("PASS: DMA backlog and queue timestamp, fractional baud and underflow");

    overrun = true;
    collect(64);
    collect(64);
    assert(health.uart_overruns == 1 && !overrun);
    pending_irq = true;
    remaining_count = next_count = rx_size - 201;
    collect(64);
    assert(health.dma_overruns == 1);
    const unsigned before = SD1.iqueue;
    next_count = rx_size - 300;
    collect(64);
    assert(health.dma_overruns == 2 && SD1.iqueue == before);
    collect(64);
    assert(health.dma_overruns == 2 && SD1.iqueue == before + 64);
    next_count = 0;
    collect(64);
    assert(health.dma_unstable == 1 && SD1.iqueue == before + 64);
    puts("PASS: latched UART error, DMA lap, overwritten and unstable copies discarded");
}
