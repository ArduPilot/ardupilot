// SPDX-License-Identifier: GPL-3.0-or-later
constexpr uint32_t rx_dma_irq = DL_DMA_INTERRUPT_CHANNEL0 << MSPM0_GNSS_DMA_CHANNEL;
constexpr uint32_t rx_size = 2048;
volatile uint8_t rx_dma[rx_size];
volatile uint32_t rx_completed;
uint32_t rx_tail;
uint32_t rx_seen;
uint64_t last_rx_us;
// Lifetime counters survive GPS auto-baud restarts.
MSPM0::RxHealth health {};

void check_uart_overrun()
{
    constexpr uint32_t mask = DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR;
    if (DL_UART_Main_getRawInterruptStatus(MSPM0_GNSS_UART, mask)) {
        DL_UART_Main_clearInterruptStatus(MSPM0_GNSS_UART, mask);
        ++health.uart_overruns;
        chnAddFlagsI(&SD1, SD_OVERRUN_ERROR);
    }
}

bool rx_head(uint32_t &head)
{
    // Account for a completion awaiting its ISR. Re-sample if the DMA wraps
    // while the count is being read, including the transient zero at reload.
    // Called with the OSAL lock held.
    bool pending;
    uint32_t remaining;
    // A disabled/faulted DMA channel must not stall SysTick forever.
    unsigned retries = 4;
    do {
        if (!retries--) {
            ++health.dma_unstable;
            chnAddFlagsI(&SD1, SD_OVERRUN_ERROR);
            return false;
        }
        pending = DL_DMA_getRawInterruptStatus(DMA, rx_dma_irq) != 0;
        remaining = DL_DMA_getTransferSize(DMA, MSPM0_GNSS_DMA_CHANNEL);
    } while (remaining == 0 ||
             pending != (DL_DMA_getRawInterruptStatus(DMA, rx_dma_irq) != 0));
    __DMB();
    head = rx_completed + (pending ? rx_size : 0U) + rx_size - remaining;
    return true;
}


// Called under the kernel lock. Limit work per tick, leaving any backlog in DMA.
void collect(unsigned budget)
{
    check_uart_overrun();
    uint32_t head;
    if (!rx_head(head)) {
        return;
    }
    if (head != rx_seen) {
        last_rx_us = mspm0_time_us();
        rx_seen = head;
    }
    if (head - rx_tail > rx_size) {
        ++health.dma_overruns;
        rx_tail = head - rx_size;
        chnAddFlagsI(&SD1, SD_OVERRUN_ERROR);
    }
    uint8_t bytes[64];
    unsigned n = 0;
    while (n < budget && n < sizeof(bytes) && n < iqGetEmptyI(&SD1.iqueue) && rx_tail + n != head) {
        bytes[n] = rx_dma[(rx_tail + n) % rx_size];
        n++;
    }
    // Detect a lap while copying before publishing any bytes to ChibiOS.
    if (n) {
        uint32_t after;
        if (!rx_head(after)) {
            return;
        }
        if (after - rx_tail > rx_size) {
            // Resync here to count the lap once, then retry the copy next tick.
            ++health.dma_overruns;
            rx_tail = after - rx_size;
            rx_seen = after;
            last_rx_us = mspm0_time_us();
            chnAddFlagsI(&SD1, SD_OVERRUN_ERROR);
            return;
        }
    }
    for (unsigned i = 0; i < n; i++) {
        usb_mirror(bytes[i]);
        sdIncomingDataI(&SD1, bytes[i]);
    }
    rx_tail += n;
}
