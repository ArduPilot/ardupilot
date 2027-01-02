// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"
#include "NativeHealth.h"

SerialDriver SD1;
namespace {
constexpr uint32_t tx_irq = DL_UART_MAIN_INTERRUPT_TX;
virtual_timer_t service_timer;
// UART0 TX is independent of UART1 GPS commands. Drop monitor data
// on congestion, never wait for the XDS110 in a kernel critical section.
uint8_t usb[1024];
uint32_t wr, rd, dropped;
void usb_pump()
{
    while (rd != wr && !DL_UART_Main_isTXFIFOFull(UART0)) {
        DL_UART_Main_transmitData(UART0, usb[rd++ & 1023U]);
    }
}
void usb_mirror(uint8_t c)
{
    if (wr-rd > 1022U) {
        dropped++;
        return;
    }
    usb[wr++ & 1023U] = c;
    if (c == 255U) { usb[wr++ & 1023U] = c; }
}
#include "serial_rx.inc"

void service(virtual_timer_t *timer, void *)
{
    chSysLockFromISR();
    if (SD1.state == SD_READY) {
        collect(64);
        usb_pump();
        chVTSetI(timer, 1, service, nullptr);
    }
    chSysUnlockFromISR();
}

void transmit(io_queue_t *)
{
    while (!DL_UART_Main_isTXFIFOFull(UART1)) {
        const msg_t b = sdRequestDataI(&SD1);
        if (b < MSG_OK) {
            DL_UART_Main_disableInterrupt(UART1, tx_irq);
            return;
        }
        DL_UART_Main_transmitData(UART1, uint8_t(b));
    }
    DL_UART_Main_enableInterrupt(UART1, tx_irq);
}
}

void sd_lld_init(void)
{
    sdObjectInit(&SD1, nullptr, transmit);
    chVTObjectInit(&service_timer);
}

void sd_lld_start(SerialDriver *driver, const SerialConfig *cfg)
{
    const uint32_t rate = cfg ? cfg->speed : SERIAL_DEFAULT_BITRATE;
    if (driver->state == SD_READY) {
        sd_lld_stop(driver);
    }
    DL_UART_Main_reset(UART1);
    DL_UART_Main_enablePower(UART1);
    DL_UART_Main_reset(MSPM0_GNSS_UART);
    DL_UART_Main_enablePower(MSPM0_GNSS_UART);
    delay_cycles(32);

    DL_GPIO_initPeripheralOutputFunction(MSPM0_GNSS_TX_IOMUX, MSPM0_GNSS_TX_FUNCTION);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    // Pull RX up to the idle level so a disconnected receiver does not read noise.
    DL_GPIO_initPeripheralInputFunctionFeatures(MSPM0_GNSS_RX_IOMUX, MSPM0_GNSS_RX_FUNCTION,
                                                DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
                                                DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    const DL_UART_Main_ClockConfig clock = {
        DL_UART_MAIN_CLOCK_BUSCLK,
        DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    DL_UART_Main_Config config {};
    config.mode = DL_UART_MAIN_MODE_NORMAL;
    config.direction = DL_UART_MAIN_DIRECTION_TX_RX;
    config.flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE;
    config.parity = DL_UART_MAIN_PARITY_NONE;
    config.wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS;
    config.stopBits = DL_UART_MAIN_STOP_BITS_ONE;

    DL_UART_Main_setClockConfig(MSPM0_GNSS_UART, &clock);
    DL_UART_Main_init(MSPM0_GNSS_UART, &config);
    DL_UART_Main_setOversampling(MSPM0_GNSS_UART, DL_UART_OVERSAMPLING_RATE_16X);
    const uint32_t divisor = (4U * mspm0_core_clock_hz + rate / 2) / rate;
    DL_UART_Main_setBaudRateDivisor(MSPM0_GNSS_UART, divisor / 64U, divisor % 64U);
    DL_UART_Main_enableFIFOs(MSPM0_GNSS_UART);
    config.direction = DL_UART_MAIN_DIRECTION_TX;
    DL_UART_Main_setClockConfig(UART1, &clock);
    DL_UART_Main_init(UART1, &config);
    DL_UART_Main_setOversampling(UART1, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART1, divisor / 64U, divisor % 64U);
    DL_UART_Main_enableFIFOs(UART1);
    DL_UART_Main_enable(UART1);
    DL_UART_Main_setRXFIFOThreshold(MSPM0_GNSS_UART, DL_UART_MAIN_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART1, DL_UART_MAIN_TX_FIFO_LEVEL_1_4_EMPTY);
    DL_UART_Main_setRXInterruptTimeout(MSPM0_GNSS_UART, 8);
    DL_UART_Main_clearInterruptStatus(UART1, tx_irq);

    // Repeated single transfers from RXDATA into rx_dma. At the end of the buffer the
    // DMA restores its addresses and count and stays enabled, so it runs as a ring.
    const DL_DMA_Config dma = {
        MSPM0_GNSS_DMA_TRIGGER, DL_DMA_TRIGGER_TYPE_EXTERNAL,
        DL_DMA_FULL_CH_REPEAT_SINGLE_TRANSFER_MODE, DL_DMA_NORMAL_MODE,
        DL_DMA_WIDTH_BYTE, DL_DMA_WIDTH_BYTE, DL_DMA_ADDR_UNCHANGED, DL_DMA_ADDR_INCREMENT
    };
    DL_DMA_disableChannel(DMA, MSPM0_GNSS_DMA_CHANNEL);
    DL_DMA_initChannel(DMA, MSPM0_GNSS_DMA_CHANNEL, &dma);
    DL_DMA_setSrcAddr(DMA, MSPM0_GNSS_DMA_CHANNEL, uint32_t(&MSPM0_GNSS_UART->RXDATA));
    DL_DMA_setDestAddr(DMA, MSPM0_GNSS_DMA_CHANNEL, uint32_t(rx_dma));
    DL_DMA_setTransferSize(DMA, MSPM0_GNSS_DMA_CHANNEL, rx_size);
    rx_completed = 0;
    DL_DMA_clearInterruptStatus(DMA, rx_dma_irq);
    NVIC_ClearPendingIRQ(DMA_INT_IRQn);
    DL_DMA_enableInterrupt(DMA, rx_dma_irq);
    NVIC_EnableIRQ(DMA_INT_IRQn);
    DL_DMA_enableChannel(DMA, MSPM0_GNSS_DMA_CHANNEL);
    DL_UART_Main_enableDMAReceiveEvent(MSPM0_GNSS_UART, DL_UART_DMA_INTERRUPT_RX);

    rx_tail = rx_seen = 0;
    last_rx_us = 0;
    DL_UART_Main_enable(MSPM0_GNSS_UART);
    NVIC_SetPriority(MSPM0_GNSS_UART_IRQ, CORTEX_MINIMUM_PRIORITY);
    NVIC_ClearPendingIRQ(MSPM0_GNSS_UART_IRQ);
    NVIC_EnableIRQ(MSPM0_GNSS_UART_IRQ);
    chVTSetI(&service_timer, 1, service, nullptr);
}

void sd_lld_stop(SerialDriver *driver)
{
    if (driver->state == SD_READY) {
        check_uart_overrun();
        chVTResetI(&service_timer);
        NVIC_DisableIRQ(MSPM0_GNSS_UART_IRQ);
        DL_UART_Main_disableInterrupt(UART1, tx_irq);
        DL_UART_Main_disableDMAReceiveEvent(MSPM0_GNSS_UART, DL_UART_DMA_INTERRUPT_RX);
        DL_DMA_disableInterrupt(DMA, rx_dma_irq);
        DL_DMA_disableChannel(DMA, MSPM0_GNSS_DMA_CHANNEL);
        DL_DMA_clearInterruptStatus(DMA, rx_dma_irq);
        DL_UART_Main_disable(UART1);
        DL_UART_Main_disable(MSPM0_GNSS_UART);
    }
}

extern "C" void DMA_IRQHandler()
{
    if (DL_DMA_getRawInterruptStatus(DMA, rx_dma_irq)) {
        DL_DMA_clearInterruptStatus(DMA, rx_dma_irq);
        rx_completed = rx_completed + rx_size;
    }
}

OSAL_IRQ_HANDLER(MSPM0_GNSS_UART_HANDLER)
{
    OSAL_IRQ_PROLOGUE();
    osalSysLockFromISR();
    DL_UART_Main_clearInterruptStatus(UART1, tx_irq);
    transmit(nullptr);
    osalSysUnlockFromISR();
    OSAL_IRQ_EPILOGUE();
}

void mspm0_serial_poll(void)
{
    osalSysLock();
    if (SD1.state == SD_READY) {
        collect(64);
        usb_pump();
    }
    osalSysUnlock();
}

bool mspm0_serial_busy(void)
{
    return DL_UART_Main_isBusy(UART1);
}

uint64_t mspm0_serial_last_rx(void)
{
    return last_rx_us;
}

uint32_t MSPM0::dma_pending_locked()
{
    // Use the same producer sample as last_rx_us, even if DMA has advanced.
    return rx_seen - rx_tail;
}

MSPM0::RxHealth MSPM0::rx_health()
{
    const InterruptLock lock;
    return health;
}

void m9n_report(const char *text, unsigned size);
void m9n_report(const char *text, unsigned size)
{
    osalSysLock();
    if (SD1.state == SD_READY && size+4U <= 1024U-(wr-rd)) {
        usb[wr++ & 1023U] = 255;
        usb[wr++ & 1023U] = 1;
        for (unsigned i = 0; i < size; i++) { usb[wr++ & 1023U] = uint8_t(text[i]); }
        usb[wr++ & 1023U] = 255;
        usb[wr++ & 1023U] = 2;
        usb_pump();
    }
    osalSysUnlock();
}
