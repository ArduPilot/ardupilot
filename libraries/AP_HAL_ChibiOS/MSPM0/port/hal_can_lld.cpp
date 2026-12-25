// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"
#include "NativeHealth.h"
#include "CanPins.h"

CANDriver CAND1;
static MSPM0::CanFailure failure;
MSPM0::CanFailure MSPM0::last_can_failure() { return failure; }
namespace {
constexpr uint32_t tx_fifo_depth = 8;
constexpr uint32_t rx_ring_size = 64;
CANRxFrame rx_ring[rx_ring_size];
uint8_t rx_head, rx_tail;
uint32_t rx_overflow, rx_errors, rx_received;
int tx_index;
constexpr uint32_t rx_depth = 24;
constexpr uint32_t tx_offset = rx_depth * 16;

bool set_mode(uint32_t mode)
{
    DL_MCAN_setOpMode(MSPM0_CAN, mode);
    const uint32_t start = uint32_t(mspm0_time_us() / 1000U);
    while (DL_MCAN_getOpMode(MSPM0_CAN) != mode) {
        if (uint32_t(mspm0_time_us() / 1000U) - start >= 25U) {
            return false;
        }
    }
    return true;
}


bool configure(uint32_t bitrate)
{
    NVIC_DisableIRQ(MSPM0_CAN_IRQ);
    // Active-high CAN_SILENT keeps the transceiver silent during setup.
    DL_GPIO_setPins(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    DL_GPIO_initDigitalOutput(MSPM0_CAN_SILENT_IOMUX);
    DL_GPIO_enableOutput(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    failure = MSPM0::CanFailure::bitrate;
    // Forty quanta per bit with the sample point at 35/40 = 87.5 percent, the
    // location ArduPilot's other CAN drivers target at every bit rate.
    constexpr uint32_t quanta = 40;
    if (bitrate == 0 || bitrate > 1000000U ||
        MSPM0::can_clock_hz % (bitrate * quanta) != 0) {
        return false;
    }
    const uint32_t prescaler = MSPM0::can_clock_hz / (bitrate * quanta);
    if (prescaler > 512U) {
        return false;
    }

    if (!MSPM0::start_can_clock()) {
        failure = MSPM0::CanFailure::clock;
        return false;
    }
    failure = MSPM0::CanFailure::ram;
    DL_MCAN_reset(MSPM0_CAN);
    DL_MCAN_enablePower(MSPM0_CAN);
    delay_cycles(400);
    DL_GPIO_initPeripheralInputFunction(MSPM0_CAN_RX_IOMUX, MSPM0_CAN_RX_FUNCTION);

    const DL_MCAN_ClockConfig clock = {DL_MCAN_FCLK_HFCLK, DL_MCAN_FCLK_DIV_1};
    DL_MCAN_setClockConfig(MSPM0_CAN, &clock);
    // Apply the divider before requesting the module clock.
    DL_MCAN_enableModuleClock(MSPM0_CAN);

    const uint32_t start = uint32_t(mspm0_time_us() / 1000U);
    while (!DL_MCAN_isMemInitDone(MSPM0_CAN)) {
        if (uint32_t(mspm0_time_us() / 1000U) - start >= 50U) {
            return false;
        }
    }

    failure = MSPM0::CanFailure::controller;
    DL_MCAN_BitTimingParams timing {};
    // Register values are one less than the quanta: sync 1 + seg1 34 + seg2 5 = 40.
    // SJW is the full phase segment 2 for oscillator tolerance.
    timing.nomRatePrescalar = prescaler - 1;
    timing.nomTimeSeg1 = 33;
    timing.nomTimeSeg2 = 4;
    timing.nomSynchJumpWidth = 4;
    static_assert(1 + (33 + 1) + (4 + 1) == quanta, "Bit timing does not add up to the quanta per bit");
    timing.dataTimeSeg1 = 4;
    timing.dataTimeSeg2 = 2;
    timing.dataSynchJumpWidth = 2;

    DL_MCAN_InitParams init {};
    DL_MCAN_ConfigParams config {};
    // Release any retained clock-stop request before entering normal mode.
    DL_MCAN_addClockStopRequest(MSPM0_CAN, false);
    config.filterConfig.rrfs = true;
    config.filterConfig.rrfe = true;
    config.filterConfig.anfe = 0;
    config.filterConfig.anfs = 2;

    DL_MCAN_MsgRAMConfigParams ram {};
    ram.rxFIFO0size = rx_depth;
    ram.rxFIFO0ElemSize = DL_MCAN_ELEM_SIZE_8BYTES;
    ram.txStartAddr = tx_offset;
    ram.txBufNum = 0;
    ram.txFIFOSize = tx_fifo_depth;
    ram.txBufMode = 0;
    ram.txBufElemSize = DL_MCAN_ELEM_SIZE_8BYTES;

    if (!set_mode(DL_MCAN_OPERATION_MODE_SW_INIT) ||
        DL_MCAN_init(MSPM0_CAN, &init) != 0 || DL_MCAN_config(MSPM0_CAN, &config) != 0 ||
        DL_MCAN_setBitTime(MSPM0_CAN, &timing) != 0 || DL_MCAN_msgRAMConfig(MSPM0_CAN, &ram) != 0 ||
        !set_mode(DL_MCAN_OPERATION_MODE_NORMAL)) {
        return false;
    }

    rx_head = 0;
    rx_tail = 0;
    for (unsigned i = 0; i < tx_fifo_depth; ++i) {
        DL_MCAN_TXBufTransIntrEnable(MSPM0_CAN, i, true);
    }

    // Route new-message and message-lost events to MSPM0 interrupt line 1.
    DL_MCAN_enableIntr(MSPM0_CAN, DL_MCAN_INTR_SRC_RX_FIFO0_NEW_MSG | DL_MCAN_INTR_SRC_RX_FIFO0_MSG_LOST |
                       DL_MCAN_INTR_SRC_TRANS_COMPLETE, 1U);
    DL_MCAN_selectIntrLine(MSPM0_CAN, DL_MCAN_INTR_MASK_ALL, DL_MCAN_INTR_LINE_NUM_1);
    DL_MCAN_enableIntrLine(MSPM0_CAN, DL_MCAN_INTR_LINE_NUM_1, 1U);
    DL_MCAN_clearInterruptStatus(MSPM0_CAN, DL_MCAN_MSP_INTERRUPT_LINE1);
    DL_MCAN_enableInterrupt(MSPM0_CAN, DL_MCAN_MSP_INTERRUPT_LINE1);
    NVIC_ClearPendingIRQ(MSPM0_CAN_IRQ);


    DL_GPIO_initPeripheralOutputFunction(MSPM0_CAN_TX_IOMUX, MSPM0_CAN_TX_FUNCTION);
    failure = MSPM0::CanFailure::none;
    DL_GPIO_clearPins(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    return true;
}

void drain_rx()
{
    for (;;) {
        DL_MCAN_RxFIFOStatus fifo {};
        fifo.num = DL_MCAN_RX_FIFO_NUM_0;
        DL_MCAN_getRxFIFOStatus(MSPM0_CAN, &fifo);
        if (fifo.fillLvl == 0) {
            return;
        }

        DL_MCAN_RxBufElement message;
        DL_MCAN_readMsgRam(MSPM0_CAN, DL_MCAN_MEM_TYPE_FIFO, 0, fifo.num, &message);
        DL_MCAN_writeRxFIFOAck(MSPM0_CAN, fifo.num, fifo.getIdx);
        if (!message.xtd || message.rtr || message.fdf || message.dlc > 8U) {
            ++rx_errors;
            continue;
        }
        if (uint8_t(rx_head - rx_tail) >= rx_ring_size) {
            ++rx_overflow;
            continue;
        }
        CANRxFrame &frame = rx_ring[rx_head & (rx_ring_size - 1)];
        frame.EID = message.id;
        frame.IDE = 1;
        frame.RTR = 0;
        frame.DLC = message.dlc;
        memcpy(frame.data8, message.data, message.dlc);
        frame.timestamp_us = mspm0_time_us();
        frame.TIME = uint16_t(frame.timestamp_us);
        ++rx_head;
        ++rx_received;
    }
}
}

void can_lld_init(void)
{
    canObjectInit(&CAND1);
}

msg_t can_lld_start(CANDriver *driver)
{
    osalSysUnlock();
    const bool ok = configure(driver->config->bitrate);
    osalSysLock();
    if (!ok) {
        mspm0_can_pins_quiet();
        return MSG_RESET;
    }
    NVIC_SetPriority(MSPM0_CAN_IRQ, CORTEX_MINIMUM_PRIORITY);
    NVIC_EnableIRQ(MSPM0_CAN_IRQ);
    return MSG_OK;
}

void can_lld_stop(CANDriver *driver)
{
    NVIC_DisableIRQ(MSPM0_CAN_IRQ);
    DL_GPIO_setPins(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    if (driver->state == CAN_READY) {
        DL_MCAN_setOpMode(MSPM0_CAN, DL_MCAN_OPERATION_MODE_SW_INIT);
    }
}

bool can_lld_is_tx_empty(CANDriver *, canmbx_t)
{
    DL_MCAN_TxFIFOStatus fifo {};
    DL_MCAN_getTxFIFOQueStatus(MSPM0_CAN, &fifo);
    return !fifo.fifoFull && fifo.putIdx < tx_fifo_depth;
}

void can_lld_transmit(CANDriver *, canmbx_t, const CANTxFrame *frame)
{
    tx_index = -1;
    if (frame->DLC > 8 || !frame->IDE || frame->RTR) {
        return;
    }
    DL_MCAN_TxFIFOStatus fifo {};
    DL_MCAN_getTxFIFOQueStatus(MSPM0_CAN, &fifo);
    if (fifo.fifoFull || fifo.putIdx >= tx_fifo_depth) {
        return;
    }
    DL_MCAN_TxBufElement message {};
    message.id = frame->EID;
    message.xtd = 1;
    message.dlc = frame->DLC;
    memcpy(message.data, frame->data8, frame->DLC);
    DL_MCAN_writeMsgRam(MSPM0_CAN, DL_MCAN_MEM_TYPE_BUF, fifo.putIdx, &message);
    if (DL_MCAN_TXBufAddReq(MSPM0_CAN, fifo.putIdx) == 0) {
        tx_index = fifo.putIdx;
    }
}

bool can_lld_is_rx_nonempty(CANDriver *, canmbx_t) { return rx_tail != rx_head; }

void can_lld_receive(CANDriver *, canmbx_t, CANRxFrame *frame)
{
    *frame = rx_ring[rx_tail++ & (rx_ring_size - 1)];
}

void can_lld_abort(CANDriver *, canmbx_t)
{
    for (unsigned i = 0; i < tx_fifo_depth; i++) {
        mspm0_can_cancel(i);
    }
}

bool mspm0_can_busoff(void)
{
    DL_MCAN_ProtocolStatus status {};
    DL_MCAN_getProtocolStatus(MSPM0_CAN, &status);
    return status.busOffStatus;
}

void mspm0_can_recover(void) { DL_MCAN_setOpMode(MSPM0_CAN, DL_MCAN_OPERATION_MODE_NORMAL); }
void mspm0_can_cancel(unsigned i) { DL_MCAN_txBufCancellationReq(MSPM0_CAN, i); }
uint32_t mspm0_can_pending(void) { return DL_MCAN_getTxBufReqPend(MSPM0_CAN); }
uint32_t mspm0_can_sent(void) { return DL_MCAN_getTxBufTransmissionStatus(MSPM0_CAN); }
int mspm0_can_tx_index(void) { return tx_index; }
uint32_t mspm0_can_overflows(void) { return rx_overflow; }
uint32_t mspm0_can_errors(void) { return rx_errors; }
uint32_t mspm0_can_received(void) { return rx_received; }

OSAL_IRQ_HANDLER(MSPM0_CAN_HANDLER)
{
    OSAL_IRQ_PROLOGUE();
    if (DL_MCAN_getPendingInterrupt(MSPM0_CAN) == DL_MCAN_IIDX_LINE1) {
        const uint32_t status = DL_MCAN_getIntrStatus(MSPM0_CAN);
        DL_MCAN_clearIntrStatus(MSPM0_CAN, status, DL_MCAN_INTR_SRC_MCAN_LINE_1);
        if (status & DL_MCAN_INTR_SRC_RX_FIFO0_MSG_LOST) {
            ++rx_overflow;
        }
        const uint32_t before = rx_received;
        const uint32_t lost = rx_overflow;
        if (status & (DL_MCAN_INTR_SRC_RX_FIFO0_NEW_MSG | DL_MCAN_INTR_SRC_RX_FIFO0_MSG_LOST)) {
            drain_rx();
        }
        if (rx_received != before) {
            _can_rx_full_isr(&CAND1, 1U);
        }
        if (status & DL_MCAN_INTR_SRC_TRANS_COMPLETE) {
            _can_tx_empty_isr(&CAND1, 1U);
        }
        if (lost != rx_overflow || (status & DL_MCAN_INTR_SRC_RX_FIFO0_MSG_LOST)) {
            _can_error_isr(&CAND1, CAN_OVERFLOW_ERROR);
        }
    }
    OSAL_IRQ_EPILOGUE();
}

unsigned m9n_can_state();
unsigned m9n_can_state()
{
    if (CAND1.state != CAN_READY) { return 0xffffU; }
    const unsigned c = MSPM0_CAN->MCANSS.MCAN.MCAN_CCCR;
    if (c & MCAN_CCCR_CSR_MASK) {
        DL_MCAN_addClockStopRequest(MSPM0_CAN, false);
        DL_MCAN_setOpMode(MSPM0_CAN, DL_MCAN_OPERATION_MODE_NORMAL);
    }
    return c;
}
