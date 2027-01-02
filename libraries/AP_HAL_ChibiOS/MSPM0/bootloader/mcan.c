// SPDX-License-Identifier: GPL-3.0-or-later

// Polled MCAN driver for the bootloader at 1 Mbit/s, Classic CAN, extended IDs.
// Same bit timing and message RAM layout as the application's CANIface.

#include <ti/driverlib/driverlib.h>
#include <string.h>
#include "mcan.h"

#define RX_DEPTH      24U
#define TX_OFFSET     (RX_DEPTH * 16U)
#define TX_FIFO_DEPTH 8U
#define CAN_CLOCK_HZ  40000000U
#define BITRATE       1000000U
#define QUANTA        40U

static bool wait_mode(uint32_t mode, uint32_t (*millis)(void))
{
    DL_MCAN_setOpMode(MSPM0_CAN, mode);
    const uint32_t start = millis();
    while (DL_MCAN_getOpMode(MSPM0_CAN) != mode) {
        if (millis() - start >= 25U) {
            return false;
        }
    }
    return true;
}

bool bl_mcan_init(uint32_t (*millis)(void))
{
    // 40 MHz HFXT clocks MCAN. MCLK stays on SYSOSC in the bootloader.
    if (!(DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD)) {
        DL_GPIO_initPeripheralAnalogFunction(IOMUX_PINCM10);
        DL_GPIO_initPeripheralAnalogFunction(IOMUX_PINCM11);
        DL_SYSCTL_setHFCLKSourceHFXTParams(DL_SYSCTL_HFXT_RANGE_32_48_MHZ, 10, false);
        DL_SYSCTL_enableHFCLKStartupMonitor();
    }
    uint32_t start = millis();
    while (!(DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD)) {
        if (millis() - start >= 100U) {
            return false;
        }
    }

    DL_MCAN_reset(MSPM0_CAN);
    DL_MCAN_enablePower(MSPM0_CAN);
    delay_cycles(400);
    DL_GPIO_initPeripheralInputFunction(MSPM0_CAN_RX_IOMUX, MSPM0_CAN_RX_FUNCTION);

    const DL_MCAN_ClockConfig clock = {DL_MCAN_FCLK_HFCLK, DL_MCAN_FCLK_DIV_1};
    DL_MCAN_setClockConfig(MSPM0_CAN, &clock);
    // Apply the divider before requesting the module clock.
    DL_MCAN_enableModuleClock(MSPM0_CAN);
    start = millis();
    while (!DL_MCAN_isMemInitDone(MSPM0_CAN)) {
        if (millis() - start >= 50U) {
            return false;
        }
    }

    // 1 + 34 + 5 = 40 quanta, sample point 35/40 = 87.5 percent.
    DL_MCAN_BitTimingParams timing;
    memset(&timing, 0, sizeof(timing));
    timing.nomRatePrescalar = CAN_CLOCK_HZ / (BITRATE * QUANTA) - 1U;
    timing.nomTimeSeg1 = 33;
    timing.nomTimeSeg2 = 4;
    timing.nomSynchJumpWidth = 4;
    timing.dataTimeSeg1 = 4;
    timing.dataTimeSeg2 = 2;
    timing.dataSynchJumpWidth = 2;

    DL_MCAN_InitParams init;
    DL_MCAN_ConfigParams config;
    DL_MCAN_MsgRAMConfigParams ram;
    memset(&init, 0, sizeof(init));
    memset(&config, 0, sizeof(config));
    memset(&ram, 0, sizeof(ram));
    // Release any retained clock-stop request before entering normal mode.
    DL_MCAN_addClockStopRequest(MSPM0_CAN, false);
    config.filterConfig.rrfs = true;
    config.filterConfig.rrfe = true;
    config.filterConfig.anfe = 0;
    config.filterConfig.anfs = 2;
    ram.rxFIFO0size = RX_DEPTH;
    ram.rxFIFO0ElemSize = DL_MCAN_ELEM_SIZE_8BYTES;
    ram.txStartAddr = TX_OFFSET;
    ram.txBufNum = 0;
    ram.txFIFOSize = TX_FIFO_DEPTH;
    ram.txBufMode = 0;
    ram.txBufElemSize = DL_MCAN_ELEM_SIZE_8BYTES;

    if (!wait_mode(DL_MCAN_OPERATION_MODE_SW_INIT, millis) ||
        DL_MCAN_init(MSPM0_CAN, &init) != 0 || DL_MCAN_config(MSPM0_CAN, &config) != 0 ||
        DL_MCAN_setBitTime(MSPM0_CAN, &timing) != 0 || DL_MCAN_msgRAMConfig(MSPM0_CAN, &ram) != 0 ||
        !wait_mode(DL_MCAN_OPERATION_MODE_NORMAL, millis)) {
        return false;
    }

    // Take CANTX from the quiet GPIO state, then enable the transceiver.
    DL_GPIO_initPeripheralOutputFunction(MSPM0_CAN_TX_IOMUX, MSPM0_CAN_TX_FUNCTION);
    DL_GPIO_clearPins(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    return true;
}

void bl_mcan_recover(void)
{
    DL_MCAN_ProtocolStatus status;
    DL_MCAN_getProtocolStatus(MSPM0_CAN, &status);
    if (status.busOffStatus) {
        DL_MCAN_setOpMode(MSPM0_CAN, DL_MCAN_OPERATION_MODE_NORMAL);
    }
}

bool bl_can_send(const CanardCANFrame *frame)
{
    DL_MCAN_TxFIFOStatus fifo;
    memset(&fifo, 0, sizeof(fifo));
    DL_MCAN_getTxFIFOQueStatus(MSPM0_CAN, &fifo);
    if (fifo.fifoFull || fifo.putIdx >= TX_FIFO_DEPTH || frame->data_len > 8U) {
        return false;
    }
    DL_MCAN_TxBufElement message;
    memset(&message, 0, sizeof(message));
    message.id = frame->id & CANARD_CAN_EXT_ID_MASK;
    message.xtd = 1;
    message.dlc = frame->data_len;
    memcpy(message.data, frame->data, frame->data_len);
    DL_MCAN_writeMsgRam(MSPM0_CAN, DL_MCAN_MEM_TYPE_BUF, fifo.putIdx, &message);
    return DL_MCAN_TXBufAddReq(MSPM0_CAN, fifo.putIdx) == 0;
}

bool bl_can_receive(CanardCANFrame *frame)
{
    for (;;) {
        DL_MCAN_RxFIFOStatus fifo;
        memset(&fifo, 0, sizeof(fifo));
        fifo.num = DL_MCAN_RX_FIFO_NUM_0;
        DL_MCAN_getRxFIFOStatus(MSPM0_CAN, &fifo);
        if (fifo.fillLvl == 0) {
            return false;
        }
        DL_MCAN_RxBufElement message;
        DL_MCAN_readMsgRam(MSPM0_CAN, DL_MCAN_MEM_TYPE_FIFO, 0, fifo.num, &message);
        DL_MCAN_writeRxFIFOAck(MSPM0_CAN, fifo.num, fifo.getIdx);
        if (!message.xtd || message.rtr || message.fdf || message.dlc > 8U) {
            continue;
        }
        memset(frame, 0, sizeof(*frame));
        frame->id = (message.id & CANARD_CAN_EXT_ID_MASK) | CANARD_CAN_FRAME_EFF;
        frame->data_len = (uint8_t)message.dlc;
        memcpy(frame->data, message.data, message.dlc);
        return true;
    }
}
