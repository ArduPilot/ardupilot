// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"
namespace {

constexpr uint32_t tx_done = DL_I2C_INTERRUPT_CONTROLLER_TX_DONE;
constexpr uint32_t rx_done = DL_I2C_INTERRUPT_CONTROLLER_RX_DONE;
constexpr uint32_t errors = DL_I2C_INTERRUPT_CONTROLLER_NACK |
                            DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST;

bool fault()
{
    return DL_I2C_getRawInterruptStatus(MSPM0_COMPASS_I2C, errors) != 0 ||
           (DL_I2C_getControllerStatus(MSPM0_COMPASS_I2C) & DL_I2C_CONTROLLER_STATUS_ERROR) != 0;
}

bool wait_bus_released(uint32_t start, uint32_t timeout)
{
    while (DL_I2C_getControllerStatus(MSPM0_COMPASS_I2C) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS) {
        if (uint32_t(mspm0_time_us()) - start >= timeout) {
            return false;
        }
    }
    return true;
}

}

I2CDriver I2CD2;

void i2c_lld_init(void)
{
    i2cObjectInit(&I2CD2);
}

void i2c_lld_start(I2CDriver *driver)
{
    const uint32_t speed_hz = driver->config->speed_hz;
    DL_GPIO_initPeripheralInputFunction(MSPM0_COMPASS_SDA_IOMUX, MSPM0_COMPASS_SDA_FUNCTION);
    DL_GPIO_initPeripheralInputFunction(MSPM0_COMPASS_SCL_IOMUX, MSPM0_COMPASS_SCL_FUNCTION);
    DL_GPIO_enableHiZ(MSPM0_COMPASS_SDA_IOMUX);
    DL_GPIO_enableHiZ(MSPM0_COMPASS_SCL_IOMUX);
    DL_I2C_reset(MSPM0_COMPASS_I2C);
    DL_I2C_enablePower(MSPM0_COMPASS_I2C);
    delay_cycles(32);
    DL_I2C_ClockConfig clock = {DL_I2C_CLOCK_BUSCLK, DL_I2C_CLOCK_DIVIDE_1};
    DL_I2C_setClockConfig(MSPM0_COMPASS_I2C, &clock);
    // Fast-mode I2C requires 50 ns spike suppression on SDA and SCL.
    DL_I2C_setAnalogGlitchFilterPulseWidth(MSPM0_COMPASS_I2C, DL_I2C_ANALOG_GLITCH_FILTER_WIDTH_50NS);
    DL_I2C_enableAnalogGlitchFilter(MSPM0_COMPASS_I2C);
    DL_I2C_resetControllerTransfer(MSPM0_COMPASS_I2C);
    DL_I2C_setTimerPeriod(MSPM0_COMPASS_I2C, mspm0_core_clock_hz / (speed_hz * 10U) - 1U);
    DL_I2C_enableControllerClockStretching(MSPM0_COMPASS_I2C);
    DL_I2C_enableController(MSPM0_COMPASS_I2C);
}

void i2c_lld_stop(I2CDriver *driver)
{
    if (driver->state != I2C_STOP) {
        DL_I2C_disableController(MSPM0_COMPASS_I2C);
        DL_I2C_resetControllerTransfer(MSPM0_COMPASS_I2C);
    }
}

static bool transfer(uint8_t address, const uint8_t *src, uint32_t src_len,
                            uint8_t *dst, uint32_t dst_len, bool split, uint32_t timeout_us)
{
    const uint32_t start = uint32_t(mspm0_time_us());
    if (!wait_bus_released(start, timeout_us)) {
        return false;
    }
    DL_I2C_clearInterruptStatus(MSPM0_COMPASS_I2C, tx_done | rx_done | errors);
    if (src_len != 0) {
        uint32_t sent = 0;
        while (sent < src_len && !DL_I2C_isControllerTXFIFOFull(MSPM0_COMPASS_I2C)) {
            DL_I2C_transmitControllerData(MSPM0_COMPASS_I2C, src[sent++]);
        }
        const auto stop = dst_len == 0 || split ? DL_I2C_CONTROLLER_STOP_ENABLE :
                                                 DL_I2C_CONTROLLER_STOP_DISABLE;
        DL_I2C_startControllerTransferAdvanced(MSPM0_COMPASS_I2C, address, DL_I2C_CONTROLLER_DIRECTION_TX,
                                               src_len, DL_I2C_CONTROLLER_START_ENABLE,
                                               stop, DL_I2C_CONTROLLER_ACK_DISABLE);
        while (!DL_I2C_getRawInterruptStatus(MSPM0_COMPASS_I2C, tx_done)) {
            if (fault() || uint32_t(mspm0_time_us()) - start >= timeout_us) {
                return false;
            }
            if (sent < src_len && !DL_I2C_isControllerTXFIFOFull(MSPM0_COMPASS_I2C)) {
                DL_I2C_transmitControllerData(MSPM0_COMPASS_I2C, src[sent++]);
            }
        }
        if (sent != src_len || fault() ||
            (stop == DL_I2C_CONTROLLER_STOP_ENABLE && !wait_bus_released(start, timeout_us))) {
            return false;
        }
    }
    if (dst_len != 0) {
        DL_I2C_startControllerTransfer(MSPM0_COMPASS_I2C, address, DL_I2C_CONTROLLER_DIRECTION_RX, dst_len);
        uint32_t received = 0;
        while (received < dst_len) {
            if (fault() || uint32_t(mspm0_time_us()) - start >= timeout_us) {
                return false;
            }
            if (!DL_I2C_isControllerRXFIFOEmpty(MSPM0_COMPASS_I2C)) {
                dst[received++] = DL_I2C_receiveControllerData(MSPM0_COMPASS_I2C);
            }
        }
        while (!DL_I2C_getRawInterruptStatus(MSPM0_COMPASS_I2C, rx_done)) {
            if (fault() || uint32_t(mspm0_time_us()) - start >= timeout_us) {
                return false;
            }
        }
    }
    return !fault() && wait_bus_released(start, timeout_us);
}


msg_t i2c_lld_master_transmit_timeout(I2CDriver *driver, i2caddr_t addr, const uint8_t *tx,
                                      size_t ntx, uint8_t *rx, size_t nrx, sysinterval_t timeout)
{
    if (addr > 127 || ntx > 4095 || nrx > 4095) {
        driver->errors = I2C_BUS_ERROR;
        return MSG_RESET;
    }
    const I2CConfig &cfg = *driver->config;
    static_assert(OSAL_ST_FREQUENCY == 1000, "I2C timeout tick units");
    const uint32_t budget = timeout < 1000000U && timeout * 1000U < cfg.timeout_us ?
                            timeout * 1000U : cfg.timeout_us;
    // The portable layer calls with the kernel locked. Keep CAN and DMA live.
    osalSysUnlock();
    const bool ok = transfer(addr, tx, ntx, rx, nrx, cfg.split, budget);
    const uint32_t status = DL_I2C_getRawInterruptStatus(MSPM0_COMPASS_I2C, errors);
    osalSysLock();
    if (ok) {
        return MSG_OK;
    }
    if (status & DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST) {
        driver->errors = I2C_ARBITRATION_LOST;
    } else if (status & DL_I2C_INTERRUPT_CONTROLLER_NACK) {
        driver->errors = I2C_ACK_FAILURE;
    } else {
        driver->errors = I2C_TIMEOUT;
        return MSG_TIMEOUT;
    }
    return MSG_RESET;
}

msg_t i2c_lld_master_receive_timeout(I2CDriver *driver, i2caddr_t addr,
                                     uint8_t *rx, size_t n, sysinterval_t timeout)
{
    return i2c_lld_master_transmit_timeout(driver, addr, nullptr, 0, rx, n, timeout);
}
