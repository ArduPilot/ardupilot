/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "hal.h"
#include "usbcfg.h"
#include "stm32_util.h"
#include "watchdog.h"
#include "board.h"
#include "hrt.h"

#if defined(RP2350)

/*
 * RP2350 reset-cause breadcrumb register used for live SWD diagnosis.
 * SCRATCH[0] and SCRATCH[1] are used by fastboot/bootloader handoff,
 * SCRATCH[6] is used by watchdog-reason detection, so use SCRATCH[7].
 */

static volatile uint8_t etype = 0;
static volatile uint8_t e_number = 0;

/*
 * Override ChibiOS weak _unhandled_exception for RP2350.
 * Persist useful breadcrumbs, then force a clean system reset so we recover
 * instead of getting wedged in an infinite fault loop. SCRATCH[0] and
 * SCRATCH[6] are left alone, so the next boot treats this as a watchdog
 * reset: the bootloader does not wait and the app restores its saved state.
 */
void __attribute__((noreturn)) _unhandled_exception(void)
{
    WATCHDOG->SCRATCH[2] = e_number = (__get_xPSR() & 0x1FFU) - 16U;
    WATCHDOG->SCRATCH[3] = etype = SCB->ICSR;
    WATCHDOG->SCRATCH[4] = NVIC->ISPR[0];
    WATCHDOG->SCRATCH[5] = NVIC->ISPR[1];
    WATCHDOG->SCRATCH[RP2350_RESET_DIAG_SCRATCH_IDX] = RP2350_RESET_DIAG_UNHANDLED_EXCEPTION;
    __DSB();
    __ISB();

    NVIC_SystemReset();
    while (1) {}
}

#if RP_I2C_USE_I2C1 == FALSE
/* Disable and clear I2C1 IRQ when that peripheral is not used. */
OSAL_IRQ_HANDLER(VectorD4) {
    OSAL_IRQ_PROLOGUE();
    nvicDisableVector(37U);
    nvicClearPending(37U);
    OSAL_IRQ_EPILOGUE();
}
#endif  // RP_I2C_USE_I2C1 == FALSE

/* Disable all interrupts and alarms for the selected RP2350 timer block. */
static void turn_off_timer(int timerid)
{
    switch (timerid) {
    case 0:
        TIMER0->INTE = 0U;
        TIMER0->INTR = 0xFU;
        TIMER0->ARMED = 0xFU;
        break;
    case 1:
        TIMER1->INTE = 0U;
        TIMER1->INTR = 0xFU;
        TIMER1->ARMED = 0xFU;
        break;
    default:
        break;
    }
}

/*
 * During RP2350 core1 launch, ROM can transiently assert IRQs that we do not
 * use on these targets. Provide explicit no-op handlers so they are disabled
 * and cleared instead of dropping into the weak unhandled-exception path.
 */
/* Handle TIMER1 IRQ0 by silencing timer1 and masking the vector. */
OSAL_IRQ_HANDLER(Vector50) {
    OSAL_IRQ_PROLOGUE();     turn_off_timer(1);     __DSB();     nvicClearPending(4U);     nvicDisableVector(4U);     OSAL_IRQ_EPILOGUE(); }
/* Handle TIMER1 IRQ1 by silencing timer1 and masking the vector. */
OSAL_IRQ_HANDLER(Vector54) {
         OSAL_IRQ_PROLOGUE();     turn_off_timer(1);     __DSB();     nvicClearPending(5U);     nvicDisableVector(5U);     OSAL_IRQ_EPILOGUE(); }
/* Handle TIMER1 IRQ2 by silencing timer1 and masking the vector. */
OSAL_IRQ_HANDLER(Vector58) {
         OSAL_IRQ_PROLOGUE();     turn_off_timer(1);     __DSB();     nvicClearPending(6U);     nvicDisableVector(6U);     OSAL_IRQ_EPILOGUE(); }
/* Handle TIMER1 IRQ3 by silencing timer1 and masking the vector. */
OSAL_IRQ_HANDLER(Vector5C) {
         OSAL_IRQ_PROLOGUE();     turn_off_timer(1);     __DSB();     nvicClearPending(7U);     nvicDisableVector(7U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear PWM IRQ wrap channel 1. */
OSAL_IRQ_HANDLER(Vector64) {
         OSAL_IRQ_PROLOGUE();     nvicDisableVector(9U);     nvicClearPending(9U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear DMA IRQ channel 2. */
OSAL_IRQ_HANDLER(Vector70) {
         OSAL_IRQ_PROLOGUE();     nvicDisableVector(12U);     nvicClearPending(12U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear DMA IRQ channel 3. */
OSAL_IRQ_HANDLER(Vector74) {
         OSAL_IRQ_PROLOGUE();     nvicDisableVector(13U);     nvicClearPending(13U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear PIO2 IRQ0. */
OSAL_IRQ_HANDLER(Vector8C) {
         OSAL_IRQ_PROLOGUE();     nvicDisableVector(19U);     nvicClearPending(19U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear PIO2 IRQ1. */
OSAL_IRQ_HANDLER(Vector90) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(20U);     nvicClearPending(20U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear IO IRQ BANK0 non-secure line. */
OSAL_IRQ_HANDLER(Vector98) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(22U);     nvicClearPending(22U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear QSPI IO IRQ. */
OSAL_IRQ_HANDLER(Vector9C) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(23U);     nvicClearPending(23U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear QSPI IO IRQ non-secure line. */
OSAL_IRQ_HANDLER(VectorA0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(24U);     nvicClearPending(24U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SIO FIFO IRQ -- only when not using the SMP port.
 * port_rp2.mk/chcoresmp.c owns VectorA4 when CH_CFG_SMP_MODE == TRUE. */
#if CH_CFG_SMP_MODE == FALSE
OSAL_IRQ_HANDLER(VectorA4) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(25U);     nvicClearPending(25U);     OSAL_IRQ_EPILOGUE(); }
#endif  // CH_CFG_SMP_MODE == FALSE
#if !defined(RP_CORE1_START) || RP_CORE1_START != TRUE
/* Disable and clear SIO bell IRQ. */
OSAL_IRQ_HANDLER(VectorA8) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(26U);     nvicClearPending(26U);     OSAL_IRQ_EPILOGUE(); }
#endif  // !defined(RP_CORE1_START) || RP_CORE1_START != TRUE
/* Disable and clear SIO FIFO non-secure IRQ. */
OSAL_IRQ_HANDLER(VectorAC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(27U);     nvicClearPending(27U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SIO bell non-secure IRQ. */
OSAL_IRQ_HANDLER(VectorB0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(28U);     nvicClearPending(28U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SIO mtime compare IRQ. */
OSAL_IRQ_HANDLER(VectorB4) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(29U);     nvicClearPending(29U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear clocks IRQ. */
OSAL_IRQ_HANDLER(VectorB8) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(30U);     nvicClearPending(30U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SPI0 IRQ. */
OSAL_IRQ_HANDLER(VectorBC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(31U);     nvicClearPending(31U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SPI1 IRQ. */
OSAL_IRQ_HANDLER(VectorC0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(32U);     nvicClearPending(32U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear ADC FIFO IRQ. */
OSAL_IRQ_HANDLER(VectorCC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(35U);     nvicClearPending(35U);     OSAL_IRQ_EPILOGUE(); }
#if RP_I2C_USE_I2C0 == FALSE
/* Disable and clear I2C0 IRQ when that peripheral is not used. */
OSAL_IRQ_HANDLER(VectorD0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(36U);     nvicClearPending(36U);     OSAL_IRQ_EPILOGUE(); }
#endif  // RP_I2C_USE_I2C0 == FALSE
/* Disable and clear OTP controller IRQ. */
OSAL_IRQ_HANDLER(VectorD8) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(38U);     nvicClearPending(38U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear TRNG IRQ. */
OSAL_IRQ_HANDLER(VectorDC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(39U);     nvicClearPending(39U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear processor 0 CTI IRQ. */
OSAL_IRQ_HANDLER(VectorE0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(40U);     nvicClearPending(40U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear processor 1 CTI IRQ. */
OSAL_IRQ_HANDLER(VectorE4) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(41U);     nvicClearPending(41U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear SYS PLL IRQ. */
OSAL_IRQ_HANDLER(VectorE8) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(42U);     nvicClearPending(42U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear USB PLL IRQ. */
OSAL_IRQ_HANDLER(VectorEC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(43U);     nvicClearPending(43U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear power manager power IRQ. */
OSAL_IRQ_HANDLER(VectorF0) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(44U);     nvicClearPending(44U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear power manager timer IRQ. */
OSAL_IRQ_HANDLER(VectorF4) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(45U);     nvicClearPending(45U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 0. */
OSAL_IRQ_HANDLER(VectorF8) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(46U);     nvicClearPending(46U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 1. */
OSAL_IRQ_HANDLER(VectorFC) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(47U);     nvicClearPending(47U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 2. */
OSAL_IRQ_HANDLER(Vector100) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(48U);     nvicClearPending(48U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 3. */
OSAL_IRQ_HANDLER(Vector104) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(49U);     nvicClearPending(49U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 4. */
OSAL_IRQ_HANDLER(Vector108) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(50U);     nvicClearPending(50U);     OSAL_IRQ_EPILOGUE(); }
/* Disable and clear spare IRQ 5. */
OSAL_IRQ_HANDLER(Vector10C) {
    OSAL_IRQ_PROLOGUE();     nvicDisableVector(51U);     nvicClearPending(51U);     OSAL_IRQ_EPILOGUE(); }

#define RP2350_RAMFUNC __attribute__((noinline, section(".ramtext")))

/*
 * After SWD flashing + SYSRESETREQ, RP2350 can keep stale XIP cache lines.
 * Invalidate from RAM before installing copied vectors so IRQ dispatch uses
 * freshly programmed flash contents.
 */
static RP2350_RAMFUNC void rp2350_invalidate_xip_cache(void)
{
    volatile uint8_t *maint = (volatile uint8_t *)0x18000000U;
    volatile uint32_t *xip = (volatile uint32_t *)0x400C8000U;

    for (uint32_t offset = 0U; offset < (16U * 1024U); offset += 8U) {
        maint[offset] = 0U;
    }

    __DSB();
    __ISB();
    xip[0] = (1U << 0) | (1U << 1);
}

/*
 * Read and clear the XIP cache hit/access counters (RP2350 datasheet 12.3.8).
 * CTR_HIT (0x0C) counts cache hits, CTR_ACC (0x10) counts accesses; writing
 * any value clears a counter. Both are cleared here so each call returns the
 * counts accumulated since the previous call, giving a windowed hit rate when
 * polled at a fixed interval (see rp2350_perf_report()).
 */
void rp2350_xip_cache_stats(uint32_t *hit, uint32_t *acc)
{
    volatile uint32_t *xip = (volatile uint32_t *)0x400C8000U;
    if (hit != NULL) {
        *hit = xip[3];
    }
    if (acc != NULL) {
        *acc = xip[4];
    }
    xip[3] = 0U;
    xip[4] = 0U;
}

/* Configure RP2350 pin mux and default output states from HAL defines. */
void pico2_gpio_init(void)
{
#if defined(HAL_PWM_GPIO_LINES)
    ioline_t lines[] = {HAL_PWM_GPIO_LINES};
    for (unsigned i = 0; i < sizeof(lines)/sizeof(lines[0]); i++) {
        palSetLineMode(lines[i], PAL_MODE_ALTERNATE_PWM);
    }
#endif  // defined(HAL_PWM_GPIO_LINES)

#if defined(HAL_PWM_ALARM_GPIO_LINE)
    palSetLineMode(HAL_PWM_ALARM_GPIO_LINE, PAL_MODE_ALTERNATE_PWM);
#endif  // defined(HAL_PWM_ALARM_GPIO_LINE)

#if defined(HAL_GPIO_INIT_LEVELS)
    /*
      Apply the hwdef OUTPUT HIGH/LOW level before enabling the driver, so the
      pad never briefly drives the wrong way. Writing SIO GPIO_OUT is valid
      before FUNCSEL selects SIO; it only takes effect once the mode is set
      below. Same ordering as the chip selects further down.
     */
    typedef struct {
        ioline_t pal_line;
        uint8_t level;
    } rp_gpio_level_t;
    const rp_gpio_level_t gpio_levels[] = HAL_GPIO_INIT_LEVELS;
    for (unsigned i = 0; i < sizeof(gpio_levels) / sizeof(gpio_levels[0]); i++) {
        if (gpio_levels[i].level != 0U) {
            palSetLine(gpio_levels[i].pal_line);
        } else {
            palClearLine(gpio_levels[i].pal_line);
        }
    }
#endif  // defined(HAL_GPIO_INIT_LEVELS)

#if defined(HAL_GPIO_PINS)
    typedef struct {
        uint8_t pin_num;
        bool enabled;
        uint8_t pwm_num;
        ioline_t pal_line;
    } rp_gpio_entry_t;
    const rp_gpio_entry_t gpio_lines[] = HAL_GPIO_PINS;
    for (unsigned i = 0; i < sizeof(gpio_lines) / sizeof(gpio_lines[0]); i++) {
        if (!gpio_lines[i].enabled || gpio_lines[i].pwm_num != 0U) {
            continue;
        }
#if defined(HAL_PWM_ALARM) && defined(HAL_BUZZER_PIN)
        if (gpio_lines[i].pin_num == HAL_BUZZER_PIN) {
            continue;
        }
#endif  // defined(HAL_PWM_ALARM) && defined(HAL_BUZZER_PIN)
        palSetLineMode(gpio_lines[i].pal_line, PAL_MODE_OUTPUT_PUSHPULL);
    }
#endif  // defined(HAL_GPIO_PINS)

#if defined(HAL_GPIO_PIN_SPI0_SCK)
    palSetLineMode(HAL_GPIO_PIN_SPI0_SCK, PAL_MODE_ALTERNATE_SPI);
    palSetLineMode(HAL_GPIO_PIN_SPI0_RX,  PAL_MODE_ALTERNATE_SPI | PAL_RP_PAD_PUE);
    palSetLineMode(HAL_GPIO_PIN_SPI0_TX,  PAL_MODE_ALTERNATE_SPI);
#endif  // defined(HAL_GPIO_PIN_SPI0_SCK)
#if defined(HAL_GPIO_PIN_SPI1_SCK)
    palSetLineMode(HAL_GPIO_PIN_SPI1_SCK,  PAL_MODE_ALTERNATE_SPI);
    palSetLineMode(HAL_GPIO_PIN_SPI1_MISO, PAL_MODE_ALTERNATE_SPI | PAL_RP_PAD_PUE);
    palSetLineMode(HAL_GPIO_PIN_SPI1_MOSI, PAL_MODE_ALTERNATE_SPI);
#endif  // defined(HAL_GPIO_PIN_SPI1_SCK)

#if defined(HAL_GPIO_PIN_I2C0_SCL)
    palSetLineMode(HAL_GPIO_PIN_I2C0_SCL, PAL_MODE_ALTERNATE_I2C);
    palSetLineMode(HAL_GPIO_PIN_I2C0_SDA, PAL_MODE_ALTERNATE_I2C);
#endif  // defined(HAL_GPIO_PIN_I2C0_SCL)
#if defined(HAL_GPIO_PIN_I2C1_SCL)
    palSetLineMode(HAL_GPIO_PIN_I2C1_SCL, PAL_MODE_ALTERNATE_I2C);
    palSetLineMode(HAL_GPIO_PIN_I2C1_SDA, PAL_MODE_ALTERNATE_I2C);
#endif  // defined(HAL_GPIO_PIN_I2C1_SCL)

#if defined(HAL_GPIO_PIN_MAG_CS)
    palSetLine(HAL_GPIO_PIN_MAG_CS);
    palSetLineMode(HAL_GPIO_PIN_MAG_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_MAG_CS)
#if defined(HAL_GPIO_PIN_MPU_CS)
    palSetLine(HAL_GPIO_PIN_MPU_CS);
    palSetLineMode(HAL_GPIO_PIN_MPU_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_MPU_CS)
#if defined(HAL_GPIO_PIN_ICM42688_CS)
    palSetLine(HAL_GPIO_PIN_ICM42688_CS);
    palSetLineMode(HAL_GPIO_PIN_ICM42688_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_ICM42688_CS)
#if defined(HAL_GPIO_PIN_AT7456E_CS)
    palSetLine(HAL_GPIO_PIN_AT7456E_CS);
    palSetLineMode(HAL_GPIO_PIN_AT7456E_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_AT7456E_CS)
#if defined(HAL_GPIO_PIN_BARO_EXT_CS)
    palSetLine(HAL_GPIO_PIN_BARO_EXT_CS);
    palSetLineMode(HAL_GPIO_PIN_BARO_EXT_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_BARO_EXT_CS)
#if defined(HAL_GPIO_PIN_GYRO_EXT_CS)
    palSetLine(HAL_GPIO_PIN_GYRO_EXT_CS);
    palSetLineMode(HAL_GPIO_PIN_GYRO_EXT_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_GYRO_EXT_CS)
#if defined(HAL_GPIO_PIN_SDCARD_CS)
    palSetLine(HAL_GPIO_PIN_SDCARD_CS);
    palSetLineMode(HAL_GPIO_PIN_SDCARD_CS, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_SDCARD_CS)

#if defined(HAL_GPIO_PIN_LED_BLUE)
    palSetLineMode(HAL_GPIO_PIN_LED_BLUE, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_LED_BLUE)
#if defined(HAL_GPIO_PIN_LED_GREEN)
    palSetLineMode(HAL_GPIO_PIN_LED_GREEN, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_LED_GREEN)

#if defined(HAL_GPIO_PIN_BUZZER)
    palClearLine(HAL_GPIO_PIN_BUZZER);
    palSetLineMode(HAL_GPIO_PIN_BUZZER, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_BUZZER)

    // the regulator enables take their level from HAL_GPIO_INIT_LEVELS above;
    // only the pad mode is left to set, and a pin with no GPIO() number gets it
    // nowhere else
#if defined(HAL_GPIO_PIN_BEC_5V_EN)
    palSetLineMode(HAL_GPIO_PIN_BEC_5V_EN, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_BEC_5V_EN)
#if defined(HAL_GPIO_PIN_BEC_9V_EN)
    palSetLineMode(HAL_GPIO_PIN_BEC_9V_EN, PAL_MODE_OUTPUT_PUSHPULL);
#endif  // defined(HAL_GPIO_PIN_BEC_9V_EN)
}

static uint32_t rp2350_vectors[16U + 56U] __attribute__((section(".c0_vectors"), aligned(512)));
uint32_t rp2350_c1_vectors[16U + 56U] __attribute__((section(".c1_vectors"), aligned(512)));

/* Perform RP2350 startup setup before generic HAL initialisation. */
void rp2350_board_early_init(void)
{
    extern uint32_t __vectors_base__[];

    SCB->VTOR = (uint32_t)__vectors_base__;
    __DSB();
    __ISB();

#if RP_NO_INIT == FALSE
    rp_peripheral_reset(~(RESETS_ALLREG_IO_QSPI | RESETS_ALLREG_PADS_QSPI |
                          RESETS_ALLREG_PLL_SYS | RESETS_ALLREG_PLL_USB));
    rp_clock_init();
#endif  // RP_NO_INIT == FALSE

    pico2_gpio_init();
}

/* Quiesce peripherals and prepare a safe vector-table handover before halInit(). */
void rp2350_board_pre_hal_init(void)
{
    // Ensure USB IRQ is fully quiesced before HAL re-initialises USBCTRL.
    nvicDisableVector(RP_USBCTRL_IRQ_NUMBER);
    rp_peripheral_reset(RESETS_ALLREG_USBCTRL);

    NVIC->ICPR[0] = 0xFFFFFFFFU;
    NVIC->ICPR[1] = 0xFFFFFFFFU;

    TIMER1->INTE = 0U;
    TIMER1->INTR = 0xFU;
    TIMER1->ARMED = 0xFU;
    __DSB();

    rp2350_invalidate_xip_cache();

    extern uint32_t __vectors_base__[];
    const uint32_t *flash_vectors = __vectors_base__;
    // Install vectors in RAM so late IRQs do not depend on stale XIP state.
    for (uint32_t i = 0; i < (16U + 56U); i++) {
        rp2350_vectors[i] = flash_vectors[i];
        rp2350_c1_vectors[i] = flash_vectors[i];
    }

    PADS_BANK0->GPIO[13] = 0x5AU;
    PADS_BANK0->GPIO[11] = 0x5AU;

#if defined(RP_CORE1_START) && RP_CORE1_START == TRUE
    SIO->FIFO_ST = SIO_FIFO_ST_ROE | SIO_FIFO_ST_WOF;
    while ((SIO->FIFO_ST & SIO_FIFO_ST_VLD) != 0U) {
        (void)SIO->FIFO_RD;
    }
#endif  // defined(RP_CORE1_START) && RP_CORE1_START == TRUE
}

/* Finalise RP2350 board setup immediately after halInit(). */
void rp2350_board_post_hal_init(void)
{
    pico2_gpio_init();
    // Move VTOR to RAM vector table after HAL has finished core init.
    SCB->VTOR = (uint32_t)rp2350_vectors;
    __DSB();
    __ISB();
}

/* Run RP2350 board-level late init hooks used by boardInit(). */
void rp2350_board_init(void)
{
#if defined(HAL_RP_ADC_GPIOS) && (HAL_USE_ADC == TRUE)
    /* From the hwdef's own ADC pins. The list used to be hardcoded to GPIO
       40/41/42 - Laurel's pinout - so on any other board the sense pads kept
       their digital input buffer and pulls, and unrelated pins got clobbered. */
    static const uint8_t adc_gpios[] = { HAL_RP_ADC_GPIOS };
    for (unsigned i = 0; i < sizeof(adc_gpios) / sizeof(adc_gpios[0]); i++) {
        adcRPGpioInit(adc_gpios[i]);
    }
#endif  // defined(HAL_RP_ADC_GPIOS) && (HAL_USE_ADC == TRUE)
}

#if defined(RP_CORE1_START) && RP_CORE1_START == TRUE
/*
 * XIP-lockout protocol: Core0 parks Core1 before any flash erase/program.
 * Core0 sets c1_xip_lock=1 and rings Core1's SIO doorbell (IRQ26).
 * Core1's c1_xip_lockout_handler (SRAM) saves NVIC, sets lock=2, spins.
 * Core0 waits for lock==2, proceeds, then clears lock=0 to release Core1.
 * Both sides move the lock by compare-and-swap: Core1 parks only on 1->2, and
 * on timeout Core0 withdraws 1->0 and the flash operation fails, so Core1 is
 * never left parked with nobody to release it, nor running while XIP is off.
 * c1_xip_lock_ready gates the protocol until Core1 has armed IRQ26.
 */
volatile uint32_t c1_xip_lock = 0U;
volatile uint32_t c1_xip_lock_ready = 0U;
/* Set by core0 once chSysInit() has returned; core1 waits for it before
   setting up its OS instance. */
volatile uint32_t c1_os_start = 0U;

/* Runs from SRAM: nothing may be fetched from flash while Core1 is parked. */
__attribute__((section(".ramtext"), noinline))
static void c1_xip_lockout_handler(void)
{
    /* the header marks DOORBELL_IN_CLR read-only, but it is write-1-to-clear */
    *(volatile uint32_t *)&SIO->DOORBELL_IN_CLR = 0xFFU;
    __DSB();
    __ISB();

    const uint32_t saved_iser0 = NVIC->ISER[0];
    const uint32_t saved_iser1 = NVIC->ISER[1];
    NVIC->ICER[0] = 0xFFFFFFFFU;
    NVIC->ICER[1] = 0xFFFFFFFFU;
    __DSB();
    __ISB();

    /* Park only while the request stands: if Core0 has timed out and
       withdrawn it, nothing would ever clear the lock. */
    uint32_t requested = 1U;
    if (__atomic_compare_exchange_n(&c1_xip_lock, &requested, 2U, false,
                                    __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
        while (c1_xip_lock != 0U) {
            __asm volatile ("" ::: "memory");
        }
    }

    NVIC->ISER[0] = saved_iser0;
    NVIC->ISER[1] = saved_iser1;
    __DSB();
    __ISB();
}

/*
 * SIO bell. Core1 enables it for the XIP lockout; Core0 never does. It makes
 * no kernel calls, so no OSAL prologue or epilogue, and must not hold the
 * kernel spinlock while parked: Core0 takes it for each flash page.
 */
void VectorA8(void);
void VectorA8(void)
{
    if (SIO->CPUID != 0U) {
        c1_xip_lockout_handler();
        return;
    }
    nvicDisableVector(26U);
    nvicClearPending(26U);
}

/* Diagnostic: how often and how long Core1 is parked for a flash op (during
 * which the rate loop on Core1 is frozen - a candidate for the glat jitter). */
volatile uint32_t rp2350_xip_park_count = 0U;
volatile uint32_t rp2350_xip_park_max_us = 0U;
static uint32_t xip_park_start_us = 0U;

bool rpEflBeforeXipOff(void)
{
    if (!c1_xip_lock_ready) {
        return true;
    }
    c1_xip_lock = 1U;
    __DSB();
    /* Ring Core1's SIO doorbell -- triggers c1_xip_lockout_handler (IRQ26) */
    SIO->DOORBELL_OUT_SET = 1U;
    /* Wait up to 10 ms for Core1 to park itself (10 000 us at 1 MHz TIMERAWL) */
    const uint32_t deadline = TIMER0->TIMERAWL + 10000U;
    while (c1_xip_lock != 2U) {
        if ((int32_t)(TIMER0->TIMERAWL - deadline) >= 0) {
            /* timeout -- withdraw the request, so a late Core1 does not park
               with nobody left to release it, and fail the flash operation,
               since Core1 is still running from XIP. If Core1 parked in the
               meantime the swap fails and it is released as usual. */
            uint32_t requested = 1U;
            if (__atomic_compare_exchange_n(&c1_xip_lock, &requested, 0U, false,
                                            __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
                return false;
            }
            break;
        }
    }
    xip_park_start_us = TIMER0->TIMERAWL;
    return true;
}

void rpEflAfterXipOn(void)
{
    const uint32_t dur = TIMER0->TIMERAWL - xip_park_start_us;
    rp2350_xip_park_count++;
    if (dur > rp2350_xip_park_max_us) {
        rp2350_xip_park_max_us = dur;
    }
    c1_xip_lock = 0U;
    __DSB();
}

/* Read and reset the Core1 park diagnostics (called from perf_report). */
void rp2350_xip_park_stats(uint32_t *count, uint32_t *max_us)
{
    if (count != NULL) {
        *count = rp2350_xip_park_count;
    }
    if (max_us != NULL) {
        *max_us = rp2350_xip_park_max_us;
    }
    rp2350_xip_park_count = 0U;
    rp2350_xip_park_max_us = 0U;
}
#endif /* RP_CORE1_START */

/*
 * Called once chSysInit() has returned. Core1 sets up its OS instance only
 * after this, because chSysInit() ends by releasing the kernel lock, which
 * would free the lock core1 holds while it initialises. Core0 then waits for
 * core1, so threads created for core1 find it running; if core1 does not
 * come up within 100 ms they start on core0 instead.
 */
void rp2350_board_post_sys_init(void)
{
#if defined(RP_CORE1_START) && RP_CORE1_START == TRUE && CH_CFG_SMP_MODE == TRUE
    c1_os_start = 1U;
    const uint32_t start = TIMER0->TIMERAWL;
    while (c1_xip_lock_ready == 0U && (TIMER0->TIMERAWL - start) < 100000U) {
    }
#endif
}

#endif // RP2350
