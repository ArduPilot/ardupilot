/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RP2350 PIO UART driver -- 8N1 or 8N2, no-DMA, IRQ-driven RX and TX.
 */

#include "PIOUART.h"
#include "RP2350_pio1.h"

#if defined(HAL_HAVE_PIO_UARTS) && HAL_HAVE_PIO_UARTS > 0

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/ExpandingString.h>
#include <AP_Math/AP_Math.h>
#include <hal.h>
#include <hrt.h>
#include "UARTDriver.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

using namespace ChibiOS;

extern const AP_HAL::HAL &hal;

// GPIO funcsel for PIO0=6, PIO1=7
#define RP_GPIO_FUNCSEL_PIO0  6U
#define RP_GPIO_FUNCSEL_PIO1  7U

// TX FIFO depth per state machine (joined)
static const uint8_t PIO_TX_FIFO_DEPTH = 8U;   // FJOIN_TX, see _start_tx_sm()
// silence that starts an SBUS frame, the same 2 ms AP_RCProtocol_SBUS uses
static const uint32_t PIO_SBUS_FRAME_GAP_US = 2000U;

// Extract TX fill level for SM sm from PIO FLEVEL register.
// FLEVEL layout: bits [sm*8+3:sm*8] = TX fill, bits [sm*8+7:sm*8+4] = RX fill
static inline uint32_t pio_tx_level(PIO_TypeDef *pio, uint8_t sm)
{
    return (pio->FLEVEL >> (sm * 8U)) & 0xFU;
}

// NVIC priority for PIO UART RX IRQ
#define PIO_UART_IRQ_PRIO  5

// --------------------------------------------------------------------------- Static members ---------------------------------------------------------------------------

PIORXDriver *PIORXDriver::_instances[PIO_NUM_INSTANCES];
bool         PIORXDriver::_pgm_loaded[2];
HAL_Semaphore PIORXDriver::_block_setup_sem;


// InstanceConfig: pin numbers from hwdef.h PIORXDRIVERn_TX/RX_PIN defines
const PIORXDriver::InstanceConfig PIORXDriver::_cfg_table[PIO_NUM_INSTANCES] = {
#if PIO_NUM_INSTANCES >= 1
    { PIO0, 0, 1, PIOUART0_TX_PIN, PIOUART0_RX_PIN, RP_PIO0_IRQ_0_NUMBER },
#endif  // PIO_NUM_INSTANCES >= 1
#if PIO_NUM_INSTANCES >= 2
    { PIO0, 2, 3, PIOUART1_TX_PIN, PIOUART1_RX_PIN, RP_PIO0_IRQ_1_NUMBER },
#endif  // PIO_NUM_INSTANCES >= 2
#if PIO_NUM_INSTANCES >= 3
    { PIO1, 0, 1, PIOUART2_TX_PIN, PIOUART2_RX_PIN, RP_PIO1_IRQ_0_NUMBER },
#endif  // PIO_NUM_INSTANCES >= 3
#if PIO_NUM_INSTANCES >= 4
    { PIO1, 2, 3, PIOUART3_TX_PIN, PIOUART3_RX_PIN, RP_PIO1_IRQ_1_NUMBER },
#endif  // PIO_NUM_INSTANCES >= 4
};

// --------------------------------------------------------------------------- ChibiOS IRQ handlers (C linkage, vector table entries) ---------------------------------------------------------------------------

// Forward declarations suppress -Wmissing-declarations on the IRQ handlers below.
// CH_IRQ_HANDLER(x) expands to 'extern "C" void x(void)'
extern "C" {
CH_IRQ_HANDLER(RP_PIO0_IRQ_0_HANDLER);
CH_IRQ_HANDLER(RP_PIO0_IRQ_1_HANDLER);
#if PIO_NUM_INSTANCES >= 3
CH_IRQ_HANDLER(RP_PIO1_IRQ_0_HANDLER);
#endif  // PIO_NUM_INSTANCES >= 3
#if PIO_NUM_INSTANCES >= 4
CH_IRQ_HANDLER(RP_PIO1_IRQ_1_HANDLER);
#endif  // PIO_NUM_INSTANCES >= 4
} // extern "C" (declarations)

extern "C" {

CH_IRQ_HANDLER(RP_PIO0_IRQ_0_HANDLER)
{
    CH_IRQ_PROLOGUE();
    PIORXDriver::_irq_pio0_0();
    CH_IRQ_EPILOGUE();
}

CH_IRQ_HANDLER(RP_PIO0_IRQ_1_HANDLER)
{
    CH_IRQ_PROLOGUE();
    PIORXDriver::_irq_pio0_1();
    CH_IRQ_EPILOGUE();
}

/*
  Gated like the instance table above. Without this a board that instantiates
  no PIO1 UART still claims both PIO1 vectors, which collides with anything
  else that owns the block - the OSD scan-out is 31 of PIO1's 32 instruction
  slots and needs its own vsync interrupt.
 */
#if PIO_NUM_INSTANCES >= 3
CH_IRQ_HANDLER(RP_PIO1_IRQ_0_HANDLER)
{
    CH_IRQ_PROLOGUE();
    PIORXDriver::_irq_pio1_0();
    CH_IRQ_EPILOGUE();
}
#endif  // PIO_NUM_INSTANCES >= 3

#if PIO_NUM_INSTANCES >= 4
CH_IRQ_HANDLER(RP_PIO1_IRQ_1_HANDLER)
{
    CH_IRQ_PROLOGUE();
    PIORXDriver::_irq_pio1_1();
    CH_IRQ_EPILOGUE();
}
#endif  // PIO_NUM_INSTANCES >= 4

} // extern "C"

void PIORXDriver::_irq_pio0_0()
{
#if PIO_NUM_INSTANCES > 0
    if (_instances[0]) {
        _instances[0]->_service_irq();
    }
#endif  // PIO_NUM_INSTANCES > 0
}

void PIORXDriver::_irq_pio0_1()
{
#if PIO_NUM_INSTANCES > 1
    if (_instances[1]) {
        _instances[1]->_service_irq();
    }
#endif  // PIO_NUM_INSTANCES > 1
}

void PIORXDriver::_irq_pio1_0()
{
#if PIO_NUM_INSTANCES > 2
    if (_instances[2]) {
        _instances[2]->_service_irq();
    }
#endif  // PIO_NUM_INSTANCES > 2
}

void PIORXDriver::_irq_pio1_1()
{
#if PIO_NUM_INSTANCES > 3
    if (_instances[3]) {
        _instances[3]->_service_irq();
    }
#endif  // PIO_NUM_INSTANCES > 3
}

// --------------------------------------------------------------------------- Constructor ---------------------------------------------------------------------------

PIORXDriver::PIORXDriver(uint8_t instance)
    : _instance(instance)
{
    if (instance < PIO_NUM_INSTANCES) {
        _instances[instance] = this;
    }
}

// --------------------------------------------------------------------------- Private helpers ---------------------------------------------------------------------------

void PIORXDriver::_calc_clkdiv(uint32_t baud, uint32_t &int_div, uint32_t &frac_div)
{
// Use the runtime-configured clk_sys value so PIO UART baud generation stays aligned with the actual RP2350 clock tree, even if the board overrides PLL/post-divider settings from the rp_clocks.h defaults.
    uint32_t sys_clk = rp_clock_get_hz(RP_CLK_SYS);
    if (sys_clk == 0U) {
        sys_clk = RP_CLK_SYS_FREQ;
    }
    const uint32_t divisor  = PIO_UART_CYCLES_PER_BIT * baud;
    int_div  = sys_clk / divisor;
    frac_div = ((sys_clk % divisor) * 256U + divisor / 2U) / divisor;
    if (int_div  < 1U)   { int_div  = 1U; }
    if (int_div  > 65535U){ int_div  = 65535U; }
    if (frac_div > 255U) { frac_div = 255U; }
}

void PIORXDriver::_configure_gpio(uint8_t pin, bool is_output)
{
    const uint32_t funcsel = (cfg().pio == PIO0) ? RP_GPIO_FUNCSEL_PIO0
                                                 : RP_GPIO_FUNCSEL_PIO1;
/*
  In half duplex one pad carries both directions, so it needs the input buffer
  and a pull as well as drive strength: the pull is what holds the line in the
  gaps, when neither end is driving it.

  Which way it pulls is the caller's business, not ours. SmartAudio asks for a
  pull-down and means it - Betaflight has a dedicated SERIAL_PULL_SMARTAUDIO
  for the same thing, commented "the SA protocol usually requires pulldowns".
  A pull-up here looks harmless and leaves the far end unable to talk.
 */
    const bool half_duplex = _hd_enabled && (pin == cfg().tx_pin);
    const bool drive = is_output && !half_duplex;
    const bool pulldown = half_duplex
        ? (option_is_set(Option::OPTION_PULLDOWN_TX) || option_is_set(Option::OPTION_PULLDOWN_RX))
        : option_is_set(Option::OPTION_PULLDOWN_RX);
    iomode_t mode;
    if (half_duplex) {
        mode = PAL_RP_IOCTRL_FUNCSEL(funcsel)
             | PAL_RP_PAD_DRIVE4
             | PAL_RP_PAD_IE
             | (pulldown ? PAL_RP_PAD_PDE : PAL_RP_PAD_PUE)
             | PAL_RP_PAD_SCHMITT;
    } else if (is_output) {
        mode = PAL_RP_IOCTRL_FUNCSEL(funcsel)
             | PAL_RP_PAD_DRIVE4
             | PAL_RP_PAD_IE
             | PAL_RP_PAD_SCHMITT;
    } else {
// RX pin should be a plain peripheral input with pull-up.
// Open-drain mode here can distort idle/high levels and produce framing noise on loopback or externally-driven UART lines.
        mode = PAL_RP_IOCTRL_FUNCSEL(funcsel)
             | PAL_RP_PAD_IE
             | (pulldown ? PAL_RP_PAD_PDE : PAL_RP_PAD_PUE)
             | PAL_RP_PAD_SCHMITT;
    }
// RP2350B has 48 GPIOs split across two PAL ports: IOPORT1 (port 0) covers GPIO 0-31, IOPORT2 (port 1) covers GPIO 32-47.
// palSetPadMode() silently returns if pad >= PAL_IOPORTS_WIDTH (32), so we must use IOPORT2 with the local pad offset for extended-range pins.
    if (pin < 32U) {
        palSetPadMode(IOPORT1, pin, mode);
    } else {
#if RP_GPIO_NUM_LINES > 32U
        // ChibiOS defines IOPORT2 only on the RP2350B, the part with GPIO 32-47
        palSetPadMode(IOPORT2, pin - 32U, mode);
#endif
    }

// Keep GPIO direction sane even when routed to PIO function.
// RP2350: bring-up, explicitly setting SIO OE avoids silent TX pins staying as inputs when PIO pin-direction state is not latched yet.
    if (pin < 32U) {
        if (drive) {
            SIO->GPIO_OE_SET = (1u << pin);
        } else {
            SIO->GPIO_OE_CLR = (1u << pin);
        }
    } else {
        const uint32_t bit = 1u << (pin - 32U);
        if (drive) {
            SIO->GPIO_HI_OE_SET = bit;
        } else {
            SIO->GPIO_HI_OE_CLR = bit;
        }
    }

/*
  Inverted protocols are handled in the pad rather than the program, so one
  receive program serves both: INOVER on the way in, OUTOVER on the way out,
  each two bits of GPIOn_CTRL with 01 meaning invert. SBUS idles low, so the
  state machine sees ordinary UART levels once INOVER has flipped it.

  Both MUST be written after palSetPadMode(), which writes the whole
  IO_BANK0 GPIOn_CTRL register and would otherwise clear them.
 */
    const bool invert = half_duplex
        ? (option_is_set(Option::OPTION_TXINV) || option_is_set(Option::OPTION_RXINV))
        : (is_output ? option_is_set(Option::OPTION_TXINV)
                     : option_is_set(Option::OPTION_RXINV));
    if (invert) {
        // A half-duplex pad needs both overrides, which is also why either
        // inversion option implies the other there - the same convention the
        // ST driver uses.
        uint32_t ctrl = IO_BANK0->GPIO[pin].CTRL;
        if (half_duplex || is_output) {
            ctrl = (ctrl & ~PAL_RP_IOCTRL_OUTOVER_DRVHIGH) | PAL_RP_IOCTRL_OUTOVER_DRVINVPERI;
        }
        if (half_duplex || !is_output) {
            ctrl = (ctrl & ~PAL_RP_IOCTRL_INOVER_DRVHIGH) | PAL_RP_IOCTRL_INOVER_INV;
        }
        IO_BANK0->GPIO[pin].CTRL = ctrl;
    }
}

bool PIORXDriver::_upload_programs()
{
    const uint8_t pio_idx = (cfg().pio == PIO0) ? 0U : 1U;
    // stopping the block below must not stop a port already running on it
    WITH_SEMAPHORE(_block_setup_sem);
    if (_pgm_loaded[pio_idx]) {
        return true;
    }
    /*
      PIO1 is shared with the analog OSD scan-out and the LED driver, and all
      three claims are blind writes to INSTR_MEM with nothing in the hardware
      to detect a collision. Ask before writing.
     */
    if (pio_idx == 1U && !pio1_claim(PIO1Owner::PIOUART)) {
        return false;
    }
    PIO_TypeDef *const pio = cfg().pio;

// RP2350 keeps many peripherals asserted in reset until explicitly released.
// Ensure the selected PIO block is live before touching any PIO registers, otherwise register writes are ignored.
    rp_peripheral_unreset((pio_idx == 0U) ? RESETS_ALLREG_PIO0
                                           : RESETS_ALLREG_PIO1);

    pio->CTRL = 0U; // stop all SMs

    // RP2350 PIO PINCTRL BASE fields are 5-bit (0-31). With GPIOBASE=0 (default),
    // GPIO32+ is inaccessible -- a 5-bit value truncates modulo 32, so GPIO34
    // becomes GPIO2. Set GPIOBASE=16 to shift the window to GPIO16-47, making
    // GPIO20/21 (PIOUART0, rel 4/5) and GPIO34/35 (PIOUART1, rel 18/19) both
    // reachable. Only 0 and 16 are valid per the RP2350 datasheet (bit 4 only).
    // rp2350.h incorrectly marks GPIOBASE as __I, so write via raw pointer.
    (*reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(pio) + 0x168U)) = 16U;

    // Start from a known IRQ mask state; each instance arms its own sources.
    pio->IRQ0_INTE = 0U;
    pio->IRQ1_INTE = 0U;

    rp2350_pio_load(pio->INSTR_MEM, PIO_UART_TX_PROG_OFFSET,
                    uart_tx_program_instructions, PIO_UART_TX_PROG_LEN);
    rp2350_pio_load(pio->INSTR_MEM, PIO_UART_RX_PROG_OFFSET,
                    uart_rx_program_instructions, PIO_UART_RX_PROG_LEN);
    rp2350_pio_load(pio->INSTR_MEM, PIO_UART_RX_SBUS_PROG_OFFSET,
                    uart_rx_sbus_program_instructions, PIO_UART_RX_SBUS_PROG_LEN);

    _pgm_loaded[pio_idx] = true;

    return true;
}

void PIORXDriver::_start_tx_sm(uint32_t int_div, uint32_t frac_div)
{
    const InstanceConfig &c = cfg();
    PIO_TypeDef *const pio   = c.pio;
    const uint8_t      sm    = c.sm_tx;
    const uint8_t      tx_pin = c.tx_pin;

    rp2350_reg_clear_bits(&pio->CTRL, 1u << (PIO_CTRL_SM_ENABLE_LSB + sm));

    pio->SM[sm].CLKDIV = (int_div  << PIO_CLKDIV_INT_LSB)
                       | (frac_div << PIO_CLKDIV_FRAC_LSB);

    pio->SM[sm].EXECCTRL =
          ((uint32_t)(PIO_UART_TX_PROG_OFFSET + PIO_UART_TX_PROG_LEN - 1)
                       << PIO_EXECCTRL_WRAP_TOP_LSB)
        | ((uint32_t)PIO_UART_TX_PROG_OFFSET << PIO_EXECCTRL_WRAP_BOT_LSB)
        | PIO_EXECCTRL_STATUS_TX_EMPTY  // what 'mov x, status' reports
        | (1u << 30); // SIDE_EN: enable optional sideset bit used by uart_tx

    // this state machine only transmits, so the RX half of its FIFO is dead
    // weight - join it to get 8 entries instead of 4
    pio->SM[sm].SHIFTCTRL = PIO_SHIFTCTRL_OUT_SHIFTDIR | PIO_SHIFTCTRL_FJOIN_TX;

    // PINCTRL BASE fields are 5-bit and GPIOBASE-relative (GPIOBASE=16 set in
    // _upload_programs). GPIO34 -> rel 18, GPIO20 -> rel 4.
    const uint8_t rel_tx = tx_pin - 16U;

    // SIDE_EN consumes one bit in Delay/Side-set, so one actual side-set data
    // bit requires SIDESET_COUNT=2 (enable+data).
    const uint32_t pinctrl_base =
          (2u              << PIO_PINCTRL_SIDESET_COUNT_LSB)
        | ((uint32_t)rel_tx << PIO_PINCTRL_SIDESET_BASE_LSB)
        | ((uint32_t)rel_tx << PIO_PINCTRL_OUT_BASE_LSB)
        | (1u               << PIO_PINCTRL_OUT_COUNT_LSB)
        | ((uint32_t)rel_tx << PIO_PINCTRL_SET_BASE_LSB);

    // Set up the pin while the state machine is stopped, with SET pointed at
    // it: idle level high, then the direction each mode starts in. Half duplex
    // starts released and the program takes the line per frame; full duplex
    // drives from here on and its two 'set pindirs' become no-ops below.
    pio->SM[sm].PINCTRL = pinctrl_base | (1u << PIO_PINCTRL_SET_COUNT_LSB);
    pio->SM[sm].INSTR = PIO_UART_INSTR_SET_PINS_1;
    pio->SM[sm].INSTR = PIO_UART_INSTR_SET_PINDIRS(_hd_enabled ? 0u : 1u);

    // A SET_COUNT of 0 in full duplex is what disarms the turnaround: the
    // side-set on those instructions still applies, only the pindirs write is
    // dropped, so one program serves both modes.
    pio->SM[sm].PINCTRL = pinctrl_base
        | ((_hd_enabled ? 1u : 0u) << PIO_PINCTRL_SET_COUNT_LSB);

    rp2350_reg_set_bits(&pio->CTRL, (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + sm))
                                  | (1u << (PIO_CTRL_SM_RESTART_LSB      + sm)));

    // Y holds the number of *extra* stop bits and nothing in the program
    // writes it, so it survives until the next time through here. SM_RESTART
    // does not clear X/Y either, hence after the restart rather than before.
    pio->SM[sm].INSTR = PIO_UART_INSTR_SET_Y((_stop_bits >= 2) ? 1u : 0u);
    pio->SM[sm].INSTR = PIO_UART_INSTR_JMP(PIO_UART_TX_PROG_OFFSET);

    rp2350_reg_set_bits(&pio->CTRL, 1u << (PIO_CTRL_SM_ENABLE_LSB + sm));
}

/*
  Which receive program is loaded. Half duplex restarts the receiver every time
  the line is handed back, and after a restart the PC reads 0 - the transmit
  program - so it has to be pointed at the right entry point explicitly.
 */
uint32_t PIORXDriver::_rx_prog_offset() const
{
    return _sbus_rx_prog ? PIO_UART_RX_SBUS_PROG_OFFSET
                         : PIO_UART_RX_PROG_OFFSET;
}

void PIORXDriver::_start_rx_sm(uint32_t int_div, uint32_t frac_div)
{
    PIO_TypeDef *const pio   = cfg().pio;
    const uint8_t      sm    = cfg().sm_rx;
    // half duplex listens on the wire it transmits on
    const uint8_t      rx_pin = _hd_enabled ? cfg().tx_pin : cfg().rx_pin;

    // Choose between the standard 8N1/8N2 RX program and the SBUS 8E2 program
    // (which adds a parity-bit skip after the 8 data bits).
    const uint32_t rx_offset = _rx_prog_offset();
    const uint32_t rx_len = _sbus_rx_prog ? PIO_UART_RX_SBUS_PROG_LEN
                                         : PIO_UART_RX_PROG_LEN;

    rp2350_reg_clear_bits(&pio->CTRL, 1u << (PIO_CTRL_SM_ENABLE_LSB + sm));

    pio->SM[sm].CLKDIV = (int_div  << PIO_CLKDIV_INT_LSB)
                       | (frac_div << PIO_CLKDIV_FRAC_LSB);

    // PINCTRL IN_BASE and EXECCTRL JMP_PIN are 5-bit and GPIOBASE-relative.
    // GPIO35 -> rel 19, GPIO21 -> rel 5.
    const uint8_t rel_rx = rx_pin - 16U;

    pio->SM[sm].EXECCTRL =
          ((uint32_t)(rx_offset + rx_len - 1) << PIO_EXECCTRL_WRAP_TOP_LSB)
        | ((uint32_t)rx_offset << PIO_EXECCTRL_WRAP_BOT_LSB)
        | ((uint32_t)rel_rx << PIO_EXECCTRL_JMP_PIN_LSB);

    // RX program uses explicit 'push noblock' after stop-bit validation,
    // so AUTOPUSH must remain disabled.
    // receive only, so join the TX half in: eight entries of slack against
    // interrupt latency rather than four
    pio->SM[sm].SHIFTCTRL = PIO_SHIFTCTRL_IN_SHIFTDIR | PIO_SHIFTCTRL_FJOIN_RX;

    pio->SM[sm].PINCTRL = ((uint32_t)rel_rx << PIO_PINCTRL_IN_BASE_LSB);

    rp2350_reg_set_bits(&pio->CTRL, (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + sm))
                                  | (1u << (PIO_CTRL_SM_RESTART_LSB      + sm)));

// Force the RX SM PC to the correct program entry point.
// After restart, SM PC defaults to 0 which runs the TX program (pull block) and stalls.
    const uint32_t jmp_rx_prog = (rx_offset & 0x1FU);
    pio->SM[sm].INSTR = jmp_rx_prog;

    rp2350_reg_set_bits(&pio->CTRL, 1u << (PIO_CTRL_SM_ENABLE_LSB + sm));
}

/*
  On a shared pin the receiver hears everything we send, and a SmartAudio
  request opens with the same two sync bytes as a SmartAudio reply - so
  `read_response()` would parse our own request straight back as an answer.
  Betaflight passes the echo up and lets its protocol layer deal with it;
  ArduPilot's convention is the other way round, and the ST driver drops it in
  the HAL behind `hd_tx_active`. Same thing here.

  The window closes on the transmitter's own end-of-transmission flag, raised
  just before it releases the line. The receiver pushes each byte at the centre
  of its stop bit, so the last echoed byte is already in the FIFO when the flag
  goes up, and nothing from the far end can start before the release. Closing
  it from flush() or available() instead discards any reply that lands before
  the caller next looks, and FPort and SRXL2 never flush.

  The window opens in _drain_tx_fifo(), as each byte goes to the FIFO. That
  runs under the same lock as this, so neither core can close the window on a
  byte the other has just sent. The flag can also belong to a transmission that
  ended before more was sent, and the window then stays open for the later
  transmission's own flag. A byte the state machine has already pulled is in
  the shift register, with its program counter past the pull; one still in the
  ring has not been sent, and opens the window again when it is. The FIFO is
  read before the program counter: nothing refills it while this holds the
  lock, so a byte it held a moment ago is in the shift register by then.

  If this interrupt is itself held off past the far end's turnaround, the
  first bytes of the reply are in the FIFO with the echo and go with it.
 */
void PIORXDriver::_hd_echo_check()
{
    PIO_TypeDef *const pio   = cfg().pio;
    const uint8_t      sm_tx = cfg().sm_tx;

    if ((pio->IRQ & PIO_IRQ_TX_DONE_FLAG(sm_tx)) == 0U) {
        return;
    }
    pio->IRQ = PIO_IRQ_TX_DONE_FLAG(sm_tx);

    if (!_hd_echo_active
        || !(pio->FSTAT & (1u << (PIO_FSTAT_TXEMPTY_LSB + sm_tx)))) {
        return;
    }
    const uint32_t pc = pio->SM[sm_tx].ADDR;
    if (pc > PIO_UART_TX_PROG_OFFSET + 1U
        && pc < PIO_UART_TX_PROG_OFFSET + PIO_UART_TX_PROG_LEN - 1U) {
        return;
    }
    _purge_rx_fifo();
    _hd_echo_active = false;
}

void PIORXDriver::_enable_rx_irq()
{
    PIO_TypeDef *const pio   = cfg().pio;
    const uint8_t      sm_rx = cfg().sm_rx;
    uint32_t rx_mask = PIO_INTE_RX_NOTEMPTY(sm_rx);
    if (_hd_enabled) {
        // the transmitter's end-of-transmission flag closes the echo window;
        // full duplex leaves it raised, which would interrupt at once
        pio->IRQ = PIO_IRQ_TX_DONE_FLAG(cfg().sm_tx);
        rx_mask |= PIO_IRQ_SM(cfg().sm_tx);
    }

// Drop any stale pending data before enabling IRQ-driven RX.
// During bring-up, random FIFO residue can otherwise cause an immediate IRQ retrigger loop before the driver is fully initialized.
    _purge_rx_fifo();

    if (sm_rx <= 1U) {
// Enable exactly one RXNEMPTY source for this instance.
// Preserving previous bits can leave unrelated sources enabled, causing immediate interrupt storms during early init.
        pio->IRQ0_INTF = 0U;
        pio->IRQ0_INTE = rx_mask;
    } else {
        pio->IRQ1_INTF = 0U;
        pio->IRQ1_INTE = rx_mask;
    }

    nvicEnableVector(cfg().irq_num, PIO_UART_IRQ_PRIO);
}

/*
  Which of the two interrupt enable registers this instance owns. The vector
  is chosen per instance in the config table and the two PIO0 UARTs take one
  each, so the register follows the receive state machine index.
 */
volatile uint32_t *PIORXDriver::_inte_reg() const
{
    PIO_TypeDef *const pio = cfg().pio;
    return (cfg().sm_rx <= 1U) ? &pio->IRQ0_INTE : &pio->IRQ1_INTE;
}

uint32_t PIORXDriver::_lock_thread()
{
    const uint32_t basepri = __get_BASEPRI();
    __set_BASEPRI_MAX(CORTEX_BASEPRI_KERNEL);
    _lock_isr();
    return basepri;
}

void PIORXDriver::_unlock_thread(uint32_t basepri)
{
    _unlock_isr();
    __set_BASEPRI(basepri);
}

/*
  Sticky fault flags, both write-one-to-clear.

  RXSTALL latches when a blocking push met a full FIFO - bytes the state
  machine had to drop. The framing flag is irq 4+sm from the receive
  programs, raised when a stop bit was not where it should be.

  Deliberately not inside the FIFO drain: a line held low raises framing
  errors and produces no bytes at all, so a check that only runs when data
  arrived would never see the fault it exists to report. Called from the
  interrupt and from _available(), which the protocol layers poll whether or
  not anything is being received.
 */
void PIORXDriver::_poll_pio_errors()
{
    PIO_TypeDef *const pio = cfg().pio;
    const uint8_t      sm  = cfg().sm_rx;

    if ((pio->FDEBUG & PIO_FDEBUG_RXSTALL(sm)) != 0U) {
        pio->FDEBUG = PIO_FDEBUG_RXSTALL(sm);
#if HAL_UART_STATS_ENABLED
        _rx_stats_overruns++;
#endif  // HAL_UART_STATS_ENABLED
    }
    if ((pio->IRQ & PIO_IRQ_FRAMING_FLAG(sm)) != 0U) {
        pio->IRQ = PIO_IRQ_FRAMING_FLAG(sm);
#if HAL_UART_STATS_ENABLED
        _rx_stats_framing_errors++;
#endif  // HAL_UART_STATS_ENABLED
    }
}

// Both directions share one vector, so both are checked on every entry.
void PIORXDriver::_service_irq()
{
#if HAL_UART_STATS_ENABLED
    const uint32_t entry_us = TIMER0->TIMERAWL;
#endif  // HAL_UART_STATS_ENABLED

    // apart from the purges and _write() on either core; masking the vector
    // only reaches the core that does it
    _lock_isr();
    _poll_pio_errors();
    _service_rx_fifo();
    _drain_tx_fifo();
    _hd_echo_check();
    _unlock_isr();

#if HAL_UART_STATS_ENABLED
    // RXNEMPTY has no watermark, so at 420 kbaud this runs once per byte
    const uint32_t spent = TIMER0->TIMERAWL - entry_us;
    _irq_stats_us += spent;
    if (spent > _irq_stats_max_us) {
        _irq_stats_max_us = spent;
    }
#endif  // HAL_UART_STATS_ENABLED
}

/*
  Arm the transmit interrupt. _drain_tx_fifo() disarms it again once the ring
  is empty, so the source is only enabled while there is something to send -
  otherwise TXNFULL is true whenever the FIFO has room, which is almost
  always, and the interrupt never stops firing.
 */
void PIORXDriver::_enable_tx_irq()
{
    *_inte_reg() |= PIO_INTE_TX_NOTFULL(cfg().sm_tx);
}

// --------------------------------------------------------------------------- ISR: drain RX FIFO into ring buffer ---------------------------------------------------------------------------

void PIORXDriver::_service_rx_fifo()
{
    PIO_TypeDef *const pio = cfg().pio;
    const uint8_t      sm  = cfg().sm_rx;

    volatile uint8_t *const rxfifo_byte = ((volatile uint8_t *)&pio->RXF[sm]) + 3;
    uint32_t drained = 0;
    uint32_t received = 0;
    uint32_t lost = 0;
    const bool sbus_sanitize = _sbus_rx_prog;
    // Alignment needs the wire timing. Master's decoder starts a frame only
    // after HAL_SBUS_FRAME_GAP (2000 us) of silence, and by the time these
    // bytes reach it they are a batch out of a ring buffer with the gaps gone,
    // so this layer is the last one that can apply the test. The flags nibble
    // alone accepts a misaligned window 1 time in 16.
    const uint32_t now_us = sbus_sanitize ? hrt_micros32() : 0U;
    bool frame_gap = sbus_sanitize && ((now_us - _sbus_rx.last_byte_us) >= PIO_SBUS_FRAME_GAP_US);

// Always drain hardware FIFO if data is present.
// If this runs before normal initialization has completed, discarding bytes here prevents an IRQ retrigger storm that can starve the main loop.
    while (drained < PIO_RX_FIFO_MAX_READS
           && !(pio->FSTAT & (1u << (PIO_FSTAT_RXEMPTY_LSB + sm)))) {
// For right-shifted UART RX, the received byte is left-justified in RXF bits [31:24].
// The RP2350 datasheet's UART RX example reads the FIFO as an 8-bit access at RXF+3, which pops the FIFO and returns that upper byte directly.
        const uint8_t byte = *rxfifo_byte;
        drained++;
        // still pop it, or the FIFO fills and RXSTALL latches
        if (_readbuf && _initialized && !_hd_echo_active) {
            received++;
            if (!sbus_sanitize) {
                lost += 1U - _readbuf->write(&byte, 1);
            } else {
// SBUS on PIOUART: assemble full frames and only forward valid 25-byte packets.
// This keeps framing garbage out of the upper protocol layer and improves failsafe stability.
// a byte is the only evidence of wire activity: this handler also runs for
// transmit, where TXNFULL is true almost always, so timestamping every entry
// would refresh away the silence the gap test is looking for
                _sbus_rx.last_byte_us = now_us;
                if (frame_gap && _sbus_rx.ofs != 0U) {
                    // silence mid-frame: whatever is buffered never completed
                    lost += _sbus_rx.ofs;
                    _sbus_rx.ofs = 0U;
                }
                if (_sbus_rx.ofs == 0U && (byte != 0x0FU || !frame_gap)) {
// counted as dropped: drop= means bytes that never reached the reader, and a
// byte discarded while hunting for a header is one of those. Without this the
// assembler can be throwing frames away while the stats line reads clean.
                    lost++;
// a discarded byte does not consume the silence. The batch shares one
// timestamp, so any byte in it could be the one that followed the gap, and
// spending it on noise costs the real header behind it.
                    continue;
                }
// the frame the silence introduced has started; the rest of the batch continues it
                frame_gap = false;
                _sbus_rx.buf[_sbus_rx.ofs++] = byte;
                if (_sbus_rx.ofs == 25U) {
                    const uint8_t flags = _sbus_rx.buf[23];
// No footer whitelist. Only the low nibble of the flags byte is defined -
// ch17, ch18, frame_lost, failsafe - so the top four being set means the
// window is misaligned, and that catches it without judging the footer.
// Accepting only five footer values instead drops every frame from a
// receiver outside the set, which is why the same list came out of the
// upstream decoder in ArduPilot/ardupilot#33057.
                    const bool flags_ok = (flags & 0xF0U) == 0U;
                    if (flags_ok) {
// The frame goes up as the receiver sent it. A debounce lived here, stripping
// the failsafe bit until three consecutive frames carried it, and it could not
// work: any clean frame reset the count, so an alternating receiver - the
// marginal link where the flag matters most - never reached three and had its
// failsafe suppressed indefinitely. Framing noise is the gap and header tests
// above, not something to correct by editing the payload.
                        lost += 25U - _readbuf->write(_sbus_rx.buf, 25U);
                        _sbus_rx.ofs = 0U;
                    } else {
                        uint8_t new_ofs = 0U;
                        for (uint8_t i = 1; i < 25U; i++) {
                            if (_sbus_rx.buf[i] == 0x0FU) {
                                new_ofs = 25U - i;
                                memmove(_sbus_rx.buf, &_sbus_rx.buf[i], new_ofs);
                                break;
                            }
                        }
                        lost += 25U - new_ofs;
                        _sbus_rx.ofs = new_ofs;
                    }
                }
            }
        }
    }

    if (received != 0U) {
        _receive_timestamp[_receive_timestamp_idx ^ 1U] = AP_HAL::micros64();
        _receive_timestamp_idx ^= 1U;
    }

#if HAL_UART_STATS_ENABLED
    _rx_stats_bytes += received;
    _rx_stats_dropped_bytes += lost;
#endif  // HAL_UART_STATS_ENABLED
}

/*
  latest time the start of an nbytes packet can have arrived, as
  UARTDriver::receive_time_constraint_us() works it out. FPort, SRXL2 and
  GHST use it to skip a reply that would be too late
 */
uint64_t PIORXDriver::receive_time_constraint_us(uint16_t nbytes)
{
    uint64_t last_receive_us = _receive_timestamp[_receive_timestamp_idx];
    if (_active_baud > 0) {
        // assume 10 bits per byte
        const uint32_t transport_time_us = (1000000UL * 10UL / _active_baud) * (nbytes + available());
        last_receive_us -= transport_time_us;
    }
    return last_receive_us;
}

// --------------------------------------------------------------------------- AP_HAL::UARTDriver protected virtual overrides ---------------------------------------------------------------------------

// allocate a ring, or give one an earlier failure left empty another try
static bool ring_allocate(ByteBuffer *&ring, uint16_t size)
{
    if (ring == nullptr) {
        ring = new ByteBuffer(size);
    }
    return ring != nullptr && (ring->get_size() > 0 || ring->set_size_best(size));
}

/*
  Stop the port from any state. When this returns the interrupt is off and
  _write() refuses, on either core, so the caller has the state machines and
  the rings to itself until it sets _initialized. The bytes still queued were
  meant for the old line settings and are dropped.
 */
void PIORXDriver::_stop()
{
    PIO_TypeDef *const pio   = cfg().pio;
    const uint8_t      sm_tx = cfg().sm_tx;
    const uint8_t      sm_rx = cfg().sm_rx;

    WITH_SEMAPHORE(_write_mutex);
    const uint32_t basepri = _lock_thread();
    _initialized = false;
    // the PIO's own enables reach both cores, unlike the vector; a stopped
    // transmitter's FIFO is never full, so its source would fire for ever
    *_inte_reg() &= ~(PIO_INTE_RX_NOTEMPTY(sm_rx) | PIO_INTE_TX_NOTFULL(sm_tx)
                      | PIO_IRQ_SM(sm_tx));
    rp2350_reg_clear_bits(&pio->CTRL, (1u << (PIO_CTRL_SM_ENABLE_LSB + sm_tx))
                                    | (1u << (PIO_CTRL_SM_ENABLE_LSB + sm_rx)));
    // toggling the FIFO join empties the transmit FIFO; there is no direct flush
    pio->SM[sm_tx].SHIFTCTRL ^= PIO_SHIFTCTRL_FJOIN_TX;
    pio->SM[sm_tx].SHIFTCTRL ^= PIO_SHIFTCTRL_FJOIN_TX;
    _purge_rx_fifo();
    _readbuf->clear();
    _writebuf->clear();
    _hd_echo_active = false;
    _sbus_rx.ofs = 0;
    _unlock_thread(basepri);
}

void PIORXDriver::_begin(uint32_t b, uint16_t rxSpace, uint16_t txSpace)
{
    if (_instance >= PIO_NUM_INSTANCES) {
        return;
    }

    if (b == 0) {
        // the caller wants the port at whatever rate it is running
        b = _active_baud != 0 ? _active_baud : 57600;
    }

// SERIAL_CONTROL commonly calls begin() repeatedly with unchanged parameters.
// Reinitializing PIO SMs on each packet disrupts RX/TX and can inject framing noise into loopback tests.
    const bool rxinv = option_is_set(Option::OPTION_RXINV);
    const bool hdplex = option_is_set(Option::OPTION_HDPLEX);
    if (_initialized && _active_baud == b && _active_rxinv == rxinv
        && _active_hdplex == hdplex && _active_stop_bits == _stop_bits) {
        return;
    }

    /*
      The floors UARTDriver::_begin() gives a hardware UART: 25 ms of receive
      at this baud rate, for a reader polling at 40 Hz, and room on transmit
      for any MAVLink frame. A MAVLink port asks for 128 and 256 bytes, and a
      266 byte FTP reply never fits in 256.

      Unlike UARTDriver's, the rings are sized at the first begin() only: the
      interrupt works on them between begins, so resizing would mean stopping
      the port around the allocation.
     */
    uint32_t min_rx = MAX(uint32_t(HAL_UART_MIN_RX_SIZE), b / (40U * 10U));
    uint32_t min_tx = HAL_UART_MIN_TX_SIZE;
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_500
    min_rx *= 2U;
    min_tx *= 2U;
#endif
    rxSpace = uint16_t(MAX(uint32_t(rxSpace), min_rx));
    txSpace = uint16_t(MAX(uint32_t(txSpace), min_tx));

    if (!ring_allocate(_readbuf, rxSpace) || !ring_allocate(_writebuf, txSpace)) {
        return;
    }

    if (!_upload_programs()) {
        // PIO1 belongs to something else; leaving the pins alone is the only
        // safe answer, and the broker has already said who won
        return;
    }

    if (_initialized) {
        _stop();
    }

    _hd_enabled = hdplex;

    _configure_gpio(cfg().tx_pin, true);
    if (!hdplex) {
        // in half duplex the receive pad is not ours; leave it as the hwdef
        // left it rather than routing a second pin to a state machine that is
        // now listening somewhere else
        _configure_gpio(cfg().rx_pin, false);
    }

    uint32_t int_div, frac_div;
    _calc_clkdiv(b, int_div, frac_div);

    _sbus_rx_prog = rxinv && (b == 100000U || b == 200000U);

    _start_tx_sm(int_div, frac_div);
    _start_rx_sm(int_div, frac_div);

// Start each session from a clean RX state.
// During clock/pin bring-up, the RX SM can capture transient bits
    // _enable_rx_irq() purges those. It also writes the interrupt enables
    // whole, so it shares the lock with _initialized: a _write() let in
    // between would have its transmit interrupt turned off again.
    const uint32_t basepri = _lock_thread();
    _initialized = true;
    _active_baud = b;
    _active_rxinv = rxinv;
    _active_hdplex = hdplex;
    _active_stop_bits = _stop_bits;
    _enable_rx_irq();
    _unlock_thread(basepri);
}

void PIORXDriver::_end()
{
    if (!_initialized) {
        return;
    }
    _stop();

    const uint32_t basepri = _lock_thread();
    // another thread may have opened the port again since _stop()
    if (!_initialized) {
        nvicDisableVector(cfg().irq_num);
        _active_baud = 0;
        _active_rxinv = false;
        _active_hdplex = false;
        _active_stop_bits = 0;
    }
    _unlock_thread(basepri);
}

void PIORXDriver::_flush()
{
    if (!_initialized) {
        return;
    }

    // Wait for the hardware FIFO/shift engine to become idle so callers that
    // require synchronous transmission semantics can force completion.
    const uint32_t start_ms = AP_HAL::millis();
    while (tx_pending() && (AP_HAL::millis() - start_ms) < 50U) {
        hal.scheduler->delay_microseconds(50);
    }
}

uint32_t PIORXDriver::_available()
{
    if (_initialized) {
        _poll_pio_errors();
    }
    if (!_initialized || !_readbuf) {
        return 0;
    }
    return _readbuf->available();
}

bool PIORXDriver::_discard_input()
{
    if (!_initialized || !_readbuf) {
        return false;
    }
// ByteBuffer::clear() (head=tail=0) is not ISR-safe
// the RX ISR also writes to _readbuf via _service_rx_fifo().
// _begin() does the same purge, also under the port lock.
    const uint32_t basepri = _lock_thread();
    {
        _purge_rx_fifo();
        _readbuf->clear();
    }
    _unlock_thread(basepri);
    return true;
}

ssize_t PIORXDriver::_read(uint8_t *buffer, uint16_t count)
{
    if (!_initialized || !_readbuf || !buffer) {
        return -1;
    }
    return (ssize_t)_readbuf->read(buffer, count);
}

void PIORXDriver::_drain_tx_fifo()
{
    if (!_writebuf || !_initialized) {
        return;
    }
    PIO_TypeDef *const pio = cfg().pio;
    const uint8_t      sm  = cfg().sm_tx;

    // Move as many bytes as the TX FIFO has free slots
    uint8_t byte;
    while (pio_tx_level(pio, sm) < PIO_TX_FIFO_DEPTH
           && _writebuf->read_byte(&byte)) {
        // in half duplex the byte comes back to us; see _hd_echo_check()
        if (_hd_enabled) {
            _hd_echo_active = true;
        }
        pio->TXF[sm] = (uint32_t)byte;
    }

    if (_writebuf->available() == 0) {
        *_inte_reg() &= ~PIO_INTE_TX_NOTFULL(sm);
    }
}

/*
  Buffer and return, the way UARTDriver::_write() does on the ST path - it
  takes its mutex, writes what fits and returns a possibly short count, and
  every byte reaches the wire from the transmit thread. Nothing waits.

  This used to push straight into the FIFO and spin on it for up to 20 ms a
  byte, because _drain_tx_fifo() existed but nothing ever called it, so a
  write with no follow-up would have sat in the ring for ever. Priming the
  FIFO here and arming the interrupt covers that case without blocking: the
  first eight bytes go immediately and the interrupt carries the rest.
 */
size_t PIORXDriver::_write(const uint8_t *buffer, size_t size)
{
    if (!_initialized || !_writebuf || buffer == nullptr || size == 0) {
        return 0;
    }
    if (_parity_requested) {
        if (!_parity_warned) {
            DEV_PRINTF("PIO%u: no parity on transmit, use a UART for SBUS output\n", unsigned(_instance));
            _parity_warned = true;
        }
        return 0;
    }

    size_t written;
    {
        WITH_SEMAPHORE(_write_mutex);
        if (!_initialized) {
            // stopped by _begin() or _end() since the check above
            return 0;
        }
        written = _writebuf->write(buffer, size);
    }

    // Start it moving now rather than waiting for the first interrupt, then
    // let the interrupt finish the job. Locked because _service_irq() drains
    // the same ring into the same FIFO, possibly on the other core: the drain
    // reads a byte and then writes it, and the interrupt draining in between
    // puts later bytes on the wire first.
    {
        const uint32_t basepri = _lock_thread();
        _drain_tx_fifo();
        // inside the lock as well: the drain clears PIO_INTE_TX_NOTFULL when it
        // empties the ring, so testing out here would re-arm it for nothing
        if (_initialized && _writebuf->available() > 0) {
            _enable_tx_irq();
        }
        _unlock_thread(basepri);
    }

#if HAL_UART_STATS_ENABLED
    _tx_stats_bytes += written;
#endif  // HAL_UART_STATS_ENABLED

    return written;
}

// --------------------------------------------------------------------------- AP_HAL::UARTDriver public virtual overrides ---------------------------------------------------------------------------

uint32_t PIORXDriver::txspace()
{
    if (!_initialized) {
        return 0;
    }
    // What a caller can hand _write() without it returning short: the ring's
    // own free space. Not the hardware FIFO depth - four bytes would leave
    // HAVE_PAYLOAD_SPACE permanently false and silently drop every MAVLink
    // message - and not the buffer size either, which overstates it by at
    // least one even when empty and by the whole backlog when it is not.
    if (_writebuf == nullptr) {
        return 0;
    }
    return _writebuf->space();
}

/*
  Three places a byte can still be outstanding, and the FIFO is only one of
  them. The ring matters now that _write() queues into it rather than pushing
  straight at the hardware, and the state machine matters because an empty
  FIFO says nothing about the byte currently being shifted: it is only
  finished once it has come back to the blocking pull, which is where it
  waits for work. Betaflight's isTxComplete_pio() tests the same two things.

  One bit of slack remains. Reaching the pull applies its side-set, so the
  stop bit starts there and runs for the eight cycles of the delay; a caller
  switching a half duplex line around the instant this returns false could
  clip it. Wait a bit time if that matters.
 */
bool PIORXDriver::tx_pending()
{
    if (!_initialized) {
        return false;
    }
    if (_writebuf != nullptr && _writebuf->available() > 0) {
        return true;
    }

    PIO_TypeDef *const pio = cfg().pio;
    const uint8_t      sm  = cfg().sm_tx;
    if (!(pio->FSTAT & (1u << (PIO_FSTAT_TXEMPTY_LSB + sm)))) {
        return true;
    }
    return pio->SM[sm].ADDR != (PIO_UART_TX_PROG_OFFSET + 1U);
}

/*
  The base class accepts nothing, which would leave SmartAudio's request for
  half duplex silently ignored on a port that can do it. Inversion, the
  half-duplex turnaround and the pull-downs all live in the pad and the state
  machine setup, so applying a change means going back through _begin(); the
  no-change guard there is defeated deliberately rather than reproducing the
  setup here.

  A pad pulls up unless a pull-down is asked for, and there is no DMA on this
  path, so the pull-up and DMA options are accepted and do nothing.
 */
bool PIORXDriver::_set_options(uint16_t options)
{
    const uint16_t supported = OPTION_RXINV | OPTION_TXINV | OPTION_HDPLEX
                             | OPTION_PULLDOWN_RX | OPTION_PULLUP_RX
                             | OPTION_PULLDOWN_TX | OPTION_PULLUP_TX
                             | OPTION_NODMA_RX | OPTION_NODMA_TX;
    const uint16_t changed = _last_options ^ options;
    _last_options = options;

    if (_initialized
        && (changed & (OPTION_RXINV | OPTION_TXINV | OPTION_HDPLEX
                       | OPTION_PULLDOWN_RX | OPTION_PULLDOWN_TX)) != 0) {
        const uint32_t baud = _active_baud;
        _active_baud = 0;
        _begin(baud, 0, 0);
    }

    return (options & ~supported) == 0;
}

/*
  Stop bits reach the wire through Y in the transmit program, which only
  _begin() loads, so a change on a running port goes back through it. With no
  change its guard returns at once.
 */
void PIORXDriver::_set_stop_bits(int n)
{
    _stop_bits = (n >= 2) ? 2 : 1;
    if (_initialized) {
        _begin(_active_baud, 0, 0);
    }
}

bool PIORXDriver::wait_timeout(uint16_t n, uint32_t timeout_ms)
{
    const uint32_t start = AP_HAL::millis();
    while (AP_HAL::millis() - start < timeout_ms) {
        if (_available() >= n) {
            return true;
        }
        hal.scheduler->delay_microseconds(100);
    }
    return _available() >= n;
}

#if HAL_UART_STATS_ENABLED
// same leading columns as UARTDriver::uart_info(); PIO has no noise flag or flow control
void PIORXDriver::uart_info(ExpandingString &str, StatsTracker &stats, const uint32_t dt_ms)
{
    const uint32_t tx_bytes = stats.tx.update(_tx_stats_bytes);
    const uint32_t rx_bytes = stats.rx.update(_rx_stats_bytes);
    const uint32_t rx_dropped_bytes = stats.rx_dropped.update(_rx_stats_dropped_bytes);

    // interrupt time since the last report; a byte landing between the read
    // and the reset is lost from these, which is fine for a load figure
    const uint32_t irq_us = _irq_stats_us;
    const uint32_t irq_max_us = _irq_stats_max_us;
    _irq_stats_us = 0;
    _irq_stats_max_us = 0;

    str.printf("PIO%u  TX =%8u RX =%8u TXBD=%6u RXBD=%6u RXDRP=%8u FE=%u OE=%u IRQ=%uus/s,max=%uus\n",
               unsigned(_instance),
               unsigned(tx_bytes),
               unsigned(rx_bytes),
               unsigned((tx_bytes * 10000) / dt_ms),
               unsigned((rx_bytes * 10000) / dt_ms),
               unsigned(rx_dropped_bytes),
               unsigned(_rx_stats_framing_errors),
               unsigned(_rx_stats_overruns),
               unsigned(irq_us * 1000.0f / dt_ms),
               unsigned(irq_max_us));
}

bool PIORXDriver::get_rx_stats(uint8_t instance, uint32_t &bytes, uint32_t &dropped,
                               uint32_t &overruns, uint32_t &framing)
{
    if (instance >= PIO_NUM_INSTANCES) {
        return false;
    }
    const PIORXDriver *d = _instances[instance];
    if (d == nullptr || !d->_initialized) {
        return false;
    }
    bytes = d->_rx_stats_bytes;
    dropped = d->_rx_stats_dropped_bytes;
    overruns = d->_rx_stats_overruns;
    framing = d->_rx_stats_framing_errors;
    return true;
}
#endif  // HAL_UART_STATS_ENABLED

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#endif // HAL_HAVE_PIO_UARTS
