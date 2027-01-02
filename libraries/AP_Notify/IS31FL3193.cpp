/*
  IS31FL3193 I2C driver
*/
/*
   Copyright (C) 2026 Pixon Technologies Corporation

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/* LED driver for IS31FL3193 */

#include "IS31FL3193.h"

#if AP_NOTIFY_IS31FL3193_ENABLED

#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

#define IS31FL3193_LED_BRIGHT  255    // full brightness
#define IS31FL3193_LED_MEDIUM  170    // medium brightness
#define IS31FL3193_LED_DIM     85     // dim
#define IS31FL3193_LED_OFF     0      // off

/*
  Register numbers and bit fields are from the IS31FL3193 datasheet, Rev. D,
  03/28/2024. The part is close to but not compatible with the IS31FL3195 the
  neighbouring driver handles: different address, different register map, and no
  read support at all.
 */
enum class Register {
    SHUTDOWN        = 0x00,  // table 3
    LED_MODE        = 0x02,  // table 5
    CURRENT_SETTING = 0x03,  // table 6
    PWM_OUT1        = 0x04,  // table 7, 0x04..0x06 auto increment
    DATA_UPDATE     = 0x07,  // latches 0x04..0x06 and 0x1d
    LED_CONTROL     = 0x1d,  // table 11
};

#define IS31FL3193_SHUTDOWN_SSD_SHUTDOWN   0x01       // D0 = 1, the power on default
#define IS31FL3193_SHUTDOWN_EN_ALL_NORMAL  (1U << 5)  // D5 = 1 enables all channels, D0 = 0 leaves shutdown
#define IS31FL3193_LED_MODE_PWM_CONTROL    0x00       // D5 = 0, PWM instead of one shot
#define IS31FL3193_CURRENT_SETTING_5MA     (0x2 << 2) // D4:D2 = 010, the lowest step
#define IS31FL3193_LED_CONTROL_OUT_ALL     0x07       // D2:D0 = OUT3:OUT1, all on
#define IS31FL3193_DATA_UPDATE_KEY         0x00       // the datasheet asks for 0x00

// how often the configuration and colour are re-sent while the colour is steady
#define IS31FL3193_RESEND_INTERVAL_MS      1000

IS31FL3193::IS31FL3193(uint8_t bus, uint8_t addr)
    : RGBLed(IS31FL3193_LED_OFF, IS31FL3193_LED_BRIGHT, IS31FL3193_LED_MEDIUM, IS31FL3193_LED_DIM)
    , _bus(bus)
    , _addr(addr)
{
}

bool IS31FL3193::init(void)
{
    _dev = hal.i2c_mgr->get_device_ptr(_bus, _addr);
    if (!_dev) {
        return false;
    }
    WITH_SEMAPHORE(_dev->get_semaphore());

    _dev->set_retries(10);

    /*
      The part only supports write operations, so there is no identification
      register to read back: a read is always met with a NAK. Write the
      shutdown register with the value it holds after power on instead. A part
      that is there acknowledges, one that is not turns the transfer into an
      error. A part still running from before a reboot is put back into
      shutdown by this, and write_leds() below brings it out again.

      Do not probe by writing the reset register at 0x2f: the part resets on that
      write and stops acknowledging part way through it, which reads as absent.
     */
    if (!_dev->write_register(uint8_t(Register::SHUTDOWN), IS31FL3193_SHUTDOWN_SSD_SHUTDOWN)) {
        return false;
    }

    // bring the part up showing nothing. rgb starts at off, and write_leds()
    // carries the whole configuration, so there is nothing else to set up here
    if (!write_leds()) {
        return false;
    }

    _dev->set_retries(1);

    // update at 50Hz
    _dev->register_periodic_callback(20000, FUNCTOR_BIND_MEMBER(&IS31FL3193::_timer, void));

    return true;
}

// set_rgb - set color as a combination of red, green and blue values
bool IS31FL3193::hw_set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    rgb[0] = red;
    rgb[1] = green;
    rgb[2] = blue;
    _need_update = true;
    return true;
}

bool IS31FL3193::write_leds(void)
{
    /*
      The configuration is re-sent with every colour, not just once at startup.
      Software shutdown is the state this part powers up in, so any reset of it
      puts it back there and the LED goes dark. The part can not be read, so
      the driver has no way to notice. _timer() calls this at least once a
      second, which brings the LED back.
     */
    if (!_dev->write_register(uint8_t(Register::SHUTDOWN), IS31FL3193_SHUTDOWN_EN_ALL_NORMAL) ||
        !_dev->write_register(uint8_t(Register::LED_MODE), IS31FL3193_LED_MODE_PWM_CONTROL) ||
        !_dev->write_register(uint8_t(Register::CURRENT_SETTING), IS31FL3193_CURRENT_SETTING_5MA) ||
        !_dev->write_register(uint8_t(Register::LED_CONTROL), IS31FL3193_LED_CONTROL_OUT_ALL)) {
        return false;
    }

    /*
      One auto incrementing write covers OUT1..OUT3. The board this part is used
      on drives the blue die from OUT1, red from OUT2 and green from OUT3, so
      this is not RGB order.
     */
    const uint8_t pwm[] = {
        uint8_t(Register::PWM_OUT1),
        rgb[2],
        rgb[0],
        rgb[1],
    };
    if (!_dev->transfer(pwm, sizeof(pwm), nullptr, 0)) {
        return false;
    }

    // 0x04..0x06 and 0x1d do not take effect until this write, so it latches
    // both the configuration above and the colour in one go
    return _dev->write_register(uint8_t(Register::DATA_UPDATE), IS31FL3193_DATA_UPDATE_KEY);
}

void IS31FL3193::_timer(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (!_need_update && now_ms - _last_write_ms < IS31FL3193_RESEND_INTERVAL_MS) {
        return;
    }
    _last_write_ms = now_ms;

    // clear the request before writing, so a colour set while the write is in
    // flight raises it again and goes out on the next tick. Raise it again on
    // a failed write too: RGBLed takes hw_set_rgb()'s word for what the LED
    // is showing and will not ask again for a colour it thinks is already
    // up, so dropping the request would strand the LED until the next
    // colour change
    _need_update = false;
    if (!write_leds()) {
        _need_update = true;
    }
}

#endif  // AP_NOTIFY_IS31FL3193_ENABLED
