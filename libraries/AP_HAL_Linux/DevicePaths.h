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
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Linux {

/*
  Map ArduPilot's logical SPI/I2C bus numbers to device paths.

  By default SPI bus B, chip select C opens /dev/spidevB.C and I2C bus N
  opens /dev/i2c-N. Adapters such as USB I/O bridges get a different
  number on every plug-in, so a board (define HAL_LINUX_DEVICE_PATHS) or
  the command line (--bus-path) can map a bus to a path instead:

      spi0.0=/dev/dln2/spidev-*
      i2c1=/dev/dln2/i2c-0123456789
      can0=can1

  A CAN entry names a SocketCAN network interface (glob allowed, looked
  up in /sys/class/net).

  Several entries are separated by commas. The path may be a glob pattern;
  the first match in sort order is used. A mapped bus whose path does not
  exist fails to open: there is no fallback to the numbered device, so a
  missing adapter never makes ArduPilot talk to another bus of the host.

  With HAL_LINUX_DEVICE_PATHS_STRICT 1 an unmapped bus is not opened at
  all (MISSING), so drivers that probe fixed bus numbers (e.g. AP_Notify
  on I2C bus 1) cannot reach the PC's own SMBus/DDC adapters.
 */
class DevicePaths {
public:
    enum class Result {
        NOT_MAPPED,     // use the default numbered device
        FOUND,          // path filled in
        MISSING,        // mapped, but nothing matches the path
    };

    // add one or more comma-separated entries; later entries replace
    // earlier ones with the same key. Returns false on a malformed entry.
    static bool add(const char *spec);

    static Result spi(uint16_t bus, uint16_t subdev, char *path, size_t len);
    static Result i2c(uint8_t bus, char *path, size_t len);
    // name is the network interface, e.g. "can0"
    static Result can(uint8_t index, char *name, size_t len);

    // print the table to stdout
    static void print();

private:
    static Result resolve(const char *key, char *path, size_t len);
    static bool add_one(const char *entry, size_t n);
    static void init_defaults();
};

}
