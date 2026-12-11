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
#include "DevicePaths.h"

#include <glob.h>
#include <stdio.h>
#include <string.h>

#include <AP_HAL/AP_HAL.h>

namespace Linux {

#ifndef HAL_LINUX_DEVICE_PATHS_STRICT
#define HAL_LINUX_DEVICE_PATHS_STRICT 0
#endif

#define DEVICE_PATHS_MAX 16
#define DEVICE_PATHS_KEY_LEN 16
#define DEVICE_PATHS_PATH_LEN 128

struct DevicePathEntry {
    char key[DEVICE_PATHS_KEY_LEN];
    char path[DEVICE_PATHS_PATH_LEN];
};

static DevicePathEntry entries[DEVICE_PATHS_MAX];
static uint8_t num_entries;
static bool defaults_loaded;

void DevicePaths::init_defaults()
{
    if (defaults_loaded) {
        return;
    }
    defaults_loaded = true;
#ifdef HAL_LINUX_DEVICE_PATHS
    if (!add(HAL_LINUX_DEVICE_PATHS)) {
        fprintf(stderr, "DevicePaths: bad HAL_LINUX_DEVICE_PATHS \"%s\"\n",
                HAL_LINUX_DEVICE_PATHS);
    }
#endif
}

bool DevicePaths::add_one(const char *entry, size_t n)
{
    const char *eq = (const char *)memchr(entry, '=', n);
    if (eq == nullptr) {
        return false;
    }
    const size_t klen = eq - entry;
    const size_t plen = n - klen - 1;
    if (klen == 0 || klen >= DEVICE_PATHS_KEY_LEN ||
        plen == 0 || plen >= DEVICE_PATHS_PATH_LEN) {
        return false;
    }

    // only spiB.C and i2cN keys
    unsigned a, b;
    char key[DEVICE_PATHS_KEY_LEN];
    char tail;
    memcpy(key, entry, klen);
    key[klen] = '\0';
    if (!(sscanf(key, "spi%u.%u%c", &a, &b, &tail) == 2 ||
          sscanf(key, "i2c%u%c", &a, &tail) == 1 ||
          sscanf(key, "can%u%c", &a, &tail) == 1)) {
        return false;
    }

    DevicePathEntry *e = nullptr;
    for (uint8_t i = 0; i < num_entries; i++) {
        if (strcmp(entries[i].key, key) == 0) {
            e = &entries[i];
            break;
        }
    }
    if (e == nullptr) {
        if (num_entries >= DEVICE_PATHS_MAX) {
            return false;
        }
        e = &entries[num_entries++];
    }
    memcpy(e->key, key, klen + 1);
    memcpy(e->path, eq + 1, plen);
    e->path[plen] = '\0';
    return true;
}

bool DevicePaths::add(const char *spec)
{
    // the hwdef table goes first so that the command line can override it
    if (spec != nullptr) {
        init_defaults();
    }
    if (spec == nullptr || spec[0] == '\0') {
        return true;
    }
    bool ok = true;
    const char *p = spec;
    while (*p) {
        const char *comma = strchr(p, ',');
        const size_t n = comma ? (size_t)(comma - p) : strlen(p);
        if (n > 0 && !add_one(p, n)) {
            fprintf(stderr, "DevicePaths: bad entry \"%.*s\"\n", (int)n, p);
            ok = false;
        }
        p += n;
        if (*p == ',') {
            p++;
        }
    }
    return ok;
}

DevicePaths::Result DevicePaths::resolve(const char *key, char *path, size_t len)
{
    init_defaults();

    const DevicePathEntry *e = nullptr;
    for (uint8_t i = 0; i < num_entries; i++) {
        if (strcmp(entries[i].key, key) == 0) {
            e = &entries[i];
            break;
        }
    }
    if (e == nullptr) {
#if HAL_LINUX_DEVICE_PATHS_STRICT
        snprintf(path, len, "(%s not mapped)", key);
        return Result::MISSING;
#else
        return Result::NOT_MAPPED;
#endif
    }

    // CAN entries name a network interface, looked up in sysfs
    const bool netdev = strncmp(key, "can", 3) == 0;
    char pattern[DEVICE_PATHS_PATH_LEN + 20];
    snprintf(pattern, sizeof(pattern), "%s%s", netdev ? "/sys/class/net/" : "", e->path);

    glob_t g {};
    // glob() sorts matches by default; a path without wildcards matches
    // itself only if it exists
    if (glob(pattern, 0, nullptr, &g) != 0 || g.gl_pathc == 0) {
        globfree(&g);
        snprintf(path, len, "%s", e->path);
        return Result::MISSING;
    }
    const char *match = g.gl_pathv[0];
    if (netdev) {
        const char *slash = strrchr(match, '/');
        match = slash ? slash + 1 : match;
    }
    snprintf(path, len, "%s", match);
    globfree(&g);
    return Result::FOUND;
}

DevicePaths::Result DevicePaths::spi(uint16_t bus, uint16_t subdev, char *path, size_t len)
{
    char key[DEVICE_PATHS_KEY_LEN];
    snprintf(key, sizeof(key), "spi%u.%u", (unsigned)bus, (unsigned)subdev);
    return resolve(key, path, len);
}

DevicePaths::Result DevicePaths::i2c(uint8_t bus, char *path, size_t len)
{
    char key[DEVICE_PATHS_KEY_LEN];
    snprintf(key, sizeof(key), "i2c%u", (unsigned)bus);
    return resolve(key, path, len);
}

DevicePaths::Result DevicePaths::can(uint8_t index, char *name, size_t len)
{
    char key[DEVICE_PATHS_KEY_LEN];
    snprintf(key, sizeof(key), "can%u", (unsigned)index);
    return resolve(key, name, len);
}

void DevicePaths::print()
{
    init_defaults();
    for (uint8_t i = 0; i < num_entries; i++) {
        char path[256];
        const char *k = entries[i].key;
        Result r = Result::MISSING;
        unsigned a, b;
        if (sscanf(k, "spi%u.%u", &a, &b) == 2) {
            r = spi(a, b, path, sizeof(path));
        } else if (sscanf(k, "i2c%u", &a) == 1) {
            r = i2c(a, path, sizeof(path));
        } else if (sscanf(k, "can%u", &a) == 1) {
            r = can(a, path, sizeof(path));
        }
        printf("bus %s -> %s (%s)\n", k, entries[i].path,
               r == Result::FOUND ? path : "not present");
    }
    fflush(stdout);
}

}
