/*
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

   emulated spare flash pages for SITL
 */

#include "Flash.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_HAL_FLASH_SPARE_PAGES_ENABLED

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "AP_HAL_SITL.h"

// not flash.bin, which is what a download of @SYS/flash.bin saves as
#define SITL_FLASH_FILE "spare_flash.bin"
static constexpr uint32_t FLASH_SIZE = 8 * 128 * 1024;

void HALSITL::Flash::wipe()
{
    if (unlink(SITL_FLASH_FILE) != 0 && errno != ENOENT) {
        ::printf("SITL flash: cannot delete %s: %s\n", SITL_FLASH_FILE, strerror(errno));
    }
}

/*
  A mapping that does not land at the fixed address leaves the flash
  unavailable, rather than giving pages whose addresses are wrong.
 */
bool HALSITL::Flash::init()
{
    static_assert(FLASH_SIZE == SECTOR_SIZE * NUM_SECTORS, "flash size");
    WITH_SEMAPHORE(sem);
    if (init_done) {
        return mem != nullptr;
    }
    init_done = true;
    // a new file is erased before it is mapped, so a failed mapping
    // cannot leave one that reads as programmed, and deleted again if the
    // erase fails; anything else of the name must be a file of the right
    // size, and is otherwise left for the user to delete
    int fd = open(SITL_FLASH_FILE, O_RDWR|O_CLOEXEC);
    if (fd == -1 && errno == ENOENT) {
        fd = open(SITL_FLASH_FILE, O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC, 0644);
        if (fd == -1) {
            ::printf("SITL flash: cannot create %s\n", SITL_FLASH_FILE);
            return false;
        }
        uint8_t erased[1024];
        memset(erased, 0xFF, sizeof(erased));
        bool ok = true;
        for (uint32_t ofs = 0; ok && ofs < FLASH_SIZE; ofs += sizeof(erased)) {
            ok = pwrite(fd, erased, sizeof(erased), ofs) == ssize_t(sizeof(erased));
        }
        if (!ok) {
            close(fd);
            unlink(SITL_FLASH_FILE);
            ::printf("SITL flash: cannot erase %s\n", SITL_FLASH_FILE);
            return false;
        }
    } else if (fd == -1) {
        ::printf("SITL flash: cannot open %s\n", SITL_FLASH_FILE);
        return false;
    } else {
        struct stat st;
        if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size != off_t(FLASH_SIZE)) {
            close(fd);
            ::printf("SITL flash: %s is not a %u byte file; delete it to start again\n", SITL_FLASH_FILE, unsigned(FLASH_SIZE));
            return false;
        }
    }
    void *p = mmap((void *)BASE_ADDR, FLASH_SIZE, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) {
        ::printf("SITL flash: cannot map %s\n", SITL_FLASH_FILE);
        return false;
    }
    if (p != (void *)BASE_ADDR) {
        munmap(p, FLASH_SIZE);
        ::printf("SITL flash: 0x%lx is taken, no spare flash\n", (unsigned long)BASE_ADDR);
        return false;
    }
    mem = (uint8_t *)p;
    return true;
}

bool HALSITL::Flash::allow_writes(uint32_t ofs, uint32_t count, bool allow)
{
    // mprotect() takes whole host pages
    const uint32_t host_page = uint32_t(sysconf(_SC_PAGESIZE));
    const uint32_t start = ofs - ofs % host_page;
    const uint32_t end = MIN(FLASH_SIZE, (ofs + count + host_page - 1) / host_page * host_page);
    return mprotect(&mem[start], end - start, allow ? PROT_READ|PROT_WRITE : PROT_READ) == 0;
}

uint32_t HALSITL::Flash::getnumpages(void)
{
    return init() ? NUM_SECTORS : 0;
}

uint32_t HALSITL::Flash::getpageaddr(uint32_t page)
{
    if (page >= NUM_SECTORS || !init()) {
        return 0;
    }
    return uint32_t(BASE_ADDR + page * SECTOR_SIZE);
}

bool HALSITL::Flash::erasepage(uint32_t page)
{
    if (!init()) {
        return false;
    }
    WITH_SEMAPHORE(sem);
    if (page >= NUM_SECTORS || !allow_writes(page * SECTOR_SIZE, SECTOR_SIZE, true)) {
        return false;
    }
    memset(&mem[page * SECTOR_SIZE], 0xFF, SECTOR_SIZE);
    return allow_writes(page * SECTOR_SIZE, SECTOR_SIZE, false);
}

/*
  As on an H7: flash words are written in order, a word that already
  holds the data is skipped, and the write stops at the first word that
  differs and is not erased, leaving the words before it written.
 */
bool HALSITL::Flash::write(uint32_t addr, const void *buf, uint32_t count)
{
    if (!init()) {
        return false;
    }
    WITH_SEMAPHORE(sem);
    if (addr < BASE_ADDR || (addr % WRITE_SIZE) != 0 || (count % WRITE_SIZE) != 0 ||
        addr - BASE_ADDR > FLASH_SIZE || count > FLASH_SIZE - (addr - BASE_ADDR)) {
        return false;
    }
    const uint32_t start = addr - BASE_ADDR;
    uint8_t *dest = &mem[start];
    const uint8_t *src = (const uint8_t *)buf;
    if (!allow_writes(start, count, true)) {
        return false;
    }
    bool ok = true;
    for (uint32_t ofs = 0; ok && ofs < count; ofs += WRITE_SIZE) {
        if (memcmp(&dest[ofs], &src[ofs], WRITE_SIZE) == 0) {
            continue;
        }
        for (uint32_t i = 0; ok && i < WRITE_SIZE; i++) {
            ok = dest[ofs + i] == 0xFF;
        }
        if (ok) {
            memcpy(&dest[ofs], &src[ofs], WRITE_SIZE);
        }
    }
    return allow_writes(start, count, false) && ok;
}

bool HALSITL::Flash::ispageerased(uint32_t page)
{
    if (!init() || page >= NUM_SECTORS) {
        return false;
    }
    WITH_SEMAPHORE(sem);
    for (uint32_t i = 0; i < SECTOR_SIZE; i++) {
        if (mem[page * SECTOR_SIZE + i] != 0xFF) {
            return false;
        }
    }
    return true;
}

// no firmware, storage or crash dumps live here, so every page is spare
bool HALSITL::Flash::get_spare_pages(uint32_t &first_page, uint32_t &num_pages)
{
    if (!init()) {
        return false;
    }
    first_page = 0;
    num_pages = NUM_SECTORS;
    return true;
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_HAL_FLASH_SPARE_PAGES_ENABLED
