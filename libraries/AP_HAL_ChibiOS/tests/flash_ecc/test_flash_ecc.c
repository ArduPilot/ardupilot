/*
  Host register model for the flash.c read/scan implementation.
  This cannot establish real Cortex-M7 bus-fault suppression.
 */

#define _GNU_SOURCE
#include "flash.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#define FLASH_BASE 0x08000000U
#define FLASH_SIZE (BOARD_FLASH_SIZE * 1024U)
#define FLASHWORD_SIZE 32U

bool test_storage_contains(uint32_t addr, uint32_t count);

uint32_t stm32_flash_getpageaddr(uint32_t page)
{
    return FLASH_BASE + page * 128U * 1024U;
}

uint32_t stm32_flash_getpagesize(uint32_t page)
{
    (void)page;
    return 128U * 1024U;
}

struct test_flash_registers test_flash;
struct test_scb_registers test_scb;
static uint32_t primask, faultmask;
static uint32_t poison_address, poison_status, read_address;
static uint32_t invalidations;
static bool reading;

uint32_t __get_PRIMASK(void)
{
    return primask;
}
uint32_t __get_FAULTMASK(void)
{
    return faultmask;
}
void __set_PRIMASK(uint32_t value)
{
    primask = value;
}
void __set_FAULTMASK(uint32_t value)
{
    faultmask = value;
}
void __disable_irq(void)
{
    primask = 1;
}
void __ISB(void) {}

void SCB_InvalidateDCache_by_Addr(void *addr, int32_t size)
{
    assert(primask == 1 && faultmask == 1);
    assert((SCB->CCR & SCB_CCR_BFHFNMIGN_Msk) != 0);
    assert(size == 32 && ((uintptr_t)addr & 31U) == 0);
    read_address = (uintptr_t)addr;
    if (read_address < FLASH_BASE + 1024U * 1024U) {
        assert(FLASH->CCR1 == (FLASH_SR_DBECCERR | FLASH_SR_SNECCERR));
        FLASH->SR1 = 0;
    } else {
        assert(FLASH->CCR2 == (FLASH_SR_DBECCERR | FLASH_SR_SNECCERR));
        FLASH->SR2 = 0;
    }
    invalidations++;
    reading = true;
}

void __DSB(void)
{
    if (!reading) {
        return;
    }
    assert(primask == 1 && faultmask == 1);
    reading = false;
    if (poison_address < read_address || poison_address - read_address >= 32) {
        return;
    }
    uint32_t bank_base = FLASH_BASE;
    volatile uint32_t *SR = &FLASH->SR1;
    volatile uint32_t *FA = &FLASH->ECC_FA1;
    if (poison_address >= FLASH_BASE + 1024U * 1024U) {
        bank_base += 1024U * 1024U;
        SR = &FLASH->SR2;
        FA = &FLASH->ECC_FA2;
    }
    *SR = poison_status;
    *FA = (poison_address - bank_base) / FLASHWORD_SIZE;
}

static void reset_model(void)
{
    memset(&test_flash, 0, sizeof(test_flash));
    memset(&test_scb, 0, sizeof(test_scb));
    primask = faultmask = 0;
    poison_address = poison_status = 0;
    invalidations = 0;
    reading = false;
    stm32_flash_clear_ecc_error();
}

int main(void)
{
    void *flash = mmap((void *)(uintptr_t)FLASH_BASE, FLASH_SIZE, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(flash == (void *)(uintptr_t)FLASH_BASE);
    memset(flash, 0xA5, FLASH_SIZE);
    uint8_t buf[96];

    const uint32_t storage_start = stm32_flash_getpageaddr(STORAGE_FLASH_PAGE);
    assert(!test_storage_contains(storage_start - 32, 32));
    assert(!test_storage_contains(storage_start - 16, 32));
    assert(test_storage_contains(storage_start, 32));
    assert(test_storage_contains(FLASH_BASE + FLASH_SIZE - 32, 32));
    assert(!test_storage_contains(FLASH_BASE + FLASH_SIZE - 16, 32));
    assert(!test_storage_contains(FLASH_BASE + FLASH_SIZE, 1));
    assert(!test_storage_contains(storage_start, UINT32_MAX));

    reset_model();
    assert(stm32_flash_read(FLASH_BASE + 3, buf, 39));
    assert(memcmp(buf, (uint8_t *)flash + 3, 39) == 0);
    assert(invalidations == 2);

    // The final native word of the final scan chunk must not be missed.
    reset_model();
    poison_address = FLASH_BASE + FLASH_SIZE - FLASHWORD_SIZE;
    poison_status = FLASH_SR_DBECCERR;
    assert(!stm32_flash_check_ecc(FLASH_BASE + FLASH_SIZE - 96, 96));
    assert(invalidations == 3);
    assert(stm32_flash_get_ecc_error()->address == poison_address);
    assert(stm32_flash_get_ecc_error()->status == FLASH_SR_DBECCERR);

    reset_model();
    poison_address = FLASH_BASE + FLASH_SIZE - FLASHWORD_SIZE;
    poison_status = FLASH_SR_SNECCERR;
    assert(stm32_flash_read(FLASH_BASE + FLASH_SIZE - 32, buf, 32));
    assert(memcmp(buf, (uint8_t *)flash + FLASH_SIZE - 32, 32) == 0);
    assert(stm32_flash_get_ecc_error()->address == poison_address);

#if BOARD_FLASH_SIZE > 1024
    reset_model();
    poison_address = FLASH_BASE + 1024U * 1024U;
    poison_status = FLASH_SR_DBECCERR;
    assert(!stm32_flash_read(poison_address - 32, buf, 64));
    assert(invalidations == 2);
    assert(stm32_flash_get_ecc_error()->address == poison_address);
#endif

    // Preserve both previously masked and previously unmasked caller states.
    for (uint32_t p = 0; p < 2; p++) {
        for (uint32_t f = 0; f < 2; f++) {
            for (uint32_t ignore = 0; ignore < 2; ignore++) {
                reset_model();
                primask = p;
                faultmask = f;
                SCB->CCR = 0x20U | (ignore ? SCB_CCR_BFHFNMIGN_Msk : 0);
                const uint32_t old_ccr = SCB->CCR;
                poison_address = FLASH_BASE;
                poison_status = FLASH_SR_DBECCERR;
                assert(!stm32_flash_read(FLASH_BASE, buf, 32));
                assert(primask == p && faultmask == f && SCB->CCR == old_ccr);
            }
        }
    }

    reset_model();
    assert(!stm32_flash_read(FLASH_BASE - 1, buf, 1));
    assert(!stm32_flash_check_ecc(FLASH_BASE + FLASH_SIZE - 32, 33));
    assert(!stm32_flash_check_ecc(FLASH_BASE, UINT32_MAX));
    assert(invalidations == 0);
    assert(munmap(flash, FLASH_SIZE) == 0);
    printf("flash ECC register-model tests passed\n");
    return 0;
}
