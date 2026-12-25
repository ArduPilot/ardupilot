#include "flash.h"

#define BASE 0x08000000U
#define SIZE (BOARD_FLASH_SIZE * 1024U)
#define CONTROL ((volatile uint32_t *)0x2001F000U)
#define POISON CONTROL[0]
#define SEVERITY CONTROL[1]
#define WORD_SIZE CONTROL[2]
#define RESULT CONTROL[3]
#define CASE CONTROL[4]
#define POISON2 CONTROL[5]
#define SEVERITY2 CONTROL[6]

#if defined(STM32H7A3xx)
#define NATIVE_WORD 16U
#define PAGE_SIZE (8U * 1024U)
#else
#define NATIVE_WORD 32U
#define PAGE_SIZE (128U * 1024U)
#endif

static void check(bool result)
{
    if (!result) {
        RESULT = 0xBAD00000U | CASE;
        while (true) {
            __WFI();
        }
    }
}

static void test_word(uint32_t address, uint32_t severity)
{
    uint8_t bytes[32];
    stm32_flash_clear_ecc_error();
    POISON = address;
    SEVERITY = severity;
    CASE++;
    bool ok = stm32_flash_read(address, bytes, NATIVE_WORD);
    check(ok == (severity != FLASH_SR_DBECCERR));
    check(stm32_flash_get_ecc_error()->status == severity);
    check(stm32_flash_get_ecc_error()->address == address);
    if (ok) {
        for (uint32_t i = 0; i < NATIVE_WORD; i++) {
            check(bytes[i] == 0xA5);
        }
    }
}

static void run(void)
{
    WORD_SIZE = NATIVE_WORD;
    uint8_t bytes[64];
    POISON = 0;
    POISON2 = 0;
    SEVERITY = 0;
    CASE = 1;
    check(stm32_flash_read(BASE + 3, bytes, sizeof(bytes)));
    for (uint32_t i = 0; i < sizeof(bytes); i++) {
        check(bytes[i] == 0xA5);
    }

    // Cover both ends of each physical page in the two logical storage sectors.
#if defined(STM32H7A3xx)
    const uint32_t pages = 4;
#else
    const uint32_t pages = 2;
#endif
    for (uint32_t i = 0; i < pages; i++) {
        uint32_t start = BASE + SIZE - (pages - i) * PAGE_SIZE;
        test_word(start, FLASH_SR_SNECCERR);
        test_word(start, FLASH_SR_DBECCERR);
        test_word(start + PAGE_SIZE - NATIVE_WORD, FLASH_SR_SNECCERR);
        test_word(start + PAGE_SIZE - NATIVE_WORD, FLASH_SR_DBECCERR);
    }

    test_word(BASE, FLASH_SR_SNECCERR);
    test_word(BASE, FLASH_SR_DBECCERR);
#if BOARD_FLASH_SIZE > 1024
    POISON = BASE + 1024U * 1024U;
    SEVERITY = FLASH_SR_DBECCERR;
    CASE++;
    check(!stm32_flash_read(POISON - 16, bytes, 32));
    check(stm32_flash_get_ecc_error()->address == POISON);
#endif

#if defined(STM32H7A3xx)
    // Both flashwords share a cache line, but have independent ECC status.
    stm32_flash_clear_ecc_error();
    POISON = BASE;
    SEVERITY = FLASH_SR_SNECCERR;
    POISON2 = BASE + NATIVE_WORD;
    SEVERITY2 = FLASH_SR_DBECCERR;
    CASE++;
    check(!stm32_flash_read(BASE, bytes, 2 * NATIVE_WORD));
    check(stm32_flash_get_ecc_error()->status == FLASH_SR_DBECCERR);
    check(stm32_flash_get_ecc_error()->address == POISON2);
    POISON2 = 0;
#endif

    // A previous correctable error must not hide a later uncorrectable one.
    stm32_flash_clear_ecc_error();
    POISON = BASE;
    SEVERITY = FLASH_SR_SNECCERR;
    CASE++;
    check(stm32_flash_read(BASE, bytes, 1));
    POISON = BASE + SIZE - NATIVE_WORD;
    SEVERITY = FLASH_SR_DBECCERR;
    check(!stm32_flash_read(POISON, bytes, 1));
    check(stm32_flash_get_ecc_error()->status == FLASH_SR_DBECCERR);
    check(stm32_flash_get_ecc_error()->address == POISON);

    // A poisoned adjacent native word must not affect a read that misses it.
    POISON = BASE + NATIVE_WORD;
    CASE++;
    check(stm32_flash_read(BASE, bytes, NATIVE_WORD));

    // The scan must check the final native word, including its last chunk.
    POISON = BASE + SIZE - NATIVE_WORD;
    SEVERITY = FLASH_SR_DBECCERR;
    CASE++;
    check(!stm32_flash_check_ecc(BASE + SIZE - 96, 96));
    check(stm32_flash_get_ecc_error()->address == POISON);

    // Caller interrupt state must survive both successful and failing reads.
    for (uint32_t p = 0; p < 2; p++) {
        for (uint32_t f = 0; f < 2; f++) {
            for (uint32_t ignore = 0; ignore < 2; ignore++) {
                for (uint32_t error = 0; error < 2; error++) {
                    POISON = error ? BASE : 0;
                    SEVERITY = FLASH_SR_DBECCERR;
                    SCB->CCR = (SCB->CCR & ~SCB_CCR_BFHFNMIGN_Msk) |
                               (ignore ? SCB_CCR_BFHFNMIGN_Msk : 0);
                    __set_PRIMASK(p);
                    __set_FAULTMASK(f);
                    CASE++;
                    bool ok = stm32_flash_read(BASE, bytes, 1);
                    check(ok == !error);
                    check(__get_PRIMASK() == p && __get_FAULTMASK() == f);
                    check(((SCB->CCR & SCB_CCR_BFHFNMIGN_Msk) != 0) == (ignore != 0));
                    __set_FAULTMASK(0);
                    __set_PRIMASK(0);
                }
            }
        }
    }

    CASE++;
    check(!stm32_flash_read(BASE - 1, bytes, 1));
    check(!stm32_flash_check_ecc(BASE + SIZE - 32, 33));
    check(!stm32_flash_check_ecc(BASE, UINT32_MAX));
    RESULT = 0x600D0000U | CASE;
    while (true) {
        __WFI();
    }
}

__attribute__((section(".vectors"), used))
const uintptr_t vectors[] = { 0x2001E000U, (uintptr_t)run };
