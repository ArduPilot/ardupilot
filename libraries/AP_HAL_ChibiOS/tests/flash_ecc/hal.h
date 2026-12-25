#pragma once

#include <stdbool.h>
#include <stdint.h>

#define STM32H7 1
#define STM32H743xx 1
#ifndef BOARD_FLASH_SIZE
#define BOARD_FLASH_SIZE 2048
#endif
#define STORAGE_FLASH_PAGE (BOARD_FLASH_SIZE / 128 - 2)

#define FLASH_SR_SNECCERR (1U << 25)
#define FLASH_SR_DBECCERR (1U << 26)
#define FLASH_CCR_CLR_SNECCERR FLASH_SR_SNECCERR
#define FLASH_CCR_CLR_DBECCERR FLASH_SR_DBECCERR
#define FLASH_ECC_FA_FAIL_ECC_ADDR 0xFFFFU
#define SCB_CCR_BFHFNMIGN_Msk (1U << 8)

struct test_flash_registers {
    volatile uint32_t SR1, CCR1, ECC_FA1;
    volatile uint32_t SR2, CCR2, ECC_FA2;
};
struct test_scb_registers {
    volatile uint32_t CCR;
};
extern struct test_flash_registers test_flash;
extern struct test_scb_registers test_scb;
#define FLASH (&test_flash)
#define SCB (&test_scb)

uint32_t __get_PRIMASK(void);
uint32_t __get_FAULTMASK(void);
void __set_PRIMASK(uint32_t value);
void __set_FAULTMASK(uint32_t value);
void __disable_irq(void);
void __DSB(void);
void __ISB(void);
void SCB_InvalidateDCache_by_Addr(void *addr, int32_t size);
