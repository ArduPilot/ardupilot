// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#define PLATFORM_NAME "TI MSPM0G3519"
#define HAL_LLD_SELECT_SPI_V2 TRUE
#ifdef __cplusplus
extern "C" {
#endif
void hal_lld_init(void);
uint64_t mspm0_time_us(void);
extern uint32_t mspm0_core_clock_hz;
static inline halfreq_t hal_lld_get_clock_point(halclkpt_t point)
{
    return point == 0 ? mspm0_core_clock_hz : 0U;
}
#ifdef __cplusplus
}
#endif
