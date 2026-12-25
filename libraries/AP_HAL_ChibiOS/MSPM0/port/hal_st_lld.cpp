// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"
#include "RgbStatus.h"
namespace {
volatile uint32_t requested=NodeRGB::red;
uint32_t ticks, previous;
}
void NodeRGB::update(uint32_t ms,unsigned fix,bool can_ok,bool mag_ok)
{
    requested=status(ms,fix,can_ok,mag_ok);
}

void st_lld_init(void)
{
    // LED2 J19/J20/J21. GPIOB is already powered by hal_lld_init.
    DL_GPIO_initDigitalOutput(IOMUX_PINCM50);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM57);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM58);
    DL_GPIO_clearPins(GPIOB,NodeRGB::white);
    DL_GPIO_enableOutput(GPIOB,NodeRGB::white);
    if (SysTick_Config(mspm0_core_clock_hz / OSAL_ST_FREQUENCY)) {
        osalSysHalt("SysTick reload");
    }
}

OSAL_IRQ_HANDLER(SysTick_Handler)
{
    OSAL_IRQ_PROLOGUE();
    osalSysLockFromISR();
    // Only masked set/clear operations, never touch PB16 (transceiver STB).
    const uint32_t next=NodeRGB::drive(ticks,requested);
    if (next!=previous) {
        DL_GPIO_clearPins(GPIOB,previous & ~next);
        DL_GPIO_setPins(GPIOB,next & ~previous);
        previous=next;
    }
    if (++ticks==0U) { ticks=8000U; }
    osalOsTimerHandlerI();
    osalSysUnlockFromISR();
    OSAL_IRQ_EPILOGUE();
}
