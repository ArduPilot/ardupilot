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
 *
 * Code by Andrew Tridgell and Siddharth Bharat Purohit
 */
#include <stdarg.h>
#include <stdlib.h>
#include <stdio.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/system.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_InternalError/AP_InternalError.h>
#include "hwdef/common/watchdog.h"
#include "hwdef/common/stm32_util.h"
#include <AP_Vehicle/AP_Vehicle_Type.h>
#if AP_CRASHDUMP_ENABLED
#include "CrashCatcher.h"
#endif
#include <ch.h>
#include "hal.h"
#include <hrt.h>

// we rely on systimestamp_t for 64 bit timestamps
static_assert(sizeof(uint64_t) == sizeof(systimestamp_t), "unexpected systimestamp_t size");

#define STR(x) #x
#define XSTR(x) STR(x)

#if CH_CFG_ST_RESOLUTION == 16
static_assert(sizeof(systime_t) == 2, "expected 16 bit systime_t");
#elif CH_CFG_ST_RESOLUTION == 32
static_assert(sizeof(systime_t) == 4, "expected 32 bit systime_t");
#endif
static_assert(sizeof(systime_t) == sizeof(sysinterval_t), "expected systime_t same size as sysinterval_t");

#if defined(HAL_EXPECTED_SYSCLOCK)
#ifdef STM32_SYS_CK
static_assert(HAL_EXPECTED_SYSCLOCK == STM32_SYS_CK, "unexpected STM32_SYS_CK value got " XSTR(STM32_HCLK) " expected " XSTR(HAL_EXPECTED_SYSCLOCK));
#elif defined(STM32_HCLK)
static_assert(HAL_EXPECTED_SYSCLOCK == STM32_HCLK, "unexpected STM32_HCLK value got " XSTR(STM32_HCLK) " expected " XSTR(HAL_EXPECTED_SYSCLOCK));
#elif !defined(RP2350)
#error "unknown system clock"
#endif
#endif

// debug variables chew up flash, but are handy if you've got a Fault and need
// easy access to the fault data iun the debugger:
#ifndef AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED
#define AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED 1
#endif

#define QUOTE1(str) #str
#define QUOTE2(str) QUOTE1(str)
#define EXPAND_AND_QUOTE(str) QUOTE2(str)
#define ASSERT_CLOCK(clk) static_assert(HAL_EXPECTED_ ##clk == (clk), "unexpected " #clk " value: '" EXPAND_AND_QUOTE(clk) "'")

#if defined(HAL_EXPECTED_STM32_SYS_CK) && defined(STM32_SYS_CK)
ASSERT_CLOCK(STM32_SYS_CK);
#endif
#if defined(HAL_EXPECTED_STM32_HCLK) && defined(STM32_HCLK)
ASSERT_CLOCK(STM32_HCLK);
#endif
#if defined(HAL_EXPECTED_STM32_SDMMC1CLK) && defined(STM32_SDMMC1CLK)
ASSERT_CLOCK(STM32_SDMMC1CLK);
#endif
#if defined(HAL_EXPECTED_STM32_SPI45CLK) && defined(STM32_SPI45CLK)
ASSERT_CLOCK(STM32_SPI45CLK);
#endif
#if defined(HAL_EXPECTED_STM32_FDCANCLK) && defined(STM32_FDCANCLK)
ASSERT_CLOCK(STM32_FDCANCLK);
#endif

extern const AP_HAL::HAL& hal;
extern "C"
{
#define bkpt() __asm volatile("BKPT #0\n")

#if AP_USB_DEBUG_ENABLED
#define HardFault_Handler AP_HardFault_Handler
#define BusFault_Handler AP_BusFault_Handler
#define UsageFault_Handler AP_UsageFault_Handler
#define MemManage_Handler AP_MemManage_Handler
#endif

#if !AP_CRASHDUMP_ENABLED && !defined(RP2350)
// do legacy hardfault handling
void HardFault_Handler(void);
void HardFault_Handler(void) {
    //Copy to local variables (not pointers) to allow GDB "i loc" to directly show the info
    //Get thread context. Contains main registers including PC and LR
    struct port_extctx ctx;
    memcpy(&ctx, (void*)__get_PSP(), sizeof(struct port_extctx));
    (void)ctx;
    //Interrupt status register: Which interrupt have we encountered, e.g. HardFault?
    FaultType faultType = (FaultType)__get_IPSR();
    (void)faultType;
    //For HardFault/BusFault this is the address that was accessed causing the error
    uint32_t faultAddress = SCB->BFAR;
    (void)faultAddress;
#if AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED
    bool forced = SCB->HFSR & SCB_HFSR_FORCED_Msk;
    (void)forced;
    uint32_t cfsr = SCB->CFSR;
    (void)cfsr;
    //Flags about hardfault / busfault
    //See http://infocenter.arm.com/help/index.jsp?topic=/com.arm.doc.dui0552a/Cihdjcfc.html for reference
    bool isFaultPrecise = ((SCB->CFSR >> SCB_CFSR_BUSFAULTSR_Pos) & (1 << 1) ? true : false);
    bool isFaultImprecise = ((SCB->CFSR >> SCB_CFSR_BUSFAULTSR_Pos) & (1 << 2) ? true : false);
    bool isFaultOnUnstacking = ((SCB->CFSR >> SCB_CFSR_BUSFAULTSR_Pos) & (1 << 3) ? true : false);
    bool isFaultOnStacking = ((SCB->CFSR >> SCB_CFSR_BUSFAULTSR_Pos) & (1 << 4) ? true : false);
    bool isFaultAddressValid = ((SCB->CFSR >> SCB_CFSR_BUSFAULTSR_Pos) & (1 << 7) ? true : false);
    (void)isFaultPrecise;
    (void)isFaultImprecise;
    (void)isFaultOnUnstacking;
    (void)isFaultOnStacking;
    (void)isFaultAddressValid;
#endif  // #if AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED

#if AP_WATCHDOG_SAVE_FAULT_ENABLED
    save_fault_watchdog(__LINE__, faultType, faultAddress, (uint32_t)ctx.lr_thd);
#endif

#ifdef HAL_GPIO_PIN_FAULT
    while (true) {
        // forced means that another kind of unhandled fault got escalated to a hardfault
        if (faultType == BusFault) {
            fault_printf("BUSFAULT\n");
        } else if (forced) {
            fault_printf("FORCED HARDFAULT\n");
        } else {
            fault_printf("HARDFAULT(%d)\n", int(faultType));
        }
        fault_printf("CSFR=0x%08x\n", cfsr);
        fault_printf("CUR=0x%08x\n", currcore->rlist.current);
        if (currcore->rlist.current) {
            fault_printf("NAME=%s\n", currcore->rlist.current->name);
        }
        fault_printf("FA=0x%08x\n", faultAddress);
        fault_printf("PC=0x%08x\n", ctx.pc);
        fault_printf("LR=0x%08x\n", ctx.lr_thd);
        fault_printf("R0=0x%08x\n", ctx.r0);
        fault_printf("R1=0x%08x\n", ctx.r1);
        fault_printf("R2=0x%08x\n", ctx.r2);
        fault_printf("R3=0x%08x\n", ctx.r3);
        fault_printf("R12=0x%08x\n", ctx.r12);
        fault_printf("XPSR=0x%08x\n", ctx.xpsr);
        fault_printf("\n\n");
    }
#endif
    //Cause debugger to stop. Ignored if no debugger is attached
    while(1) {}
}

// For the BusFault handler to be active SCB_SHCSR_BUSFAULTENA_Msk should be set in SCB->SHCSR
// ChibiOS does not do this by default
#if AP_USB_DEBUG_ENABLED
void BusFault_Handler(void) __attribute__((alias("AP_HardFault_Handler")));
#else
void BusFault_Handler(void) __attribute__((alias("HardFault_Handler")));
#endif

void UsageFault_Handler(void);
void UsageFault_Handler(void) {
    //Copy to local variables (not pointers) to allow GDB "i loc" to directly show the info
    //Get thread context. Contains main registers including PC and LR
    struct port_extctx ctx;
    memcpy(&ctx, (void*)__get_PSP(), sizeof(struct port_extctx));
    (void)ctx;
    //Interrupt status register: Which interrupt have we encountered, e.g. HardFault?
    FaultType faultType = (FaultType)__get_IPSR();
    (void)faultType;
    uint32_t faultAddress = SCB->BFAR;
    (void)faultAddress;
#if AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED
    //Flags about hardfault / busfault
    //See http://infocenter.arm.com/help/index.jsp?topic=/com.arm.doc.dui0552a/Cihdjcfc.html for reference
    bool isUndefinedInstructionFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 0) ? true : false);
    bool isEPSRUsageFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 1) ? true : false);
    bool isInvalidPCFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 2) ? true : false);
    bool isNoCoprocessorFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 3) ? true : false);
    bool isUnalignedAccessFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 8) ? true : false);
    bool isDivideByZeroFault = ((SCB->CFSR >> SCB_CFSR_USGFAULTSR_Pos) & (1 << 9) ? true : false);
    (void)isUndefinedInstructionFault;
    (void)isEPSRUsageFault;
    (void)isInvalidPCFault;
    (void)isNoCoprocessorFault;
    (void)isUnalignedAccessFault;
    (void)isDivideByZeroFault;
#endif  // AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED

#if AP_WATCHDOG_SAVE_FAULT_ENABLED
    save_fault_watchdog(__LINE__, faultType, faultAddress, (uint32_t)ctx.lr_thd);
#endif

    //Cause debugger to stop. Ignored if no debugger is attached
    while(1) {}
}

#if AP_BOARDCONFIG_MCU_MEMPROTECT_TRACE_ENABLED
// the trace handler falls through to this for faults it can't recover from
void MemManage_Handler_default(void);
void MemManage_Handler_default(void) {
#else
void MemManage_Handler(void);
void MemManage_Handler(void) {
#endif
    //Copy to local variables (not pointers) to allow GDB "i loc" to directly show the info
    //Get thread context. Contains main registers including PC and LR
    struct port_extctx ctx;
    memcpy(&ctx, (void*)__get_PSP(), sizeof(struct port_extctx));
    (void)ctx;
    //Interrupt status register: Which interrupt have we encountered, e.g. HardFault?
    FaultType faultType = (FaultType)__get_IPSR();
    (void)faultType;
    //For HardFault/BusFault this is the address that was accessed causing the error
    uint32_t faultAddress = SCB->MMFAR;
    (void)faultAddress;
#if AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED
    //Flags about hardfault / busfault
    //See http://infocenter.arm.com/help/index.jsp?topic=/com.arm.doc.dui0552a/Cihdjcfc.html for reference
    bool isInstructionAccessViolation = ((SCB->CFSR >> SCB_CFSR_MEMFAULTSR_Pos) & (1 << 0) ? true : false);
    bool isDataAccessViolation = ((SCB->CFSR >> SCB_CFSR_MEMFAULTSR_Pos) & (1 << 1) ? true : false);
    bool isExceptionUnstackingFault = ((SCB->CFSR >> SCB_CFSR_MEMFAULTSR_Pos) & (1 << 3) ? true : false);
    bool isExceptionStackingFault = ((SCB->CFSR >> SCB_CFSR_MEMFAULTSR_Pos) & (1 << 4) ? true : false);
    bool isFaultAddressValid = ((SCB->CFSR >> SCB_CFSR_MEMFAULTSR_Pos) & (1 << 7) ? true : false);
    (void)isInstructionAccessViolation;
    (void)isDataAccessViolation;
    (void)isExceptionUnstackingFault;
    (void)isExceptionStackingFault;
    (void)isFaultAddressValid;
#endif  // AP_FAULTHANDLER_DEBUG_VARIABLES_ENABLED

#if AP_WATCHDOG_SAVE_FAULT_ENABLED
    save_fault_watchdog(__LINE__, faultType, faultAddress, (uint32_t)ctx.lr_thd);
#endif

    while(1) {}
}
#elif !AP_CRASHDUMP_ENABLED
/*
  a fault on RP2350 can come from XIP flash itself, so these handlers and
  fault_capture() are relocated to SRAM through rp2350_ramfunc2_registry.txt
  and must not reach flash before the frame has been saved
 */

/* Cortex-M exception frame (hardware auto-stacked on exception entry). */
struct ap_fault_frame_t {
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t lr;      /* LR at point of fault (link register / return address) */
    uint32_t pc;      /* PC at point of fault */
    uint32_t xpsr;
};

/* All fault information captured in SRAM -- survives even if XIP is broken. */
struct ap_fault_info_t {
    uint32_t magic;         /* 0xDEADFA17 when valid */
    uint32_t ipsr;          /* exception number (3=HardFault, 4=MemManage, 5=BusFault, 6=UsageFault) */
    uint32_t cfsr;          /* Combined Fault Status Register */
    uint32_t hfsr;          /* HardFault Status Register */
    uint32_t dfsr;          /* Debug Fault Status Register */
    uint32_t bfar;          /* Bus Fault Address Register (valid if CFSR.BFARVALID) */
    uint32_t mmfar;         /* MemManage Fault Address Register (valid if CFSR.MMARVALID) */
    uint32_t exc_return;    /* EXC_RETURN value in LR on handler entry */
    ap_fault_frame_t frame; /* hardware-stacked registers from faulting context */
};

/* Placed in .noinit so it is not zeroed by startup and persists across soft
 * resets, allowing post-mortem inspection via JTAG/SWD after a reset. */
volatile ap_fault_info_t fault_info __attribute__((section(".noinit")));

/* Forward declaration required since the naked trampolines reference this
 * via an asm branch before the C definition. */
void fault_capture(uint32_t *frame, uint32_t exc_return);

/*
  record the fault in fault_info and spin until the watchdog resets the
  board. frame is the hardware-stacked frame from whichever stack was
  active, exc_return the LR the handler was entered with
 */
void fault_capture(uint32_t *frame, uint32_t exc_return)
{
    /* Write the magic cookie last so a partial write is not mistaken for valid. */
    fault_info.ipsr       = __get_IPSR();
    fault_info.cfsr       = SCB->CFSR;
    fault_info.hfsr       = SCB->HFSR;
    fault_info.dfsr       = SCB->DFSR;
    fault_info.bfar       = SCB->BFAR;
    fault_info.mmfar      = SCB->MMFAR;
    fault_info.exc_return = exc_return;

    /* Copy the hardware-stacked frame registers -- no memcpy (avoids XIP). */
    fault_info.frame.r0   = frame[0];
    fault_info.frame.r1   = frame[1];
    fault_info.frame.r2   = frame[2];
    fault_info.frame.r3   = frame[3];
    fault_info.frame.r12  = frame[4];
    fault_info.frame.lr   = frame[5];
    fault_info.frame.pc   = frame[6];
    fault_info.frame.xpsr = frame[7];

    /* Commit valid marker. */
    fault_info.magic = 0xDEADFA17U;

#if AP_WATCHDOG_SAVE_FAULT_ENABLED
    save_fault_watchdog(__LINE__,
                        (FaultType)fault_info.ipsr,
                        fault_info.bfar,
                        fault_info.frame.lr);
#endif  // AP_WATCHDOG_SAVE_FAULT_ENABLED

    // with no debugger attached a BKPT here escalates to a lockup
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        __asm volatile ("bkpt #0");
    }
    while (1) {}  /* Never return -- GDB: `print fault_info` to inspect */
}

/*
  naked, so nothing is pushed before the frame pointer is taken: pick MSP
  or PSP from EXC_RETURN bit 2 and tail-call fault_capture(). The vector
  table is already copied to RAM, but the handler code has to be relocated
  as well or the fetch still goes through XIP. The b only reaches 16 MB,
  so the trampolines and fault_capture() have to stay in the same SRAM.
 */
void HardFault_Handler(void) __attribute__((naked));
void HardFault_Handler(void) {
    __asm volatile (
        "tst    lr, #4          \n"  /* test EXC_RETURN bit[2]: 0=MSP, 1=PSP */
        "ite    eq              \n"
        "mrseq  r0, msp         \n"  /* r0 = frame pointer (MSP) */
        "mrsne  r0, psp         \n"  /* r0 = frame pointer (PSP) */
        "mov    r1, lr          \n"  /* r1 = EXC_RETURN */
        "b      fault_capture   \n"  /* tail-call the RAMFUNC implementation */
    );
}

/*
  ChibiOS leaves these disabled in SCB->SHCSR, so they escalate to
  HardFault, but they take the same capture path if they are ever enabled
 */
void BusFault_Handler(void) __attribute__((naked));
void BusFault_Handler(void) {
    __asm volatile (
        "tst    lr, #4          \n"
        "ite    eq              \n"
        "mrseq  r0, msp         \n"
        "mrsne  r0, psp         \n"
        "mov    r1, lr          \n"
        "b      fault_capture   \n"
    );
}

void UsageFault_Handler(void) __attribute__((naked));
void UsageFault_Handler(void) {
    __asm volatile (
        "tst    lr, #4          \n"
        "ite    eq              \n"
        "mrseq  r0, msp         \n"
        "mrsne  r0, psp         \n"
        "mov    r1, lr          \n"
        "b      fault_capture   \n"
    );
}

void MemManage_Handler(void) __attribute__((naked));
void MemManage_Handler(void) {
    __asm volatile (
        "tst    lr, #4          \n"
        "ite    eq              \n"
        "mrseq  r0, msp         \n"
        "mrsne  r0, psp         \n"
        "mov    r1, lr          \n"
        "b      fault_capture   \n"
    );
}
#else
// Handle via Crash Catcher
extern void HardFault_Handler(void);

void BusFault_Handler(void);
void BusFault_Handler(void) {
    HardFault_Handler();
}

void UsageFault_Handler(void);
void UsageFault_Handler(void) {
    HardFault_Handler();
}

#if !AP_BOARDCONFIG_MCU_MEMPROTECT_TRACE_ENABLED
void MemManage_Handler(void);
void MemManage_Handler(void) {
    HardFault_Handler();
}
#endif
#endif

#if AP_BOARDCONFIG_MCU_MEMPROTECT_TRACE_ENABLED
/*
  intercept MemManage to trap accesses to the reserved first 1k. This must be
  naked: r4-r11 are not stacked by hardware, and on the fallback path we have to
  reach the fatal handler with MSP, PSP and LR exactly as the hardware left them
 */
#if AP_CRASHDUMP_ENABLED
#define MEMPROTECT_FALLBACK "HardFault_Handler"
#else
#define MEMPROTECT_FALLBACK "MemManage_Handler_default"
#endif

void MemManage_Handler(void) __attribute__((naked));
void MemManage_Handler(void)
{
    __asm__ volatile (
        "   tst     lr, #4                  \n" // EXC_RETURN[2]: 0=MSP, 1=PSP
        "   ite     eq                      \n"
        "   mrseq   r0, msp                 \n"
        "   mrsne   r0, psp                 \n"
        "   mov     r1, lr                  \n"
        "   push    {r0, lr}                \n" // r0 is filler, keeps 8 byte alignment
        "   bl      memprotect_handle_fault \n"
        "   pop     {r1, lr}                \n"
        "   cmp     r0, #0                  \n"
        "   it      ne                      \n"
        "   bxne    lr                      \n" // recovered, retry the access
        "   b       " MEMPROTECT_FALLBACK "  \n"
    );
}
#endif  // AP_BOARDCONFIG_MCU_MEMPROTECT_TRACE_ENABLED

#if defined(HAL_EXPECTED_SYSCLOCK) && defined(RP2350)
static_assert(HAL_EXPECTED_SYSCLOCK == RP_PLL_SYS_CLK, "unexpected RP_PLL_SYS_CLK value got " XSTR(RP_PLL_SYS_CLK) " expected " XSTR(HAL_EXPECTED_SYSCLOCK));
#endif  // defined(HAL_EXPECTED_SYSCLOCK) && defined(RP2350)


#if AP_WATCHDOG_SAVE_FAULT_ENABLED
/*
  save watchdog data for a hard fault
 */
void save_fault_watchdog(uint16_t line, FaultType fault_type, uint32_t fault_addr, uint32_t lr)
{
    bool using_watchdog = AP_BoardConfig::watchdog_enabled();
    if (using_watchdog) {
        AP_HAL::Util::PersistentData &pd = hal.util->persistent_data;
        if (pd.fault_type == 0) {
            // don't overwrite earlier fault
            pd.fault_line = line;
            pd.fault_type = fault_type;
            pd.fault_addr = fault_addr;
            thread_t *tp = chThdGetSelfX();
            if (tp) {
                pd.fault_thd_prio = tp->hdr.pqueue.prio;
                // get first 4 bytes of the name, but only of first fault
                if (tp->name && pd.thread_name4[0] == 0) {
                    strncpy_noterm(pd.thread_name4, tp->name, 4);
                }
            }
            pd.fault_icsr = SCB->ICSR;
            pd.fault_lr = lr;
        }
        stm32_watchdog_save((uint32_t *)&hal.util->persistent_data, (sizeof(hal.util->persistent_data)+3)/4);
    }
}
#endif  // AP_WATCHDOG_SAVE_FAULT_ENABLED

void *__dso_handle;

void __cxa_pure_virtual(void);
void __cxa_pure_virtual() { while (1); } //TODO: Handle properly, maybe generate a traceback

void NMI_Handler(void);
void NMI_Handler(void) { while (1); }

#if AP_SIM_ENABLED
// SOHW simulation code uses abort; terminate without pulling in libc's _exit.
void abort(void)
{
    chSysHalt("abort");
    while (true) {
    }
}
#endif // AP_SIM_ENABLED

#if AP_SIM_ENABLED || APM_BUILD_TYPE(APM_BUILD_UNKNOWN)
// simulator and example code may use the STL. Replace the libstdc++ verbose
// terminate handler, which needs stdio
void _ZN9__gnu_cxx27__verbose_terminate_handlerEv(void);
void _ZN9__gnu_cxx27__verbose_terminate_handlerEv(void)
{
    chSysHalt("terminate");
    while (true) {
    }
}
#endif // AP_SIM_ENABLED || APM_BUILD_TYPE(APM_BUILD_UNKNOWN)

#if defined(HAL_BOOTLOADER_BUILD) && HAL_ENABLE_DFU_BOOT
void __entry_hook(void);
void __entry_hook()
{
    // read the persistent data
    AP_HAL::Util::PersistentData pd;
    stm32_watchdog_load((uint32_t *)&pd, (sizeof(pd)+3)/4);
    if (pd.boot_to_dfu) {
        pd.boot_to_dfu = false;
        stm32_watchdog_save((uint32_t *)&pd, (sizeof(pd)+3)/4);
#if defined(STM32H7)
        const uint32_t *app_base = (const uint32_t *)(0x1FF09800); 
#else
        const uint32_t *app_base = (const uint32_t *)(0x1FFF0000);
#endif
        __set_MSP(*app_base);
        ((void (*)())*(&app_base[1]))();
        while(true);
    }
}
#endif

uint32_t chibios_rand_generate()
{
    uint32_t val;
    hal.util->get_random_vals((uint8_t*)&val, sizeof(val));
    return val;
}

}
namespace AP_HAL {

void init()
{
}

void panic(const char *errormsg, ...)
{
#if !defined(HAL_BOOTLOADER_BUILD) && !APM_BUILD_TYPE(APM_BUILD_iofirmware)
    INTERNAL_ERROR(AP_InternalError::error_t::panic);
    va_list ap;

    uint16_t delay_ms = 10000;
    while (1) {
        va_start(ap, errormsg);
        vprintf(errormsg, ap);
        va_end(ap);
        printf("\n");
        hal.scheduler->delay(delay_ms);
        delay_ms = 500;
    }
#else
    // we don't support variable args in bootlaoder
    chSysHalt(errormsg);
    // we will never get here, this just to silence a warning
    while (1) {}
#endif
}

__FASTRAMFUNC__ uint32_t micros()
{
#if CH_CFG_ST_RESOLUTION == 32 && CH_CFG_ST_FREQUENCY==1000000U
    // special case optimisation for 32 bit timers
#ifdef AP_BOARD_START_TIME
    return st_lld_get_counter() + AP_BOARD_START_TIME;
#else
    return st_lld_get_counter();
#endif
#else
    return hrt_micros32();
#endif
}

uint16_t micros16()
{
#if CH_CFG_ST_RESOLUTION == 32 && CH_CFG_ST_FREQUENCY==1000000U
    return st_lld_get_counter() & 0xFFFF;
#elif CH_CFG_ST_RESOLUTION == 16 && CH_CFG_ST_FREQUENCY==1000000U
    return st_lld_get_counter();
#else
    return hrt_micros32() & 0xFFFF;
#endif
}
    
__FASTRAMFUNC__ uint32_t millis()
{
    return hrt_millis32();
}

__FASTRAMFUNC__ uint16_t millis16()
{
    return hrt_millis32() & 0xFFFF;
}

__FASTRAMFUNC__ uint64_t micros64()
{
    return hrt_micros64();
}

__FASTRAMFUNC__ uint64_t millis64()
{
    return hrt_millis64();
}


} // namespace AP_HAL
