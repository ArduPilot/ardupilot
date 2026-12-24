// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <ti/driverlib/dl_gpio.h>
#define PAL_NEW_INIT
#define PAL_IOPORTS_WIDTH 32U
#define PAL_WHOLE_PORT UINT32_MAX
typedef uint32_t ioportmask_t;
typedef uint32_t iomode_t;
typedef uint32_t ioline_t;
typedef GPIO_Regs *ioportid_t;
typedef uint32_t iopadid_t;
#define PAL_LINE(port,pad) ((uintptr_t)(port) | (pad))
#define PAL_PORT(line) ((ioportid_t)((line) & ~31U))
#define PAL_PAD(line) ((line) & 31U)
#define PAL_NOLINE 0U
#define pal_lld_init() ((void)0)
#define pal_lld_readport(port) DL_GPIO_readPins(port, PAL_WHOLE_PORT)
#define pal_lld_readlatch(port) ((port)->DOUT31_0)
#define pal_lld_writeport(port,bits) DL_GPIO_writePinsVal(port,PAL_WHOLE_PORT,bits)
#define pal_lld_setport(port,bits) DL_GPIO_setPins(port,bits)
#define pal_lld_clearport(port,bits) DL_GPIO_clearPins(port,bits)
#define pal_lld_toggleport(port,bits) DL_GPIO_togglePins(port,bits)
#define pal_lld_writegroup(port,mask,offset,bits) DL_GPIO_writePinsVal(port,(mask)<<(offset),(bits)<<(offset))
#define pal_lld_setgroupmode(port,mask,offset,mode) mspm0_pal_mode(port,(mask)<<(offset),mode)
#ifdef __cplusplus
extern "C"
#endif
void mspm0_pal_mode(ioportid_t port, uint32_t mask, iomode_t mode);
