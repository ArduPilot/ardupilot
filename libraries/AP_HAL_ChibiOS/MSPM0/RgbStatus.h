// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
namespace NodeRGB {
constexpr uint32_t red=1U<<26, green=1U<<27, blue=1U<<22;
constexpr uint32_t white=red|green|blue, cyan=blue|green, magenta=blue|red;
// A fourth virtual bit selects a 25% green duty cycle for amber.
constexpr uint32_t amber=red|green|1U;
inline uint32_t status(uint32_t ms, unsigned fix, bool can_ok, bool mag_ok)
{
    const unsigned phase=ms%4000U;
    // Two separate warning slots; GPS is still visible with the Cube unplugged.
    if (!can_ok && phase<120U) { return magenta; }
    if (!mag_ok && phase>=300U && phase<420U) { return white; }
    switch (fix) {
    case 1: return ms%500U<250U ? blue:0;
    case 2: return ms%1000U<600U ? amber:0;
    case 3: return green;
    case 4: return cyan;
    case 5: return ms%400U<200U ? cyan:0;
    case 6: return ms%1000U<100U ? blue:green;
    case 7: case 8: return green;
    default: return ms%1000U<500U ? red:0;
    }
}
inline uint32_t drive(uint32_t tick,uint32_t color)
{
    if (tick<8000U) {
        color=tick<2000U ? green : tick<4000U ? red : tick<6000U ? amber : blue;
    }
    if ((color&1U) && (tick&3U)) { color &= ~green; }
    return color & white;
}
void update(uint32_t ms,unsigned fix,bool can_ok,bool mag_ok);
}
