// SPDX-License-Identifier: BSD-Source-Code
// 7-series MMCM dynamic reconfiguration (XAPP888): the lock and filter rows
// and the counter encoding shared by cmd_mmcm.c (system MMCM, `mmcm`) and
// cmd_atspeed.c (test MMCM, `tmmcm`).
//
// DRP registers:
//   0x08/0x09 CLKOUT0, 0x0A/0x0B CLKOUT1 (ClkReg1: [15:13] PHASE_MUX, [12]
//   reserved, [11:6] HIGH_TIME, [5:0] LOW_TIME; ClkReg2: [15:10] reserved,
//   [9:8] MX, [7] EDGE, [6] NO_COUNT, [5:0] DELAY_TIME), 0x14/0x15 CLKFBOUT
//   (same layout), 0x16 DIVCLK ([13] EDGE, [12] NO_COUNT, [11:6] HIGH, [5:0]
//   LOW), 0x18-0x1A lock, 0x4E/0x4F filter, 0x28 power.

#ifndef __MMCM_DRP_H
#define __MMCM_DRP_H

#include <stdint.h>

// Lock and filter rows, indexed by the feedback multiplier - 1 (the same
// tables nextpnr's FASM writer and Xilinx's clocking wizard use)
static const uint64_t mmcm_lk_table[63] = {
	0x31be8fa401ULL, 	0x31be8fa401ULL, 	0x423e8fa401ULL, 	0x5afe8fa401ULL,
	0x73be8fa401ULL, 	0x8c7e8fa401ULL, 	0x9cfe8fa401ULL, 	0xb5be8fa401ULL,
	0xce7e8fa401ULL, 	0xe73e8fa401ULL, 	0xfff84fa401ULL, 	0xfff39fa401ULL,
	0xffeeefa401ULL, 	0xffebcfa401ULL, 	0xffe8afa401ULL, 	0xffe71fa401ULL,
	0xffe3ffa401ULL, 	0xffe26fa401ULL, 	0xffe0dfa401ULL, 	0xffdf4fa401ULL,
	0xffddbfa401ULL, 	0xffdc2fa401ULL, 	0xffda9fa401ULL, 	0xffd90fa401ULL,
	0xffd90fa401ULL, 	0xffd77fa401ULL, 	0xffd5efa401ULL, 	0xffd5efa401ULL,
	0xffd45fa401ULL, 	0xffd45fa401ULL, 	0xffd2cfa401ULL, 	0xffd2cfa401ULL,
	0xffd2cfa401ULL, 	0xffd13fa401ULL, 	0xffd13fa401ULL, 	0xffd13fa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
	0xffcfafa401ULL, 	0xffcfafa401ULL, 	0xffcfafa401ULL,
};
static const uint16_t mmcm_filter_table[64] = {
	0x0bc, 	0x13c, 	0x16c, 	0x1dc, 	0x35c, 	0x3ac, 	0x3b4, 	0x3cc,
	0x394, 	0x3d4, 	0x3e4, 	0x344, 	0x3e4, 	0x3e4, 	0x3e4, 	0x3e4,
	0x3d4, 	0x3d4, 	0x304, 	0x304, 	0x304, 	0x170, 	0x170, 	0x170,
	0x170, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0,
	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0, 	0x0d0,
	0x0d0, 	0x0a0, 	0x0a0, 	0x0a0, 	0x0a0, 	0x0a0, 	0x1c4, 	0x1c4,
	0x130, 	0x130, 	0x130, 	0x130, 	0x184, 	0x184, 	0x158, 	0x158,
	0x158, 	0x090, 	0x090, 	0x090, 	0x090, 	0x128, 	0x0f0, 	0x0f0,
};

// high/low/edge/no_count of a 50 % counter, as XAPP888's mmcm_pll_divider
static inline void mmcm_counter(unsigned d, unsigned *high, unsigned *low, unsigned *edge, unsigned *nc)
{
	if (d == 1) { *high = 1; *low = 1; *edge = 0; *nc = 1; return; }
	*high = d / 2; *low = d - *high; *edge = d & 1; *nc = 0;
}

// The lock registers 0x18, 0x19, 0x1A (mask, data) for lock row lk
#define MMCM_LOCK1_MASK 0xFC00
#define MMCM_LOCK1_DATA(lk) ((unsigned)(((lk) >> 20) & 0x3FF))
#define MMCM_LOCK2_MASK 0x8000
#define MMCM_LOCK2_DATA(lk) ((unsigned)((((lk) >> 30) & 0x1F) << 10) | (unsigned)((lk) & 0x3FF))
#define MMCM_LOCK3_MASK 0x8000
#define MMCM_LOCK3_DATA(lk) ((unsigned)((((lk) >> 35) & 0x1F) << 10) | (unsigned)(((lk) >> 10) & 0x3FF))
// The filter registers 0x4E, 0x4F for filter row f
#define MMCM_FILT1_MASK 0x66FF
#define MMCM_FILT1_DATA(f) (((((f) >> 9) & 1) << 15) | ((((f) >> 7) & 3) << 11) | ((((f) >> 6) & 1) << 8))
#define MMCM_FILT2_MASK 0x666F
#define MMCM_FILT2_DATA(f) (((((f) >> 5) & 1) << 15) | ((((f) >> 3) & 3) << 11) | ((((f) >> 1) & 3) << 7) | (((f) & 1) << 4))

#endif
