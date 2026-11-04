// SPDX-License-Identifier: BSD-Source-Code
// "mmcm" and "freq": reprogram the system MMCM through its DRP and measure
// the system clock against the 200 MHz input (vc707_romlinux_uartclk.py).

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <system.h>
#include <generated/csr.h>
#include "../command.h"
#include "../helpers.h"

#ifdef CSR_CLKCTL_BASE

#include "mmcm_drp.h"
#define lk_table mmcm_lk_table
#define filter_table mmcm_filter_table
#define counter mmcm_counter

#define SLOT_STRIDE (CSR_CLKCTL_SLOT1_AM_ADDR - CSR_CLKCTL_SLOT0_AM_ADDR)

static int slot_n;
static void slot(unsigned addr, unsigned mask, unsigned data)
{
	csr_write_simple((addr << 16) | mask, CSR_CLKCTL_SLOT0_AM_ADDR + slot_n * SLOT_STRIDE);
	csr_write_simple(data, CSR_CLKCTL_SLOT0_DATA_ADDR + slot_n * SLOT_STRIDE);
	slot_n++;
}

static unsigned freq_khz(void)
{
	uint64_t n = clkctl_freq_read();
	return (unsigned)((n * 200000ULL) >> 20);
}

static void freq_handler(int nb_params, char **params)
{
	unsigned k = freq_khz();
	printf("sys clock: %u.%03u MHz (measured against the 200 MHz input)\n", k / 1000, k % 1000);
}
define_command(freq, freq_handler, "Measure the system clock", SYSTEM_CMDS);

static void mmcm_handler(int nb_params, char **params)
{
	char *c;
	unsigned m, d = 1, vco, os = 1;
	uint64_t lk;
	unsigned f, h, l, e, nc, dh, dl, de, dnc;
	if (nb_params < 1) {
		printf("mmcm <mult> [<div> [<outscale>]]: set the system MMCM's feedback multiplier\n"
		       "(2..63) and input divider (1..4).  sys = 200 MHz * mult / (12 * div); DDR and\n"
		       "IDELAY clocks scale with it.  outscale 2 also doubles the sys and DDR output\n"
		       "dividers (sys = VCO / 24, IDELAY unchanged): a VCO test with the fabric slow.\n"
		       "The SoC resets at the new frequency.\n");
		printf("now: "); freq_handler(0, NULL);
		return;
	}
	m = strtoul(params[0], &c, 0);
	if (*c != 0 || m < 2 || m > 63) { printf("bad multiplier\n"); return; }
	if (nb_params > 1) {
		d = strtoul(params[1], &c, 0);
		if (*c != 0 || d < 1 || d > 4) { printf("bad divider\n"); return; }
	}
	if (nb_params > 2) {
		os = strtoul(params[2], &c, 0);
		if (*c != 0 || os < 1 || os > 2) { printf("bad outscale\n"); return; }
	}
	vco = 200 * m / d;
	if (vco < 600 || vco > 1440) { printf("VCO %u MHz is outside 600..1440\n", vco); return; }
	printf("sys %u.%03u MHz, VCO %u MHz: reprogramming, the SoC will reset\n",
	       vco / (12 * os), (vco * 1000 / (12 * os)) % 1000, vco);
	lk = lk_table[m - 1];
	f = filter_table[m - 1];
	counter(m, &h, &l, &e, &nc);
	counter(d, &dh, &dl, &de, &dnc);
	slot_n = 0;
	slot(0x28, 0x0000, 0xFFFF);                                    // power
	slot(0x16, 0xC000, (de << 13) | (dnc << 12) | (dh << 6) | dl); // DIVCLK
	slot(0x14, 0x1000, (h << 6) | l);                              // CLKFBOUT reg 1
	if (os == 1 || e)                                              // CLKFBOUT reg 2: parity;
		slot(0x15, 0xFC00, (e << 7) | (nc << 6));                  // dropped for room if even
	slot(0x18, 0xFC00, (unsigned)((lk >> 20) & 0x3FF));            // LockCnt
	slot(0x19, 0x8000, (unsigned)(((lk >> 30) & 0x1F) << 10) | (unsigned)(lk & 0x3FF));         // LockFBDly, UnlockCnt
	slot(0x1A, 0x8000, (unsigned)(((lk >> 35) & 0x1F) << 10) | (unsigned)((lk >> 10) & 0x3FF)); // LockRefDly, LockSatHigh
	slot(0x4E, 0x66FF, (((f >> 9) & 1) << 15) | (((f >> 7) & 3) << 11) | (((f >> 6) & 1) << 8));
	slot(0x4F, 0x666F, (((f >> 5) & 1) << 15) | (((f >> 3) & 3) << 11) | (((f >> 1) & 3) << 7) | ((f & 1) << 4));
	if (os == 2) {                                                 // sys VCO/24, sys4x VCO/6
		counter(24, &h, &l, &e, &nc);
		slot(0x08, 0x1000, (h << 6) | l);
		slot(0x09, 0xFC00, (e << 7) | (nc << 6));
		counter(6, &h, &l, &e, &nc);
		slot(0x0A, 0x1000, (h << 6) | l);
		slot(0x0B, 0xFC00, (e << 7) | (nc << 6));
	}
	if (slot_n > 12) { printf("%d DRP entries, the table holds 12: use an even multiplier\n", slot_n); return; }
	clkctl_count_write(slot_n);
	busy_wait(10);
	clkctl_go_write(1);
	busy_wait(1000);
	printf("still here: the MMCM did not drop lock (status %08x)\n", clkctl_status_read());
}
define_command(mmcm, mmcm_handler, "Reprogram the system MMCM (mult [div])", SYSTEM_CMDS);

#ifdef BOOT_MMCM_MULT
#include "../boot_mmcm.h"
/* The SoC's own running frequency, when it is not the one its MMCM was built with: called early
 * in the BIOS.  Reprogramming resets the SoC, so this runs again afterwards, measures the target
 * and returns; a button that restores the built frequency gets corrected the same way.  */
void boot_mmcm(void)
{
	char m[8], d[8];
	char *params[2] = { m, d };
	/* clkctl_freq counts system clocks per 2^20 cycles of the 200 MHz input */
	unsigned want = (unsigned)(((uint64_t)1 << 20) * BOOT_MMCM_MULT / (12 * BOOT_MMCM_DIV));
	unsigned got;
	busy_wait(20);   /* two gate periods, since the counter restarted with the reset */
	got = clkctl_freq_read();
	if (got > want - want / 100 && got < want + want / 100)
		return;
	/* the BIOS's libc has no snprintf: the multiplier is at most 63, the divider one digit */
	m[0] = '0' + BOOT_MMCM_MULT / 10; m[1] = '0' + BOOT_MMCM_MULT % 10; m[2] = 0;
	d[0] = '0' + BOOT_MMCM_DIV; d[1] = 0;
	mmcm_handler(2, params);
}
#endif

#endif
