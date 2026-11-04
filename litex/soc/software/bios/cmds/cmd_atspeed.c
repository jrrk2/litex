// SPDX-License-Identifier: BSD-Source-Code
// The at-speed path-delay test harness (vc707_atspeed.py):
//   tmmcm   program the test MMCM: launch frequency and capture phase
//   tfreq   measure the launch clock
//   icap    stream a (partial) bitstream from memory into the ICAP
//   at      reset the test block and run it for N launch cycles
//   atread  shift the error counters out, one per path

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <system.h>
#include <generated/csr.h>
#include "../command.h"
#include "../helpers.h"

// Test MMCM --------------------------------------------------------------------------------------

#ifdef CSR_TCLKCTL_BASE

#include "mmcm_drp.h"

#define TSLOTS 12
#define TSLOT_STRIDE (CSR_TCLKCTL_SLOT1_AM_ADDR - CSR_TCLKCTL_SLOT0_AM_ADDR)

static int tslot_n;
static void tslot(unsigned addr, unsigned mask, unsigned data)
{
	if (tslot_n < TSLOTS) {
		csr_write_simple((addr << 16) | mask, CSR_TCLKCTL_SLOT0_AM_ADDR + tslot_n * TSLOT_STRIDE);
		csr_write_simple(data, CSR_TCLKCTL_SLOT0_DATA_ADDR + tslot_n * TSLOT_STRIDE);
	}
	tslot_n++;
}

static unsigned tfreq_khz(void)
{
	uint64_t n = tclkctl_freq_read();
	return (unsigned)((n * 200000ULL) >> 20);
}

static void tfreq_handler(int nb_params, char **params)
{
	unsigned k = tfreq_khz();
	printf("launch clock: %u.%03u MHz (measured against the 200 MHz input)\n", k / 1000, k % 1000);
}
define_command(tfreq, tfreq_handler, "Measure the test (launch) clock", SYSTEM_CMDS);

static void tmmcm_handler(int nb_params, char **params)
{
	char *c;
	unsigned m, d, odiv, cmux, cdelay, vco;
	uint64_t lk;
	unsigned f, h, l, e, nc, dh, dl, de, dnc, oh, ol, oe, onc;
	unsigned long fl_khz, off_ps8;
	uint32_t st;
	int i;
	if (nb_params < 5) {
		printf("tmmcm <mult> <div> <odiv> <cmux> <cdelay>: program the test MMCM.\n"
		       "VCO = 200 MHz * mult / div (mult 2..63, div 1..4, VCO 600..1440 MHz);\n"
		       "launch and capture clocks = VCO / odiv (1..128); the capture clock is\n"
		       "delayed by (cmux/8 + cdelay) VCO periods (cmux 0..7, cdelay 0..63).\n"
		       "An even mult fits the 12 DRP entries; an odd one does not.\n");
		printf("now: "); tfreq_handler(0, NULL);
		return;
	}
	m = strtoul(params[0], &c, 0);
	if (*c != 0 || m < 2 || m > 63) { printf("bad multiplier\n"); return; }
	d = strtoul(params[1], &c, 0);
	if (*c != 0 || d < 1 || d > 4) { printf("bad divider\n"); return; }
	odiv = strtoul(params[2], &c, 0);
	if (*c != 0 || odiv < 1 || odiv > 128) { printf("bad output divider\n"); return; }
	cmux = strtoul(params[3], &c, 0);
	if (*c != 0 || cmux > 7) { printf("bad cmux\n"); return; }
	cdelay = strtoul(params[4], &c, 0);
	if (*c != 0 || cdelay > 63) { printf("bad cdelay\n"); return; }
	vco = 200 * m / d;
	if (vco < 600 || vco > 1440) { printf("VCO %u MHz is outside 600..1440\n", vco); return; }

	lk = mmcm_lk_table[m - 1];
	f = mmcm_filter_table[m - 1];
	mmcm_counter(m, &h, &l, &e, &nc);
	mmcm_counter(d, &dh, &dl, &de, &dnc);
	mmcm_counter(odiv, &oh, &ol, &oe, &onc);
	oh &= 0x3F; ol &= 0x3F;   // 128: high = low = 64, which the 6-bit fields hold as 0
	tslot_n = 0;
	tslot(0x28, 0x0000, 0xFFFF);                                    // power
	tslot(0x16, 0xC000, (de << 13) | (dnc << 12) | (dh << 6) | dl); // DIVCLK
	tslot(0x14, 0x1000, (h << 6) | l);                              // CLKFBOUT reg 1
	if (e || nc)                                                    // CLKFBOUT reg 2: parity; the
		tslot(0x15, 0xFC00, (e << 7) | (nc << 6));                  // bitstream's is even, kept if so
	tslot(0x18, MMCM_LOCK1_MASK, MMCM_LOCK1_DATA(lk));
	tslot(0x19, MMCM_LOCK2_MASK, MMCM_LOCK2_DATA(lk));
	tslot(0x1A, MMCM_LOCK3_MASK, MMCM_LOCK3_DATA(lk));
	tslot(0x4E, MMCM_FILT1_MASK, MMCM_FILT1_DATA(f));
	tslot(0x4F, MMCM_FILT2_MASK, MMCM_FILT2_DATA(f));
	tslot(0x08, 0x1000, (oh << 6) | ol);                            // CLKOUT0 (launch): phase 0
	tslot(0x09, 0xFC00, (oe << 7) | (onc << 6));
	tslot(0x0A, 0x1000, (cmux << 13) | (oh << 6) | ol);             // CLKOUT1 (capture): PHASE_MUX
	tslot(0x0B, 0xFC00, (oe << 7) | (onc << 6) | cdelay);           //                    DELAY_TIME
	if (tslot_n > TSLOTS) {
		printf("%d DRP entries, the table holds %d: use an even multiplier\n", tslot_n, TSLOTS);
		return;
	}

	// launch = VCO / odiv; offset = (cmux/8 + cdelay) * VCO period, VCO period = 5000 d / m ps
	fl_khz  = 200000 * m / (d * odiv);
	off_ps8 = (cmux + 8 * cdelay) * 5000 * d / m;   // 8 * offset in ps
	printf("VCO %u MHz, launch %lu.%03lu MHz, capture offset %u.%u ps (%d DRP entries)\n",
	       vco, fl_khz / 1000, fl_khz % 1000, (unsigned)(off_ps8 / 8), (unsigned)((off_ps8 % 8) * 10 / 8), tslot_n);

	tclkctl_count_write(tslot_n);
	busy_wait_us(10);
	tclkctl_go_write(1);
	// the sequence clears done and raises busy a few 200 MHz cycles later
	for (i = 0; i < 1000; i++) {
		st = tclkctl_status_read();
		if ((st & (1 << CSR_TCLKCTL_STATUS_BUSY_OFFSET)) || !(st & (1 << CSR_TCLKCTL_STATUS_DONE_OFFSET)))
			break;
	}
	for (i = 0; i < 100000; i++) {
		st = tclkctl_status_read();
		if (st & (1 << CSR_TCLKCTL_STATUS_DONE_OFFSET))
			break;
		busy_wait_us(10);
	}
	st = tclkctl_status_read();
	printf("%s: busy %u locked %u done %u; ",
	       (st & (1 << CSR_TCLKCTL_STATUS_DONE_OFFSET)) ? "done" : "timed out",
	       (unsigned)(st >> CSR_TCLKCTL_STATUS_BUSY_OFFSET) & 1, (unsigned)(st >> CSR_TCLKCTL_STATUS_LOCKED_OFFSET) & 1,
	       (unsigned)(st >> CSR_TCLKCTL_STATUS_DONE_OFFSET) & 1);
	busy_wait(20);   // two counter gates (5.24 ms each) for a fresh measurement
	tfreq_handler(0, NULL);
}
define_command(tmmcm, tmmcm_handler, "Program the test MMCM (mult div odiv cmux cdelay)", SYSTEM_CMDS);

#endif

// ICAP -------------------------------------------------------------------------------------------

#ifdef CSR_ICAP_BASE

static void icap_handler(int nb_params, char **params)
{
	char *c;
	unsigned long addr, n, i;
	const volatile uint8_t *p;
	uint32_t w;
	if (nb_params < 2) {
		printf("icap <addr> <nwords>: stream nwords 32-bit words from memory at addr into the\n"
		       "ICAP.  The image is a 7-series configuration stream in file order (the words\n"
		       "of a .bit file after its header, big-endian); the gateware does the\n"
		       "bit reordering the ICAP wants.\n");
		return;
	}
	addr = strtoul(params[0], &c, 0);
	if (*c != 0) { printf("bad address\n"); return; }
	n = strtoul(params[1], &c, 0);
	if (*c != 0 || n == 0) { printf("bad word count\n"); return; }
	if (n > 65536) { printf("at most 65536 words (the stream buffer)\n"); return; }
	icap_start_write(0);
	p = (const volatile uint8_t *)addr;
	for (i = 0; i < n; i++, p += 4) {
		w = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
		while (!icap_sink_ready_read())
			;
		icap_sink_data_write(w);
	}
	/* buffered; now stream it to the ICAP without a gap (25 MHz, 4 cycles a word) */
	icap_start_write(1);
	busy_wait_us(n / 25 + 100);
	icap_start_write(0);
	printf("%lu words buffered and streamed to the ICAP\n", n);
}
define_command(icap, icap_handler, "Stream a bitstream from memory into the ICAP (addr nwords)", SYSTEM_CMDS);

#endif

// Test block ---------------------------------------------------------------------------------------

#ifdef CSR_ATEST_BASE

static int atest_busy(void)
{
	return (int)((atest_status_read() >> CSR_ATEST_STATUS_BUSY_OFFSET) & 1);
}

static void at_handler(int nb_params, char **params)
{
	char *c;
	unsigned long cycles, i;
	if (nb_params < 1) {
		printf("at <cycles>: reset the test block and run it for cycles launch clocks\n");
		printf("busy: %d\n", atest_busy());
		return;
	}
	cycles = strtoul(params[0], &c, 0);
	if (*c != 0 || cycles == 0) { printf("bad cycle count\n"); return; }
	if (atest_busy()) { printf("still running\n"); return; }
	atest_cycles_write(cycles);
	atest_rst_write(1);
	busy_wait_us(10);          // the 8 launch cycles of rst, at any launch frequency
	atest_start_write(1);
	busy_wait_us(1);
	// 2^32 launch cycles at 100 MHz is 43 s; poll in 1 ms steps, up to 100 s
	for (i = 0; i < 100000 && atest_busy(); i++)
		busy_wait(1);
	if (atest_busy()) {
		printf("still running after %lu ms\n", i);
		return;
	}
	printf("ran %lu cycles\n", cycles);
}
define_command(at, at_handler, "Reset and run the test block (cycles)", SYSTEM_CMDS);

static void atread_handler(int nb_params, char **params)
{
	char *c;
	unsigned long npaths, p;
	unsigned v, b;
	if (nb_params < 1) {
		printf("atread <npaths>: load the error counters and shift out 16 bits per path\n");
		return;
	}
	npaths = strtoul(params[0], &c, 0);
	if (*c != 0 || npaths == 0) { printf("bad path count\n"); return; }
	if (atest_busy()) { printf("still running\n"); return; }
	atest_ld_write(1);
	busy_wait_us(1);
	for (p = 0; p < npaths; p++) {
		v = 0;
		for (b = 0; b < 16; b++) {
			v = (v << 1) | (unsigned)((atest_status_read() >> CSR_ATEST_STATUS_SH_OUT_OFFSET) & 1);
			atest_step_write(1);
			busy_wait_us(1);
		}
		printf("path %lu: %u errors\n", p, v);
	}
}
define_command(atread, atread_handler, "Read the test block's error counters (npaths)", SYSTEM_CMDS);

#endif

/* sload: receive an image over the console with the serial flash loader
 * protocol (litex_term --kernel <file> --kernel-adr <addr>) and keep it in
 * memory for `icap`, instead of jumping to it as serialboot does. */
extern int serialboot(void);
extern int serialboot_no_jump;
static void sload_handler(int nb_params, char **params)
{
	printf("waiting for an SFL upload (litex_term --kernel <image> --kernel-adr <addr>); "
	       "the image stays in memory, e.g. for icap <addr> <nwords>\n");
	serialboot_no_jump = 1;
	serialboot();
	serialboot_no_jump = 0;
}
define_command(sload, sload_handler, "Receive an image over the console and keep it in memory (no jump)", SYSTEM_CMDS);

/* netload: fetch a file by TFTP into memory and come back to the prompt
 * (netboot would jump into it).  The server IP and port are arguments so
 * an unprivileged TFTP server on a high port can serve the images. */
#include <libliteeth/tftp.h>
#include <libliteeth/udp.h>
static void netload_handler(int nb_params, char **params)
{
	char *c;
	unsigned int a, b, cc, d, port;
	unsigned long addr;
	int size;
	if (nb_params < 4) {
		printf("netload <server ip> <port> <file> <addr>: TFTP the file into memory at addr,\n"
		       "no jump; e.g. netload 192.168.1.106 6969 window.icap 0x41000000\n");
		return;
	}
	{
		const char *q = params[0];
		unsigned *f[4] = {&a, &b, &cc, &d};
		int i;
		for (i = 0; i < 4; i++) {
			*f[i] = strtoul(q, &c, 10);
			if (c == q || *f[i] > 255 || (i < 3 && *c != '.') || (i == 3 && *c != 0)) { printf("bad ip\n"); return; }
			q = c + 1;
		}
	}
	port = strtoul(params[1], &c, 0);
	if (*c != 0 || port == 0 || port > 65535) { printf("bad port\n"); return; }
	addr = strtoul(params[3], &c, 0);
	if (*c != 0) { printf("bad address\n"); return; }
	size = tftp_get(IPTOINT(a, b, cc, d), port, params[2], (void *)addr, 0x4000000);
	if (size <= 0) { printf("tftp failed (%d)\n", size); return; }
	printf("%d bytes at 0x%08lx; words: %d\n", size, addr, size / 4);
}
define_command(netload, netload_handler, "TFTP a file into memory and stay in the BIOS (ip port file addr)", SYSTEM_CMDS);

#ifdef CSR_ICAPR_BASE
/* register-access ICAP: icapr <reg> reads a configuration register (IDCODE is 12,
 * STAT 7, CTL0 5, FAR 1), icapw <reg> <data> writes one, icapiprog reboots
 * from flash (WBSTAR 0, CMD IPROG). */
static int icapr_wait(void)
{
	int i;
	for (i = 0; i < 100000; i++)
		if (icapr_done_read())
			return 1;
	return 0;
}
static void icapr_handler(int nb_params, char **params)
{
	char *c;
	unsigned long reg;
	if (nb_params < 1) { printf("icapr <reg>: read a configuration register through the ICAP\n"); return; }
	reg = strtoul(params[0], &c, 0);
	if (*c != 0 || reg > 31) { printf("bad register\n"); return; }
	icapr_addr_write(reg);
	icapr_read_write(1);
	if (!icapr_wait()) { printf("timeout\n"); return; }
	printf("reg %lu = 0x%08lx\n", reg, (unsigned long)icapr_data_read());
}
define_command(icapr, icapr_handler, "Read a configuration register through the ICAP (reg)", SYSTEM_CMDS);
static void icapw_handler(int nb_params, char **params)
{
	char *c;
	unsigned long reg, data;
	if (nb_params < 2) { printf("icapw <reg> <data>: write a configuration register through the ICAP\n"); return; }
	reg = strtoul(params[0], &c, 0);
	if (*c != 0 || reg > 31) { printf("bad register\n"); return; }
	data = strtoul(params[1], &c, 0);
	if (*c != 0) { printf("bad data\n"); return; }
	icapr_addr_write(reg);
	icapr_data_write(data);
	icapr_write_write(1);
	if (!icapr_wait()) { printf("timeout\n"); return; }
	printf("reg %lu <= 0x%08lx\n", reg, data);
}
define_command(icapw, icapw_handler, "Write a configuration register through the ICAP (reg data)", SYSTEM_CMDS);
static void icapiprog_handler(int nb_params, char **params)
{
	printf("WBSTAR <= 0, CMD <= IPROG: the FPGA should reconfigure from flash now\n");
	icapr_addr_write(16); icapr_data_write(0); icapr_write_write(1); icapr_wait();
	icapr_addr_write(4);  icapr_data_write(0xF); icapr_write_write(1); icapr_wait();
}
define_command(icapiprog, icapiprog_handler, "Reconfigure from flash through the ICAP (IPROG)", SYSTEM_CMDS);
#endif
