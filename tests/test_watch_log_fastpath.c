/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_watch_log_fastpath.c

	Regression tests for the avr_core_watch_* inline fast paths and the
	level-guarded AVR_LOG macro:
	  - inline (SIMAVR_INTERNAL) vs exported vs _slow watch accessors agree
	    for SRAM, IO, registers and out-of-range (wrapping) addresses
	  - IO register IRQ fanout and SRAM tracepoints still fire on writes
	  - AVR_LOG evaluates avr/level once, skips filtered format arguments,
	    never filters custom loggers, logs avr == NULL / 0, accepts an
	    unsigned level, and binary logging
	    keeps the pre-filter enabled and restores the previous logger's
	    filtering mode on close
	  - TWI trace still emitted at LOG_TRACE

	This file is part of simavr.

	simavr is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	simavr is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with simavr.  If not, see <http://www.gnu.org/licenses/>.
 */

/* Use the same inline fast paths as simavr's own sources. */
#define SIMAVR_INTERNAL

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "sim_avr.h"
#include "sim_io.h"
#include "sim_irq.h"
#include "sim_log.h"
#include "avr_twi.h"
#include "tests.h"

#if !defined(avr_core_watch_write) || !defined(avr_core_watch_read)
#error "SIMAVR_INTERNAL inline avr_core_watch_write/read are not active"
#endif

/* ATmega328P layout */
#define M328_GPIOR0		0x3e	/* plain IO register, no peripheral callbacks */
#define M328_TWCR		0xbc
#define M328_TWEN		2

static avr_t *
make_avr(void)
{
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("avr_make_mcu_by_name(atmega328p) failed");
	avr_init(avr);
	avr->log = LOG_ERROR;
	return avr;
}

/* ------------------------------------------------------------------ */
/* Logger capture                                                      */

static int log_count[LOG_DEBUG + 1];
static char log_last[256];
static int log_seen_twi_irq;

static void
capture_logger(avr_t * avr, const int level, const char * fmt, va_list ap)
{
	if (level >= 0 && level <= LOG_DEBUG)
		log_count[level]++;
	vsnprintf(log_last, sizeof(log_last), fmt, ap);
	if (strstr(log_last, "IRQ state"))
		log_seen_twi_irq++;
}

static void
reset_log_capture(void)
{
	memset(log_count, 0, sizeof(log_count));
	log_last[0] = 0;
	log_seen_twi_irq = 0;
}

/* ------------------------------------------------------------------ */
/* Watch accessors                                                     */

static uint16_t
wrapped(avr_t * avr, uint16_t addr)
{
	if (addr <= avr->ramend)
		return addr;
	uint16_t ramstart = avr->ioend + 1;
	uint16_t ramsize = avr->ramend - ramstart + 1;
	return ramstart + ((addr - ramstart) % ramsize);
}

static void
check_addr(avr_t * avr, const char * what, uint16_t addr)
{
	uint16_t real = wrapped(avr, addr);
	uint8_t v = (uint8_t)(addr * 7 + 3);

	avr_core_watch_write(avr, addr, v);	/* inline */
	if (avr->data[real] != v)
		fail("%s: inline write %04x -> %04x got %02x want %02x",
				what, addr, real, avr->data[real], v);
	uint8_t r1 = avr_core_watch_read(avr, addr);
	uint8_t r2 = (avr_core_watch_read)(avr, addr);
	uint8_t r3 = _avr_core_watch_read_slow(avr, addr);
	if (r1 != v || r2 != v || r3 != v)
		fail("%s: read %04x inline=%02x exported=%02x slow=%02x want %02x",
				what, addr, r1, r2, r3, v);

	(avr_core_watch_write)(avr, addr, (uint8_t)~v);	/* exported */
	if (avr->data[real] != (uint8_t)~v)
		fail("%s: exported write %04x mismatch", what, addr);
	_avr_core_watch_write_slow(avr, addr, (uint8_t)(v ^ 0x5a));
	if (avr->data[real] != (uint8_t)(v ^ 0x5a))
		fail("%s: slow write %04x mismatch", what, addr);
	if (avr_core_watch_read(avr, addr) != (uint8_t)(v ^ 0x5a))
		fail("%s: inline read-back %04x mismatch", what, addr);
}

/* Every address from r0 to 40 bytes past ramend (wrapping). */
static void
check_paths_agree_all(avr_t * avr, const char * what)
{
	for (uint32_t a = 0; a <= (uint32_t)avr->ramend + 40; a++)
		check_addr(avr, what, (uint16_t)a);
}

/* Region boundaries only: registers, IO, extended IO, SRAM, wrapping. */
static void
check_paths_agree(avr_t * avr, const char * what)
{
	const uint16_t probes[] = {
		0, 31, 32, M328_GPIOR0, avr->ioend, avr->ioend + 1,
		MAX_IOs + 31, MAX_IOs + 32, avr->ramend, avr->ramend + 1,
		avr->ramend + 40,
	};
	for (size_t i = 0; i < sizeof(probes) / sizeof(probes[0]); i++)
		check_addr(avr, what, probes[i]);
}

static uint32_t notify_count;
static uint32_t notify_last;

static void
count_notify(struct avr_irq_t * irq, uint32_t value, void * param)
{
	notify_count++;
	notify_last = value;
}

static void
test_watch_paths(void)
{
	avr_t * avr = make_avr();

	/* Out-of-range addresses emit LOG_WARNING; capture them. */
	avr_global_logger_set(capture_logger);
	reset_log_capture();
	check_paths_agree_all(avr, "plain");
	if (log_count[LOG_WARNING] == 0)
		fail("custom logger missed wrap warnings (avr->log=LOG_ERROR)");
	avr_global_logger_set(NULL);

	/* IO register IRQ fanout */
	avr_irq_t * all = avr_iomem_getirq(avr, M328_GPIOR0, NULL, AVR_IOMEM_IRQ_ALL);
	avr_irq_t * bit0 = avr_iomem_getirq(avr, M328_GPIOR0, NULL, 0);
	if (!all || !bit0)
		fail("avr_iomem_getirq failed");
	avr_irq_register_notify(all, count_notify, NULL);
	notify_count = 0;
	avr_core_watch_write(avr, M328_GPIOR0, 0xa5);
	if (notify_count != 1 || notify_last != 0xa5 || bit0->value != 1)
		fail("inline write IO irq fanout: count %u last %02x bit0 %u",
				notify_count, notify_last, bit0->value);
	(avr_core_watch_write)(avr, M328_GPIOR0, 0x5a);
	if (notify_count != 2 || notify_last != 0x5a || bit0->value != 0)
		fail("exported write IO irq fanout: count %u last %02x bit0 %u",
				notify_count, notify_last, bit0->value);
	if (avr_core_watch_read(avr, M328_GPIOR0) != 0x5a)
		fail("read-back after IO irq write");
	check_paths_agree(avr, "io-irq");

	/* SRAM tracepoints (8 and 16 bit) */
	avr_irq_t * tp8 = avr_get_memory_irq(avr, 0x300, 0);
	avr_irq_t * tp16 = avr_get_memory_irq(avr, 0x310, 1);
	if (!tp8 || !tp16 || avr->sram_tracepoint_count != 2)
		fail("avr_get_memory_irq failed");
	avr_irq_register_notify(tp8, count_notify, NULL);
	avr_irq_register_notify(tp16, count_notify, NULL);
	notify_count = 0;
	avr_core_watch_write(avr, 0x300, 0x42);
	if (notify_count != 1 || notify_last != 0x42)
		fail("8-bit sram tracepoint: count %u last %x", notify_count, notify_last);
	avr_core_watch_write(avr, 0x301, 0x99);	/* not traced */
	if (notify_count != 1)
		fail("untraced sram write raised tracepoint");
	avr_core_watch_write(avr, 0x310, 0x34);
	avr_core_watch_write(avr, 0x311, 0x12);
	if (notify_last != 0x1234)
		fail("16-bit sram tracepoint: last %x", notify_last);
	avr->sram_tracepoint_count = 0;
	check_paths_agree(avr, "after-tracepoints");

	avr_terminate(avr);
}

/* ------------------------------------------------------------------ */
/* AVR_LOG                                                             */

static int eval_avr, eval_level, eval_arg;

static avr_t *
count_avr(avr_t * avr)
{
	eval_avr++;
	return avr;
}

static int
count_level(int level)
{
	eval_level++;
	return level;
}

static int
count_arg(int v)
{
	eval_arg++;
	return v;
}

static void
reset_evals(void)
{
	eval_avr = eval_level = eval_arg = 0;
}

static void
test_avr_log(void)
{
	avr_t * avr = make_avr();

	/* Level-filtered capture logger: behaves like std_logger but silent */
	avr_global_logger_set_level_filtered(capture_logger);

	avr->log = LOG_ERROR;
	reset_log_capture();
	reset_evals();
	AVR_LOG(count_avr(avr), count_level(LOG_TRACE), "filtered %d\n", count_arg(1));
	if (eval_avr != 1 || eval_level != 1 || eval_arg != 0)
		fail("filtered AVR_LOG: avr %d level %d arg %d evaluations",
				eval_avr, eval_level, eval_arg);
	if (log_count[LOG_TRACE])
		fail("filtered AVR_LOG reached the logger");
	AVR_TRACE(avr, "filtered trace %d\n", count_arg(2));
	if (eval_arg)
		fail("filtered AVR_TRACE evaluated its arguments");

	reset_evals();
	AVR_LOG(count_avr(avr), count_level(LOG_ERROR), "enabled %d\n", count_arg(3));
	if (eval_avr != 1 || eval_level != 1 || eval_arg != 1)
		fail("enabled AVR_LOG: avr %d level %d arg %d evaluations",
				eval_avr, eval_level, eval_arg);
	if (log_count[LOG_ERROR] != 1 || strcmp(log_last, "enabled 3\n"))
		fail("enabled AVR_LOG not delivered: '%s'", log_last);

	/* avr == NULL is never filtered */
	if (!AVR_LOG_ENABLED(NULL, LOG_ERROR) || !AVR_LOG_ENABLED(0, LOG_DEBUG))
		fail("AVR_LOG_ENABLED(NULL/0) must be true");
	reset_evals();
	AVR_LOG(NULL, LOG_DEBUG, "null avr %d\n", count_arg(4));
	if (eval_arg != 1 || log_count[LOG_DEBUG] != 1 || strcmp(log_last, "null avr 4\n"))
		fail("AVR_LOG(NULL, LOG_DEBUG) not delivered");
	AVR_LOG(0, LOG_DEBUG, "zero avr\n");
	if (log_count[LOG_DEBUG] != 2)
		fail("AVR_LOG(0, LOG_DEBUG) not delivered");

	/* Unsigned level type */
	unsigned ulevel = LOG_TRACE;
	if (AVR_LOG_ENABLED(avr, ulevel))
		fail("AVR_LOG_ENABLED(avr, unsigned LOG_TRACE) at LOG_ERROR");
	reset_evals();
	AVR_LOG(avr, ulevel, "unsigned filtered %d\n", count_arg(8));
	ulevel = LOG_ERROR;
	AVR_LOG(avr, ulevel, "unsigned kept %d\n", count_arg(9));
	if (eval_arg != 1 || strcmp(log_last, "unsigned kept 9\n"))
		fail("AVR_LOG with unsigned level: %d evals, last '%s'", eval_arg, log_last);

	/* Raising avr->log enables the message again */
	avr->log = LOG_TRACE;
	reset_evals();
	AVR_TRACE(avr, "trace on %d\n", count_arg(5));
	if (eval_arg != 1 || log_count[LOG_TRACE] != 1)
		fail("AVR_TRACE at LOG_TRACE not delivered");
	if (!AVR_LOG_ENABLED(avr, LOG_TRACE) || AVR_LOG_ENABLED(avr, LOG_DEBUG))
		fail("AVR_LOG_ENABLED mismatch for avr->log=LOG_TRACE");

	/* Custom logger set the classic way receives every level */
	avr->log = LOG_ERROR;
	avr_global_logger_set(capture_logger);
	reset_log_capture();
	reset_evals();
	for (int l = LOG_NONE; l <= LOG_DEBUG; l++)
		AVR_LOG(avr, l, "lvl %d\n", count_arg(l));
	if (eval_arg != LOG_DEBUG + 1)
		fail("custom logger: args evaluated %d times", eval_arg);
	for (int l = LOG_NONE; l <= LOG_DEBUG; l++)
		if (log_count[l] != 1)
			fail("custom logger missed level %d", l);
	if (!AVR_LOG_ENABLED(avr, LOG_DEBUG))
		fail("AVR_LOG_ENABLED must be true with a custom logger");

	/* Binary logger keeps the pre-filter (it filters by avr->log itself),
	 * and restores the custom logger (and unfiltered mode) on close. */
	char path[128];
	snprintf(path, sizeof(path), "/tmp/simavr_test_wlf_%ld.simlog", (long)getpid());
	if (!avr_binlog_open(avr, path, 0, LOG_NONE))
		fail("avr_binlog_open failed");
	reset_evals();
	AVR_LOG(avr, LOG_TRACE, "binlog filtered %d\n", count_arg(6));
	AVR_LOG(avr, LOG_ERROR, "binlog kept %d\n", count_arg(7));
	if (eval_arg != 1)
		fail("binlog: args evaluated %d times, want 1", eval_arg);
	avr_binlog_close(avr);
	if (avr_global_logger_get() != capture_logger || !avr_global_logger_unfiltered)
		fail("binlog close did not restore the custom logger");

	FILE * out = tmpfile();
	if (!out || avr_binlog_decode_file(path, out, NULL) != 0)
		fail("avr_binlog_decode_file failed");
	long sz = ftell(out);
	char * txt = calloc(1, sz + 1);
	rewind(out);
	if (fread(txt, 1, sz, out) != (size_t)sz)
		fail("read decoded binlog");
	fclose(out);
	unlink(path);
	if (!strstr(txt, "binlog kept 7") || strstr(txt, "binlog filtered"))
		fail("binlog contents wrong:\n%s", txt);
	free(txt);

	/* A level-filtered custom logger stays level-filtered across binlog */
	avr_global_logger_set_level_filtered(capture_logger);
	if (!avr_binlog_open(avr, path, 0, LOG_NONE))
		fail("avr_binlog_open (level-filtered prev) failed");
	avr_binlog_close(avr);
	unlink(path);
	if (avr_global_logger_get() != capture_logger || avr_global_logger_unfiltered)
		fail("binlog close lost the level-filtered mode of the custom logger");

	avr_global_logger_set(NULL);
	if (avr_global_logger_unfiltered)
		fail("restoring default logger must re-enable the pre-filter");
	avr_terminate(avr);
}

/* ------------------------------------------------------------------ */
/* TWI trace                                                           */

static void
test_twi_trace(void)
{
	avr_t * avr = make_avr();
	avr_irq_t * in = avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT);
	if (!in)
		fail("no TWI input irq");
	avr->data[M328_TWCR] |= 1 << M328_TWEN;

	avr_global_logger_set_level_filtered(capture_logger);
	reset_log_capture();
	avr->log = LOG_TRACE;
	avr_raise_irq(in, avr_twi_irq_msg(TWI_COND_ACK, 0, 0));
	if (!log_count[LOG_TRACE] || !log_seen_twi_irq)
		fail("TWI trace missing at LOG_TRACE");

	avr_global_logger_set(NULL);
	avr_terminate(avr);
}

int
main(int argc, char ** argv)
{
	tests_init(argc, argv);

	test_watch_paths();
	test_avr_log();
	test_twi_trace();

	tests_success();
	return 0;
}
