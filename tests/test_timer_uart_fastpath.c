/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_timer_uart_fastpath.c

	Timer, cycle timer and UART fast paths, mostly on an atmega88:
	- lazy timers: an idle timer latches TOV/OCF on time, then schedules no
	  cycle timer; TCNT reads stay exact; TIFR, TIMSK and COM writes re-arm on
	  the same period boundaries;
	- lazy timer re-arm edge cases: a TCNT write on cycle 0 (the period starts
	  before cycle 0), a TOP (ICR1) that shrinks while the overflow is lazy,
	  a COM write and an OCR == TOP write that wake a lazy timer;
	- shared enable/flag/COM registers: atmega128 timer1 (OCF1C in ETIFR)
	  stays non-lazy, attiny85 timer1 re-arms on a GTCCR COM1B write;
	- fast PWM and phase correct PWM outputs, OCR and TCNT updates;
	- shift based 16-bit TCNT1 reads for every prescaler, and an OCR1A
	  (non-TOP) update that keeps the counter phase;
	- quiet non-PWM OCR fast path (unarmed quiet updates stay lazy, armed
	  or non-quiet or PWM OCR updates still cancel/re-arm/re-raise);
	- a running core with no cycle timer batches up to run_cycle_limit;
	- "cli; rjmp .-2" ends a batch: the run quits after one iteration;
	- AVR_UART_FLAG_POLL_SLEEP is opt-in.

	The firmware is a NOP sled: with run_cycle_limit = 1 every avr_run()
	advances one cycle and processes the timers due, so the state sampled
	after each avr_run() is the state at that exact cycle. step() moves the
	PC back to the start of the sled before it reaches the 2-cycle RJMP. Registers are
	written and read through their IO handlers, between instructions.

	Copyright 2026 Artem Belevich <artemb@gmail.com>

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
#include "tests.h"
#include "sim_avr.h"
#include "sim_core.h"
#include "sim_io.h"
#include "sim_cycle_timers.h"
#include "sim_interrupts.h"
#include "sim_trace.h"
#include "avr_timer.h"
#include "avr_uart.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* atmega88 data space addresses */
enum {
	TIFR0 = 0x35, TIFR1 = 0x36,
	TCCR0A = 0x44, TCCR0B = 0x45, TCNT0 = 0x46, OCR0A = 0x47, OCR0B = 0x48,
	TIMSK0 = 0x6e, TIMSK1 = 0x6f,
	TCCR1A = 0x80, TCCR1B = 0x81, TCNT1L = 0x84, TCNT1H = 0x85,
	ICR1L = 0x86, ICR1H = 0x87, OCR1AL = 0x88, OCR1AH = 0x89,
	UCSR0A = 0xc0, UCSR0B = 0xc1,
};
enum { TOV = 1 << 0, OCFA = 1 << 1, OCFB = 1 << 2 };
/* atmega128 */
enum {
	M128_TCNT1L = 0x4c, M128_TCCR1B = 0x4e, M128_TIFR = 0x56,
	M128_OCR1CL = 0x78, M128_OCR1CH = 0x79, M128_ETIFR = 0x7c,
};
enum { M128_TOV1 = 1 << 2, M128_OCF1C = 1 << 0 };
/* attiny85 */
enum {
	T85_OCR1B = 0x4b, T85_GTCCR = 0x4c, T85_TCCR1 = 0x50, T85_TIFR = 0x58,
};
enum { T85_TOV1 = 1 << 2, T85_OCF1B = 1 << 5, T85_COM1B0 = 1 << 4 };
/* atmega8 */
enum {
	M8_OCR1AL = 0x4a, M8_OCR1AH = 0x4b, M8_TCNT1L = 0x4c, M8_TCNT1H = 0x4d,
	M8_TCCR1B = 0x4e, M8_TCCR1A = 0x4f, M8_TCNT0 = 0x52, M8_TCCR0 = 0x53,
	M8_TIFR = 0x58, M8_TIMSK = 0x59,
};
enum {
	M8_TOV0 = 1 << 0, M8_TOIE0 = 1 << 0,
	M8_TOV1 = 1 << 2, M8_TOIE1 = 1 << 2,
	M8_OCF1A = 1 << 4, M8_OCIE1A = 1 << 4,
};
/* atmega2560 */
enum {
	M2560_TIFR1 = 0x36, M2560_TIMSK1 = 0x6f,
	M2560_TCCR1A = 0x80, M2560_TCCR1B = 0x81,
	M2560_TCNT1L = 0x84, M2560_TCNT1H = 0x85,
	M2560_OCR1AL = 0x88, M2560_OCR1AH = 0x89,
	M2560_OCR1BL = 0x8a, M2560_OCR1BH = 0x8b,
	M2560_OCR1CL = 0x8c, M2560_OCR1CH = 0x8d,
};
enum {
	M2560_TOV1 = 1 << 0, M2560_OCF1A = 1 << 1,
	M2560_OCF1B = 1 << 2, M2560_OCF1C = 1 << 3,
};

#define OP_NOP          ((uint16_t)0x0000)
#define OP_RJMP(o)      (uint16_t)(0xc000 | ((o) & 0x0fff))
#define OP_LDI(r, k)    (uint16_t)(0xe000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_STS(r)       (uint16_t)(0x9200 | (((r) & 0x1f) << 4))
#define OP_LDS(r)       (uint16_t)(0x9000 | (((r) & 0x1f) << 4))
#define OP_DEC(r)       (uint16_t)(0x940a | (((r) & 0x1f) << 4))
#define OP_BRNE(k)      (uint16_t)(0xf401 | (((k) & 0x7f) << 3))
#define OP_CLI          ((uint16_t)0x94f8)
#define OP_SEI          ((uint16_t)0x9478)

/* usleep() of avr_uart's AVR_UART_FLAG_POLL_SLEEP lands here */
static unsigned usleep_calls;
int
usleep(useconds_t usec)
{
	usleep_calls++;
	return 0;
}

#define SLED_WORDS	2000
static int on_sled;

static avr_t *
make_mcu(const char * mcu, const uint16_t * code, size_t nwords)
{
	static uint16_t sled[SLED_WORDS + 1];
	on_sled = !code;
	if (!code) {
		for (int i = 0; i < SLED_WORDS; i++)
			sled[i] = OP_NOP;
		sled[SLED_WORDS] = OP_RJMP(-(SLED_WORDS + 1));
		code = sled;
		nwords = SLED_WORDS + 1;
	}
	avr_t * avr = avr_make_mcu_by_name(mcu);
	if (!avr)
		fail("%s not available", mcu);
	avr_init(avr);
	avr->frequency = 16000000;
	avr->log = LOG_ERROR;
	avr->sleep = NULL;
	avr_loadcode(avr, (uint8_t *)code, (uint32_t)(nwords * sizeof(uint16_t)), 0);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	return avr;
}

static avr_t *
make_avr(const uint16_t * code, size_t nwords)
{
	return make_mcu("atmega88", code, nwords);
}

static void
io_write(avr_t * avr, uint16_t addr, uint8_t v)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(addr);
	if (avr->io[a].w.c)
		avr->io[a].w.c(avr, addr, v, avr->io[a].w.param);
	else
		avr->data[addr] = v;
}

static uint8_t
io_read(avr_t * avr, uint16_t addr)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(addr);
	if (avr->io[a].r.c)
		return avr->io[a].r.c(avr, addr, avr->io[a].r.param);
	return avr->data[addr];
}

static avr_timer_t *
get_timer(avr_t * avr, char name)
{
	for (avr_io_t * io = avr->io_port; io; io = io->next)
		if (!strcmp(io->kind, "timer") && ((avr_timer_t *)io)->name == name)
			return (avr_timer_t *)io;
	fail("no timer%c", name);
}

/* number of cycle timers owned by @param, and the earliest one */
static int
slots_of(avr_t * avr, void * param, avr_cycle_count_t * first)
{
	int n = 0;
	for (avr_cycle_timer_slot_p t = avr->cycle_timers.timer; t; t = t->next)
		if (t->param == param) {
			if (!n && first)
				*first = t->when;
			n++;
		}
	return n;
}

static void
step(avr_t * avr)
{
	if (on_sled && avr->run_cycle_limit == 1 && avr->pc >= 2 * (SLED_WORDS - 10))
		avr->pc = 0;
	avr_run(avr);
	if (avr->state != cpu_Running)
		fail("core stopped (state %d) at cycle %" PRI_avr_cycle_count,
				avr->state, avr->cycle);
}

static void
check_tcnt0(avr_t * avr, avr_cycle_count_t start)
{
	uint8_t got = io_read(avr, TCNT0);
	uint8_t want = (uint8_t)(avr->cycle - start);
	if (got != want)
		fail("TCNT0 at cycle %" PRI_avr_cycle_count " = %u, expected %u",
				avr->cycle, got, want);
}

static int
tifr0_is(avr_t * avr, uint8_t mask)
{
	return (avr->data[TIFR0] & mask) == mask;
}

/* run one cycle at a time to @until, checking TCNT0 */
static void
run_to(avr_t * avr, avr_cycle_count_t until, avr_cycle_count_t start)
{
	while (avr->cycle < until) {
		step(avr);
		check_tcnt0(avr, start);
	}
}

/* step to @when, checking @mask in TIFR0 is clear before and set at @when */
static void
expect_latch(avr_t * avr, const char * what, uint8_t mask,
		avr_cycle_count_t when, avr_cycle_count_t start)
{
	while (avr->cycle < when) {
		if (avr->data[TIFR0] & mask)
			fail("%s latched early, cycle %" PRI_avr_cycle_count
					" expected %" PRI_avr_cycle_count,
					what, avr->cycle, when);
		step(avr);
		check_tcnt0(avr, start);
	}
	if (avr->cycle != when)
		fail("%s: stepped past %" PRI_avr_cycle_count, what, when);
	if (!tifr0_is(avr, mask))
		fail("%s not latched at cycle %" PRI_avr_cycle_count, what, when);
}

/* step to @when, checking @mask in the flag register @reg is clear before
 * and set at @when */
static void
expect_flag(avr_t * avr, const char * what, uint16_t reg, uint8_t mask,
		avr_cycle_count_t when)
{
	while (avr->cycle < when) {
		if (avr->data[reg] & mask)
			fail("%s latched early, cycle %" PRI_avr_cycle_count
					" expected %" PRI_avr_cycle_count,
					what, avr->cycle, when);
		step(avr);
	}
	if (avr->cycle != when)
		fail("%s: stepped past %" PRI_avr_cycle_count, what, when);
	if ((avr->data[reg] & mask) != mask)
		fail("%s not latched at cycle %" PRI_avr_cycle_count, what, when);
}

/* 1 if @param owns a cycle timer due at @when */
static int
has_slot_at(avr_t * avr, void * param, avr_cycle_count_t when)
{
	for (avr_cycle_timer_slot_p t = avr->cycle_timers.timer; t; t = t->next)
		if (t->param == param && t->when == when)
			return 1;
	return 0;
}

/*
 * A few cycles in: a timer started on cycle 0 takes its first overflow for
 * the start of the counter (tov_base == 0) and does not latch TOV.
 */
static void
skip_cycle0(avr_t * avr)
{
	for (int i = 0; i < 10; i++)
		step(avr);
}

/* next period boundary of a counter started at @start, strictly after @now */
static avr_cycle_count_t
next_boundary(avr_cycle_count_t start, avr_cycle_count_t now, avr_cycle_count_t period)
{
	return start + ((now - start) / period + 1) * period;
}

static avr_cycle_count_t isr_cycle;
static void
running_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_t * avr = param;
	if (value && !isr_cycle)
		isr_cycle = avr->cycle;
}

/*
 * Idle timer0 at /1, OCR0A = OCR0B = 0, no interrupt enabled, OC0A/B
 * disconnected: the flags latch once, then the timer schedules nothing.
 */
static void
test_idle_timer0(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');

	for (int i = 0; i < 10; i++)
		step(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	check_tcnt0(avr, s);
	expect_latch(avr, "OCF0A|OCF0B", OCFA | OCFB, s + 1, s);
	expect_latch(avr, "TOV0", TOV, s + 256, s);
	if (slots_of(avr, t0, NULL))
		fail("idle timer0 still has %d cycle timer(s) after the flags latched",
				slots_of(avr, t0, NULL));
	if (avr->cycle_timers.timer)
		fail("cycle timer pool not empty");

	// 50k cycles in batches of up to 10000: TCNT0 exact, no wakeups
	avr->run_cycle_limit = 10000;
	avr->run_cycle_count = 10000;
	int runs = 0;
	avr_cycle_count_t end = avr->cycle + 50000;
	while (avr->cycle < end) {
		step(avr);
		runs++;
		check_tcnt0(avr, s);
	}
	if (runs > 10)
		fail("idle timer0: %d avr_run() calls for 50000 cycles", runs);
	if (avr->cycle_timers.timer)
		fail("idle timer0 woke up");
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	run_to(avr, avr->cycle + 300, s);

	// W1C TOV0: re-armed on the next boundary, then lazy again
	io_write(avr, TIFR0, TOV);
	if (avr->data[TIFR0] & TOV)
		fail("TOV0 not cleared");
	avr_cycle_count_t b = next_boundary(s, avr->cycle, 256), when = 0;
	if (slots_of(avr, t0, &when) != 1 || when != b)
		fail("TOV0 re-arm: when %" PRI_avr_cycle_count " expected %"
				PRI_avr_cycle_count, when, b);
	expect_latch(avr, "TOV0 after W1C", TOV, b, s);
	if (slots_of(avr, t0, NULL))
		fail("timer0 not lazy again after TOV0 re-latched");

	// W1C OCF0A at a boundary + 1: that match has passed, next period
	run_to(avr, next_boundary(s, avr->cycle, 256) + 1, s);
	io_write(avr, TIFR0, OCFA);
	b = next_boundary(s, avr->cycle, 256);
	if (slots_of(avr, t0, &when) != 1 || when != b + 1)
		fail("OCF0A re-arm: when %" PRI_avr_cycle_count " expected %"
				PRI_avr_cycle_count, when, b + 1);
	expect_latch(avr, "OCF0A after W1C", OCFA, b + 1, s);
	// W1C OCF0B at a boundary: that match is still ahead
	run_to(avr, next_boundary(s, avr->cycle, 256), s);
	io_write(avr, TIFR0, OCFB);
	expect_latch(avr, "OCF0B after W1C", OCFB, avr->cycle + 1, s);
	if (slots_of(avr, t0, NULL))
		fail("timer0 not lazy again after OCF0A/B re-latched");

	// TOIE0 with the flag already set: pending at the next overflow
	run_to(avr, avr->cycle + 100, s);
	avr_irq_register_notify(t0->overflow.irq + AVR_INT_IRQ_RUNNING, running_cb, avr);
	avr->sreg[S_I] = 1;
	io_write(avr, TIMSK0, 1);
	b = next_boundary(s, avr->cycle, 256);
	if (slots_of(avr, t0, &when) != 1 || when != b)
		fail("TOIE0 re-arm: when %" PRI_avr_cycle_count " expected %"
				PRI_avr_cycle_count, when, b);
	while (!isr_cycle && avr->cycle < b + 10)
		step(avr);
	if (isr_cycle < b || isr_cycle > b + 5)
		fail("TIMER0_OVF entered at %" PRI_avr_cycle_count ", overflow at %"
				PRI_avr_cycle_count, isr_cycle, b);
	avr_terminate(avr);
}

/* OC pin level and event count, from TIMER_IRQ_OUT_COMP */
static struct oc_t {
	int level, count;
} oc[2];

static void
oc_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	struct oc_t * o = param;
	o->level = value & 1;
	o->count++;
}

static void
hook_oc(avr_t * avr, char timer)
{
	memset(oc, 0, sizeof(oc));
	for (int i = 0; i < 2; i++)
		avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ(timer),
				TIMER_IRQ_OUT_COMP + i), oc_cb, &oc[i]);
}

/* simavr fast PWM (non inverting): high from BOTTOM to OCR + 1; OCR == TOP
 * matches at the overflow and keeps the output low */
static int
fast_pwm_level(avr_cycle_count_t base, avr_cycle_count_t c, int ocr, int inverting)
{
	int high = ocr < 255 ? ((c - base) % 256) < (avr_cycle_count_t)ocr + 1 : 0;
	return inverting ? !high : high;
}

static void
check_fast_pwm(avr_t * avr, const char * what, avr_cycle_count_t base,
		avr_cycle_count_t until, int ocra, int inva, int ocrb, int invb)
{
	while (avr->cycle < until) {
		step(avr);
		check_tcnt0(avr, base);
		int a = fast_pwm_level(base, avr->cycle, ocra, inva);
		int b = fast_pwm_level(base, avr->cycle, ocrb, invb);
		if (oc[0].level != a || oc[1].level != b)
			fail("%s: OC0A/OC0B = %d/%d at cycle %" PRI_avr_cycle_count
					" (phase %u), expected %d/%d", what, oc[0].level,
					oc[1].level, avr->cycle, (unsigned)((avr->cycle - base) % 256),
					a, b);
	}
}

static void
test_fast_pwm(void)
{
	avr_t * avr = make_avr(NULL, 0);
	hook_oc(avr, '0');

	io_write(avr, OCR0A, 10);
	io_write(avr, OCR0B, 200);
	io_write(avr, TCCR0A, 0x80 | 0x20 | 0x03);	// COM0A1 COM0B1, WGM 3
	step(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	check_fast_pwm(avr, "OCR0A=10 OCR0B=200", s, s + 5 * 256, 10, 0, 200, 0);

	// OCR updates early in a period, before both matches
	run_to(avr, next_boundary(s, avr->cycle, 256) + 3, s);
	io_write(avr, OCR0A, 50);
	check_fast_pwm(avr, "OCR0A=50", s, avr->cycle + 4 * 256, 50, 0, 200, 0);
	run_to(avr, next_boundary(s, avr->cycle, 256), s);
	io_write(avr, OCR0A, 0);
	io_write(avr, OCR0B, 0);
	check_fast_pwm(avr, "OCR0A=OCR0B=0", s, avr->cycle + 4 * 256, 0, 0, 0, 0);
	// OCR == TOP: low, and high when inverting
	io_write(avr, OCR0A, 255);
	io_write(avr, OCR0B, 255);
	io_write(avr, TCCR0A, 0x80 | 0x20 | 0x10 | 0x03);	// COM0B inverting
	run_to(avr, next_boundary(s, avr->cycle, 256) + 1, s);
	check_fast_pwm(avr, "OCR=255", s, avr->cycle + 4 * 256, 255, 0, 255, 1);
	// same value again: nothing changes
	int na = oc[0].count;
	io_write(avr, OCR0A, 255);
	if (oc[0].count != na)
		fail("rewriting OCR0A with the same value raised OC0A");

	// TCNT0 write moves the phase; check from the next new boundary
	io_write(avr, OCR0A, 100);
	io_write(avr, OCR0B, 30);
	io_write(avr, TCCR0A, 0x80 | 0x20 | 0x03);
	run_to(avr, avr->cycle + 77, s);
	io_write(avr, TCNT0, 100);
	s = avr->cycle - 100;
	check_tcnt0(avr, s);
	run_to(avr, s + 256, s);
	check_fast_pwm(avr, "after TCNT0=100", s, avr->cycle + 4 * 256, 100, 0, 30, 0);
	avr_terminate(avr);
}

/*
 * simavr phase correct PWM runs the counter over 256 cycles at /1, and only
 * the compare match drives OCnx: one OC event per period at OCR + 1.
 */
static void
test_phase_correct_pwm(void)
{
	avr_t * avr = make_avr(NULL, 0);
	hook_oc(avr, '0');

	io_write(avr, OCR0A, 30);
	io_write(avr, OCR0B, 100);
	io_write(avr, TCCR0A, 0x80 | 0x20 | 0x10 | 0x01);	// COM0A1, COM0B1|0, WGM 1
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	int ocra = 30, ca = 0, cb = 0;
	avr_cycle_count_t c_ocr = 0;

	while (avr->cycle < s + 12 * 256) {
		step(avr);
		check_tcnt0(avr, s);
		avr_cycle_count_t c = avr->cycle;
		if (c == s + 6 * 256 + 10) {	// OCR0A 30 -> 60 before its match
			io_write(avr, OCR0A, 60);
			ocra = 60;
			c_ocr = c;
		}
		// expected events so far
		int ea = 0, eb = 0;
		for (avr_cycle_count_t base = s; base + 1 <= c; base += 256) {
			int o = (c_ocr && base + 256 > c_ocr) ? ocra : 30;
			if (base + o + 1 <= c)
				ea++;
			if (base + 101 <= c)
				eb++;
		}
		ca = oc[0].count;
		cb = oc[1].count;
		if (ca != ea || cb != eb)
			fail("phase correct PWM: %d/%d OC0A/OC0B matches at cycle %"
					PRI_avr_cycle_count ", expected %d/%d", ca, cb, c, ea, eb);
		if ((ca && oc[0].level != 0) || (cb && oc[1].level != 1))
			fail("phase correct PWM: OC0A/OC0B levels %d/%d", oc[0].level,
					oc[1].level);
	}
	avr_terminate(avr);
}

/* TCNT1 = ticks since @start, shifted by the prescaler */
static void
check_tcnt1(avr_t * avr, avr_cycle_count_t start, int shift)
{
	uint8_t l = io_read(avr, TCNT1L);
	uint8_t h = io_read(avr, TCNT1H);
	uint16_t got = l | (h << 8);
	uint16_t want = (uint16_t)((avr->cycle - start) >> shift);
	if (got != want)
		fail("TCNT1 /%d at cycle %" PRI_avr_cycle_count " = %u, expected %u",
				1 << shift, avr->cycle, got, want);
}

static void
test_timer1_tcnt(void)
{
	static const int shift[] = { 0, 0, 3, 6, 8, 10 };

	for (int cs = 1; cs <= 5; cs++) {
		avr_t * avr = make_avr(NULL, 0);
		avr_timer_t * t1 = get_timer(avr, '1');
		io_write(avr, OCR1AH, 0x01);
		io_write(avr, OCR1AL, 0x10);
		io_write(avr, TCCR1B, cs);
		avr_cycle_count_t s = avr->cycle;

		for (int i = 0; i < 3000; i++) {
			step(avr);
			check_tcnt1(avr, s, shift[cs]);
		}
		// big strides, wrap at /1
		avr->run_cycle_limit = 10000;
		while (avr->cycle < s + 3 * 65536 + 1000) {
			step(avr);
			check_tcnt1(avr, s, shift[cs]);
		}
		avr->run_cycle_limit = 1;
		avr->run_cycle_count = 1;

		// OCR1A 0x0110 -> 0x0210 (high byte only, written high first):
		// the match moves and the counter phase stays
		io_write(avr, TIFR1, 0xff);
		avr_cycle_count_t period = 65536ull << shift[cs];
		avr_cycle_count_t base = s + ((avr->cycle - s) / period) * period;
		avr_cycle_count_t match = base + ((avr_cycle_count_t)0x211 << shift[cs]);
		if (match < avr->cycle)
			match += period;
		io_write(avr, OCR1AH, 0x02);
		io_write(avr, OCR1AL, 0x10);
		check_tcnt1(avr, s, shift[cs]);
		avr_cycle_count_t first = 0;
		if (slots_of(avr, t1, &first) < 1 || first > match)
			fail("OCR1A /%d: no cycle timer by the new match", 1 << shift[cs]);
		// jump close to the match, then single step over it
		avr->run_cycle_limit = 10000;
		while (avr->cycle + 10000 < match - 20)
			step(avr);
		avr->run_cycle_limit = 1;
		avr->run_cycle_count = 1;
		while (avr->cycle < match) {
			if (avr->data[TIFR1] & OCFA)
				fail("OCF1A /%d latched at %" PRI_avr_cycle_count ", match at %"
						PRI_avr_cycle_count, 1 << shift[cs], avr->cycle, match);
			step(avr);
			check_tcnt1(avr, s, shift[cs]);
		}
		if (!(avr->data[TIFR1] & OCFA))
			fail("OCF1A /%d not latched at %" PRI_avr_cycle_count,
					1 << shift[cs], match);
		avr_terminate(avr);
	}
}

/* no cycle timer pending: a running core batches up to run_cycle_limit */
static void
test_idle_run_cycles(void)
{
	avr_t * avr = make_avr(NULL, 0);

	if (avr->cycle_timers.timer)
		fail("atmega88 starts with a cycle timer");
	avr->run_cycle_limit = 10000;
	avr_cycle_count_t sleep = avr_cycle_timer_process(avr);
	if (sleep != 1000 || avr->run_cycle_count != 10000)
		fail("running, no timers: sleep %" PRI_avr_cycle_count " run count %"
				PRI_avr_cycle_count ", expected 1000/10000", sleep,
				avr->run_cycle_count);
	avr->state = cpu_Sleeping;
	sleep = avr_cycle_timer_process(avr);
	if (sleep != 1000 || avr->run_cycle_count != 1000)
		fail("sleeping, no timers: sleep %" PRI_avr_cycle_count " run count %"
				PRI_avr_cycle_count ", expected 1000/1000", sleep,
				avr->run_cycle_count);
	avr->state = cpu_Running;
	avr->run_cycle_limit = 500;
	avr_cycle_timer_process(avr);
	if (avr->run_cycle_count != 500)
		fail("run_cycle_limit 500: run count %" PRI_avr_cycle_count,
				avr->run_cycle_count);
	avr_terminate(avr);
}

/*
 * TCNT0 = 200 written on cycle 10: the counter period started 190 cycles
 * before cycle 0, so its start wraps below zero. TIFR, OCR and TIMSK writes
 * must still arm the comparators in the next period, at cycle 66 + OCR + 1.
 */
static void
test_early_tcnt_preload(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');

	// flags already latched, nothing enabled: timer0 is lazy from the start
	avr->data[TIFR0] = TOV | OCFA | OCFB;
	io_write(avr, OCR0A, 10);
	io_write(avr, OCR0B, 40);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	io_write(avr, TCNT0, 200);
	if (avr->cycle >= 200)
		fail("early TCNT0: written at cycle %" PRI_avr_cycle_count, avr->cycle);
	avr_cycle_count_t s = avr->cycle - 200;	// wraps
	check_tcnt0(avr, s);
	if (slots_of(avr, t0, NULL))
		fail("early TCNT0: timer0 not lazy");
	run_to(avr, avr->cycle + 5, s);

	avr_cycle_count_t b = s + 256;	// the first boundary
	io_write(avr, TIFR0, OCFA);	// W1C: OCF0A matches at b + 11
	if (!has_slot_at(avr, t0, b + 11))
		fail("early TCNT0: TIFR0 write did not arm OCF0A at %" PRI_avr_cycle_count,
				b + 11);
	io_write(avr, OCR0A, 20);
	if (!has_slot_at(avr, t0, b + 21))
		fail("early TCNT0: OCR0A write did not arm OCF0A at %" PRI_avr_cycle_count,
				b + 21);
	io_write(avr, TIMSK0, 1 << 2);	// OCIE0B, with OCF0B set
	if (!has_slot_at(avr, t0, b + 41))
		fail("early TCNT0: TIMSK0 write did not arm OCF0B at %" PRI_avr_cycle_count,
				b + 41);
	expect_latch(avr, "OCF0A after early TCNT0", OCFA, b + 21, s);
	avr_terminate(avr);
}

/*
 * Timer1 fast PWM with TOP = ICR1, lazy for a few periods. ICR1 has no write
 * hook: 999 -> 99 applies on the next OCR1A write, from a period start
 * (tov_base) more than one new period back.
 */
static void
test_icr_top_shrink_lazy(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t1 = get_timer(avr, '1');

	avr->data[TIFR1] = TOV | OCFA | OCFB;
	io_write(avr, ICR1H, 999 >> 8);
	io_write(avr, ICR1L, 999 & 0xff);
	io_write(avr, OCR1AH, 0);
	io_write(avr, OCR1AL, 50);
	io_write(avr, TCCR1A, 0x02);		// WGM11
	skip_cycle0(avr);
	io_write(avr, TCCR1B, 0x18 | 0x01);	// WGM13 WGM12 (mode 14), /1
	avr_cycle_count_t s = avr->cycle;
	if (slots_of(avr, t1, NULL))
		fail("ICR1 TOP: timer1 not lazy");
	while (avr->cycle < s + 3937)
		step(avr);
	if (avr->cycle != s + 3937)
		fail("ICR1 TOP: stepped to %" PRI_avr_cycle_count, avr->cycle);

	io_write(avr, TIFR1, OCFA);	// W1C: armed for s + 4051, period 1000
	io_write(avr, ICR1H, 0);
	io_write(avr, ICR1L, 99);	// TOP 99: period 100, applied by...
	io_write(avr, OCR1AH, 0);
	io_write(avr, OCR1AL, 60);	// ...this write; phase 37, match at 61
	if (!has_slot_at(avr, t1, s + 3961))
		fail("ICR1 TOP shrink: OCF1A not armed at %" PRI_avr_cycle_count,
				s + 3961);
	expect_flag(avr, "OCF1A after ICR1 shrink", TIFR1, OCFA, s + 3961);
	avr_terminate(avr);
}

/* TCCR0A COM0A 0 -> toggle wakes a lazy timer0 on the same boundaries */
static void
test_com_rearm(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');
	hook_oc(avr, '0');

	io_write(avr, OCR0A, 30);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	run_to(avr, s + 256 + 100, s);
	if (slots_of(avr, t0, NULL))
		fail("COM re-arm: timer0 not lazy");
	if (oc[0].count)
		fail("COM re-arm: OC0A raised with COM0A = 0");

	io_write(avr, TCCR0A, 0x40);	// COM0A0: toggle on match, WGM 0
	avr_cycle_count_t m = s + 512 + 31;
	if (!has_slot_at(avr, t0, m))
		fail("COM re-arm: OC0A match not armed at %" PRI_avr_cycle_count, m);
	while (avr->cycle < m) {
		if (oc[0].count)
			fail("COM re-arm: OC0A toggled early at %" PRI_avr_cycle_count,
					avr->cycle);
		step(avr);
		check_tcnt0(avr, s);
	}
	if (oc[0].count != 1)
		fail("COM re-arm: %d OC0A toggles at %" PRI_avr_cycle_count ", expected 1",
				oc[0].count, m);
	run_to(avr, m + 256, s);
	if (oc[0].count != 2)
		fail("COM re-arm: %d OC0A toggles a period later, expected 2",
				oc[0].count);
	avr_terminate(avr);
}

/* OCR0A 10 -> 255 (TOP) with OCF0A clear: the match moves to the overflow,
 * which wakes the lazy tov */
static void
test_ocr_top_wakes_tov(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');

	io_write(avr, OCR0A, 10);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	run_to(avr, s + 256 + 100, s);
	if (slots_of(avr, t0, NULL))
		fail("OCR0A = TOP: timer0 not lazy");

	io_write(avr, TIFR0, OCFA);	// armed at s + 512 + 11
	io_write(avr, OCR0A, 255);
	avr_cycle_count_t b = s + 512;
	if (!has_slot_at(avr, t0, b))
		fail("OCR0A = TOP: overflow not armed at %" PRI_avr_cycle_count, b);
	expect_latch(avr, "OCF0A at TOP", OCFA, b, s);
	if (slots_of(avr, t0, NULL))
		fail("OCR0A = TOP: timer0 not lazy again after OCF0A latched");
	avr_terminate(avr);
}

/*
 * atmega128 timer1 keeps OCF1C in ETIFR, which timer3 already hooks: timer1
 * must stay non-lazy. attiny85 timer1 keeps COM1B in GTCCR: a write there
 * re-arms it.
 */
static void
test_shared_registers(void)
{
	avr_t * avr = make_mcu("atmega128", NULL, 0);
	avr_timer_t * t1 = get_timer(avr, '1');
	if (t1->lazy_state == AVR_TIMER_LAZY_ENABLED)
		fail("atmega128 timer1 is lazy, but ETIFR is hooked by timer3");
	if (get_timer(avr, '3')->lazy_state != AVR_TIMER_LAZY_ENABLED)
		fail("atmega128 timer3 is not lazy");
	io_write(avr, M128_OCR1CH, 0);
	io_write(avr, M128_OCR1CL, 100);
	skip_cycle0(avr);
	io_write(avr, M128_TCCR1B, 1);
	avr_cycle_count_t s = avr->cycle;
	expect_flag(avr, "atmega128 OCF1C", M128_ETIFR, M128_OCF1C, s + 101);
	avr->run_cycle_limit = 10000;
	while (avr->cycle + 10000 < s + 65536 - 20)
		step(avr);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	expect_flag(avr, "atmega128 TOV1", M128_TIFR, M128_TOV1, s + 65536);
	if (!slots_of(avr, t1, NULL))
		fail("atmega128 timer1 went lazy");
	uint16_t tcnt = io_read(avr, M128_TCNT1L) | (avr->data[M128_TCNT1L + 1] << 8);
	if (tcnt != (uint16_t)(avr->cycle - s))
		fail("atmega128 TCNT1 = %u, expected %u", tcnt,
				(unsigned)(uint16_t)(avr->cycle - s));
	avr_terminate(avr);

	avr = make_mcu("attiny85", NULL, 0);
	t1 = get_timer(avr, '1');
	if (t1->lazy_state != AVR_TIMER_LAZY_ENABLED)
		fail("attiny85 timer1 is not lazy");
	hook_oc(avr, '1');
	io_write(avr, T85_OCR1B, 50);
	skip_cycle0(avr);
	io_write(avr, T85_TCCR1, 1);	// CS10: /1
	s = avr->cycle;
	expect_flag(avr, "attiny85 OCF1B", T85_TIFR, T85_OCF1B, s + 51);
	expect_flag(avr, "attiny85 TOV1", T85_TIFR, T85_TOV1, s + 256);
	while (avr->cycle < s + 256 + 100)
		step(avr);
	if (slots_of(avr, t1, NULL))
		fail("attiny85 timer1 not lazy");
	io_write(avr, T85_GTCCR, T85_COM1B0);	// toggle OC1B on match
	avr_cycle_count_t m = s + 512 + 51;
	while (avr->cycle < m) {
		if (oc[1].count)
			fail("attiny85 OC1B toggled early at %" PRI_avr_cycle_count,
					avr->cycle);
		step(avr);
	}
	if (oc[1].count != 1)
		fail("attiny85 GTCCR COM1B: %d OC1B toggles at %" PRI_avr_cycle_count
				", expected 1", oc[1].count, m);
	avr_terminate(avr);
}

static unsigned iomem_events;
static void
iomem_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	iomem_events++;
}

/*
 * AVR_IOMEM_IRQ_ALL hook on TIFR0 with an idle Timer0: avr_regbit_set() writes
 * through avr_core_watch_write() even when the flag is already 1, so the timer
 * must stay non-lazy and the hook must see every overflow and compare match.
 */
static void
test_iomem_irq_blocks_lazy(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');

	iomem_events = 0;
	avr_irq_register_notify(
			avr_iomem_getirq(avr, TIFR0, "tifr0", AVR_IOMEM_IRQ_ALL),
			iomem_cb, NULL);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	// 10 full periods: each has OCF0A, OCF0B, and TOV0 (3 writes to TIFR0)
	run_to(avr, s + 10 * 256, s);
	if (t0->tov_lazy)
		fail("TIFR0 AVR_IOMEM_IRQ_ALL: timer0 went lazy");
	if (slots_of(avr, t0, NULL) != 3)
		fail("TIFR0 AVR_IOMEM_IRQ_ALL: %d active slots, expected 3",
				slots_of(avr, t0, NULL));
	if (iomem_events != 30)
		fail("TIFR0 AVR_IOMEM_IRQ_ALL: %u events in 10 periods, expected 30",
				iomem_events);
	avr_terminate(avr);
}

/* run_cycle_limit set by the application survives avr_reset() (e.g. WDT) */
static void
test_run_cycle_limit_across_reset(void)
{
	avr_t * avr = make_avr(NULL, 0);

	if (avr->run_cycle_limit != 1)
		fail("initial run_cycle_limit = %" PRI_avr_cycle_count,
				avr->run_cycle_limit);
	avr->run_cycle_limit = 10000;
	avr_reset(avr);
	if (avr->run_cycle_limit != 10000)
		fail("run_cycle_limit after avr_reset = %" PRI_avr_cycle_count
				", expected 10000", avr->run_cycle_limit);
	avr_cycle_timer_process(avr);
	if (avr->run_cycle_count != 10000)
		fail("run_cycle_count after avr_reset = %" PRI_avr_cycle_count
				", expected 10000", avr->run_cycle_count);
	avr_terminate(avr);
}

/*
 * Stopping (CS=0) a lazy timer syncs tov_base before clearing tov_lazy; a
 * non-reset reconfigure while lazy or a subsequent restart keeps exact phase.
 */
static void
test_stop_lazy_restart_phase(void)
{
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');

	io_write(avr, OCR0A, 40);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s = avr->cycle;
	run_to(avr, s + 10 * 256 + 73, s);
	if (!t0->tov_lazy || slots_of(avr, t0, NULL))
		fail("stop lazy: timer0 not lazy before stop");

	// CS=0 stop must sync tov_base to the current period start
	io_write(avr, TCCR0B, 0);
	if (t0->tov_lazy || slots_of(avr, t0, NULL))
		fail("stop lazy: timer0 still active after CS=0");
	if (t0->tov_base != s + 10 * 256)
		fail("stop lazy: tov_base %" PRI_avr_cycle_count " expected %"
				PRI_avr_cycle_count, t0->tov_base, s + 10 * 256);

	// restart after stop: fresh phase from restart cycle, latches and goes lazy
	for (int i = 0; i < 37; i++)
		step(avr);
	io_write(avr, TIFR0, 0xff);
	io_write(avr, TCCR0B, 1);
	avr_cycle_count_t s2 = avr->cycle;
	expect_latch(avr, "OCF0A after restart", OCFA, s2 + 41, s2);
	expect_latch(avr, "TOV0 after restart", TOV, s2 + 256, s2);
	if (!t0->tov_lazy || slots_of(avr, t0, NULL))
		fail("stop lazy: timer0 not lazy after restart");

	// non-reset reconfigure while lazy (via ioctl) preserves phase
	run_to(avr, s2 + 5 * 256 + 20, s2);
	uint32_t trace = 0;
	if (avr_ioctl(avr, AVR_IOCTL_TIMER_SET_TRACE('0'), &trace) < 0)
		fail("AVR_IOCTL_TIMER_SET_TRACE");
	if (t0->tov_base != s2 + 5 * 256)
		fail("reconfigure lazy: tov_base %" PRI_avr_cycle_count " expected %"
				PRI_avr_cycle_count, t0->tov_base, s2 + 5 * 256);
	check_tcnt0(avr, s2);
	io_write(avr, TIFR0, OCFA);
	expect_latch(avr, "OCF0A after lazy reconfigure", OCFA, s2 + 5 * 256 + 41, s2);
	avr_terminate(avr);
}

/*
 * Shared-TIMSK MCU (atmega8: timers 0/1/2 share TIMSK and TIFR) and a
 * 3-comparator MCU (atmega2560 timer1 with A/B/C).
 */
static void
test_shared_timsk_and_3comp(void)
{
	// atmega8: shared TIMSK/TIFR across timer0 and timer1
	avr_t * avr = make_mcu("atmega8", NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');
	avr_timer_t * t1 = get_timer(avr, '1');

	if (t0->lazy_state != AVR_TIMER_LAZY_ENABLED ||
			t1->lazy_state != AVR_TIMER_LAZY_ENABLED)
		fail("atmega8: timer0/timer1 not lazy-enabled");
	io_write(avr, M8_OCR1AH, 0);
	io_write(avr, M8_OCR1AL, 60);
	skip_cycle0(avr);
	io_write(avr, M8_TCCR0, 1);
	avr_cycle_count_t s0 = avr->cycle;
	step(avr);
	io_write(avr, M8_TCCR1B, 1);
	avr_cycle_count_t s1 = avr->cycle;
	expect_flag(avr, "atmega8 OCF1A", M8_TIFR, M8_OCF1A, s1 + 61);
	expect_flag(avr, "atmega8 TOV0", M8_TIFR, M8_TOV0, s0 + 256);
	if (!t0->tov_lazy || slots_of(avr, t0, NULL))
		fail("atmega8: timer0 did not go lazy");
	// batch across timer1's first overflow so timer1 goes lazy too
	avr->run_cycle_limit = 10000;
	while (avr->cycle < s1 + 65536 + 500)
		step(avr);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || slots_of(avr, t0, NULL))
		fail("atmega8: timer0/timer1 not both lazy");

	// writing shared TIMSK wakes both timers on their exact boundaries
	avr_cycle_count_t b0 = next_boundary(s0, avr->cycle, 256);
	avr_cycle_count_t b1 = s1 + ((avr->cycle - s1) / 65536) * 65536 + 61;
	if (b1 <= avr->cycle)
		b1 += 65536;
	isr_cycle = 0;
	avr_irq_register_notify(t0->overflow.irq + AVR_INT_IRQ_RUNNING, running_cb, avr);
	avr->sreg[S_I] = 1;
	io_write(avr, M8_TIMSK, M8_TOIE0 | M8_OCIE1A);
	if (!has_slot_at(avr, t0, b0))
		fail("atmega8: TIMSK did not re-arm timer0 at %" PRI_avr_cycle_count, b0);
	if (!has_slot_at(avr, t1, b1))
		fail("atmega8: TIMSK did not re-arm timer1 compA at %" PRI_avr_cycle_count, b1);
	while (!isr_cycle && avr->cycle < b0 + 10)
		step(avr);
	if (isr_cycle < b0 || isr_cycle > b0 + 5)
		fail("atmega8: TIMER0_OVF entered at %" PRI_avr_cycle_count
				", overflow at %" PRI_avr_cycle_count, isr_cycle, b0);
	avr_terminate(avr);

	// atmega2560: 3-comparator timer1 (A/B/C)
	avr = make_mcu("atmega2560", NULL, 0);
	t1 = get_timer(avr, '1');
	if (t1->lazy_state != AVR_TIMER_LAZY_ENABLED)
		fail("atmega2560: timer1 not lazy-enabled");
	io_write(avr, M2560_OCR1AH, 0);
	io_write(avr, M2560_OCR1AL, 50);
	io_write(avr, M2560_OCR1BH, 0);
	io_write(avr, M2560_OCR1BL, 120);
	io_write(avr, M2560_OCR1CH, 0);
	io_write(avr, M2560_OCR1CL, 200);
	skip_cycle0(avr);
	io_write(avr, M2560_TCCR1B, 1);
	avr_cycle_count_t s = avr->cycle;
	expect_flag(avr, "atmega2560 OCF1A", M2560_TIFR1, M2560_OCF1A, s + 51);
	expect_flag(avr, "atmega2560 OCF1B", M2560_TIFR1, M2560_OCF1B, s + 121);
	expect_flag(avr, "atmega2560 OCF1C", M2560_TIFR1, M2560_OCF1C, s + 201);
	avr->run_cycle_limit = 10000;
	while (avr->cycle + 10000 < s + 65536 - 20)
		step(avr);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	expect_flag(avr, "atmega2560 TOV1", M2560_TIFR1, M2560_TOV1, s + 65536);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL))
		fail("atmega2560: timer1 did not go lazy");

	// batch across two lazy periods, then W1C OCF1C and verify exact re-arm
	avr->run_cycle_limit = 10000;
	while (avr->cycle < s + 3 * 65536 + 50)
		step(avr);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
	uint16_t tcnt = io_read(avr, M2560_TCNT1L) | (avr->data[M2560_TCNT1H] << 8);
	if (tcnt != (uint16_t)(avr->cycle - s))
		fail("atmega2560: TCNT1 = %u, expected %u", tcnt,
				(unsigned)(uint16_t)(avr->cycle - s));
	avr_cycle_count_t base = s + ((avr->cycle - s) / 65536) * 65536;
	avr_cycle_count_t mc = base + 201;
	if (mc <= avr->cycle)
		mc += 65536;
	io_write(avr, M2560_TIFR1, M2560_OCF1C);
	if (slots_of(avr, t1, NULL) != 1 || !has_slot_at(avr, t1, mc))
		fail("atmega2560: OCF1C not re-armed at %" PRI_avr_cycle_count, mc);
	expect_flag(avr, "atmega2560 OCF1C re-arm", M2560_TIFR1, M2560_OCF1C, mc);
	if (slots_of(avr, t1, NULL))
		fail("atmega2560: timer1 not lazy again after OCF1C re-latched");

	// OCR1C fast-path update (high + low byte) while lazy
	io_write(avr, M2560_TIFR1, M2560_OCF1C);
	io_write(avr, M2560_OCR1CH, 300 >> 8);
	io_write(avr, M2560_OCR1CL, 300 & 0xff);
	avr_cycle_count_t mc2 = base + 301;
	if (mc2 < avr->cycle)
		mc2 += 65536;
	if (!has_slot_at(avr, t1, mc2))
		fail("atmega2560: OCR1C=300 not armed at %" PRI_avr_cycle_count, mc2);
	expect_flag(avr, "atmega2560 OCF1C=300", M2560_TIFR1, M2560_OCF1C, mc2);
	tcnt = io_read(avr, M2560_TCNT1L) | (avr->data[M2560_TCNT1H] << 8);
	if (tcnt != (uint16_t)(avr->cycle - s))
		fail("atmega2560: TCNT1 after OCR1C write = %u, expected %u", tcnt,
				(unsigned)(uint16_t)(avr->cycle - s));
	avr_terminate(avr);
}
static unsigned
count_rjmp_records(const char * path, uint32_t pc)
{
	FILE * f = tmpfile();
	avr_trace_decode_opts_t o = { .pc_min = pc, .pc_max = pc, .has_pc_filter = 1 };
	if (!f || avr_trace_decode_file(path, f, &o) != 0)
		fail("avr_trace_decode_file %s", path);
	rewind(f);
	char line[256];
	unsigned n = 0;
	while (fgets(line, sizeof(line), f))
		if (line[0] != '#' && line[0] != '\n')
			n++;
	fclose(f);
	return n;
}

/*
 * A 200 iteration loop, then "cli; rjmp .-2": with run_cycle_limit = 10000
 * the run quits after one rjmp iteration (cycle 603, and one rjmp record in
 * a binary trace), not at the end of a 10000 cycle batch.
 */
static void
test_cli_rjmp_exit(void)
{
	static const uint16_t prog[] = {
		OP_LDI(16, 200), OP_DEC(16), OP_BRNE(-2), OP_CLI, OP_RJMP(-1),
	};
	enum { RJMP_PC = 8, END_CYCLE = 1 + 199 * 3 + 2 + 1 + 2 };
	char dir[] = "/tmp/simavr_fastpath_XXXXXX";
	char path[64];

	if (!mkdtemp(dir))
		fail("mkdtemp");
	snprintf(path, sizeof(path), "%s/t.simtrace", dir);
	for (int mode = 0; mode < 3; mode++) {	// no trace, streaming, ring
		avr_t * avr = make_avr(prog, sizeof(prog) / sizeof(prog[0]));
		avr->run_cycle_limit = 10000;
		if (mode && !avr_trace_open(avr, path, mode == 2 ? 64 : 0))
			fail("avr_trace_open");
		int runs = 0;
		while (avr->state == cpu_Running && runs < 1000) {
			avr_run(avr);
			runs++;
		}
		if (avr->state != cpu_Done)
			fail("cli; rjmp .-2 (mode %d): state %d after %d runs", mode,
					avr->state, runs);
		if (avr->pc != RJMP_PC || avr->cycle != END_CYCLE)
			fail("cli; rjmp .-2 (mode %d): quit at pc 0x%x cycle %"
					PRI_avr_cycle_count ", expected 0x%x cycle %d", mode,
					avr->pc, avr->cycle, RJMP_PC, END_CYCLE);
		if (runs > 4)
			fail("cli; rjmp .-2 (mode %d): %d avr_run() calls", mode, runs);
		if (mode)
			avr_trace_close(avr);
		avr_terminate(avr);
		if (mode) {
			unsigned n = count_rjmp_records(path, RJMP_PC);
			if (n != 1)
				fail("cli; rjmp .-2 (mode %d): %u rjmp trace records, expected 1",
						mode, n);
			unlink(path);
		}
	}
	rmdir(dir);

	// interrupts on: "rjmp .-2" keeps running in full batches
	static const uint16_t idle[] = { OP_SEI, OP_RJMP(-1) };
	avr_t * avr = make_avr(idle, 2);
	avr->run_cycle_limit = 10000;
	for (int i = 0; i < 10; i++)
		step(avr);
	if (avr->cycle < 50000)
		fail("sei; rjmp .-2: %" PRI_avr_cycle_count " cycles in 10 runs",
				avr->cycle);
	avr_terminate(avr);
}

/* a firmware polling UCSR0A with RXEN0 set and nothing to receive */
static unsigned
uart_poll(int set_flags, uint32_t flags)
{
	static const uint16_t prog[] = {
		OP_LDI(16, 0x10), OP_STS(16), UCSR0B,	// RXEN0
		OP_LDS(17), UCSR0A, OP_RJMP(-3),
	};
	avr_t * avr = make_avr(prog, sizeof(prog) / sizeof(prog[0]));
	uint32_t f = 0;

	if (avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &f) < 0)
		fail("AVR_IOCTL_UART_GET_FLAGS");
	if (!set_flags && f != AVR_UART_FLAG_STDIO)
		fail("UART0 default flags 0x%x, expected AVR_UART_FLAG_STDIO", f);
	if (set_flags && avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags) < 0)
		fail("AVR_IOCTL_UART_SET_FLAGS");
	usleep_calls = 0;
	for (int i = 0; i < 4000; i++)
		step(avr);
	avr_terminate(avr);
	return usleep_calls;
}

static void
test_ocr_write_on_other_match(void)
{
	// Fast PWM: writing OCR0B on the exact cycle of OC0A's match must not
	// reset OC0A back to its BOTTOM level for the rest of the period.
	uint16_t nops[320];
	nops[0] = OP_SEI;
	for (int i = 1; i < 319; i++)
		nops[i] = OP_NOP;
	nops[319] = OP_RJMP(-1);
	avr_t * avr = make_avr(nops, 320);
	avr_irq_t * oc0a = avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ('0'),
			TIMER_IRQ_OUT_COMP + 0);

	io_write(avr, TCCR0A, 0xa3);	// Fast PWM, COM0A1|COM0B1 (non-inverting)
	io_write(avr, OCR0A, 3);	// match at elapsed == 4
	io_write(avr, OCR0B, 100);
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);	// /1
	avr_cycle_count_t s = avr->cycle;

	// Run through one overflow plus 4 cycles so OC0A just matched on this cycle
	avr_cycle_count_t target = s + 256 + 4;
	while (avr->cycle < target)
		step(avr);
	if (avr->cycle != target)
		fail("ocr_write_on_other_match: cycle %" PRI_avr_cycle_count
				", expected %" PRI_avr_cycle_count, avr->cycle, target);
	if ((oc0a->value & 0xff) != 0)
		fail("ocr_write_on_other_match: OC0A=%u before OCR0B write, expected 0",
				oc0a->value & 0xff);

	io_write(avr, OCR0B, 50);
	if ((oc0a->value & 0xff) != 0)
		fail("ocr_write_on_other_match: OC0A reset to %u after OCR0B write",
				oc0a->value & 0xff);
	for (int i = 0; i < 20; i++) {
		step(avr);
		if ((oc0a->value & 0xff) != 0)
			fail("ocr_write_on_other_match: OC0A stuck high at +%d", i + 1);
	}
	avr_terminate(avr);
}

/* Batch forward in 10k-cycle steps until within 10k cycles of target, then
 * return to single-cycle stepping. */
static void
batch_to(avr_t * avr, avr_cycle_count_t target)
{
	avr->run_cycle_limit = 10000;
	while (avr->cycle + 10000 < target)
		step(avr);
	avr->run_cycle_limit = 1;
	avr->run_cycle_count = 1;
}

/*
 * Quiet non-PWM OCR updates while unarmed and lazy:
 * - writing OCR1A in Normal mode with TOV1/OCF1A already set, TIMSK1 == 0,
 *   TCCR1A == 0 leaves timer1 lazy (no cycle timer scheduled, tov_base
 *   untouched); clearing OCF1A (TIFR1) or enabling OCIE1A (TIMSK1) re-arms
 *   at the new OCR1A and fires on the exact cycle;
 * - quietly transitioning OCR1A < TOP -> == TOP -> < TOP (including A->B->A
 *   back to the original value) while TOV1 is lazy, then clearing OCF1A;
 * - armed-but-quiet OCR write cancels its stale slot; unarmed non-quiet
 *   OCR == TOP -> < TOP write arms immediately in the current period;
 * - Fast PWM OCR update on a quiet unarmed comparator (OCR0B with COM0B == 0)
 *   still runs comp_on_tov for ahead comparators and applies the new OCR0B.
 */
static void
test_quiet_ocr_fastpath(void)
{
	// 1. Quiet OCR1A update in Normal mode, then W1C OCF1A
	avr_t * avr = make_avr(NULL, 0);
	avr_timer_t * t1 = get_timer(avr, '1');

	io_write(avr, OCR1AH, 0x00);
	io_write(avr, OCR1AL, 0x40);
	skip_cycle0(avr);
	io_write(avr, TCCR1B, 1);	// Normal mode, /1, TOP = 0xffff
	avr_cycle_count_t s = avr->cycle;
	expect_flag(avr, "quiet OCR1A init OCF1A", TIFR1, OCFA, s + 0x41);
	batch_to(avr, s + 65536 - 20);
	expect_flag(avr, "quiet OCR1A init TOV1", TIFR1, TOV, s + 65536);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || (t1->comp_armed & 1))
		fail("quiet OCR1A: timer1 not lazy after initial latches");

	// Batch across two lazy periods so tov_base lags behind
	batch_to(avr, s + 3 * 65536 + 10100);
	avr_cycle_count_t old_base = t1->tov_base;
	avr_cycle_count_t base = s + ((avr->cycle - s) / 65536) * 65536;
	if (old_base == base)
		fail("quiet OCR1A: expected lagging tov_base before quiet OCR write");

	// Quiet OCR1A update: must keep timer lazy and avoid syncing tov_base
	io_write(avr, OCR1AH, 0x01);
	io_write(avr, OCR1AL, 0x20);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || (t1->comp_armed & 1))
		fail("quiet OCR1A: update woke timer1");
	if (t1->tov_base != old_base)
		fail("quiet OCR1A: quiet early return synced tov_base");
	check_tcnt1(avr, s, 0);

	// W1C OCF1A re-arms at the new OCR1A (0x0120 -> match at +0x0121)
	avr_cycle_count_t m = base + 0x0121;
	if (m <= avr->cycle)
		m += 65536;
	io_write(avr, TIFR1, OCFA);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) != 1 || !has_slot_at(avr, t1, m))
		fail("quiet OCR1A: W1C OCF1A did not arm at %" PRI_avr_cycle_count, m);
	batch_to(avr, m - 20);
	expect_flag(avr, "OCF1A after quiet OCR1A update", TIFR1, OCFA, m);
	check_tcnt1(avr, s, 0);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL))
		fail("quiet OCR1A: timer1 not lazy again after OCF1A latched");

	// 2. Quiet OCR1A update, then enable OCIE1A (TIMSK1)
	avr_cycle_count_t b2 = s + ((avr->cycle - s) / 65536) * 65536;
	uint16_t next_ocr = (uint16_t)(avr->cycle - b2 + 120);
	avr_cycle_count_t m2 = b2 + next_ocr + 1;
	io_write(avr, OCR1AH, next_ocr >> 8);
	io_write(avr, OCR1AL, next_ocr & 0xff);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || (t1->comp_armed & 1))
		fail("quiet OCR1A (OCIE1A): update woke timer1");
	isr_cycle = 0;
	avr_irq_register_notify(t1->comp[AVR_TIMER_COMPA].interrupt.irq + AVR_INT_IRQ_RUNNING,
			running_cb, avr);
	avr->sreg[S_I] = 1;
	io_write(avr, TIMSK1, OCFA);	// OCIE1A
	if (slots_of(avr, t1, NULL) != 1 || !has_slot_at(avr, t1, m2))
		fail("quiet OCR1A: TIMSK1 OCIE1A did not arm at %" PRI_avr_cycle_count, m2);
	while (!isr_cycle && avr->cycle < m2 + 10)
		step(avr);
	if (isr_cycle < m2 || isr_cycle > m2 + 5)
		fail("quiet OCR1A: TIMER1_COMPA entered at %" PRI_avr_cycle_count
				", match at %" PRI_avr_cycle_count, isr_cycle, m2);
	avr_terminate(avr);

	// 3. Quiet OCR1A < TOP -> == TOP -> < TOP (and A->B->A cache update) while lazy
	avr = make_avr(NULL, 0);
	t1 = get_timer(avr, '1');
	avr->data[TIFR1] = TOV | OCFA | OCFB;
	io_write(avr, OCR1AH, 0x00);
	io_write(avr, OCR1AL, 0x40);
	skip_cycle0(avr);
	io_write(avr, TCCR1B, 1);	// Normal mode, /1, TOP = 0xffff
	s = avr->cycle;
	if (!t1->tov_lazy || slots_of(avr, t1, NULL))
		fail("quiet OCR1A TOP: timer1 not lazy from start");

	// Advance two periods while lazy, then quietly raise OCR1A to TOP (0xffff)
	batch_to(avr, s + 2 * 65536 + 10100);
	old_base = t1->tov_base;
	io_write(avr, OCR1AH, 0xff);
	io_write(avr, OCR1AL, 0xff);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || (t1->comp_armed & 1) ||
			t1->tov_base != old_base)
		fail("quiet OCR1A = TOP: update woke lazy timer1");

	// W1C OCF1A must now wake TOV1 to fire the TOP match at the next overflow
	avr_cycle_count_t b_top = next_boundary(s, avr->cycle, 65536);
	io_write(avr, TIFR1, OCFA);
	if (t1->tov_lazy || slots_of(avr, t1, NULL) != 1 || !has_slot_at(avr, t1, b_top))
		fail("quiet OCR1A = TOP: W1C OCF1A did not wake TOV1 at %"
				PRI_avr_cycle_count, b_top);
	batch_to(avr, b_top - 20);
	expect_flag(avr, "OCF1A at TOP after quiet OCR1A=TOP", TIFR1, OCFA, b_top);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL))
		fail("quiet OCR1A = TOP: timer1 not lazy again after TOP match");

	// Quietly lower OCR1A back below TOP while lazy, then A -> B -> A round-trip
	batch_to(avr, b_top + 2 * 65536 + 10050);
	old_base = t1->tov_base;
	io_write(avr, OCR1AH, 0x00);
	io_write(avr, OCR1AL, 0x80);
	io_write(avr, OCR1AH, 0x02);
	io_write(avr, OCR1AL, 0x00);
	io_write(avr, OCR1AH, 0x00);
	io_write(avr, OCR1AL, 0x80);	// back to 0x0080: kills missing comp_ocr update
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) || (t1->comp_armed & 1) ||
			t1->tov_base != old_base)
		fail("quiet OCR1A A->B->A: update woke lazy timer1");
	base = s + ((avr->cycle - s) / 65536) * 65536;
	avr_cycle_count_t m_rt = base + 0x81;
	if (m_rt <= avr->cycle)
		m_rt += 65536;
	io_write(avr, TIFR1, OCFA);
	if (!t1->tov_lazy || slots_of(avr, t1, NULL) != 1 || !has_slot_at(avr, t1, m_rt))
		fail("quiet OCR1A A->B->A: W1C OCF1A did not arm at %" PRI_avr_cycle_count, m_rt);
	batch_to(avr, m_rt - 20);
	expect_flag(avr, "OCF1A after quiet OCR1A A->B->A", TIFR1, OCFA, m_rt);
	avr_terminate(avr);

	// 4. Guard checks: armed-but-quiet must cancel stale slot; unarmed non-quiet
	//    OCR == TOP -> < TOP must arm in the current period.
	avr = make_avr(NULL, 0);
	t1 = get_timer(avr, '1');
	avr->data[TIFR1] = TOV | OCFA | OCFB;
	io_write(avr, OCR1AH, 0x00);
	io_write(avr, OCR1AL, 0x40);
	skip_cycle0(avr);
	io_write(avr, TCCR1B, 1);
	s = avr->cycle;
	io_write(avr, TCCR1A, 0x40);	// COM1A=toggle -> arms compA at s + 0x41
	if (!(t1->comp_armed & 1) || !has_slot_at(avr, t1, s + 0x41))
		fail("armed-but-quiet: compA not armed");
	io_write(avr, TCCR1A, 0x00);	// quiet now, but stale slot still armed
	io_write(avr, OCR1AH, 0x01);
	io_write(avr, OCR1AL, 0x00);	// must cancel stale slot, not take early return
	if ((t1->comp_armed & 1) || has_slot_at(avr, t1, s + 0x41))
		fail("armed-but-quiet: OCR write left stale compA slot armed");
	io_write(avr, TIFR1, OCFA);
	expect_flag(avr, "OCF1A after armed-but-quiet OCR write", TIFR1, OCFA, s + 0x101);

	// Unarmed non-quiet: OCR1A = TOP with clear OCF1A, then lowered while ahead
	io_write(avr, OCR1AH, 0xff);
	io_write(avr, OCR1AL, 0xff);
	io_write(avr, TIFR1, OCFA);	// wakes TOV1, compA itself stays unarmed
	if (t1->comp_armed & 1)
		fail("unarmed non-quiet: compA unexpectedly armed at TOP");
	io_write(avr, OCR1AH, 0x02);
	io_write(avr, OCR1AL, 0x00);	// match at s + 0x201 is still ahead
	if (!(t1->comp_armed & 1) || !has_slot_at(avr, t1, s + 0x201))
		fail("unarmed non-quiet: lowering OCR1A from TOP did not arm compA");
	expect_flag(avr, "OCF1A after unarmed non-quiet OCR1A<TOP", TIFR1, OCFA, s + 0x201);
	avr_terminate(avr);

	// 5. Fast PWM: writing a quiet unarmed OCR0B still runs comp_on_tov for
	//    ahead comparators (OC0A) and applies the new OCR0B value.
	avr = make_avr(NULL, 0);
	avr_timer_t * t0 = get_timer(avr, '0');
	hook_oc(avr, '0');
	io_write(avr, OCR0A, 40);
	io_write(avr, OCR0B, 10);
	io_write(avr, TCCR0A, 0x80 | 0x03);	// COM0A1 non-inverting, COM0B=0, Fast PWM
	skip_cycle0(avr);
	io_write(avr, TCCR0B, 1);
	s = avr->cycle;
	// Wait past OCF0B match so compB is quiet and unarmed while OC0A runs
	run_to(avr, s + 256 + 20, s);
	if (!(avr->data[TIFR0] & OCFB) || (t0->comp_armed & (1 << AVR_TIMER_COMPB)))
		fail("Fast PWM quiet OCR0B: compB not quiet/unarmed");
	// Write OCR0B before OC0A's match (phase 20 < 41): comp_on_tov re-raises OC0A
	unsigned cnt_before = oc[0].count;
	io_write(avr, OCR0B, 80);
	if (oc[0].level != 1 || oc[0].count != cnt_before + 1)
		fail("Fast PWM quiet OCR0B (before OC0A): level=%d count=%u->%u",
				oc[0].level, cnt_before, oc[0].count);
	// Write OCR0B after OC0A's match (phase 50 > 41): OC0A must not re-raise
	run_to(avr, s + 256 + 50, s);
	cnt_before = oc[0].count;
	io_write(avr, OCR0B, 120);
	if (oc[0].level != 0 || oc[0].count != cnt_before)
		fail("Fast PWM quiet OCR0B (after OC0A): level=%d count=%u->%u",
				oc[0].level, cnt_before, oc[0].count);
	// Verify OCR0B = 120 took effect
	io_write(avr, TIFR0, OCFB);
	expect_flag(avr, "Fast PWM OCF0B after quiet OCR0B=120", TIFR0, OCFB, s + 256 + 121);
	// Verify OC0A waveform for 3 full periods after quiet OCR0B updates
	while (avr->cycle < s + 5 * 256) {
		step(avr);
		check_tcnt0(avr, s);
		int want = fast_pwm_level(s, avr->cycle, 40, 0);
		if (oc[0].level != want)
			fail("Fast PWM after quiet OCR0B: OC0A=%d at phase %u, expected %d",
					oc[0].level, (unsigned)((avr->cycle - s) % 256), want);
	}
	avr_terminate(avr);
}

static void
test_uart_poll_sleep(void)
{
	unsigned n = uart_poll(0, 0);
	if (n)
		fail("UART0 polling slept %u times with the default flags", n);
	n = uart_poll(1, AVR_UART_FLAG_POLL_SLEEP | AVR_UART_FLAG_STDIO);
	if (n < 900)
		fail("AVR_UART_FLAG_POLL_SLEEP: %u usleep() calls for ~1000 polls", n);
}

int
main(int argc, char ** argv)
{
	tests_init(argc, argv);
	test_idle_timer0();
	test_early_tcnt_preload();
	test_icr_top_shrink_lazy();
	test_com_rearm();
	test_ocr_top_wakes_tov();
	test_shared_registers();
	test_iomem_irq_blocks_lazy();
	test_run_cycle_limit_across_reset();
	test_stop_lazy_restart_phase();
	test_shared_timsk_and_3comp();
	test_fast_pwm();
	test_ocr_write_on_other_match();
	test_quiet_ocr_fastpath();
	test_phase_correct_pwm();
	test_timer1_tcnt();
	test_idle_run_cycles();
	test_cli_rjmp_exit();
	test_uart_poll_sleep();
	tests_success();
	return 0;
}
