/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_incore_batch_timers.c

	Tests for flat cycle-timer storage + hot next_timer_cycle, in-core
	timer/interrupt batching, avr_run_cycles() API, and interrupt fast path:
	  1. Flat cycle-timer unit tests: register, cancel, reschedule-from-callback,
	     re-entrant register/cancel from callback, same-cycle FIFO ordering,
	     status, reset, large delta, full 64-slot capacity, pool->timer
	     linked-list invariant, and next_timer_cycle accuracy.
	  2. Differential equivalence (limit=1 vs limit=10000 vs avr_run_cycles(10000)):
	     - Timer0 CTC ISR + PORTB toggle (plus avr_run / avr_run_cycles call-count check)
	     - Timer0 Fast PWM with OC0A/OC0B IRQ capture + TOV0 ISR
	     - SPI burst (polling SPSR.SPIF + SPI_STC ISR)
	     - UART0 ISR loopback (TX UDRE + RXC ISRs)
	     - Nested & back-to-back interrupts + SEI 1-instruction delay with pending IRQ
	     - SLEEP wakeup via timer/ISR
	     - Dynamic IO registration mid-batch (pending_invalidate)
	     - Mid-batch run_cycle_limit lowering to 1
	  3. cli; rjmp .-2 exact exit cycle under limit=10000 and avr_run_cycles(10000).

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

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_avr.h"
#include "sim_core.h"
#include "sim_cycle_timers.h"
#include "sim_interrupts.h"
#include "sim_io.h"
#include "sim_irq.h"
#include "sim_jit.h"
#include "sim_trace.h"
#include "avr_ioport.h"
#include "avr_spi.h"
#include "avr_timer.h"
#include "avr_uart.h"
#include "tests.h"

/* ============================================================================
 * Minimal AVR assembler (ATmega328P)
 * ============================================================================ */

#define MAX_PROG 512
#define MAX_LBL  32
#define MAX_FIX  64

typedef struct {
	uint16_t w[MAX_PROG];
	int      n;
	int      lbl[MAX_LBL];
	struct { int pos, lbl, kind; } fix[MAX_FIX];
	int      nfix;
} asm_t;

enum { FIX_RJMP = 0, FIX_BRNE = 1, FIX_BREQ = 2, FIX_CALL = 3 };

static void a_init(asm_t * a) {
	memset(a, 0, sizeof(*a));
	for (int i = 0; i < MAX_LBL; i++)
		a->lbl[i] = -1;
}

static void a_emit(asm_t * a, uint16_t op) {
	if (a->n >= MAX_PROG)
		fail("program buffer overflow");
	a->w[a->n++] = op;
}

static void a_org(asm_t * a, int word_pos) {
	while (a->n < word_pos)
		a_emit(a, 0x0000); /* NOP */
}

static void a_label(asm_t * a, int id) {
	a->lbl[id] = a->n;
}

static void a_fix(asm_t * a, int lbl, int kind, uint16_t base) {
	if (a->nfix >= MAX_FIX)
		fail("fixup overflow");
	a->fix[a->nfix].pos = a->n;
	a->fix[a->nfix].lbl = lbl;
	a->fix[a->nfix].kind = kind;
	a->nfix++;
	a_emit(a, base);
}

static void a_link(asm_t * a) {
	for (int i = 0; i < a->nfix; i++) {
		int p = a->fix[i].pos;
		int t = a->lbl[a->fix[i].lbl];
		if (t < 0)
			fail("unresolved label %d", a->fix[i].lbl);
		int off = t - (p + 1);
		if (a->fix[i].kind == FIX_RJMP)
			a->w[p] |= (uint16_t)(off & 0x0fff);
		else if (a->fix[i].kind == FIX_CALL)
			a->w[p + 1] = (uint16_t)t;
		else
			a->w[p] |= (uint16_t)((off & 0x7f) << 3);
	}
}

#define NOP()         a_emit(A, 0x0000)
#define SEI()         a_emit(A, 0x9478)
#define CLI()         a_emit(A, 0x94f8)
#define SLEEP()       a_emit(A, 0x9588)
#define RET()         a_emit(A, 0x9508)
#define RETI()        a_emit(A, 0x9518)
#define LDI(r, k)     a_emit(A, (uint16_t)(0xe000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f)))
#define CPI(r, k)     a_emit(A, (uint16_t)(0x3000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f)))
#define INC(d)        a_emit(A, (uint16_t)(0x9403 | (((d) & 0x1f) << 4)))
#define DEC(d)        a_emit(A, (uint16_t)(0x940a | (((d) & 0x1f) << 4)))
#define ADD(d, r)     a_emit(A, (uint16_t)(0x0c00 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f)))
#define EOR(d, r)     a_emit(A, (uint16_t)(0x2400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f)))
#define PUSH(r)       a_emit(A, (uint16_t)(0x920f | (((r) & 0x1f) << 4)))
#define POP(r)        a_emit(A, (uint16_t)(0x900f | (((r) & 0x1f) << 4)))
#define IN(d, io)     a_emit(A, (uint16_t)(0xb000 | (((io) & 0x30) << 5) | (((d) & 0x1f) << 4) | ((io) & 0x0f)))
#define OUT(io, r)    a_emit(A, (uint16_t)(0xb800 | (((io) & 0x30) << 5) | (((r) & 0x1f) << 4) | ((io) & 0x0f)))
#define LDS(d, addr)  do { a_emit(A, (uint16_t)(0x9000 | (((d) & 0x1f) << 4))); a_emit(A, (uint16_t)(addr)); } while (0)
#define STS(addr, r)  do { a_emit(A, (uint16_t)(0x9200 | (((r) & 0x1f) << 4))); a_emit(A, (uint16_t)(addr)); } while (0)
#define ST_XP(r)      a_emit(A, (uint16_t)(0x920d | (((r) & 0x1f) << 4)))
#define LD_XP(d)      a_emit(A, (uint16_t)(0x900d | (((d) & 0x1f) << 4)))
#define SBIS(io, b)   a_emit(A, (uint16_t)(0x9b00 | (((io) & 0x1f) << 3) | ((b) & 7)))
#define SBIC(io, b)   a_emit(A, (uint16_t)(0x9900 | (((io) & 0x1f) << 3) | ((b) & 7)))
#define SBRS(r, b)    a_emit(A, (uint16_t)(0xfe00 | (((r) & 0x1f) << 4) | ((b) & 7)))
#define SBRC(r, b)    a_emit(A, (uint16_t)(0xfc00 | (((r) & 0x1f) << 4) | ((b) & 7)))
#define RJMP(l)       a_fix(A, (l), FIX_RJMP, 0xc000)
#define RCALL(l)      a_fix(A, (l), FIX_RJMP, 0xd000)
#define CALL(l)       do { a_fix(A, (l), FIX_CALL, 0x940e); a_emit(A, 0x0000); } while (0)
#define JMP_ABS(w)    do { a_emit(A, 0x940c); a_emit(A, (uint16_t)(w)); } while (0)
#define RJMP_REL(o)   a_emit(A, (uint16_t)(0xc000 | ((o) & 0x0fff)))
#define BRNE(l)       a_fix(A, (l), FIX_BRNE, 0xf401)
#define BREQ(l)       a_fix(A, (l), FIX_BREQ, 0xf001)
#define BRNE_REL(o)   a_emit(A, (uint16_t)(0xf401 | (((o) & 0x7f) << 3)))

/* ATmega328P IO and data addresses */
#define IO_PINB   0x03
#define IO_DDRB   0x04
#define IO_PORTB  0x05
#define IO_TCCR0A 0x24
#define IO_TCCR0B 0x25
#define IO_TCNT0  0x26
#define IO_OCR0A  0x27
#define IO_OCR0B  0x28
#define IO_SPCR   0x2C
#define IO_SPSR   0x2D
#define IO_SPDR   0x2E
#define IO_MCUSR  0x34
#define IO_SREG   0x3F
#define DATA_WDTCSR 0x0060
#define DATA_TIMSK0 0x006E
#define DATA_UCSR0A 0x00C0
#define DATA_UCSR0B 0x00C1
#define DATA_UCSR0C 0x00C2
#define DATA_UBRR0L 0x00C4
#define DATA_UBRR0H 0x00C5
#define DATA_UDR0   0x00C6

/* ATmega328P vector word positions (vector_num * 2) */
#define VEC_TIMER0_COMPA_W (14 * 2)
#define VEC_TIMER0_OVF_W   (16 * 2)
#define VEC_SPI_STC_W      (17 * 2)
#define VEC_USART_RX_W     (18 * 2)
#define VEC_USART_UDRE_W   (19 * 2)

/* ============================================================================
 * Part 1: Flat cycle-timer unit tests
 * ============================================================================ */

static void
verify_timer_pool_invariants(avr_t * avr, uint32_t expected_count)
{
	avr_cycle_timer_pool_t * pool = &avr->cycle_timers;
	if (avr->cycle_timer_count != expected_count)
		fail("cycle_timer_count=%u, expected %u", avr->cycle_timer_count, expected_count);

	if (expected_count == 0) {
		if (pool->timer != NULL)
			fail("pool->timer non-NULL when count==0");
		if (avr->next_timer_cycle != UINT64_MAX)
			fail("next_timer_cycle=%llu when empty, expected UINT64_MAX",
				 (unsigned long long)avr->next_timer_cycle);
		if (pool->timer_free != &pool->timer_slots[0])
			fail("pool->timer_free mismatch when empty");
		return;
	}

	if (pool->timer != &pool->timer_slots[0])
		fail("pool->timer != &timer_slots[0]");
	if (avr->next_timer_cycle != pool->timer_slots[0].when)
		fail("next_timer_cycle=%llu != head when=%llu",
			 (unsigned long long)avr->next_timer_cycle,
			 (unsigned long long)pool->timer_slots[0].when);
	if (expected_count < MAX_CYCLE_TIMERS) {
		if (pool->timer_free != &pool->timer_slots[expected_count])
			fail("pool->timer_free mismatch at count=%u", expected_count);
	} else {
		if (pool->timer_free != NULL)
			fail("pool->timer_free non-NULL at full capacity");
	}

	/* Walk linked list via pool->timer and verify ascending order & count */
	uint32_t walked = 0;
	avr_cycle_count_t prev_when = 0;
	for (avr_cycle_timer_slot_p t = pool->timer; t; t = t->next) {
		if (t != &pool->timer_slots[walked])
			fail("linked list slot %u out of contiguous order", walked);
		if (walked > 0 && t->when < prev_when)
			fail("timer slots not sorted at %u: %llu < %llu", walked,
				 (unsigned long long)t->when, (unsigned long long)prev_when);
		prev_when = t->when;
		walked++;
		if (walked > MAX_CYCLE_TIMERS)
			fail("linked list cycle detected");
	}
	if (walked != expected_count)
		fail("linked list length %u != count %u", walked, expected_count);
}

typedef struct {
	int               log[256];
	avr_cycle_count_t log_when[256];
	int               nlog;
	int               resched_left;
	avr_cycle_timer_t cancel_fn;
	void *            cancel_param;
	avr_cycle_timer_t add_fn;
	void *            add_param;
	avr_cycle_count_t add_delta;
	int               full_pool_hits;
} timer_test_ctx_t;

static timer_test_ctx_t g_tctx;

static avr_cycle_count_t
cb_record(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	int id = (int)(intptr_t)param;
	if (g_tctx.nlog < 256) {
		g_tctx.log[g_tctx.nlog] = id;
		g_tctx.log_when[g_tctx.nlog] = when;
		g_tctx.nlog++;
	}
	return 0;
}

static avr_cycle_count_t
cb_periodic(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	int id = (int)(intptr_t)param;
	if (g_tctx.nlog < 256) {
		g_tctx.log[g_tctx.nlog] = id;
		g_tctx.log_when[g_tctx.nlog] = when;
		g_tctx.nlog++;
	}
	if (g_tctx.resched_left > 0) {
		g_tctx.resched_left--;
		return when + 25;
	}
	return 0;
}

static avr_cycle_count_t
cb_reentrant(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	int id = (int)(intptr_t)param;
	if (g_tctx.nlog < 256) {
		g_tctx.log[g_tctx.nlog] = id;
		g_tctx.log_when[g_tctx.nlog] = when;
		g_tctx.nlog++;
	}
	/* Verify status of currently executing timer is 0 */
	if (avr_cycle_timer_status(avr, cb_reentrant, param) != 0)
		fail("reentrant callback saw non-zero self status");
	if (g_tctx.cancel_fn) {
		avr_cycle_timer_cancel(avr, g_tctx.cancel_fn, g_tctx.cancel_param);
		g_tctx.cancel_fn = NULL;
	}
	if (g_tctx.add_fn) {
		avr_cycle_timer_register(avr, g_tctx.add_delta, g_tctx.add_fn, g_tctx.add_param);
		g_tctx.add_fn = NULL;
	}
	return 0;
}

static avr_cycle_count_t
cb_periodic_full_pool(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	(void)param;
	g_tctx.full_pool_hits++;
	avr_cycle_count_t expected = 6000 + (avr_cycle_count_t)g_tctx.full_pool_hits * 10;
	if (when != expected)
		fail("full_pool periodic hit %d: when=%llu, expected %llu",
			 g_tctx.full_pool_hits, (unsigned long long)when,
			 (unsigned long long)expected);
	/* Attempt to register a 65th timer while 63 others + this reserved slot are live */
	void * extra_id = (void *)(intptr_t)(900 + g_tctx.full_pool_hits);
	avr_cycle_timer_register(avr, 5, cb_record, extra_id);
	if (avr_cycle_timer_status(avr, cb_record, extra_id) != 0)
		fail("full_pool periodic hit %d: 65th timer was not rejected!",
			 g_tctx.full_pool_hits);
	return when + 10;
}

static void
test_flat_cycle_timers(void)
{
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("avr_make_mcu_by_name failed");
	avr_init(avr);
	avr->log = LOG_NONE;
	avr->run_cycle_limit = 10000;
	verify_timer_pool_invariants(avr, 0);

	/* 1. Register out-of-order, check status, next_timer_cycle, and FIFO same-cycle order */
	memset(&g_tctx, 0, sizeof(g_tctx));
	avr->cycle = 100;
	avr_cycle_timer_register(avr, 50, cb_record, (void *)(intptr_t)1); /* 150 */
	avr_cycle_timer_register(avr, 20, cb_record, (void *)(intptr_t)2); /* 120 */
	avr_cycle_timer_register(avr, 50, cb_record, (void *)(intptr_t)3); /* 150 (after 1) */
	avr_cycle_timer_register(avr, 50, cb_record, (void *)(intptr_t)4); /* 150 (after 3) */
	avr_cycle_timer_register(avr, 80, cb_record, (void *)(intptr_t)5); /* 180 */
	verify_timer_pool_invariants(avr, 5);
	if (avr->next_timer_cycle != 120)
		fail("next_timer_cycle=%llu, expected 120", (unsigned long long)avr->next_timer_cycle);
	if (avr_cycle_timer_status(avr, cb_record, (void *)(intptr_t)2) != 21)
		fail("status(2) expected 21, got %llu",
			 (unsigned long long)avr_cycle_timer_status(avr, cb_record, (void *)(intptr_t)2));
	if (avr_cycle_timer_status(avr, cb_record, (void *)(intptr_t)99) != 0)
		fail("status(99) expected 0");

	/* Re-register existing timer (id=5 moved earlier to 110) */
	avr_cycle_timer_register(avr, 10, cb_record, (void *)(intptr_t)5); /* 110 */
	verify_timer_pool_invariants(avr, 5);
	if (avr->next_timer_cycle != 110)
		fail("re-register head next_timer_cycle=%llu, expected 110",
			 (unsigned long long)avr->next_timer_cycle);

	/* Cancel middle (id=3) and head (id=5) */
	avr_cycle_timer_cancel(avr, cb_record, (void *)(intptr_t)3);
	verify_timer_pool_invariants(avr, 4);
	avr_cycle_timer_cancel(avr, cb_record, (void *)(intptr_t)5);
	verify_timer_pool_invariants(avr, 3);
	if (avr->next_timer_cycle != 120)
		fail("after head cancel next_timer_cycle=%llu, expected 120",
			 (unsigned long long)avr->next_timer_cycle);

	/* Fire at 120 -> only id=2 */
	avr->cycle = 120;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 2);
	if (g_tctx.nlog != 1 || g_tctx.log[0] != 2)
		fail("expected id=2 at 120");

	/* Fire at 150 -> id=1 then id=4 (FIFO order preserved) */
	avr->cycle = 150;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 0);
	if (g_tctx.nlog != 3 || g_tctx.log[1] != 1 || g_tctx.log[2] != 4)
		fail("same-cycle FIFO order wrong: got %d, %d", g_tctx.log[1], g_tctx.log[2]);

	/* 2. Periodic reschedule + catch-up loop */
	memset(&g_tctx, 0, sizeof(g_tctx));
	g_tctx.resched_left = 3;
	avr->cycle = 200;
	avr_cycle_timer_register(avr, 25, cb_periodic, (void *)(intptr_t)10); /* 225 */
	avr->cycle = 280; /* catches 225, 250, 275 in one process; reschedules 300 */
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 1);
	if (g_tctx.nlog != 3 || g_tctx.log_when[0] != 225 ||
		g_tctx.log_when[1] != 250 || g_tctx.log_when[2] != 275)
		fail("periodic catch-up mismatch (nlog=%d)", g_tctx.nlog);
	if (avr->next_timer_cycle != 300)
		fail("periodic next_timer_cycle=%llu, expected 300",
			 (unsigned long long)avr->next_timer_cycle);
	avr->cycle = 300;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 0);
	if (g_tctx.nlog != 4 || g_tctx.log_when[3] != 300)
		fail("final periodic firing mismatch");

	/* 3. Re-entrant cancel + register from inside callback */
	memset(&g_tctx, 0, sizeof(g_tctx));
	avr->cycle = 400;
	g_tctx.cancel_fn = cb_record;
	g_tctx.cancel_param = (void *)(intptr_t)20;
	g_tctx.add_fn = cb_record;
	g_tctx.add_param = (void *)(intptr_t)30;
	g_tctx.add_delta = 5;
	avr_cycle_timer_register(avr, 10, cb_reentrant, (void *)(intptr_t)15); /* 410 */
	avr_cycle_timer_register(avr, 10, cb_record, (void *)(intptr_t)20);    /* 410 (cancelled by 15) */
	avr->cycle = 410;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 1);
	if (g_tctx.nlog != 1 || g_tctx.log[0] != 15 || avr->next_timer_cycle != 415)
		fail("re-entrant cancel/add mismatch (nlog=%d next=%llu)",
			 g_tctx.nlog, (unsigned long long)avr->next_timer_cycle);
	avr->cycle = 415;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 0);
	if (g_tctx.nlog != 2 || g_tctx.log[1] != 30)
		fail("re-entrant added timer did not fire");

	/* 4. Large delta (beyond 32-bit) and reset */
	avr->cycle = 1000;
	avr_cycle_count_t huge = (1ULL << 45) + 77;
	avr_cycle_timer_register(avr, huge, cb_record, (void *)(intptr_t)40);
	verify_timer_pool_invariants(avr, 1);
	if (avr->next_timer_cycle != 1000 + huge)
		fail("large delta next_timer_cycle mismatch");
	if (avr_cycle_timer_status(avr, cb_record, (void *)(intptr_t)40) != huge + 1)
		fail("large delta status mismatch");
	avr_cycle_timer_reset(avr);
	verify_timer_pool_invariants(avr, 0);

	/* 5. Full 64-slot capacity + overflow rejection + full drain in sorted order */
	memset(&g_tctx, 0, sizeof(g_tctx));
	avr->cycle = 5000;
	for (int i = 0; i < MAX_CYCLE_TIMERS; i++) {
		/* Register in reverse order to stress sorting */
		int delta = (MAX_CYCLE_TIMERS - i) * 3;
		avr_cycle_timer_register(avr, (avr_cycle_count_t)delta, cb_record, (void *)(intptr_t)(100 + i));
	}
	verify_timer_pool_invariants(avr, MAX_CYCLE_TIMERS);
	/* 65th distinct timer must be rejected without corrupting pool */
	avr_cycle_timer_register(avr, 1, cb_record, (void *)(intptr_t)999);
	verify_timer_pool_invariants(avr, MAX_CYCLE_TIMERS);
	if (avr->next_timer_cycle != 5003)
		fail("64-slot head expected 5003, got %llu", (unsigned long long)avr->next_timer_cycle);

	avr->cycle = 5000 + MAX_CYCLE_TIMERS * 3 + 10;
	avr_cycle_timer_process(avr);
	verify_timer_pool_invariants(avr, 0);
	if (g_tctx.nlog != MAX_CYCLE_TIMERS)
		fail("64-slot drain fired %d timers, expected %d", g_tctx.nlog, MAX_CYCLE_TIMERS);
	for (int i = 0; i < MAX_CYCLE_TIMERS; i++) {
		int exp_id = 100 + (MAX_CYCLE_TIMERS - 1 - i);
		if (g_tctx.log[i] != exp_id)
			fail("64-slot drain[%d]=%d, expected %d", i, g_tctx.log[i], exp_id);
	}

	/* 6. Full 64-slot pool with 1 periodic timer + 63 others (MF1):
	 *    callback tries to register a 65th timer -> rejected, periodic timer
	 *    re-arms and fires 10/10 times. */
	memset(&g_tctx, 0, sizeof(g_tctx));
	avr->cycle = 6000;
	avr_cycle_timer_register(avr, 10, cb_periodic_full_pool, (void *)(intptr_t)1);
	for (int i = 0; i < MAX_CYCLE_TIMERS - 1; i++)
		avr_cycle_timer_register(avr, (avr_cycle_count_t)(10000 + i * 10),
								 cb_record, (void *)(intptr_t)(200 + i));
	verify_timer_pool_invariants(avr, MAX_CYCLE_TIMERS);
	for (int step = 1; step <= 10; step++) {
		avr->cycle = 6000 + (avr_cycle_count_t)step * 10;
		avr_cycle_timer_process(avr);
		verify_timer_pool_invariants(avr, MAX_CYCLE_TIMERS);
		if (avr->cycle_timer_reserved != 0)
			fail("full_pool step %d: cycle_timer_reserved=%u, expected 0",
				 step, avr->cycle_timer_reserved);
	}
	if (g_tctx.full_pool_hits != 10)
		fail("full_pool periodic timer fired %d/10 times", g_tctx.full_pool_hits);
	if (g_tctx.nlog != 0)
		fail("full_pool rejected 65th timers unexpectedly fired (%d)", g_tctx.nlog);
	avr_cycle_timer_reset(avr);
	verify_timer_pool_invariants(avr, 0);
	if (avr->cycle_timer_reserved != 0)
		fail("cycle_timer_reserved non-zero after reset");

	avr_terminate(avr);
	printf("flat_cycle_timers: OK\n");
}

/* ============================================================================
 * Part 2: Differential equivalence harness (limit=1 vs limit=10000 vs avr_run_cycles)
 * ============================================================================ */

#define MAX_EV 256

typedef struct {
	uint8_t           kind;
	uint8_t           val;
	avr_cycle_count_t cycle;
} ev_t;

typedef struct {
	avr_cycle_count_t cycle;
	avr_flashaddr_t   pc;
	uint8_t           sreg, state;
	uint8_t           running_ptr;
	uint8_t           data[0x200];
	int               nev;
	ev_t              ev[MAX_EV];
	int               calls;
} snap_t;

enum {
	MODE_LIMIT1 = 0,
	MODE_LIMIT10K = 1,
	MODE_RUN_CYCLES = 2,
};

typedef void (*setup_fn)(avr_t * avr, snap_t * s);

static void
log_ev(snap_t * s, uint8_t kind, uint8_t val, avr_cycle_count_t cycle)
{
	if (s->nev < MAX_EV) {
		s->ev[s->nev].kind = kind;
		s->ev[s->nev].val = val;
		s->ev[s->nev].cycle = cycle;
		s->nev++;
	}
}

static void
run_scenario(snap_t * s, const asm_t * prog, int mode, setup_fn setup)
{
	memset(s, 0, sizeof(*s));
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("unknown MCU atmega328p");
	avr_init(avr);
	avr->log = LOG_NONE;
	avr->sleep = NULL; /* never wall-clock usleep in unit tests */
	avr_loadcode(avr, (uint8_t *)prog->w, (uint32_t)(prog->n * sizeof(uint16_t)), 0);

	/* Disable UART stdio printing so loopback stays quiet */
	uint32_t uflags = 0;
	avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &uflags);

	if (setup)
		setup(avr, s);

	if (mode == MODE_LIMIT1) {
		avr->run_cycle_limit = 1;
		avr->run_cycle_count = 1;
	} else if (mode == MODE_LIMIT10K) {
		avr->run_cycle_limit = 10000;
	} else {
		/* Leave default run_cycle_limit = 1 to verify avr_run_cycles doesn't require raising it */
		avr->run_cycle_limit = 1;
		avr->run_cycle_count = 1;
	}

	int calls = 0;
	while (calls < 400000 && (avr->state == cpu_Running || avr->state == cpu_Sleeping)) {
		if (mode == MODE_RUN_CYCLES)
			avr_run_cycles(avr, 10000);
		else
			avr_run(avr);
		calls++;
	}
	if (avr->state != cpu_Done)
		fail("mode %d did not finish (state=%d pc=%04x cycle=%llu calls=%d)",
			 mode, avr->state, avr->pc, (unsigned long long)avr->cycle, calls);

	if (mode == MODE_RUN_CYCLES && avr->run_cycle_limit != 1)
		fail("avr_run_cycles clobbered run_cycle_limit (%llu != 1)",
			 (unsigned long long)avr->run_cycle_limit);

	s->cycle = avr->cycle;
	s->pc = avr->pc;
	READ_SREG_INTO(avr, s->sreg);
	s->state = (uint8_t)avr->state;
	s->running_ptr = avr->interrupts.running_ptr;
	memcpy(s->data, avr->data, sizeof(s->data));
	s->data[R_SREG] = 0;
	s->calls = calls;
	avr_terminate(avr);
}

static void
assert_snap_match(const char * name, int mode, const snap_t * ref, const snap_t * got)
{
	if (ref->cycle != got->cycle || ref->pc != got->pc ||
		ref->sreg != got->sreg || ref->state != got->state ||
		ref->running_ptr != got->running_ptr) {
		fail("%s mode=%d mismatch: ref(cyc=%llu pc=%04x sreg=%02x st=%u rp=%u) "
			 "got(cyc=%llu pc=%04x sreg=%02x st=%u rp=%u)",
			 name, mode,
			 (unsigned long long)ref->cycle, ref->pc, ref->sreg, ref->state, ref->running_ptr,
			 (unsigned long long)got->cycle, got->pc, got->sreg, got->state, got->running_ptr);
	}
	for (size_t i = 0; i < sizeof(ref->data); i++) {
		if (ref->data[i] != got->data[i])
			fail("%s mode=%d data[0x%03zx] ref=%02x got=%02x",
				 name, mode, i, ref->data[i], got->data[i]);
	}
	if (ref->nev != got->nev)
		fail("%s mode=%d event count ref=%d got=%d", name, mode, ref->nev, got->nev);
	for (int i = 0; i < ref->nev; i++) {
		if (ref->ev[i].kind != got->ev[i].kind ||
			ref->ev[i].val != got->ev[i].val ||
			ref->ev[i].cycle != got->ev[i].cycle) {
			fail("%s mode=%d ev[%d] ref(k=%u v=%02x cyc=%llu) got(k=%u v=%02x cyc=%llu)",
				 name, mode, i,
				 ref->ev[i].kind, ref->ev[i].val, (unsigned long long)ref->ev[i].cycle,
				 got->ev[i].kind, got->ev[i].val, (unsigned long long)got->ev[i].cycle);
		}
	}
}

static void
check_all_modes(const char * name, const asm_t * prog, setup_fn setup,
				snap_t * out_ref, snap_t * out_10k, snap_t * out_rc)
{
	run_scenario(out_ref, prog, MODE_LIMIT1, setup);
	run_scenario(out_10k, prog, MODE_LIMIT10K, setup);
	run_scenario(out_rc,  prog, MODE_RUN_CYCLES, setup);
	assert_snap_match(name, MODE_LIMIT10K, out_ref, out_10k);
	assert_snap_match(name, MODE_RUN_CYCLES, out_ref, out_rc);
}

/* --- 2a. Timer0 CTC ISR + PORTB toggle + call-count reduction check --- */
static void
portb_irq_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	snap_t * s = param;
	avr_t * avr = irq->pool->avr;
	log_ev(s, 1, (uint8_t)value, avr->cycle);
}

static void
setup_portb_watch(avr_t * avr, snap_t * s)
{
	avr_irq_register_notify(
		avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), IOPORT_IRQ_PIN0),
		portb_irq_cb, s);
}

static void
test_timer0_ctc_portb(void)
{
	enum { L_MAIN = 1, L_WAIT, L_ISR };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN);
	a_org(A, VEC_TIMER0_COMPA_W);
	RJMP(L_ISR);
	a_label(A, L_MAIN);
	LDI(16, 0x01); OUT(IO_DDRB, 16);   /* PB0 output */
	LDI(17, 0x01);                     /* toggle mask */
	LDI(20, 0);                        /* ISR counter */
	LDI(16, 0x02); OUT(IO_TCCR0A, 16); /* CTC mode (WGM01) */
	LDI(16, 99);   OUT(IO_OCR0A, 16);  /* period = 100 cycles */
	LDI(16, 0x02); STS(DATA_TIMSK0, 16); /* OCIE0A */
	SEI();
	LDI(16, 0x01); OUT(IO_TCCR0B, 16); /* /1 prescaler */
	a_label(A, L_WAIT);
	CPI(20, 60);                       /* run 60 ISRs = ~6000 cycles */
	BRNE(L_WAIT);
	CLI();
	SLEEP();
	a_label(A, L_ISR);
	IN(18, IO_PORTB);
	EOR(18, 17);
	OUT(IO_PORTB, 18);
	INC(20);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("timer0_ctc_portb", A, setup_portb_watch, &ref, &s10k, &src);
	if (ref.data[20] != 60 || ref.nev < 60)
		fail("timer0_ctc_portb: r20=%u nev=%d", ref.data[20], ref.nev);
	/* 60 ISRs in ~6000 cycles must finish in <= 3 batch calls (was >= 60!) */
	if (s10k.calls > 3 || src.calls > 3)
		fail("timer0_ctc_portb: expected <= 3 batch calls, got limit10k=%d run_cycles=%d",
			 s10k.calls, src.calls);
	printf("timer0_ctc_portb: OK (cyc=%llu, limit1=%d calls, limit10k=%d, run_cycles=%d)\n",
		   (unsigned long long)ref.cycle, ref.calls, s10k.calls, src.calls);
}

/* --- 2b. Timer0 Fast PWM with OC0A/OC0B IRQs + TOV0 ISR --- */
static void
pwm_irq_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	snap_t * s = param;
	avr_t * avr = irq->pool->avr;
	log_ev(s, (uint8_t)(irq->irq & 0xff), (uint8_t)value, avr->cycle);
}

static void
setup_pwm_watch(avr_t * avr, snap_t * s)
{
	avr_irq_register_notify(
		avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ('0'), TIMER_IRQ_OUT_COMP + 0),
		pwm_irq_cb, s);
	avr_irq_register_notify(
		avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ('0'), TIMER_IRQ_OUT_COMP + 1),
		pwm_irq_cb, s);
}

static void
test_timer0_fast_pwm(void)
{
	enum { L_MAIN = 1, L_WAIT, L_OVF };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN);
	a_org(A, VEC_TIMER0_OVF_W);
	RJMP(L_OVF);
	a_label(A, L_MAIN);
	LDI(20, 0);
	LDI(16, 0xa3); OUT(IO_TCCR0A, 16); /* Fast PWM, non-inverting OC0A & OC0B */
	LDI(16, 40);   OUT(IO_OCR0A, 16);
	LDI(16, 120);  OUT(IO_OCR0B, 16);
	LDI(16, 0x01); STS(DATA_TIMSK0, 16); /* TOIE0 */
	SEI();
	LDI(16, 0x01); OUT(IO_TCCR0B, 16); /* /1 prescaler (period 256) */
	a_label(A, L_WAIT);
	CPI(20, 20);                       /* 20 PWM periods = ~5120 cycles */
	BRNE(L_WAIT);
	CLI();
	SLEEP();
	a_label(A, L_OVF);
	INC(20);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("timer0_fast_pwm", A, setup_pwm_watch, &ref, &s10k, &src);
	if (ref.data[20] != 20 || ref.nev < 40)
		fail("timer0_fast_pwm: r20=%u nev=%d", ref.data[20], ref.nev);
	if (s10k.calls > 3 || src.calls > 3)
		fail("timer0_fast_pwm: expected <= 3 batch calls, got limit10k=%d run_cycles=%d",
			 s10k.calls, src.calls);
	printf("timer0_fast_pwm: OK (cyc=%llu, ev=%d, limit10k=%d calls)\n",
		   (unsigned long long)ref.cycle, ref.nev, s10k.calls);
}

/* --- 2c. SPI burst (fast /2 clock: 16 cycles/byte, polling + STC ISR) --- */
static void
spi_out_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	snap_t * s = param;
	avr_t * avr = irq->pool->avr;
	log_ev(s, 2, (uint8_t)value, avr->cycle);
	/* Loop back inverted byte to SPDR input */
	avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_INPUT),
				  (uint8_t)(value ^ 0x55));
}

static void
setup_spi_loopback(avr_t * avr, snap_t * s)
{
	avr_irq_register_notify(
		avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_OUTPUT),
		spi_out_cb, s);
}

static void
test_spi_burst(void)
{
	enum { M_MAIN = 1, M_POLL, M_WAIT, M_ISR_WAIT, M_ISR, M_ISR_END };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(M_MAIN);
	a_org(A, VEC_SPI_STC_W);
	RJMP(M_ISR);
	a_label(A, M_MAIN);
	LDI(26, 0x00); LDI(27, 0x01);    /* X = 0x100 rx log */
	LDI(16, 0x01); OUT(IO_SPSR, 16); /* SPI2X -> fosc/2 = 16 cycles/byte */
	LDI(16, 0x50); OUT(IO_SPCR, 16); /* SPE | MSTR (polling first) */
	LDI(21, 16);                     /* 16 polled bytes */
	a_label(A, M_POLL);
	OUT(IO_SPDR, 21);
	a_label(A, M_WAIT);
	IN(17, IO_SPSR);
	SBRS(17, 7);                     /* wait SPIF */
	RJMP(M_WAIT);
	IN(18, IO_SPDR);
	ST_XP(18);
	DEC(21);
	BRNE(M_POLL);
	/* Now enable SPIE and send 16 bytes driven by SPI_STC ISR */
	LDI(22, 16);
	LDI(16, 0xd0); OUT(IO_SPCR, 16); /* SPIE | SPE | MSTR */
	SEI();
	OUT(IO_SPDR, 22);
	a_label(A, M_ISR_WAIT);
	CPI(22, 0);
	BRNE(M_ISR_WAIT);
	CLI();
	SLEEP();
	a_label(A, M_ISR);
	IN(18, IO_SPDR);
	ST_XP(18);
	DEC(22);
	BREQ(M_ISR_END);
	OUT(IO_SPDR, 22);
	a_label(A, M_ISR_END);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("spi_burst", A, setup_spi_loopback, &ref, &s10k, &src);
	if (ref.nev != 32 || ref.data[0x100] != (16 ^ 0x55) || ref.data[0x11f] != (1 ^ 0x55))
		fail("spi_burst: wrong rx data (nev=%d d0=%02x d31=%02x)",
			 ref.nev, ref.data[0x100], ref.data[0x11f]);
	if (s10k.calls > 2 || src.calls > 2)
		fail("spi_burst: expected <= 2 batch calls, got limit10k=%d run_cycles=%d",
			 s10k.calls, src.calls);
	printf("spi_burst: OK (cyc=%llu, 32 bytes, limit1=%d calls, limit10k=%d)\n",
		   (unsigned long long)ref.cycle, ref.calls, s10k.calls);
}

/* --- 2d. UART0 ISR loopback (UDRE TX ISR + RXC RX ISR) --- */
static void
uart_tx_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	snap_t * s = param;
	avr_t * avr = irq->pool->avr;
	log_ev(s, 3, (uint8_t)value, avr->cycle);
	/* Loop back transmitted byte into UART0 RX */
	avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), value);
}

static void
setup_uart_loopback(avr_t * avr, snap_t * s)
{
	avr_irq_register_notify(
		avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT),
		uart_tx_cb, s);
}

static void
test_uart_isr_loopback(void)
{
	enum { L_MAIN = 1, L_WAIT, L_RX_ISR, L_UDRE_ISR, L_UDRE_DONE };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN);
	a_org(A, VEC_USART_RX_W);
	RJMP(L_RX_ISR);
	a_org(A, VEC_USART_UDRE_W);
	RJMP(L_UDRE_ISR);
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01);        /* X = 0x100 rx buffer */
	LDI(20, 0x41);                       /* next TX char ('A') */
	LDI(21, 12);                         /* TX remaining */
	LDI(22, 0);                          /* RX count */
	LDI(16, 0x02); STS(DATA_UCSR0A, 16); /* U2X0 */
	LDI(16, 0x00); STS(DATA_UBRR0H, 16);
	LDI(16, 0x01); STS(DATA_UBRR0L, 16); /* fast baud: 16 cycles/bit */
	LDI(16, 0x06); STS(DATA_UCSR0C, 16); /* 8N1 */
	LDI(16, 0xb8); STS(DATA_UCSR0B, 16); /* RXCIE0 | UDRIE0 | RXEN0 | TXEN0 */
	SEI();
	a_label(A, L_WAIT);
	CPI(22, 12);
	BRNE(L_WAIT);
	CLI();
	SLEEP();
	a_label(A, L_RX_ISR);
	LDS(18, DATA_UDR0);
	ST_XP(18);
	INC(22);
	RETI();
	a_label(A, L_UDRE_ISR);
	CPI(21, 0);
	BREQ(L_UDRE_DONE);
	STS(DATA_UDR0, 20);
	INC(20);
	DEC(21);
	RETI();
	a_label(A, L_UDRE_DONE);
	LDI(16, 0x98); STS(DATA_UCSR0B, 16); /* disable UDRIE0 */
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("uart_isr_loopback", A, setup_uart_loopback, &ref, &s10k, &src);
	if (ref.data[22] != 12 || ref.data[0x100] != 'A' || ref.data[0x10b] != 'L')
		fail("uart_isr_loopback: rx mismatch (cnt=%u first=%02x last=%02x)",
			 ref.data[22], ref.data[0x100], ref.data[0x10b]);
	if (s10k.calls > 3 || src.calls > 3)
		fail("uart_isr_loopback: expected <= 3 batch calls, got limit10k=%d run_cycles=%d",
			 s10k.calls, src.calls);
	printf("uart_isr_loopback: OK (cyc=%llu, 12 chars, limit1=%d calls, limit10k=%d)\n",
		   (unsigned long long)ref.cycle, ref.calls, s10k.calls);
}

/* --- 2e. Nested/back-to-back IRQs + SEI 1-insn delay + dynamic IO + limit drop --- */
enum {
	HOOK_CTRL = 0x00ff, /* write trigger for custom IRQs / dynamic IO / limit drop */
	HOOK_DYN  = 0x00fe, /* dynamically registered read hook mid-batch */
	HOOK_IE   = 0x00fd, /* enable bits for custom vec A/B */
};

static struct {
	avr_int_vector_t vec_a;
	avr_int_vector_t vec_b;
	snap_t *         snap;
	int              dyn_reads;
	int              reset_count;
	int              tp_hits;
	uint8_t          tp_val;
	int              io_calls;
} g_custom;

static uint8_t
dyn_read_cb(avr_t * avr, avr_io_addr_t addr, void * param)
{
	g_custom.dyn_reads++;
	log_ev(g_custom.snap, 5, (uint8_t)(0x80 + g_custom.dyn_reads), avr->cycle);
	return (uint8_t)(0x80 + g_custom.dyn_reads);
}

static avr_cycle_count_t
timer_wake_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	log_ev(g_custom.snap, 4, 0x01, avr->cycle);
	avr_raise_interrupt(avr, &g_custom.vec_a);
	return 0;
}

static avr_cycle_count_t
timer_wake_b_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	log_ev(g_custom.snap, 4, 0x02, avr->cycle);
	avr_raise_interrupt(avr, &g_custom.vec_b);
	return 0;
}

static avr_cycle_count_t
timer_noop_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	(void)avr;
	(void)when;
	(void)param;
	return 0;
}

static void
sram_tp_notify_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	(void)irq;
	(void)param;
	g_custom.tp_hits++;
	g_custom.tp_val = (uint8_t)value;
}

static void
ctrl_write_cb(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr->data[addr] = v;
	g_custom.io_calls++;
	if (g_custom.snap)
		log_ev(g_custom.snap, 6, v, avr->cycle);
	if (v == 0x01) {
		avr_raise_interrupt(avr, &g_custom.vec_a);
	} else if (v == 0x02) {
		avr_raise_interrupt(avr, &g_custom.vec_b);
	} else if (v == 0x03) {
		/* Raise both B (lower prio) and A (higher prio) back-to-back */
		avr_raise_interrupt(avr, &g_custom.vec_b);
		avr_raise_interrupt(avr, &g_custom.vec_a);
	} else if (v == 0x10) {
		/* Register dynamic IO read hook mid-batch (triggers pending_invalidate in JIT) */
		avr_register_io_read(avr, HOOK_DYN, dyn_read_cb, NULL);
	} else if (v == 0x20) {
		/* Schedule wakeup timer 50 cycles out (for SLEEP wakeup test) */
		avr_cycle_timer_register(avr, 50, timer_wake_cb, NULL);
	} else if (v == 0x21) {
		/* Schedule timer 3 cycles out (expires on exact SEI cycle after 2-cyc STS + 1-cyc SEI) */
		avr_cycle_timer_register(avr, 3, timer_wake_cb, NULL);
	} else if (v == 0x22) {
		/* Schedule timer 5 cycles out (mid-RETI: 2-cyc STS + 3 of 4 RETI cycles) */
		avr_cycle_timer_register(avr, 5, timer_wake_b_cb, NULL);
	} else if (v == 0x23) {
		/* Schedule timer 6 cycles out (exact RETI boundary: 2-cyc STS + 4-cyc RETI) */
		avr_cycle_timer_register(avr, 6, timer_wake_b_cb, NULL);
	} else if (v == 0x24) {
		/* Schedule timer 7 cycles out (1 cycle after RETI: 2-cyc STS + 4-cyc RETI + 1) */
		avr_cycle_timer_register(avr, 7, timer_wake_b_cb, NULL);
	} else if (v == 0x25) {
		/* Schedule vec_a timer at exact cycle 50 */
		if (avr->cycle < 50)
			avr_cycle_timer_register(avr, 50 - avr->cycle, timer_wake_cb, NULL);
	} else if (v == 0x26) {
		/* Schedule no-op timer 50 cycles out (so rem < 420 during limit-drop test) */
		avr_cycle_timer_register(avr, 50, timer_noop_cb, NULL);
	} else if (v == 0x30) {
		/* Lower run_cycle_limit to 1 mid-batch */
		avr->run_cycle_limit = 1;
	} else if (v == 0x31) {
		/* Lower run_cycle_limit to 420 mid-batch */
		avr->run_cycle_limit = 420;
	} else if (v == 0x32) {
		/* Lower run_cycle_limit to 50 mid-batch (for avr_run_cycles non-thrash check) */
		avr->run_cycle_limit = 50;
	} else if (v == 0x33) {
		/* Simulate avr_gdb_init() attaching during avr_run_cycles(avr, 1) */
		avr->gdb = (struct avr_gdb_t *)(uintptr_t)1;
		avr->run_cycle_limit = 1;
	} else if (v == 0x40) {
		/* Trigger avr_reset() mid-batch (only on first hit so firmware can finish) */
		if (g_custom.reset_count == 0) {
			g_custom.reset_count++;
			avr_reset(avr);
		}
	} else if (v == 0x41) {
		/* Trigger avr_cycle_timer_reset() mid-batch without decode_cache invalidation */
		if (g_custom.reset_count == 0) {
			g_custom.reset_count++;
			avr_cycle_timer_reset(avr);
		}
	} else if (v == 0x50) {
		/* Attach an SRAM tracepoint at 0x0150 mid-batch */
		avr_irq_t * tp = avr_get_memory_irq(avr, 0x0150, 0);
		if (tp)
			avr_irq_register_notify(tp, sram_tp_notify_cb, NULL);
	}
}

static void
setup_custom_irqs(avr_t * avr, snap_t * s)
{
	memset(&g_custom, 0, sizeof(g_custom));
	g_custom.snap = s;
	g_custom.vec_a.vector = 1; /* word 2 */
	g_custom.vec_a.enable.reg = HOOK_IE;
	g_custom.vec_a.enable.bit = 0;
	g_custom.vec_a.enable.mask = 1;
	g_custom.vec_b.vector = 2; /* word 4 */
	g_custom.vec_b.enable.reg = HOOK_IE;
	g_custom.vec_b.enable.bit = 1;
	g_custom.vec_b.enable.mask = 1;
	avr_register_vector(avr, &g_custom.vec_a);
	avr_register_vector(avr, &g_custom.vec_b);
	avr_register_io_write(avr, HOOK_CTRL, ctrl_write_cb, NULL);
}

static void
test_irq_sleep_dynio(void)
{
	enum { L_MAIN = 1, L_ISR_A, L_ISR_A_END, L_ISR_B, L_DYN_LOOP, L_DYN_SKIP };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP(); /* vec 1 (word 2) */
	RJMP(L_ISR_B); NOP(); /* vec 2 (word 4) */
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01); /* X = 0x100 trail */
	LDI(24, 1);                   /* sequence counter */
	LDI(22, 0);                   /* nesting flag */
	LDI(16, 0x03); STS(HOOK_IE, 16);

	/* 1. SEI 1-instruction delay with pending IRQ */
	LDI(16, 0x01); STS(HOOK_CTRL, 16);
	SEI();
	STS(0x0180, 24);              /* delayed insn MUST run before ISR A */
	INC(24);
	ST_XP(24);
	INC(24);

	/* 2. Back-to-back A and B while I=0, then SEI (priority: A runs before B) */
	CLI();
	LDI(16, 0x03); STS(HOOK_CTRL, 16);
	SEI();
	NOP();                        /* delayed insn */
	ST_XP(24);                    /* runs between A's RETI and B */
	INC(24);

	/* 3. Nested interrupt (A re-enables I and triggers B) */
	LDI(22, 1);
	LDI(16, 0x01); STS(HOOK_CTRL, 16);
	LDI(22, 0);

	/* 4. SLEEP wakeup via timer + ISR A */
	LDI(16, 0x20); STS(HOOK_CTRL, 16); /* timer +50 cycles -> raises A */
	SLEEP();
	LDI(16, 0xee); ST_XP(16);     /* marker after wakeup */

	/* 5. Dynamic IO registration mid-batch (pending_invalidate) */
	LDI(16, 0x33); STS(HOOK_DYN, 16);
	LDI(29, 3);
	a_label(A, L_DYN_LOOP);
	LDS(19, HOOK_DYN);
	ST_XP(19);
	CPI(29, 2);
	BRNE(L_DYN_SKIP);
	LDI(16, 0x10); STS(HOOK_CTRL, 16); /* installs dyn_read_cb mid-batch */
	a_label(A, L_DYN_SKIP);
	DEC(29);
	BRNE(L_DYN_LOOP);

	CLI();
	SLEEP();

	a_label(A, L_ISR_A);
	LDI(18, 0xaa); ST_XP(18);
	ST_XP(24);
	SBRS(22, 0);
	RJMP(L_ISR_A_END);
	SEI();
	LDI(18, 0x02); STS(HOOK_CTRL, 18); /* nested B */
	LDI(18, 0xab); ST_XP(18);
	a_label(A, L_ISR_A_END);
	RETI();

	a_label(A, L_ISR_B);
	LDI(19, 0xbb); ST_XP(19);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("irq_sleep_dynio", A, setup_custom_irqs, &ref, &s10k, &src);
	if (ref.data[0x180] != 1)
		fail("SEI delayed instruction did not run before ISR A (0x180=%02x)", ref.data[0x180]);
	if (g_custom.dyn_reads != 1)
		fail("dynamic IO read hook not called after pending_invalidate (got %d)", g_custom.dyn_reads);
	/* Trail check: after wakeup 0xee, then 0x33, 0x33, 0x81 (from dyn_read_cb) */
	int found_dyn = 0;
	for (int i = 0x100; i < 0x120; i++) {
		if (ref.data[i] == 0xee && ref.data[i + 1] == 0x33 &&
			ref.data[i + 2] == 0x33 && ref.data[i + 3] == 0x81) {
			found_dyn = 1;
			break;
		}
	}
	if (!found_dyn)
		fail("irq_sleep_dynio: missing wakeup + dynamic IO sequence in trail");
	printf("irq_sleep_dynio: OK (cyc=%llu, limit10k=%d calls, run_cycles=%d calls)\n",
		   (unsigned long long)ref.cycle, s10k.calls, src.calls);
}

/* --- 2f. Mid-batch run_cycle_limit lowered to 1 exits immediately --- */
static void
test_limit_lowered_mid_batch(void)
{
	enum { L_MAIN = 1, L_LOOP };
	asm_t prog, * A = &prog;
	a_init(A);
	a_label(A, L_MAIN);
	LDI(16, 0x30);
	STS(HOOK_CTRL, 16); /* callback sets avr->run_cycle_limit = 1 */
	LDI(20, 50);
	a_label(A, L_LOOP);
	DEC(20);
	BRNE(L_LOOP);
	CLI();
	SLEEP();
	a_link(A);

	snap_t dummy;
	memset(&dummy, 0, sizeof(dummy));
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	avr_init(avr);
	avr->log = LOG_NONE;
	avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
	setup_custom_irqs(avr, &dummy);
	avr->run_cycle_limit = 10000;

	/* First avr_run() must exit right after STS (cycle 3), NOT finish the 50-iter loop! */
	avr_run(avr);
	if (avr->run_cycle_limit != 1)
		fail("limit_lowered: run_cycle_limit=%llu, expected 1",
			 (unsigned long long)avr->run_cycle_limit);
	if (avr->cycle != 3 || avr->state != cpu_Running)
		fail("limit_lowered: did not exit batch immediately (cycle=%llu state=%d)",
			 (unsigned long long)avr->cycle, avr->state);
	/* Next avr_run() must single-step exactly 1 instruction (LDI r20, 50 -> cycle 4) */
	avr_run(avr);
	if (avr->cycle != 4 || avr->data[20] != 50)
		fail("limit_lowered: next single-step wrong (cycle=%llu r20=%u)",
			 (unsigned long long)avr->cycle, avr->data[20]);
	avr_terminate(avr);
	printf("limit_lowered_mid_batch: OK\n");
}

/* --- 3. cli; rjmp .-2 exact exit cycle under limit=10000 and avr_run_cycles(10000) --- */
static void
test_cli_rjmp_exact_exit(void)
{
	asm_t prog, * A = &prog;
	a_init(A);
	LDI(16, 200);
	DEC(16);
	BRNE_REL(-2);
	CLI();
	RJMP_REL(-1);
	enum { RJMP_PC = 8, END_CYCLE = 1 + 199 * 3 + 2 + 1 + 2 };

	for (int use_rc = 0; use_rc < 2; use_rc++) {
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		if (!use_rc)
			avr->run_cycle_limit = 10000;

		int calls = 0;
		while (avr->state == cpu_Running && calls < 10) {
			if (use_rc)
				avr_run_cycles(avr, 10000);
			else
				avr_run(avr);
			calls++;
		}
		if (avr->state != cpu_Done || avr->pc != RJMP_PC || avr->cycle != END_CYCLE || calls != 1)
			fail("cli_rjmp (use_rc=%d): state=%d pc=%04x cyc=%llu calls=%d "
				 "(expected Done pc=%04x cyc=%d calls=1)",
				 use_rc, avr->state, avr->pc, (unsigned long long)avr->cycle,
				 calls, RJMP_PC, END_CYCLE);
		avr_terminate(avr);
	}
	printf("cli_rjmp_exact_exit: OK\n");
}

/* --- 4. Watchdog TIMER_RESET mid-batch --- */
static void
setup_wdt_freq(avr_t * avr, snap_t * s)
{
	(void)s;
	/* 128 kHz -> WDP=0 timeout is 2048 CPU cycles (fires mid-10k batch) */
	avr->frequency = 128000;
}

static void
test_watchdog_timer_reset(void)
{
	enum { L_AFTER_WDT = 1, L_SPIN };
	asm_t prog, * A = &prog;
	a_init(A);
	IN(16, IO_MCUSR);
	SBRC(16, 3); /* WDRF set -> jumped here after watchdog reset */
	RJMP(L_AFTER_WDT);
	LDI(17, 0x5a);
	STS(0x0100, 17);
	/* Enable watchdog reset mode (WDE=1, WDP=0 -> 2048 cycles @ 128kHz) */
	LDI(16, 0x18); STS(DATA_WDTCSR, 16); /* WDCE | WDE */
	LDI(16, 0x08); STS(DATA_WDTCSR, 16); /* WDE */
	a_label(A, L_SPIN);
	NOP();
	RJMP(L_SPIN);
	a_label(A, L_AFTER_WDT);
	LDI(17, 0xa5);
	STS(0x0101, 17);
	CLI();
	SLEEP();
	a_link(A);

	/* 1. Verify single batch call exits immediately on TIMER_RESET at pc=0, cycle=0 */
	for (int use_rc = 0; use_rc < 2; use_rc++) {
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr->sleep = NULL;
		avr->frequency = 128000;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		if (!use_rc)
			avr->run_cycle_limit = 10000;
		else
			avr->run_cycle_limit = 1;

		if (use_rc)
			avr_run_cycles(avr, 10000);
		else
			avr_run(avr);

		if (avr->state != cpu_Running || avr->pc != 0 || avr->cycle != 0 ||
			avr->data[0x100] != 0x5a || avr->data[0x101] != 0)
			fail("watchdog_timer_reset (use_rc=%d): did not exit cleanly at reset "
				 "(state=%d pc=%04x cyc=%llu d100=%02x d101=%02x)",
				 use_rc, avr->state, avr->pc, (unsigned long long)avr->cycle,
				 avr->data[0x100], avr->data[0x101]);

		/* Second call runs post-reset path and halts */
		if (use_rc)
			avr_run_cycles(avr, 10000);
		else
			avr_run(avr);
		if (avr->state != cpu_Done || avr->data[0x101] != 0xa5)
			fail("watchdog_timer_reset (use_rc=%d): post-reset path failed (state=%d d101=%02x)",
				 use_rc, avr->state, avr->data[0x101]);
		avr_terminate(avr);
	}

	/* 2. Differential equivalence across all 3 modes */
	snap_t ref, s10k, src;
	check_all_modes("watchdog_timer_reset", A, setup_wdt_freq, &ref, &s10k, &src);
	if (ref.data[0x100] != 0x5a || ref.data[0x101] != 0xa5)
		fail("watchdog_timer_reset: SRAM markers wrong (%02x %02x)",
			 ref.data[0x100], ref.data[0x101]);
	printf("watchdog_timer_reset: OK (post-reset cyc=%llu)\n", (unsigned long long)ref.cycle);
}

/* --- 5. SEI; SLEEP; with pending IRQ and with timer expiring on exact SEI cycle --- */
static void
test_sei_sleep_edge_cases(void)
{
	enum { L_MAIN = 1, L_ISR_A };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP(); /* vec_a (word 2) */
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01); /* X = 0x100 trail */
	LDI(20, 0);                   /* ISR count */
	LDI(16, 0x01); STS(HOOK_IE, 16);

	/* Case A: pending IRQ raised while I=0, then SEI; SLEEP; */
	CLI();
	LDI(16, 0x01); STS(HOOK_CTRL, 16);
	SEI();
	SLEEP();
	LDI(16, 0x11); ST_XP(16);

	/* Case B: timer expires on the EXACT SEI cycle (2-cyc STS + 1-cyc SEI = 3) before SLEEP */
	CLI();
	LDI(16, 0x21); STS(HOOK_CTRL, 16); /* timer +3 cycles -> fires at end of SEI */
	SEI();
	SLEEP();
	LDI(16, 0x22); ST_XP(16);

	CLI();
	SLEEP();

	a_label(A, L_ISR_A);
	INC(20);
	ST_XP(20);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("sei_sleep_edge_cases", A, setup_custom_irqs, &ref, &s10k, &src);
	if (ref.data[20] != 2 || ref.data[0x100] != 1 || ref.data[0x101] != 0x11 ||
		ref.data[0x102] != 2 || ref.data[0x103] != 0x22)
		fail("sei_sleep_edge_cases: wrong trail (r20=%u trail=%02x %02x %02x %02x)",
			 ref.data[20], ref.data[0x100], ref.data[0x101], ref.data[0x102], ref.data[0x103]);
	printf("sei_sleep_edge_cases: OK (cyc=%llu)\n", (unsigned long long)ref.cycle);
}

/* --- 6. RETI with timer expiring at RETI-1, exact RETI boundary, and RETI+1 --- */
static void
test_reti_exact_timer_boundary(void)
{
	enum { R_MAIN = 1, R_LOOP, R_NO_WRAP, R_ISR_A, R_ISR_B };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(R_MAIN); NOP();
	RJMP(R_ISR_A); NOP(); /* vec_a (word 2) */
	RJMP(R_ISR_B); NOP(); /* vec_b (word 4) */
	a_label(A, R_MAIN);
	LDI(26, 0x00); LDI(27, 0x01); /* X = 0x100 trail */
	LDI(20, 15);                  /* 15 iterations */
	LDI(21, 0x22);                /* 0x22 (+5), 0x23 (+6 exact RETI), 0x24 (+7) */
	LDI(25, 0);                   /* post-RETI counter */
	LDI(16, 0x03); STS(HOOK_IE, 16);
	SEI();
	a_label(A, R_LOOP);
	LDI(16, 0x01); STS(HOOK_CTRL, 16); /* triggers ISR A */
	INC(25);                      /* 1-insn post-RETI delay: must run before ISR B */
	NOP();
	NOP();
	NOP();
	INC(21);
	CPI(21, 0x25);
	BRNE(R_NO_WRAP);
	LDI(21, 0x22);
	a_label(A, R_NO_WRAP);
	DEC(20);
	BRNE(R_LOOP);
	CLI();
	SLEEP();

	a_label(A, R_ISR_A);
	STS(HOOK_CTRL, 21);           /* schedule vec_b timer at +5 / +6 (exact RETI) / +7 */
	RETI();

	a_label(A, R_ISR_B);
	ST_XP(25);                    /* records r25 seen when ISR B fires */
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("reti_exact_timer_boundary", A, setup_custom_irqs, &ref, &s10k, &src);
	if (ref.data[25] != 15)
		fail("reti_exact_timer_boundary: r25=%u, expected 15", ref.data[25]);
	for (int i = 0; i < 15; i++) {
		if (ref.data[0x100 + i] != (uint8_t)(i + 1))
			fail("reti_exact_timer_boundary: trail[%d]=%u, expected %d (post-RETI delay broken)",
				 i, ref.data[0x100 + i], i + 1);
	}
	printf("reti_exact_timer_boundary: OK (cyc=%llu, 15/15 exact)\n",
		   (unsigned long long)ref.cycle);
}

/* --- 7. rjmp .-2 ISR vector dispatched on exact cycle batch_end is reached (MF2) --- */
static void
test_rjmp_self_isr_at_batch_end(void)
{
	enum { L_MAIN = 1 };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP_REL(-1); NOP(); /* vec_a (word 2, byte PC 0x0004): rjmp .-2! */
	a_label(A, L_MAIN);
	LDI(16, 0x01); STS(HOOK_IE, 16);
	SEI();
	LDI(16, 0x25); STS(HOOK_CTRL, 16); /* schedules vec_a timer at exact cycle 50 */
	for (int i = 0; i < 80; i++)
		NOP();
	CLI();
	SLEEP();
	a_link(A);

	/* Reference single-step cycle count */
	snap_t ref;
	run_scenario(&ref, A, MODE_LIMIT1, setup_custom_irqs);
	if (ref.pc != 0x0004 || ref.cycle != 52)
		fail("rjmp_self_isr ref unexpected: pc=%04x cyc=%llu (expected 0004, 52)",
			 ref.pc, (unsigned long long)ref.cycle);

	/* Test both avr_run() with run_cycle_limit=50 and avr_run_cycles(avr, 50) */
	for (int use_rc = 0; use_rc < 2; use_rc++) {
		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr->sleep = NULL;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		if (!use_rc)
			avr->run_cycle_limit = 50;
		else
			avr->run_cycle_limit = 1;

		/* First batch call hits cycle 50 -> timer fires -> ISR jumps to 0x0004 (cycle 50).
		 * MUST NOT prematurely call gracefully_quit() before executing rjmp .-2! */
		if (use_rc)
			avr_run_cycles(avr, 50);
		else
			avr_run(avr);
		if (avr->state != cpu_Running || avr->pc != 0x0004 || avr->cycle != 50)
			fail("rjmp_self_isr (use_rc=%d) after batch 1: state=%d pc=%04x cyc=%llu "
				 "(expected Running pc=0004 cyc=50)",
				 use_rc, avr->state, avr->pc, (unsigned long long)avr->cycle);

		/* Second batch call executes rjmp .-2 (+2 cycles -> cycle 52) and quits gracefully */
		if (use_rc)
			avr_run_cycles(avr, 50);
		else
			avr_run(avr);
		if (avr->state != cpu_Done || avr->pc != 0x0004 || avr->cycle != 52)
			fail("rjmp_self_isr (use_rc=%d) after batch 2: state=%d pc=%04x cyc=%llu "
				 "(expected Done pc=0004 cyc=52)",
				 use_rc, avr->state, avr->pc, (unsigned long long)avr->cycle);
		avr_terminate(avr);
	}
	printf("rjmp_self_isr_at_batch_end: OK\n");
}

/* --- 8. Mid-batch limit drop (10000->420), avr_run_cycles non-thrash (MF3), and GDB guard (MF1) --- */
static void
test_limit_420_and_run_cycles_edge_cases(void)
{
	/* Part A: IO callback lowers run_cycle_limit 10000 -> 420 mid-batch,
	 * both with a pending timer (rem < 420, exercises SLJIT bug) and without (exercises orig bug). */
	for (int with_timer = 0; with_timer < 2; with_timer++) {
		enum { L_WARM = 1, L_SPIN };
		asm_t prog, * A = &prog;
		a_init(A);
		/* Warm loop (20 iters) so SLJIT compiles before the limit drop */
		LDI(20, 20);
		a_label(A, L_WARM);
		DEC(20);
		BRNE(L_WARM);
		if (with_timer) {
			LDI(16, 0x26); STS(HOOK_CTRL, 16); /* timer +50 cycles (rem=50 < 420) */
		}
		LDI(16, 0x31); STS(HOOK_CTRL, 16);     /* lowers run_cycle_limit to 420 */
		LDI(21, 0);
		a_label(A, L_SPIN);
		NOP();
		NOP();
		RJMP(L_SPIN);
		a_link(A);

		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		avr->run_cycle_limit = 10000;

		avr_run(avr);
		if (avr->run_cycle_limit != 420 || avr->state != cpu_Running)
			fail("limit_420 (with_timer=%d): limit=%llu state=%d",
				 with_timer, (unsigned long long)avr->run_cycle_limit, avr->state);
		if (avr->cycle < 420 || avr->cycle > 425)
			fail("limit_420 (with_timer=%d): over-ran or under-ran (cycle=%llu, expected ~420)",
				 with_timer, (unsigned long long)avr->cycle);
		avr_terminate(avr);
	}

	/* Part B: avr_run_cycles(avr, 10000) with run_cycle_limit == 1 (and IO setting limit=50)
	 * finishes in 1 batch call without over-running or restoring clobbered limit. */
	{
		enum { L_LOOP = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, 0x32); STS(HOOK_CTRL, 16); /* sets run_cycle_limit = 50 (< rem) */
		LDI(20, 200);
		LDI(17, 0x00);
		a_label(A, L_LOOP);
		STS(HOOK_CTRL, 17);                /* 200 hooked IO writes inside same batch */
		DEC(20);
		BRNE(L_LOOP);
		CLI();
		SLEEP();
		a_link(A);

		snap_t ref;
		run_scenario(&ref, A, MODE_LIMIT1, setup_custom_irqs);

		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		avr->run_cycle_limit = 1;
		avr->run_cycle_count = 1;

		avr_run_cycles(avr, 10000);
		if (avr->state != cpu_Done || avr->cycle != ref.cycle ||
			avr->run_cycle_limit != 50 || g_custom.io_calls != 201)
			fail("run_cycles_limit50: state=%d cyc=%llu(ref %llu) limit=%llu io=%d",
				 avr->state, (unsigned long long)avr->cycle, (unsigned long long)ref.cycle,
				 (unsigned long long)avr->run_cycle_limit, g_custom.io_calls);
		avr_terminate(avr);
	}

	/* Part C (MF1): avr_run_cycles(avr, 1) must NOT clobber run_cycle_limit=1 when gdb attaches */
	{
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, 0x33);
		STS(HOOK_CTRL, 16); /* sets avr->gdb != NULL and avr->run_cycle_limit = 1 */
		NOP();
		a_link(A);

		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		avr->run_cycle_limit = 10000;

		avr_run_cycles(avr, 1); /* LDI */
		if (avr->run_cycle_limit != 10000)
			fail("run_cycles_1 restore failed: limit=%llu",
				 (unsigned long long)avr->run_cycle_limit);
		avr_run_cycles(avr, 1); /* STS -> mock gdb attach sets gdb!=NULL, limit=1 */
		if (avr->run_cycle_limit != 1 || avr->run_cycle_count != 1)
			fail("run_cycles_1 clobbered gdb limit: limit=%llu count=%llu",
				 (unsigned long long)avr->run_cycle_limit,
				 (unsigned long long)avr->run_cycle_count);
		avr->gdb = NULL; /* clear mock pointer before avr_terminate */
		avr_terminate(avr);
	}

	printf("limit_420_and_run_cycles_edge_cases: OK\n");
}

/* --- 9. IO callback calling avr_reset() / avr_cycle_timer_reset() / SRAM TP mid-batch (MF4) --- */
static void
test_io_reset_and_sram_tp_mid_batch(void)
{
	/* Part A: IO callback calls avr_reset() mid-batch with next_timer_cycle == UINT64_MAX */
	for (int use_rc = 0; use_rc < 2; use_rc++) {
		enum { L_WARM = 1, L_AFTER };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(20, 20);
		a_label(A, L_WARM);
		DEC(20);
		BRNE(L_WARM);
		LDI(16, 0x40);
		STS(HOOK_CTRL, 16); /* calls avr_reset(avr) on first hit */
		LDI(21, 100);
		a_label(A, L_AFTER);
		DEC(21);
		BRNE(L_AFTER);
		CLI();
		SLEEP();
		a_link(A);

		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		if (!use_rc)
			avr->run_cycle_limit = 10000;
		else
			avr->run_cycle_limit = 1;

		/* Must exit immediately on STS+avr_reset (cycle==2, r21==0), NOT finish L_AFTER! */
		if (use_rc)
			avr_run_cycles(avr, 10000);
		else
			avr_run(avr);

		if (avr->state != cpu_Running || avr->cycle != 2 || avr->data[21] != 0 ||
			g_custom.reset_count != 1)
			fail("io_reset_mid_batch (use_rc=%d): did not exit immediately "
				 "(state=%d cyc=%llu r21=%u resets=%d)",
				 use_rc, avr->state, (unsigned long long)avr->cycle,
				 avr->data[21], g_custom.reset_count);
		if (use_rc && avr->run_cycle_limit != 1)
			fail("io_reset_mid_batch (use_rc=1): clobbered run_cycle_limit=%llu",
				 (unsigned long long)avr->run_cycle_limit);
		avr_terminate(avr);
	}

	/* Part B: IO callback calls avr_cycle_timer_reset() (clears batch_end_cycle without decode_cache invalidation) */
	{
		enum { L_AFTER = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, 0x41);
		STS(HOOK_CTRL, 16); /* calls avr_cycle_timer_reset(avr) */
		LDI(21, 100);
		a_label(A, L_AFTER);
		DEC(21);
		BRNE(L_AFTER);
		CLI();
		SLEEP();
		a_link(A);

		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		avr->run_cycle_limit = 10000;

		avr_run(avr);
		if (avr->state != cpu_Running || avr->cycle != 3 || avr->data[21] != 0)
			fail("io_timer_reset_mid_batch: did not exit immediately (state=%d cyc=%llu r21=%u)",
				 avr->state, (unsigned long long)avr->cycle, avr->data[21]);
		avr_terminate(avr);
	}

	/* Part C: IO callback attaches SRAM tracepoint mid-batch -> immediate write must fire tracepoint */
	{
		enum { L_WARM = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(20, 20);
		a_label(A, L_WARM);
		DEC(20);
		BRNE(L_WARM);
		LDI(16, 0x50); STS(HOOK_CTRL, 16); /* attaches SRAM tracepoint at 0x0150 */
		LDI(17, 0x77); STS(0x0150, 17);    /* immediate SRAM write must trigger tracepoint */
		CLI();
		SLEEP();
		a_link(A);

		for (int mode = 0; mode < 3; mode++) {
			snap_t s;
			run_scenario(&s, A, mode, setup_custom_irqs);
			if (g_custom.tp_hits != 1 || g_custom.tp_val != 0x77)
				fail("mid_batch_sram_tp (mode=%d): hits=%d val=%02x (expected 1, 0x77)",
					 mode, g_custom.tp_hits, g_custom.tp_val);
		}
	}

	printf("io_reset_and_sram_tp_mid_batch: OK\n");
}

/* --- 10. Timer callback attaches SPL (0x5d) IRQ mid-batch (Fable MF2) --- */
static void
spl_irq_notify_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	snap_t * s = param;
	avr_t * avr = irq->pool->avr;
	log_ev(s, 7, (uint8_t)value, avr->cycle);
}

static avr_cycle_count_t
attach_spl_irq_timer_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	(void)when;
	snap_t * s = param;
	avr_irq_t * spl_irq = avr_iomem_getirq(avr, R_SPL, NULL, AVR_IOMEM_IRQ_ALL);
	if (!spl_irq)
		fail("avr_iomem_getirq(R_SPL) returned NULL");
	avr_irq_register_notify(spl_irq, spl_irq_notify_cb, s);
	return 0;
}

static void
setup_spl_irq_mid_batch(avr_t * avr, snap_t * s)
{
	/* Fire mid-batch (after warm-up + first loop iterations, while fast_sp==1) */
	avr_cycle_timer_register(avr, 80, attach_spl_irq_timer_cb, s);
}

static void
test_spl_irq_mid_batch(void)
{
	enum { L_MAIN = 1, L_LOOP, L_SUB_CALL, L_SUB_RCALL };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN);
	a_label(A, L_MAIN);
	LDI(16, 0x11);
	LDI(17, 0x22);
	LDI(18, 0x33);
	LDI(20, 12);          /* 12 iterations (~33 cycles each = ~400 cycles) */
	a_label(A, L_LOOP);
	PUSH(16);             /* exercises PUSH_PAIR + fast_sp */
	PUSH(17);
	CALL(L_SUB_CALL);     /* exercises CALL + RET */
	RCALL(L_SUB_RCALL);   /* exercises RCALL + RET */
	POP(17);              /* exercises POP_PAIR + fast_sp */
	POP(16);
	DEC(20);
	BRNE(L_LOOP);
	CLI();
	SLEEP();

	a_label(A, L_SUB_CALL);
	PUSH(18);
	POP(18);
	RET();

	a_label(A, L_SUB_RCALL);
	RET();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("spl_irq_mid_batch", A, setup_spl_irq_mid_batch, &ref, &s10k, &src);
	if (ref.nev < 50)
		fail("spl_irq_mid_batch: expected >= 50 SPL IRQ notifications, got %d", ref.nev);
	printf("spl_irq_mid_batch: OK (cyc=%llu, spl_irqs=%d)\n",
		   (unsigned long long)ref.cycle, ref.nev);
}

/* --- 11. Crash (OOB PC) inside batch mode preserves state==cpu_Crashed and pc==0 (Fable MF3) --- */
static void
test_crash_pc_zero_in_batch(void)
{
	enum { L_WARM = 1 };
	asm_t prog, * A = &prog;
	a_init(A);
	/* Warm-up loop so SLJIT compiles before the OOB jump */
	LDI(20, 20);
	a_label(A, L_WARM);
	DEC(20);
	BRNE(L_WARM);
	/* ATmega328P flashend == 0x7fff (flash_words == 0x4000) -> word 0x4000 is OOB */
	JMP_ABS(0x4000);
	a_link(A);

	avr_cycle_count_t ref_cycle = 0;
	for (int mode = 0; mode < 3; mode++) {
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		if (!avr)
			fail("unknown MCU atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr->sleep = NULL;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);

		if (mode == MODE_LIMIT1) {
			avr->run_cycle_limit = 1;
			avr->run_cycle_count = 1;
		} else if (mode == MODE_LIMIT10K) {
			avr->run_cycle_limit = 10000;
		} else {
			avr->run_cycle_limit = 1;
			avr->run_cycle_count = 1;
		}

		int calls = 0;
		while (calls < 1000 && avr->state == cpu_Running) {
			if (mode == MODE_RUN_CYCLES)
				avr_run_cycles(avr, 10000);
			else
				avr_run(avr);
			calls++;
		}
		if (avr->state != cpu_Crashed || avr->pc != 0)
			fail("crash_pc_zero (mode=%d): state=%d pc=%04x cyc=%llu "
				 "(expected cpu_Crashed=%d pc=0000)",
				 mode, avr->state, avr->pc, (unsigned long long)avr->cycle, cpu_Crashed);
		if (mode == MODE_LIMIT1)
			ref_cycle = avr->cycle;
		else if (avr->cycle != ref_cycle)
			fail("crash_pc_zero (mode=%d): cycle=%llu != ref=%llu",
				 mode, (unsigned long long)avr->cycle, (unsigned long long)ref_cycle);
		avr_terminate(avr);
	}
	printf("crash_pc_zero_in_batch: OK (cyc=%llu, pc=0000, state=cpu_Crashed)\n",
		   (unsigned long long)ref_cycle);
}

/* --- 12. SLJIT mid-block RETI target compilation & cycle-exact equivalence (F3 Part A) --- */
static void
test_sljit_midblock_reti_compile(void)
{
	enum { L_MAIN = 1, L_LOOP, L_ISR };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN);
	a_org(A, VEC_TIMER0_COMPA_W);
	RJMP(L_ISR);
	a_label(A, L_MAIN);
	LDI(16, 0x01); OUT(IO_DDRB, 16);     /* PB0 output */
	LDI(17, 0x01);                       /* toggle mask */
	LDI(20, 0);                          /* ISR counter */
	LDI(21, 0);                          /* main accumulator 1 */
	LDI(22, 0);                          /* main accumulator 2 */
	LDI(23, 3);                          /* step constant */
	LDI(16, 0x02); OUT(IO_TCCR0A, 16);   /* CTC mode */
	LDI(16, 37);   OUT(IO_OCR0A, 16);    /* period = 38 cycles (38 - 10 ISR = 28 == 1 mod 9) */
	LDI(16, 0x02); STS(DATA_TIMSK0, 16); /* OCIE0A */
	SEI();
	LDI(16, 0x01); OUT(IO_TCCR0B, 16);   /* /1 prescaler */
	a_label(A, L_LOOP);
	/* 8 distinct 1-word instructions (9 cycles/iter when taken) inside compiled self-loop */
	ADD(21, 23);
	INC(22);
	NOP();
	ADD(22, 21);
	INC(21);
	NOP();
	CPI(20, 120);
	BRNE(L_LOOP);
	CLI();
	SLEEP();

	a_label(A, L_ISR);
	IN(18, IO_PORTB);
	EOR(18, 17);
	OUT(IO_PORTB, 18);
	INC(20);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("sljit_midblock_reti_compile", A, setup_portb_watch, &ref, &s10k, &src);
	if (ref.data[20] != 120)
		fail("sljit_midblock_reti_compile: r20=%u, expected 120", ref.data[20]);
	if (s10k.calls > 3 || src.calls > 3)
		fail("sljit_midblock_reti_compile: expected <= 3 batch calls, got limit10k=%d rc=%d",
			 s10k.calls, src.calls);

#if SIMAVR_HAVE_JIT
	/* Verify that every single mid-block word PC in L_LOOP was compiled by SLJIT */
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("unknown MCU atmega328p");
	avr_init(avr);
	avr->log = LOG_NONE;
	avr->sleep = NULL;
	avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
	avr->run_cycle_limit = 10000;
	int calls = 0;
	while (calls < 20 && (avr->state == cpu_Running || avr->state == cpu_Sleeping)) {
		avr_run(avr);
		calls++;
	}
	if (avr->state != cpu_Done || avr->cycle != ref.cycle)
		fail("sljit_midblock_reti_compile JIT verify: state=%d cyc=%llu ref=%llu",
			 avr->state, (unsigned long long)avr->cycle, (unsigned long long)ref.cycle);
	avr_jit_head_t * jh = (avr_jit_head_t *)avr->jit_state;
	if (!jh || !jh->block_tried)
		fail("sljit_midblock_reti_compile: jit_state missing");
	int loop_w = A->lbl[L_LOOP];
	for (int i = 0; i < 8; i++) {
		if (jh->block_tried[loop_w + i] != 1)
			fail("sljit_midblock_reti_compile: loop word +%d (0x%04x) not compiled (tried=%u)",
				 i, (loop_w + i) << 1, jh->block_tried[loop_w + i]);
	}
	avr_terminate(avr);
#endif

	printf("sljit_midblock_reti_compile: OK (cyc=%llu, 8/8 loop PCs, limit10k=%d calls)\n",
		   (unsigned long long)ref.cycle, s10k.calls);
}

/* --- 13. In-JIT IO write raising immediate IRQ (rem == 0 -> slice_continue -> ISR -> RETI) --- */
static void
test_sljit_io_immediate_irq_continue(void)
{
	enum { L_MAIN = 1, L_WARM, L_LOOP, L_ISR_A, L_ISR_B };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP(); /* vec_a (word 2) */
	RJMP(L_ISR_B); NOP(); /* vec_b (word 4) */
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01); /* X = 0x100 trail */
	LDI(24, 0);                   /* ISR A count */
	LDI(25, 0);                   /* ISR B count */
	LDI(16, 0x03); STS(HOOK_IE, 16);
	SEI();
	/* Warm-up loop so SLJIT compiles before the IO-triggered IRQ loop */
	LDI(20, 10);
	a_label(A, L_WARM);
	DEC(20);
	BRNE(L_WARM);
	/* 40 iterations of in-JIT STS raising immediate IRQ A, then immediate A+B */
	LDI(20, 40);
	LDI(21, 0x01);
	LDI(22, 0x03);
	a_label(A, L_LOOP);
	STS(HOOK_CTRL, 21);           /* immediate vec_a (rem==0 -> slice_continue -> ISR_A) */
	INC(23);                      /* runs right after RETI from ISR_A */
	STS(HOOK_CTRL, 22);           /* immediate vec_a + vec_b (back-to-back) */
	INC(23);                      /* 1-insn delay between ISR_A RETI and ISR_B */
	DEC(20);
	BRNE(L_LOOP);
	CLI();
	SLEEP();

	a_label(A, L_ISR_A);
	INC(24);
	ST_XP(24);
	RETI();

	a_label(A, L_ISR_B);
	INC(25);
	ST_XP(23);
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("sljit_io_immediate_irq_continue", A, setup_custom_irqs, &ref, &s10k, &src);
	if (ref.data[24] != 80 || ref.data[25] != 40 || ref.data[23] != 80)
		fail("sljit_io_immediate_irq_continue: r24=%u r25=%u r23=%u (expected 80, 40, 80)",
			 ref.data[24], ref.data[25], ref.data[23]);
	if (s10k.calls > 2 || src.calls > 2)
		fail("sljit_io_immediate_irq_continue: expected <= 2 batch calls, got limit10k=%d rc=%d",
			 s10k.calls, src.calls);
	printf("sljit_io_immediate_irq_continue: OK (cyc=%llu, 120 ISRs, limit10k=%d calls)\n",
		   (unsigned long long)ref.cycle, s10k.calls);
}

/* --- 14. Compiled RETI to pre-compiled target with back-to-back pending IRQ (slice_continue) --- */
static void
test_sljit_reti_back_to_back_delay(void)
{
	enum { L_MAIN = 1, L_LOOP, L_POST_RETI, L_ISR_A, L_ISR_B };
	asm_t prog, * A = &prog;
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP(); /* vec_a (word 2) */
	RJMP(L_ISR_B); NOP(); /* vec_b (word 4) */
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01); /* X = 0x100 trail */
	LDI(20, 26);                  /* iter 0 warmup + 25 IRQ iterations */
	LDI(21, 0x01);                /* raise vec_a */
	LDI(22, 0x02);                /* raise vec_b (from inside ISR_A while I=0) */
	LDI(23, 0);                   /* 0 on warmup pass so L_POST_RETI compiles as block entry */
	LDI(24, 0);                   /* incremented by 1st post-RETI insn */
	LDI(25, 0);                   /* incremented by 2nd post-RETI insn */
	LDI(16, 0x03); STS(HOOK_IE, 16);
	SEI();
	a_label(A, L_LOOP);
	CPI(23, 0);
	BREQ(L_POST_RETI);            /* warmup compiles jit->blocks[L_POST_RETI] before RETI runs */
	STS(HOOK_CTRL, 21);           /* enters ISR_A; ISR_A raises pending vec_b then RETI */
	a_label(A, L_POST_RETI);
	INC(24);                      /* MUST execute before ISR_B (1-insn RETI delay) */
	INC(25);                      /* MUST execute AFTER ISR_B */
	LDI(23, 1);
	DEC(20);
	BRNE(L_LOOP);
	CLI();
	SLEEP();

	a_label(A, L_ISR_A);
	STS(HOOK_CTRL, 22);           /* vec_b is pending when RETI sets I=1 */
	RETI();

	a_label(A, L_ISR_B);
	ST_XP(24);                    /* must see i+2 */
	ST_XP(25);                    /* must see i+1 */
	RETI();
	a_link(A);

	snap_t ref, s10k, src;
	check_all_modes("sljit_reti_back_to_back_delay", A, setup_custom_irqs, &ref, &s10k, &src);
	if (ref.data[24] != 26 || ref.data[25] != 26)
		fail("sljit_reti_back_to_back_delay: r24=%u r25=%u (expected 26, 26)",
			 ref.data[24], ref.data[25]);
	for (int i = 0; i < 25; i++) {
		uint8_t seen24 = ref.data[0x100 + 2 * i];
		uint8_t seen25 = ref.data[0x100 + 2 * i + 1];
		if (seen24 != (uint8_t)(i + 2) || seen25 != (uint8_t)(i + 1))
			fail("sljit_reti_back_to_back_delay iter %d: seen r24=%u r25=%u (expected %d, %d)",
				 i, seen24, seen25, i + 2, i + 1);
	}
#if SIMAVR_HAVE_JIT
	/* Verify L_POST_RETI was compiled as a block entry so RETI entered slice_continue */
	{
		snap_t dummy;
		memset(&dummy, 0, sizeof(dummy));
		avr_t * avr = avr_make_mcu_by_name("atmega328p");
		avr_init(avr);
		avr->log = LOG_NONE;
		avr->sleep = NULL;
		avr_loadcode(avr, (uint8_t *)A->w, (uint32_t)(A->n * sizeof(uint16_t)), 0);
		setup_custom_irqs(avr, &dummy);
		avr->run_cycle_limit = 10000;
		while (avr->state == cpu_Running)
			avr_run(avr);
		avr_jit_head_t * jh = (avr_jit_head_t *)avr->jit_state;
		if (!jh || !jh->block_tried || jh->block_tried[A->lbl[L_POST_RETI]] != 1)
			fail("sljit_reti_back_to_back_delay: L_POST_RETI (word %d) not compiled",
				 A->lbl[L_POST_RETI]);
		avr_terminate(avr);
	}
#endif
	printf("sljit_reti_back_to_back_delay: OK (cyc=%llu, 25/25 exact 1-insn delay)\n",
		   (unsigned long long)ref.cycle);
}

/* --- 15. Hooked-STS +1-cycle timers exercising every avr_jit_slice_continue() path --- */
enum {
	TCB_NOOP = 1,
	TCB_REG_IO_READ,
	TCB_RESET,
	TCB_LIMIT_1,
	TCB_LIMIT_48,
	TCB_LIMIT_420,
	TCB_SLEEP_STATE,
	TCB_STOP_WITH_IRQ,
	TCB_SRAM_TP,
	TCB_SPL_IRQ,
	TCB_DECODE_CACHE,
	TCB_BIN_TRACE,
	TCB_GDB,
};

static struct {
	int     action;
	int     fired;
	int     dyn_reads;
	int     tp_hits;
	uint8_t tp_val;
	int     spl_irqs;
} g_sc_tcb;

static uint8_t
sc_dyn_read_cb(avr_t * avr, avr_io_addr_t addr, void * param)
{
	(void)avr;
	(void)addr;
	(void)param;
	g_sc_tcb.dyn_reads++;
	return (uint8_t)(0x80 + g_sc_tcb.dyn_reads);
}

static void
sc_sram_tp_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	(void)irq;
	(void)param;
	g_sc_tcb.tp_hits++;
	g_sc_tcb.tp_val = (uint8_t)value;
}

static void
sc_spl_irq_cb(struct avr_irq_t * irq, uint32_t value, void * param)
{
	(void)irq;
	(void)value;
	(void)param;
	g_sc_tcb.spl_irqs++;
}

static avr_cycle_count_t
sc_timer_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	(void)when;
	(void)param;
	g_sc_tcb.fired++;
	switch (g_sc_tcb.action) {
		case TCB_NOOP:
			break;
		case TCB_REG_IO_READ:
			avr_register_io_read(avr, HOOK_DYN, sc_dyn_read_cb, NULL);
			break;
		case TCB_RESET:
			if (g_sc_tcb.fired == 1)
				avr_reset(avr);
			break;
		case TCB_LIMIT_1:
			avr->run_cycle_limit = 1;
			break;
		case TCB_LIMIT_48:
			avr->run_cycle_limit = 48;
			break;
		case TCB_LIMIT_420:
			avr->run_cycle_limit = 420;
			break;
		case TCB_SLEEP_STATE:
			avr->state = cpu_Sleeping;
			break;
		case TCB_STOP_WITH_IRQ:
			avr->state = cpu_Stopped;
			avr_raise_interrupt(avr, &g_custom.vec_a);
			break;
		case TCB_SRAM_TP: {
			avr_irq_t * tp = avr_get_memory_irq(avr, 0x0150, 0);
			if (tp)
				avr_irq_register_notify(tp, sc_sram_tp_cb, NULL);
			break;
		}
		case TCB_SPL_IRQ: {
			avr_irq_t * spl = avr_iomem_getirq(avr, R_SPL, NULL, AVR_IOMEM_IRQ_ALL);
			if (spl)
				avr_irq_register_notify(spl, sc_spl_irq_cb, NULL);
			break;
		}
		case TCB_DECODE_CACHE:
			avr_core_invalidate_decode_cache(avr);
			break;
		case TCB_BIN_TRACE:
			if (!avr->bin_trace)
				avr_trace_open(avr, "/dev/null", 0);
			break;
		case TCB_GDB: {
			static char dummy_gdb[64];
			avr->gdb = (struct avr_gdb_t *)dummy_gdb;
			break;
		}
	}
	return 0;
}

/*
 * Hooked write callback: schedules sc_timer_cb at +1 cycle (inside the 2-cycle
 * STS), so avr_jit_io_finish returns rem = -1 and jumps straight to slice_stub
 * -> avr_jit_slice_continue() where sc_timer_cb runs.
 */
static void
sc_io_write_cb(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	(void)param;
	avr->data[addr] = v;
	g_sc_tcb.action = v;
	avr_cycle_timer_register(avr, 1, sc_timer_cb, NULL);
}

static avr_t *
sc_make_avr(const asm_t * prog)
{
	memset(&g_sc_tcb, 0, sizeof(g_sc_tcb));
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("unknown MCU atmega328p");
	avr_init(avr);
	avr->log = LOG_NONE;
	avr->sleep = NULL;
	avr_loadcode(avr, (uint8_t *)prog->w, (uint32_t)(prog->n * sizeof(uint16_t)), 0);
	avr_register_io_write(avr, HOOK_CTRL, sc_io_write_cb, NULL);
	return avr;
}

static void
test_sljit_slice_continue_callbacks(void)
{
	/* (a) MF1 regression: timer callback inside slice_continue calls
	 *     avr_register_io_read() (pending_invalidate). Batch MUST NOT return
	 *     early, MUST invalidate stale JIT so subsequent LDS invokes hook,
	 *     and MUST match limit=1 reference state. */
	{
		enum { L_OUTER = 1, L_SKIP_TRIG, L_INNER };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(26, 0x00); LDI(27, 0x01);          /* X = 0x100 read log */
		LDI(16, 0x33); STS(HOOK_DYN, 16);
		LDI(20, 0);                            /* outer counter 0..24 */
		a_label(A, L_OUTER);
		LDS(19, HOOK_DYN);                     /* compiled unhooked on iter 0 */
		ST_XP(19);
		CPI(20, 1);
		BRNE(L_SKIP_TRIG);
		LDI(16, TCB_REG_IO_READ);
		STS(HOOK_CTRL, 16);                    /* timer +1 -> pending_invalidate in slice_continue */
		a_label(A, L_SKIP_TRIG);
		LDI(21, 160);                          /* ~480 cycles/iter -> ~12k total */
		a_label(A, L_INNER);
		DEC(21);
		BRNE(L_INNER);
		INC(20);
		CPI(20, 25);
		BRNE(L_OUTER);
		CLI();
		SLEEP();
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		uint8_t ref_log[25];
		{
			avr_t * avr = sc_make_avr(A);
			avr->run_cycle_limit = 1;
			avr->run_cycle_count = 1;
			while (avr->state == cpu_Running)
				avr_run(avr);
			if (avr->state != cpu_Done || g_sc_tcb.fired != 1 || g_sc_tcb.dyn_reads != 23)
				fail("slice_continue mf1 ref: state=%d fired=%d dyn=%d",
					 avr->state, g_sc_tcb.fired, g_sc_tcb.dyn_reads);
			ref_cyc = avr->cycle;
			memcpy(ref_log, &avr->data[0x100], sizeof(ref_log));
			avr_terminate(avr);
		}
		for (int use_rc = 0; use_rc < 2; use_rc++) {
			avr_t * avr = sc_make_avr(A);
			if (!use_rc) {
				avr->run_cycle_limit = 10000;
				avr_run(avr);
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				avr_run_cycles(avr, 10000);
			}
			/* First batch MUST run full ~10000 cycles, NOT return early on pending_invalidate */
			if (avr->state != cpu_Running || avr->cycle < 10000 || avr->cycle > 10020 ||
				g_sc_tcb.fired != 1 || g_sc_tcb.dyn_reads < 18)
				fail("slice_continue mf1 (use_rc=%d) batch1 early return: "
					 "state=%d cyc=%llu fired=%d dyn=%d",
					 use_rc, avr->state, (unsigned long long)avr->cycle,
					 g_sc_tcb.fired, g_sc_tcb.dyn_reads);
			if (!use_rc)
				avr_run(avr);
			else
				avr_run_cycles(avr, 10000);
			if (avr->state != cpu_Done || avr->cycle != ref_cyc ||
				g_sc_tcb.dyn_reads != 23 ||
				memcmp(&avr->data[0x100], ref_log, sizeof(ref_log)) != 0)
				fail("slice_continue mf1 (use_rc=%d) finish mismatch: "
					 "state=%d cyc=%llu(%llu) dyn=%d",
					 use_rc, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)ref_cyc, g_sc_tcb.dyn_reads);
			avr_terminate(avr);
		}
	}

	/* (b) Timer callback doing avr_reset() inside slice_continue (batch_end_cycle == 0) */
	{
		enum { L_LOOP = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, TCB_RESET);
		STS(HOOK_CTRL, 16);
		LDI(20, 50);
		a_label(A, L_LOOP);
		INC(21);
		DEC(20);
		BRNE(L_LOOP);
		CLI();
		SLEEP();
		a_link(A);

		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				while (g_sc_tcb.fired == 0 && avr->cycle < 100)
					avr_run(avr);
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
				avr_run(avr);
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				avr_run_cycles(avr, 10000);
			}
			if (g_sc_tcb.fired != 1 || avr->state != cpu_Running ||
				avr->pc != 0 || avr->cycle != 0 || avr->data[21] != 0)
				fail("slice_continue reset (mode=%d): fired=%d state=%d pc=%04x cyc=%llu r21=%u",
					 mode, g_sc_tcb.fired, avr->state, avr->pc,
					 (unsigned long long)avr->cycle, avr->data[21]);
			avr_terminate(avr);
		}
	}

	/* (c) Timer callback lowering run_cycle_limit to 1 and 420 inside slice_continue */
	{
		/* c1: limit -> 1 */
		enum { L_SPIN = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, TCB_LIMIT_1);
		STS(HOOK_CTRL, 16);
		LDI(21, 0);
		a_label(A, L_SPIN);
		INC(21);
		NOP();
		RJMP(L_SPIN);
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		avr_flashaddr_t ref_pc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				while (g_sc_tcb.fired == 0)
					avr_run(avr);
				ref_cyc = avr->cycle;
				ref_pc = avr->pc;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
				avr_run(avr);
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				avr_run_cycles(avr, 10000);
			}
			if (mode != MODE_LIMIT1 &&
				(g_sc_tcb.fired != 1 || avr->run_cycle_limit != 1 ||
				 avr->cycle != ref_cyc || avr->pc != ref_pc || avr->data[21] != 0))
				fail("slice_continue limit=1 (mode=%d): fired=%d limit=%llu cyc=%llu(%llu) pc=%04x(%04x)",
					 mode, g_sc_tcb.fired, (unsigned long long)avr->run_cycle_limit,
					 (unsigned long long)avr->cycle, (unsigned long long)ref_cyc,
					 avr->pc, ref_pc);
			avr_terminate(avr);
		}

		/* c2: limit -> 420 (dynamic tracked_limit update inside slice_continue) */
		a_init(A);
		LDI(16, TCB_LIMIT_420);
		STS(HOOK_CTRL, 16);
		LDI(21, 0);
		a_label(A, L_SPIN);
		INC(21);
		NOP();
		RJMP(L_SPIN);
		a_link(A);

		avr_t * avr = sc_make_avr(A);
		avr->run_cycle_limit = 10000;
		avr_run(avr);
		if (g_sc_tcb.fired != 1 || avr->run_cycle_limit != 420 ||
			avr->cycle < 420 || avr->cycle > 425)
			fail("slice_continue limit=420: fired=%d limit=%llu cyc=%llu",
				 g_sc_tcb.fired, (unsigned long long)avr->run_cycle_limit,
				 (unsigned long long)avr->cycle);
		avr_terminate(avr);
	}

	/* (d) Timer callback setting avr->state = cpu_Sleeping (with I=0 -> cpu_Done) */
	{
		enum { L_SPIN = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		CLI();
		LDI(16, TCB_SLEEP_STATE);
		STS(HOOK_CTRL, 16);
		LDI(21, 0);
		a_label(A, L_SPIN);
		INC(21);
		NOP();
		RJMP(L_SPIN);
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		avr_flashaddr_t ref_pc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			}
			int calls = 0;
			while (calls < 100 && avr->state == cpu_Running) {
				if (mode == MODE_RUN_CYCLES)
					avr_run_cycles(avr, 10000);
				else
					avr_run(avr);
				calls++;
			}
			if (mode == MODE_LIMIT1) {
				ref_cyc = avr->cycle;
				ref_pc = avr->pc;
			}
			if (avr->state != cpu_Done || g_sc_tcb.fired != 1 ||
				avr->cycle != ref_cyc || avr->pc != ref_pc || avr->data[21] != 0)
				fail("slice_continue sleep_state (mode=%d): state=%d cyc=%llu(%llu) pc=%04x(%04x)",
					 mode, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)ref_cyc, avr->pc, ref_pc);
			avr_terminate(avr);
		}

		/* d2: timer callback sets cpu_Stopped AND raises pending IRQ with S_I=1;
		 *     slice_continue MUST return before avr_service_interrupts(). */
		enum { L_MAIN_D2 = 1, L_AFTER_D2, L_ISR_D2 };
		a_init(A);
		RJMP(L_MAIN_D2); NOP();
		RJMP(L_ISR_D2); NOP(); /* vec_a (word 2) */
		a_label(A, L_MAIN_D2);
		LDI(16, 0x01); STS(HOOK_IE, 16);
		SEI();
		LDI(16, TCB_STOP_WITH_IRQ);
		STS(HOOK_CTRL, 16);
		a_label(A, L_AFTER_D2);
		LDI(21, 0x77);
		CLI();
		SLEEP();
		a_label(A, L_ISR_D2);
		LDI(22, 0x99);
		RETI();
		a_link(A);

		const avr_flashaddr_t exp_pc = (avr_flashaddr_t)(A->lbl[L_AFTER_D2] << 1);
		avr_cycle_count_t d2_ref_cyc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			memset(&g_custom, 0, sizeof(g_custom));
			g_custom.vec_a.vector = 1;
			g_custom.vec_a.enable.reg = HOOK_IE;
			g_custom.vec_a.enable.bit = 0;
			g_custom.vec_a.enable.mask = 1;
			avr_register_vector(avr, &g_custom.vec_a);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				while (avr->state == cpu_Running)
					avr_run(avr);
				d2_ref_cyc = avr->cycle;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
				avr_run(avr);
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
				avr_run_cycles(avr, 10000);
			}
			if (avr->state != cpu_Stopped || g_sc_tcb.fired != 1 ||
				avr->cycle != d2_ref_cyc || avr->pc != exp_pc ||
				avr->data[21] != 0 || avr->data[22] != 0)
				fail("slice_continue stop_with_irq (mode=%d): state=%d cyc=%llu(%llu) pc=%04x(%04x) r22=%02x",
					 mode, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)d2_ref_cyc, avr->pc, exp_pc, avr->data[22]);
			avr_terminate(avr);
		}
	}

	/* (e) Timer callback registering an SRAM tracepoint inside slice_continue */
	{
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(17, 0x99);
		LDI(16, TCB_SRAM_TP);
		STS(HOOK_CTRL, 16);
		STS(0x0150, 17);
		CLI();
		SLEEP();
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			}
			int calls = 0;
			while (calls < 100 && avr->state == cpu_Running) {
				if (mode == MODE_RUN_CYCLES)
					avr_run_cycles(avr, 10000);
				else
					avr_run(avr);
				calls++;
			}
			if (mode == MODE_LIMIT1)
				ref_cyc = avr->cycle;
			if (avr->state != cpu_Done || avr->cycle != ref_cyc ||
				g_sc_tcb.fired != 1 || g_sc_tcb.tp_hits != 1 || g_sc_tcb.tp_val != 0x99)
				fail("slice_continue sram_tp (mode=%d): state=%d cyc=%llu(%llu) hits=%d val=%02x",
					 mode, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)ref_cyc, g_sc_tcb.tp_hits, g_sc_tcb.tp_val);
			avr_terminate(avr);
		}
	}

	/* (f) Hooked STS followed immediately by rjmp .-2 with S_I == 0 */
	{
		asm_t prog, * A = &prog;
		a_init(A);
		CLI();                  /* cycle 0 -> 1 */
		LDI(16, TCB_NOOP);      /* cycle 1 -> 2 */
		STS(HOOK_CTRL, 16);     /* cycle 2 -> 4; timer +1 fires in slice_continue at pc=rjmp */
		RJMP_REL(-1);
		a_link(A);

		const avr_flashaddr_t rjmp_pc = (avr_flashaddr_t)((A->n - 1) << 1);
		avr_cycle_count_t ref_cyc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			}
			int calls = 0;
			while (calls < 100 && avr->state == cpu_Running) {
				if (mode == MODE_RUN_CYCLES)
					avr_run_cycles(avr, 10000);
				else
					avr_run(avr);
				calls++;
			}
			if (mode == MODE_LIMIT1)
				ref_cyc = avr->cycle;
			if (avr->state != cpu_Done || g_sc_tcb.fired != 1 ||
				avr->cycle != ref_cyc || avr->pc != rjmp_pc)
				fail("slice_continue cli_rjmp (mode=%d): state=%d cyc=%llu(%llu) pc=%04x(%04x)",
					 mode, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)ref_cyc, avr->pc, rjmp_pc);
			avr_terminate(avr);
		}
	}

	/* (g) Hooked STS as last instruction before flashend -> AVR_JIT_EXIT_CRASH after boundary */
	{
		asm_t head, tail, * A;
		A = &head;
		a_init(A);
		LDI(16, TCB_NOOP);      /* cycle 0 -> 1 */
		JMP_ABS(0x3ffe);        /* cycle 1 -> 4 (word 0x3ffe == byte 0x7ffc) */
		a_link(A);

		A = &tail;
		a_init(A);
		STS(HOOK_CTRL, 16);     /* 2 words (0x3ffe..0x3fff), next_pc = 0x8000 >= flashend */
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(&head);
			avr_loadcode(avr, (uint8_t *)tail.w, (uint32_t)(tail.n * sizeof(uint16_t)), 0x7ffc);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			}
			int calls = 0;
			while (calls < 100 && avr->state == cpu_Running) {
				if (mode == MODE_RUN_CYCLES)
					avr_run_cycles(avr, 10000);
				else
					avr_run(avr);
				calls++;
			}
			if (mode == MODE_LIMIT1)
				ref_cyc = avr->cycle;
			if (avr->state != cpu_Crashed || avr->pc != 0 ||
				g_sc_tcb.fired != 1 || avr->cycle != ref_cyc ||
				(mode != MODE_LIMIT1 && calls != 1))
				fail("slice_continue crash_flashend (mode=%d): state=%d pc=%04x fired=%d cyc=%llu(%llu) calls=%d",
					 mode, avr->state, avr->pc, g_sc_tcb.fired,
					 (unsigned long long)avr->cycle, (unsigned long long)ref_cyc, calls);
			avr_terminate(avr);
		}
	}

	/* (h) Hooked STS landing at exact batch_end (48 == 48) inside slice_continue -> EXIT_RETURN */
	{
		enum { L_WAIT = 1 };
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(20, 15);            /* 1 cyc */
		a_label(A, L_WAIT);
		DEC(20);                /* 15 * 1 cyc */
		BRNE(L_WAIT);           /* 14 * 2 + 1 cyc -> total 45 cyc */
		LDI(16, TCB_LIMIT_48);  /* 46 */
		STS(HOOK_CTRL, 16);     /* 46 -> 48; timer +1 sets limit=48 -> cycle(48) == batch_end(48) */
		LDI(21, 0x55);          /* MUST NOT run in first batch */
		INC(21);
		RJMP_REL(-1);
		a_link(A);

		avr_t * avr = sc_make_avr(A);
		avr->run_cycle_limit = 10000;
		avr_run(avr);
		if (avr->state != cpu_Running || avr->cycle != 48 ||
			avr->run_cycle_limit != 48 || avr->data[21] != 0 || g_sc_tcb.fired != 1)
			fail("slice_continue batch_end: state=%d cyc=%llu limit=%llu r21=%02x fired=%d",
				 avr->state, (unsigned long long)avr->cycle,
				 (unsigned long long)avr->run_cycle_limit,
				 avr->data[21], g_sc_tcb.fired);
		avr_terminate(avr);
	}

	/* (i) Timer callback attaching SPL IRQ inside slice_continue (fast_sp_now != jit->fast_sp) */
	{
		asm_t prog, * A = &prog;
		a_init(A);
		LDI(16, TCB_SPL_IRQ);
		STS(HOOK_CTRL, 16);
		PUSH(16);
		POP(17);
		CLI();
		SLEEP();
		a_link(A);

		avr_cycle_count_t ref_cyc = 0;
		int ref_irqs = 0;
		for (int mode = 0; mode < 3; mode++) {
			avr_t * avr = sc_make_avr(A);
			if (mode == MODE_LIMIT1) {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			} else if (mode == MODE_LIMIT10K) {
				avr->run_cycle_limit = 10000;
			} else {
				avr->run_cycle_limit = 1;
				avr->run_cycle_count = 1;
			}
			int calls = 0;
			while (calls < 100 && avr->state == cpu_Running) {
				if (mode == MODE_RUN_CYCLES)
					avr_run_cycles(avr, 10000);
				else
					avr_run(avr);
				calls++;
			}
			if (mode == MODE_LIMIT1) {
				ref_cyc = avr->cycle;
				ref_irqs = g_sc_tcb.spl_irqs;
			}
			if (avr->state != cpu_Done || avr->cycle != ref_cyc ||
				g_sc_tcb.fired != 1 || g_sc_tcb.spl_irqs != ref_irqs || ref_irqs < 2)
				fail("slice_continue spl_irq (mode=%d): state=%d cyc=%llu(%llu) irqs=%d(%d)",
					 mode, avr->state, (unsigned long long)avr->cycle,
					 (unsigned long long)ref_cyc, g_sc_tcb.spl_irqs, ref_irqs);
			avr_terminate(avr);
		}
	}

	/* (j) Second-guard bailouts inside slice_continue: decode_cache, bin_trace, gdb */
	{
		static const uint8_t actions[3] = { TCB_DECODE_CACHE, TCB_BIN_TRACE, TCB_GDB };
		for (int ai = 0; ai < 3; ai++) {
			asm_t prog, * A = &prog;
			a_init(A);
			LDI(16, actions[ai]);
			STS(HOOK_CTRL, 16);     /* cycle 1 -> 3; +1 timer fires in slice_continue */
			LDI(21, 0x55);          /* must NOT run in first batch after guard2 bail */
			CLI();
			SLEEP();
			a_link(A);

			avr_t * avr = sc_make_avr(A);
			avr->run_cycle_limit = 10000;
			avr_run(avr);
			if (g_sc_tcb.fired != 1)
				fail("slice_continue guard2 (action=%d): fired=%d", actions[ai], g_sc_tcb.fired);
#if !SIMAVR_USE_THREADED_CORE
			if (actions[ai] == TCB_GDB)
#endif
			{
				if (avr->cycle != 3 || avr->data[21] != 0)
					fail("slice_continue guard2 (action=%d): cyc=%llu r21=%02x",
						 actions[ai], (unsigned long long)avr->cycle, avr->data[21]);
			}
			if (actions[ai] == TCB_GDB)
				avr->gdb = NULL;
			avr_terminate(avr);
		}
	}

	printf("sljit_slice_continue_callbacks: OK (mf1/reset/limit/sleep/tp/cli_rjmp/crash/batch_end/spl/guard2)\n");
}

int
main(int argc, char ** argv)
{
	tests_init(argc, argv);
	test_flat_cycle_timers();
	test_timer0_ctc_portb();
	test_timer0_fast_pwm();
	test_spi_burst();
	test_uart_isr_loopback();
	test_irq_sleep_dynio();
	test_limit_lowered_mid_batch();
	test_cli_rjmp_exact_exit();
	test_watchdog_timer_reset();
	test_sei_sleep_edge_cases();
	test_reti_exact_timer_boundary();
	test_rjmp_self_isr_at_batch_end();
	test_limit_420_and_run_cycles_edge_cases();
	test_io_reset_and_sram_tp_mid_batch();
	test_spl_irq_mid_batch();
	test_crash_pc_zero_in_batch();
	test_sljit_midblock_reti_compile();
	test_sljit_io_immediate_irq_continue();
	test_sljit_reti_back_to_back_delay();
	test_sljit_slice_continue_callbacks();
	tests_success();
	return 0;
}
