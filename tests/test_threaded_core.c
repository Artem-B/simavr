/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_threaded_core.c

	Exercises batched execution (run_cycle_limit > 1), macro-op fusion pairs,
	mid-pair branch targets, 3-byte PC / ELPM, and decode-cache invalidation.
	Runs under both SIMAVR_CORE=orig and SIMAVR_CORE=threaded and asserts
	bit-exact invariance across run_cycle_limit = 1, 2, 3, 7, 10000.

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
#include "sim_cycle_timers.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Minimal AVR instruction encoders */
#define OP_LDI(r, k)    (uint16_t)(0xe000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_CPI(r, k)    (uint16_t)(0x3000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_SUBI(r, k)   (uint16_t)(0x5000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_SBCI(r, k)   (uint16_t)(0x4000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_ANDI(r, k)   (uint16_t)(0x7000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_ADD(d, r)    (uint16_t)(0x0c00 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_ADC(d, r)    (uint16_t)(0x1c00 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_SUB(d, r)    (uint16_t)(0x1800 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_SBC(d, r)    (uint16_t)(0x0800 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_CP(d, r)     (uint16_t)(0x1400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_CPC(d, r)    (uint16_t)(0x0400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_EOR(d, r)    (uint16_t)(0x2400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_TST(d)       (uint16_t)(0x2000 | (((d) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((d) & 0x0f))
#define OP_DEC(d)       (uint16_t)(0x940a | (((d) & 0x1f) << 4))
#define OP_LSR(d)       (uint16_t)(0x9406 | (((d) & 0x1f) << 4))
#define OP_ROR(d)       (uint16_t)(0x9407 | (((d) & 0x1f) << 4))
#define OP_PUSH(d)      (uint16_t)(0x920f | (((d) & 0x1f) << 4))
#define OP_POP(d)       (uint16_t)(0x900f | (((d) & 0x1f) << 4))
#define OP_SBIW(p, k)   (uint16_t)(0x9700 | ((((k) & 0x30) << 2) | ((((p) - 24) & 6) << 3) | ((k) & 0x0f)))
#define OP_BRBS(s, o)   (uint16_t)(0xf000 | ((((o) & 0x7f) << 3) | ((s) & 7)))
#define OP_BRBC(s, o)   (uint16_t)(0xf400 | ((((o) & 0x7f) << 3) | ((s) & 7)))
#define OP_RJMP(o)      (uint16_t)(0xc000 | ((o) & 0x0fff))
#define OP_RCALL(o)     (uint16_t)(0xd000 | ((o) & 0x0fff))
#define OP_SBRC(r, b)   (uint16_t)(0xfc00 | (((r) & 0x1f) << 4) | ((b) & 7))
#define OP_SBRS(r, b)   (uint16_t)(0xfe00 | (((r) & 0x1f) << 4) | ((b) & 7))
#define OP_SBIC(a, b)   (uint16_t)(0x9900 | (((a) & 0x1f) << 3) | ((b) & 7))
#define OP_SBIS(a, b)   (uint16_t)(0x9b00 | (((a) & 0x1f) << 3) | ((b) & 7))
#define OP_OUT(a, r)    (uint16_t)(0xb800 | (((a) & 0x30) << 5) | (((r) & 0x1f) << 4) | ((a) & 0x0f))
#define OP_FMULS(d, r)  (uint16_t)(0x0380 | ((((d) - 16) & 7) << 4) | (((r) - 16) & 7))
#define OP_RET          ((uint16_t)0x9508)
#define OP_SLEEP        ((uint16_t)0x9588)
#define OP_ELPM_Z(d)    (uint16_t)(0x9007 | (((d) & 0x1f) << 4))

typedef struct {
	avr_cycle_count_t cycle;
	avr_flashaddr_t   pc;
	uint8_t           sreg;
	uint8_t           regs[32];
	uint8_t           state;
} snap_t;

static avr_cycle_count_t
set_pinb_cb(struct avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr->data[0x23] = 1; /* PINB (IO 0x03) bit 0 -> breaks SBIS/RJMP spin */
	return 0;
}

static snap_t
run_prog(const char * mmcu, const uint16_t * words, size_t nwords,
		 avr_cycle_count_t limit, int register_pinb_timer)
{
	avr_t * avr = avr_make_mcu_by_name(mmcu);
	if (!avr)
		fail("unknown MCU %s", mmcu);
	avr_init(avr);
	avr->log = LOG_ERROR;
	avr_loadcode(avr, (uint8_t *)words, (uint32_t)(nwords * sizeof(uint16_t)), 0);
	avr->run_cycle_limit = limit;
	avr->run_cycle_count = limit;
	if (register_pinb_timer)
		avr_cycle_timer_register(avr, 80, set_pinb_cb, NULL);

	for (int steps = 0; steps < 5000 && avr->state == cpu_Running; steps++)
		avr_run(avr);

	snap_t s;
	s.cycle = avr->cycle;
	s.pc = avr->pc;
	READ_SREG_INTO(avr, s.sreg);
	memcpy(s.regs, avr->data, 32);
	s.state = (uint8_t)avr->state;
	avr_terminate(avr);
	return s;
}

static void
assert_snap_eq(const char * label, avr_cycle_count_t limit,
			   const snap_t * ref, const snap_t * got)
{
	if (ref->cycle != got->cycle || ref->pc != got->pc ||
		ref->sreg != got->sreg || ref->state != got->state ||
		memcmp(ref->regs, got->regs, 32) != 0) {
		fail("%s mismatch at limit=%llu: ref(cyc=%llu pc=%04x sreg=%02x st=%u) "
			 "got(cyc=%llu pc=%04x sreg=%02x st=%u)",
			 label, (unsigned long long)limit,
			 (unsigned long long)ref->cycle, ref->pc, ref->sreg, ref->state,
			 (unsigned long long)got->cycle, got->pc, got->sreg, got->state);
	}
}

int main(int argc, char ** argv)
{
	tests_init(argc, argv);

	/*
	 * Program exercising fused pairs, mid-pair branch entry, signed FMULS,
	 * stack push/pop pairs, and SBIS+RJMP self-loop busy-wait woken by timer.
	 */
	static const uint16_t prog[] = {
		/* LDI+LDI, LDI+EOR, ADD+ADC, SUB+SBC, SUBI+SBCI, CP+CPC */
		OP_LDI(16, 0x85), OP_LDI(17, 0x03),
		OP_LDI(18, 0x5a), OP_EOR(16, 18),
		OP_ADD(16, 17),   OP_ADC(17, 18),
		OP_SUB(16, 18),   OP_SBC(17, 16),
		OP_SUBI(16, 0x11), OP_SBCI(17, 0x01),
		OP_CP(16, 17),    OP_CPC(17, 18),
		/* LSR+ROR, PUSH_PAIR, POP_PAIR, FMULS (negative signed shift) */
		OP_LSR(16),       OP_ROR(17),
		OP_PUSH(16),      OP_PUSH(17),
		OP_POP(19),       OP_POP(20),
		OP_FMULS(16, 18),
		/* DEC+BRNE loop */
		OP_LDI(21, 5),
		OP_DEC(21),       OP_BRBC(S_Z, -2),
		/* SBIW+BRNE loop */
		OP_LDI(24, 4),    OP_LDI(25, 0),
		OP_SBIW(24, 1),   OP_BRBC(S_Z, -2),
		/* CPI+BRCS / CP+BRNE / TST+BREQ / ANDI+BRNE + jump into 2nd word */
		OP_CPI(19, 0x80), OP_BRBS(S_C, 1),
		OP_LDI(22, 0xaa),
		OP_ANDI(22, 0x0f), OP_BRBC(S_Z, 1),
		OP_LDI(22, 0x55),
		OP_TST(21),       OP_BRBS(S_Z, 1), /* branches into 2nd word of LDI+LDI */
		OP_LDI(23, 0x11), OP_LDI(23, 0x22),
		/* SBRC+RJMP & SBRS+RJMP */
		OP_SBRC(23, 0),   OP_RJMP(1),
		OP_LDI(23, 0x33),
		OP_SBRS(23, 1),   OP_RJMP(1),
		OP_LDI(23, 0x44),
		/* SBIS+RJMP self-loop spin until cycle timer sets PINB bit 0 */
		OP_SBIS(0x03, 0), OP_RJMP(-2),
		/* RCALL+RET */
		OP_RCALL(1),      OP_SLEEP,
		OP_LDI(26, 0x77), OP_RET,
	};

	static const avr_cycle_count_t limits[] = { 1, 2, 3, 7, 10000 };
	snap_t ref = run_prog("atmega328p", prog, ARRAY_SIZE(prog), 1, 1);
	if (ref.state != cpu_Done)
		fail("expected cpu_Done, got state=%u", ref.state);
	for (size_t i = 1; i < ARRAY_SIZE(limits); i++) {
		snap_t got = run_prog("atmega328p", prog, ARRAY_SIZE(prog), limits[i], 1);
		assert_snap_eq("atmega328p", limits[i], &ref, &got);
	}

	/* 3-byte PC (ATmega2560): RCALL/RET + ELPM Z+ */
	static const uint16_t prog2560[] = {
		OP_LDI(30, 0x00), OP_LDI(31, 0x00),
		OP_LDI(16, 0x00), OP_OUT(0x3b, 16), /* RAMPZ = 0 */
		OP_ELPM_Z(18),
		OP_RCALL(1),      OP_SLEEP,
		OP_ELPM_Z(19),    OP_RET,
	};
	snap_t ref2560 = run_prog("atmega2560", prog2560, ARRAY_SIZE(prog2560), 1, 0);
	snap_t got2560 = run_prog("atmega2560", prog2560, ARRAY_SIZE(prog2560), 10000, 0);
	assert_snap_eq("atmega2560", 10000, &ref2560, &got2560);

	/* Decode-cache invalidation via avr_loadcode & explicit API call */
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	avr_init(avr);
	avr->log = LOG_ERROR;
	uint16_t p1[] = { OP_LDI(16, 0x12), OP_SLEEP };
	uint16_t p2[] = { OP_LDI(16, 0x34), OP_SLEEP };
	avr_loadcode(avr, (uint8_t *)p1, sizeof(p1), 0);
	avr->run_cycle_limit = 100;
	avr_run(avr);
	if (avr->data[16] != 0x12)
		fail("expected r16=0x12, got 0x%02x", avr->data[16]);
	/* Overwrite flash directly + test exported invalidation symbol */
	memcpy(avr->flash, p2, sizeof(p2));
	avr_core_invalidate_decode_cache(avr);
	avr->pc = 0;
	avr->state = cpu_Running;
	avr_run(avr);
	if (avr->data[16] != 0x34)
		fail("stale decode cache: expected r16=0x34, got 0x%02x", avr->data[16]);
	avr_terminate(avr);

	tests_success();
	return 0;
}
