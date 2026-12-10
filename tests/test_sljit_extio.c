/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_sljit_extio.c

	Regression test for the SLJIT JIT paths that handle:
	  - LDS / STS to GPRs, low I/O, SREG and extended I/O (0x60..ioend),
	    both unhooked (direct data[] access) and hooked (in-JIT helper),
	    including callbacks that raise interrupts, register cycle timers,
	    stop the CPU, scribble avr->pc and register new IO hooks;
	  - hooked SBIC / SBIS skipping 1-word and 2-word instructions;
	  - SEI / OUT SREG / STS SREG enabling interrupts with and without a
	    pending interrupt (exact 1-instruction delay);
	  - RETI (back-to-back, nested, 2- and 3-byte PC, IRQ "running" trace).

	Every program runs with run_cycle_limit = 1 (pure interpreter, the JIT
	needs more than 2 cycles of budget) as the reference, then with larger
	limits (JIT enabled for SIMAVR_CORE=sljit) and must match bit-exactly:
	cycles, PC, SREG, registers, SRAM, interrupt state and the full log of
	hook / IRQ callbacks with their cycle and PC. Under SIMAVR_CORE=sljit it
	also checks that blocks starting with the new instructions were compiled.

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
#include "sim_jit.h"
#include "sim_cycle_timers.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------------
 * Tiny assembler with label fix-ups
 * ------------------------------------------------------------------------ */

#define MAX_WORDS  1024
#define MAX_LABELS 64
#define MAX_FIX    128

enum { FIX_RJMP, FIX_BR };

typedef struct {
	uint16_t w[MAX_WORDS];
	int      n;
	int      lbl[MAX_LABELS];
	struct { int at, lbl, kind; } fix[MAX_FIX];
	int      nfix;
} asm_t;

static void a_init(asm_t * a) {
	memset(a, 0, sizeof(*a));
	for (int i = 0; i < MAX_LABELS; i++)
		a->lbl[i] = -1;
}
static void a_w(asm_t * a, uint16_t w) {
	if (a->n >= MAX_WORDS)
		fail("program too large");
	a->w[a->n++] = w;
}
static void a_label(asm_t * a, int l) { a->lbl[l] = a->n; }
static void a_fix(asm_t * a, int kind, int l, uint16_t base) {
	if (a->nfix >= MAX_FIX)
		fail("too many fix-ups");
	a->fix[a->nfix].at = a->n;
	a->fix[a->nfix].lbl = l;
	a->fix[a->nfix].kind = kind;
	a->nfix++;
	a_w(a, base);
}
static void a_link(asm_t * a) {
	for (int i = 0; i < a->nfix; i++) {
		int at = a->fix[i].at, t = a->lbl[a->fix[i].lbl];
		if (t < 0)
			fail("undefined label %d", a->fix[i].lbl);
		int o = t - (at + 1);
		if (a->fix[i].kind == FIX_RJMP)
			a->w[at] |= (uint16_t)(o & 0x0fff);
		else {
			if (o < -64 || o > 63)
				fail("branch out of range");
			a->w[at] |= (uint16_t)((o & 0x7f) << 3);
		}
	}
}

#define LDI(r, k)    a_w(A, (uint16_t)(0xe000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f)))
#define CPI(r, k)    a_w(A, (uint16_t)(0x3000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f)))
#define CP(d, r)     a_w(A, (uint16_t)(0x1400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f)))
#define ADD(d, r)    a_w(A, (uint16_t)(0x0c00 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f)))
#define INC(d)       a_w(A, (uint16_t)(0x9403 | (((d) & 0x1f) << 4)))
#define DEC(d)       a_w(A, (uint16_t)(0x940a | (((d) & 0x1f) << 4)))
#define LDS(d, ad)   do { a_w(A, (uint16_t)(0x9000 | (((d) & 0x1f) << 4))); a_w(A, (uint16_t)(ad)); } while (0)
#define STS(ad, r)   do { a_w(A, (uint16_t)(0x9200 | (((r) & 0x1f) << 4))); a_w(A, (uint16_t)(ad)); } while (0)
#define IN(d, io)    a_w(A, (uint16_t)(0xb000 | (((io) & 0x30) << 5) | (((d) & 0x1f) << 4) | ((io) & 0x0f)))
#define OUT(io, r)   a_w(A, (uint16_t)(0xb800 | (((io) & 0x30) << 5) | (((r) & 0x1f) << 4) | ((io) & 0x0f)))
#define ST_XP(r)     a_w(A, (uint16_t)(0x920d | (((r) & 0x1f) << 4)))
#define SBIC(io, b)  a_w(A, (uint16_t)(0x9900 | (((io) & 0x1f) << 3) | ((b) & 7)))
#define SBIS(io, b)  a_w(A, (uint16_t)(0x9b00 | (((io) & 0x1f) << 3) | ((b) & 7)))
#define SBRS(r, b)   a_w(A, (uint16_t)(0xfe00 | (((r) & 0x1f) << 4) | ((b) & 7)))
#define NOP()        a_w(A, 0x0000)
#define SEI()        a_w(A, 0x9478)
#define CLI()        a_w(A, 0x94f8)
#define RETI()       a_w(A, 0x9518)
#define SLEEP()      a_w(A, 0x9588)
#define RJMP(l)      a_fix(A, FIX_RJMP, (l), 0xc000)
#define BRNE(l)      a_fix(A, FIX_BR, (l), (uint16_t)(0xf400 | S_Z))

/* ------------------------------------------------------------------------
 * Custom hooks on reserved ATmega328P / ATmega2560 addresses
 * ------------------------------------------------------------------------ */

typedef struct {
	uint16_t rd_lo;    /* low IO (SBIC/SBIS-able), read hook */
	uint16_t wr_lo;    /* low IO, write hook (action) */
	uint16_t ie;       /* unhooked IO: bit0/bit1 enable vector A/B */
	uint16_t rd_ext;   /* extended IO, read hook */
	uint16_t wr_ext;   /* extended IO, write hook (action) */
	uint16_t irq_ext;  /* extended IO, IRQ only (no callbacks) */
	uint16_t plain;    /* extended IO, unhooked */
	uint16_t dyn;      /* extended IO, read hook registered at runtime */
} addrs_t;

/* Addresses with no simavr peripheral hooks (0 = role unused) */
static const addrs_t ad_328p = { 0x20, 0x21, 0x22, 0xd0, 0xd1, 0xd2, 0xd3, 0xd5 };
static const addrs_t ad_2560 = { 0, 0, 0x3e, 0x11b, 0x11a, 0x11c, 0x11d, 0x11e };
static addrs_t AD;

#define A_RD_LO   AD.rd_lo
#define A_WR_LO   AD.wr_lo
#define A_IE      AD.ie
#define A_RD_EXT  AD.rd_ext
#define A_WR_EXT  AD.wr_ext
#define A_IRQ_EXT AD.irq_ext
#define A_PLAIN   AD.plain
#define A_DYN     AD.dyn

enum { EV_RD = 1, EV_WR, EV_IRQ, EV_TIMER, EV_RUN, EV_RD2 };

typedef struct {
	uint8_t           kind, val;
	uint16_t          addr;
	uint32_t          pc;
	avr_cycle_count_t cycle;
} event_t;

#define MAX_EV 1024

typedef struct {
	avr_int_vector_t vec_a, vec_b;
	const uint8_t *  rd_script;
	const uint8_t *  rd_action;     /* optional: wr_hook action per read */
	int              rd_script_n;
	int              reti_timer;    /* arm a cycle timer from A's RETI IRQ */
	int              rd_idx;
	int              dyn_registered;
	event_t          ev[MAX_EV];
	int              nev;
} ctx_t;

static ctx_t g;

static void log_ev(avr_t * avr, uint8_t kind, uint16_t addr, uint8_t val) {
	if (g.nev >= MAX_EV)
		fail("event log overflow");
	event_t * e = &g.ev[g.nev++];
	e->kind = kind;
	e->addr = addr;
	e->val = val;
	e->pc = avr->pc;
	e->cycle = avr->cycle;
}

static void do_action(avr_t * avr, uint8_t v);

static uint8_t rd_hook(avr_t * avr, avr_io_addr_t addr, void * param) {
	int i = g.rd_script_n ? g.rd_idx % g.rd_script_n : 0;
	uint8_t v = g.rd_script_n ? g.rd_script[i] : (uint8_t)(0x40 + g.rd_idx);
	g.rd_idx++;
	log_ev(avr, EV_RD, addr, v);
	if (g.rd_action && g.rd_action[i])
		do_action(avr, g.rd_action[i]);
	return v;
}

static uint8_t rd2_hook(avr_t * avr, avr_io_addr_t addr, void * param) {
	log_ev(avr, EV_RD2, addr, 0x77);
	return 0x77;
}

static avr_cycle_count_t timer_cb(avr_t * avr, avr_cycle_count_t when, void * param) {
	log_ev(avr, EV_TIMER, 0, 0);
	avr->data[0x1f0] = (uint8_t)(avr->cycle - when + 1);
	return 0;
}

static avr_cycle_count_t timer_raise_b(avr_t * avr, avr_cycle_count_t when, void * param) {
	log_ev(avr, EV_TIMER, 1, 0);
	avr_raise_interrupt(avr, &g.vec_b);
	return 0;
}

static void wr_hook(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param) {
	log_ev(avr, EV_WR, addr, v);
	avr->data[addr] = v;
	do_action(avr, v);
}

/* Side effects shared by the write hooks and (scripted) read hooks */
static void do_action(avr_t * avr, uint8_t v) {
	switch (v) {
		case 0xa1: avr_raise_interrupt(avr, &g.vec_a); break;
		case 0xa2: avr_raise_interrupt(avr, &g.vec_b); break;
		case 0xa3: avr_raise_interrupt(avr, &g.vec_a); avr_raise_interrupt(avr, &g.vec_b); break;
		case 0xd0:
			if (!g.dyn_registered) {
				g.dyn_registered = 1;
				avr_register_io_read(avr, A_DYN, rd2_hook, NULL);
			}
			break;
		case 0xe0: avr_cycle_timer_register(avr, 3, timer_cb, NULL); break;
		case 0xe1: avr_cycle_timer_register(avr, 1, timer_cb, NULL); break;
		case 0xc1: g.reti_timer = 1; break;
		case 0xf0: avr->state = cpu_Done; break;
		case 0xf1: avr->pc = 0x1234; break;  /* must be ignored by every core */
	}
}

static void irq_cb(avr_irq_t * irq, uint32_t value, void * param) {
	avr_t * avr = (avr_t *)param;
	log_ev(avr, EV_IRQ, (uint16_t)irq->irq, (uint8_t)value);
}

static void run_cb(avr_irq_t * irq, uint32_t value, void * param) {
	avr_t * avr = (avr_t *)param;
	log_ev(avr, EV_RUN, (uint16_t)irq->irq, (uint8_t)value);
	/*
	 * From inside RETI (vector A leaves "running"): make a timer due exactly
	 * at the end of the RETI. It raises B while interrupt_state is still -1,
	 * so B must still wait for one main-program instruction.
	 */
	if (g.reti_timer && irq == g.vec_a.irq + AVR_INT_IRQ_RUNNING && value == 0) {
		g.reti_timer = 0;
		avr_cycle_timer_register(avr, 2 + avr->address_size, timer_raise_b, NULL);
	}
}

static void must_be_free(avr_t * avr, uint16_t a) {
	if (!a)
		return;
	avr_io_addr_t io = AVR_DATA_TO_IO(a);
	if (avr->io[io].r.c || avr->io[io].w.c || avr->io[io].irq)
		fail("test address 0x%02x is already hooked on %s", a, avr->mmcu);
}

static void setup_hooks(avr_t * avr) {
	const uint16_t addrs[] = { A_RD_LO, A_WR_LO, A_IE, A_RD_EXT, A_WR_EXT, A_IRQ_EXT, A_PLAIN, A_DYN };
	for (size_t i = 0; i < ARRAY_SIZE(addrs); i++)
		must_be_free(avr, addrs[i]);
	if (A_RD_LO)
		avr_register_io_read(avr, A_RD_LO, rd_hook, NULL);
	avr_register_io_read(avr, A_RD_EXT, rd_hook, NULL);
	if (A_WR_LO)
		avr_register_io_write(avr, A_WR_LO, wr_hook, NULL);
	avr_register_io_write(avr, A_WR_EXT, wr_hook, NULL);
	avr_irq_register_notify(avr_iomem_getirq(avr, A_IRQ_EXT, NULL, AVR_IOMEM_IRQ_ALL), irq_cb, avr);

	avr_int_vector_t va = { .vector = 1, .enable = AVR_IO_REGBIT(A_IE, 0) };
	avr_int_vector_t vb = { .vector = 2, .enable = AVR_IO_REGBIT(A_IE, 1) };
	g.vec_a = va;
	g.vec_b = vb;
	avr_register_vector(avr, &g.vec_a);
	avr_register_vector(avr, &g.vec_b);
	avr_irq_register_notify(g.vec_a.irq + AVR_INT_IRQ_RUNNING, run_cb, avr);
	avr_irq_register_notify(g.vec_b.irq + AVR_INT_IRQ_RUNNING, run_cb, avr);
	avr_irq_register_notify(avr->interrupts.irq + AVR_INT_IRQ_RUNNING, run_cb, avr);
}

/* ------------------------------------------------------------------------
 * Run + snapshot
 * ------------------------------------------------------------------------ */

typedef struct {
	avr_cycle_count_t cycle;
	avr_flashaddr_t   pc;
	uint8_t           sreg, state;
	int8_t            interrupt_state;
	uint8_t           running_ptr;
	uint8_t           data[0x300];
	int               nev;
	event_t           ev[MAX_EV];
	int               jit_ok;   /* every word in `check_words` started a compiled block */
	int               runs;     /* avr_run() calls needed to finish */
} snap_t;

static snap_t snaps[2];

static void
run_prog(snap_t * s, const char * mmcu, const asm_t * a, avr_cycle_count_t limit,
		 const uint8_t * rd_script, const uint8_t * rd_action, int rd_script_n,
		 const int * check_words, int n_check)
{
	memset(&g, 0, sizeof(g));
	g.rd_script = rd_script;
	g.rd_action = rd_action;
	g.rd_script_n = rd_script_n;

	avr_t * avr = avr_make_mcu_by_name(mmcu);
	if (!avr)
		fail("unknown MCU %s", mmcu);
	avr_init(avr);
	avr->log = LOG_NONE;
	avr_loadcode(avr, (uint8_t *)a->w, (uint32_t)(a->n * sizeof(uint16_t)), 0);
	setup_hooks(avr);
	avr->run_cycle_limit = limit;
	avr->run_cycle_count = limit;

	int runs = 0;
	for (; runs < 200000 && avr->state != cpu_Done && avr->state != cpu_Crashed; runs++)
		avr_run(avr);
	if (avr->state != cpu_Done)
		fail("%s limit=%llu: program did not finish (state %d pc %04x)",
			 mmcu, (unsigned long long)limit, avr->state, avr->pc);

	memset(s, 0, sizeof(*s));
	s->cycle = avr->cycle;
	s->pc = avr->pc;
	READ_SREG_INTO(avr, s->sreg);
	s->state = (uint8_t)avr->state;
	s->interrupt_state = avr->interrupt_state;
	s->running_ptr = avr->interrupts.running_ptr;
	memcpy(s->data, avr->data, sizeof(s->data));
	s->data[R_SREG] = 0;  /* only meaningful via READ_SREG_INTO */
	s->nev = g.nev;
	memcpy(s->ev, g.ev, sizeof(g.ev[0]) * g.nev);
	s->jit_ok = 1;
	s->runs = runs;
#if SIMAVR_HAVE_JIT
	avr_jit_head_t * h = (avr_jit_head_t *)avr->jit_state;
	for (int i = 0; i < n_check; i++) {
		if (!h || h->block_tried[check_words[i]] != 1) {
			printf("%s: word %d not JIT-compiled (tried=%d)\n", mmcu, check_words[i],
				   h ? h->block_tried[check_words[i]] : -1);
			s->jit_ok = 0;
		}
	}
#else
	(void)check_words;
	(void)n_check;
#endif
	avr_terminate(avr);
}

static void
assert_same(const char * name, avr_cycle_count_t limit, const snap_t * r, const snap_t * s)
{
	if (r->cycle != s->cycle || r->pc != s->pc || r->sreg != s->sreg ||
		r->state != s->state || r->interrupt_state != s->interrupt_state ||
		r->running_ptr != s->running_ptr)
		fail("%s limit=%llu: ref(cyc=%llu pc=%04x sreg=%02x st=%d is=%d run=%d) "
			 "got(cyc=%llu pc=%04x sreg=%02x st=%d is=%d run=%d)", name,
			 (unsigned long long)limit,
			 (unsigned long long)r->cycle, r->pc, r->sreg, r->state, r->interrupt_state, r->running_ptr,
			 (unsigned long long)s->cycle, s->pc, s->sreg, s->state, s->interrupt_state, s->running_ptr);
	for (size_t i = 0; i < sizeof(r->data); i++)
		if (r->data[i] != s->data[i])
			fail("%s limit=%llu: data[0x%03zx] ref=%02x got=%02x", name,
				 (unsigned long long)limit, i, r->data[i], s->data[i]);
	int n = r->nev < s->nev ? r->nev : s->nev;
	for (int i = 0; i < n; i++) {
		const event_t * a = &r->ev[i], * b = &s->ev[i];
		if (a->kind != b->kind || a->addr != b->addr || a->val != b->val ||
			a->pc != b->pc || a->cycle != b->cycle)
			fail("%s limit=%llu: event %d ref(k=%d a=%03x v=%02x pc=%04x cyc=%llu) "
				 "got(k=%d a=%03x v=%02x pc=%04x cyc=%llu)", name,
				 (unsigned long long)limit, i,
				 a->kind, a->addr, a->val, a->pc, (unsigned long long)a->cycle,
				 b->kind, b->addr, b->val, b->pc, (unsigned long long)b->cycle);
	}
	if (r->nev != s->nev)
		fail("%s limit=%llu: event count ref=%d got=%d", name,
			 (unsigned long long)limit, r->nev, s->nev);
}

static const avr_cycle_count_t limits[] = { 2, 3, 7, 10000 };

/* Run with limit 1 (interpreter reference) and all other limits; return the reference. */
static const snap_t *
check_prog(const char * name, const char * mmcu, const asm_t * a,
		   const uint8_t * rd_script, const uint8_t * rd_action, int rd_script_n,
		   const int * check_words, int n_check)
{
	run_prog(&snaps[0], mmcu, a, 1, rd_script, rd_action, rd_script_n, NULL, 0);
	for (size_t i = 0; i < ARRAY_SIZE(limits); i++) {
		run_prog(&snaps[1], mmcu, a, limits[i], rd_script, rd_action, rd_script_n,
				 check_words, n_check);
		assert_same(name, limits[i], &snaps[0], &snaps[1]);
		if (limits[i] == 10000 && !snaps[1].jit_ok)
			fail("%s: expected blocks were not compiled by the JIT", name);
	}
	return &snaps[0];
}

static const event_t *
find_ev(const snap_t * s, int kind, int nth) {
	for (int i = 0; i < s->nev; i++)
		if (s->ev[i].kind == kind && nth-- == 0)
			return &s->ev[i];
	return NULL;
}

/* ------------------------------------------------------------------------
 * Programs
 * ------------------------------------------------------------------------ */

enum { L_MAIN = 1, L_ISR_A, L_ISR_B, L_ISR_A_END, L_LOOP1, L_SKIP1, L_LOOP2, L_GPR_LOOP,
	   L_SBIC1 };

/* 1. LDS/STS across GPR, low IO, SREG and extended IO; hooked side effects. */
static void prog_ldssts(asm_t * A, int * chk, int * nchk) {
	a_init(A);
	LDI(16, 0x5a);
	STS(0x0003, 16);         /* GPR r3 */
	LDS(17, 0x0003);
	STS(0x003e, 16);         /* GPIOR0, unhooked low IO */
	LDS(18, 0x003e);
	STS(A_PLAIN, 17);        /* unhooked extended IO */
	LDS(19, A_PLAIN);
	LDI(16, 0x83);           /* I|Z|C: I 0->1 via STS SREG, nothing pending */
	STS(0x005f, 16);
	CP(16, 16);              /* Z 0->1, C 1->0 in sreg[] only: LDS must not read data[0x5f] */
	LDS(20, 0x005f);
	CLI();
	LDI(16, 0x03);
	STS(0x005f, 16);
	CP(16, 16);
	LDS(21, 0x005f);
	LDS(22, A_RD_EXT);       /* hooked extended IO read */
	LDS(23, A_RD_EXT);
	STS(A_WR_EXT, 22);       /* hooked extended IO write */
	STS(A_IRQ_EXT, 23);      /* IRQ-only extended IO write */
	LDS(25, A_IRQ_EXT);      /* plain read of IRQ-only register */
	LDS(2, A_RD_LO);         /* hooked low IO through LDS */
	STS(A_WR_LO, 2);         /* hooked low IO through STS */
	IN(4, A_RD_LO - 0x20);   /* same register through IN */
	OUT(A_WR_LO - 0x20, 4);
	LDI(16, 0xf1);           /* callback scribbles avr->pc */
	STS(A_WR_EXT, 16);
	LDI(16, 0xe0);           /* callback registers a cycle timer 3 cycles out */
	STS(A_WR_EXT, 16);
	NOP(); NOP(); NOP(); NOP(); NOP();
	/* Dynamic IO registration: iteration 2 registers a read hook on A_DYN */
	LDI(16, 0x11);
	STS(A_DYN, 16);
	LDI(26, 0x00); LDI(27, 0x01);   /* X = 0x100 */
	LDI(29, 3);
	a_label(A, L_LOOP1);
	LDS(5, A_DYN);
	ST_XP(5);
	CPI(29, 2);
	BRNE(L_SKIP1);
	LDI(16, 0xd0);
	STS(A_WR_EXT, 16);
	a_label(A, L_SKIP1);
	DEC(29);
	BRNE(L_LOOP1);
	/* Self loop of pure LDS/STS touching GPRs (promotion must stay exact) */
	LDI(28, 0);
	LDI(30, 10);
	a_label(A, L_GPR_LOOP);
	LDS(6, 28);              /* read r28 via data space */
	ADD(6, 30);
	STS(28, 6);              /* write r28 via data space */
	CP(28, 31);              /* plain reads make r28 a promotion candidate */
	CP(28, 31);
	DEC(30);
	BRNE(L_GPR_LOOP);
	ST_XP(28);
	/* Stop from inside a hooked STS */
	LDI(16, 0xf0);
	STS(A_WR_EXT, 16);
	SLEEP();
	a_link(A);
	*nchk = 0;
	chk[(*nchk)++] = A->lbl[L_LOOP1];     /* block starting with a hooked LDS */
	chk[(*nchk)++] = A->lbl[L_GPR_LOOP];  /* self loop starting with LDS of a GPR */
}

/* 2. Hooked SBIC/SBIS: exact skip cycle counts (1 / 2 / 3). */
static void prog_skip(asm_t * A, int * chk, int * nchk) {
	a_init(A);
	/* w0 */ SBIC(A_RD_LO - 0x20, 0);   /* r=0: skip 1-word        -> 2 */
	/* w1 */ LDI(16, 1);
	/* w2 */ SBIC(A_RD_LO - 0x20, 0);   /* r=1: no skip           -> 1 */
	/* w3 */ LDI(17, 2);                /*                          1 */
	/* w4 */ SBIC(A_RD_LO - 0x20, 0);   /* r=0: skip 2-word LDS    -> 3 */
	/* w5 */ LDS(18, 0x0100);
	/* w7 */ SBIS(A_RD_LO - 0x20, 0);   /* r=1: skip 2-word STS    -> 3 */
	/* w8 */ STS(0x0101, 16);
	/* w10 */ SBIS(A_RD_LO - 0x20, 0);  /* r=0: no skip           -> 1 */
	/* w11 */ LDI(19, 3);               /*                          1 */
	/* w12 */ SBIS(A_RD_LO - 0x20, 0);  /* r=1: skip 1-word        -> 2 */
	/* w13 */ LDI(20, 4);
	/* w14 */ SBIC(A_RD_LO - 0x20, 1);  /* r=2: bit1 set, no skip  -> 1 */
	/* w15 */ CLI();
	/* w16 */ SLEEP();
	a_link(A);
	*nchk = 0;
	chk[(*nchk)++] = 0;   /* block starting with hooked SBIC */
	chk[(*nchk)++] = 2;   /* skip target of w0, starts with hooked SBIC */
	chk[(*nchk)++] = 7;   /* skip target of w4, starts with hooked SBIS */
}

static const uint8_t skip_script[] = { 0, 1, 0, 1, 0, 1, 2 };

/*
 * 2b. Read callbacks with side effects (raise an interrupt while I=1, shrink
 *     the deadline with a cycle timer, stop the CPU) on hooked SBIC / SBIS
 *     (no skip, skip 1-word, skip 2-word), on a hooked LDS, and inside a
 *     hooked SBIS + RJMP busy-wait.
 */
static void prog_skip_fx(asm_t * A, int * chk, int * nchk) {
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP();
	RJMP(L_ISR_B); NOP();
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01);   /* X = 0x100 trail */
	LDI(16, 0x03);
	STS(A_IE, 16);
	SEI();
	SBIC(A_RD_LO - 0x20, 0);        /* #0: 0 -> skip 1-word, raise A */
	LDI(16, 1);
	a_label(A, L_SKIP1);            /* skip target of #0: block starts with hooked SBIC */
	SBIC(A_RD_LO - 0x20, 0);        /* #1: 1 -> no skip, timer +1 */
	LDI(17, 2);
	SBIC(A_RD_LO - 0x20, 0);        /* #2: 0 -> skip 2-word, raise A */
	LDS(18, 0x0100);
	SBIS(A_RD_LO - 0x20, 0);        /* #3: 1 -> skip 2-word, timer +1 */
	STS(0x01a0, 16);
	SBIS(A_RD_LO - 0x20, 0);        /* #4: 0 -> no skip, raise A */
	LDI(19, 3);
	LDS(21, A_RD_EXT);              /* #5: LDS, raise A */
	ST_XP(21);
	LDS(21, A_RD_EXT);              /* #6: LDS, timer +1 */
	ST_XP(21);
	a_label(A, L_SBIC1);
	SBIS(A_RD_LO - 0x20, 0);        /* #7..#10: busy-wait 0,0(raise A),0(timer),1 */
	RJMP(L_SBIC1);
	ST_XP(24);
	SBIC(A_RD_LO - 0x20, 0);        /* #11: 1 -> no skip, cpu_Done */
	NOP();
	SLEEP();
	a_label(A, L_ISR_A);
	LDI(20, 0xaa);
	ST_XP(20);
	INC(24);
	RETI();
	a_label(A, L_ISR_B);
	RETI();
	a_link(A);
	*nchk = 0;
	chk[(*nchk)++] = A->lbl[L_SKIP1];
	chk[(*nchk)++] = A->lbl[L_SBIC1];
}

static const uint8_t fx_script[] = { 0, 1, 0, 1, 0, 0x55, 0x66, 0, 0, 0, 1, 1 };
static const uint8_t fx_action[] = { 0xa1, 0xe1, 0xa1, 0xe1, 0xa1, 0xa1, 0xe1, 0, 0xa1, 0xe1, 0, 0xf0 };

/*
 * 3. SEI / OUT SREG / STS SREG with and without pending interrupts, back-to-back,
 *    raised-while-enabled, nested, and a RETI-heavy loop.
 *    Vector A = 1 (word 2), B = 2 (word 4); vector_size is 4 bytes.
 */
static void prog_irq(asm_t * A, int * chk, int * nchk) {
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP();
	RJMP(L_ISR_B); NOP();
	a_label(A, L_MAIN);
	LDI(26, 0x00); LDI(27, 0x01);   /* X = 0x100 trail */
	LDI(24, 1);                     /* sequence counter */
	LDI(22, 0);                     /* nesting request flag */
	LDI(16, 0x03);
	STS(A_IE, 16);                  /* enable A and B */
	/* case 1: SEI with nothing pending (stays in JIT) */
	SEI();
	LDI(20, 0x10);
	CLI();
	/* case 1b: SEI with nothing pending, then a hooked STS raising B: fires right after the STS */
	LDI(16, 0xa2);
	SEI();
	STS(A_WR_EXT, 16);
	ST_XP(24);
	INC(24);
	CLI();
	/* case 2: pending while I=0, then SEI -> exactly one insn before the ISR */
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	SEI();
	STS(0x0180, 24);                /* the delayed instruction */
	INC(24);
	ST_XP(24);
	INC(24);
	/* case 3: back-to-back A and B pending, then SEI */
	CLI();
	LDI(16, 0xa3);
	STS(A_WR_EXT, 16);
	SEI();
	NOP();
	ST_XP(24);
	INC(24);
	/* case 4: raised while I=1 from a hooked STS: fires right after the STS */
	LDI(16, 0xa2);
	STS(A_WR_EXT, 16);
	ST_XP(24);
	INC(24);
	/* case 5: nested (A re-enables and raises B) */
	LDI(22, 1);
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	LDI(22, 0);
	ST_XP(24);
	INC(24);
	/* case 6: RETI-heavy loop */
	LDI(23, 20);
	a_label(A, L_LOOP2);
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	DEC(23);
	BRNE(L_LOOP2);
	/* case 7: OUT SREG enabling I with nothing pending, then with A pending */
	CLI();
	LDI(16, 0x80);
	OUT(0x3f, 16);
	NOP();
	CLI();
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	LDI(16, 0x80);
	OUT(0x3f, 16);
	STS(0x0181, 24);                /* the delayed instruction */
	INC(24);
	/* case 8: STS SREG enabling I with A pending */
	CLI();
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	LDI(16, 0x80);
	STS(0x005f, 16);
	STS(0x0182, 24);                /* the delayed instruction */
	INC(24);
	/* case 9: a cycle timer due exactly at the end of A's RETI raises B */
	LDI(16, 0xc1);
	STS(A_WR_EXT, 16);              /* arm (I=1 here) */
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);              /* A fires right after this STS */
	STS(0x0183, 24);                /* one main insn between A's RETI and B */
	INC(24);
	ST_XP(24);
	CLI();
	SLEEP();
	/* ISR A: no flag changes */
	a_label(A, L_ISR_A);
	LDI(18, 0xaa);
	ST_XP(18);
	ST_XP(24);
	SBRS(22, 0);
	RJMP(L_ISR_A_END);
	SEI();
	LDI(18, 0xa2);
	STS(A_WR_EXT, 18);              /* B nests right after this STS */
	LDI(18, 0xab);
	ST_XP(18);
	a_label(A, L_ISR_A_END);
	RETI();
	/* ISR B */
	a_label(A, L_ISR_B);
	LDI(19, 0xbb);
	ST_XP(19);
	RETI();
	a_link(A);
	*nchk = 0;
	chk[(*nchk)++] = A->lbl[L_ISR_A_END];   /* block starting with RETI */
	chk[(*nchk)++] = A->lbl[L_MAIN];
}

/* 4. ATmega2560: 3-byte PC RETI, extended IO above 0x100, undefined IO hole. */
static void prog_2560(asm_t * A, int * chk, int * nchk) {
	a_init(A);
	RJMP(L_MAIN); NOP();
	RJMP(L_ISR_A); NOP();
	RJMP(L_ISR_B); NOP();
	a_label(A, L_MAIN);
	LDI(16, 0x01);
	STS(A_IE, 16);
	LDI(16, 0x42);
	STS(0x0130, 16);   /* extended IO > 0xff (UART3 area, hooked or not) */
	LDS(17, 0x0130);
	STS(0x0150, 16);   /* undefined IO hole between MAX_IOs+32 and ioend */
	LDS(18, 0x0150);
	LDS(19, 0x01ff);
	LDS(20, A_RD_EXT);  /* hooked extended IO above 0xff */
	STS(A_IRQ_EXT, 20);
	LDS(21, A_IRQ_EXT);
	SEI();
	LDI(23, 5);
	a_label(A, L_LOOP2);
	LDI(16, 0xa1);
	STS(A_WR_EXT, 16);
	DEC(23);
	BRNE(L_LOOP2);
	CLI();
	SLEEP();
	a_label(A, L_ISR_A);
	INC(24);
	RJMP(L_ISR_B);
	a_label(A, L_ISR_B);
	RETI();
	a_link(A);
	*nchk = 0;
	chk[(*nchk)++] = A->lbl[L_ISR_B];  /* block starting with RETI */
}

int main(int argc, char ** argv)
{
	tests_init(argc, argv);
	static asm_t prog;
	int chk[8], nchk = 0;
	const snap_t * r;

	/* 1. LDS / STS */
	AD = ad_328p;
	prog_ldssts(&prog, chk, &nchk);
	r = check_prog("lds_sts", "atmega328p", &prog, NULL, NULL, 0, chk, nchk);
	if (r->data[17] != 0x5a || r->data[18] != 0x5a || r->data[19] != 0x5a)
		fail("lds_sts: GPR/low/ext plain round trip failed (%02x %02x %02x)",
			 r->data[17], r->data[18], r->data[19]);
	if (r->data[20] != 0x82 || r->data[21] != 0x02)
		fail("lds_sts: SREG round trip failed (%02x %02x)", r->data[20], r->data[21]);
	if (r->data[22] != 0x40 || r->data[23] != 0x41 || r->data[25] != 0x41 || r->data[2] != 0x42 ||
		r->data[4] != 0x43)
		fail("lds_sts: hooked reads wrong (%02x %02x %02x %02x %02x)",
			 r->data[22], r->data[23], r->data[25], r->data[2], r->data[4]);
	if (r->data[0x100] != 0x11 || r->data[0x101] != 0x11 || r->data[0x102] != 0x77)
		fail("lds_sts: dynamic IO registration not honoured (%02x %02x %02x)",
			 r->data[0x100], r->data[0x101], r->data[0x102]);
	if (r->data[0x103] != 55 || r->data[28] != 55)
		fail("lds_sts: GPR self-loop sum wrong (%d %d)", r->data[0x103], r->data[28]);
	if (!find_ev(r, EV_TIMER, 0) || !find_ev(r, EV_IRQ, 0) || !find_ev(r, EV_RD2, 0))
		fail("lds_sts: missing timer / IRQ / dynamic-hook event");
	{
		/* hooked LDS/STS are 2 cycles: rd(LDS r22) -> rd(LDS r23) is 2 cycles apart */
		const event_t * e0 = find_ev(r, EV_RD, 0), * e1 = find_ev(r, EV_RD, 1);
		const event_t * w0 = find_ev(r, EV_WR, 0);
		if (!e0 || !e1 || !w0 || e1->cycle - e0->cycle != 2 || w0->cycle - e1->cycle != 2)
			fail("lds_sts: hooked LDS/STS cycle spacing wrong");
		if (e1->pc - e0->pc != 4)
			fail("lds_sts: hooked LDS pc wrong");
	}
	printf("lds_sts: OK (%d events)\n", r->nev);

	/* 2. SBIC / SBIS */
	prog_skip(&prog, chk, &nchk);
	r = check_prog("sbic_sbis", "atmega328p", &prog, skip_script, NULL, ARRAY_SIZE(skip_script), chk, nchk);
	{
		static const int exp_delta[] = { 2, 2, 3, 3, 2, 2 };
		static const uint32_t exp_pc[] = { 0, 2, 4, 7, 10, 12, 14 };
		const event_t * e[7];
		for (int i = 0; i < 7; i++) {
			e[i] = find_ev(r, EV_RD, i);
			if (!e[i] || e[i]->pc != exp_pc[i] * 2)
				fail("sbic_sbis: read %d at wrong pc (%04x)", i, e[i] ? e[i]->pc : 0xffff);
		}
		for (int i = 0; i < 6; i++)
			if (e[i + 1]->cycle - e[i]->cycle != (avr_cycle_count_t)exp_delta[i])
				fail("sbic_sbis: cycles between read %d and %d = %llu, expected %d", i, i + 1,
					 (unsigned long long)(e[i + 1]->cycle - e[i]->cycle), exp_delta[i]);
		if (r->data[16] != 0 || r->data[17] != 2 || r->data[18] != 0 || r->data[19] != 3 ||
			r->data[20] != 0 || r->data[0x101] != 0)
			fail("sbic_sbis: wrong instructions skipped");
	}
	printf("sbic_sbis: OK\n");

	/* 2b. Read-callback side effects */
	prog_skip_fx(&prog, chk, &nchk);
	r = check_prog("read_fx", "atmega328p", &prog, fx_script, fx_action,
				   ARRAY_SIZE(fx_script), chk, nchk);
	if (r->data[24] != 5 || r->data[16] != 3 || r->data[17] != 2 || r->data[18] != 0 ||
		r->data[0x1a0] != 0 || r->data[19] != 3 || !find_ev(r, EV_RD, 11) || find_ev(r, EV_RD, 12))
		fail("read_fx: wrong flow (isr=%d r16=%d r17=%d r18=%d r19=%d)",
			 r->data[24], r->data[16], r->data[17], r->data[18], r->data[19]);
	printf("read_fx: OK\n");

	/* 3. SEI / RETI */
	prog_irq(&prog, chk, &nchk);
	r = check_prog("sei_reti", "atmega328p", &prog, NULL, NULL, 0, chk, nchk);
	{
		/* case 1b: B (0xbb) before the main ST X+ that follows the hooked STS */
		if (r->data[0x100] != 0xbb || r->data[0x101] != 1)
			fail("sei_reti: SEI + raising STS order wrong (%02x %02x)",
				 r->data[0x100], r->data[0x101]);
		const uint8_t * t = &r->data[0x102];
		/* case 2: ISR A ran after exactly one main insn (the STS) */
		if (t[0] != 0xaa || t[1] != r->data[0x180] || t[2] != r->data[0x180] + 1)
			fail("sei_reti: SEI delay wrong (trail %02x %02x %02x, marker %02x)",
				 t[0], t[1], t[2], r->data[0x180]);
		/*
		 * case 3: the NOP after SEI is the delayed insn, then A; after A's RETI
		 * exactly one main insn (ST X+) runs before B.
		 */
		if (t[3] != 0xaa || t[5] != t[4] || t[6] != 0xbb)
			fail("sei_reti: back-to-back order wrong (%02x %02x %02x %02x)", t[3], t[4], t[5], t[6]);
		/* case 4: B fires right after the hooked STS, before ST X+ */
		if (t[7] != 0xbb || t[8] != t[5] + 1)
			fail("sei_reti: raised-while-enabled order wrong (%02x %02x)", t[7], t[8]);
		/* case 5: nested: AA, cnt, BB, AB, cnt */
		if (t[9] != 0xaa || t[11] != 0xbb || t[12] != 0xab || t[13] != t[10])
			fail("sei_reti: nesting order wrong (%02x %02x %02x %02x %02x)",
				 t[9], t[10], t[11], t[12], t[13]);
		/* cases 7/8: the delayed instruction ran before the ISR snapshot */
		if (r->data[0x181] == 0 || r->data[0x182] == 0)
			fail("sei_reti: OUT/STS SREG delay markers missing");
		if (r->running_ptr != 0)
			fail("sei_reti: running stack not empty (%d)", r->running_ptr);
		/* case 9: A, then the delayed main insn, then B (timer raised B at RETI end) */
		const event_t * tb = find_ev(r, EV_TIMER, 0);
		if (!tb || tb->addr != 1 || r->data[0x183] == 0)
			fail("sei_reti: RETI-boundary timer case did not run");
		int a_run = 0;
		for (int i = 0; i < r->nev; i++)
			if (r->ev[i].kind == EV_RUN && r->ev[i].val == 1 &&
				r->ev[i].addr == 1 * 256 + AVR_INT_IRQ_RUNNING)
				a_run++;
		if (a_run < 25)
			fail("sei_reti: expected >= 25 ISR A entries, got %d", a_run);
#if SIMAVR_HAVE_JIT
		/*
		 * RETI fast path: snaps[1] is the limit=10000 run. A RETI that left the
		 * JIT with interrupt_state = -1 costs one extra (single-step) avr_run,
		 * on top of the one per raised interrupt: >= 2 per ISR A entry.
		 */
		if (snaps[1].runs >= 2 * a_run)
			fail("sei_reti: RETI fast path not taken (%d avr_run calls for %d ISR A entries)",
				 snaps[1].runs, a_run);
#endif
		printf("sei_reti: OK (%d events, %d ISR A entries, %d avr_run calls at limit 10000)\n",
			   r->nev, a_run, snaps[1].runs);
	}

	/* 4. ATmega2560 */
	AD = ad_2560;
	prog_2560(&prog, chk, &nchk);
	r = check_prog("mega2560", "atmega2560", &prog, NULL, NULL, 0, chk, nchk);
	if (r->data[18] != 0x42 || r->data[24] != 5 || r->data[20] != 0x40 || r->data[21] != 0x40)
		fail("mega2560: hole %02x / ISR count %d / hooked %02x %02x wrong",
			 r->data[18], r->data[24], r->data[20], r->data[21]);
	printf("mega2560: OK\n");

	tests_success();
	return 0;
}
