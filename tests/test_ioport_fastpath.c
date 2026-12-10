/*
	test_ioport_fastpath.c

	Regression tests for:
	- Diff-driven avr_ioport writes and internal self-loop IRQ bypass
	- Direct PINx reads and lazy IOPORT_IRQ_REG_PIN read-handler registration
	- avr_timer ICP capture while stopped, ACIC/direct ICP drivers, and the
	  exact stopped-timer capture short-circuit
	- Lazy avr_extint pin IRQ connection/disconnection and level-trigger polling
	- SET_EXTERNAL / AVR_IOPORT_OUTPUT pin level sync into extint and timer ICP
	- PINx coherence after AVR_IOPORT_OUTPUT raises (timer OC1A toggling)
	- Per-avr IRQ hook-change watchers across every core
	- Pin hooks that re-enter the port update during an external raise
	- EXTINT level mode dropping a queued request once the pin is high
	- General-path state_gen / PORT / PUD rescan on re-entrant pin hooks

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
#include "sim_irq.h"
#include "avr_ioport.h"
#include "avr_extint.h"
#include "avr_timer.h"
#include "avr_acomp.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ATmega328P I/O register addresses (data space = IO + 0x20) */
#define IO_PINB   0x03
#define IO_DDRB   0x04
#define IO_PORTB  0x05
#define IO_PINC   0x06
#define IO_DDRC   0x07
#define IO_PORTC  0x08
#define IO_PIND   0x09
#define IO_DDRD   0x0a
#define IO_PORTD  0x0b
#define IO_TIFR1  0x16
#define IO_PCIFR  0x1b
#define IO_EIFR   0x1c
#define IO_EIMSK  0x1d
#define IO_GPIOR0 0x1e

#define MEM_PINB   (IO_PINB + 0x20)
#define MEM_DDRB   (IO_DDRB + 0x20)
#define MEM_PORTB  (IO_PORTB + 0x20)
#define MEM_PINC   (IO_PINC + 0x20)
#define MEM_PIND   (IO_PIND + 0x20)
#define MEM_DDRD   (IO_DDRD + 0x20)
#define MEM_PORTD  (IO_PORTD + 0x20)
#define MEM_TIFR1  (IO_TIFR1 + 0x20)
#define MEM_PCIFR  (IO_PCIFR + 0x20)
#define MEM_EIFR   (IO_EIFR + 0x20)
#define MEM_EIMSK  (IO_EIMSK + 0x20)
#define MEM_GPIOR0 (IO_GPIOR0 + 0x20)
#define MEM_MCUCR  0x55
#define MCUCR_PUD  (1u << 4)
#define MEM_PCICR  0x68
#define MEM_EICRA  0x69
#define MEM_PCMSK0 0x6b
#define MEM_TCCR1A 0x80
#define MEM_TCCR1B 0x81
#define MEM_TIMSK1 0x6f
#define MEM_ICR1L  0x86
#define MEM_ICR1H  0x87

/* Minimal AVR instruction encoders */
#define OP_NOP          ((uint16_t)0x0000)
#define OP_LDI(r, k)    (uint16_t)(0xe000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_IN(d, a)     (uint16_t)(0xb000 | (((a) & 0x30) << 5) | (((d) & 0x1f) << 4) | ((a) & 0x0f))
#define OP_OUT(a, r)    (uint16_t)(0xb800 | (((a) & 0x30) << 5) | (((r) & 0x1f) << 4) | ((a) & 0x0f))
#define OP_SBI(a, b)    (uint16_t)(0x9a00 | (((a) & 0x1f) << 3) | ((b) & 7))
#define OP_CBI(a, b)    (uint16_t)(0x9800 | (((a) & 0x1f) << 3) | ((b) & 7))
#define OP_INC(d)       (uint16_t)(0x9403 | (((d) & 0x1f) << 4))
#define OP_DEC(d)       (uint16_t)(0x940a | (((d) & 0x1f) << 4))
#define OP_CPI(r, k)    (uint16_t)(0x3000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_BRNE(o)      (uint16_t)(0xf401 | (((o) & 0x7f) << 3))
#define OP_RJMP(o)      (uint16_t)(0xc000 | ((o) & 0x0fff))
#define OP_STS_W0(r)    (uint16_t)(0x9200 | (((r) & 0x1f) << 4))
#define OP_LDS_W0(d)    (uint16_t)(0x9000 | (((d) & 0x1f) << 4))
#define OP_SEI          ((uint16_t)0x9478)
#define OP_CLI          ((uint16_t)0x94f8)
#define OP_RETI         ((uint16_t)0x9518)
#define OP_SLEEP        ((uint16_t)0x9588)

static avr_t *
make_m328p(const uint16_t * words, size_t nwords)
{
	avr_t * avr = avr_make_mcu_by_name("atmega328p");
	if (!avr)
		fail("failed to create atmega328p");
	avr_init(avr);
	avr->log = LOG_ERROR;
	avr_loadcode(avr, (uint8_t *)words, (uint32_t)(nwords * sizeof(uint16_t)), 0);
	return avr;
}

/* Write an I/O register through its registered handler, like the core does */
static void
io_write(avr_t * avr, uint16_t addr, uint8_t v)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(addr);
	if (avr->io[a].w.c)
		avr->io[a].w.c(avr, addr, v, avr->io[a].w.param);
	else
		avr->data[addr] = v;
}

static void
run_until_stop(avr_t * avr, int max_steps)
{
	for (int i = 0; i < max_steps && avr->state == cpu_Running; i++)
		avr_run(avr);
	if (avr->state == cpu_Running)
		fail("program timed out at pc=0x%04x cycle=%" PRI_avr_cycle_count,
			 avr->pc, avr->cycle);
}

/* -------------------------------------------------------------------------
 * Test 1: PORT/DDR/PIN coherence, direct PINx read, pullups, SET_EXTERNAL,
 *         external pin IRQ driving, and PCINT vectorized check.
 * ------------------------------------------------------------------------- */
static void
test_port_coherence_and_pcint(void)
{
	/* Program exercises DDRB, PORTB, PINB toggle, SBI PINB, pullups, PINC, PCINT0 */
	const uint16_t prog[] = {
		/* DDRB = 0x0f; PORTB = 0x0a; r16 = PINB (expect 0x0a) */
		OP_LDI(24, 0x0f), OP_OUT(IO_DDRB, 24),
		OP_LDI(24, 0x0a), OP_OUT(IO_PORTB, 24),
		OP_IN(16, IO_PINB),

		/* PINB = 0x03 -> PORTB=0x09; r17 = PINB (expect 0x09) */
		OP_LDI(24, 0x03), OP_OUT(IO_PINB, 24),
		OP_IN(17, IO_PINB),

		/* SBI PINB, 2 -> PORTB=0x0d; r18 = PINB (expect 0x0d) */
		OP_SBI(IO_PINB, 2),
		OP_IN(18, IO_PINB),

		/* Pull-ups: DDRB = 0x00; PORTB = 0xa0; r19 = PINB (expect 0xad: bits 0,2,3 kept from prev output, 5,7 pulled up) */
		OP_LDI(24, 0x00), OP_OUT(IO_DDRB, 24),
		OP_LDI(24, 0xa0), OP_OUT(IO_PORTB, 24),
		OP_IN(19, IO_PINB),

		/* Direct PINC read after SET_EXTERNAL(mask=0x05, value=0x04) -> expect 0x04 */
		OP_IN(20, IO_PINC),

		/* PCINT0: PCMSK0 = 0x0a (bits 1,3), DDRB = 0x0f, PORTB = 0x00 first */
		OP_LDI(24, 0x0f), OP_OUT(IO_DDRB, 24),
		OP_LDI(24, 0x00), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x0a), OP_STS_W0(24), MEM_PCMSK0,
		OP_LDI(24, 0x01), OP_STS_W0(24), MEM_PCICR,
		OP_LDI(24, 0xff), OP_OUT(IO_PCIFR, 24),
		/* Toggle unmasked bit 0: PCIFR must remain 0 */
		OP_LDI(24, 0x01), OP_OUT(IO_PORTB, 24),
		OP_IN(21, IO_PCIFR),
		/* Toggle masked bits 1 & 3 simultaneously: PCIFR bit 0 must set */
		OP_LDI(24, 0x0b), OP_OUT(IO_PORTB, 24),
		OP_IN(22, IO_PCIFR),

		OP_CLI, OP_SLEEP
	};

	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));

	/* Verify direct PINx read path is active (no read callback registered) */
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c != NULL)
		fail("expected PINB read callback to be NULL by default");
	if (avr->io[AVR_DATA_TO_IO(MEM_PINC)].r.c != NULL)
		fail("expected PINC read callback to be NULL by default");
	if (avr->io[AVR_DATA_TO_IO(MEM_PIND)].r.c != NULL)
		fail("expected PIND read callback to be NULL by default");

	/* Configure external pull on PORTC before running */
	avr_ioport_external_t ext_c = { .name = 'C', .mask = 0x05, .value = 0x04 };
	if (avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('C'), &ext_c) != 0)
		fail("SET_EXTERNAL('C') failed");

	run_until_stop(avr, 500);

	if (avr->data[16] != 0x0a)
		fail("r16 (PINB after PORT=0x0a) got 0x%02x expected 0x0a", avr->data[16]);
	if (avr->data[17] != 0x09)
		fail("r17 (PINB after PINB=0x03) got 0x%02x expected 0x09", avr->data[17]);
	if (avr->data[18] != 0x0d)
		fail("r18 (PINB after SBI PINB,2) got 0x%02x expected 0x0d", avr->data[18]);
	if (avr->data[19] != 0xad)
		fail("r19 (PINB with pullups) got 0x%02x expected 0xad", avr->data[19]);
	if (avr->data[20] != 0x04)
		fail("r20 (PINC after SET_EXTERNAL) got 0x%02x expected 0x04", avr->data[20]);
	if (avr->data[21] != 0x00)
		fail("r21 (PCIFR after unmasked toggle) got 0x%02x expected 0x00", avr->data[21]);
	if ((avr->data[22] & 0x01) != 0x01)
		fail("r22 (PCIFR after masked toggle) got 0x%02x expected bit0=1", avr->data[22]);

	/* Verify AVR_IOCTL_IOPORT_GETSTATE matches live register state */
	avr_ioport_state_t st;
	if (avr_ioctl(avr, AVR_IOCTL_IOPORT_GETSTATE('B'), &st) != 0)
		fail("GETSTATE('B') failed");
	if (st.port != 0x0b || st.ddr != 0x0f || st.pin != 0xab)
		fail("GETSTATE('B') mismatch: port=0x%02x ddr=0x%02x pin=0x%02x",
			 st.port, st.ddr, st.pin);

	/* Verify external pin IRQ driving still updates PINB and fires PCINT */
	avr->data[MEM_PCIFR] = 0;
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	avr_raise_irq(portb + IOPORT_IRQ_PIN6, 1);
	if ((avr->data[MEM_PINB] & (1 << 6)) == 0)
		fail("external PIN6=1 did not update avr->data[PINB]");

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 2: Lazy IOPORT_IRQ_REG_PIN hook attach/detach (including JIT
 *         invalidation), external pin hook transitions, and unfiltered
 *         REG_PORT re-raise on same-value write.
 * ------------------------------------------------------------------------- */
typedef struct {
	avr_irq_t * portb;
	int reg_pin_calls;
	int reg_port_calls;
	int pin1_count;
	uint32_t pin1_vals[8];
} hook_log_t;

static void
on_reg_pin(struct avr_irq_t * irq, uint32_t value, void * param)
{
	hook_log_t * log = (hook_log_t *)param;
	log->reg_pin_calls++;
	/* Inject bit 7 high on read to prove avr_ioport_read runs and takes effect */
	avr_raise_irq(log->portb + IOPORT_IRQ_PIN7, 1);
}

static void
on_reg_port(struct avr_irq_t * irq, uint32_t value, void * param)
{
	hook_log_t * log = (hook_log_t *)param;
	log->reg_port_calls++;
}

static void
on_pin1(struct avr_irq_t * irq, uint32_t value, void * param)
{
	hook_log_t * log = (hook_log_t *)param;
	if (log->pin1_count < 8)
		log->pin1_vals[log->pin1_count++] = value;
}

static void
test_lazy_reg_pin_and_ext_hooks(void)
{
	/*
	 * Loop reads PINB 4 times into r16 (each time OR-ing or storing),
	 * then sleeps. We run it once BEFORE hooking REG_PIN (so JIT compiles
	 * direct PINB reads), then attach REG_PIN hook, rewind PC, and run again
	 * to verify JIT invalidation + lazy avr_ioport_read activation!
	 */
	const uint16_t prog[] = {
		OP_LDI(24, 0x0f), OP_OUT(IO_DDRB, 24),
		OP_LDI(24, 0x05), OP_OUT(IO_PORTB, 24),
		/* Loop at word 4: 4 reads of PINB */
		OP_LDI(25, 4),
		OP_IN(16, IO_PINB),
		OP_DEC(25),
		OP_BRNE(-3),
		/* Write same value 0x05 to PORTB twice, then toggle bit 1 (0x07 -> 0x05) */
		OP_LDI(24, 0x05), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x05), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x07), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x05), OP_OUT(IO_PORTB, 24),
		OP_CLI, OP_SLEEP
	};

	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	hook_log_t log;
	memset(&log, 0, sizeof(log));
	log.portb = portb;

	/* Pass 1: no REG_PIN hook attached -> direct fast PINB reads */
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c != NULL)
		fail("PINB r.c should be NULL before hooking REG_PIN");
	run_until_stop(avr, 500);
	if (avr->data[16] != 0x05)
		fail("Pass 1 r16 got 0x%02x expected 0x05", avr->data[16]);

	/* Pass 2: attach REG_PIN, PIN1, and unfiltered REG_PORT hooks, then re-run */
	avr_irq_register_notify(portb + IOPORT_IRQ_REG_PIN, on_reg_pin, &log);
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c == NULL)
		fail("PINB r.c should be registered after hooking REG_PIN");

	avr_irq_register_notify(portb + IOPORT_IRQ_PIN1, on_pin1, &log);
	avr_irq_set_flags(portb + IOPORT_IRQ_REG_PORT,
			avr_irq_get_flags(portb + IOPORT_IRQ_REG_PORT) & ~IRQ_FLAG_FILTERED);
	avr_irq_register_notify(portb + IOPORT_IRQ_REG_PORT, on_reg_port, &log);

	avr->pc = 0;
	avr->state = cpu_Running;
	run_until_stop(avr, 500);

	if (log.reg_pin_calls != 4)
		fail("expected 4 REG_PIN calls after lazy attach, got %d", log.reg_pin_calls);
	if (avr->data[16] != 0x85)
		fail("Pass 2 r16 got 0x%02x expected 0x85 (injected bit 7)", avr->data[16]);
	/* 5 PORTB writes: 0x05, 0x05, 0x05, 0x07, 0x05 -> all 5 raised when unfiltered */
	if (log.reg_port_calls != 5)
		fail("expected 5 unfiltered REG_PORT calls, got %d", log.reg_port_calls);
	/* PIN1 transitioned 0->1 (0x07) and 1->0 (0x05) */
	if (log.pin1_count != 2 || log.pin1_vals[0] != 1 || log.pin1_vals[1] != 0)
		fail("unexpected PIN1 transitions: count=%d [%u, %u]",
			 log.pin1_count, log.pin1_vals[0], log.pin1_vals[1]);

	/* Unregister REG_PIN hook -> direct read path restored */
	avr_irq_unregister_notify(portb + IOPORT_IRQ_REG_PIN, on_reg_pin, &log);
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c != NULL)
		fail("PINB r.c should be NULL after unregistering REG_PIN");

	/* Also verify avr_connect_irq / avr_unconnect_irq activates & deactivates r.c */
	const char * sink_name = "<test_pin_sink";
	avr_irq_t * sink = avr_alloc_irq(&avr->irq_pool, 0, 1, &sink_name);
	avr_connect_irq(portb + IOPORT_IRQ_REG_PIN, sink);
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c == NULL)
		fail("PINB r.c should be registered after avr_connect_irq on REG_PIN");
	avr_unconnect_irq(portb + IOPORT_IRQ_REG_PIN, sink);
	if (avr->io[AVR_DATA_TO_IO(MEM_PINB)].r.c != NULL)
		fail("PINB r.c should be NULL after avr_unconnect_irq on REG_PIN");
	avr_free_irq(sink, 1);

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 3: Timer1 ICP pin hook (permanently connected)
 *   - Captures a falling edge while Timer1 is stopped (CS = 0)
 *   - Captures a falling edge once Timer1 runs
 *   - Does NOT capture when ICR1 is used as TOP (WGM14)
 *   - Captures rising edge after switching back to Normal mode with ICES1=1
 *   - Still captures after Timer1 is stopped again, and after avr_reset
 * ------------------------------------------------------------------------- */
static void
test_timer1_icp(void)
{
	const uint16_t prog[] = {
		/* Phase 1: Timer1 stopped (TCCR1B=0). Toggle PB0 0->1->0->1.
		 * Leave PB0=1! Record TIFR1 in r16 (expect ICF1: 1->0 captured). */
		OP_LDI(24, 0x01), OP_OUT(IO_DDRB, 24),
		OP_OUT(IO_PORTB, 24),
		OP_LDI(25, 0x00), OP_OUT(IO_PORTB, 25),
		OP_OUT(IO_PORTB, 24),
		OP_IN(16, IO_TIFR1),

		/* Phase 2: Clear ICF1, start Timer1 (CS10=1, Normal mode, ICES1=0
		 * falling edge). Delay a few cycles, then pull PB0 1->0.
		 * Record TIFR1 in r17 (expect ICF1=0x20) and ICR1L in r18 (>0). */
		OP_LDI(24, 0x20), OP_OUT(IO_TIFR1, 24),
		OP_LDI(24, 0x01), OP_STS_W0(24), MEM_TCCR1B,
		OP_NOP, OP_NOP, OP_NOP, OP_NOP,
		OP_LDI(24, 0x00), OP_OUT(IO_PORTB, 24),
		OP_IN(17, IO_TIFR1),
		OP_LDS_W0(18), MEM_ICR1L,

		/* Phase 3: Clear ICF1, switch to WGM14 (ICR1 as TOP: WGM11 in TCCR1A,
		 * WGM13|WGM12|CS10 = 0x19 in TCCR1B). Toggle PB0 0->1->0.
		 * Record TIFR1 in r19 (expect ICF1=0). */
		OP_LDI(24, 0x20), OP_OUT(IO_TIFR1, 24),
		OP_LDI(24, 0x00), OP_STS_W0(24), MEM_ICR1H,
		OP_LDI(24, 0xe8), OP_STS_W0(24), MEM_ICR1L,
		OP_LDI(24, 0x02), OP_STS_W0(24), MEM_TCCR1A,
		OP_LDI(24, 0x19), OP_STS_W0(24), MEM_TCCR1B,
		OP_LDI(24, 0x01), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x00), OP_OUT(IO_PORTB, 24),
		OP_IN(19, IO_TIFR1),

		/* Phase 4: Back to Normal mode with ICES1=1 (rising edge: 0x41).
		 * PB0 is currently 0; raise PB0 0->1 -> must capture!
		 * Record TIFR1 in r20 (expect ICF1=0x20). */
		OP_LDI(24, 0x00), OP_STS_W0(24), MEM_TCCR1A,
		OP_LDI(24, 0x41), OP_STS_W0(24), MEM_TCCR1B,
		OP_LDI(24, 0x01), OP_OUT(IO_PORTB, 24),
		OP_IN(20, IO_TIFR1),

		/* Phase 5: Stop Timer1 (TCCR1B=0, so ICES1=0), clear ICF1, toggle
		 * PB0 1->0->1. Record TIFR1 in r21 (expect ICF1: 1->0 captured). */
		OP_LDI(24, 0x00), OP_STS_W0(24), MEM_TCCR1B,
		OP_LDI(24, 0x20), OP_OUT(IO_TIFR1, 24),
		OP_LDI(24, 0x00), OP_OUT(IO_PORTB, 24),
		OP_LDI(24, 0x01), OP_OUT(IO_PORTB, 24),
		OP_IN(21, IO_TIFR1),

		OP_CLI, OP_SLEEP
	};

	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));
	run_until_stop(avr, 1000);

	if (!(avr->data[16] & 0x20))
		fail("Phase 1: ICF1 missed falling edge while Timer1 was stopped (TIFR1=0x%02x)",
			 avr->data[16]);
	if (!(avr->data[17] & 0x20) || avr->data[18] == 0)
		fail("Phase 2: ICF1 failed to capture falling edge (TIFR1=0x%02x ICR1L=%u)",
			 avr->data[17], avr->data[18]);
	if (avr->data[19] & 0x20)
		fail("Phase 3: ICF1 fired in ICR-as-TOP WGM14 mode (TIFR1=0x%02x)", avr->data[19]);
	if (!(avr->data[20] & 0x20))
		fail("Phase 4: ICF1 failed to capture rising edge after leaving WGM14 (TIFR1=0x%02x)",
			 avr->data[20]);
	if (!(avr->data[21] & 0x20))
		fail("Phase 5: ICF1 missed falling edge after Timer1 was stopped (TIFR1=0x%02x)",
			 avr->data[21]);

	/* ICP stays connected across avr_reset, even if Timer1 was running */
	avr->io[AVR_DATA_TO_IO(MEM_TCCR1B)].w.c(avr, MEM_TCCR1B, 0x01,
			avr->io[AVR_DATA_TO_IO(MEM_TCCR1B)].w.param);
	avr_reset(avr);
	avr_reset(avr);
	avr->data[MEM_DDRB] = 1;
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	avr_raise_irq(portb + IOPORT_IRQ_PIN0, 1);
	avr_raise_irq(portb + IOPORT_IRQ_PIN0, 0);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("ICF1 missed falling edge after avr_reset with Timer1 stopped");

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 4: EXTINT lazy hooks and level-triggered polling
 *   - At reset (ISC=0, EIMSK=0): PD2/PD3 toggles do NOT set EIFR
 *   - Edge modes (ISC=1,2,3) latch EIFR even when EIMSK=0 (with level sync)
 *   - Level mode (ISC=0, EIMSK=1, S_I=1) fires and re-triggers while low,
 *     and stops cleanly once ISR clears EIMSK
 * ------------------------------------------------------------------------- */
static void
test_extint_lazy_and_level_trig(void)
{
	/*
	 * Vector table on ATmega328P (4 bytes = 2 words per vector):
	 *   word 0..1: RESET -> rjmp main (word 4)
	 *   word 2..3: INT0_vect -> rjmp int0_isr
	 */
	uint16_t prog[128];
	int pc = 0;
	for (int i = 0; i < 128; i++)
		prog[i] = OP_NOP;

	/* Vector 0 (word 0): RJMP to main (word 4) */
	prog[0] = OP_RJMP(3);
	/* Vector 1 (word 2 = byte 0x0004 = INT0_vect): RJMP to int0_isr (filled below) */
	int vec_int0_word = 2;

	pc = 4;
	/* Phase 1: Reset state (EICRA=0, EIMSK=0). Toggle PD2 & PD3 high then low.
	 * Record EIFR in r16 (expect 0x00!). */
	prog[pc++] = OP_LDI(24, 0x0c);
	prog[pc++] = OP_OUT(IO_DDRD, 24);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_IN(16, IO_EIFR);

	/* Phase 2: Set PD2 HIGH first while disconnected, then set EICRA=2 (falling edge)
	 * with EIMSK=0. Pull PD2 low -> EIFR bit 0 MUST latch! Record in r17. */
	prog[pc++] = OP_LDI(24, 0x04);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_LDI(24, 0x02);
	prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_EICRA;
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_IN(17, IO_EIFR);

	/* Phase 3: Rising edge (EICRA=3, EIMSK=0). Clear EIFR, raise PD2 -> r18 bit0=1.
	 * Note: simavr's extint installs no write-1-to-clear handler on EIFR, so
	 * "OUT EIFR, 0" just stores 0 and clears the latched flags (on real
	 * hardware a flag is cleared by writing 1 to it). */
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_EIFR, 24);
	prog[pc++] = OP_LDI(24, 0x03);
	prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_EICRA;
	prog[pc++] = OP_LDI(24, 0x04);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_IN(18, IO_EIFR);

	/* Phase 4: Toggle edge (EICRA=1, EIMSK=0). Clear EIFR, lower PD2 -> r19 bit0=1 */
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_EIFR, 24);
	prog[pc++] = OP_LDI(24, 0x01);
	prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_EICRA;
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_PORTD, 24);
	prog[pc++] = OP_IN(19, IO_EIFR);

	/* Phase 5: Low-level mode (EICRA=0, EIMSK=1) with PD2 held low and S_I=1.
	 * ISR increments r20 and clears EIMSK once r20 == 3. */
	prog[pc++] = OP_LDI(20, 0x00);
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_EIFR, 24);
	prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_EICRA;
	prog[pc++] = OP_LDI(24, 0x01);
	prog[pc++] = OP_OUT(IO_EIMSK, 24);
	prog[pc++] = OP_SEI;
	/* Spin until ISR clears EIMSK (runs ~20 cycles) */
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_NOP;
	prog[pc++] = OP_CLI;
	prog[pc++] = OP_SLEEP;

	/* INT0 ISR */
	int isr_word = pc;
	prog[vec_int0_word] = OP_RJMP(isr_word - vec_int0_word - 1);
	prog[pc++] = OP_INC(20);
	prog[pc++] = OP_CPI(20, 3);
	prog[pc++] = OP_BRNE(2);
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_EIMSK, 24);
	prog[pc++] = OP_RETI;

	avr_t * avr = make_m328p(prog, (size_t)pc);
	run_until_stop(avr, 1000);

	if (avr->data[16] != 0x00)
		fail("Phase 1: EIFR polluted at reset with ISC=0, EIMSK=0 (EIFR=0x%02x)", avr->data[16]);
	if ((avr->data[17] & 0x01) != 0x01)
		fail("Phase 2: falling edge did not latch EIFR with EIMSK=0 (EIFR=0x%02x)", avr->data[17]);
	if ((avr->data[18] & 0x01) != 0x01)
		fail("Phase 3: rising edge did not latch EIFR with EIMSK=0 (EIFR=0x%02x)", avr->data[18]);
	if ((avr->data[19] & 0x01) != 0x01)
		fail("Phase 4: toggle edge did not latch EIFR with EIMSK=0 (EIFR=0x%02x)", avr->data[19]);
	if (avr->data[20] != 3)
		fail("Phase 5: low-level INT0 expected 3 triggers, got %u", avr->data[20]);
	if (avr->data[MEM_EIMSK] != 0)
		fail("Phase 5: EIMSK should be 0 after 3rd ISR, got 0x%02x", avr->data[MEM_EIMSK]);

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 5: SET_EXTERNAL syncs pin IRQ values
 *   - A pull-up set via SET_EXTERNAL followed by avr_raise_irq(pin, 0) must
 *     pull the pin low (not dropped by IRQ_FLAG_FILTERED)
 *   - An INT0 already connected in falling-edge mode sees the pull-up and
 *     then the falling edge
 * ------------------------------------------------------------------------- */
static void
test_set_external_sync(void)
{
	const uint16_t prog[] = { OP_CLI, OP_SLEEP };
	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));
	avr_irq_t * portc = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('C'), 0);
	avr_irq_t * portd = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 0);

	avr_ioport_external_t ext_c = { .name = 'C', .mask = 0x01, .value = 0x01 };
	if (avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('C'), &ext_c) != 0)
		fail("SET_EXTERNAL('C') failed");
	if (!(avr->data[MEM_PINC] & 0x01) || portc[IOPORT_IRQ_PIN0].value != 1)
		fail("SET_EXTERNAL pull-up: PINC=0x%02x PC0 irq value=%u, expected 1/1",
			 avr->data[MEM_PINC], portc[IOPORT_IRQ_PIN0].value);
	avr_raise_irq(portc + IOPORT_IRQ_PIN0, 0);
	if (avr->data[MEM_PINC] & 0x01)
		fail("avr_raise_irq(PC0, 0) after SET_EXTERNAL pull-up was dropped (PINC=0x%02x)",
			 avr->data[MEM_PINC]);

	/* INT0 (PD2) connected in falling-edge mode before the pull-up */
	io_write(avr, MEM_EICRA, 0x02);
	avr->data[MEM_EIFR] = 0;
	avr_ioport_external_t ext_d = { .name = 'D', .mask = 0x04, .value = 0x04 };
	if (avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('D'), &ext_d) != 0)
		fail("SET_EXTERNAL('D') failed");
	if (avr->data[MEM_EIFR] & 0x01)
		fail("rising pull-up latched falling-edge INT0 (EIFR=0x%02x)", avr->data[MEM_EIFR]);
	avr_raise_irq(portd + IOPORT_IRQ_PIN2, 0);
	if (!(avr->data[MEM_EIFR] & 0x01))
		fail("falling edge after SET_EXTERNAL pull-up did not latch INT0 (EIFR=0x%02x)",
			 avr->data[MEM_EIFR]);

	/* avr_reset keeps the external pull: PD2 IRQ value must be re-synced so a
	 * newly connected INT0 is seeded high and sees the falling edge. */
	avr_reset(avr);
	if (portd[IOPORT_IRQ_PIN2].value != 1 || !(avr->data[MEM_PIND] & 0x04))
		fail("after avr_reset PD2 irq value=%u PIND=0x%02x, expected 1 / bit2 set",
			 portd[IOPORT_IRQ_PIN2].value, avr->data[MEM_PIND]);
	io_write(avr, MEM_EICRA, 0x02);
	avr->data[MEM_EIFR] = 0;
	avr_raise_irq(portd + IOPORT_IRQ_PIN2, 0);
	if (!(avr->data[MEM_EIFR] & 0x01))
		fail("falling edge after avr_reset with pull-up did not latch INT0 (EIFR=0x%02x)",
			 avr->data[MEM_EIFR]);

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 6: AVR_IOPORT_OUTPUT | 0 (0x100) is logic low for extint and timer
 *   - when seeding a newly connected INT0 from the pin IRQ
 *   - when delivered as a raw IRQ value to the INT0 / ICP1 notify callbacks
 * ------------------------------------------------------------------------- */
static void
test_output_flag_is_low(void)
{
	const uint16_t prog[] = { OP_CLI, OP_SLEEP };
	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	avr_irq_t * portd = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 0);

	/* --- extint, INT0 on PD2 --- */
	io_write(avr, MEM_DDRD, 0x04);
	io_write(avr, MEM_PORTD, 0x00);
	avr_raise_irq(portd + IOPORT_IRQ_PIN2, AVR_IOPORT_OUTPUT | 0);
	if (portd[IOPORT_IRQ_PIN2].value != (AVR_IOPORT_OUTPUT | 0))
		fail("PD2 irq value 0x%x, expected 0x%x",
			 portd[IOPORT_IRQ_PIN2].value, AVR_IOPORT_OUTPUT | 0);
	/* Connect in rising-edge mode: seed must read 0x100 as low */
	io_write(avr, MEM_EICRA, 0x03);
	avr->data[MEM_EIFR] = 0;
	io_write(avr, MEM_PORTD, 0x04);
	if (!(avr->data[MEM_EIFR] & 0x01))
		fail("INT0 missed rising edge after 0x100 seed (EIFR=0x%02x)", avr->data[MEM_EIFR]);
	/* Notify: 0 -> 0x100 is not a rising edge, 0x100 -> 1 is */
	io_write(avr, MEM_PORTD, 0x00);
	avr->data[MEM_EIFR] = 0;
	avr_raise_irq(portd + IOPORT_IRQ_PIN2, AVR_IOPORT_OUTPUT | 0);
	if (avr->data[MEM_EIFR] & 0x01)
		fail("INT0 treated 0 -> 0x100 as a rising edge (EIFR=0x%02x)", avr->data[MEM_EIFR]);
	io_write(avr, MEM_PORTD, 0x04);
	if (!(avr->data[MEM_EIFR] & 0x01))
		fail("INT0 missed 0x100 -> 1 rising edge (EIFR=0x%02x)", avr->data[MEM_EIFR]);

	/* --- timer1 ICP on PB0 --- */
	io_write(avr, MEM_DDRB, 0x01);
	io_write(avr, MEM_PORTB, 0x00);
	avr_raise_irq(portb + IOPORT_IRQ_PIN0, AVR_IOPORT_OUTPUT | 0);
	/* Rising-edge capture: ICP1 holds 0x100, which must read as low */
	io_write(avr, MEM_TCCR1B, 0x41);
	io_write(avr, MEM_PORTB, 0x01);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("ICP1 missed rising edge after 0x100 seed (TIFR1=0x%02x)", avr->data[MEM_TIFR1]);
	/* 1 -> 0x100 is low; 0x100 -> 1 is a rising edge */
	io_write(avr, MEM_TIFR1, 0x20);
	avr_raise_irq(portb + IOPORT_IRQ_PIN0, AVR_IOPORT_OUTPUT | 0);
	if (avr->data[MEM_TIFR1] & 0x20)
		fail("ICP1 captured on 1 -> 0x100 with ICES1=1 (TIFR1=0x%02x)", avr->data[MEM_TIFR1]);
	io_write(avr, MEM_PORTB, 0x01);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("ICP1 missed 0x100 -> 1 rising edge (TIFR1=0x%02x)", avr->data[MEM_TIFR1]);

	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 7: EXTINT level mode corner cases
 *   - strict_lvl_trig == 0: pin goes low while S_I == 0, then SEI -> fires once
 *   - EIFR latched in edge mode is cleared when switching to level mode, so
 *     level triggering is not wedged by the stale flag
 * ------------------------------------------------------------------------- */
static avr_t *
make_int0_prog(uint16_t * prog, int * pc_io, const uint16_t * body, int nbody)
{
	int pc = 0;
	for (int i = 0; i < 128; i++)
		prog[i] = OP_NOP;
	prog[0] = OP_RJMP(3);		/* RESET -> word 4 */
	pc = 4;
	for (int i = 0; i < nbody; i++)
		prog[pc++] = body[i];
	/* INT0 ISR: r20++, EIMSK = 0, RETI */
	prog[2] = OP_RJMP(pc - 2 - 1);
	prog[pc++] = OP_INC(20);
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_EIMSK, 24);
	prog[pc++] = OP_RETI;
	*pc_io = pc;
	return make_m328p(prog, (size_t)pc);
}

static void
test_extint_level_corner_cases(void)
{
	uint16_t prog[128];
	int pc;

	/* Part A: non-strict level trigger with S_I == 0 */
	const uint16_t body_a[] = {
		OP_LDI(20, 0x00),
		OP_LDI(24, 0x04), OP_OUT(IO_DDRD, 24), OP_OUT(IO_PORTD, 24),
		OP_LDI(24, 0x00), OP_STS_W0(24), MEM_EICRA,
		OP_LDI(24, 0x01), OP_OUT(IO_EIMSK, 24),
		OP_LDI(24, 0x00), OP_OUT(IO_PORTD, 24),	/* PD2 low, S_I == 0 */
		OP_NOP, OP_NOP, OP_NOP,
		OP_SEI,
		OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP,
		OP_CLI, OP_SLEEP
	};
	avr_t * avr = make_int0_prog(prog, &pc, body_a, sizeof(body_a) / sizeof(body_a[0]));
	avr_extint_set_strict_lvl_trig(avr, 0, 0);
	if (avr_extint_is_strict_lvl_trig(avr, 0) != 0)
		fail("failed to disable strict level trigger on INT0");
	run_until_stop(avr, 1000);
	if (avr->data[20] != 1)
		fail("Part A: non-strict low level with S_I=0 then SEI expected 1 ISR, got %u",
			 avr->data[20]);
	avr_terminate(avr);

	/* Part B: stale edge-mode EIFR, then level mode */
	const uint16_t body_b[] = {
		OP_LDI(20, 0x00),
		OP_LDI(24, 0x04), OP_OUT(IO_DDRD, 24), OP_OUT(IO_PORTD, 24),
		OP_LDI(24, 0x02), OP_STS_W0(24), MEM_EICRA,	/* falling edge, EIMSK=0 */
		OP_LDI(24, 0x00), OP_OUT(IO_PORTD, 24),		/* latch EIFR bit 0 */
		OP_IN(17, IO_EIFR),
		OP_LDI(24, 0x00), OP_STS_W0(24), MEM_EICRA,	/* level mode */
		OP_IN(18, IO_EIFR),
		OP_LDI(24, 0x01), OP_OUT(IO_EIMSK, 24),
		OP_SEI,
		OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP,
		OP_CLI, OP_SLEEP
	};
	avr = make_int0_prog(prog, &pc, body_b, sizeof(body_b) / sizeof(body_b[0]));
	run_until_stop(avr, 1000);
	if (!(avr->data[17] & 0x01))
		fail("Part B: falling edge did not latch EIFR (r17=0x%02x)", avr->data[17]);
	if (avr->data[18] & 0x01)
		fail("Part B: EIFR not cleared when entering level mode (r18=0x%02x)", avr->data[18]);
	if (avr->data[20] != 1)
		fail("Part B: level INT0 wedged by stale EIFR, expected 1 ISR, got %u", avr->data[20]);
	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 8: Timer1 ICP while stopped (CS = 0)
 *   - ICIE1 = 1: the first falling edge raises TIMER1_CAPT and runs the ISR
 *   - ICIE1 = 0: the first edge latches ICF1 and ICR1 = captured TCNT1, also
 *     after a software TCNT1 write; with ICF1 already set an edge still
 *     overwrites ICR1 when it differs, and listeners on the vector's pending
 *     IRQ still see every capture (the stopped-timer short-circuit is exact)
 *   - A direct driver of TIMER_IRQ_IN_ICP (and avr_acomp ACIC) is captured,
 *     and starting/stopping Timer1 does not clobber the ICP IRQ value
 * ------------------------------------------------------------------------- */
#define MEM_TCNT1L 0x84
#define MEM_TCNT1H 0x85
#define MEM_ACSR   0x50

static int capt_pending_raises;

static void
on_capt_pending(struct avr_irq_t * irq, uint32_t value, void * param)
{
	if (value)
		capt_pending_raises++;
}

static uint16_t
read_tcnt1(avr_t * avr)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(MEM_TCNT1L);
	uint8_t lo = avr->io[a].r.c ?
			avr->io[a].r.c(avr, MEM_TCNT1L, avr->io[a].r.param) : avr->data[MEM_TCNT1L];
	return lo | (avr->data[MEM_TCNT1H] << 8);
}

static uint16_t
icr1(avr_t * avr)
{
	return avr->data[MEM_ICR1L] | (avr->data[MEM_ICR1H] << 8);
}

static void
test_timer1_icp_stopped(void)
{
	/* Part A: ICIE1 = 1, CS = 0 -> ISR runs once */
	uint16_t prog[128];
	for (int i = 0; i < 128; i++)
		prog[i] = OP_NOP;
	int pc = 64;
	prog[0] = OP_RJMP(pc - 0 - 1);				/* RESET -> main */
	prog[pc++] = OP_LDI(20, 0x00);
	prog[pc++] = OP_LDI(24, 0x01);
	prog[pc++] = OP_OUT(IO_DDRB, 24);
	prog[pc++] = OP_OUT(IO_PORTB, 24);
	prog[pc++] = OP_LDI(24, 0x20);
	prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_TIMSK1;
	prog[pc++] = OP_SEI;
	prog[pc++] = OP_LDI(24, 0x00);
	prog[pc++] = OP_OUT(IO_PORTB, 24);			/* falling edge */
	for (int i = 0; i < 6; i++)
		prog[pc++] = OP_NOP;
	prog[pc++] = OP_CLI;
	prog[pc++] = OP_SLEEP;
	int isr = pc;
	prog[20] = OP_RJMP(isr - 20 - 1);			/* TIMER1_CAPT_vect (10) */
	prog[pc++] = OP_INC(20);
	prog[pc++] = OP_RETI;

	avr_t * avr = make_m328p(prog, (size_t)pc);
	run_until_stop(avr, 1000);
	if (avr->data[20] != 1)
		fail("ICIE1=1, CS=0: expected 1 TIMER1_CAPT ISR, got %u", avr->data[20]);
	if (avr->data[MEM_TIFR1] & 0x20)
		fail("ICF1 not cleared by TIMER1_CAPT ISR (TIFR1=0x%02x)", avr->data[MEM_TIFR1]);
	avr_terminate(avr);

	/* Part B: ICIE1 = 0, CS = 0 */
	/* RJMP .-2 with I clear would end the simulation */
	const uint16_t idle[] = { OP_SEI, OP_RJMP(-1) };
	avr = make_m328p(idle, sizeof(idle) / sizeof(idle[0]));
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	avr_irq_t * t1 = avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ('1'), 0);
	io_write(avr, MEM_DDRB, 0x01);
	io_write(avr, MEM_PORTB, 0x01);
	io_write(avr, MEM_TCNT1H, 0x12);
	io_write(avr, MEM_TCNT1L, 0x34);		/* software TCNT1 write while stopped */
	avr->data[MEM_ICR1L] = 0x55;
	avr->data[MEM_ICR1H] = 0xaa;
	io_write(avr, MEM_PORTB, 0x00);
	uint16_t tcnt = read_tcnt1(avr);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("CS=0: first falling edge did not latch ICF1 (TIFR1=0x%02x)",
			 avr->data[MEM_TIFR1]);
	if (icr1(avr) != tcnt)
		fail("CS=0: ICR1=0x%04x after capture, expected TCNT1=0x%04x", icr1(avr), tcnt);

	/* ICF1 still set; ICR1 changed by software: next edge overwrites it */
	avr->data[MEM_ICR1L] = 0x55;
	avr->data[MEM_ICR1H] = 0xaa;
	io_write(avr, MEM_PORTB, 0x01);
	io_write(avr, MEM_PORTB, 0x00);
	if (icr1(avr) != tcnt)
		fail("CS=0, ICF1 set: ICR1=0x%04x not re-captured, expected 0x%04x",
			 icr1(avr), tcnt);

	/* Listeners on the pending IRQ see every capture, as before */
	avr_irq_t * pend = avr_get_interrupt_irq(avr, 10) + AVR_INT_IRQ_PENDING;
	avr_irq_register_notify(pend, on_capt_pending, NULL);
	capt_pending_raises = 0;
	for (int i = 0; i < 3; i++) {
		io_write(avr, MEM_PORTB, 0x01);
		io_write(avr, MEM_PORTB, 0x00);
	}
	if (capt_pending_raises != 3)
		fail("CS=0, ICF1 set: expected 3 pending raises, got %d", capt_pending_raises);
	avr_irq_unregister_notify(pend, on_capt_pending, NULL);

	/* Part C: direct TIMER_IRQ_IN_ICP driver; PB0 held high */
	io_write(avr, MEM_PORTB, 0x01);
	io_write(avr, MEM_TIFR1, 0x20);
	avr_raise_irq(t1 + TIMER_IRQ_IN_ICP, 0);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("direct TIMER_IRQ_IN_ICP falling edge not captured (TIFR1=0x%02x)",
			 avr->data[MEM_TIFR1]);
	io_write(avr, MEM_TIFR1, 0x20);
	io_write(avr, MEM_TCCR1B, 0x01);
	io_write(avr, MEM_TCCR1B, 0x00);
	io_write(avr, MEM_TCCR1B, 0x01);
	if (t1[TIMER_IRQ_IN_ICP].value != 0)
		fail("Timer1 start/stop clobbered driven TIMER_IRQ_IN_ICP (value=%u)",
			 t1[TIMER_IRQ_IN_ICP].value);
	avr_raise_irq(t1 + TIMER_IRQ_IN_ICP, 0);
	if (avr->data[MEM_TIFR1] & 0x20)
		fail("spurious ICP1 capture without an edge (TIFR1=0x%02x)", avr->data[MEM_TIFR1]);
	avr_raise_irq(t1 + TIMER_IRQ_IN_ICP, 1);
	avr_raise_irq(t1 + TIMER_IRQ_IN_ICP, 0);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("direct TIMER_IRQ_IN_ICP edge lost after start/stop (TIFR1=0x%02x)",
			 avr->data[MEM_TIFR1]);

	/* avr_acomp output via ACIC, Timer1 stopped */
	io_write(avr, MEM_TCCR1B, 0x00);
	avr_irq_t * ac = avr_io_getirq(avr, AVR_IOCTL_ACOMP_GETIRQ, 0);
	if (!ac)
		fail("no ACOMP IRQs");
	io_write(avr, MEM_ACSR, 0x04);			/* ACIC */
	avr_raise_irq(ac + ACOMP_IRQ_AIN1, 1000);
	avr_raise_irq(ac + ACOMP_IRQ_AIN0, 2000);
	for (int i = 0; i < 20; i++)
		avr_run(avr);
	if (!(t1[TIMER_IRQ_IN_ICP].value & 0xff))
		fail("ACIC: comparator high did not reach TIMER_IRQ_IN_ICP");
	io_write(avr, MEM_TIFR1, 0x20);
	avr_raise_irq(ac + ACOMP_IRQ_AIN0, 500);
	for (int i = 0; i < 20; i++)
		avr_run(avr);
	if (!(avr->data[MEM_TIFR1] & 0x20))
		fail("ACIC: comparator falling edge not captured (TIFR1=0x%02x)",
			 avr->data[MEM_TIFR1]);
	(void)portb;
	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 9: AVR_IOPORT_OUTPUT raise on an output pin keeps PINx in sync
 * ------------------------------------------------------------------------- */
static void
test_output_raise_pin_readback(void)
{
	const uint16_t prog[] = { OP_IN(16, IO_PINB), OP_CLI, OP_SLEEP };
	avr_t * avr = make_m328p(prog, sizeof(prog) / sizeof(prog[0]));
	avr_irq_t * portb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);

	io_write(avr, MEM_DDRB, 0x02);
	avr_raise_irq(portb + IOPORT_IRQ_PIN1, 1 | AVR_IOPORT_OUTPUT);
	run_until_stop(avr, 100);
	if (avr->data[16] != 0x02 || avr->data[MEM_PORTB] != 0x02)
		fail("PB1 OUTPUT|1: IN PINB=0x%02x PORTB=0x%02x, expected 0x02/0x02",
			 avr->data[16], avr->data[MEM_PORTB]);

	avr_raise_irq(portb + IOPORT_IRQ_PIN1, 0 | AVR_IOPORT_OUTPUT);
	avr->pc = 0;
	avr->state = cpu_Running;
	run_until_stop(avr, 100);
	if (avr->data[16] != 0x00 || avr->data[MEM_PORTB] != 0x00)
		fail("PB1 OUTPUT|0: IN PINB=0x%02x PORTB=0x%02x, expected 0x00/0x00",
			 avr->data[16], avr->data[MEM_PORTB]);
	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 10: Timer1 CTC toggling OC1A (PB1): firmware reads PORTB, PINB, PORTB
 *          in a loop and counts samples where PINB.1 != PORTB.1 (skipping
 *          samples where PORTB changed mid-read), and OC1A toggles seen.
 * ------------------------------------------------------------------------- */
#define OP_ANDI(r, k)   (uint16_t)(0x7000 | (((k) & 0xf0) << 4) | (((r) & 0x0f) << 4) | ((k) & 0x0f))
#define OP_CP(d, r)     (uint16_t)(0x1400 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_MOV(d, r)    (uint16_t)(0x2c00 | (((r) & 0x10) << 5) | (((d) & 0x1f) << 4) | ((r) & 0x0f))
#define OP_BREQ(o)      (uint16_t)(0xf001 | (((o) & 0x7f) << 3))
#define MEM_OCR1AL 0x88
#define MEM_OCR1AH 0x89

static void
test_oc1a_pin_coherence(void)
{
	uint16_t prog[64];
	int pc = 0;
	prog[pc++] = OP_LDI(24, 0x02); prog[pc++] = OP_OUT(IO_DDRB, 24);
	prog[pc++] = OP_LDI(24, 0x00); prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_OCR1AH;
	prog[pc++] = OP_LDI(24, 50);   prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_OCR1AL;
	prog[pc++] = OP_LDI(24, 0x40); prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_TCCR1A;	/* COM1A0 */
	prog[pc++] = OP_LDI(24, 0x09); prog[pc++] = OP_STS_W0(24); prog[pc++] = MEM_TCCR1B;	/* CTC, CS10 */
	prog[pc++] = OP_LDI(19, 0);		/* last PORTB.1 */
	prog[pc++] = OP_LDI(20, 0);		/* mismatches */
	prog[pc++] = OP_LDI(21, 0);		/* toggles */
	prog[pc++] = OP_LDI(22, 0);
	prog[pc++] = OP_LDI(23, 2);
	int loop = pc;
	prog[pc++] = OP_IN(16, IO_PORTB);
	prog[pc++] = OP_IN(17, IO_PINB);
	prog[pc++] = OP_IN(18, IO_PORTB);
	prog[pc++] = OP_CP(16, 18);
	prog[pc] = OP_BRNE(loop - pc - 1); pc++;
	prog[pc++] = OP_ANDI(16, 0x02);
	prog[pc++] = OP_ANDI(17, 0x02);
	prog[pc++] = OP_CP(16, 17);
	prog[pc++] = OP_BREQ(1);
	prog[pc++] = OP_INC(20);
	prog[pc++] = OP_CP(16, 19);
	prog[pc++] = OP_BREQ(2);
	prog[pc++] = OP_INC(21);
	prog[pc++] = OP_MOV(19, 16);
	prog[pc++] = OP_DEC(22);
	prog[pc] = OP_BRNE(loop - pc - 1); pc++;
	prog[pc++] = OP_DEC(23);
	prog[pc] = OP_BRNE(loop - pc - 1); pc++;
	prog[pc++] = OP_CLI;
	prog[pc++] = OP_SLEEP;

	avr_t * avr = make_m328p(prog, (size_t)pc);
	run_until_stop(avr, 200000);
	if (avr->data[21] < 50)
		fail("OC1A: only %u toggles observed", avr->data[21]);
	if (avr->data[20] != 0)
		fail("OC1A: PINB.1 != PORTB.1 in %u samples (%u toggles)",
			 avr->data[20], avr->data[21]);
	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 11: every core initialises, resets and terminates with the per-avr
 *         watcher list
 * ------------------------------------------------------------------------- */
extern avr_kind_t * avr_kind[];

static void
test_all_cores_watchers(void)
{
	for (int i = 0; avr_kind[i]; i++) {
		const char * name = avr_kind[i]->names[0];
		avr_t * avr = avr_make_mcu_by_name(name);
		if (!avr)
			fail("failed to create %s", name);
		avr->log = LOG_NONE;
		avr_init(avr);
		avr_reset(avr);
		avr_terminate(avr);
		if (avr->irq_watchers)
			fail("%s: IRQ watchers left after avr_terminate", name);
		free(avr);
	}
}

/* -------------------------------------------------------------------------
 * Test 12: a hook on PB0 re-enters the port update during an external raise
 *          (it drives PB1 with AVR_IOPORT_OUTPUT, like a timer OCnx output),
 *          before that raise stores the new PB0 value. Later PORTB writes must
 *          still see the real PB0 IRQ value. Expected values come from the
 *          original per-pin raise loop, for each PB0 NOT/FILTERED combination,
 *          and with a hook that unregisters itself during the raise.
 * ------------------------------------------------------------------------- */
static avr_t * reent_avr;
static avr_irq_t * reent_pb;
static int reent_count;
static uint32_t reent_last;
static int reent_detach;

static void
reent_pb0_hook(struct avr_irq_t * irq, uint32_t value, void * param)
{
	reent_count++;
	reent_last = value;
	avr_raise_irq(reent_pb + IOPORT_IRQ_PIN1,
			AVR_IOPORT_OUTPUT | !(reent_avr->data[MEM_PORTB] & 0x02));
}

static void
reent_pcint_hook(struct avr_irq_t * irq, uint32_t value, void * param)
{
	if (value)
		io_write(reent_avr, MEM_PORTB, reent_avr->data[MEM_PORTB] ^ 0x02);
}

typedef struct reent_step_t {
	uint32_t pb0, pb1;
	uint8_t portb;
	int count;
	uint32_t last;
} reent_step_t;

static void
run_reentrant_pin_hook(uint8_t flags, int detach, const reent_step_t * exp)
{
	static const char * const names[] = {
		"ext PB0=0", "toggle PB1", "toggle PB1", "ext PB0=1", "ext PB0=0", "toggle PB1" };
	const uint16_t idle[] = { OP_SEI, OP_RJMP(-1) };
	avr_t * avr = make_m328p(idle, sizeof(idle) / sizeof(idle[0]));
	avr_irq_t * pb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	reent_avr = avr;
	reent_pb = pb;
	reent_count = 0;
	reent_last = 0;
	reent_detach = detach;

	avr_irq_set_flags(pb + IOPORT_IRQ_PIN0,
			(pb[IOPORT_IRQ_PIN0].flags & ~(IRQ_FLAG_NOT | IRQ_FLAG_FILTERED)) | flags);
	io_write(avr, MEM_DDRB, 0x02);		/* PB1 output, PB0 input */
	io_write(avr, MEM_PORTB, 0x01);		/* PB0 internal pull-up */
	avr_irq_register_notify(pb + IOPORT_IRQ_PIN0, reent_pb0_hook, NULL);

	for (int s = 0; s < 6; s++) {
		switch (s) {
			case 0: case 4: avr_raise_irq(pb + IOPORT_IRQ_PIN0, 0); break;
			case 3: avr_raise_irq(pb + IOPORT_IRQ_PIN0, 1); break;
			default:
				io_write(avr, MEM_PORTB, avr->data[MEM_PORTB] ^ 0x02);
				break;
		}
		if (s == 0 && reent_detach)
			avr_irq_unregister_notify(pb + IOPORT_IRQ_PIN0, reent_pb0_hook, NULL);
		uint8_t portb = avr->data[MEM_PORTB];
		if (pb[0].value != exp[s].pb0 || pb[1].value != exp[s].pb1 ||
				portb != exp[s].portb || reent_count != exp[s].count ||
				reent_last != exp[s].last)
			fail("flags=%x detach=%d step %d (%s): PB0=%x PB1=%x PORTB=%02x "
				 "hook=%d/%x, expected PB0=%x PB1=%x PORTB=%02x hook=%d/%x",
				 flags, detach, s, names[s], pb[0].value, pb[1].value, portb,
				 reent_count, reent_last, exp[s].pb0, exp[s].pb1,
				 exp[s].portb, exp[s].count, exp[s].last);
		/* PINB follows PORTB on outputs and the PB0 IRQ on the input. The
		 * re-entrant update re-drives PB0 when it is NOT or unfiltered, so
		 * only check the default FILTERED pin. */
		if (flags == IRQ_FLAG_FILTERED) {
			uint8_t pinb = (uint8_t)((portb & 0x02) | (pb[0].value & 1));
			if (avr->data[MEM_PINB] != pinb)
				fail("flags=%x detach=%d step %d (%s): PINB=%02x, expected %02x",
					 flags, detach, s, names[s], avr->data[MEM_PINB], pinb);
		}
	}
	avr_terminate(avr);
}

static void
test_reentrant_pin_hook(void)
{
	static const reent_step_t filtered[6] = {
		{ 0, 0x101, 0x03, 1, 0 }, { 1, 0, 0x01, 2, 1 }, { 1, 1, 0x03, 2, 1 },
		{ 1, 1, 0x03, 2, 1 }, { 0, 0x100, 0x01, 3, 0 }, { 1, 1, 0x03, 4, 1 } };
	static const reent_step_t filtered_not[6] = {
		{ 1, 0x101, 0x03, 1, 1 }, { 0, 0, 0x01, 2, 0 }, { 0, 1, 0x03, 2, 0 },
		{ 0, 1, 0x03, 2, 0 }, { 1, 0x100, 0x01, 3, 1 }, { 0, 1, 0x03, 4, 0 } };
	static const reent_step_t unfiltered[6] = {
		{ 0, 0x101, 0x03, 1, 0 }, { 1, 0, 0x01, 2, 1 }, { 1, 0, 0x01, 3, 1 },
		{ 1, 0x101, 0x03, 4, 1 }, { 0, 0x100, 0x01, 5, 0 }, { 1, 1, 0x03, 6, 1 } };
	static const reent_step_t unfiltered_not[6] = {
		{ 1, 0x101, 0x03, 1, 1 }, { 0, 0, 0x01, 2, 0 }, { 0, 0, 0x01, 3, 0 },
		{ 0, 0x101, 0x03, 4, 0 }, { 1, 0x100, 0x01, 5, 1 }, { 0, 1, 0x03, 6, 0 } };
	static const reent_step_t detached[6] = {
		{ 0, 0x101, 0x03, 1, 0 }, { 1, 0, 0x01, 1, 0 }, { 1, 1, 0x03, 1, 0 },
		{ 1, 1, 0x03, 1, 0 }, { 0, 1, 0x03, 1, 0 }, { 1, 0, 0x01, 1, 0 } };

	run_reentrant_pin_hook(IRQ_FLAG_FILTERED, 0, filtered);
	run_reentrant_pin_hook(IRQ_FLAG_FILTERED | IRQ_FLAG_NOT, 0, filtered_not);
	run_reentrant_pin_hook(0, 0, unfiltered);
	run_reentrant_pin_hook(IRQ_FLAG_NOT, 0, unfiltered_not);
	run_reentrant_pin_hook(IRQ_FLAG_FILTERED, 1, detached);

	/* Re-entry via the PCINT0 vector IRQ with NO external pin hook on PB4:
	 * avr_raise_irq(PB4, 0) triggers PCINT0, whose hook writes PORTB before
	 * the outer raise stores PB4=0. A subsequent PORTB toggle must still
	 * see PB4==0 and re-drive the pull-up to 1. */
	{
		const uint16_t idle[] = { OP_SEI, OP_RJMP(-1) };
		avr_t * avr = make_m328p(idle, sizeof(idle) / sizeof(idle[0]));
		avr_irq_t * pb = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
		avr_irq_t * pcint_irq = avr_get_interrupt_irq(avr, 3); /* PCINT0_vect */
		reent_avr = avr;
		io_write(avr, MEM_DDRB, 0x0a);		/* PB1, PB3 output; PB4 input */
		io_write(avr, MEM_PORTB, 0x10);		/* PB4 pull-up */
		io_write(avr, 0x6b /* PCMSK0 */, 0x10);
		avr_irq_register_notify(pcint_irq + AVR_INT_IRQ_PENDING,
				reent_pcint_hook, NULL);

		avr_raise_irq(pb + IOPORT_IRQ_PIN4, 0);
		io_write(avr, MEM_PORTB, avr->data[MEM_PORTB] ^ 0x08);
		if (pb[4].value != 1 || avr->data[MEM_PORTB] != 0x18 ||
				avr->data[MEM_PINB] != 0x18)
			fail("pcint re-entry: PB4=%u PORTB=%02x PINB=%02x, expected 1 18 18",
				 pb[4].value, avr->data[MEM_PORTB], avr->data[MEM_PINB]);
		avr_terminate(avr);
	}
}

/* -------------------------------------------------------------------------
 * Test 13: EXTINT level mode drops a queued request once the pin is high
 *   - Part A: non-strict level INT0 queued with S_I == 0, then EIMSK = 0,
 *     pin high, EIMSK = 1, SEI: no ISR
 *   - Part B: falling edge latched with EIMSK = 1 and S_I == 0, pin back
 *     high, switch to level mode, SEI: no ISR
 * ------------------------------------------------------------------------- */
static uint32_t
int0_pending(avr_t * avr)
{
	return avr_get_interrupt_irq(avr, 1)[AVR_INT_IRQ_PENDING].value;
}

static void
test_extint_stale_level_pending(void)
{
	uint16_t prog[128];
	int pc;
	const uint16_t body[] = {
		OP_SEI,
		OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP, OP_NOP,
		OP_CLI, OP_SLEEP
	};

	/* Part A */
	avr_t * avr = make_int0_prog(prog, &pc, body, sizeof(body) / sizeof(body[0]));
	avr_extint_set_strict_lvl_trig(avr, 0, 0);
	io_write(avr, MEM_DDRD, 0x04);
	io_write(avr, MEM_PORTD, 0x04);
	io_write(avr, MEM_EICRA, 0x00);			/* INT0 low level */
	io_write(avr, MEM_EIMSK, 0x01);
	io_write(avr, MEM_PORTD, 0x00);			/* PD2 low, S_I == 0 */
	if (!int0_pending(avr))
		fail("Part A: low level with S_I=0 did not queue INT0");
	io_write(avr, MEM_EIMSK, 0x00);
	io_write(avr, MEM_PORTD, 0x04);			/* PD2 high while disabled */
	io_write(avr, MEM_EIMSK, 0x01);
	if (int0_pending(avr))
		fail("Part A: INT0 still pending after disable and PD2 high");
	run_until_stop(avr, 1000);
	if (avr->data[20] != 0)
		fail("Part A: spurious level INT0 ISR with PD2 high (%u runs)", avr->data[20]);
	avr_terminate(avr);

	/* Part B */
	avr = make_int0_prog(prog, &pc, body, sizeof(body) / sizeof(body[0]));
	io_write(avr, MEM_DDRD, 0x04);
	io_write(avr, MEM_PORTD, 0x04);
	io_write(avr, MEM_EICRA, 0x02);			/* INT0 falling edge */
	io_write(avr, MEM_EIMSK, 0x01);
	io_write(avr, MEM_PORTD, 0x00);			/* falling edge, S_I == 0 */
	if (!int0_pending(avr))
		fail("Part B: falling edge with S_I=0 did not latch INT0");
	io_write(avr, MEM_PORTD, 0x04);			/* PD2 back high */
	io_write(avr, MEM_EICRA, 0x00);			/* level mode, PD2 high */
	if (int0_pending(avr))
		fail("Part B: edge request still pending in level mode with PD2 high");
	run_until_stop(avr, 1000);
	if (avr->data[20] != 0)
		fail("Part B: spurious level INT0 ISR with PD2 high (%u runs)", avr->data[20]);
	avr_terminate(avr);
}

/* -------------------------------------------------------------------------
 * Test 14: General-path rescan in avr_ioport_update_irqs when a PB0 hook
 *          mutates port/pin/PUD/hook/flag/external state mid-loop
 * ------------------------------------------------------------------------- */
typedef struct {
	int count;
	uint32_t vals[8];
} pin_rec_t;

static void
record_pin_hook(struct avr_irq_t * irq, uint32_t value, void * param)
{
	pin_rec_t * r = (pin_rec_t *)param;
	if (r->count < 8)
		r->vals[r->count] = value;
	r->count++;
}

typedef enum {
	RESCAN_DIRECT_PORT_REPLACE,
	RESCAN_DIRECT_PORT_EMPTY_TODO,
	RESCAN_RAISE_PB3_HIGH,
	RESCAN_RAISE_PB2_HIGH,
	RESCAN_RAISE_PB3_LOW,
	RESCAN_PUD_DISABLE,
	RESCAN_PUD_ENABLE,
	RESCAN_NO_PULLUPS_ON,
	RESCAN_PB2_UNFILTER,
	RESCAN_PB2_SET_NOT,
	RESCAN_SET_EXTERNAL_PB5_LOW,
	RESCAN_DDRB_PB2_IN,
	RESCAN_PORTB_WRITE_AND_RESTORE,
} rescan_mode_t;

typedef struct {
	avr_t * avr;
	avr_irq_t * pb;
	pin_rec_t rec[8];
	rescan_mode_t mode;
	int fired;
} rescan_fix_t;

static void
rescan_pb0_hook(struct avr_irq_t * irq, uint32_t value, void * param)
{
	rescan_fix_t * f = (rescan_fix_t *)param;
	f->fired++;
	switch (f->mode) {
		case RESCAN_DIRECT_PORT_REPLACE:
			/* Bypass avr_ioport_write: clear PB2, set PB5 */
			f->avr->data[MEM_PORTB] = 0x21;
			break;
		case RESCAN_DIRECT_PORT_EMPTY_TODO:
			/* Bypass avr_ioport_write when no other pins were in todo: set PB6 */
			f->avr->data[MEM_PORTB] = 0x41;
			break;
		case RESCAN_RAISE_PB3_HIGH:
			avr_raise_irq(f->pb + IOPORT_IRQ_PIN3, 1);
			break;
		case RESCAN_RAISE_PB2_HIGH:
			avr_raise_irq(f->pb + IOPORT_IRQ_PIN2, 1);
			break;
		case RESCAN_RAISE_PB3_LOW:
			avr_raise_irq(f->pb + IOPORT_IRQ_PIN3, 0);
			break;
		case RESCAN_PUD_DISABLE:
			f->avr->data[MEM_MCUCR] |= MCUCR_PUD;
			break;
		case RESCAN_PUD_ENABLE:
			f->avr->data[MEM_MCUCR] &= (uint8_t)~MCUCR_PUD;
			break;
		case RESCAN_NO_PULLUPS_ON:
			f->avr->options.no_pullups = 1;
			break;
		case RESCAN_PB2_UNFILTER:
			avr_irq_set_flags(f->pb + IOPORT_IRQ_PIN2,
					f->pb[IOPORT_IRQ_PIN2].flags & ~IRQ_FLAG_FILTERED);
			break;
		case RESCAN_PB2_SET_NOT:
			avr_irq_set_flags(f->pb + IOPORT_IRQ_PIN2,
					f->pb[IOPORT_IRQ_PIN2].flags | IRQ_FLAG_NOT);
			break;
		case RESCAN_SET_EXTERNAL_PB5_LOW: {
			avr_ioport_external_t ext = { .name = 'B', .mask = 0x20, .value = 0x00 };
			avr_ioctl(f->avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('B'), &ext);
			break;
		}
		case RESCAN_DDRB_PB2_IN:
			io_write(f->avr, MEM_DDRB, 0x01);
			break;
		case RESCAN_PORTB_WRITE_AND_RESTORE:
			io_write(f->avr, MEM_PORTB, 0x00);
			f->avr->data[MEM_PORTB] = 0x05;
			break;
	}
}

static void
rescan_pb1_pud_enable(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_t * avr = (avr_t *)param;
	avr->data[MEM_MCUCR] &= (uint8_t)~MCUCR_PUD;
}

static void
rescan_pb1_no_pullups_off(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_t * avr = (avr_t *)param;
	avr->options.no_pullups = 0;
}

static void
rescan_pcint_toggle_pb0(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_t * avr = (avr_t *)param;
	if (value)
		io_write(avr, MEM_PORTB, avr->data[MEM_PORTB] ^ 0x01);
}

static void
rescan_setup(rescan_fix_t * f, rescan_mode_t mode, uint8_t ddr, uint8_t port,
		uint8_t rec_mask)
{
	static const uint16_t idle[] = { OP_SEI, OP_RJMP(-1) };
	memset(f, 0, sizeof(*f));
	f->avr = make_m328p(idle, sizeof(idle) / sizeof(idle[0]));
	f->pb = avr_io_getirq(f->avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0);
	f->mode = mode;
	io_write(f->avr, MEM_DDRB, ddr);
	io_write(f->avr, MEM_PORTB, port);
	avr_irq_register_notify(f->pb + IOPORT_IRQ_PIN0, rescan_pb0_hook, f);
	for (int i = 0; i < 8; i++)
		if (rec_mask & (1u << i))
			avr_irq_register_notify(f->pb + i, record_pin_hook, &f->rec[i]);
}

static void
test_general_path_rescan(void)
{
	rescan_fix_t f;

	/* 1a: PB0 hook directly mutates avr->data[PORTB] (clearing PB2, setting PB5) */
	rescan_setup(&f, RESCAN_DIRECT_PORT_REPLACE, 0xff, 0x00, (1u << 2) | (1u << 5));
	io_write(f.avr, MEM_PORTB, 0x05);
	if (f.fired != 1 || f.rec[2].count != 0 || f.pb[2].value != 0 ||
			f.rec[5].count != 1 || f.rec[5].vals[0] != 1 || f.pb[5].value != 1 ||
			f.avr->data[MEM_PINB] != 0x21 || f.avr->data[MEM_PORTB] != 0x21)
		fail("rescan 1a: fired=%d rec2=%d/%u rec5=%d/%u PINB=%02x PORTB=%02x",
			 f.fired, f.rec[2].count, f.pb[2].value, f.rec[5].count, f.pb[5].value,
			 f.avr->data[MEM_PINB], f.avr->data[MEM_PORTB]);
	avr_terminate(f.avr);

	/* 1b: PB0 hook directly mutates avr->data[PORTB] when todo becomes empty after PB0 */
	rescan_setup(&f, RESCAN_DIRECT_PORT_EMPTY_TODO, 0xff, 0x00, 1u << 6);
	io_write(f.avr, MEM_PORTB, 0x01);
	if (f.rec[6].count != 1 || f.rec[6].vals[0] != 1 || f.pb[6].value != 1 ||
			f.avr->data[MEM_PINB] != 0x41)
		fail("rescan 1b: PB6 count=%d val=%u PINB=%02x",
			 f.rec[6].count, f.pb[6].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 2a: PB0 hook calls avr_raise_irq(PB3, 1) while PB3 output target is 0 */
	rescan_setup(&f, RESCAN_RAISE_PB3_HIGH, 0x09, 0x00, 1u << 3);
	io_write(f.avr, MEM_PORTB, 0x01);
	if (f.rec[3].count != 2 || f.rec[3].vals[0] != 1 || f.rec[3].vals[1] != 0 ||
			f.pb[3].value != 0 || f.avr->data[MEM_PINB] != 0x01)
		fail("rescan 2a: PB3 count=%d [%u,%u] val=%u PINB=%02x",
			 f.rec[3].count, f.rec[3].vals[0], f.rec[3].vals[1], f.pb[3].value,
			 f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 3a: PB0 hook sets MCUCR.PUD (0->1), cancelling PB4 input pull-up */
	rescan_setup(&f, RESCAN_PUD_DISABLE, 0x01, 0x00, 1u << 4);
	f.avr->data[MEM_MCUCR] &= (uint8_t)~MCUCR_PUD;
	io_write(f.avr, MEM_PORTB, 0x11);
	if (f.rec[4].count != 0 || f.pb[4].value != 0 || (f.avr->data[MEM_PINB] & 0x10))
		fail("rescan 3a: PB4 pull-up not cancelled by PUD=1 (count=%d val=%u PINB=%02x)",
			 f.rec[4].count, f.pb[4].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 3b: PB0 hook clears MCUCR.PUD (1->0), activating PB4 input pull-up */
	rescan_setup(&f, RESCAN_PUD_ENABLE, 0x01, 0x00, 1u << 4);
	f.avr->data[MEM_MCUCR] |= MCUCR_PUD;
	io_write(f.avr, MEM_PORTB, 0x10);
	io_write(f.avr, MEM_PORTB, 0x11);
	if (f.rec[4].count != 1 || f.rec[4].vals[0] != 1 || f.pb[4].value != 1 ||
			!(f.avr->data[MEM_PINB] & 0x10))
		fail("rescan 3b: PB4 pull-up not activated by PUD=0 (count=%d val=%u PINB=%02x)",
			 f.rec[4].count, f.pb[4].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 3c: PB0 hook sets MCUCR.PUD (0->1) and PB1 hook clears it (1->0) */
	rescan_setup(&f, RESCAN_PUD_DISABLE, 0x03, 0x00, 1u << 4);
	f.avr->data[MEM_MCUCR] &= (uint8_t)~MCUCR_PUD;
	avr_irq_register_notify(f.pb + IOPORT_IRQ_PIN1, rescan_pb1_pud_enable, f.avr);
	io_write(f.avr, MEM_PORTB, 0x13);
	if (f.rec[4].count != 1 || f.rec[4].vals[0] != 1 || f.pb[4].value != 1 ||
			!(f.avr->data[MEM_PINB] & 0x10))
		fail("rescan 3c: PB4 pull-up missed after PUD 0->1->0 (count=%d val=%u PINB=%02x)",
			 f.rec[4].count, f.pb[4].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 3d: PB0 hook sets avr->options.no_pullups=1, cancelling PB4 pull-up */
	rescan_setup(&f, RESCAN_NO_PULLUPS_ON, 0x01, 0x00, 1u << 4);
	io_write(f.avr, MEM_PORTB, 0x11);
	if (f.rec[4].count != 0 || f.pb[4].value != 0 || (f.avr->data[MEM_PINB] & 0x10))
		fail("rescan 3d: PB4 pull-up not cancelled by no_pullups=1 (count=%d val=%u PINB=%02x)",
			 f.rec[4].count, f.pb[4].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 3e: PB0 hook sets no_pullups=1 and PB1 hook clears it back to 0 */
	rescan_setup(&f, RESCAN_NO_PULLUPS_ON, 0x03, 0x00, 1u << 4);
	avr_irq_register_notify(f.pb + IOPORT_IRQ_PIN1, rescan_pb1_no_pullups_off, f.avr);
	io_write(f.avr, MEM_PORTB, 0x13);
	if (f.rec[4].count != 1 || f.rec[4].vals[0] != 1 || f.pb[4].value != 1 ||
			!(f.avr->data[MEM_PINB] & 0x10))
		fail("rescan 3e: PB4 pull-up missed after no_pullups 0->1->0 (count=%d val=%u PINB=%02x)",
			 f.rec[4].count, f.pb[4].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 4a: PB0 hook clears IRQ_FLAG_FILTERED on PB2 (already 1) -> PB2 re-raises */
	rescan_setup(&f, RESCAN_PB2_UNFILTER, 0x05, 0x04, 1u << 2);
	io_write(f.avr, MEM_PORTB, 0x05);
	if (f.rec[2].count != 1 || f.rec[2].vals[0] != 1)
		fail("rescan 4a: unfiltered PB2 expected 1 raise(1), got count=%d val=%u",
			 f.rec[2].count, f.rec[2].vals[0]);
	avr_terminate(f.avr);

	/* 4b: PB0 hook sets IRQ_FLAG_NOT on PB2 (already 1) -> PB2 raises 0 */
	rescan_setup(&f, RESCAN_PB2_SET_NOT, 0x05, 0x04, 1u << 2);
	io_write(f.avr, MEM_PORTB, 0x05);
	if (f.rec[2].count != 1 || f.rec[2].vals[0] != 0 || f.pb[2].value != 0)
		fail("rescan 4b: NOT PB2 expected 1 raise(0), got count=%d rec=%u val=%u",
			 f.rec[2].count, f.rec[2].vals[0], f.pb[2].value);
	avr_terminate(f.avr);

	/* 5: PB5 in outer todo via internal pull-up; PB0 hook overrides with SET_EXTERNAL=0 */
	rescan_setup(&f, RESCAN_SET_EXTERNAL_PB5_LOW, 0x01, 0x00, 1u << 5);
	io_write(f.avr, MEM_PORTB, 0x21);
	if (f.rec[5].count != 0 || f.pb[5].value != 0 || (f.avr->data[MEM_PINB] & 0x20))
		fail("rescan 5: SET_EXTERNAL(PB5=0) overridden by stale todo (count=%d val=%u PINB=%02x)",
			 f.rec[5].count, f.pb[5].value, f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 6a: PB0 hook writes DDRB (PB2 becomes externally pulled input -> 1), outer DDR restores 0 */
	rescan_setup(&f, RESCAN_DDRB_PB2_IN, 0x05, 0x00, 1u << 2);
	{
		avr_ioport_external_t ext = { .name = 'B', .mask = 0x04, .value = 0x04 };
		avr_ioctl(f.avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('B'), &ext);
	}
	io_write(f.avr, MEM_PORTB, 0x01);
	if (f.rec[2].count != 2 || f.rec[2].vals[0] != 1 || f.rec[2].vals[1] != 0 ||
			f.pb[2].value != 0)
		fail("rescan 6a: DDRB write missed rescan (count=%d [%u,%u] val=%u)",
			 f.rec[2].count, f.rec[2].vals[0], f.rec[2].vals[1], f.pb[2].value);
	avr_terminate(f.avr);

	/* 6b: PB0 hook writes PORTB via avr_ioport_write (dropping PB2) and restores PORTB */
	rescan_setup(&f, RESCAN_PORTB_WRITE_AND_RESTORE, 0x05, 0x04, 1u << 2);
	io_write(f.avr, MEM_PORTB, 0x05);
	if (f.rec[2].count != 2 || f.rec[2].vals[0] != 0 || f.rec[2].vals[1] != 1 ||
			f.pb[2].value != 1 || f.avr->data[MEM_PINB] != 0x05)
		fail("rescan 6b: PORTB write missed rescan (count=%d [%u,%u] val=%u PINB=%02x)",
			 f.rec[2].count, f.rec[2].vals[0], f.rec[2].vals[1], f.pb[2].value,
			 f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);

	/* 7a (MF1 output_busy): PB2 irq_notify busy during OUTPUT|0 raise; PB0 hook raises PB2=1 */
	rescan_setup(&f, RESCAN_RAISE_PB2_HIGH, 0x05, 0x00, 1u << 2);
	avr_irq_set_flags(f.pb + IOPORT_IRQ_PIN0,
			f.pb[IOPORT_IRQ_PIN0].flags & ~IRQ_FLAG_FILTERED);
	io_write(f.avr, MEM_PCMSK0, 0x04);
	io_write(f.avr, MEM_PCICR, 0x01);
	f.avr->data[MEM_PCIFR] = 0;
	avr_raise_irq(f.pb + IOPORT_IRQ_PIN2, AVR_IOPORT_OUTPUT | 0);
	if (f.rec[2].count != 3 || f.rec[2].vals[0] != 1 || f.rec[2].vals[1] != 0 ||
			f.rec[2].vals[2] != (AVR_IOPORT_OUTPUT | 0) ||
			(f.avr->data[MEM_PCIFR] & 0x01) != 0x01)
		fail("rescan 7a (output_busy): rec2 count=%d [%x,%x,%x] PCIFR=%02x",
			 f.rec[2].count, f.rec[2].vals[0], f.rec[2].vals[1], f.rec[2].vals[2],
			 f.avr->data[MEM_PCIFR]);
	avr_terminate(f.avr);

	/* 7b (MF1 pcint_busy): PB3 irq_notify busy in PCINT callback; PB0 hook raises PB3=0 */
	rescan_setup(&f, RESCAN_RAISE_PB3_LOW, 0x01, 0x08, 1u << 3);
	io_write(f.avr, MEM_PCMSK0, 0x08);
	avr_irq_register_notify(avr_get_interrupt_irq(f.avr, 3) + AVR_INT_IRQ_PENDING,
			rescan_pcint_toggle_pb0, f.avr);
	avr_raise_irq(f.pb + IOPORT_IRQ_PIN3, 0);
	if (f.rec[3].count != 3 || f.rec[3].vals[0] != 0 || f.rec[3].vals[1] != 1 ||
			f.rec[3].vals[2] != 0 || f.avr->data[MEM_PINB] != 0x09)
		fail("rescan 7b (pcint_busy): rec3 count=%d [%u,%u,%u] PINB=%02x",
			 f.rec[3].count, f.rec[3].vals[0], f.rec[3].vals[1], f.rec[3].vals[2],
			 f.avr->data[MEM_PINB]);
	avr_terminate(f.avr);
}

int main(int argc, char ** argv)
{
	tests_init(argc, argv);

	test_port_coherence_and_pcint();
	test_lazy_reg_pin_and_ext_hooks();
	test_timer1_icp();
	test_extint_lazy_and_level_trig();
	test_set_external_sync();
	test_output_flag_is_low();
	test_extint_level_corner_cases();
	test_timer1_icp_stopped();
	test_output_raise_pin_readback();
	test_oc1a_pin_coherence();
	test_all_cores_watchers();
	test_reentrant_pin_hook();
	test_extint_stale_level_pending();
	test_general_path_rescan();

	tests_success();
	return 0;
}
