/*
	avr_timer.c

	Handles the 8 bits and 16 bits AVR timer.
	Handles
	+ CDC
	+ Fast PWM

	Copyright 2008-2012 Michel Pollet <buserror@gmail.com>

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

#include <stdio.h>
#include <math.h>

#include "avr_timer.h"
#include "avr_ioport.h"
#include "sim_time.h"

/*
 * The timers are /always/ 16 bits here, if the higher byte register
 * is specified it's just added.
 */
static uint16_t
_timer_get_ocr(
		avr_timer_t * p,
		int compi)
{
	return p->io.avr->data[p->comp[compi].r_ocr] |
			  (p->comp[compi].r_ocrh ?
					  (p->io.avr->data[p->comp[compi].r_ocrh] << 8) : 0);
}

static uint16_t
_timer_get_tcnt(
		avr_timer_t * p)
{
	return p->io.avr->data[p->r_tcnt] |
				(p->r_tcnth ? (p->io.avr->data[p->r_tcnth] << 8) : 0);
}

static uint16_t
_timer_get_icr(
		avr_timer_t * p)
{
	return p->io.avr->data[p->r_icr] |
				(p->r_tcnth ? (p->io.avr->data[p->r_icrh] << 8) : 0);
}

/*
 * Lazy scheduling
 *
 * A compare match or overflow whose only effect is to set a TIFR flag that is
 * already set changes nothing the firmware or a hook can see. Such events are
 * not scheduled:
 * - a "quiet" comparator (avr_timer_comp_quiet()) is not armed, and an armed
 *   comparator stops re-arming itself once it fires while quiet. A clear flag
 *   is not quiet, so the match still fires once and latches OCFx on time.
 * - the tov cycle timer stops (tov_lazy) once the overflow and everything it
 *   drives is quiet. tov_base then stays at the last overflow that ran, and
 *   _avr_timer_get_current_tcnt() wraps the elapsed time into the period.
 * Writes that can make an event observable again (TIFR, TIMSK, TCCR, OCR and
 * TCNT) call avr_timer_rearm(), which re-arms the cycle timers on the same
 * period boundaries.
 * This needs an internal clock (the external and asynchronous clocks keep a
 * per-overflow phase accumulator) and write hooks on every register that holds
 * an enable or COM bit (lazy_state, resolved by avr_timer_reset()).
 * Not re-arm triggers: hooks added to the vector IRQs, and log level changes,
 * after the timer went lazy.
 *
 * Armed comparators (lazy mode only) are periodic: they re-schedule themselves
 * one period later instead of being re-armed by avr_timer_tov().
 */
static avr_cycle_count_t avr_timer_tov(struct avr_t * avr, avr_cycle_count_t when, void * param);
static avr_cycle_count_t avr_timer_compa(struct avr_t * avr, avr_cycle_count_t when, void * param);
static avr_cycle_count_t avr_timer_compb(struct avr_t * avr, avr_cycle_count_t when, void * param);
static avr_cycle_count_t avr_timer_compc(struct avr_t * avr, avr_cycle_count_t when, void * param);
static void avr_timer_reset(avr_io_t * port);

static const avr_cycle_timer_t avr_timer_comp_timers[AVR_TIMER_COMP_COUNT] =
	{ avr_timer_compa, avr_timer_compb, avr_timer_compc };

static inline int
avr_timer_lazy_capable(
		avr_timer_t * p)
{
	return p->lazy_state == AVR_TIMER_LAZY_ENABLED &&
		!(p->ext_clock_flags & (AVR_TIMER_EXTCLK_FLAG_TN | AVR_TIMER_EXTCLK_FLAG_AS2));
}

/* 1 if avr_raise_interrupt(@v) now has no observable effect */
static int
avr_timer_vector_quiet(
		avr_t * avr,
		avr_int_vector_t * v)
{
	if (!v->vector)
		return 1;	// avr_raise_interrupt() ignores it
	// trace prints; a pending vector clears its flag when serviced; an
	// enabled vector becomes pending
	if (v->trace || v->pending || avr_regbit_get(avr, v->enable))
		return 0;
	if (v->raised.reg && !avr_regbit_get(avr, v->raised))
		return 0;	// the flag would latch
	// avr_regbit_set() writes through avr_core_watch_write(), which fires
	// AVR_IOMEM_IRQ_ALL, gdb watchpoints and SRAM tracepoints even when
	// the flag bit is already 1
	if (v->raised.reg >= 32 && v->raised.reg < 32 + MAX_IOs &&
			(avr->gdb || avr->sram_tracepoint_count ||
			 avr->io[AVR_DATA_TO_IO(v->raised.reg)].irq))
		return 0;
	// avr_raise_interrupt() raises the pending IRQs again on every call
	return !v->irq[AVR_INT_IRQ_PENDING].hook &&
		!avr->interrupts.irq[AVR_INT_IRQ_PENDING].hook;
}

/* 1 if a compare match of comp[compi] now has no observable effect */
static int
avr_timer_comp_quiet(
		avr_timer_t * p,
		int compi)
{
	avr_t * avr = p->io.avr;

	// COM == 0: OCnx is disconnected and avr_timer_comp() raises no output
	// IRQ (so the IRQ connecting TIMER_IRQ_OUT_COMP to the pin never fires).
	return !avr_regbit_get(avr, p->comp[compi].com) &&
		!AVR_LOG_ENABLED(avr, LOG_TRACE) &&	// avr_timer_comp() logs every match
		avr_timer_vector_quiet(avr, &p->comp[compi].interrupt);
}

/* 1 if the tov cycle timer can stop (lazy mode only) */
static int
avr_timer_tov_quiet(
		avr_timer_t * p)
{
	avr_t * avr = p->io.avr;

	if (p->mode.top == avr_timer_wgm_reg_ocra ||
			p->wgm_op_mode_kind == avr_timer_wgm_ctc)
		return 0;	// OCRA defines TOP: its match is part of every period
	if (!avr_timer_vector_quiet(avr, &p->overflow))
		return 0;
	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		avr_timer_comp_t * c = &p->comp[compi];

		if (!c->comp_cycles)
			continue;
		if (avr_regbit_get(avr, c->com))
			return 0;	// PWM output changes at BOTTOM, avr_timer_comp_on_tov()
		if (c->comp_cycles >= p->tov_cycles && !avr_timer_comp_quiet(p, compi))
			return 0;	// OCR == TOP matches from avr_timer_tov()
	}
	return 1;
}

/* A lazy tov leaves tov_base at the last overflow it ran: move it to the
 * start of the current period. */
static void
avr_timer_sync_tov_base(
		avr_timer_t * p)
{
	if (!p->tov_lazy || !p->tov_cycles)
		return;
	uint64_t elapsed = p->io.avr->cycle - p->tov_base;
	if (elapsed >= p->tov_cycles)
		p->tov_base += elapsed - elapsed % p->tov_cycles;
}

/*
 * Arm the comparators in @mask that are not armed and not quiet, at their
 * match in the current period if that is not before @not_before (avr->cycle or
 * avr->cycle + 1), else at their match in the next period.
 * All arithmetic is relative to tov_base: a TCNT write early after reset puts
 * tov_base before cycle 0, where it wraps, and elapsed is folded modulo
 * tov_cycles if tov_base is more than a period behind.
 */
static void
avr_timer_arm_comps(
		avr_timer_t * p,
		uint8_t mask,
		avr_cycle_count_t not_before)
{
	avr_t * avr = p->io.avr;
	if (p->tov_cycles <= 1)
		return;
	avr_cycle_count_t elapsed = avr->cycle - p->tov_base;
	if (elapsed >= p->tov_cycles)
		elapsed %= p->tov_cycles;
	avr_cycle_count_t first = elapsed + (not_before - avr->cycle);

	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		uint8_t bit = 1 << compi;
		uint64_t cc = p->comp[compi].comp_cycles;

		if (!(mask & bit) || (p->comp_armed & bit) || !cc ||
				cc >= p->tov_cycles || avr_timer_comp_quiet(p, compi))
			continue;
		avr_cycle_count_t delta = cc - elapsed;
		if (cc < first)	// passed: elapsed - cc < tov_cycles
			delta += p->tov_cycles;
		avr_cycle_timer_register(avr, delta,
				avr_timer_comp_timers[compi], p);
		p->comp_armed |= bit;
	}
}

/*
 * Called after a write that can make a lazy overflow or compare match
 * observable: re-arm the cycle timers on the current period boundaries.
 * A match at the current cycle has already passed.
 */
static void
avr_timer_rearm(
		avr_timer_t * p)
{
	avr_t * avr = p->io.avr;

	if (p->tov_cycles <= 1 || !avr_timer_lazy_capable(p))
		return;
	avr_timer_sync_tov_base(p);
	if (p->tov_lazy && !avr_timer_tov_quiet(p)) {
		p->tov_lazy = 0;
		avr_cycle_timer_register(avr,
				p->tov_base + p->tov_cycles - avr->cycle, avr_timer_tov, p);
	}
	avr_timer_arm_comps(p, 0xff, avr->cycle + 1);
}

static avr_cycle_count_t
avr_timer_comp(
		avr_timer_t *p,
		avr_cycle_count_t when,
		uint8_t comp,
		uint8_t raise_interrupt)
{
	avr_t * avr = p->io.avr;
	uint8_t mode = avr_regbit_get(avr, p->comp[comp].com);
	avr_irq_t * irq = &p->io.irq[TIMER_IRQ_OUT_COMP + comp];
	uint32_t flags = 0;

	if (raise_interrupt) {
	   avr_raise_interrupt(avr, &p->comp[comp].interrupt);
	}

	// check output compare mode and set/clear pins

	if (p->comp[comp].com_pin.reg)	// we got a physical pin
		flags |= AVR_IOPORT_OUTPUT;
	AVR_LOG(avr, LOG_TRACE, "Timer comp: irq %p, mode %d @%d\n",
			irq, mode, when);
	switch (mode) {
		case avr_timer_com_normal: // Normal mode OCnA disconnected
			break;
		case avr_timer_com_toggle: // Toggle OCnA on compare match
			if (p->comp[comp].com_pin.reg)	// we got a physical pin
				avr_raise_irq(irq,
						flags |
						(avr_regbit_get(avr, p->comp[comp].com_pin) ? 0 : 1));
			else // no pin, toggle the IRQ anyway
				avr_raise_irq(irq,
						p->io.irq[TIMER_IRQ_OUT_COMP + comp].value ? 0 : 1);
			break;
		case avr_timer_com_clear:
			avr_raise_irq(irq, flags | 0);
			break;
		case avr_timer_com_set:
			avr_raise_irq(irq, flags | 1);
			break;
	}

	return p->tov_cycles ? 0 :
				p->comp[comp].comp_cycles ?
						when + p->comp[comp].comp_cycles : 0;
}

static void
avr_timer_comp_on_tov(
		avr_timer_t *p,
		avr_cycle_count_t when,
		uint8_t comp)
{
	avr_t * avr = p->io.avr;

	// check output compare mode and set/clear pins
	uint8_t mode = avr_regbit_get(avr, p->comp[comp].com);
	avr_irq_t * irq = &p->io.irq[TIMER_IRQ_OUT_COMP + comp];
	uint32_t flags = 0;

	if (p->comp[comp].com_pin.reg)	// we got a physical pin
		flags |= AVR_IOPORT_OUTPUT;

	// only PWM modes have special behaviour on overflow
	if((p->wgm_op_mode_kind != avr_timer_wgm_pwm) &&
	   (p->wgm_op_mode_kind != avr_timer_wgm_fast_pwm))
		return;

	switch (mode) {
		case avr_timer_com_normal: // Normal mode
			break;
		case avr_timer_com_toggle: // toggle on compare match => on tov do nothing
			break;
		case avr_timer_com_clear: // clear on compare match => set on tov
			avr_raise_irq(irq, 1 | flags);
			break;
		case avr_timer_com_set: // set on compare match => clear on tov
			avr_raise_irq(irq, 0 | flags);
			break;
	}
}

/* comparator cycle timer */
static avr_cycle_count_t
avr_timer_comp_timer(
		avr_timer_t * p,
		avr_cycle_count_t when,
		uint8_t compi)
{
	uint8_t bit = 1 << compi;
	uint8_t periodic = p->comp_armed & bit;
	uint8_t gen = p->sched_gen;

	p->comp_armed &= ~bit;
	avr_cycle_count_t next = avr_timer_comp(p, when, compi, 1);
	if (!periodic)
		return next;	// one-shot, re-armed by avr_timer_tov()
	// an IRQ hook that ran from avr_timer_comp() re-armed this comparator,
	// or rescheduled the timer (stopped it, or moved its phase)
	if ((p->comp_armed & bit) || p->sched_gen != gen)
		return 0;
	avr_timer_comp_t * c = &p->comp[compi];
	if (c->comp_cycles && c->comp_cycles < p->tov_cycles &&
			avr_timer_lazy_capable(p) && !avr_timer_comp_quiet(p, compi)) {
		p->comp_armed |= bit;
		return when + p->tov_cycles;
	}
	return 0;
}

static avr_cycle_count_t
avr_timer_compa(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	return avr_timer_comp_timer((avr_timer_t*)param, when, AVR_TIMER_COMPA);
}

static avr_cycle_count_t
avr_timer_compb(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	return avr_timer_comp_timer((avr_timer_t*)param, when, AVR_TIMER_COMPB);
}

static avr_cycle_count_t
avr_timer_compc(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	return avr_timer_comp_timer((avr_timer_t*)param, when, AVR_TIMER_COMPC);
}

static void
avr_timer_irq_ext_clock(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;
	avr_t * avr = p->io.avr;

	if ((p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_VIRT) || !p->tov_top)
		return;			// we are clocked internally (actually should never come here)

	int bing = 0;
	if (p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_EDGE) { // clock on rising edge
		if (!irq->value && value)
			bing++;
	} else {	// clock on falling edge
		if (irq->value && !value)
			bing++;
	}
	if (!bing)
		return;

	//AVR_LOG(avr, LOG_TRACE, "%s Timer%c tick, tcnt=%i\n", __func__, p->name, p->tov_base);

	p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_STARTED;

	int overflow = 0;
	/**
	  *
	  * Datasheet excerpt (Compare Match Output Unit):
	  * "The 16-bit comparator continuously compares TCNT1 with the Output Compare Regis-
		ter (OCR1x). If TCNT equals OCR1x the comparator signals a match. A match will set
		the Output Compare Flag (OCF1x) at the next timer clock cycle. If enabled (OCIE1x =
		1), the Output Compare Flag generates an output compare interrupt."
		Thus, comparators should go before incementing the counter to use counter value
		from the previous cycle.
	*/
	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		if (p->wgm_op_mode_kind != avr_timer_wgm_ctc) {
			if ((p->mode.top == avr_timer_wgm_reg_ocra) && (compi == 0))
				continue; // ocra used to define TOP
		}
		if (p->comp[compi].comp_cycles && (p->tov_base == p->comp[compi].comp_cycles)) {
				avr_timer_comp(p, avr->cycle, compi, 1);
			if (p->wgm_op_mode_kind == avr_timer_wgm_ctc)
				p->tov_base = 0;
		}
	}

	switch (p->wgm_op_mode_kind) {
		case avr_timer_wgm_fc_pwm:	// in the avr_timer_write_ocr comment "OCR is not used here" - why?
		case avr_timer_wgm_pwm:
			if ((p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_REVDIR) != 0) {
				--p->tov_base;
				if (p->tov_base == 0) {
					// overflow occured
					p->ext_clock_flags &= ~AVR_TIMER_EXTCLK_FLAG_REVDIR; // restore forward count direction
					overflow = 1;
				}
			}
			else {
				if (++p->tov_base >= p->tov_top) {
					p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_REVDIR; // prepare to count down
				}
			}
			break;
		case avr_timer_wgm_fast_pwm:
			if (++p->tov_base == p->tov_top) {
				overflow = 1;
				if (p->mode.top == avr_timer_wgm_reg_icr)
					avr_raise_interrupt(avr, &p->icr);
				else if (p->mode.top == avr_timer_wgm_reg_ocra)
					avr_raise_interrupt(avr, &p->comp[0].interrupt);
			}
			else if (p->tov_base > p->tov_top) {
				p->tov_base = 0;
			}
			break;
		case avr_timer_wgm_ctc:
			{
				int max = (1 << p->wgm_op[0].size)-1;
				if (++p->tov_base > max) {
					// overflow occured
					p->tov_base = 0;
					overflow = 1;
				}
			}
			break;
		default:
			if (++p->tov_base > p->tov_top) {
				// overflow occured
				p->tov_base = 0;
				overflow = 1;
			}
			break;
	}

	if (overflow) {
		for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
			if (p->comp[compi].comp_cycles) {
				if (p->mode.top == avr_timer_wgm_reg_ocra && compi == 0)
					continue;
				avr_timer_comp_on_tov(p, 0, compi);
			}
		}
		avr_raise_interrupt(avr, &p->overflow);
	}

}

// timer overflow
static avr_cycle_count_t
avr_timer_tov(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;
	int start = p->tov_base == 0;
	uint8_t gen = p->sched_gen;

	avr_cycle_count_t next = when;
	if (((p->ext_clock_flags & (AVR_TIMER_EXTCLK_FLAG_AS2 | AVR_TIMER_EXTCLK_FLAG_TN)) != 0)
			&& (p->tov_cycles_fract != 0.0f)) {
		p->phase_accumulator += p->tov_cycles_fract;
		if (p->phase_accumulator >= 1.0f) {
			++next;
			p->phase_accumulator -= 1.0f;
		} else if (p->phase_accumulator <= -1.0f) {
			--next;
			p->phase_accumulator += 1.0f;
		}
	}

	if (!start)
		avr_raise_interrupt(avr, &p->overflow);
	p->tov_base = when;

	int lazy = avr_timer_lazy_capable(p);

	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		uint8_t bit = 1 << compi;
		uint64_t cc = p->comp[compi].comp_cycles;

		if (!cc)
			continue;
		if (cc < p->tov_cycles) {
			if (cc >= (avr->cycle - when)) {	// match still ahead in this period
				avr_timer_comp_on_tov(p, when, compi);
				if (!lazy)
					avr_cycle_timer_register(avr,
						cc - (avr->cycle - next),
						avr_timer_comp_timers[compi], p);
				else
					avr_timer_arm_comps(p, bit, avr->cycle);
			} else if (p->comp_armed & bit) {
				// this overflow ran after the match: like the one-shot
				// timers did, skip the match in this period
				avr_cycle_timer_register(avr, when + cc + p->tov_cycles - avr->cycle,
						avr_timer_comp_timers[compi], p);
			}
		} else if (p->tov_cycles == cc && !start)
			avr_timer_comp(p, when, compi, 1);
	}
	if (p->sched_gen != gen)
		return 0;	// an IRQ hook rescheduled the timer: it owns the cycle timers

	if (lazy && !start && avr_timer_tov_quiet(p)) {
		// stop; comparators whose match passed this period go periodic now
		p->tov_lazy = 1;
		// a late overflow (a multi-cycle instruction over a short period)
		// can leave avr->cycle past this period
		avr_timer_sync_tov_base(p);
		avr_timer_arm_comps(p, 0xff, avr->cycle);
		return 0;
	}
	return next + p->tov_cycles;
}

/*
 * Start the cycle timers for a period starting at @base, the phase of
 * the counter: arm the comparators, and the tov timer unless it is lazy.
 */
static void
avr_timer_start_period(
		avr_timer_t * p,
		avr_cycle_count_t base)
{
	avr_t * avr = p->io.avr;
	uint8_t gen = p->sched_gen;

	// calling it once, with tov_base == 0 tells it to arm the A/B/C timers if needed
	p->tov_base = 0;
	avr_timer_tov(avr, base, p);
	if (p->sched_gen != gen || p->tov_cycles <= 1)
		return;	// an IRQ hook rescheduled or stopped the timer
	if (avr_timer_lazy_capable(p) && avr_timer_tov_quiet(p)) {
		p->tov_lazy = 1;
		// @base can be a period or more back (TOP shrunk, see
		// avr_timer_reconfigure())
		avr_timer_sync_tov_base(p);
		avr_timer_arm_comps(p, 0xff, avr->cycle);
	} else
		avr_cycle_timer_register(avr, p->tov_cycles - (avr->cycle - base), avr_timer_tov, p);
}

static uint16_t
_avr_timer_get_current_tcnt(
		avr_timer_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t ext = p->ext_clock_flags & (AVR_TIMER_EXTCLK_FLAG_TN | AVR_TIMER_EXTCLK_FLAG_AS2);

	if (!p->tov_cycles) {
		if (ext && !(p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_VIRT) && p->tov_top)
			return p->tov_base;	// clocked from the Tn pin: tov_base counts
		return 0;
	}
	uint64_t when = avr->cycle - p->tov_base;
	uint32_t period = (uint32_t)p->tov_top + 1;
	if (!ext) {
		// tov_cycles == cs_div_value * period
		uint64_t ticks = when >> p->cs_div_shift;
		if (ticks >= period)	// lazy tov: tov_base is in an earlier period
			ticks = (period & (period - 1)) ? ticks % period : ticks & (period - 1);
		return ticks;
	}
	if (!(p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_VIRT))
		return p->tov_top ? p->tov_base : 0;
	if (when >= p->tov_cycles)
		when %= p->tov_cycles;
	return (when * period) / p->tov_cycles;
}

static uint8_t
avr_timer_tcnt_read(
		struct avr_t * avr,
		avr_io_addr_t addr,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;
	// made to trigger potential watchpoints

	uint16_t tcnt = _avr_timer_get_current_tcnt(p);

	avr->data[p->r_tcnt] = tcnt;
	if (p->r_tcnth)
		avr->data[p->r_tcnth] = tcnt >> 8;

	return avr_core_watch_read(avr, addr);
}

static inline void
avr_timer_cancel_all_cycle_timers(
		struct avr_t * avr,
		avr_timer_t *timer,
		const uint8_t clear_timers)
{
	if (timer->tov_cycles > 1) {
		if (timer->tov_lazy)	// a lazy tov has no cycle timer
			avr_timer_sync_tov_base(timer);
		else
			avr_cycle_timer_cancel(avr, avr_timer_tov, timer);
	}
	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++)
		if (timer->comp[compi].comp_cycles || (timer->comp_armed & (1 << compi)))
			avr_cycle_timer_cancel(avr, avr_timer_comp_timers[compi], timer);
	timer->comp_armed = 0;
	timer->tov_lazy = 0;
	timer->sched_gen++;

	if (clear_timers) {
		for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++)
			timer->comp[compi].comp_cycles = 0;
		timer->tov_cycles = 0;
	}
}

static void
avr_timer_tcnt_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;
	avr_core_watch_write(avr, addr, v);
	uint16_t tcnt = _timer_get_tcnt(p);

	if (!p->tov_top)
		return;

	if (tcnt >= p->tov_top)
		tcnt = 0;

	if (!(p->ext_clock_flags & (AVR_TIMER_EXTCLK_FLAG_TN | AVR_TIMER_EXTCLK_FLAG_AS2)) ||
			(p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_VIRT)
			) {
		// internal or virtual clock

		// this involves some magicking
		// cancel the current timers, recalculate the "base" we should be at, reset the
		// timer base as it should, and re-schedule the timers using that base.

		avr_timer_cancel_all_cycle_timers(avr, p, 0);

		uint64_t cycles = (tcnt * p->tov_cycles) / p->tov_top;

		//	printf("%s-%c %d/%d -- cycles %d/%d\n", __FUNCTION__, p->name, tcnt, p->tov_top, (uint32_t)cycles, (uint32_t)p->tov_cycles);

		// this reset the timers bases to the new base
		if (p->tov_cycles > 1)
			avr_timer_start_period(p, avr->cycle - cycles);

		//	tcnt = ((avr->cycle - p->tov_base) * p->tov_top) / p->tov_cycles;
		//	printf("%s-%c new tnt derive to %d\n", __FUNCTION__, p->name, tcnt);
	}
	else {
		// clocked externally
		p->tov_base = tcnt;
	}
}

static void
avr_timer_configure(
		avr_timer_t * p,
		uint32_t prescaler,
		uint32_t top,
		uint8_t reset)
{
	p->tov_top = top;

	avr_t * avr = p->io.avr;
	float resulting_clock = 0.0f; // used only for trace
	float tov_cycles_exact = 0;

	uint8_t as2 = p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_AS2;
	uint8_t use_ext_clock = as2 || (p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_TN);
	uint8_t virt_ext_clock = use_ext_clock && (p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_VIRT);

	if (!use_ext_clock) {
		if (prescaler != 0)
			resulting_clock = (float)avr->frequency / prescaler;
		p->tov_cycles = prescaler * (top+1);
		p->tov_cycles_fract = 0.0f;
		tov_cycles_exact = p->tov_cycles;
	} else {
		if (!virt_ext_clock) {
			p->tov_cycles = 0;
			p->tov_cycles_fract = 0.0f;
		} else {
			if (prescaler != 0)
				resulting_clock = p->ext_clock / prescaler;
			tov_cycles_exact = (float)avr->frequency / p->ext_clock * prescaler * (top+1);
			// p->tov_cycles = round(tov_cycles_exact); -- don't want libm!
			p->tov_cycles = tov_cycles_exact + .5f; // Round to integer
			p->tov_cycles_fract = tov_cycles_exact - p->tov_cycles;
		}
	}

	if (p->trace) {
		if (!use_ext_clock || virt_ext_clock) {
			// clocked internally
			AVR_LOG(avr, LOG_TRACE, "TIMER: %s-%c TOP %.2fHz = %d cycles = %dusec\n", // TOP there means Timer Overflows Persec ?
					__FUNCTION__, p->name, ((float)avr->frequency / tov_cycles_exact),
					(int)p->tov_cycles, (int)avr_cycles_to_usec(avr, p->tov_cycles));
		} else {
			// clocked externally from the Tn pin
			AVR_LOG(avr, LOG_TRACE, "TIMER: %s-%c use ext clock, TOP=%d\n",
					__FUNCTION__, p->name, (int)p->tov_top
					);
		}
	}

	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		if (!p->comp[compi].r_ocr)
			continue;
		uint32_t ocr = _timer_get_ocr(p, compi);
		p->comp_ocr[compi] = ocr;
		p->comp_ocr_valid |= 1 << compi;
		//uint32_t comp_cycles = clock * (ocr + 1);
		uint32_t comp_cycles;
		if (virt_ext_clock)
			comp_cycles = (uint32_t)((float)avr->frequency / p->ext_clock * prescaler * (ocr+1));
		else
			comp_cycles = prescaler * (ocr + 1);

		p->comp[compi].comp_cycles = 0;

		if (p->trace & (avr_timer_trace_compa << compi)) {
			if (!use_ext_clock || virt_ext_clock) {
				printf("%s-%c clock %f top %d OCR%c %d\n", __FUNCTION__, p->name,
					resulting_clock, top, 'A'+compi, ocr);
			} else {
				AVR_LOG(avr, LOG_TRACE, "%s timer%c clock via ext pin, TOP=%d OCR%c=%d\n",
						__FUNCTION__, p->name, top, 'A'+compi, ocr);
			}
		}
		if (ocr <= top) {
			p->comp[compi].comp_cycles = comp_cycles;

			if (p->trace & (avr_timer_trace_compa << compi)) printf(
					"TIMER: %s-%c %c %.2fHz = %d cycles\n",
					__FUNCTION__, p->name,
					'A'+compi, resulting_clock / (ocr+1),
					(int)comp_cycles);
		}
	}

	if (!use_ext_clock || virt_ext_clock) {
		if (p->tov_cycles > 1) {
			if (reset) {
				avr_timer_start_period(p, avr->cycle);
				p->phase_accumulator = 0.0f;
			} else
				avr_timer_start_period(p, p->tov_base);
		}
	} else {
		if (reset)
			p->tov_base = 0;
	}

	if (reset && ((use_ext_clock && !virt_ext_clock) ||
				  (p->ext_clock_flags & AVR_TIMER_EXTCLK_FLAG_IRQ))) {
		avr_ioport_getirq_t req = {
			.bit = p->ext_clock_pin
		};
		if (avr_ioctl(p->io.avr, AVR_IOCTL_IOPORT_GETIRQ_REGBIT, &req) > 0) {
			// got an IRQ for the Tn input clock pin
			if (use_ext_clock && !virt_ext_clock) {
				if (p->trace)
					AVR_LOG(p->io.avr, LOG_TRACE, "%s: timer%c connecting T%c pin IRQ %d\n", __FUNCTION__, p->name, p->name, req.irq[0]->irq);
				avr_irq_register_notify(req.irq[0], avr_timer_irq_ext_clock, p);
				p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_IRQ;
			} else {
				if (p->trace)
					AVR_LOG(p->io.avr, LOG_TRACE, "%s: timer%c disconnecting T%c pin IRQ %d\n", __FUNCTION__, p->name, p->name, req.irq[0]->irq);
				avr_irq_unregister_notify(req.irq[0], avr_timer_irq_ext_clock, p);
				p->ext_clock_flags &= ~AVR_TIMER_EXTCLK_FLAG_IRQ;
			}
		}
	}

}

/* TOP for the current mode, from the registers; 0 if the mode is unsupported */
static int
avr_timer_get_top(
		avr_timer_t * p,
		uint32_t * top)
{
	switch (p->wgm_op_mode_kind) {
		case avr_timer_wgm_normal:
		case avr_timer_wgm_fc_pwm:
		case avr_timer_wgm_none:
			*top = p->wgm_op_mode_size;
			return 1;
		case avr_timer_wgm_ctc:
			*top = _timer_get_ocr(p, AVR_TIMER_COMPA);
			return 1;
		case avr_timer_wgm_pwm:
			*top = (p->mode.top == avr_timer_wgm_reg_ocra) ?
				_timer_get_ocr(p, AVR_TIMER_COMPA) : _timer_get_icr(p);
			return 1;
		case avr_timer_wgm_fast_pwm:
			*top = (p->mode.top == avr_timer_wgm_reg_icr) ? _timer_get_icr(p) :
				(uint16_t)p->wgm_op_mode_size;
			return 1;
	}
	return 0;
}

static void
avr_timer_reconfigure(
		avr_timer_t * p, uint8_t reset)
{
	avr_t * avr = p->io.avr;
	uint32_t top;

	// cancel everything (syncs tov_base if lazy, preserving phase when !reset)
	avr_timer_cancel_all_cycle_timers(avr, p, 1);

	if (avr_timer_get_top(p, &top))
		avr_timer_configure(p, p->cs_div_value, top, reset);
	else {
		uint8_t mode = avr_regbit_get_array(avr, p->wgm, ARRAY_SIZE(p->wgm));
		AVR_LOG(avr, LOG_WARNING, "TIMER: %s-%c unsupported timer mode wgm=%d (%d)\n",
				__FUNCTION__, p->name, mode, p->mode.kind);
	}
}

/*
 * OCRn of comp[compi] was written. Reconfigure only when the value in use
 * changes: OCRnH has no write hook, so the value before this low-byte write
 * already holds the new high byte. When only a non-TOP comparator changes,
 * update just that comparator (returning early when it is unarmed, non-PWM
 * and quiet), as avr_timer_reconfigure(p, 0) would.
 */
static void
avr_timer_ocr_changed(
		avr_timer_t * p,
		int compi)
{
	avr_t * avr = p->io.avr;
	uint8_t bit = 1 << compi;
	uint16_t ocr = _timer_get_ocr(p, compi);
	uint32_t top;

	if ((p->comp_ocr_valid & bit) && p->comp_ocr[compi] == ocr)
		return;
	if (!(p->comp_ocr_valid & bit) || p->tov_cycles <= 1 || p->trace ||
			!avr_timer_lazy_capable(p) ||
			(compi == AVR_TIMER_COMPA &&
				(p->mode.top == avr_timer_wgm_reg_ocra ||
				 p->wgm_op_mode_kind == avr_timer_wgm_ctc)) ||
			!avr_timer_get_top(p, &top) || (uint16_t)top != p->tov_top) {
		// TOP changes (OCRA, or ICR written before this OCR): full reconfigure
		avr_timer_reconfigure(p, 0);
		return;
	}

	int is_pwm = (p->wgm_op_mode_kind == avr_timer_wgm_pwm ||
			p->wgm_op_mode_kind == avr_timer_wgm_fast_pwm);
	avr_timer_comp_t * c = &p->comp[compi];
	p->comp_ocr[compi] = ocr;
	c->comp_cycles = ocr <= p->tov_top ? p->cs_div_value * (ocr + 1) : 0;

	// Lazy-capable + unarmed means no cycle timer is scheduled; !is_pwm skips
	// comp_on_tov; quiet means COM == 0 and vector quiet, so tov_quiet cannot
	// flip and neither this comparator nor overflow needs arming.
	if (!(p->comp_armed & bit) && !is_pwm && avr_timer_comp_quiet(p, compi))
		return;

	avr_timer_sync_tov_base(p);
	if (p->comp_armed & bit) {
		avr_cycle_timer_cancel(avr, avr_timer_comp_timers[compi], p);
		p->comp_armed &= ~bit;
	}

	if (is_pwm) {
		// what avr_timer_tov() does for the period start, as reconfigure did
		// (skip other comparators whose match already fired on this cycle)
		uint64_t elapsed = avr->cycle - p->tov_base;
		for (int ci = 0; ci < AVR_TIMER_COMP_COUNT; ci++) {
			uint64_t cc = p->comp[ci].comp_cycles;
			if (cc && cc < p->tov_cycles &&
					(ci == compi ? cc >= elapsed : cc > elapsed))
				avr_timer_comp_on_tov(p, p->tov_base, ci);
		}
	}
	avr_timer_arm_comps(p, bit, avr->cycle);
	avr_timer_rearm(p);	// the change can make the overflow observable
}

static void
avr_timer_write_ocr(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_timer_comp_p comp = (avr_timer_comp_p)param;
	avr_timer_t *timer = comp->timer;
	int compi = comp - timer->comp;

	avr_core_watch_write(avr, addr, v);

	switch (timer->wgm_op_mode_kind) {
		case avr_timer_wgm_normal:
		case avr_timer_wgm_fc_pwm:	// OCR is not used here
		case avr_timer_wgm_ctc:
			avr_timer_ocr_changed(timer, compi);
			break;
		case avr_timer_wgm_pwm:
			if (timer->mode.top != avr_timer_wgm_reg_ocra) {
				avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM0, _timer_get_ocr(timer, AVR_TIMER_COMPA));
			} else {
				avr_timer_ocr_changed(timer, compi); // if OCRA is the top, reconfigure needed
			}
			avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM1, _timer_get_ocr(timer, AVR_TIMER_COMPB));
			if (sizeof(timer->comp)>2)
				avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM2, _timer_get_ocr(timer, AVR_TIMER_COMPC));
			break;
		case avr_timer_wgm_fast_pwm:
			avr_timer_ocr_changed(timer, compi);
			avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM0,
					_timer_get_ocr(timer, AVR_TIMER_COMPA));
			avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM1,
					_timer_get_ocr(timer, AVR_TIMER_COMPB));
			if (sizeof(timer->comp)>2)
				avr_raise_irq(timer->io.irq + TIMER_IRQ_OUT_PWM2,
						_timer_get_ocr(timer, AVR_TIMER_COMPC));
			break;
		default:
			AVR_LOG(avr, LOG_WARNING, "TIMER: %s-%c mode %d UNSUPPORTED\n",
					__FUNCTION__, timer->name, timer->mode.kind);
			avr_timer_reconfigure(timer, 0);
			break;
	}
}

static void
avr_timer_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;

	uint8_t as2 = avr_regbit_get(avr, p->as2);
	uint8_t cs = avr_regbit_get_array(avr, p->cs, ARRAY_SIZE(p->cs));
	uint8_t mode = avr_regbit_get_array(avr, p->wgm, ARRAY_SIZE(p->wgm));

	avr_core_watch_write(avr, addr, v);

	uint8_t new_as2 = avr_regbit_get(avr, p->as2);
	uint8_t new_cs = avr_regbit_get_array(avr, p->cs, ARRAY_SIZE(p->cs));
	uint8_t new_mode = avr_regbit_get_array(avr, p->wgm, ARRAY_SIZE(p->wgm));

	// only reconfigure the timer if "relevant" bits have changed
	// this prevent the timer reset when changing the edge detector
	// or other minor bits
	if (new_cs != cs || new_mode != mode || new_as2 != as2) {
	/* cs */
		if (new_cs == 0) {
			p->cs_div_value = 0;		// reset prescaler
			p->cs_div_shift = 0;
			// cancel everything
			avr_timer_cancel_all_cycle_timers(avr, p, 1);

			AVR_LOG(avr, LOG_TRACE, "TIMER: %s-%c clock turned off\n",
					__func__, p->name);
			return;
		}

		p->ext_clock_flags &= ~(AVR_TIMER_EXTCLK_FLAG_TN | AVR_TIMER_EXTCLK_FLAG_EDGE
								| AVR_TIMER_EXTCLK_FLAG_AS2 | AVR_TIMER_EXTCLK_FLAG_STARTED);
		if (p->ext_clock_pin.reg
				&& (p->cs_div[new_cs] == AVR_TIMER_EXTCLK_CHOOSE)) {
			// Special case: external clock source chosen, prescale divider irrelevant.
			p->cs_div_value = 1;
			p->cs_div_shift = 0;
			p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_TN | (new_cs & AVR_TIMER_EXTCLK_FLAG_EDGE);
		} else {
			p->cs_div_shift = p->cs_div[new_cs];
			p->cs_div_value = 1u << p->cs_div_shift;
			if (new_as2) {
				//p->cs_div_value = (uint32_t)((uint64_t)avr->frequency * (1 << p->cs_div[new_cs]) / 32768);
				p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_AS2 | AVR_TIMER_EXTCLK_FLAG_EDGE;
			}
		}

	/* mode */
		p->mode = p->wgm_op[new_mode];
		p->wgm_op_mode_kind = p->mode.kind;
		p->wgm_op_mode_size = (1 << p->mode.size) - 1;

		avr_timer_reconfigure(p, 1);
	} else
		avr_timer_rearm(p);	// a COM change can make the timer observable
}

/*
 * write to the "force output compare" bits
 */
static void avr_timer_write_foc(struct avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;

        /* These are strobe writes, so just decode them, don't store them */

	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		if ((addr == p->comp[compi].foc.reg) &&
				(v & (1 << p->comp[compi].foc.bit))) {
			avr_timer_comp(p, avr->cycle, compi, 0);
		}
	}
}

/*
 * write to the TIFR register. Watch for code that writes "1" to clear
 * pending interrupts.
 */
static void
avr_timer_write_pending(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;

	// All bits in this register are assumed to be write-1-to-clear.

	if (addr == p->overflow.raised.reg &&
	    avr_regbit_from_value(avr, p->overflow.raised, v)) {
		avr_clear_interrupt(avr, &p->overflow);
	}
	if (addr == p->icr.raised.reg &&
	    avr_regbit_from_value(avr, p->icr.raised, v)) {
		avr_clear_interrupt(avr, &p->icr);
	}

	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		if (addr == p->comp[compi].interrupt.raised.reg &&
		    avr_regbit_from_value(avr, p->comp[compi].interrupt.raised,
					  v)) {
			avr_clear_interrupt(avr, &p->comp[compi].interrupt);
		}
	}
	avr_timer_rearm(p);	// a cleared flag latches again on the next event
}

/*
 * Write hook on the registers holding this timer's enable, flag and COM bits
 * that no other timer handler watches (see avr_timer_watch_reg()). One hook
 * per register re-arms every timer, as a TIMSK can be shared.
 */
static void
avr_timer_write_observed(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_core_watch_write(avr, addr, v);
	for (avr_io_t * io = avr->io_port; io; io = io->next)
		if (io->reset == avr_timer_reset)
			avr_timer_rearm((avr_timer_t *)io);
}

/* 1 if writes to @reg re-arm @p, hooking it if needed */
static int
avr_timer_watch_reg(
		avr_timer_t * p,
		avr_io_addr_t reg)
{
	avr_t * avr = p->io.avr;

	if (!reg)
		return 1;
	// avr_timer_write() and avr_timer_write_pending() re-arm this timer
	for (int i = 0; i < 4; i++)
		if (reg == p->wgm[i].reg || reg == p->cs[i].reg)
			return 1;
	if (reg == p->as2.reg || reg == p->overflow.raised.reg)
		return 1;
	if (reg < 32 || reg >= MAX_IOs + 32)
		return 0;
	avr_io_addr_t a = AVR_DATA_TO_IO(reg);
	if (avr->io[a].w.c == avr_timer_write_observed)
		return 1;	// hooked for another timer
	if (avr->io[a].w.c || avr->io[a].w.param)
		return 0;	// a muxed hook ahead of that handler would change what it sees
	avr_register_io_write(avr, reg, avr_timer_write_observed, NULL);
	return 1;
}

/* True if avr_raise_irq(irq, value) would neither notify nor change irq */
static inline int
_avr_timer_irq_raise_is_noop(
		const avr_irq_t * irq,
		uint32_t value)
{
	return !irq->hook && irq->value == value &&
			!(irq->flags & (IRQ_FLAG_INIT | IRQ_FLAG_NOT));
}

static void
avr_timer_irq_icp(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param)
{
	avr_timer_t * p = (avr_timer_t *)param;
	avr_t * avr = p->io.avr;

	// input capture disabled when ICR is used as top
	if (p->mode.top == avr_timer_wgm_reg_icr)
		return;
	// Ignore AVR_IOPORT_OUTPUT (0x100) and other upper bits: logic level only.
	uint8_t old_level = !!(irq->value & 0xff);
	uint8_t new_level = !!(value & 0xff);
	int bing = 0;
	if (avr_regbit_get(avr, p->ices)) { // rising edge
		if (!old_level && new_level)
			bing++;
	} else {	// default, falling edge
		if (old_level && !new_level)
			bing++;
	}
	if (!bing)
		return;
	// get current TCNT, copy it to ICR, and raise interrupt
	uint16_t tcnt = _avr_timer_get_current_tcnt(p);
	/* Stopped timer, ICIE clear, ICF already set and ICR already holding
	 * this TCNT: the capture would change no state, so skip it. */
	if (!p->cs_div_value && !p->icr.trace &&
			!avr_regbit_get(avr, p->icr.enable) &&
			avr_regbit_get(avr, p->icr.raised) &&
			avr->data[p->r_icr] == (uint8_t)tcnt &&
			(!p->r_icrh || avr->data[p->r_icrh] == (uint8_t)(tcnt >> 8)) &&
			_avr_timer_irq_raise_is_noop(p->icr.irq + AVR_INT_IRQ_PENDING, 1) &&
			_avr_timer_irq_raise_is_noop(avr->interrupts.irq + AVR_INT_IRQ_PENDING,
					p->icr.vector))
		return;
	avr->data[p->r_icr] = tcnt;
	if (p->r_icrh)
		avr->data[p->r_icrh] = tcnt >> 8;
	avr_raise_interrupt(avr, &p->icr);
}

static int
avr_timer_ioctl(
		avr_io_t * port,
		uint32_t ctl,
		void * io_param)
{
	avr_timer_t * p = (avr_timer_t *)port;
	int res = -1;

	if (ctl == AVR_IOCTL_TIMER_SET_TRACE(p->name)) {
		/* Allow setting individual trace flags */
		p->trace = *((uint32_t*)io_param);
		res = 0;
	} else if (ctl == AVR_IOCTL_TIMER_SET_FREQCLK(p->name)) {
		float new_freq = *((float*)io_param);
		if (new_freq >= 0.0f) {
			if (p->as2.reg) {
				if (new_freq <= port->avr->frequency/4) {
					p->ext_clock = new_freq;
					res = 0;
				}
			} else if (p->ext_clock_pin.reg) {
				if (new_freq <= port->avr->frequency/2) {
					p->ext_clock = new_freq;
					res = 0;
				}
			}
		}
	} else if (ctl == AVR_IOCTL_TIMER_SET_VIRTCLK(p->name)) {
		uint8_t new_val = *((uint8_t*)io_param);
		if (!new_val) {
			avr_ioport_getirq_t req_timer_clock_pin = {
				.bit = p->ext_clock_pin
			};
			if (avr_ioctl(p->io.avr, AVR_IOCTL_IOPORT_GETIRQ_REGBIT, &req_timer_clock_pin) > 0) {
				p->ext_clock_flags &= ~AVR_TIMER_EXTCLK_FLAG_VIRT;
				res = 0;
			}
		} else {
			p->ext_clock_flags |= AVR_TIMER_EXTCLK_FLAG_VIRT;
			res = 0;
		}
	}
	if (res >= 0)
		avr_timer_reconfigure(p, 0); // virtual clock: attempt to follow frequency change preserving the phase
	return res;
}

static void
avr_timer_reset(
		avr_io_t * port)
{
	avr_timer_t * p = (avr_timer_t *)port;
	avr_timer_cancel_all_cycle_timers(p->io.avr, p, 0);
	p->comp_ocr_valid = 0;

	// All modules are registered by now: hook the enable, flag and COM
	// registers once, or keep this timer out of lazy scheduling.
	if (p->lazy_state == AVR_TIMER_LAZY_UNHOOKED) {
		int ok = avr_timer_watch_reg(p, p->overflow.enable.reg);
		for (int compi = 0; compi < AVR_TIMER_COMP_COUNT && ok; compi++)
			if (p->comp[compi].r_ocr)
				ok = avr_timer_watch_reg(p, p->comp[compi].interrupt.enable.reg) &&
					avr_timer_watch_reg(p, p->comp[compi].interrupt.raised.reg) &&
					avr_timer_watch_reg(p, p->comp[compi].com.reg);
		p->lazy_state = ok ? AVR_TIMER_LAZY_ENABLED : AVR_TIMER_LAZY_DISABLED;
	}

	// check to see if the comparators have a pin output. If they do,
	// (try) to get the ioport corresponding IRQ and connect them
	// they will automagically be triggered when the comparator raises
	// it's own IRQ
	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		p->comp[compi].comp_cycles = 0;

		avr_ioport_getirq_t req = {
			.bit = p->comp[compi].com_pin
		};
		if (avr_ioctl(port->avr, AVR_IOCTL_IOPORT_GETIRQ_REGBIT, &req) > 0) {
			// cool, got an IRQ
			//printf("%s-%c COMP%c Connecting PIN IRQ %d\n",
			//	__func__, p->name, 'A'+compi, req.irq[0]->irq);
			avr_connect_irq(&port->irq[TIMER_IRQ_OUT_COMP + compi], req.irq[0]);
		}
	}

	avr_irq_register_notify(port->irq + TIMER_IRQ_IN_ICP, avr_timer_irq_icp, p);

	avr_ioport_getirq_t req = {
		.bit = p->icp
	};
	if (avr_ioctl(port->avr, AVR_IOCTL_IOPORT_GETIRQ_REGBIT, &req) > 0) {
		// cool, got an IRQ for the input capture pin
		//printf("%s-%c ICP Connecting PIN IRQ %d\n", __func__, p->name, req.irq[0]->irq);
		avr_connect_irq(req.irq[0], port->irq + TIMER_IRQ_IN_ICP);
	}
	p->ext_clock_flags &= ~(AVR_TIMER_EXTCLK_FLAG_STARTED | AVR_TIMER_EXTCLK_FLAG_TN |
							AVR_TIMER_EXTCLK_FLAG_AS2 | AVR_TIMER_EXTCLK_FLAG_REVDIR);

}

static const char * irq_names[TIMER_IRQ_COUNT] = {
	[TIMER_IRQ_OUT_PWM0] = "8>pwm0",
	[TIMER_IRQ_OUT_PWM1] = "8>pwm1",
	[TIMER_IRQ_OUT_PWM2] = "8>pwm2",
	[TIMER_IRQ_IN_ICP] = "<icp",
	[TIMER_IRQ_OUT_COMP + 0] = ">compa",
	[TIMER_IRQ_OUT_COMP + 1] = ">compb",
	[TIMER_IRQ_OUT_COMP + 2] = ">compc",
};

static	avr_io_t	_io = {
	.kind = "timer",
	.irq_names = irq_names,
	.reset = avr_timer_reset,
	.ioctl = avr_timer_ioctl,
};

void
avr_timer_init(
		avr_t * avr,
		avr_timer_t * p)
{
	p->io = _io;

	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->overflow);
	avr_register_vector(avr, &p->icr);

	// allocate this module's IRQ
	avr_io_setirqs(&p->io, AVR_IOCTL_TIMER_GETIRQ(p->name), TIMER_IRQ_COUNT, NULL);

	// marking IRQs as "filtered" means they don't propagate if the
	// new value raised is the same as the last one.. in the case of the
	// pwm value it makes sense not to bother.
	p->io.irq[TIMER_IRQ_OUT_PWM0].flags |= IRQ_FLAG_FILTERED;
	p->io.irq[TIMER_IRQ_OUT_PWM1].flags |= IRQ_FLAG_FILTERED;
	p->io.irq[TIMER_IRQ_OUT_PWM2].flags |= IRQ_FLAG_FILTERED;

	if (p->wgm[0].reg) // these are not present on older AVRs
		avr_register_io_write(avr, p->wgm[0].reg, avr_timer_write, p);
	if (p->wgm[1].reg &&
			(p->wgm[1].reg != p->wgm[0].reg))
		avr_register_io_write(avr, p->wgm[1].reg, avr_timer_write, p);
	if (p->wgm[2].reg &&
			(p->wgm[2].reg != p->wgm[0].reg) &&
			(p->wgm[2].reg != p->wgm[1].reg))
		avr_register_io_write(avr, p->wgm[2].reg, avr_timer_write, p);
	if (p->wgm[3].reg &&
			(p->wgm[3].reg != p->wgm[0].reg) &&
			(p->wgm[3].reg != p->wgm[1].reg) &&
			(p->wgm[3].reg != p->wgm[2].reg))
		avr_register_io_write(avr, p->wgm[3].reg, avr_timer_write, p);

	avr_register_io_write(avr, p->cs[0].reg, avr_timer_write, p);
	if (p->cs[1].reg &&
			(p->cs[1].reg != p->cs[0].reg))
		avr_register_io_write(avr, p->cs[1].reg, avr_timer_write, p);
	if (p->cs[2].reg &&
			(p->cs[2].reg != p->cs[0].reg) && (p->cs[2].reg != p->cs[1].reg))
		avr_register_io_write(avr, p->cs[2].reg, avr_timer_write, p);
	if (p->cs[3].reg &&
			(p->cs[3].reg != p->cs[0].reg) &&
			(p->cs[3].reg != p->cs[1].reg) &&
			(p->cs[3].reg != p->cs[2].reg))
		avr_register_io_write(avr, p->cs[3].reg, avr_timer_write, p);

	if (p->as2.reg) // as2 signifies timer/counter 2... therefore must check for register.
		avr_register_io_write(avr, p->as2.reg, avr_timer_write, p);

	// this assumes all the "pending" interrupt bits are in the same
	// register. Might not be true on all devices ?
	avr_register_io_write(avr, p->overflow.raised.reg, avr_timer_write_pending, p);

	/*
	 * Even if the timer is 16 bits, we don't care to have watches on the
	 * high bytes because the datasheet says that the low address is always
	 * the trigger.
	 */
	for (int compi = 0; compi < AVR_TIMER_COMP_COUNT; compi++) {
		p->comp[compi].timer = p;

		avr_register_vector(avr, &p->comp[compi].interrupt);

		if (p->comp[compi].r_ocr) // not all timers have all comparators
			avr_register_io_write(avr, p->comp[compi].r_ocr, avr_timer_write_ocr, &p->comp[compi]);
		if (p->comp[compi].foc.reg)
			avr_register_io_write(avr, p->comp[compi].foc.reg, avr_timer_write_foc, p);
	}
	avr_register_io_write(avr, p->r_tcnt, avr_timer_tcnt_write, p);
	avr_register_io_read(avr, p->r_tcnt, avr_timer_tcnt_read, p);

	if (p->as2.reg) {
		p->ext_clock_flags = AVR_TIMER_EXTCLK_FLAG_VIRT;
		p->ext_clock = 32768.0f;
	} else {
		p->ext_clock_flags = 0;
		p->ext_clock = 0.0f;
	}
}
