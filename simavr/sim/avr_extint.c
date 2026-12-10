/*
	avr_extint.c

	Copyright 2008, 2009 Michel Pollet <buserror@gmail.com>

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
#include <stdlib.h>
#include <string.h>
#include "avr_extint.h"
#include "avr_ioport.h"

static inline uint8_t
avr_extint_get_mode(avr_t * avr, avr_extint_t * p, int i)
{
	uint8_t isc_bits = p->eint[i].isc[1].reg ? 2 : 1;
	uint8_t mode = avr_regbit_get_array(avr, p->eint[i].isc, isc_bits);
	// Asynchronous interrupts, eg int2 in m16, m32 etc. support only down/up
	if (isc_bits == 1)
		mode += 2;
	return mode;
}

/*
 * Logic level of the INTn pin, or -1 if unknown. IRQ values may carry
 * AVR_IOPORT_OUTPUT (0x100) in the upper bits, so only the low byte counts.
 */
static int
avr_extint_pin_level(avr_t * avr, avr_extint_t * p, int i)
{
	if (p->pin_irq[i])
		return !!(p->pin_irq[i]->value & 0xff);
	avr_ioport_state_t iostate;
	if (avr_ioctl(avr, AVR_IOCTL_IOPORT_GETSTATE(p->eint[i].port_ioctl & 0xFF),
			&iostate) < 0)
		return -1;
	return (iostate.pin >> p->eint[i].port_pin) & 1;
}

/*
 * Single poll timer for all INTn in strict level-trigger mode: re-raises the
 * vector while the pin is held low, S_I is set and nothing is pending.
 */
static avr_cycle_count_t avr_extint_poll_level_trig(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	avr_extint_t * p = (avr_extint_t *)param;

	for (int i = 0; i < EXTINT_COUNT; i++) {
		uint8_t bit = (uint8_t)(1u << i);
		if (!(p->poll_active_mask & bit))
			continue;

		/* Stop on change of interrupt mode, disable, non-strict mode, or
		 * once the pin level is no longer (known to be) low. */
		if (avr_extint_get_mode(avr, p, i) != 0 ||
		    !avr_regbit_get(avr, p->eint[i].vector.enable) ||
		    !p->eint[i].strict_lvl_trig ||
		    avr_extint_pin_level(avr, p, i) != 0) {
			p->poll_active_mask &= ~bit;
			continue;
		}
		if (avr->sreg[S_I] && !p->eint[i].vector.pending)
			avr_raise_interrupt(avr, &p->eint[i].vector);
	}
	return p->poll_active_mask ? when + 1 : 0;
}

static void
avr_extint_start_poll(avr_t * avr, avr_extint_t * p, uint8_t bit)
{
	if (p->poll_active_mask & bit)
		return;
	uint8_t was_active = p->poll_active_mask;
	p->poll_active_mask |= bit;
	if (!was_active)
		avr_cycle_timer_register(avr, 1, avr_extint_poll_level_trig, p);
}

static void
avr_extint_stop_poll(avr_t * avr, avr_extint_t * p, uint8_t bit)
{
	if (!(p->poll_active_mask & bit))
		return;
	p->poll_active_mask &= ~bit;
	if (!p->poll_active_mask)
		avr_cycle_timer_cancel(avr, avr_extint_poll_level_trig, p);
}

static avr_extint_t * avr_extint_get(avr_t * avr)
{
	if (!avr)
		return NULL;
	avr_io_t * periferal = avr->io_port;
	while (periferal) {
		if (!strcmp(periferal->kind, "extint")) {
			return (avr_extint_t *)periferal;
		}
		periferal = periferal->next;
	}
	return NULL;
}

static inline uint8_t avr_extint_exists(avr_extint_t *extint, int8_t extint_no)
{
	return (extint_no < EXTINT_COUNT) && (extint->eint[extint_no].port_ioctl);
}

/**
 * @brief avr_extint_is_strict_lvl_trig
 * @param avr
 * @param extint_no: an ext interrupt number, e.g. 0 or 1 (corresponds to INT0 or INT1)
 * @return -1 if irrelevant extint_no given, strict
 * level triggering flag otherwise.
 */
int avr_extint_is_strict_lvl_trig(avr_t * avr, uint8_t extint_no)
{
	avr_extint_t *p = avr_extint_get(avr);
	if (!p || !avr_extint_exists(p, extint_no))
		return -1;
	if (!p->eint[extint_no].isc[1].reg)
		return -1; // this is edge-only triggered interrupt
	return p->eint[extint_no].strict_lvl_trig;
}

/**
 * @brief avr_extint_set_strict_lvl_trig
 * @param avr
 * @param extint_no: an ext interrupt number, e.g. 0 or 1 (corresponds to INT0 or INT1)
 * @param strict: new value for level triggering flag
 */
void avr_extint_set_strict_lvl_trig(avr_t * avr, uint8_t extint_no, uint8_t strict)
{
	avr_extint_t *p = avr_extint_get(avr);
	if (!p || !avr_extint_exists(p, extint_no))
		return;
	if (!p->eint[extint_no].isc[1].reg)
		return; // this is edge-only triggered interrupt
	p->eint[extint_no].strict_lvl_trig = strict;
	if (!strict)
		avr_extint_stop_poll(avr, p, (uint8_t)(1u << extint_no));
}

static void
avr_extint_check_level(
		avr_t * avr,
		avr_extint_t * p,
		uint32_t i,
		uint32_t value)
{
	uint8_t bit = (uint8_t)(1u << i);

	if (!(value & 0xff)) {
		if (!avr_regbit_get(avr, p->eint[i].vector.enable))
			return;
		/* Non-strict mode latches once regardless of S_I (serviced after
		 * SEI); strict mode raises only with S_I set and relies on polling. */
		if ((avr->sreg[S_I] || !p->eint[i].strict_lvl_trig) &&
				!p->eint[i].vector.pending)
			avr_raise_interrupt(avr, &p->eint[i].vector);
		/* Level-triggered interrupt enabled while pin is low: poll so it
		 * fires once S_I is set and re-triggers if still low after RETI. */
		if (p->eint[i].strict_lvl_trig)
			avr_extint_start_poll(avr, p, bit);
	} else {
		avr_clear_interrupt(avr, &p->eint[i].vector);
		avr_extint_stop_poll(avr, p, bit);
	}
}

static void avr_extint_irq_notify(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_extint_t * p = (avr_extint_t *)param;
	avr_t * avr = p->io.avr;

	// Ignore AVR_IOPORT_OUTPUT (0x100) and other upper bits: logic level only.
	uint8_t old_level = !!(irq->value & 0xff);
	uint8_t new_level = !!(value & 0xff);
	int up = !old_level && new_level;
	int down = old_level && !new_level;

	uint8_t mode = avr_extint_get_mode(avr, p, irq->irq);

	switch (mode) {
		case 0: // Level triggered (low level) interrupt
			avr_extint_check_level(avr, p, irq->irq, value);
			break;
		case 1: // Toggle-triggered interrupt
			if (up || down)
				avr_raise_interrupt(avr, &p->eint[irq->irq].vector);
			break;
		case 2: // Falling edge triggered
			if (down)
				avr_raise_interrupt(avr, &p->eint[irq->irq].vector);
			break;
		case 3: // Rising edge trigggerd
			if (up)
				avr_raise_interrupt(avr, &p->eint[irq->irq].vector);
			break;
	}
}

static void
avr_extint_update_connection(
		avr_t * avr,
		avr_extint_t * p,
		int i)
{
	uint8_t bit = (uint8_t)(1u << i);
	uint8_t mode = avr_extint_get_mode(avr, p, i);
	uint8_t enabled = avr_regbit_get(avr, p->eint[i].vector.enable);
	int want_connected = (mode != 0) || enabled;

	/* Datasheet (e.g. ATmega328P 13.2.3): INTFn is always cleared while INTn
	 * is configured as a level interrupt, so a flag latched in an edge mode
	 * must not linger and block level triggering. */
	if (mode == 0)
		avr_regbit_clear(avr, p->eint[i].vector.raised);

	if (want_connected) {
		if (!(p->connected_mask & bit)) {
			if (!p->pin_irq[i])
				p->pin_irq[i] = avr_io_getirq(avr,
						p->eint[i].port_ioctl, p->eint[i].port_pin);
			if (p->pin_irq[i]) {
				p->io.irq[i].value = !!(p->pin_irq[i]->value & 0xff);
				avr_connect_irq(p->pin_irq[i], p->io.irq + i);
				p->connected_mask |= bit;
			}
		}
		if (mode == 0 && enabled) {
			/* Level mode: the pending state follows the pin level. A high
			 * pin drops a request latched in edge mode or before a
			 * disable. */
			int level = avr_extint_pin_level(avr, p, i);
			if (level >= 0)
				avr_extint_check_level(avr, p, i, (uint32_t)level);
		} else
			avr_extint_stop_poll(avr, p, bit);
	} else {
		if (p->connected_mask & bit) {
			if (p->pin_irq[i])
				avr_unconnect_irq(p->pin_irq[i], p->io.irq + i);
			p->connected_mask &= ~bit;
		}
		/* Disabled level interrupt: pin changes are no longer tracked, so a
		 * queued request must not survive until the next enable. */
		avr_clear_interrupt(avr, &p->eint[i].vector);
		avr_extint_stop_poll(avr, p, bit);
	}
}

static void
avr_extint_reg_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_extint_t * p = (avr_extint_t *)param;

	avr_core_watch_write(avr, addr, v);

	for (int i = 0; i < EXTINT_COUNT; i++) {
		if (!p->eint[i].port_ioctl)
			continue;
		if (p->eint[i].isc[0].reg == addr ||
		    p->eint[i].isc[1].reg == addr ||
		    p->eint[i].vector.enable.reg == addr) {
			avr_extint_update_connection(avr, p, i);
		}
	}
}

static void avr_extint_reset(avr_io_t * port)
{
	avr_extint_t * p = (avr_extint_t *)port;
	avr_t * avr = p->io.avr;

	p->poll_active_mask = 0;	// cycle timers were already wiped by avr_reset
	for (int i = 0; i < EXTINT_COUNT; i++) {
		if (p->eint[i].port_ioctl) {
			avr_irq_register_notify(p->io.irq + i, avr_extint_irq_notify, p);

			if (p->eint[i].isc[1].reg) // level triggering available
				p->eint[i].strict_lvl_trig = 1; // turn on repetitive level triggering by default
			avr_extint_update_connection(avr, p, i);
		}
	}
}

static const char * irq_names[EXTINT_COUNT] = {
	[EXTINT_IRQ_OUT_INT0] = "<int0",
	[EXTINT_IRQ_OUT_INT1] = "<int1",
	[EXTINT_IRQ_OUT_INT2] = "<int2",
	[EXTINT_IRQ_OUT_INT3] = "<int3",
	[EXTINT_IRQ_OUT_INT4] = "<int4",
	[EXTINT_IRQ_OUT_INT5] = "<int5",
	[EXTINT_IRQ_OUT_INT6] = "<int6",
	[EXTINT_IRQ_OUT_INT7] = "<int7",
};

static	avr_io_t	_io = {
	.kind = "extint",
	.reset = avr_extint_reset,
	.irq_names = irq_names,
};

static void
avr_extint_register_reg_once(
		avr_t * avr,
		avr_extint_t * p,
		avr_io_addr_t * seen,
		int * seen_count,
		avr_io_addr_t reg)
{
	if (!reg)
		return;
	for (int j = 0; j < *seen_count; j++) {
		if (seen[j] == reg)
			return;
	}
	seen[(*seen_count)++] = reg;
	avr_register_io_write(avr, reg, avr_extint_reg_write, p);
}

void avr_extint_init(avr_t * avr, avr_extint_t * p)
{
	avr_io_addr_t seen[EXTINT_COUNT * 3];
	int seen_count = 0;

	p->io = _io;

	avr_register_io(avr, &p->io);
	p->connected_mask = 0;
	p->poll_active_mask = 0;
	memset(p->pin_irq, 0, sizeof(p->pin_irq));
	for (int i = 0; i < EXTINT_COUNT; i++) {
		if (!p->eint[i].port_ioctl)
			continue;
		avr_register_vector(avr, &p->eint[i].vector);
		avr_extint_register_reg_once(avr, p, seen, &seen_count,
				p->eint[i].isc[0].reg);
		avr_extint_register_reg_once(avr, p, seen, &seen_count,
				p->eint[i].isc[1].reg);
		avr_extint_register_reg_once(avr, p, seen, &seen_count,
				p->eint[i].vector.enable.reg);
	}
	// allocate this module's IRQ

	avr_io_setirqs(&p->io, AVR_IOCTL_EXTINT_GETIRQ(), EXTINT_COUNT, NULL);
}

