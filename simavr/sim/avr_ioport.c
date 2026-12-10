/*
	avr_ioport.c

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
#include "avr_ioport.h"
#include "sim_jit.h"

#define D(_w)

void
avr_ioport_irq_notify(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param);

static uint8_t
avr_ioport_read(
		struct avr_t * avr,
		avr_io_addr_t addr,
		void * param);

static inline int
_avr_ctz8(uint8_t v)
{
#ifdef __GNUC__
	return __builtin_ctz(v);
#else
	int i = 0;
	while (!(v & (1 << i)))
		i++;
	return i;
#endif
}

static void
avr_ioport_hook_change(
		struct avr_irq_t * irq,
		int hook_count,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;
	uint32_t idx = irq->irq;

	p->state_gen++;

	if (idx < IOPORT_IRQ_PIN_ALL) {
		uint8_t bit = (uint8_t)(1u << idx);
		if (_avr_irq_has_other_hooks(irq, avr_ioport_irq_notify, p))
			p->pin_ext_hooks |= bit;
		else
			p->pin_ext_hooks &= ~bit;

		uint8_t f = irq->flags;
		if ((f & IRQ_FLAG_NOT) || !(f & IRQ_FLAG_FILTERED))
			p->pin_special_flags |= bit;
		else
			p->pin_special_flags &= ~bit;
		/* Hooks or flags changed (possibly mid-raise, before the IRQ value
		 * is stored): pin_irq_val may be stale, so re-check the live value
		 * on the next update. */
		p->pin_init_mask |= bit;
	} else if (idx == IOPORT_IRQ_REG_PIN) {
		avr_t * avr = p->io.avr;
		if (hook_count > 0) {
			if (!p->pin_read_registered) {
				avr_register_io_read(avr, p->r_pin, avr_ioport_read, p);
				p->pin_read_registered = 1;
			}
		} else if (p->pin_read_registered) {
			avr_io_addr_t a = AVR_DATA_TO_IO(p->r_pin);
			if (avr->io[a].r.c == avr_ioport_read && avr->io[a].r.param == p) {
				avr->io[a].r.c = NULL;
				avr->io[a].r.param = NULL;
				avr_jit_invalidate(avr);
			}
			p->pin_read_registered = 0;
		}
	}
}

static void
avr_ioport_flag_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	// Clear interrupt if 1 is written to flag.

	if (avr_regbit_from_value(avr, p->pcint.raised, v))
		avr_clear_interrupt(avr, &p->pcint);
}

static int
avr_ioport_flag_bit_write(
		struct avr_t  * avr,
		uint8_t			bit,
		uint8_t			v,
		void		  * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	// Clear interrupt if 1 is written to flag.

	if (v)
		avr_clear_interrupt(avr, &p->pcint);
	return 1;
}

static uint8_t
avr_ioport_read(
		struct avr_t * avr,
		avr_io_addr_t addr,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;
	uint8_t ddr = avr->data[p->r_ddr];
	uint8_t v = (avr->data[p->r_pin] & ~ddr) | (avr->data[p->r_port] & ddr);

	avr->data[addr] = v;
	avr_raise_irq(p->io.irq + IOPORT_IRQ_REG_PIN, v);
	D(if (avr->data[addr] != v) printf("** PIN%c(%02x) = %02x\r\n", p->name, addr, v);)

	// made to trigger potential watchpoints
	v = avr_core_watch_read(avr, addr);
	return v;
}

static inline void
avr_ioport_check_pcint(
		avr_t * avr,
		avr_ioport_t * p,
		uint8_t toggled_mask)
{
	if (!toggled_mask || !p->r_pcint)
		return;

	int raisedata = avr->data[p->r_pcint];
	uint8_t uiRegMask = p->mask;
	int8_t iShift = p->shift;

	if (uiRegMask) // If mask is 0, do nothing (backwards compat)
		raisedata &= uiRegMask; // Mask off

	if (iShift > 0) // Shift data if necessary for alignment.
		raisedata <<= iShift;
	else if (iShift < 0)
		raisedata >>= -iShift;

	if (raisedata & toggled_mask)
		avr_raise_interrupt(avr, &p->pcint);
}

static inline uint8_t
avr_ioport_compute_active(
		avr_t * avr,
		avr_ioport_t * p,
		uint8_t ddr,
		uint8_t port,
		uint8_t * out_vals_p)
{
	uint8_t active = ddr;
	uint8_t out_vals = port & ddr;
	if (!avr->options.no_pullups) {
		uint8_t pull_mask = p->external.pull_mask;
		uint8_t ext_in = pull_mask & ~ddr;
		active |= ext_in;
		out_vals |= p->external.pull_value & ext_in;
		if (!p->pud.reg || avr_regbit_get(avr, p->pud) == 0) {
			uint8_t int_pull = port & ~(ddr | pull_mask);
			active |= int_pull;
			out_vals |= int_pull;
		}
	}
	*out_vals_p = out_vals;
	return active;
}

static inline void
_avr_ioport_set_pin_val(
		avr_ioport_t * p,
		int i,
		uint8_t v)
{
	uint8_t bit = (uint8_t)(1u << i);
	p->pin_irq_val = v ? (p->pin_irq_val | bit) : (p->pin_irq_val & ~bit);
}

/*
 * Applies IRQ_FLAG_FILTERED / IRQ_FLAG_INIT for pin IRQ 'i' about to be set
 * to 'val'. Returns 0 (and syncs the cache) if the raise would be filtered.
 */
static inline int
_avr_ioport_pin_needs_raise(
		avr_ioport_t * p,
		avr_irq_t * pin_irq,
		int i,
		uint32_t val)
{
	uint8_t flags = pin_irq->flags;
	p->pin_init_mask &= ~(1u << i);
	if (pin_irq->value == val && (flags & IRQ_FLAG_FILTERED) &&
			!(flags & IRQ_FLAG_INIT)) {
		_avr_ioport_set_pin_val(p, i, val);
		return 0;
	}
	pin_irq->flags = flags & ~IRQ_FLAG_INIT;
	return 1;
}

/*
 * Returns the active pins whose IRQ must be (re)raised for 'out_vals'.
 * pin_irq_val is only trusted for pins that have neither external hooks nor
 * prior external raises: a hook (or PCINT vector callback) may re-enter
 * avr_ioport_update_irqs during an external avr_raise_irq before that raise
 * stores the new IRQ value, so those pins are compared live instead.
 */
static inline uint8_t
_avr_ioport_pins_to_raise(
		avr_ioport_t * p,
		uint8_t active,
		uint8_t out_vals)
{
	avr_irq_t * irqs = p->io.irq;
	uint8_t hooked = p->pin_ext_hooks | p->pin_ext_driven;
	uint8_t changed = (((out_vals ^ p->pin_irq_val) | p->pin_init_mask) & ~hooked) |
			p->pin_special_flags;

	for (uint8_t todo = active & hooked & ~changed; todo;
			todo &= (uint8_t)(todo - 1u)) {
		int i = _avr_ctz8(todo);
		if (irqs[i].value != ((out_vals >> i) & 1u) ||
				(irqs[i].flags & IRQ_FLAG_INIT))
			changed |= (uint8_t)(1u << i);
	}
	return active & changed;
}

static void
avr_ioport_update_irqs(
		avr_ioport_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t ddr = avr->data[p->r_ddr];
	uint8_t port = avr->data[p->r_port];
	avr_irq_t * irqs = p->io.irq;

	// Set the PORT value if the pin is marked as output
	// otherwise, if there is an 'external' pullup, set it
	// otherwise, if the PORT pin was 1 to indicate an
	// internal pullup, set that.

	uint8_t out_vals;
	uint8_t active = avr_ioport_compute_active(avr, p, ddr, port, &out_vals);
	uint8_t changed = _avr_ioport_pins_to_raise(p, active, out_vals);

	if (likely(!(changed & (p->pin_ext_hooks | p->pin_special_flags)))) {
		// Fast path: no external hooks or special flags on any changed pin,
		// so no re-entrancy is possible. Update pin IRQs, then r_pin and
		// PCINT once, without the avr_ioport_irq_notify self-loop.
		uint8_t toggled = 0, updated_mask = 0;

		for (uint8_t todo = changed; todo; todo &= (uint8_t)(todo - 1u)) {
			int i = _avr_ctz8(todo);
			uint8_t bit = (uint8_t)(1u << i);
			uint32_t val = (out_vals >> i) & 1u;
			uint32_t old_val = irqs[i].value;

			if (unlikely(irqs[i].flags & IRQ_FLAG_STRONG) ||
					!_avr_ioport_pin_needs_raise(p, irqs + i, i, val))
				continue;
			irqs[i].value = val;
			_avr_ioport_set_pin_val(p, i, val);
			updated_mask |= bit;
			if (!val != !(old_val & 0xff))
				toggled |= bit;
		}

		uint8_t old_pin = avr->data[p->r_pin];
		uint8_t new_pin = (old_pin & ~updated_mask) | (out_vals & updated_mask);
		new_pin = (port & ddr) | (new_pin & ~ddr);
		if (new_pin != old_pin)
			avr_core_watch_write(avr, p->r_pin, new_pin);

		if (unlikely(toggled))
			avr_ioport_check_pcint(avr, p, toggled);
	} else {
		// General path: reuse the active/out_vals/changed already computed
		// above and only rescan remaining pins when a hook/callback could have
		// invalidated them. state_gen covers port/DDR writes, hook/flag
		// changes, pin IRQ notifies, resets, and SET_EXTERNAL; the direct
		// comparisons cover raw PORT/PUD/no_pullups writes. pin_notify_busy
		// forces a rescan when a higher pin's avr_ioport_irq_notify is already
		// on the call stack (hook->busy != 0), where a nested avr_raise_irq on
		// that pin skips avr_ioport_irq_notify and mutates irq->value without
		// bumping state_gen. Raw external irq->value writes and unregistering
		// the internal avr_ioport_irq_notify hook are out of contract. DDR
		// stays the value seen on entry, as in the original per-pin raise
		// loop; the re-entrant write's own update handles a DDR change.
		uint8_t done = 0;
		uint8_t todo = changed;
		uint8_t pud_val = p->pud.reg ? avr->data[p->pud.reg] : 0;
		uint8_t no_pullups = avr->options.no_pullups;

		while (todo) {
			int i = _avr_ctz8(todo);
			uint8_t bit = (uint8_t)(1u << i);
			todo &= (uint8_t)~bit;
			done |= (uint8_t)((2u << i) - 1u);

			avr_irq_t * pin_irq = irqs + i;
			if (pin_irq->flags & IRQ_FLAG_STRONG)
				continue;
			uint32_t output = (out_vals >> i) & 1u;
			if (pin_irq->flags & IRQ_FLAG_NOT)
				output = !output;
			uint32_t old_val = pin_irq->value;
			if (!_avr_ioport_pin_needs_raise(p, pin_irq, i, output))
				continue;

			uint32_t gen = p->state_gen;

			uint8_t old_pin = avr->data[p->r_pin];
			uint8_t new_pin = (old_pin & ~bit) | (output ? bit : 0);
			// PINx follows the live DDR, which a nested update may have changed
			uint8_t pin_ddr = avr->data[p->r_ddr];
			new_pin = (port & pin_ddr) | (new_pin & ~pin_ddr);
			if (new_pin != old_pin)
				avr_core_watch_write(avr, p->r_pin, new_pin);

			if (!output != !(old_val & 0xff))
				avr_ioport_check_pcint(avr, p, bit);

			_avr_ioport_set_pin_val(p, i, output);
			if (p->pin_ext_hooks & bit) {
				_avr_raise_irq_float_hooks_skip(pin_irq, output,
						!!(pin_irq->flags & IRQ_FLAG_FLOATING),
						avr_ioport_irq_notify, p);
				// Re-sync cache in case a hook stopped or re-entrantly changed the pin
				_avr_ioport_set_pin_val(p, i, !!(pin_irq->value & 0xff));
				if (pin_irq->value > 1)
					p->pin_init_mask |= bit;
			} else
				pin_irq->value = output;

			if (done != 0xff && unlikely(p->state_gen != gen ||
					(p->pin_notify_busy & ~done) ||
					avr->data[p->r_port] != port ||
					(p->pud.reg && avr->data[p->pud.reg] != pud_val) ||
					avr->options.no_pullups != no_pullups)) {
				port = avr->data[p->r_port];
				if (p->pud.reg)
					pud_val = avr->data[p->pud.reg];
				no_pullups = avr->options.no_pullups;
				active = avr_ioport_compute_active(avr, p, ddr, port, &out_vals);
				todo = _avr_ioport_pins_to_raise(p, active & ~done, out_vals);
			}
		}

		ddr = avr->data[p->r_ddr];
		uint8_t cur_pin = avr->data[p->r_pin];
		uint8_t final_pin = (cur_pin & ~ddr) | (avr->data[p->r_port] & ddr);
		if (unlikely(final_pin != cur_pin))
			avr_core_watch_write(avr, p->r_pin, final_pin);
	}

	uint8_t pin = (avr->data[p->r_pin] & ~ddr) | (avr->data[p->r_port] & ddr);
	pin = (pin & ~p->external.pull_mask) | p->external.pull_value;
	avr_raise_irq(irqs + IOPORT_IRQ_PIN_ALL, pin);
}

static void
avr_ioport_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	p->state_gen++;
	D(if (avr->data[addr] != v) printf("** PORT%c(%02x) = %02x\r\n", p->name, addr, v);)
	avr_core_watch_write(avr, addr, v);
	avr_raise_irq(p->io.irq + IOPORT_IRQ_REG_PORT, v);
	avr_ioport_update_irqs(p);
}

/*
 * This is a reasonably new behaviour for the io-ports.
 * Writing 1's to the PIN register toggles the PORT equivalent bit
 * (regardless of direction).  Single bit writes need special treatment.
 */

static void
avr_ioport_pin_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	avr_ioport_write(avr, p->r_port, avr->data[p->r_port] ^ v, param);
}

static int
avr_ioport_pin_bit_write(struct avr_t *avr,
						 uint8_t       bit,
						 uint8_t	   v,
						 void         *param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	if (v)
		avr_ioport_write(avr, p->r_port,
						 avr->data[p->r_port] ^ (1 << bit), param);
	return 1; // Done it.
}

/*
 * This is a the callback for the DDR register. There is nothing much to do here, apart
 * from triggering an IRQ in case any 'client' code is interested in the information,
 * and restoring all PIN bits marked as output to PORT values.
 */
static void
avr_ioport_ddr_write(
		struct avr_t * avr,
		avr_io_addr_t addr,
		uint8_t v,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;

	p->state_gen++;
	D(if (avr->data[addr] != v) printf("** DDR%c(%02x) = %02x\r\n", p->name, addr, v);)
	avr_raise_irq(p->io.irq + IOPORT_IRQ_DIRECTION_ALL, v);
	avr_core_watch_write(avr, addr, v);
	avr_ioport_update_irqs(p);
}

/*
 * this is our "main" pin change callback, it can be triggered by either the
 * AVR code, or any external piece of code that see fit to do it.
 * Either way, this will raise pin change interrupts, if needed
 */
static void
avr_ioport_irq_notify_body(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;
	avr_t        * avr = p->io.avr;
	uint32_t       raw_value = value;
	int            output = value & AVR_IOPORT_OUTPUT;
	uint8_t        ddr = avr->data[p->r_ddr];
	uint8_t        mask, new_pin, old_value;

	p->state_gen++;

	if (irq->irq == IOPORT_IRQ_PIN_ALL_IN)
		mask = 0xff;
	else {
		mask = (1 << irq->irq);
		p->pin_ext_driven |= mask;
	}
	value &= 0xff;
	if (value && irq->irq != IOPORT_IRQ_PIN_ALL_IN)
		value = mask;
	new_pin = (avr->data[p->r_pin] & ~mask) | (value & mask);
	new_pin = (avr->data[p->r_port] & ddr) | (new_pin & ~ddr);
	old_value = irq->value;

	if (output) {
		uint8_t new_out;

		new_out = (avr->data[p->r_port] & ~mask) | value;
		if (mask & ddr) {
			// If the IRQ was marked as Output, do the IO write.

			// avr_ioport_update_irqs() keeps r_pin coherent; do not write
			// back new_pin, it was computed before PORT changed.
			avr_ioport_write(avr, p->r_port, new_out, p);
		} else {
			/* Set the PORT register so the output will be visible
			 * when the corresponding DDR bit is set.
			 * Real hardware does not do this.
			 */

			avr->data[p->r_port] = new_out;
			irq->flags |= IRQ_FLAG_NTF_STOP; // Stop further processing of IRQ.
			return;
		}
	} else {
		// Set the real PIN bit.

		if (irq->irq == IOPORT_IRQ_PIN_ALL_IN) {
			p->irqing = 1;
			for (int i = 0; i < 8; ++i)
				avr_raise_irq(p->io.irq + i, (new_pin >> i) & 1);
			avr_raise_irq(p->io.irq + IOPORT_IRQ_PIN_ALL, new_pin);
			p->irqing = 0;
			// Hooks may have changed PORT/DDR: re-derive the output bits.
			ddr = avr->data[p->r_ddr];
			new_pin = (avr->data[p->r_port] & ddr) | (new_pin & ~ddr);
		}
		avr_core_watch_write(avr, p->r_pin, new_pin);

		/* BUG: If DDR bit is set here, there should be no
		 * interrupt.  But a spurious IRQ call by the user
		 * is indistinguishable from an internal one
		 * caused by writing the output port register and
		 * that should cause an interrupt. Doh!
		 */
	}

	if (irq->irq < IOPORT_IRQ_PIN_ALL) {
		_avr_ioport_set_pin_val(p, irq->irq, value);
		if (raw_value > 1)
			p->pin_init_mask |= mask;
		else
			p->pin_init_mask &= ~mask;
	}

	if (p->r_pcint) {
		// Ignore lingering copy of AVR_IOPORT_OUTPUT, or
		// differing non-zero values.

		if (!value == !(old_value & 0xff))
			return;

		// if the pcint bit is on, try to raise it
		avr_ioport_check_pcint(avr, p, mask);
	}
}

void
avr_ioport_irq_notify(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param)
{
	avr_ioport_t * p = (avr_ioport_t *)param;
	uint8_t notify_bit = (irq->irq < IOPORT_IRQ_PIN_ALL) ?
			(uint8_t)(1u << irq->irq) : 0;

	p->pin_notify_busy |= notify_bit;
	avr_ioport_irq_notify_body(irq, value, param);
	p->pin_notify_busy &= (uint8_t)~notify_bit;
}

static void
avr_ioport_reset(
		avr_io_t * port)
{
	avr_ioport_t * p = (avr_ioport_t *)port;
	avr_t * avr = p->io.avr;

	p->state_gen++;

	if (p->io.irq) { // PORTA is dummy in atmega8
		for (int i = 0; i < IOPORT_IRQ_PIN_ALL; i++)
			avr_irq_register_notify(p->io.irq + i, avr_ioport_irq_notify, p);
		avr_irq_register_notify(p->io.irq + IOPORT_IRQ_PIN_ALL_IN,
								avr_ioport_irq_notify, p);

		// Sync externally pulled input pins after register_notify (which
		// zeroes values while resetting) so IRQ values match r_pin below.
		if (!avr->options.no_pullups) {
			uint8_t ext_in = p->external.pull_mask & ~avr->data[p->r_ddr];
			for (uint8_t todo = ext_in; todo; todo &= (uint8_t)(todo - 1u)) {
				int i = _avr_ctz8(todo);
				if (!(p->io.irq[i].flags & IRQ_FLAG_STRONG))
					p->io.irq[i].value = (p->external.pull_value >> i) & 1;
			}
		}
		p->pin_irq_val = 0;
		p->pin_init_mask = 0;
		p->pin_special_flags = 0;
		p->pin_ext_driven = 0;
		for (int i = 0; i < IOPORT_IRQ_PIN_ALL; i++) {
			uint8_t bit = (uint8_t)(1u << i);
			uint8_t f = p->io.irq[i].flags;
			if (p->io.irq[i].value & 0xff)
				p->pin_irq_val |= bit;
			if (p->io.irq[i].value > 1 || (f & IRQ_FLAG_INIT))
				p->pin_init_mask |= bit;
			if ((f & IRQ_FLAG_NOT) || !(f & IRQ_FLAG_FILTERED))
				p->pin_special_flags |= bit;
		}
	}
	if (p->external.pull_mask && !avr->options.no_pullups) {
		uint8_t ext_val = p->external.pull_value & p->external.pull_mask;
		if (avr->data[p->r_pin] != ext_val)
			avr_core_watch_write(avr, p->r_pin, ext_val);
	}
}

static int
avr_ioport_ioctl(
		struct avr_io_t * port,
		uint32_t ctl,
		void * io_param)
{
	avr_ioport_t * p = (avr_ioport_t *)port;
	avr_t * avr = p->io.avr;
	int res = -1;

	// all IOCTls require some sort of valid parameter, bail if not
	if (!io_param)
		return -1;

	switch(ctl) {
		case AVR_IOCTL_IOPORT_GETIRQ_REGBIT: {
			avr_ioport_getirq_t * r = (avr_ioport_getirq_t*)io_param;

			if (r->bit.reg == p->r_port || r->bit.reg == p->r_pin || r->bit.reg == p->r_ddr) {
				// it's us ! check the special case when the "all pins" irq is requested
				int o = 0;
				if (r->bit.mask == 0xff)
					r->irq[o++] = &p->io.irq[IOPORT_IRQ_PIN_ALL];
				else {
					// otherwise fill up the ones needed
					for (int bi = 0; bi < 8; bi++)
						if (r->bit.mask & (1 << bi))
							r->irq[o++] = &p->io.irq[r->bit.bit + bi];
				}
				if (o < 8)
					r->irq[o] = NULL;
				return o;
			}
		}	break;
		default: {
			/*
			 * Return the port state if the IOCTL matches us.
			 */
			if (ctl == AVR_IOCTL_IOPORT_GETSTATE(p->name)) {
				avr_ioport_state_t state = {
					.name = p->name,
					.port = avr->data[p->r_port],
					.ddr = avr->data[p->r_ddr],
					.pin = avr->data[p->r_pin],
				};
				if (io_param)
					*((avr_ioport_state_t*)io_param) = state;
				res = 0;
			}
			/*
			 * Set the default IRQ values when pin is set as input
			 */
			if (ctl == AVR_IOCTL_IOPORT_SET_EXTERNAL(p->name) &&
				!avr->options.no_pullups) {
				avr_ioport_external_t * m = (avr_ioport_external_t*)io_param;
				p->external.pull_mask = m->mask;
				p->external.pull_value = m->value;
				p->state_gen++;
				// Propagate the new pull levels through the pin IRQs so their
				// values, pin_irq_val and any connected hooks (extint, timer
				// ICP, ...) follow the real pin level; a later raise of the
				// opposite level is then not dropped by IRQ_FLAG_FILTERED.
				avr_ioport_update_irqs(p);
				uint8_t ddr = avr->data[p->r_ddr];
				uint8_t ext_in = p->external.pull_mask & ~ddr;
				if (ext_in) {
					uint8_t old_pin = avr->data[p->r_pin];
					uint8_t new_pin = (old_pin & ~ext_in) |
							(p->external.pull_value & ext_in);
					if (new_pin != old_pin)
						avr_core_watch_write(avr, p->r_pin, new_pin);
				}
				res = 0;
			}
		}
	}

	return res;
}

static const char * irq_names[IOPORT_IRQ_COUNT] = {
	[IOPORT_IRQ_PIN0] = "=pin0",
	[IOPORT_IRQ_PIN1] = "=pin1",
	[IOPORT_IRQ_PIN2] = "=pin2",
	[IOPORT_IRQ_PIN3] = "=pin3",
	[IOPORT_IRQ_PIN4] = "=pin4",
	[IOPORT_IRQ_PIN5] = "=pin5",
	[IOPORT_IRQ_PIN6] = "=pin6",
	[IOPORT_IRQ_PIN7] = "=pin7",
	[IOPORT_IRQ_PIN_ALL] = "8>all",
	[IOPORT_IRQ_PIN_ALL_IN] = "8<all_in",
	[IOPORT_IRQ_DIRECTION_ALL] = "8>ddr",
	[IOPORT_IRQ_REG_PORT] = "8>port",
	[IOPORT_IRQ_REG_PIN] = "8>pin",
};

static	avr_io_t	_io = {
	.kind = "port",
	.reset = avr_ioport_reset,
	.ioctl = avr_ioport_ioctl,
	.irq_names = irq_names,
};

void avr_ioport_init(avr_t * avr, avr_ioport_t * p)
{
	if (!p->r_port) {
		AVR_LOG(avr, LOG_TRACE, "Skipping PORT%c for core %s.\n",
				p->name, avr->mmcu);
		return;
	}
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->pcint);
	// allocate this module's IRQ
	avr_io_setirqs(&p->io, AVR_IOCTL_IOPORT_GETIRQ(p->name), IOPORT_IRQ_COUNT, NULL);

	for (int i = 0; i < IOPORT_IRQ_REG_PIN; i++) {
		p->io.irq[i].flags |= IRQ_FLAG_FILTERED;
		if (i < IOPORT_IRQ_PIN_ALL)
			p->io.irq[i].flags &= ~IRQ_FLAG_INIT;
	}
	p->pin_ext_hooks = 0;
	p->pin_irq_val = 0;
	p->pin_init_mask = 0;
	p->pin_special_flags = 0;
	p->pin_read_registered = 0;
	p->pin_ext_driven = 0;
	p->pin_notify_busy = 0;
	p->state_gen = 0;
	_avr_irq_set_hook_change_cb(p->io.irq, IOPORT_IRQ_COUNT,
			avr_ioport_hook_change, p);

	avr_register_io_write(avr, p->r_port, avr_ioport_write, p);
	// r_pin read handler is registered lazily when IOPORT_IRQ_REG_PIN is hooked
	avr_register_io_write(avr, p->r_pin, avr_ioport_pin_write, p);
	if (p->r_pin < 64) // FIX ME
		avr_register_io_bit_write(avr, p->r_pin, avr_ioport_pin_bit_write, p);
	avr_register_io_write(avr, p->r_ddr, avr_ioport_ddr_write, p);
	if (p->pcint.raised.reg) {
		if (p->pcint.raised.reg < 64) {
			avr_register_single_io_bit_write(avr, p->pcint.raised.reg,
											 p->pcint.raised.bit,
											 avr_ioport_flag_bit_write, p);
		}
		avr_register_io_write(avr, p->pcint.raised.reg,
							  avr_ioport_flag_write, p);
	}
}
