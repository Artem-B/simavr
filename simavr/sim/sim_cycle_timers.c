/*
	sim_cycle_timers.c

	Copyright 2008-2012 Michel Pollet <buserror@gmail.com>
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

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_time.h"
#include "sim_cycle_timers.h"

#define DEFAULT_SLEEP_CYCLES 1000

/*
 * Active timers are stored contiguously in pool->timer_slots[0 .. count-1],
 * sorted in ascending order of `when` with FIFO tie-breaking for equal `when`.
 *
 * Linked-list compatibility invariant for callers/tests inspecting
 * pool->timer (e.g. `for (t = pool->timer; t; t = t->next)`):
 *   - count == 0: pool->timer == NULL, avr->next_timer_cycle == UINT64_MAX
 *   - count > 0 : pool->timer == &slots[0],
 *                 slots[i].next == &slots[i+1] for 0 <= i < count - 1,
 *                 slots[count - 1].next == NULL,
 *                 avr->next_timer_cycle == slots[0].when
 *   - pool->timer_free == (count < MAX_CYCLE_TIMERS ? &slots[count] : NULL)
 *
 * Moving entries only copies (when, timer, param) without disturbing .next,
 * so the linked-list pointers only need an O(1) boundary update when count
 * changes.
 */

void
avr_cycle_timer_reset(
		struct avr_t * avr)
{
	avr_cycle_timer_pool_t * pool = &avr->cycle_timers;
	memset(pool, 0, sizeof(*pool));
	pool->timer_free = &pool->timer_slots[0];
	pool->timer = NULL;
	avr->cycle_timer_count = 0;
	avr->cycle_timer_reserved = 0;
	avr->next_timer_cycle = UINT64_MAX;
	avr->batch_end_cycle = 0;
	avr->batch_tracked_limit = 0;
	avr->run_cycle_count = 1;
	// keep a limit the application set (a watchdog reset runs this too); a
	// new avr_t starts with 0
	if (!avr->run_cycle_limit)
		avr->run_cycle_limit = 1;
}

static inline avr_cycle_count_t
avr_cycle_timer_effective_limit(
		avr_t * avr)
{
	avr_cycle_count_t limit = avr->run_cycle_limit ? avr->run_cycle_limit : 1;
	if (avr->batch_end_cycle) {
		avr_cycle_count_t batch_rem = (avr->batch_end_cycle > avr->cycle) ?
				(avr->batch_end_cycle - avr->cycle) : 1;
		if (batch_rem < limit)
			limit = batch_rem;
	}
	return limit;
}

static inline avr_cycle_count_t
avr_cycle_timer_return_sleep_run_cycles_limited(
		avr_t * avr,
		avr_cycle_count_t sleep_cycle_count)
{
	// run_cycle_count is bound to run_cycle_limit (and active batch_end_cycle)
	// but NOT less than 1 cycle... this is not an error!.. unless you like deadlock.
	avr_cycle_count_t limit = avr_cycle_timer_effective_limit(avr);
	avr_cycle_count_t run_cycle_count = (limit >= sleep_cycle_count) ?
			sleep_cycle_count : limit;
	avr->run_cycle_count = run_cycle_count ? run_cycle_count : 1;

	// sleep cycles are returned unbounded thus preserving original behavior.
	return sleep_cycle_count;
}

/*
 * No cycle timer is pending. A sleeping core keeps the historical
 * DEFAULT_SLEEP_CYCLES sleep and run count. A running core has nothing that
 * could cut its run short, so let it use the full run_cycle_limit instead of
 * capping it at DEFAULT_SLEEP_CYCLES.
 */
static inline avr_cycle_count_t
avr_cycle_timer_return_idle_run_cycles(
		avr_t * avr)
{
	avr_cycle_count_t limit = avr_cycle_timer_effective_limit(avr);

	if (avr->state != cpu_Running && limit > DEFAULT_SLEEP_CYCLES)
		limit = DEFAULT_SLEEP_CYCLES;
	avr->run_cycle_count = limit;
	return DEFAULT_SLEEP_CYCLES;
}

static inline void
avr_cycle_timer_reset_sleep_run_cycles_limited(
		avr_t * avr)
{
	if (!avr->cycle_timer_count) {
		avr_cycle_timer_return_idle_run_cycles(avr);
		return;
	}
	avr_cycle_count_t sleep_cycle_count = (avr->next_timer_cycle > avr->cycle) ?
			(avr->next_timer_cycle - avr->cycle) : 0;

	avr_cycle_timer_return_sleep_run_cycles_limited(avr, sleep_cycle_count);
}

void
avr_cycle_timer_update_run_cycles(
		struct avr_t * avr)
{
	avr_cycle_timer_reset_sleep_run_cycles_limited(avr);
}

static inline void
avr_cycle_timer_insert_sorted(
		avr_cycle_timer_slot_t * slots,
		uint32_t count,
		avr_cycle_count_t abs_when,
		avr_cycle_timer_t timer,
		void * param)
{
	uint32_t i = count;
	while (i > 0 && slots[i - 1].when > abs_when) {
		slots[i].when  = slots[i - 1].when;
		slots[i].timer = slots[i - 1].timer;
		slots[i].param = slots[i - 1].param;
		i--;
	}
	slots[i].when  = abs_when;
	slots[i].timer = timer;
	slots[i].param = param;
}

static inline int
avr_cycle_timer_insert_new(
		avr_t * avr,
		avr_cycle_count_t abs_when,
		avr_cycle_timer_t timer,
		void * param,
		int check_reserved)
{
	avr_cycle_timer_pool_t * pool = &avr->cycle_timers;
	avr_cycle_timer_slot_t * slots = pool->timer_slots;
	uint32_t count = avr->cycle_timer_count;
	uint32_t used = count + (check_reserved ? avr->cycle_timer_reserved : 0);

	if (unlikely(used >= MAX_CYCLE_TIMERS)) {
		AVR_LOG(avr, LOG_ERROR, "CYCLE: %s: pool is full (%d)!\n", __func__, MAX_CYCLE_TIMERS);
		return 0;
	}

	avr_cycle_timer_insert_sorted(slots, count, abs_when, timer, param);
	if (count == 0) {
		pool->timer = &slots[0];
	} else {
		slots[count - 1].next = &slots[count];
	}
	slots[count].next = NULL;
	count++;
	avr->cycle_timer_count = count;
	pool->timer_free = (count < MAX_CYCLE_TIMERS) ? &slots[count] : NULL;
	avr->next_timer_cycle = slots[0].when;
	return 1;
}

static inline void
avr_cycle_timer_remove_at(
		avr_t * avr,
		uint32_t idx)
{
	avr_cycle_timer_pool_t * pool = &avr->cycle_timers;
	avr_cycle_timer_slot_t * slots = pool->timer_slots;
	uint32_t count = avr->cycle_timer_count - 1;

	for (uint32_t j = idx; j < count; j++) {
		slots[j].when  = slots[j + 1].when;
		slots[j].timer = slots[j + 1].timer;
		slots[j].param = slots[j + 1].param;
	}
	avr->cycle_timer_count = count;
	pool->timer_free = &slots[count];
	if (count == 0) {
		pool->timer = NULL;
		avr->next_timer_cycle = UINT64_MAX;
	} else {
		slots[count - 1].next = NULL;
		avr->next_timer_cycle = slots[0].when;
	}
}

void
avr_cycle_timer_register(
		avr_t * avr,
		avr_cycle_count_t when,
		avr_cycle_timer_t timer,
		void * param)
{
	avr_cycle_timer_slot_t * slots = avr->cycle_timers.timer_slots;
	uint32_t count = avr->cycle_timer_count;
	avr_cycle_count_t abs_when = avr->cycle + when;

	// If already scheduled, remove in-place and re-insert without changing count
	for (uint32_t idx = 0; idx < count; idx++) {
		if (slots[idx].timer == timer && slots[idx].param == param) {
			for (uint32_t j = idx; j + 1 < count; j++) {
				slots[j].when  = slots[j + 1].when;
				slots[j].timer = slots[j + 1].timer;
				slots[j].param = slots[j + 1].param;
			}
			avr_cycle_timer_insert_sorted(slots, count - 1, abs_when, timer, param);
			avr->next_timer_cycle = slots[0].when;
			avr_cycle_timer_reset_sleep_run_cycles_limited(avr);
			return;
		}
	}

	if (avr_cycle_timer_insert_new(avr, abs_when, timer, param, 1))
		avr_cycle_timer_reset_sleep_run_cycles_limited(avr);
}

void
avr_cycle_timer_register_usec(
		avr_t * avr,
		uint32_t when,
		avr_cycle_timer_t timer,
		void * param)
{
	avr_cycle_timer_register(avr, avr_usec_to_cycles(avr, when), timer, param);
}

void
avr_cycle_timer_cancel(
		avr_t * avr,
		avr_cycle_timer_t timer,
		void * param)
{
	avr_cycle_timer_slot_t * slots = avr->cycle_timers.timer_slots;
	uint32_t count = avr->cycle_timer_count;

	for (uint32_t idx = 0; idx < count; idx++) {
		if (slots[idx].timer == timer && slots[idx].param == param) {
			avr_cycle_timer_remove_at(avr, idx);
			if (idx == 0)
				avr_cycle_timer_reset_sleep_run_cycles_limited(avr);
			return;
		}
	}
}

/*
 * Check to see if a timer is present, if so, return the number (+1) of
 * cycles left for it to fire, and if not present, return zero
 */
avr_cycle_count_t
avr_cycle_timer_status(
		avr_t * avr,
		avr_cycle_timer_t timer,
		void * param)
{
	avr_cycle_timer_slot_t * slots = avr->cycle_timers.timer_slots;
	uint32_t count = avr->cycle_timer_count;

	for (uint32_t i = 0; i < count; i++) {
		if (slots[i].timer == timer && slots[i].param == param)
			return 1 + (slots[i].when - avr->cycle);
	}
	return 0;
}

/*
 * run through all the timers, call the ones that needs it,
 * clear the ones that wants it, and calculate the next
 * potential cycle we could sleep for...
 */
avr_cycle_count_t
avr_cycle_timer_process(
		avr_t * avr)
{
	avr_cycle_timer_slot_t * slots = avr->cycle_timers.timer_slots;

	if (likely(avr->cycle < avr->next_timer_cycle)) {
		if (!avr->cycle_timer_count)
			return avr_cycle_timer_return_idle_run_cycles(avr);
		return avr_cycle_timer_return_sleep_run_cycles_limited(
				avr, avr->next_timer_cycle - avr->cycle);
	}

	while (avr->cycle_timer_count) {
		avr_cycle_count_t when = slots[0].when;

		if (when > avr->cycle)
			return avr_cycle_timer_return_sleep_run_cycles_limited(avr, when - avr->cycle);

		avr_cycle_timer_t cb = slots[0].timer;
		void * param = slots[0].param;

		// Pop head before invoking callback so re-entrant register/cancel/reset is safe,
		// while reserving its slot so a full pool cannot starve periodic re-arming.
		avr_cycle_timer_remove_at(avr, 0);
		uint8_t prev_reserved = avr->cycle_timer_reserved;
		avr->cycle_timer_reserved = prev_reserved + 1;

		do {
			avr_cycle_count_t w = cb(avr, when, param);
			// Magic value to trigger a reset, used by watchdog and (one day)
			// brown-out code.
			if (w == TIMER_RESET) {
				avr_reset(avr);
				return 0;
			}
			// make sure the return value is either zero, or greater
			// than the last one to prevent infinite loop here
			when = w > when ? w : 0;
		} while (when && when <= avr->cycle);

		if (avr->cycle_timer_reserved > prev_reserved)
			avr->cycle_timer_reserved = prev_reserved;

		if (when) // reschedule then
			avr_cycle_timer_insert_new(avr, when, cb, param, 0);
	}

	// original behavior was to return 1000 cycles when no timers were present...
	// a running core may now batch up to run_cycle_limit, see
	// avr_cycle_timer_return_idle_run_cycles().
	return avr_cycle_timer_return_idle_run_cycles(avr);
}
