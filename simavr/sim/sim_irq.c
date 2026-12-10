/*
	sim_irq.c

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

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#ifndef SIMAVR_INTERNAL
#define SIMAVR_INTERNAL
#endif
#include "sim_avr.h"

// internal structure for a hook, never seen by the notify procs
typedef struct avr_irq_hook_t {
	struct avr_irq_hook_t * next;
	int busy;	// prevent reentrance of callbacks

	struct avr_irq_t * chain;	// raise the IRQ on this too - optional if "notify" is on
	avr_irq_notify_t notify;	// called when IRQ is raised - optional if "chain" is on
	void * param;				// "notify" parameter
} avr_irq_hook_t;

typedef struct avr_irq_watcher_t {
	struct avr_irq_watcher_t * next;
	avr_irq_t * base;
	uint32_t count;
	avr_irq_hook_change_t cb;
	void * param;
} avr_irq_watcher_t;

static inline avr_t *
_avr_irq_owner(const avr_irq_t * irq)
{
	return (irq && irq->pool) ? irq->pool->avr : NULL;
}

// Range test via uintptr_t: relational compares across unrelated objects are UB.
static inline int
_avr_irq_in_range(const avr_irq_t * irq, const avr_irq_t * base, uint32_t count)
{
	return (uintptr_t)irq - (uintptr_t)base < (uintptr_t)count * sizeof(avr_irq_t);
}

void
_avr_irq_set_hook_change_cb(
		avr_irq_t * irq,
		uint32_t count,
		avr_irq_hook_change_t cb,
		void * param)
{
	avr_t * avr = _avr_irq_owner(irq);
	if (!avr || !count || !cb)
		return;
	for (avr_irq_watcher_t * w = avr->irq_watchers; w; w = w->next)
		if (w->base == irq && w->count == count && w->cb == cb && w->param == param)
			return;	// already there
	avr_irq_watcher_t * w = malloc(sizeof(*w));
	if (!w)
		return;
	w->base = irq;
	w->count = count;
	w->cb = cb;
	w->param = param;
	w->next = avr->irq_watchers;
	avr->irq_watchers = w;
}

static void
_avr_irq_notify_watchers(avr_irq_t * irq)
{
	avr_t * avr = _avr_irq_owner(irq);
	if (!avr || !avr->irq_watchers)
		return;
	for (avr_irq_watcher_t * w = avr->irq_watchers, * next; w; w = next) {
		next = w->next;
		if (_avr_irq_in_range(irq, w->base, w->count)) {
			int count = 0;
			for (avr_irq_hook_t * h = irq->hook; h; h = h->next)
				count++;
			w->cb(irq, count, w->param);
		}
	}
}

static void
_avr_irq_remove_watchers(avr_irq_t * irq, uint32_t count)
{
	avr_t * avr = _avr_irq_owner(irq);
	if (!avr)
		return;
	avr_irq_watcher_t ** pp = (avr_irq_watcher_t **)&avr->irq_watchers;
	while (*pp) {
		avr_irq_watcher_t * w = *pp;
		if (_avr_irq_in_range(w->base, irq, count)) {
			*pp = w->next;
			free(w);
		} else {
			pp = &w->next;
		}
	}
}

void
_avr_irq_free_watchers(avr_t * avr)
{
	if (!avr)
		return;
	avr_irq_watcher_t * w = avr->irq_watchers;
	while (w) {
		avr_irq_watcher_t * next = w->next;
		free(w);
		w = next;
	}
	avr->irq_watchers = NULL;
}

int
_avr_irq_has_other_hooks(
		const avr_irq_t * irq,
		avr_irq_notify_t skip_notify,
		void * skip_param)
{
	if (!irq)
		return 0;
	for (avr_irq_hook_t * hook = irq->hook; hook; hook = hook->next) {
		if (!(hook->notify == skip_notify && hook->param == skip_param))
			return 1;
	}
	return 0;
}

static void
_avr_irq_pool_add(
		avr_irq_pool_t * pool,
		avr_irq_t * irq)
{
	int insert = 0;
	/* lookup a slot */
	for (; insert < pool->count && pool->irq[insert]; insert++)
		;
	if (insert == pool->count) {
		if ((pool->count & 0xf) == 0) {
			pool->irq = (avr_irq_t**)realloc(pool->irq,
					(pool->count + 16) * sizeof(avr_irq_t *));
		}
		pool->count++;
	}
	pool->irq[insert] = irq;
	irq->pool = pool;
}

static void
_avr_irq_pool_remove(
		avr_irq_pool_t * pool,
		avr_irq_t * irq)
{
	for (int i = 0; i < pool->count; i++)
		if (pool->irq[i] == irq) {
			pool->irq[i] = 0;
			return;
		}
}

void
avr_init_irq(
		avr_irq_pool_t * pool,
		avr_irq_t * irq,
		uint32_t base,
		uint32_t count,
		const char ** names /* optional */)
{
	memset(irq, 0, sizeof(avr_irq_t) * count);

	for (int i = 0; i < count; i++) {
		irq[i].irq = base + i;
		irq[i].flags = IRQ_FLAG_INIT;
		if (pool)
			_avr_irq_pool_add(pool, &irq[i]);
		if (names && names[i])
			irq[i].name = strdup(names[i]);
		else {
			printf("WARNING %s() with NULL name for irq %d.\n", __func__, irq[i].irq);
		}
	}
}

avr_irq_t *
avr_alloc_irq(
		avr_irq_pool_t * pool,
		uint32_t base,
		uint32_t count,
		const char ** names /* optional */)
{
	avr_irq_t * irq = (avr_irq_t*)malloc(sizeof(avr_irq_t) * count);
	avr_init_irq(pool, irq, base, count, names);
	for (int i = 0; i < count; i++)
		irq[i].flags |= IRQ_FLAG_ALLOC;
	return irq;
}

static avr_irq_hook_t *
_avr_alloc_irq_hook(
		avr_irq_hook_t ** parent)
{
	avr_irq_hook_t *hook = malloc(sizeof(avr_irq_hook_t));
	memset(hook, 0, sizeof(avr_irq_hook_t));
	if (*parent)
		(*parent)->next = hook;
	else
		(*parent) = hook;
	return hook;
}

void
avr_free_irq(
		avr_irq_t * irq,
		uint32_t count)
{
	if (!irq || !count)
		return;
	_avr_irq_remove_watchers(irq, count);
	for (int i = 0; i < count; i++) {
		avr_irq_t * iq = irq + i;
		if (iq->pool)
			_avr_irq_pool_remove(iq->pool, iq);
		if (iq->name)
			free((char*)iq->name);
		iq->name = NULL;
		// purge hooks
		avr_irq_hook_t *hook = iq->hook;
		while (hook) {
			avr_irq_hook_t * next = hook->next;
			free(hook);
			hook = next;
		}
		iq->hook = NULL;
	}
	// if that irq list was allocated by us, free it
	if (irq->flags & IRQ_FLAG_ALLOC)
		free(irq);
}

void
avr_irq_register_notify(
		avr_irq_t * irq,
		avr_irq_notify_t notify,
		void * param)
{
	if (!irq || !notify)
		return;

	avr_irq_hook_t *hook = irq->hook;
	if (!hook) {
		hook = _avr_alloc_irq_hook(&(irq->hook));
	} else {
		do {
			if (hook->notify == notify && hook->param == param) {
				avr_t * avr = _avr_irq_owner(irq);
				if (avr && avr->resetting) {
					irq->value = 0;
					irq->flags |= IRQ_FLAG_INIT;
					_avr_irq_notify_watchers(irq);
				}
				return;	// already there
			}
			if (!hook->next)
				break;
			hook = hook->next;
		} while (1);
		hook = _avr_alloc_irq_hook(&hook);
	}
	hook->notify = notify;
	hook->param = param;
	_avr_irq_notify_watchers(irq);
}

void
avr_irq_unregister_notify(
		avr_irq_t * irq,
		avr_irq_notify_t notify,
		void * param)
{
	avr_irq_hook_t *hook, *prev;
	if (!irq || !notify)
		return;

	hook = irq->hook;
	prev = NULL;
	while (hook) {
		if (hook->notify == notify && hook->param == param) {
			if ( prev )
				prev->next = hook->next;
			else
				irq->hook = hook->next;
			free(hook);
			_avr_irq_notify_watchers(irq);
			return;
		}
		prev = hook;
		hook = hook->next;
	}
}

static inline void
_avr_raise_irq_hooks(
		avr_irq_t * irq,
		uint32_t output,
		int floating,
		avr_irq_notify_t skip_notify,
		void * skip_param)
{
	avr_irq_hook_t *hook = irq->hook;
	while (hook) {
		avr_irq_hook_t * next = hook->next;
			// prevents reentrance / endless calling loops
		if (hook->busy == 0 &&
				!(skip_notify && hook->notify == skip_notify &&
				  hook->param == skip_param)) {
			hook->busy++;
			if (hook->notify) {
				hook->notify(irq, output, hook->param);
				if (irq->flags & IRQ_FLAG_NTF_STOP) {
					irq->flags &= ~IRQ_FLAG_NTF_STOP;
					hook->busy--;
					return; //Stop immediately, leaving irq->value untouched
				}
			} else if (hook->chain) {
				avr_raise_irq_float(hook->chain, output, floating);
			}
			hook->busy--;
		}
		hook = next;
	}
	// the value is set after the callbacks are called, so the callbacks
	// can themselves compare for old/new values between their parameter
	// they are passed (new value) and the previous irq->value
	irq->value = output;
}

void
_avr_raise_irq_float_hooks(
		avr_irq_t * irq,
		uint32_t output,
		int floating)
{
	_avr_raise_irq_hooks(irq, output, floating, NULL, NULL);
}

void
_avr_raise_irq_float_hooks_skip(
		avr_irq_t * irq,
		uint32_t output,
		int floating,
		avr_irq_notify_t skip_notify,
		void * skip_param)
{
	_avr_raise_irq_hooks(irq, output, floating, skip_notify, skip_param);
}

void
(avr_raise_irq_float)(
		avr_irq_t * irq,
		uint32_t value,
		int floating)
{
	_avr_raise_irq_float_inline(irq, value, floating);
}

void
(avr_raise_irq)(
		avr_irq_t * irq,
		uint32_t value)
{
	_avr_raise_irq_inline(irq, value);
}

void
avr_connect_irq(
		avr_irq_t * src,
		avr_irq_t * dst)
{
	if (!src || !dst || src == dst) {
		fprintf(stderr, "error: %s invalid irq %p/%p", __FUNCTION__, src, dst);
		return;
	}
	avr_irq_hook_t *hook = src->hook;
	if (!hook) {
		hook = _avr_alloc_irq_hook(&(src->hook));
	} else {
		do {
			if (hook->chain == dst)
				return;	// already there
			if (!hook->next)
				break;
			hook = hook->next;
		} while (1);
		hook = _avr_alloc_irq_hook(&hook);
	}
	hook->chain = dst;
	_avr_irq_notify_watchers(src);
}

void
avr_unconnect_irq(
		avr_irq_t * src,
		avr_irq_t * dst)
{
	avr_irq_hook_t *hook, *prev;

	if (!src || !dst || src == dst) {
		fprintf(stderr, "error: %s invalid irq %p/%p", __FUNCTION__, src, dst);
		return;
	}
	hook = src->hook;
	prev = NULL;
	while (hook) {
		if (hook->chain == dst) {
			if ( prev )
				prev->next = hook->next;
			else
				src->hook = hook->next;
			free(hook);
			_avr_irq_notify_watchers(src);
			return;
		}
		prev = hook;
		hook = hook->next;
	}
}

uint8_t
avr_irq_get_flags(
		avr_irq_t * irq )
{
	return irq->flags;
}

void
avr_irq_set_flags(
		avr_irq_t * irq,
		uint8_t flags )
{
	irq->flags = flags;
	_avr_irq_notify_watchers(irq);
}
