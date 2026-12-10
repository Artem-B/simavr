/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_jit.h

	Optional portable SLJIT-based basic-block / superblock micro-JIT for simavr.
	Enabled via SIMAVR_CORE=sljit when CONFIG_SIMAVR_TRACE is disabled.
	Falls back cleanly to the interpreter for trace, GDB, SRAM tracepoints,
	and unsupported/side-effecting opcodes (SLEEP, SPM, ELPM, etc.).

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

#ifndef __SIM_JIT_H__
#define __SIM_JIT_H__

#include <stdint.h>
#include "sim_avr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Exit modes returned via avr_jit_run_args_t.exit_mode */
enum {
	AVR_JIT_EXIT_NORMAL = 0, /* normal exit: caller checks rem/state/interrupts */
	AVR_JIT_EXIT_RETURN = 1, /* slice boundary handled; batch must return avr->pc */
	AVR_JIT_EXIT_INTERP = 2, /* new slice started; run next insn in interpreter */
	AVR_JIT_EXIT_CRASH  = 3, /* avr->pc >= avr->flashend after boundary -> crash() */
};

typedef struct avr_jit_run_args_t {
	avr_cycle_count_t batch_start;
	const void *      decode_cache;
	int               exit_mode;
} avr_jit_run_args_t;

#if defined(SIMAVR_CORE_SLJIT) && defined(SIMAVR_CORE_THREADED) && defined(__GNUC__)
#define SIMAVR_HAVE_JIT 1

/* Public header prefix of avr_jit_state_t for zero-call fast-skip in sim_core_fast.c */
typedef struct avr_jit_head_t {
	uint8_t * block_tried;
	uint32_t  flash_words;
} avr_jit_head_t;

void avr_jit_invalidate(avr_t * avr);

/*
 * Run compiled blocks starting at word PC `start_word` while *rem_io exceeds
 * the current block's cycle budget. In batched mode, may also process slice
 * boundaries directly via avr_jit_slice_continue(). Returns the word PC where
 * the JIT exited (updating *rem_io and args->exit_mode).
 */
uint32_t avr_jit_run(avr_t * avr, uint32_t start_word, int64_t * rem_io,
					 avr_jit_run_args_t * args);

static inline int avr_jit_should_try(avr_t * avr, uint32_t word_pc) {
	avr_jit_head_t * h = (avr_jit_head_t *)avr->jit_state;
	return !h || (word_pc < h->flash_words && h->block_tried[word_pc] != 2);
}

#else
#define SIMAVR_HAVE_JIT 0

static inline void avr_jit_invalidate(avr_t * avr) { (void)avr; }
static inline uint32_t avr_jit_run(avr_t * avr, uint32_t start_word, int64_t * rem_io,
								   avr_jit_run_args_t * args) {
	(void)avr; (void)rem_io;
	if (args)
		args->exit_mode = AVR_JIT_EXIT_NORMAL;
	return start_word;
}
static inline int avr_jit_should_try(avr_t * avr, uint32_t word_pc) {
	(void)avr; (void)word_pc; return 0;
}
#endif

#ifdef __cplusplus
}
#endif

#endif /* __SIM_JIT_H__ */
