/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_fst.h

	Minimal native FST (Fast Signal Trace) binary waveform writer for simavr.
	Produces standard GTKWave-compatible .fst files directly without ASCII VCD
	formatting, using columnar per-signal value-change blocks compressed with
	LZ4 (preferred), zlib, or uncompressed fallback.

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

#ifndef __SIM_FST_H__
#define __SIM_FST_H__

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

struct avr_vcd_t;
typedef struct avr_fst_writer_t avr_fst_writer_t;

avr_fst_writer_t *
avr_fst_create(
		FILE * fp,
		const struct avr_vcd_t * vcd,
		const char * version,
		const char * date);

void
avr_fst_set_init(
		avr_fst_writer_t * fst,
		int sigindex,
		uint32_t value,
		int floating);

void
avr_fst_emit(
		avr_fst_writer_t * fst,
		uint8_t sigindex,
		uint64_t time_ns,
		uint32_t value,
		int floating);

void
avr_fst_flush_block(
		avr_fst_writer_t * fst);

int
avr_fst_finish(
		avr_fst_writer_t * fst);

void
avr_fst_destroy(
		avr_fst_writer_t * fst);

#ifdef __cplusplus
}
#endif

#endif /* __SIM_FST_H__ */
