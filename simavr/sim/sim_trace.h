/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_trace.h

	Fast binary instruction trace logger with optional circular in-memory
	ring buffer, selective PC/cycle filtering, and inline zstd/gzip
	compression. Works with all cores (orig, threaded, sljit) regardless of
	CONFIG_SIMAVR_TRACE.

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

#ifndef __SIM_TRACE_H__
#define __SIM_TRACE_H__

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

struct avr_t;

#define AVR_TRACE_MAGIC			"SIMT"
#define AVR_TRACE_VERSION		1

#define AVR_TRACE_HDR_FLAG_RING_WRAPPED	(1u << 0)
#define AVR_TRACE_HDR_FLAG_CYCLE_DELTA	(1u << 1)

/*
 * Fixed 16-byte host-endian binary instruction record (4 records per 64B cache line).
 * Captures the CPU state immediately before each executed instruction.
 */
typedef struct avr_trace_rec_t {
	uint64_t	cycle;		/* AVR cycle count at instruction fetch */
	uint32_t	pc;			/* Byte PC (supports >64KB flash) */
	uint16_t	sp;			/* Stack pointer at instruction fetch */
	uint8_t		sreg;		/* Packed 8-bit SREG (I T H S V N Z C) */
	uint8_t		flags;		/* Reserved / event flags (0 = instruction) */
} avr_trace_rec_t;

/*
 * Uncompressed binary trace file header (followed by flash_size bytes of
 * flash image and then a stream of avr_trace_rec_t records).
 * The entire stream may be wrapped in a standard .zst or .gz frame.
 */
typedef struct avr_trace_file_hdr_t {
	char		magic[4];	/* "SIMT" */
	uint32_t	version;	/* AVR_TRACE_VERSION */
	uint32_t	frequency;	/* MCU clock frequency in Hz */
	uint32_t	flash_size;	/* Bytes of embedded flash image after header */
	uint32_t	rec_size;	/* sizeof(avr_trace_rec_t) == 16 */
	uint32_t	flags;		/* AVR_TRACE_HDR_FLAG_* */
	char		mmcu[32];	/* NUL-terminated MCU name */
} avr_trace_file_hdr_t;

typedef struct avr_trace_t {
	avr_trace_rec_t *	buf;		/* Active record buffer (chunk or ring) */
	size_t				pos;		/* Next write index */
	size_t				cap;		/* Capacity in records (power of 2 for ring) */
	size_t				mask;		/* cap - 1 for ring, 0 for streaming */
	uint64_t			total;		/* Total records written */
	uint64_t			cycle_min;	/* Filter: minimum cycle (inclusive) */
	uint64_t			cycle_max;	/* Filter: maximum cycle (inclusive) */
	uint32_t			pc_min;		/* Filter: minimum byte PC (inclusive) */
	uint32_t			pc_max;		/* Filter: maximum byte PC (inclusive) */
	uint8_t				enabled;	/* Runtime pause/resume (1 = recording) */
	uint8_t				is_ring;	/* 1 = circular in-memory ring, 0 = stream */
	uint8_t				has_filter;	/* 1 = PC/cycle filter active */
	void *				priv;		/* Internal writer/compressor state */
} avr_trace_t;

/* Internal slow-path chunk flush (called when streaming buffer fills). */
void avr_trace_flush_chunk(avr_trace_t * t);

static inline uint8_t
avr_trace_pack_sreg(const uint8_t sreg[8])
{
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	uint64_t v;
	memcpy(&v, sreg, 8);
	return (uint8_t)((v * 0x0102040810204080ULL) >> 56);
#else
	return (uint8_t)(
		((sreg[0] & 1u) << 0) | ((sreg[1] & 1u) << 1) |
		((sreg[2] & 1u) << 2) | ((sreg[3] & 1u) << 3) |
		((sreg[4] & 1u) << 4) | ((sreg[5] & 1u) << 5) |
		((sreg[6] & 1u) << 6) | ((sreg[7] & 1u) << 7));
#endif
}

static inline void
avr_trace_record_fast(
		avr_trace_t * t,
		uint64_t cycle,
		uint32_t pc,
		uint16_t sp,
		uint8_t sreg)
{
	if (!t->enabled)
		return;
	if (t->has_filter) {
		if (cycle < t->cycle_min || cycle > t->cycle_max ||
			pc < t->pc_min || pc > t->pc_max)
			return;
	}
	avr_trace_rec_t * r = &t->buf[t->pos];
	r->cycle = cycle;
	r->pc = pc;
	r->sp = sp;
	r->sreg = sreg;
	r->flags = 0;
	t->total++;
	if (t->is_ring) {
		t->pos = (t->pos + 1) & t->mask;
	} else {
		if (++t->pos == t->cap)
			avr_trace_flush_chunk(t);
	}
}

/*
 * Open and attach a binary instruction trace logger to `avr`.
 *
 * - `filename`: output path. Suffix ".zst" enables inline zstd level-1
 *   compression (requires CONFIG_SIMAVR_ZSTD); suffix ".gz" enables inline
 *   gzip level-1 compression (requires CONFIG_SIMAVR_ZLIB); any other suffix
 *   writes uncompressed binary.
 * - `ring_records`:
 *     0  -> streaming mode (writes 256 KB chunks continuously).
 *     >0 -> circular in-memory ring buffer rounded up to a power of 2;
 *           zero disk I/O during execution, tail flushed on close/flush.
 *
 * Returns the attached trace handle on success, or NULL on error.
 */
avr_trace_t *
avr_trace_open(
		struct avr_t * avr,
		const char * filename,
		size_t ring_records);

/*
 * Configure optional selective filtering (inclusive ranges).
 * Pass pc_min=0, pc_max=UINT32_MAX, cycle_min=0, cycle_max=UINT64_MAX to clear.
 */
void
avr_trace_set_filter(
		avr_trace_t * t,
		uint32_t pc_min,
		uint32_t pc_max,
		uint64_t cycle_min,
		uint64_t cycle_max);

/* Pause (0) or resume (1) recording at runtime. */
void
avr_trace_set_enabled(
		avr_trace_t * t,
		int enabled);

/* Flush buffered or ring-buffer records to disk. */
int
avr_trace_flush(
		avr_trace_t * t);

/* Flush, finalize compression stream, detach from `avr`, and free resources. */
void
avr_trace_close(
		struct avr_t * avr);

/* Disassemble one AVR instruction from flash into `out` (returns instruction bytes: 2 or 4). */
int
avr_trace_disasm(
		const uint8_t * flash,
		uint32_t flash_size,
		uint32_t pc,
		char * out,
		size_t out_size);

typedef struct avr_trace_decode_opts_t {
	const char *	elf_path;	/* Optional ELF/AXF path for symbol names */
	uint64_t		skip;		/* Skip first N records */
	uint64_t		limit;		/* Max records to print (0 = unlimited) */
	uint64_t		tail;		/* Print only last N records (0 = disabled) */
	uint32_t		pc_min;		/* Inclusive PC filter */
	uint32_t		pc_max;		/* Inclusive PC filter */
	uint64_t		cycle_min;	/* Inclusive cycle filter */
	uint64_t		cycle_max;	/* Inclusive cycle filter */
	uint8_t			has_pc_filter;		/* 1 = enforce pc_min..pc_max (allows 0:0) */
	uint8_t			has_cycle_filter;	/* 1 = enforce cycle_min..cycle_max (allows 0:0) */
} avr_trace_decode_opts_t;

/*
 * Decode a .simtrace / .simtrace.zst / .simtrace.gz file to `out` as human-readable text.
 * Returns 0 on success, -1 on error.
 */
int
avr_trace_decode_file(
		const char * trace_path,
		FILE * out,
		const avr_trace_decode_opts_t * opts);

#ifdef __cplusplus
}
#endif

#endif /* __SIM_TRACE_H__ */
