/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_log.h

	Structured binary AVR_LOG logger with format-string interning (zero
	vsnprintf on the hot path), optional circular in-memory ring buffer,
	inline zstd/gzip compression, and offline text/JSONL decoder.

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

#ifndef __SIM_LOG_H__
#define __SIM_LOG_H__

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

struct avr_t;
typedef struct avr_binlog_t avr_binlog_t;

#define AVR_BINLOG_MAGIC				"SIML"
#define AVR_BINLOG_VERSION				1

#define AVR_BINLOG_HDR_FLAG_RING_WRAPPED	(1u << 0)

#define AVR_BINLOG_REC_FMT_DEF			1
#define AVR_BINLOG_REC_EVENT			2

enum avr_binlog_arg_type_t {
	AVR_BINLOG_ARG_I32		= 1,
	AVR_BINLOG_ARG_U32		= 2,
	AVR_BINLOG_ARG_I64		= 3,
	AVR_BINLOG_ARG_U64		= 4,
	AVR_BINLOG_ARG_F64		= 5,
	AVR_BINLOG_ARG_PTR		= 6,
	AVR_BINLOG_ARG_STR		= 7,
	AVR_BINLOG_ARG_CHAR		= 8,
	AVR_BINLOG_ARG_STR_PREC	= 9, /* preceded by I32 precision from %.*s */
};

typedef struct avr_binlog_file_hdr_t {
	char		magic[4];		/* "SIML" (host-endian fields) */
	uint32_t	version;		/* AVR_BINLOG_VERSION */
	uint32_t	frequency;		/* MCU clock frequency in Hz */
	uint32_t	flags;			/* AVR_BINLOG_HDR_FLAG_* */
	char		mmcu[32];		/* NUL-terminated MCU name */
	uint8_t		reserved[16];
} avr_binlog_file_hdr_t;

/*
 * Open and attach a structured binary AVR_LOG sink to `avr`.
 *
 * - `filename`: output path. Suffix ".zst" enables inline zstd level-1
 *   compression (CONFIG_SIMAVR_ZSTD); ".gz" enables inline gzip level-1
 *   compression (CONFIG_SIMAVR_ZLIB); any other suffix writes raw binary.
 * - `ring_records`:
 *     0  -> streaming mode (buffered 128 KB chunks).
 *     >0 -> circular in-memory ring buffer holding the last `ring_records`
 *           events with zero disk I/O during execution; flushed on close/flush.
 * - `mirror_level`: also forward messages with `level <= mirror_level` to the
 *   previous logger (e.g. LOG_ERROR so errors still appear on stderr; pass
 *   LOG_NONE to disable mirroring).
 */
avr_binlog_t *
avr_binlog_open(
		struct avr_t * avr,
		const char * filename,
		size_t ring_records,
		int mirror_level);

/* Flush buffered or ring-buffer log records to disk. */
int
avr_binlog_flush(
		avr_binlog_t * bl);

/* Flush, finalize stream, restore previous logger, detach from `avr`, and free. */
void
avr_binlog_close(
		struct avr_t * avr);

typedef struct avr_binlog_decode_opts_t {
	int				max_level;	/* 0 = all, else keep level <= max_level */
	int				json;		/* 1 = JSON Lines output */
	int				raw;		/* 1 = formatted message text only */
	uint64_t		skip;		/* Skip first N matching records */
	uint64_t		limit;		/* Print at most N records (0 = unlimited) */
	uint64_t		tail;		/* Print only last N matching records (0 = all) */
	uint32_t		pc_min;		/* Inclusive byte PC filter */
	uint32_t		pc_max;		/* Inclusive byte PC filter */
	uint64_t		cycle_min;	/* Inclusive cycle filter */
	uint64_t		cycle_max;	/* Inclusive cycle filter */
	const char *	grep;		/* Optional substring filter on formatted message */
	uint8_t			has_pc_filter;		/* 1 = enforce pc_min..pc_max (allows 0:0) */
	uint8_t			has_cycle_filter;	/* 1 = enforce cycle_min..cycle_max (allows 0:0) */
} avr_binlog_decode_opts_t;

/*
 * Decode a .simlog / .simlog.zst / .simlog.gz file to `out`.
 * Returns 0 on success, -1 on error.
 */
int
avr_binlog_decode_file(
		const char * path,
		FILE * out,
		const avr_binlog_decode_opts_t * opts);

#ifdef __cplusplus
}
#endif

#endif /* __SIM_LOG_H__ */
