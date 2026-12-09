/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_cstream.h

	Shared buffered raw/zstd/gzip streaming writer and reader for simavr
	waveform, instruction trace, and binary log sinks.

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

#ifndef __SIM_CSTREAM_H__
#define __SIM_CSTREAM_H__

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

enum avr_cstream_comp_t {
	AVR_CSTREAM_NONE = 0,
	AVR_CSTREAM_ZSTD = 1,
	AVR_CSTREAM_GZIP = 2,
};

typedef struct avr_cwriter_t {
	FILE *		fp;
	uint8_t *	buf;
	size_t		pos;
	size_t		cap;
	int			comp;
	int			owns_fp;
	int			error;
	void *		priv;
} avr_cwriter_t;

typedef struct avr_creader_t {
	FILE *		fp;
	uint8_t *	out_buf;
	size_t		out_cap;
	size_t		out_pos;
	size_t		out_end;
	int			comp;
	int			eof;
	int			error;
	void *		priv;
} avr_creader_t;

int
avr_str_ends_with(
		const char * s,
		const char * suffix);

/*
 * Determine compression mode from filename suffix (".zst" / ".gz" / raw).
 * Returns 0 on success, or -1 (printing an error) if the required codec
 * is not compiled in.
 */
int
avr_cstream_comp_from_path(
		const char * path,
		int * comp_out);

/*
 * Open a new output file and initialize a buffered/compressed writer.
 * Pass buf_cap == 0 for unbuffered direct writes (caller batches chunks).
 */
int
avr_cwriter_open(
		avr_cwriter_t * w,
		const char * path,
		size_t buf_cap);

/*
 * Attach a writer to an existing open FILE* (caller retains fp ownership).
 */
int
avr_cwriter_attach(
		avr_cwriter_t * w,
		FILE * fp,
		int comp,
		size_t buf_cap);

int
avr_cwriter_drain(
		avr_cwriter_t * w);

static inline void
avr_cwriter_reserve(
		avr_cwriter_t * w,
		size_t need)
{
	if (w->pos + need > w->cap)
		avr_cwriter_drain(w);
}

int
avr_cwriter_write(
		avr_cwriter_t * w,
		const void * src,
		size_t len);

int
avr_cwriter_flush(
		avr_cwriter_t * w);

/*
 * Drain, finalize compression frames, flush fp, close fp (if owned), and free.
 * Returns 0 on success, -1 if any write/compression error occurred.
 */
int
avr_cwriter_close(
		avr_cwriter_t * w);

/*
 * Open a file for streaming reads, auto-detecting raw / zstd / gzip via magic.
 */
int
avr_creader_open(
		avr_creader_t * r,
		const char * path);

size_t
avr_creader_read(
		avr_creader_t * r,
		void * dst,
		size_t len);

void
avr_creader_close(
		avr_creader_t * r);

#ifdef __cplusplus
}
#endif

#endif /* __SIM_CSTREAM_H__ */
