/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_log.c

	Structured binary AVR_LOG logger, format-string interner, circular
	in-memory ring buffer, inline zstd/gzip compression, and offline
	text/JSONL decoder.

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

#include <inttypes.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_cstream.h"
#include "sim_log.h"

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(avr_binlog_file_hdr_t) == 64, "avr_binlog_file_hdr_t must be 64 bytes");
#endif

#define AVR_BINLOG_OUT_BUF_SIZE		(128 * 1024)
#define AVR_BINLOG_MAX_ARGS			16
#define AVR_BINLOG_MAX_STR_LEN		4095
#define AVR_BINLOG_FMT_HT_INIT		256
#define AVR_BINLOG_INLINE_ARG_BYTES	64
#define AVR_BINLOG_MAX_FMT_WIDTH	4096

typedef struct avr_binlog_fmt_entry_t {
	const char *	ptr;
	char *			str;
	uint16_t		id;
	uint16_t		len;
	uint8_t			arg_count;
	uint8_t			raw_fallback;
	uint8_t			arg_types[AVR_BINLOG_MAX_ARGS];
} avr_binlog_fmt_entry_t;

typedef struct avr_binlog_ring_slot_t {
	uint64_t	cycle;
	uint32_t	pc;
	uint16_t	fmt_id;
	uint8_t		level;
	uint8_t		_pad;
	uint32_t	arg_len;
	uint8_t *	heap_args;
	uint8_t		inline_args[AVR_BINLOG_INLINE_ARG_BYTES];
} avr_binlog_ring_slot_t;

struct avr_binlog_t {
	avr_t *			avr;
	avr_logger_p	prev_logger;
	uint8_t			prev_unfiltered;	/* avr_global_logger_unfiltered at open */
	int				mirror_level;
	avr_cwriter_t	cw;
	int				header_written;
	uint64_t		prev_cycle;
	uint64_t		total_events;

	/* Format string interning table (growable open-addressing hash table) */
	avr_binlog_fmt_entry_t *	fmts;
	size_t						fmt_count;
	size_t						fmt_cap;
	size_t						fmt_emitted;
	uint16_t *					ht;		/* 1-based index into fmts */
	size_t						ht_cap;	/* power of 2 */

	/* Optional circular ring buffer */
	avr_binlog_ring_slot_t *	ring;
	size_t						ring_cap;
	size_t						ring_pos;
	int							ring_wrapped;
};

/* Active singleton sink for the global logger callback */
static avr_binlog_t * _active_binlog = NULL;

static void
_binlog_write_file_header(avr_binlog_t * bl, uint32_t flags)
{
	avr_binlog_file_hdr_t hdr;
	memset(&hdr, 0, sizeof(hdr));
	memcpy(hdr.magic, AVR_BINLOG_MAGIC, 4);
	hdr.version = AVR_BINLOG_VERSION;
	hdr.frequency = bl->avr ? bl->avr->frequency : 0;
	hdr.flags = flags;
	if (bl->avr && bl->avr->mmcu)
		snprintf(hdr.mmcu, sizeof(hdr.mmcu), "%s", bl->avr->mmcu);
	avr_cwriter_write(&bl->cw, &hdr, sizeof(hdr));
	bl->header_written = 1;
}

static void
_binlog_write_fmt_def(avr_binlog_t * bl, const avr_binlog_fmt_entry_t * e)
{
	uint8_t hdr[6];
	hdr[0] = AVR_BINLOG_REC_FMT_DEF;
	hdr[1] = e->arg_count;
	memcpy(hdr + 2, &e->id, 2);
	memcpy(hdr + 4, &e->len, 2);
	avr_cwriter_write(&bl->cw, hdr, sizeof(hdr));
	if (e->arg_count > 0)
		avr_cwriter_write(&bl->cw, e->arg_types, e->arg_count);
	if (e->len > 0)
		avr_cwriter_write(&bl->cw, e->str, e->len);
}

static void
_binlog_write_event(
		avr_binlog_t * bl,
		uint8_t level,
		uint16_t fmt_id,
		uint32_t pc,
		uint64_t cycle,
		const uint8_t * args,
		size_t arg_len)
{
	uint64_t delta = cycle - bl->prev_cycle;
	bl->prev_cycle = cycle;

	uint8_t hdr[16];
	hdr[0] = AVR_BINLOG_REC_EVENT;
	hdr[1] = level;
	memcpy(hdr + 2, &fmt_id, 2);
	memcpy(hdr + 4, &pc, 4);
	memcpy(hdr + 8, &delta, 8);
	avr_cwriter_write(&bl->cw, hdr, sizeof(hdr));
	if (arg_len > 0)
		avr_cwriter_write(&bl->cw, args, arg_len);
}

/*
 * Parse printf conversion specifiers into a compact arg_types[] array.
 * Returns 0 on success, or -1 if unsupported/exotic specifiers are found
 * (caller falls back to vsnprintf raw-text record with fmt_id = 0).
 */
static int
_binlog_parse_fmt(const char * fmt, uint8_t arg_types[AVR_BINLOG_MAX_ARGS], uint8_t * out_count)
{
	int count = 0;
	for (const char * p = fmt; *p; p++) {
		if (*p != '%')
			continue;
		p++;
		if (*p == '%')
			continue;
		if (!*p)
			return -1;

		/* Flags */
		while (*p == '-' || *p == '+' || *p == ' ' || *p == '#' || *p == '0')
			p++;

		/* Positional parameters (e.g. %1$d) -> raw fallback */
		if (*p >= '1' && *p <= '9') {
			const char * q = p;
			while (*q >= '0' && *q <= '9')
				q++;
			if (*q == '$')
				return -1;
		}

		/* Width */
		if (*p == '*') {
			if (count >= AVR_BINLOG_MAX_ARGS)
				return -1;
			arg_types[count++] = AVR_BINLOG_ARG_I32;
			p++;
		} else {
			while (*p >= '0' && *p <= '9')
				p++;
		}

		/* Precision */
		int has_star_prec = 0;
		int has_static_prec = 0;
		if (*p == '.') {
			p++;
			if (*p == '*') {
				if (count >= AVR_BINLOG_MAX_ARGS)
					return -1;
				arg_types[count++] = AVR_BINLOG_ARG_I32;
				has_star_prec = 1;
				p++;
			} else {
				has_static_prec = 1;
				while (*p >= '0' && *p <= '9')
					p++;
			}
		}

		/* Length modifiers */
		int is_long = 0;
		if (p[0] == 'h' && p[1] == 'h') {
			p += 2;
		} else if (p[0] == 'h') {
			p += 1;
		} else if (p[0] == 'l' && p[1] == 'l') {
			is_long = 2;
			p += 2;
		} else if (p[0] == 'l') {
			is_long = (sizeof(long) == 8) ? 2 : 1;
			p += 1;
		} else if (p[0] == 'z' || p[0] == 't') {
			is_long = (sizeof(size_t) == 8) ? 2 : 1;
			p += 1;
		} else if (p[0] == 'j') {
			is_long = (sizeof(intmax_t) == 8) ? 2 : 1;
			p += 1;
		} else if (p[0] == 'L') {
			return -1; /* long double -> raw fallback */
		}

		if (count >= AVR_BINLOG_MAX_ARGS)
			return -1;

		switch (*p) {
		case 'd':
		case 'i':
			arg_types[count++] = (is_long == 2) ? AVR_BINLOG_ARG_I64 : AVR_BINLOG_ARG_I32;
			break;
		case 'u':
		case 'o':
		case 'x':
		case 'X':
			arg_types[count++] = (is_long == 2) ? AVR_BINLOG_ARG_U64 : AVR_BINLOG_ARG_U32;
			break;
		case 'f':
		case 'F':
		case 'e':
		case 'E':
		case 'g':
		case 'G':
		case 'a':
		case 'A':
			arg_types[count++] = AVR_BINLOG_ARG_F64;
			break;
		case 'c':
			if (is_long)
				return -1;
			arg_types[count++] = AVR_BINLOG_ARG_CHAR;
			break;
		case 'p':
			arg_types[count++] = AVR_BINLOG_ARG_PTR;
			break;
		case 's':
			/* Static precision %.Ns may pass a non-NUL-terminated buffer -> raw fallback */
			if (is_long || has_static_prec)
				return -1;
			arg_types[count++] = has_star_prec ? AVR_BINLOG_ARG_STR_PREC : AVR_BINLOG_ARG_STR;
			break;
		default:
			return -1;
		}
	}
	*out_count = (uint8_t)count;
	return 0;
}

static inline uint32_t
_binlog_ptr_hash(const char * ptr)
{
	uintptr_t v = (uintptr_t)ptr;
	v ^= v >> 16;
	v *= 0x45d9f3bU;
	v ^= v >> 16;
	return (uint32_t)v;
}

static int
_binlog_ht_grow(avr_binlog_t * bl)
{
	size_t ncap = bl->ht_cap ? bl->ht_cap * 2 : AVR_BINLOG_FMT_HT_INIT;
	uint16_t * nht = calloc(ncap, sizeof(*nht));
	if (!nht)
		return -1;
	size_t mask = ncap - 1;
	for (size_t i = 0; i < bl->fmt_count; i++) {
		uint32_t h = _binlog_ptr_hash(bl->fmts[i].ptr) & mask;
		while (nht[h] != 0)
			h = (uint32_t)((h + 1) & mask);
		nht[h] = bl->fmts[i].id;
	}
	free(bl->ht);
	bl->ht = nht;
	bl->ht_cap = ncap;
	return 0;
}

static avr_binlog_fmt_entry_t *
_binlog_intern_fmt(avr_binlog_t * bl, const char * fmt)
{
	if (bl->ht && bl->ht_cap) {
		size_t mask = bl->ht_cap - 1;
		uint32_t h = _binlog_ptr_hash(fmt) & mask;
		for (size_t probe = 0; probe < bl->ht_cap; probe++) {
			uint16_t slot = bl->ht[(h + probe) & mask];
			if (slot == 0)
				break;
			avr_binlog_fmt_entry_t * e = &bl->fmts[slot - 1];
			if (e->ptr == fmt && strcmp(e->str, fmt) == 0)
				return e;
		}
	}

	if (bl->fmt_count >= 65534)
		return NULL;

	if ((bl->fmt_count + 1) * 2 >= bl->ht_cap) {
		if (_binlog_ht_grow(bl) < 0)
			return NULL;
	}

	if (bl->fmt_count == bl->fmt_cap) {
		size_t ncap = bl->fmt_cap ? bl->fmt_cap * 2 : 64;
		avr_binlog_fmt_entry_t * nf = realloc(bl->fmts, ncap * sizeof(*nf));
		if (!nf)
			return NULL;
		bl->fmts = nf;
		bl->fmt_cap = ncap;
	}

	size_t flen = strlen(fmt);
	if (flen > 65535)
		return NULL;
	char * copy = malloc(flen + 1);
	if (!copy)
		return NULL;
	memcpy(copy, fmt, flen + 1);

	avr_binlog_fmt_entry_t * e = &bl->fmts[bl->fmt_count];
	memset(e, 0, sizeof(*e));
	e->ptr = fmt;
	e->str = copy;
	e->id = (uint16_t)(bl->fmt_count + 1);
	e->len = (uint16_t)flen;
	if (_binlog_parse_fmt(fmt, e->arg_types, &e->arg_count) < 0)
		e->raw_fallback = 1;
	bl->fmt_count++;

	size_t mask = bl->ht_cap - 1;
	uint32_t h = _binlog_ptr_hash(fmt) & mask;
	while (bl->ht[h] != 0)
		h = (uint32_t)((h + 1) & mask);
	bl->ht[h] = e->id;

	/* In streaming mode, emit FMT_DEF before any event referencing it */
	if (!bl->ring_cap) {
		if (!e->raw_fallback) {
			if (!bl->header_written)
				_binlog_write_file_header(bl, 0);
			_binlog_write_fmt_def(bl, e);
		}
		bl->fmt_emitted = bl->fmt_count;
	}
	return e;
}

/*
 * Pack arguments into `dst[0..dst_cap)`.
 * Returns exact byte count written on success, or `dst_cap + 1` if it would overflow.
 */
static size_t
_binlog_pack_args(
		const avr_binlog_fmt_entry_t * e,
		va_list ap,
		uint8_t * dst,
		size_t dst_cap)
{
	size_t pos = 0;
	int32_t last_i32 = 0;

	for (uint8_t i = 0; i < e->arg_count; i++) {
		uint8_t t = e->arg_types[i];
		switch (t) {
		case AVR_BINLOG_ARG_I32:
		case AVR_BINLOG_ARG_CHAR: {
			int32_t v = (int32_t)va_arg(ap, int);
			last_i32 = v;
			if (pos + 4 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 4);
			pos += 4;
			break;
		}
		case AVR_BINLOG_ARG_U32: {
			uint32_t v = (uint32_t)va_arg(ap, unsigned int);
			if (pos + 4 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 4);
			pos += 4;
			break;
		}
		case AVR_BINLOG_ARG_I64: {
			int64_t v = (int64_t)va_arg(ap, long long);
			if (pos + 8 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 8);
			pos += 8;
			break;
		}
		case AVR_BINLOG_ARG_U64: {
			uint64_t v = (uint64_t)va_arg(ap, unsigned long long);
			if (pos + 8 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 8);
			pos += 8;
			break;
		}
		case AVR_BINLOG_ARG_F64: {
			double v = va_arg(ap, double);
			if (pos + 8 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 8);
			pos += 8;
			break;
		}
		case AVR_BINLOG_ARG_PTR: {
			uint64_t v = (uint64_t)(uintptr_t)va_arg(ap, void *);
			if (pos + 8 > dst_cap)
				return dst_cap + 1;
			memcpy(dst + pos, &v, 8);
			pos += 8;
			break;
		}
		case AVR_BINLOG_ARG_STR:
		case AVR_BINLOG_ARG_STR_PREC: {
			const char * s = va_arg(ap, const char *);
			if (!s) {
				uint16_t null_tag = 0xffff;
				if (pos + 2 > dst_cap)
					return dst_cap + 1;
				memcpy(dst + pos, &null_tag, 2);
				pos += 2;
			} else {
				size_t max_len = AVR_BINLOG_MAX_STR_LEN;
				/* Negative precision in %.*s means omitted per ISO C */
				if (t == AVR_BINLOG_ARG_STR_PREC && last_i32 >= 0) {
					size_t prec = (size_t)last_i32;
					if (prec < max_len)
						max_len = prec;
				}
				size_t slen = 0;
				while (slen < max_len && s[slen])
					slen++;
				if (pos + 2 + slen > dst_cap)
					return dst_cap + 1;
				uint16_t ulen = (uint16_t)slen;
				memcpy(dst + pos, &ulen, 2);
				if (slen)
					memcpy(dst + pos + 2, s, slen);
				pos += 2 + slen;
			}
			break;
		}
		default:
			return dst_cap + 1;
		}
	}
	return pos;
}

static size_t
_binlog_pack_raw(const char * format, va_list ap, uint8_t * dst, size_t dst_cap)
{
	if (dst_cap < 3)
		return 0;
	size_t max_txt = dst_cap - 2;
	if (max_txt > 4096)
		max_txt = 4096;
	int n = vsnprintf((char *)(dst + 2), max_txt, format, ap);
	if (n < 0)
		n = 0;
	if ((size_t)n >= max_txt)
		n = (int)(max_txt - 1);
	uint16_t ulen = (uint16_t)n;
	memcpy(dst, &ulen, 2);
	return (size_t)n + 2;
}

static void
_avr_binlog_logger(
		avr_t * avr,
		const int level,
		const char * format,
		va_list ap)
{
	avr_binlog_t * bl = _active_binlog;
	if (!bl || !format)
		return;

	/* Honor avr->log level filtering just like std_logger */
	if (avr && avr->log < level)
		return;

	/* Optionally mirror high-severity messages to the previous logger */
	if (bl->prev_logger && level <= bl->mirror_level) {
		va_list ap_copy;
		va_copy(ap_copy, ap);
		bl->prev_logger(avr, level, format, ap_copy);
		va_end(ap_copy);
	}

	uint64_t cycle = avr ? avr->cycle : (bl->avr ? bl->avr->cycle : 0);
	uint32_t pc = avr ? avr->pc : 0xffffffffu;

	avr_binlog_fmt_entry_t * e = _binlog_intern_fmt(bl, format);
	uint8_t stack_buf[4608];
	uint16_t fmt_id = 0;
	size_t arg_len = 0;

	if (e && !e->raw_fallback) {
		va_list ap_fallback;
		va_copy(ap_fallback, ap);
		arg_len = _binlog_pack_args(e, ap, stack_buf, sizeof(stack_buf));
		if (arg_len <= sizeof(stack_buf)) {
			fmt_id = e->id;
		} else {
			/* Args exceeded stack_buf: fall back to raw text so framing stays valid */
			fmt_id = 0;
			arg_len = _binlog_pack_raw(format, ap_fallback, stack_buf, sizeof(stack_buf));
		}
		va_end(ap_fallback);
	} else {
		fmt_id = 0;
		arg_len = _binlog_pack_raw(format, ap, stack_buf, sizeof(stack_buf));
	}

	bl->total_events++;

	if (bl->ring_cap > 0) {
		avr_binlog_ring_slot_t * s = &bl->ring[bl->ring_pos];
		if (s->heap_args) {
			free(s->heap_args);
			s->heap_args = NULL;
		}
		s->cycle = cycle;
		s->pc = pc;
		s->fmt_id = fmt_id;
		s->level = (uint8_t)level;
		s->arg_len = (uint32_t)arg_len;
		if (arg_len <= AVR_BINLOG_INLINE_ARG_BYTES) {
			if (arg_len)
				memcpy(s->inline_args, stack_buf, arg_len);
		} else {
			s->heap_args = malloc(arg_len);
			if (s->heap_args) {
				memcpy(s->heap_args, stack_buf, arg_len);
			} else {
				/* Keep framing valid on OOM by storing an empty raw-text record */
				s->fmt_id = 0;
				s->arg_len = 2;
				s->inline_args[0] = 0;
				s->inline_args[1] = 0;
			}
		}
		if (++bl->ring_pos == bl->ring_cap) {
			bl->ring_pos = 0;
			bl->ring_wrapped = 1;
		}
		return;
	}

	if (!bl->header_written)
		_binlog_write_file_header(bl, 0);
	_binlog_write_event(bl, (uint8_t)level, fmt_id, pc, cycle, stack_buf, arg_len);
}

avr_binlog_t *
avr_binlog_open(
		struct avr_t * avr,
		const char * filename,
		size_t ring_records,
		int mirror_level)
{
	if (!avr || !filename || !filename[0])
		return NULL;
	if (avr->binlog)
		avr_binlog_close(avr);
	if (_active_binlog) {
		fprintf(stderr, "simavr: another binary log sink is already active\n");
		return NULL;
	}
	if (ring_records > SIZE_MAX / sizeof(avr_binlog_ring_slot_t))
		return NULL;

	avr_binlog_t * bl = calloc(1, sizeof(*bl));
	if (!bl)
		return NULL;

	bl->avr = avr;
	bl->mirror_level = mirror_level;

	if (ring_records > 0) {
		bl->ring = calloc(ring_records, sizeof(*bl->ring));
		if (!bl->ring) {
			free(bl);
			return NULL;
		}
		bl->ring_cap = ring_records;
	}

	if (avr_cwriter_open(&bl->cw, filename, AVR_BINLOG_OUT_BUF_SIZE) < 0) {
		free(bl->ring);
		free(bl);
		return NULL;
	}

	avr_logger_p prev = avr_global_logger_get();
	bl->prev_logger = (prev == _avr_binlog_logger) ? NULL : prev;
	bl->prev_unfiltered = avr_global_logger_unfiltered;
	_active_binlog = bl;
	avr->binlog = bl;
	/* _avr_binlog_logger drops avr->log < level itself, like std_logger */
	avr_global_logger_set_level_filtered(_avr_binlog_logger);
	return bl;
}

int
avr_binlog_flush(avr_binlog_t * bl)
{
	if (!bl || !bl->cw.fp)
		return -1;

	if (bl->ring_cap > 0) {
		if (!bl->header_written) {
			uint32_t flags = bl->ring_wrapped ? AVR_BINLOG_HDR_FLAG_RING_WRAPPED : 0;
			_binlog_write_file_header(bl, flags);
		}
		for (size_t i = bl->fmt_emitted; i < bl->fmt_count; i++) {
			if (!bl->fmts[i].raw_fallback)
				_binlog_write_fmt_def(bl, &bl->fmts[i]);
		}
		bl->fmt_emitted = bl->fmt_count;

		size_t count = bl->ring_wrapped ? bl->ring_cap : bl->ring_pos;
		size_t start = bl->ring_wrapped ? bl->ring_pos : 0;
		for (size_t i = 0; i < count; i++) {
			avr_binlog_ring_slot_t * s = &bl->ring[(start + i) % bl->ring_cap];
			const uint8_t * args = s->heap_args ? s->heap_args : s->inline_args;
			_binlog_write_event(bl, s->level, s->fmt_id, s->pc, s->cycle, args, s->arg_len);
			if (s->heap_args) {
				free(s->heap_args);
				s->heap_args = NULL;
			}
		}
		bl->ring_pos = 0;
		bl->ring_wrapped = 0;
	} else if (!bl->header_written) {
		_binlog_write_file_header(bl, 0);
	}

	return avr_cwriter_flush(&bl->cw);
}

void
avr_binlog_close(struct avr_t * avr)
{
	if (!avr || !avr->binlog)
		return;
	avr_binlog_t * bl = avr->binlog;
	avr->binlog = NULL;

	if (_active_binlog == bl) {
		_active_binlog = NULL;
		/* restore the previous logger with its original filtering mode */
		if (bl->prev_unfiltered)
			avr_global_logger_set(bl->prev_logger);
		else
			avr_global_logger_set_level_filtered(bl->prev_logger);
	}

	if (bl->cw.fp) {
		int rc = avr_binlog_flush(bl);
		if (avr_cwriter_close(&bl->cw) < 0 || rc < 0)
			fprintf(stderr, "simavr: write error on binary log stream\n");
	}

	if (bl->ring) {
		for (size_t i = 0; i < bl->ring_cap; i++)
			free(bl->ring[i].heap_args);
		free(bl->ring);
	}
	for (size_t i = 0; i < bl->fmt_count; i++)
		free(bl->fmts[i].str);
	free(bl->fmts);
	free(bl->ht);
	free(bl);
}

/* ============================================================================
 * Offline Binary Log Decoder & Formatter
 * ============================================================================ */

static const char *
_level_name(uint8_t level)
{
	switch (level) {
	case LOG_NONE:		return "NONE";
	case LOG_OUTPUT:	return "OUT";
	case LOG_ERROR:		return "ERROR";
	case LOG_WARNING:	return "WARN";
	case LOG_TRACE:		return "TRACE";
	case LOG_DEBUG:		return "DEBUG";
	default:			return "LOG";
	}
}

typedef struct dec_fmt_t {
	char *		str;
	uint8_t		arg_count;
	uint8_t		arg_types[AVR_BINLOG_MAX_ARGS];
} dec_fmt_t;

typedef struct dec_arg_val_t {
	uint8_t		type;
	union {
		int32_t		i32;
		uint32_t	u32;
		int64_t		i64;
		uint64_t	u64;
		double		f64;
		char *		str;
	} u;
} dec_arg_val_t;

static int
_conv_matches_type(char conv, uint8_t type)
{
	switch (type) {
	case AVR_BINLOG_ARG_I32:
	case AVR_BINLOG_ARG_I64:
		return conv == 'd' || conv == 'i';
	case AVR_BINLOG_ARG_U32:
	case AVR_BINLOG_ARG_U64:
		return conv == 'u' || conv == 'o' || conv == 'x' || conv == 'X';
	case AVR_BINLOG_ARG_F64:
		return conv == 'f' || conv == 'F' || conv == 'e' || conv == 'E' ||
			   conv == 'g' || conv == 'G' || conv == 'a' || conv == 'A';
	case AVR_BINLOG_ARG_CHAR:
		return conv == 'c';
	case AVR_BINLOG_ARG_PTR:
		return conv == 'p';
	case AVR_BINLOG_ARG_STR:
	case AVR_BINLOG_ARG_STR_PREC:
		return conv == 's';
	default:
		return 0;
	}
}

/*
 * Format a decoded event into `out` by parsing `df->str` and emitting one
 * validated canonical printf specifier per argument. Rejects malformed or
 * mismatched specifiers (e.g. %n, wrong type) without invoking UB.
 */
static void
_format_message(
		const dec_fmt_t * df,
		const dec_arg_val_t * vals,
		char * out,
		size_t out_cap)
{
	size_t opos = 0;
	int ai = 0;

	for (const char * p = df->str; *p && opos + 1 < out_cap; ) {
		if (*p != '%') {
			out[opos++] = *p++;
			continue;
		}
		if (p[1] == '%') {
			out[opos++] = '%';
			p += 2;
			continue;
		}
		const char * spec_start = p++;

		/* Collect validated flags */
		char flags[8];
		size_t flen = 0;
		int has_minus = 0;
		while (*p == '-' || *p == '+' || *p == ' ' || *p == '#' || *p == '0') {
			if (*p == '-')
				has_minus = 1;
			if (flen + 1 < sizeof(flags))
				flags[flen++] = *p;
			p++;
		}
		flags[flen] = '\0';

		/* Width */
		int has_w = 0, w_val = 0;
		if (*p == '*') {
			if (ai >= df->arg_count || vals[ai].type != AVR_BINLOG_ARG_I32)
				break;
			int64_t w64 = vals[ai++].u.i32;
			if (w64 < 0) {
				has_minus = 1;
				w64 = -w64;
			}
			if (w64 > AVR_BINLOG_MAX_FMT_WIDTH)
				w64 = AVR_BINLOG_MAX_FMT_WIDTH;
			w_val = (int)w64;
			has_w = 1;
			p++;
		} else if (*p >= '0' && *p <= '9') {
			int64_t w64 = 0;
			while (*p >= '0' && *p <= '9') {
				if (w64 <= AVR_BINLOG_MAX_FMT_WIDTH)
					w64 = w64 * 10 + (*p - '0');
				p++;
			}
			if (w64 > AVR_BINLOG_MAX_FMT_WIDTH)
				w64 = AVR_BINLOG_MAX_FMT_WIDTH;
			w_val = (int)w64;
			has_w = 1;
		}

		/* Precision */
		int has_p = 0, p_val = 0;
		if (*p == '.') {
			p++;
			if (*p == '*') {
				if (ai >= df->arg_count || vals[ai].type != AVR_BINLOG_ARG_I32)
					break;
				int32_t pv = vals[ai++].u.i32;
				/* Negative precision means omitted per ISO C */
				if (pv >= 0) {
					p_val = pv > AVR_BINLOG_MAX_FMT_WIDTH ? AVR_BINLOG_MAX_FMT_WIDTH : pv;
					has_p = 1;
				}
				p++;
			} else {
				int64_t p64 = 0;
				while (*p >= '0' && *p <= '9') {
					if (p64 <= AVR_BINLOG_MAX_FMT_WIDTH)
						p64 = p64 * 10 + (*p - '0');
					p++;
				}
				p_val = (int)(p64 > AVR_BINLOG_MAX_FMT_WIDTH ? AVR_BINLOG_MAX_FMT_WIDTH : p64);
				has_p = 1;
			}
		}

		/* Length modifiers: preserve hh/h for 32-bit ints, strip l/ll/z/t/j */
		const char * sub_len = "";
		if (p[0] == 'h' && p[1] == 'h') {
			sub_len = "hh";
			p += 2;
		} else if (p[0] == 'h') {
			sub_len = "h";
			p += 1;
		} else if (p[0] == 'l' && p[1] == 'l') {
			p += 2;
		} else if (p[0] == 'l' || p[0] == 'z' || p[0] == 't' || p[0] == 'j') {
			p += 1;
		}

		char conv = *p;
		if (!conv || ai >= df->arg_count)
			break;
		p++;

		const dec_arg_val_t * v = &vals[ai++];
		if (!_conv_matches_type(conv, v->type)) {
			size_t lit = (size_t)(p - spec_start);
			if (lit >= out_cap - opos)
				lit = out_cap - 1 - opos;
			memcpy(out + opos, spec_start, lit);
			opos += lit;
			continue;
		}

		/* Build canonical, type-safe specifier */
		char spec[48];
		size_t sp = 0;
		spec[sp++] = '%';
		if (has_minus && !strchr(flags, '-'))
			spec[sp++] = '-';
		for (size_t i = 0; i < flen && sp + 24 < sizeof(spec); i++)
			spec[sp++] = flags[i];
		if (has_w)
			sp += (size_t)snprintf(spec + sp, sizeof(spec) - sp, "%d", w_val);
		if (has_p)
			sp += (size_t)snprintf(spec + sp, sizeof(spec) - sp, ".%d", p_val);
		if (v->type == AVR_BINLOG_ARG_I64 || v->type == AVR_BINLOG_ARG_U64) {
			spec[sp++] = 'l';
			spec[sp++] = 'l';
		} else if ((v->type == AVR_BINLOG_ARG_I32 || v->type == AVR_BINLOG_ARG_U32) && sub_len[0]) {
			for (const char * q = sub_len; *q; q++)
				spec[sp++] = *q;
		}
		spec[sp++] = conv;
		spec[sp] = '\0';

		int wrote = 0;
		size_t rem = out_cap - opos;
		switch (v->type) {
		case AVR_BINLOG_ARG_I32:
		case AVR_BINLOG_ARG_CHAR:
			wrote = snprintf(out + opos, rem, spec, (int)v->u.i32);
			break;
		case AVR_BINLOG_ARG_U32:
			wrote = snprintf(out + opos, rem, spec, (unsigned int)v->u.u32);
			break;
		case AVR_BINLOG_ARG_I64:
			wrote = snprintf(out + opos, rem, spec, (long long)v->u.i64);
			break;
		case AVR_BINLOG_ARG_U64:
			wrote = snprintf(out + opos, rem, spec, (unsigned long long)v->u.u64);
			break;
		case AVR_BINLOG_ARG_F64:
			wrote = snprintf(out + opos, rem, spec, v->u.f64);
			break;
		case AVR_BINLOG_ARG_PTR:
			wrote = snprintf(out + opos, rem, spec, (void *)(uintptr_t)v->u.u64);
			break;
		case AVR_BINLOG_ARG_STR:
		case AVR_BINLOG_ARG_STR_PREC:
			wrote = snprintf(out + opos, rem, spec, v->u.str ? v->u.str : "(null)");
			break;
		default:
			break;
		}
		if (wrote > 0) {
			if ((size_t)wrote >= rem)
				opos = out_cap - 1;
			else
				opos += (size_t)wrote;
		}
	}
	out[opos] = '\0';
}

static void
_print_json_escaped(FILE * out, const char * s)
{
	fputc('"', out);
	for (const unsigned char * p = (const unsigned char *)s; *p; p++) {
		switch (*p) {
		case '"':  fputs("\\\"", out); break;
		case '\\': fputs("\\\\", out); break;
		case '\n': fputs("\\n", out);  break;
		case '\r': fputs("\\r", out);  break;
		case '\t': fputs("\\t", out);  break;
		default:
			if (*p < 0x20 || *p >= 0x80)
				fprintf(out, "\\u%04x", *p);
			else
				fputc(*p, out);
			break;
		}
	}
	fputc('"', out);
}

static void
_emit_decoded_line(
		FILE * out,
		const avr_binlog_decode_opts_t * opts,
		uint64_t cycle,
		uint32_t pc,
		uint8_t level,
		uint16_t fmt_id,
		const char * msg)
{
	if (opts->raw) {
		fputs(msg, out);
		return;
	}
	if (opts->json) {
		if (pc == 0xffffffffu)
			fprintf(out, "{\"cycle\":%" PRIu64 ",\"pc\":null,\"level\":\"%s\",\"fmt_id\":%u,\"msg\":",
					cycle, _level_name(level), (unsigned)fmt_id);
		else
			fprintf(out, "{\"cycle\":%" PRIu64 ",\"pc\":%" PRIu32 ",\"level\":\"%s\",\"fmt_id\":%u,\"msg\":",
					cycle, pc, _level_name(level), (unsigned)fmt_id);
		_print_json_escaped(out, msg);
		fputs("}\n", out);
		return;
	}
	size_t len = strlen(msg);
	while (len > 0 && (msg[len - 1] == '\n' || msg[len - 1] == '\r'))
		len--;
	if (pc == 0xffffffffu)
		fprintf(out, "[%12" PRIu64 "] -------- %-5s %.*s\n",
				cycle, _level_name(level), (int)len, msg);
	else
		fprintf(out, "[%12" PRIu64 "] 0x%06" PRIx32 " %-5s %.*s\n",
				cycle, pc, _level_name(level), (int)len, msg);
}

typedef struct tail_line_t {
	uint64_t	cycle;
	uint32_t	pc;
	uint16_t	fmt_id;
	uint8_t		level;
	char *		msg;
} tail_line_t;

int
avr_binlog_decode_file(
		const char * path,
		FILE * out,
		const avr_binlog_decode_opts_t * opts_in)
{
	if (!path || !out)
		return -1;

	avr_binlog_decode_opts_t opts;
	if (opts_in)
		opts = *opts_in;
	else
		memset(&opts, 0, sizeof(opts));

	uint32_t pc_min = opts.has_pc_filter ? opts.pc_min : 0;
	uint32_t pc_max = opts.has_pc_filter ? opts.pc_max : UINT32_MAX;
	uint64_t cyc_min = opts.has_cycle_filter ? opts.cycle_min : 0;
	uint64_t cyc_max = opts.has_cycle_filter ? opts.cycle_max : UINT64_MAX;

	avr_creader_t r;
	if (avr_creader_open(&r, path) < 0)
		return -1;

	int dec_err = 0;
	size_t fmts_cap = 256;
	dec_fmt_t * fmts = NULL;
	tail_line_t * tail_buf = NULL;
	size_t tail_cap = 0, tail_pos = 0, tail_count = 0;

	avr_binlog_file_hdr_t hdr;
	if (avr_creader_read(&r, &hdr, sizeof(hdr)) != sizeof(hdr) ||
		memcmp(hdr.magic, AVR_BINLOG_MAGIC, 4) != 0 ||
		hdr.version != AVR_BINLOG_VERSION) {
		fprintf(stderr, "Invalid simlog header in '%s'\n", path);
		dec_err = 1;
		goto cleanup;
	}
	hdr.mmcu[sizeof(hdr.mmcu) - 1] = '\0';

	if (!opts.raw && !opts.json) {
		fprintf(out, "# simavr binary log: mcu=%s freq=%" PRIu32 "Hz%s\n",
				hdr.mmcu[0] ? hdr.mmcu : "unknown", hdr.frequency,
				(hdr.flags & AVR_BINLOG_HDR_FLAG_RING_WRAPPED) ? " (ring tail)" : "");
	}

	fmts = calloc(fmts_cap, sizeof(*fmts));
	if (!fmts) {
		dec_err = 1;
		goto cleanup;
	}

	if (opts.tail > 0) {
		if (opts.tail > SIZE_MAX / sizeof(*tail_buf)) {
			dec_err = 1;
			goto cleanup;
		}
		tail_cap = (size_t)opts.tail;
		tail_buf = calloc(tail_cap, sizeof(*tail_buf));
		if (!tail_buf) {
			dec_err = 1;
			goto cleanup;
		}
	}

	uint64_t cur_cycle = 0;
	uint64_t matched = 0, printed = 0;
	uint8_t rec_type = 0;
	char msg_buf[4608];

	while (avr_creader_read(&r, &rec_type, 1) == 1) {
		if (rec_type == AVR_BINLOG_REC_FMT_DEF) {
			uint8_t fhdr[5];
			if (avr_creader_read(&r, fhdr, 5) != 5) {
				dec_err = 1;
				break;
			}
			uint8_t argc = fhdr[0];
			uint16_t fid, flen;
			memcpy(&fid, fhdr + 1, 2);
			memcpy(&flen, fhdr + 3, 2);
			if (argc > AVR_BINLOG_MAX_ARGS || fid == 0) {
				dec_err = 1;
				break;
			}
			if (fid >= fmts_cap) {
				size_t ncap = fmts_cap;
				while (ncap <= fid)
					ncap *= 2;
				dec_fmt_t * nf = realloc(fmts, ncap * sizeof(*nf));
				if (!nf) {
					dec_err = 1;
					break;
				}
				memset(nf + fmts_cap, 0, (ncap - fmts_cap) * sizeof(*nf));
				fmts = nf;
				fmts_cap = ncap;
			}
			dec_fmt_t * df = &fmts[fid];
			free(df->str);
			df->str = malloc((size_t)flen + 1);
			if (!df->str) {
				dec_err = 1;
				break;
			}
			df->arg_count = argc;
			if ((argc && avr_creader_read(&r, df->arg_types, argc) != argc) ||
				(flen && avr_creader_read(&r, df->str, flen) != flen)) {
				free(df->str);
				df->str = NULL;
				dec_err = 1;
				break;
			}
			df->str[flen] = '\0';
		} else if (rec_type == AVR_BINLOG_REC_EVENT) {
			uint8_t ehdr[15];
			if (avr_creader_read(&r, ehdr, 15) != 15) {
				dec_err = 1;
				break;
			}
			uint8_t level = ehdr[0];
			uint16_t fid;
			uint32_t pc;
			uint64_t delta;
			memcpy(&fid, ehdr + 1, 2);
			memcpy(&pc, ehdr + 3, 4);
			memcpy(&delta, ehdr + 7, 8);
			cur_cycle += delta;

			if (fid == 0) {
				uint16_t len = 0;
				if (avr_creader_read(&r, &len, 2) != 2) {
					dec_err = 1;
					break;
				}
				size_t take = len < sizeof(msg_buf) - 1 ? len : sizeof(msg_buf) - 1;
				if (take && avr_creader_read(&r, msg_buf, take) != take) {
					dec_err = 1;
					break;
				}
				msg_buf[take] = '\0';
				if (len > take) {
					char discard[256];
					size_t skip_rem = len - take;
					while (skip_rem > 0) {
						size_t chunk = skip_rem < sizeof(discard) ? skip_rem : sizeof(discard);
						if (avr_creader_read(&r, discard, chunk) != chunk) {
							dec_err = 1;
							break;
						}
						skip_rem -= chunk;
					}
					if (dec_err)
						break;
				}
			} else if (fid < fmts_cap && fmts[fid].str) {
				dec_fmt_t * df = &fmts[fid];
				dec_arg_val_t vals[AVR_BINLOG_MAX_ARGS];
				memset(vals, 0, sizeof(vals));
				int ok = 1;
				for (uint8_t i = 0; i < df->arg_count; i++) {
					vals[i].type = df->arg_types[i];
					switch (vals[i].type) {
					case AVR_BINLOG_ARG_I32:
					case AVR_BINLOG_ARG_CHAR:
						ok = (avr_creader_read(&r, &vals[i].u.i32, 4) == 4);
						break;
					case AVR_BINLOG_ARG_U32:
						ok = (avr_creader_read(&r, &vals[i].u.u32, 4) == 4);
						break;
					case AVR_BINLOG_ARG_I64:
						ok = (avr_creader_read(&r, &vals[i].u.i64, 8) == 8);
						break;
					case AVR_BINLOG_ARG_U64:
					case AVR_BINLOG_ARG_PTR:
						ok = (avr_creader_read(&r, &vals[i].u.u64, 8) == 8);
						break;
					case AVR_BINLOG_ARG_F64:
						ok = (avr_creader_read(&r, &vals[i].u.f64, 8) == 8);
						break;
					case AVR_BINLOG_ARG_STR:
					case AVR_BINLOG_ARG_STR_PREC: {
						uint16_t slen = 0;
						if (avr_creader_read(&r, &slen, 2) != 2) {
							ok = 0;
							break;
						}
						if (slen == 0xffff) {
							vals[i].u.str = NULL;
						} else {
							vals[i].u.str = malloc((size_t)slen + 1);
							if (!vals[i].u.str ||
								(slen && avr_creader_read(&r, vals[i].u.str, slen) != slen)) {
								ok = 0;
								break;
							}
							vals[i].u.str[slen] = '\0';
						}
						break;
					}
					default:
						ok = 0;
						break;
					}
					if (!ok)
						break;
				}
				if (ok)
					_format_message(df, vals, msg_buf, sizeof(msg_buf));
				for (uint8_t i = 0; i < df->arg_count; i++) {
					if (vals[i].type == AVR_BINLOG_ARG_STR ||
						vals[i].type == AVR_BINLOG_ARG_STR_PREC)
						free(vals[i].u.str);
				}
				if (!ok) {
					dec_err = 1;
					break;
				}
			} else {
				dec_err = 1;
				break;
			}

			/* Apply filters */
			if (opts.max_level > 0 && level > opts.max_level)
				continue;
			if (cur_cycle < cyc_min || cur_cycle > cyc_max)
				continue;
			if (opts.has_pc_filter && (pc == 0xffffffffu || pc < pc_min || pc > pc_max))
				continue;
			if (opts.grep && !strstr(msg_buf, opts.grep))
				continue;

			matched++;
			if (matched <= opts.skip)
				continue;

			if (tail_cap > 0) {
				free(tail_buf[tail_pos].msg);
				tail_buf[tail_pos].cycle = cur_cycle;
				tail_buf[tail_pos].pc = pc;
				tail_buf[tail_pos].fmt_id = fid;
				tail_buf[tail_pos].level = level;
				tail_buf[tail_pos].msg = strdup(msg_buf);
				if (!tail_buf[tail_pos].msg) {
					dec_err = 1;
					break;
				}
				tail_pos = (tail_pos + 1) % tail_cap;
				if (tail_count < tail_cap)
					tail_count++;
			} else {
				_emit_decoded_line(out, &opts, cur_cycle, pc, level, fid, msg_buf);
				printed++;
				if (opts.limit && printed >= opts.limit)
					break;
			}
		} else {
			dec_err = 1;
			break;
		}
	}

	if (r.error)
		dec_err = 1;

	if (tail_buf) {
		size_t start = (tail_count == tail_cap) ? tail_pos : 0;
		for (size_t i = 0; i < tail_count; i++) {
			tail_line_t * tl = &tail_buf[(start + i) % tail_cap];
			if (tl->msg)
				_emit_decoded_line(out, &opts, tl->cycle, tl->pc, tl->level, tl->fmt_id, tl->msg);
			free(tl->msg);
		}
		free(tail_buf);
	}

cleanup:
	if (fmts) {
		for (size_t i = 0; i < fmts_cap; i++)
			free(fmts[i].str);
		free(fmts);
	}
	avr_creader_close(&r);
	return dec_err ? -1 : 0;
}
