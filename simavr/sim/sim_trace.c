/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_trace.c

	Fast binary instruction trace logger with circular in-memory ring buffer,
	inline zstd/gzip streaming compression, and offline AVR disassembler/decoder.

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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_core.h"
#include "sim_cstream.h"
#include "sim_elf.h"
#include "sim_trace.h"

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(avr_trace_rec_t) == 16, "avr_trace_rec_t must be 16 bytes");
_Static_assert(sizeof(avr_trace_file_hdr_t) == 56, "avr_trace_file_hdr_t must be 56 bytes");
#endif

#define AVR_TRACE_STREAM_RECS	16384	/* 16384 * 16B = 256 KB per flush */

typedef struct avr_trace_priv_t {
	avr_t *			avr;
	char *			filename;
	avr_cwriter_t	cw;
	int				header_written;
	uint64_t		last_cycle;
} avr_trace_priv_t;

static size_t
_next_pow2(size_t n)
{
	if (n < 64)
		return 64;
	n--;
	n |= n >> 1;
	n |= n >> 2;
	n |= n >> 4;
	n |= n >> 8;
	n |= n >> 16;
#if SIZE_MAX > 0xffffffffu
	n |= n >> 32;
#endif
	return n + 1;
}

static int
_trace_write_header(avr_trace_t * t, uint32_t hdr_flags)
{
	avr_trace_priv_t * p = (avr_trace_priv_t *)t->priv;
	if (p->header_written)
		return 0;
	if (!p->cw.fp && avr_cwriter_open(&p->cw, p->filename, 0) < 0)
		return -1;

	avr_trace_file_hdr_t hdr;
	memset(&hdr, 0, sizeof(hdr));
	memcpy(hdr.magic, AVR_TRACE_MAGIC, 4);
	hdr.version = AVR_TRACE_VERSION;
	hdr.frequency = p->avr->frequency;
	hdr.flash_size = p->avr->flash ? (p->avr->flashend + 1) : 0;
	hdr.rec_size = (uint32_t)sizeof(avr_trace_rec_t);
	hdr.flags = hdr_flags;
	snprintf(hdr.mmcu, sizeof(hdr.mmcu), "%s", p->avr->mmcu ? p->avr->mmcu : "");

	if (avr_cwriter_write(&p->cw, &hdr, sizeof(hdr)) < 0)
		return -1;
	if (hdr.flash_size > 0 && avr_cwriter_write(&p->cw, p->avr->flash, hdr.flash_size) < 0)
		return -1;

	p->header_written = 1;
	return 0;
}

static int
_trace_write_records_delta(avr_trace_priv_t * p, avr_trace_rec_t * recs, size_t count)
{
	if (!count)
		return 0;
	uint64_t prev = p->last_cycle;
	for (size_t i = 0; i < count; i++) {
		uint64_t c = recs[i].cycle;
		recs[i].cycle = c - prev;
		prev = c;
	}
	p->last_cycle = prev;
	return avr_cwriter_write(&p->cw, recs, count * sizeof(avr_trace_rec_t));
}

void
avr_trace_flush_chunk(avr_trace_t * t)
{
	if (!t || !t->pos || t->is_ring)
		return;
	avr_trace_priv_t * p = (avr_trace_priv_t *)t->priv;
	if (!p->header_written) {
		if (_trace_write_header(t, AVR_TRACE_HDR_FLAG_CYCLE_DELTA) < 0) {
			t->pos = 0;
			return;
		}
	}
	_trace_write_records_delta(p, t->buf, t->pos);
	t->pos = 0;
}

avr_trace_t *
avr_trace_open(
		struct avr_t * avr,
		const char * filename,
		size_t ring_records)
{
	if (!avr || !filename || !filename[0])
		return NULL;

	if (avr->bin_trace)
		avr_trace_close(avr);

	int comp = AVR_CSTREAM_NONE;
	if (avr_cstream_comp_from_path(filename, &comp) < 0)
		return NULL;

	size_t cap;
	if (ring_records > 0) {
		size_t max_recs = (SIZE_MAX / sizeof(avr_trace_rec_t)) / 2;
		if (ring_records > max_recs)
			return NULL;
		cap = _next_pow2(ring_records);
	} else {
		cap = AVR_TRACE_STREAM_RECS;
	}

	avr_trace_t * t = calloc(1, sizeof(*t));
	avr_trace_priv_t * p = calloc(1, sizeof(*p));
	if (!t || !p) {
		free(t);
		free(p);
		return NULL;
	}

	p->avr = avr;
	p->filename = strdup(filename);
	t->priv = p;
	t->enabled = 1;
	t->pc_min = 0;
	t->pc_max = UINT32_MAX;
	t->cycle_min = 0;
	t->cycle_max = UINT64_MAX;
	t->is_ring = ring_records > 0 ? 1 : 0;
	t->cap = cap;
	t->mask = t->is_ring ? (cap - 1) : 0;

	t->buf = malloc(t->cap * sizeof(avr_trace_rec_t));
	if (!t->buf || !p->filename) {
		free(t->buf);
		free(p->filename);
		free(p);
		free(t);
		return NULL;
	}

	/* Validate and open output file upfront in both streaming and ring modes */
	if (avr_cwriter_open(&p->cw, p->filename, 0) < 0) {
		free(t->buf);
		free(p->filename);
		free(p);
		free(t);
		return NULL;
	}

	avr->bin_trace = t;
	avr_core_invalidate_decode_cache(avr);
	return t;
}

void
avr_trace_set_filter(
		avr_trace_t * t,
		uint32_t pc_min,
		uint32_t pc_max,
		uint64_t cycle_min,
		uint64_t cycle_max)
{
	if (!t)
		return;
	t->pc_min = pc_min;
	t->pc_max = pc_max;
	t->cycle_min = cycle_min;
	t->cycle_max = cycle_max;
	t->has_filter = (pc_min != 0 || pc_max != UINT32_MAX ||
					 cycle_min != 0 || cycle_max != UINT64_MAX) ? 1 : 0;
}

void
avr_trace_set_enabled(avr_trace_t * t, int enabled)
{
	if (t)
		t->enabled = enabled ? 1 : 0;
}

int
avr_trace_flush(avr_trace_t * t)
{
	if (!t)
		return -1;
	avr_trace_priv_t * p = (avr_trace_priv_t *)t->priv;
	if (!t->is_ring) {
		avr_trace_flush_chunk(t);
		return p->cw.fp ? avr_cwriter_flush(&p->cw) : 0;
	}

	/* Ring mode: write complete snapshot (header + flash + tail) */
	if (p->header_written) {
		avr_cwriter_close(&p->cw);
		p->header_written = 0;
	}
	p->last_cycle = 0;

	int full = t->total >= t->cap;
	int wrapped = t->total > t->cap;
	uint32_t flags = AVR_TRACE_HDR_FLAG_CYCLE_DELTA |
		(wrapped ? AVR_TRACE_HDR_FLAG_RING_WRAPPED : 0);
	if (_trace_write_header(t, flags) < 0) {
		avr_cwriter_close(&p->cw);
		return -1;
	}

	/* Convert ring records to deltas in small stack chunks without mutating ring */
	avr_trace_rec_t stage[256];
	size_t count = full ? t->cap : t->pos;
	size_t idx = full ? t->pos : 0;
	int rc = 0;
	while (count > 0) {
		size_t n = count < 256 ? count : 256;
		for (size_t i = 0; i < n; i++) {
			stage[i] = t->buf[idx];
			idx = (idx + 1) & t->mask;
		}
		if (_trace_write_records_delta(p, stage, n) < 0) {
			rc = -1;
			break;
		}
		count -= n;
	}
	if (avr_cwriter_close(&p->cw) < 0)
		rc = -1;
	return rc;
}

void
avr_trace_close(struct avr_t * avr)
{
	if (!avr || !avr->bin_trace)
		return;
	avr_trace_t * t = (avr_trace_t *)avr->bin_trace;
	avr_trace_priv_t * p = (avr_trace_priv_t *)t->priv;

	avr->bin_trace = NULL;
	avr_core_invalidate_decode_cache(avr);

	int rc = 0;
	if (t->is_ring) {
		rc = avr_trace_flush(t);
	} else {
		if (!p->header_written && _trace_write_header(t, AVR_TRACE_HDR_FLAG_CYCLE_DELTA) < 0)
			rc = -1;
		avr_trace_flush_chunk(t);
		if (avr_cwriter_close(&p->cw) < 0)
			rc = -1;
	}
	if (rc < 0)
		fprintf(stderr, "simavr: write error on binary trace '%s'\n",
				p->filename ? p->filename : "");

	free(t->buf);
	free(p->filename);
	free(p);
	free(t);
}

/* ============================================================================
 * Compact AVR Disassembler (for offline binary trace decoding)
 * ============================================================================ */

static inline uint16_t
_rd16(const uint8_t * flash, uint32_t flash_size, uint32_t pc)
{
	if (!flash || pc >= flash_size || flash_size - pc < 2)
		return 0;
	return (uint16_t)(flash[pc] | ((uint16_t)flash[pc + 1] << 8));
}

int
avr_trace_disasm(
		const uint8_t * flash,
		uint32_t flash_size,
		uint32_t pc,
		char * out,
		size_t out_size)
{
	if (!flash || pc >= flash_size || flash_size - pc < 2) {
		snprintf(out, out_size, ".word 0x????");
		return 2;
	}
	uint16_t op = _rd16(flash, flash_size, pc);
	uint16_t op2 = (flash_size - pc >= 4) ? _rd16(flash, flash_size, pc + 2) : 0;

	uint8_t d5 = (uint8_t)((op >> 4) & 0x1f);
	uint8_t r5 = (uint8_t)(((op >> 5) & 0x10) | (op & 0x0f));
	uint8_t d4 = (uint8_t)(((op >> 4) & 0x0f) + 16);
	uint8_t K8 = (uint8_t)(((op >> 4) & 0xf0) | (op & 0x0f));
	uint8_t q6 = (uint8_t)(((op >> 8) & 0x20) | ((op >> 7) & 0x18) | (op & 0x07));

	switch (op & 0xf000) {
		case 0x0000:
			if (op == 0x0000) { snprintf(out, out_size, "nop"); return 2; }
			switch (op & 0xfc00) {
				case 0x0000:
					if ((op & 0xff00) == 0x0100) {
						uint8_t d = (uint8_t)(((op >> 4) & 0xf) * 2);
						uint8_t r = (uint8_t)((op & 0xf) * 2);
						snprintf(out, out_size, "movw r%u, r%u", d, r);
						return 2;
					}
					if ((op & 0xff00) == 0x0200) {
						snprintf(out, out_size, "muls r%u, r%u", d4, (unsigned)((op & 0xf) + 16));
						return 2;
					}
					if ((op & 0xff00) == 0x0300) {
						uint8_t d3 = (uint8_t)(((op >> 4) & 7) + 16);
						uint8_t r3 = (uint8_t)((op & 7) + 16);
						const char * mn = (op & 0x88) == 0x00 ? "mulsu" :
										  (op & 0x88) == 0x08 ? "fmul" :
										  (op & 0x88) == 0x80 ? "fmuls" : "fmulsu";
						snprintf(out, out_size, "%s r%u, r%u", mn, d3, r3);
						return 2;
					}
					break;
				case 0x0400: snprintf(out, out_size, "cpc r%u, r%u", d5, r5); return 2;
				case 0x0800: snprintf(out, out_size, "sbc r%u, r%u", d5, r5); return 2;
				case 0x0c00:
					if (d5 == r5) snprintf(out, out_size, "lsl r%u", d5);
					else snprintf(out, out_size, "add r%u, r%u", d5, r5);
					return 2;
			}
			break;
		case 0x1000:
			switch (op & 0xfc00) {
				case 0x1000: snprintf(out, out_size, "cpse r%u, r%u", d5, r5); return 2;
				case 0x1400: snprintf(out, out_size, "cp r%u, r%u", d5, r5); return 2;
				case 0x1800: snprintf(out, out_size, "sub r%u, r%u", d5, r5); return 2;
				case 0x1c00:
					if (d5 == r5) snprintf(out, out_size, "rol r%u", d5);
					else snprintf(out, out_size, "adc r%u, r%u", d5, r5);
					return 2;
			}
			break;
		case 0x2000:
			switch (op & 0xfc00) {
				case 0x2000:
					if (d5 == r5) snprintf(out, out_size, "tst r%u", d5);
					else snprintf(out, out_size, "and r%u, r%u", d5, r5);
					return 2;
				case 0x2400:
					if (d5 == r5) snprintf(out, out_size, "clr r%u", d5);
					else snprintf(out, out_size, "eor r%u, r%u", d5, r5);
					return 2;
				case 0x2800: snprintf(out, out_size, "or r%u, r%u", d5, r5); return 2;
				case 0x2c00: snprintf(out, out_size, "mov r%u, r%u", d5, r5); return 2;
			}
			break;
		case 0x3000: snprintf(out, out_size, "cpi r%u, 0x%02x", d4, K8); return 2;
		case 0x4000: snprintf(out, out_size, "sbci r%u, 0x%02x", d4, K8); return 2;
		case 0x5000: snprintf(out, out_size, "subi r%u, 0x%02x", d4, K8); return 2;
		case 0x6000: snprintf(out, out_size, "ori r%u, 0x%02x", d4, K8); return 2;
		case 0x7000: snprintf(out, out_size, "andi r%u, 0x%02x", d4, K8); return 2;
		case 0x8000:
		case 0xa000: {
			char ptr = (op & 0x0008) ? 'Y' : 'Z';
			if (op & 0x0200) {
				if (q6) snprintf(out, out_size, "std %c+%u, r%u", ptr, q6, d5);
				else snprintf(out, out_size, "st %c, r%u", ptr, d5);
			} else {
				if (q6) snprintf(out, out_size, "ldd r%u, %c+%u", d5, ptr, q6);
				else snprintf(out, out_size, "ld r%u, %c", d5, ptr);
			}
			return 2;
		}
		case 0x9000:
			if ((op & 0xfe0f) == 0x9000) {
				snprintf(out, out_size, "lds r%u, 0x%04x", d5, op2); return 4;
			}
			if ((op & 0xfe0f) == 0x9200) {
				snprintf(out, out_size, "sts 0x%04x, r%u", op2, d5); return 4;
			}
			if ((op & 0xfe0c) == 0x940c) {
				uint32_t k = (((uint32_t)(op & 0x01f0) << 13) | ((uint32_t)(op & 1) << 16) | op2) << 1;
				snprintf(out, out_size, "%s 0x%04x", (op & 2) ? "call" : "jmp", k);
				return 4;
			}
			if ((op & 0xff00) == 0x9600 || (op & 0xff00) == 0x9700) {
				uint8_t p = (uint8_t)(24 + ((op >> 4) & 3) * 2);
				uint8_t k = (uint8_t)(((op >> 2) & 0x30) | (op & 0x0f));
				snprintf(out, out_size, "%s r%u, 0x%02x", (op & 0x0100) ? "sbiw" : "adiw", p, k);
				return 2;
			}
			if ((op & 0xfc00) == 0x9800) {
				const char * mn = (op & 0x0300) == 0x0000 ? "cbi" :
								  (op & 0x0300) == 0x0100 ? "sbic" :
								  (op & 0x0300) == 0x0200 ? "sbi" : "sbis";
				snprintf(out, out_size, "%s 0x%02x, %u", mn, (op >> 3) & 0x1f, op & 7);
				return 2;
			}
			if ((op & 0xfc00) == 0x9c00) {
				snprintf(out, out_size, "mul r%u, r%u", d5, r5); return 2;
			}
			if ((op & 0xfe00) == 0x9000) {
				switch (op & 0x0f) {
					case 0x1: snprintf(out, out_size, "ld r%u, Z+", d5); return 2;
					case 0x2: snprintf(out, out_size, "ld r%u, -Z", d5); return 2;
					case 0x4: snprintf(out, out_size, "lpm r%u, Z", d5); return 2;
					case 0x5: snprintf(out, out_size, "lpm r%u, Z+", d5); return 2;
					case 0x6: snprintf(out, out_size, "elpm r%u, Z", d5); return 2;
					case 0x7: snprintf(out, out_size, "elpm r%u, Z+", d5); return 2;
					case 0x9: snprintf(out, out_size, "ld r%u, Y+", d5); return 2;
					case 0xa: snprintf(out, out_size, "ld r%u, -Y", d5); return 2;
					case 0xc: snprintf(out, out_size, "ld r%u, X", d5); return 2;
					case 0xd: snprintf(out, out_size, "ld r%u, X+", d5); return 2;
					case 0xe: snprintf(out, out_size, "ld r%u, -X", d5); return 2;
					case 0xf: snprintf(out, out_size, "pop r%u", d5); return 2;
				}
			}
			if ((op & 0xfe00) == 0x9200) {
				switch (op & 0x0f) {
					case 0x1: snprintf(out, out_size, "st Z+, r%u", d5); return 2;
					case 0x2: snprintf(out, out_size, "st -Z, r%u", d5); return 2;
					case 0x9: snprintf(out, out_size, "st Y+, r%u", d5); return 2;
					case 0xa: snprintf(out, out_size, "st -Y, r%u", d5); return 2;
					case 0xc: snprintf(out, out_size, "st X, r%u", d5); return 2;
					case 0xd: snprintf(out, out_size, "st X+, r%u", d5); return 2;
					case 0xe: snprintf(out, out_size, "st -X, r%u", d5); return 2;
					case 0xf: snprintf(out, out_size, "push r%u", d5); return 2;
				}
			}
			if ((op & 0xfe00) == 0x9400) {
				switch (op) {
					case 0x9409: snprintf(out, out_size, "ijmp"); return 2;
					case 0x9419: snprintf(out, out_size, "eijmp"); return 2;
					case 0x9508: snprintf(out, out_size, "ret"); return 2;
					case 0x9509: snprintf(out, out_size, "icall"); return 2;
					case 0x9518: snprintf(out, out_size, "reti"); return 2;
					case 0x9519: snprintf(out, out_size, "eicall"); return 2;
					case 0x9588: snprintf(out, out_size, "sleep"); return 2;
					case 0x9598: snprintf(out, out_size, "break"); return 2;
					case 0x95a8: snprintf(out, out_size, "wdr"); return 2;
					case 0x95c8: snprintf(out, out_size, "lpm"); return 2;
					case 0x95d8: snprintf(out, out_size, "elpm"); return 2;
					case 0x95e8: snprintf(out, out_size, "spm"); return 2;
					case 0x95f8: snprintf(out, out_size, "spm Z+"); return 2;
				}
				if ((op & 0xff0f) == 0x9408) {
					static const char * const se_mn[8] = {
						"sec","sez","sen","sev","ses","seh","set","sei"
					};
					static const char * const cl_mn[8] = {
						"clc","clz","cln","clv","cls","clh","clt","cli"
					};
					int b = (op >> 4) & 7;
					snprintf(out, out_size, "%s", (op & 0x0080) ? cl_mn[b] : se_mn[b]);
					return 2;
				}
				switch (op & 0x0f) {
					case 0x0: snprintf(out, out_size, "com r%u", d5); return 2;
					case 0x1: snprintf(out, out_size, "neg r%u", d5); return 2;
					case 0x2: snprintf(out, out_size, "swap r%u", d5); return 2;
					case 0x3: snprintf(out, out_size, "inc r%u", d5); return 2;
					case 0x5: snprintf(out, out_size, "asr r%u", d5); return 2;
					case 0x6: snprintf(out, out_size, "lsr r%u", d5); return 2;
					case 0x7: snprintf(out, out_size, "ror r%u", d5); return 2;
					case 0xa: snprintf(out, out_size, "dec r%u", d5); return 2;
				}
			}
			break;
		case 0xb000: {
			uint8_t a = (uint8_t)(((op >> 5) & 0x30) | (op & 0x0f));
			if (op & 0x0800)
				snprintf(out, out_size, "out 0x%02x, r%u", a, d5);
			else
				snprintf(out, out_size, "in r%u, 0x%02x", d5, a);
			return 2;
		}
		case 0xc000:
		case 0xd000: {
			int16_t k = (int16_t)((int16_t)(op << 4) >> 4);
			uint32_t target = (uint32_t)((int32_t)pc + 2 + (int32_t)k * 2);
			if (flash_size)
				target &= (flash_size - 1);
			snprintf(out, out_size, "%s 0x%04x", (op & 0x1000) ? "rcall" : "rjmp", target);
			return 2;
		}
		case 0xe000:
			snprintf(out, out_size, "ldi r%u, 0x%02x", d4, K8);
			return 2;
		case 0xf000:
			if ((op & 0xf800) == 0xf000) {
				static const char * const brbs_mn[8] = {
					"brcs","breq","brmi","brvs","brlt","brhs","brts","brie"
				};
				static const char * const brbc_mn[8] = {
					"brcc","brne","brpl","brvc","brge","brhc","brtc","brid"
				};
				int8_t k = (int8_t)((int8_t)((op >> 3) << 1) >> 1);
				uint32_t target = (uint32_t)((int32_t)pc + 2 + (int32_t)k * 2);
				int b = op & 7;
				snprintf(out, out_size, "%s 0x%04x", (op & 0x0400) ? brbc_mn[b] : brbs_mn[b], target);
				return 2;
			}
			if ((op & 0xfc08) == 0xf800) {
				snprintf(out, out_size, "%s r%u, %u", (op & 0x0200) ? "bst" : "bld", d5, op & 7);
				return 2;
			}
			if ((op & 0xfc08) == 0xfc00) {
				snprintf(out, out_size, "%s r%u, %u", (op & 0x0200) ? "sbrs" : "sbrc", d5, op & 7);
				return 2;
			}
			break;
	}
	snprintf(out, out_size, ".word 0x%04x", op);
	return 2;
}

/* ============================================================================
 * Streaming binary trace decoder (.simtrace, .simtrace.zst, .simtrace.gz)
 * ============================================================================ */

static void
_fmt_sreg(uint8_t sreg, char out[9])
{
	static const char bits[] = "CZNVSHTI";
	for (int i = 0; i < 8; i++)
		out[i] = (sreg & (1u << i)) ? bits[i] : '.';
	out[8] = '\0';
}

static void
_print_rec(
		FILE * out,
		const avr_trace_rec_t * r,
		const uint8_t * flash,
		uint32_t flash_size,
		const char ** sym_by_word,
		uint32_t sym_words)
{
	char dis[64];
	char sreg_str[9];
	avr_trace_disasm(flash, flash_size, r->pc, dis, sizeof(dis));
	_fmt_sreg(r->sreg, sreg_str);
	const char * sym = "";
	uint32_t w = r->pc >> 1;
	if (sym_by_word && w < sym_words && sym_by_word[w])
		sym = sym_by_word[w];
	fprintf(out, "%12" PRIu64 " %04x: %-24s %-24s sp=%04x sreg=%s\n",
			r->cycle, r->pc, sym, dis, r->sp, sreg_str);
}

int
avr_trace_decode_file(
		const char * trace_path,
		FILE * out,
		const avr_trace_decode_opts_t * opts)
{
	if (!trace_path || !out)
		return -1;

	avr_creader_t rd;
	if (avr_creader_open(&rd, trace_path) < 0)
		return -1;

	int rc = -1;
	uint8_t * flash = NULL;
	const char ** sym_by_word = NULL;
	uint32_t sym_words = 0;
	avr_trace_rec_t * tail_buf = NULL;
#if defined(HAVE_LIBELF) && ELF_SYMBOLS
	elf_firmware_t fw;
	memset(&fw, 0, sizeof(fw));
	int have_elf = 0;
#endif

	avr_trace_file_hdr_t hdr;
	if (avr_creader_read(&rd, &hdr, sizeof(hdr)) != sizeof(hdr) ||
		memcmp(hdr.magic, AVR_TRACE_MAGIC, 4) != 0 ||
		hdr.version != AVR_TRACE_VERSION ||
		hdr.rec_size != sizeof(avr_trace_rec_t)) {
		fprintf(stderr, "simavr: invalid or unsupported trace file '%s'\n", trace_path);
		goto cleanup;
	}
	hdr.mmcu[sizeof(hdr.mmcu) - 1] = '\0';

	if (hdr.flash_size > 0) {
		flash = malloc(hdr.flash_size);
		if (!flash || avr_creader_read(&rd, flash, hdr.flash_size) != hdr.flash_size) {
			fprintf(stderr, "simavr: truncated flash image in '%s'\n", trace_path);
			goto cleanup;
		}
	}

	/* Optional symbol table from ELF/AXF */
#if defined(HAVE_LIBELF) && ELF_SYMBOLS
	if (opts && opts->elf_path && opts->elf_path[0]) {
		if (elf_read_firmware(opts->elf_path, &fw) == 0) {
			have_elf = 1;
			if (fw.symbol && fw.symbolcount > 0) {
				sym_words = hdr.flash_size ? (hdr.flash_size >> 1) : 65536;
				sym_by_word = calloc(sym_words, sizeof(char *));
				if (sym_by_word) {
					uint32_t max_addr = sym_words << 1;
					for (uint32_t i = 0; i < fw.symbolcount; i++) {
						if (fw.symbol[i]->addr >= max_addr)
							continue;
						if (!strcmp(fw.symbol[i]->symbol, "_mmcu"))
							continue;
						uint32_t w = fw.symbol[i]->addr >> 1;
						if (w < sym_words && !sym_by_word[w])
							sym_by_word[w] = fw.symbol[i]->symbol;
					}
					const char * cur = NULL;
					for (uint32_t w = 0; w < sym_words; w++) {
						if (sym_by_word[w])
							cur = sym_by_word[w];
						else
							sym_by_word[w] = cur;
					}
				}
			}
		}
	}
#endif

	fprintf(out, "# simavr binary trace v%u  mcu=%s  freq=%u Hz  flash=%u B%s\n",
			hdr.version, hdr.mmcu, hdr.frequency, hdr.flash_size,
			(hdr.flags & AVR_TRACE_HDR_FLAG_RING_WRAPPED) ? "  [ring-tail]" : "");

	uint64_t skip = opts ? opts->skip : 0;
	uint64_t limit = opts ? opts->limit : 0;
	uint64_t tail = opts ? opts->tail : 0;
	uint32_t pc_min = (opts && opts->has_pc_filter) ? opts->pc_min : 0;
	uint32_t pc_max = (opts && opts->has_pc_filter) ? opts->pc_max : UINT32_MAX;
	uint64_t cyc_min = (opts && opts->has_cycle_filter) ? opts->cycle_min : 0;
	uint64_t cyc_max = (opts && opts->has_cycle_filter) ? opts->cycle_max : UINT64_MAX;

	size_t tail_pos = 0;
	uint64_t tail_seen = 0;
	if (tail > 0) {
		if (tail > SIZE_MAX / sizeof(avr_trace_rec_t))
			goto cleanup;
		tail_buf = malloc((size_t)tail * sizeof(avr_trace_rec_t));
		if (!tail_buf)
			goto cleanup;
	}

	avr_trace_rec_t chunk[1024];
	int is_delta = (hdr.flags & AVR_TRACE_HDR_FLAG_CYCLE_DELTA) != 0;
	uint64_t cur_cycle = 0;
	uint64_t matched = 0;
	uint64_t printed = 0;
	int done = 0;
	int truncated = 0;

	while (!done) {
		size_t nbytes = avr_creader_read(&rd, chunk, sizeof(chunk));
		if (nbytes % sizeof(avr_trace_rec_t) != 0)
			truncated = 1;
		size_t nrecs = nbytes / sizeof(avr_trace_rec_t);
		if (nrecs == 0)
			break;
		for (size_t i = 0; i < nrecs; i++) {
			avr_trace_rec_t * r = &chunk[i];
			if (is_delta) {
				cur_cycle += r->cycle;
				r->cycle = cur_cycle;
			}
			if (r->pc < pc_min || r->pc > pc_max ||
				r->cycle < cyc_min || r->cycle > cyc_max)
				continue;
			if (matched++ < skip)
				continue;
			if (tail_buf) {
				tail_buf[tail_pos] = *r;
				if (++tail_pos == (size_t)tail)
					tail_pos = 0;
				tail_seen++;
				continue;
			}
			_print_rec(out, r, flash, hdr.flash_size, sym_by_word, sym_words);
			if (limit && ++printed >= limit) {
				done = 1;
				break;
			}
		}
	}

	if (tail_buf) {
		size_t count = tail_seen < tail ? (size_t)tail_seen : (size_t)tail;
		size_t start = tail_seen < tail ? 0 : tail_pos;
		for (size_t i = 0; i < count; i++) {
			size_t idx = (start + i) % (size_t)tail;
			_print_rec(out, &tail_buf[idx], flash, hdr.flash_size, sym_by_word, sym_words);
		}
	}

	if (!rd.error && !truncated)
		rc = 0;

cleanup:
	free(tail_buf);
	free(sym_by_word);
#if defined(HAVE_LIBELF) && ELF_SYMBOLS
	if (have_elf) {
		for (uint32_t i = 0; i < fw.symbolcount; i++)
			free(fw.symbol[i]);
		free(fw.symbol);
		free(fw.dwarf_file);
		free(fw.file_name);
		fw_chunk_t * c = fw.chunks;
		while (c) {
			fw_chunk_t * next = c->next;
			free(c);
			c = next;
		}
	}
#endif
	free(flash);
	avr_creader_close(&rd);
	return rc;
}
