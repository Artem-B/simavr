/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_fst.c

	Minimal native FST (Fast Signal Trace) binary waveform writer for simavr.
	Writes GTKWave-compatible .fst files directly from sim_vcd_file events:
	  - Section 0 (FST_BL_HDR): file header (rewritten on close with final bounds)
	  - Section 8 (FST_BL_VCDATA_DYN_ALIAS2): columnar per-signal VC blocks
	    compressed with LZ4 (packtype '4') or zlib (packtype 'Z'), or raw
	  - Section 3 (FST_BL_GEOM): signal bit-width geometry
	  - Section 6 (FST_BL_HIER_LZ4) or Section 4 (FST_BL_HIER): scope/var table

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

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef CONFIG_SIMAVR_LZ4
#include <lz4.h>
#endif
#ifdef CONFIG_SIMAVR_ZLIB
#include <zlib.h>
#endif
#include "sim_fst.h"
#include "sim_vcd_file.h"

#define FST_BL_HDR					0
#define FST_BL_GEOM					3
#define FST_BL_HIER					4
#define FST_BL_HIER_LZ4				6
#define FST_BL_VCDATA_DYN_ALIAS2	8

#define FST_ST_VCD_MODULE			0
#define FST_ST_VCD_SCOPE			0xfe
#define FST_ST_VCD_UPSCOPE			0xff

#define FST_VT_VCD_WIRE				16
#define FST_VD_IMPLICIT				0

/* Flush current columnar VC block once raw wave + time bytes hit 2 MiB */
#define AVR_FST_BLOCK_FLUSH_BYTES	(2 * 1024 * 1024)

typedef struct avr_fst_buf_t {
	uint8_t *	data;
	size_t		len;
	size_t		cap;
	int			err;
} avr_fst_buf_t;

struct avr_fst_writer_t {
	FILE *			fp;
	int				signal_count;
	uint32_t		total_bits;
	uint8_t			sig_bits[AVR_VCD_MAX_SIGNALS];
	char			sig_names[AVR_VCD_MAX_SIGNALS][32];
	char			version[128];
	char			date[119];

	/* State at the start of the current VC block (for init_bits) */
	uint32_t		init_val[AVR_VCD_MAX_SIGNALS];
	uint8_t			init_float[AVR_VCD_MAX_SIGNALS];
	uint8_t			init_known[AVR_VCD_MAX_SIGNALS];

	/* Latest signal state (becomes init state of the next VC block) */
	uint32_t		cur_val[AVR_VCD_MAX_SIGNALS];
	uint8_t			cur_float[AVR_VCD_MAX_SIGNALS];
	uint8_t			cur_known[AVR_VCD_MAX_SIGNALS];

	/* Per-signal wave buffers for the active VC block */
	avr_fst_buf_t	wave[AVR_VCD_MAX_SIGNALS];
	uint32_t		last_tidx[AVR_VCD_MAX_SIGNALS];

	/* Active VC block timestamp table */
	avr_fst_buf_t	time_buf;
	uint64_t		block_start_t;
	uint64_t		block_last_t;
	uint32_t		block_t_count;
	uint64_t		seen_mask;
	size_t			block_bytes;

	/* File-wide bounds */
	uint64_t		file_start_t;
	uint64_t		file_end_t;
	uint64_t		num_vc_blocks;
	uint8_t			has_init;
	uint8_t			has_events;
	uint8_t			finished;
	int				error;

	/* Reusable staging buffers for block serialization/compression */
	avr_fst_buf_t	sec_buf;
	avr_fst_buf_t	pos_buf;
	avr_fst_buf_t	bits_buf;
	avr_fst_buf_t	comp_buf;
};

static inline int
_fst_buf_reserve(avr_fst_buf_t * b, size_t extra)
{
	if (b->err)
		return -1;
	if (extra > SIZE_MAX - b->len) {
		b->err = -1;
		return -1;
	}
	size_t need = b->len + extra;
	if (need <= b->cap)
		return 0;
	size_t ncap = b->cap ? b->cap : 4096;
	while (ncap < need) {
		if (ncap > SIZE_MAX / 2) {
			ncap = need;
			break;
		}
		ncap *= 2;
	}
	uint8_t * p = realloc(b->data, ncap);
	if (!p) {
		b->err = -1;
		return -1;
	}
	b->data = p;
	b->cap = ncap;
	return 0;
}

static inline void
_fst_buf_put_u8(avr_fst_buf_t * b, uint8_t v)
{
	if (_fst_buf_reserve(b, 1) == 0)
		b->data[b->len++] = v;
}

static inline void
_fst_buf_put_be64(avr_fst_buf_t * b, uint64_t v)
{
	if (_fst_buf_reserve(b, 8) != 0)
		return;
	uint8_t * p = b->data + b->len;
	p[0] = (uint8_t)(v >> 56);
	p[1] = (uint8_t)(v >> 48);
	p[2] = (uint8_t)(v >> 40);
	p[3] = (uint8_t)(v >> 32);
	p[4] = (uint8_t)(v >> 24);
	p[5] = (uint8_t)(v >> 16);
	p[6] = (uint8_t)(v >> 8);
	p[7] = (uint8_t)(v >> 0);
	b->len += 8;
}

static inline void
_fst_buf_put_bytes(avr_fst_buf_t * b, const void * src, size_t n)
{
	if (!n)
		return;
	if (_fst_buf_reserve(b, n) == 0) {
		memcpy(b->data + b->len, src, n);
		b->len += n;
	}
}

static inline size_t
_fst_encode_uleb(uint8_t * dst, uint64_t v)
{
	size_t n = 0;
	do {
		uint8_t byte = (uint8_t)(v & 0x7fu);
		v >>= 7;
		if (v)
			byte |= 0x80u;
		dst[n++] = byte;
	} while (v);
	return n;
}

static inline void
_fst_buf_put_uleb(avr_fst_buf_t * b, uint64_t v)
{
	if (_fst_buf_reserve(b, 10) == 0)
		b->len += _fst_encode_uleb(b->data + b->len, v);
}

static inline void
_fst_buf_put_sleb(avr_fst_buf_t * b, int64_t v)
{
	if (_fst_buf_reserve(b, 10) != 0)
		return;
	uint8_t * dst = b->data + b->len;
	size_t n = 0;
	for (;;) {
		uint8_t byte = (uint8_t)(v & 0x7f);
		v >>= 7;
		if ((v == 0 && !(byte & 0x40)) || (v == -1 && (byte & 0x40))) {
			dst[n++] = byte;
			break;
		}
		dst[n++] = (uint8_t)(byte | 0x80);
	}
	b->len += n;
}

static int
_fst_write_section(avr_fst_writer_t * fst, uint8_t type, const void * payload, size_t len)
{
	if (fst->error)
		return -1;
	uint8_t hdr[9];
	uint64_t slen = (uint64_t)len + 8;
	hdr[0] = type;
	hdr[1] = (uint8_t)(slen >> 56);
	hdr[2] = (uint8_t)(slen >> 48);
	hdr[3] = (uint8_t)(slen >> 40);
	hdr[4] = (uint8_t)(slen >> 32);
	hdr[5] = (uint8_t)(slen >> 24);
	hdr[6] = (uint8_t)(slen >> 16);
	hdr[7] = (uint8_t)(slen >> 8);
	hdr[8] = (uint8_t)(slen >> 0);
	if (fwrite(hdr, 1, sizeof(hdr), fst->fp) != sizeof(hdr) ||
		(len && fwrite(payload, 1, len, fst->fp) != len)) {
		fst->error = -1;
		return -1;
	}
	return 0;
}

static void
_fst_write_header(avr_fst_writer_t * fst)
{
	uint8_t hdr[321];
	memset(hdr, 0, sizeof(hdr));
	avr_fst_buf_t b = { .data = hdr, .len = 0, .cap = sizeof(hdr), .err = 0 };

	_fst_buf_put_be64(&b, fst->file_start_t);
	_fst_buf_put_be64(&b, fst->file_end_t);
	/* Native-endian double M_E for reader endianness check */
	double e_val = 2.7182818284590452354;
	memcpy(hdr + b.len, &e_val, 8);
	b.len += 8;
	_fst_buf_put_be64(&b, AVR_FST_BLOCK_FLUSH_BYTES);
	_fst_buf_put_be64(&b, 1); /* num_scopes: "logic" */
	_fst_buf_put_be64(&b, (uint64_t)fst->signal_count);
	_fst_buf_put_be64(&b, (uint64_t)fst->signal_count);
	_fst_buf_put_be64(&b, fst->num_vc_blocks);
	hdr[b.len++] = (uint8_t)(int8_t)-9; /* timescale 1ns (10^-9) */
	memcpy(hdr + b.len, fst->version, sizeof(fst->version));
	b.len += sizeof(fst->version);
	memcpy(hdr + b.len, fst->date, sizeof(fst->date));
	b.len += sizeof(fst->date);
	hdr[b.len++] = 0; /* filetype: Verilog */
	_fst_buf_put_be64(&b, 0); /* timezero */

	_fst_write_section(fst, FST_BL_HDR, hdr, sizeof(hdr));
}

/* Literal-only valid LZ4 block encoder (used when LZ4/zlib absent or as fallback). */
static size_t
_fst_lz4_literal_only(avr_fst_buf_t * dst, const uint8_t * src, size_t n)
{
	dst->len = 0;
	dst->err = 0;
	if (n < 15) {
		_fst_buf_put_u8(dst, (uint8_t)(n << 4));
	} else {
		_fst_buf_put_u8(dst, 0xf0);
		size_t rem = n - 15;
		while (rem >= 255) {
			_fst_buf_put_u8(dst, 255);
			rem -= 255;
		}
		_fst_buf_put_u8(dst, (uint8_t)rem);
	}
	_fst_buf_put_bytes(dst, src, n);
	return dst->err ? 0 : dst->len;
}

static void
_fst_format_init_bits(avr_fst_writer_t * fst)
{
	fst->bits_buf.len = 0;
	fst->bits_buf.err = 0;
	if (_fst_buf_reserve(&fst->bits_buf, fst->total_bits) != 0)
		return;
	uint8_t * p = fst->bits_buf.data;
	for (int i = 0; i < fst->signal_count; i++) {
		int bits = fst->sig_bits[i];
		if (!fst->init_known[i] || fst->init_float[i]) {
			memset(p, 'x', (size_t)bits);
			p += bits;
		} else {
			uint32_t v = fst->init_val[i];
			for (int b = bits - 1; b >= 0; b--)
				*p++ = (uint8_t)((v & (1u << b)) ? '1' : '0');
		}
	}
	fst->bits_buf.len = (size_t)(p - fst->bits_buf.data);
}

#ifdef CONFIG_SIMAVR_ZLIB
static size_t
_fst_zlib_try_compress(avr_fst_buf_t * dst, const uint8_t * src, size_t src_len)
{
	if (src_len < 32)
		return 0;
	uLongf bound = compressBound((uLong)src_len);
	dst->len = 0;
	dst->err = 0;
	if (_fst_buf_reserve(dst, (size_t)bound) != 0)
		return 0;
	uLongf out_len = bound;
	if (compress2(dst->data, &out_len, src, (uLong)src_len, 1) == Z_OK &&
		(size_t)out_len < src_len) {
		dst->len = (size_t)out_len;
		return dst->len;
	}
	return 0;
}
#endif

void
avr_fst_flush_block(avr_fst_writer_t * fst)
{
	if (!fst || !fst->fp || fst->error || fst->block_t_count == 0)
		return;

	if (fst->time_buf.err) {
		fst->error = -1;
		return;
	}
	for (int i = 0; i < fst->signal_count; i++) {
		if (fst->wave[i].err) {
			fst->error = -1;
			return;
		}
	}

	fst->sec_buf.len = 0;
	fst->sec_buf.err = 0;
	fst->pos_buf.len = 0;
	fst->pos_buf.err = 0;

	/* Sum uncompressed memory hint */
	uint64_t mem_req = fst->total_bits;
	for (int i = 0; i < fst->signal_count; i++)
		mem_req += fst->wave[i].len;

	_fst_buf_put_be64(&fst->sec_buf, fst->block_start_t);
	_fst_buf_put_be64(&fst->sec_buf, fst->block_last_t);
	_fst_buf_put_be64(&fst->sec_buf, mem_req);

	/* Initial frame bits (optionally zlib-compressed) */
	_fst_format_init_bits(fst);
	if (fst->bits_buf.err) {
		fst->error = -1;
		return;
	}
	const uint8_t * bits_ptr = fst->bits_buf.data;
	size_t bits_clen = fst->bits_buf.len;
#ifdef CONFIG_SIMAVR_ZLIB
	size_t zbits = _fst_zlib_try_compress(&fst->comp_buf, fst->bits_buf.data, fst->bits_buf.len);
	if (zbits > 0) {
		bits_ptr = fst->comp_buf.data;
		bits_clen = zbits;
	}
#endif
	_fst_buf_put_uleb(&fst->sec_buf, fst->bits_buf.len);
	_fst_buf_put_uleb(&fst->sec_buf, bits_clen);
	_fst_buf_put_uleb(&fst->sec_buf, (uint64_t)fst->signal_count);
	_fst_buf_put_bytes(&fst->sec_buf, bits_ptr, bits_clen);

	/* Per-signal VC waves */
	_fst_buf_put_uleb(&fst->sec_buf, (uint64_t)fst->signal_count);
#if defined(CONFIG_SIMAVR_ZLIB) && !defined(CONFIG_SIMAVR_LZ4)
	_fst_buf_put_u8(&fst->sec_buf, 'Z');
#else
	_fst_buf_put_u8(&fst->sec_buf, '4');
#endif

	size_t prev_len = 1; /* 1-based position of first non-empty wave */
	int64_t zero_run = 0;

	for (int i = 0; i < fst->signal_count; i++) {
		avr_fst_buf_t * w = &fst->wave[i];
		if (w->len == 0) {
			zero_run++;
			continue;
		}
		if (zero_run > 0) {
			_fst_buf_put_sleb(&fst->pos_buf, zero_run << 1);
			zero_run = 0;
		}
		_fst_buf_put_sleb(&fst->pos_buf, ((int64_t)prev_len << 1) | 1);

		size_t wave_start = fst->sec_buf.len;
		size_t clen = 0;

#if defined(CONFIG_SIMAVR_LZ4)
		if (w->len >= 16 && w->len <= (size_t)LZ4_MAX_INPUT_SIZE) {
			int bound = LZ4_compressBound((int)w->len);
			fst->comp_buf.len = 0;
			fst->comp_buf.err = 0;
			if (bound > 0 && _fst_buf_reserve(&fst->comp_buf, (size_t)bound) == 0) {
				int r = LZ4_compress_default(
						(const char *)w->data, (char *)fst->comp_buf.data,
						(int)w->len, bound);
				if (r > 0 && (size_t)r < w->len)
					clen = (size_t)r;
			}
		}
#elif defined(CONFIG_SIMAVR_ZLIB)
		clen = _fst_zlib_try_compress(&fst->comp_buf, w->data, w->len);
#endif

		if (clen > 0) {
			_fst_buf_put_uleb(&fst->sec_buf, w->len);
			_fst_buf_put_bytes(&fst->sec_buf, fst->comp_buf.data, clen);
		} else {
			_fst_buf_put_uleb(&fst->sec_buf, 0);
			_fst_buf_put_bytes(&fst->sec_buf, w->data, w->len);
		}
		prev_len = fst->sec_buf.len - wave_start;

		w->len = 0;
		fst->last_tidx[i] = 0;
	}
	if (zero_run > 0)
		_fst_buf_put_sleb(&fst->pos_buf, zero_run << 1);

	/* Position table + length */
	_fst_buf_put_bytes(&fst->sec_buf, fst->pos_buf.data, fst->pos_buf.len);
	_fst_buf_put_be64(&fst->sec_buf, fst->pos_buf.len);

	/* Time table (optionally zlib-compressed) + ulen, clen, count */
	const uint8_t * t_ptr = fst->time_buf.data;
	size_t t_clen = fst->time_buf.len;
#ifdef CONFIG_SIMAVR_ZLIB
	size_t zt = _fst_zlib_try_compress(&fst->comp_buf, fst->time_buf.data, fst->time_buf.len);
	if (zt > 0) {
		t_ptr = fst->comp_buf.data;
		t_clen = zt;
	}
#endif
	_fst_buf_put_bytes(&fst->sec_buf, t_ptr, t_clen);
	_fst_buf_put_be64(&fst->sec_buf, fst->time_buf.len);
	_fst_buf_put_be64(&fst->sec_buf, t_clen);
	_fst_buf_put_be64(&fst->sec_buf, fst->block_t_count);

	if (fst->pos_buf.err || fst->sec_buf.err) {
		fst->error = -1;
		return;
	}

	if (_fst_write_section(fst, FST_BL_VCDATA_DYN_ALIAS2,
			fst->sec_buf.data, fst->sec_buf.len) == 0)
		fst->num_vc_blocks++;

	/* Carry current signal values forward as init state for the next block */
	memcpy(fst->init_val, fst->cur_val, sizeof(fst->init_val));
	memcpy(fst->init_float, fst->cur_float, sizeof(fst->init_float));
	memcpy(fst->init_known, fst->cur_known, sizeof(fst->init_known));

	fst->time_buf.len = 0;
	fst->block_t_count = 0;
	fst->block_bytes = 0;
}

static void
_fst_write_geom(avr_fst_writer_t * fst)
{
	if (fst->error)
		return;
	fst->bits_buf.len = 0;
	fst->bits_buf.err = 0;
	for (int i = 0; i < fst->signal_count; i++)
		_fst_buf_put_uleb(&fst->bits_buf, fst->sig_bits[i]);
	if (fst->bits_buf.err) {
		fst->error = -1;
		return;
	}

	const uint8_t * ptr = fst->bits_buf.data;
	size_t clen = fst->bits_buf.len;
#ifdef CONFIG_SIMAVR_ZLIB
	size_t zg = _fst_zlib_try_compress(&fst->comp_buf, fst->bits_buf.data, fst->bits_buf.len);
	if (zg > 0) {
		ptr = fst->comp_buf.data;
		clen = zg;
	}
#endif
	fst->sec_buf.len = 0;
	fst->sec_buf.err = 0;
	_fst_buf_put_be64(&fst->sec_buf, fst->bits_buf.len);
	_fst_buf_put_be64(&fst->sec_buf, (uint64_t)fst->signal_count);
	_fst_buf_put_bytes(&fst->sec_buf, ptr, clen);
	if (fst->sec_buf.err) {
		fst->error = -1;
		return;
	}
	_fst_write_section(fst, FST_BL_GEOM, fst->sec_buf.data, fst->sec_buf.len);
}

static void
_fst_write_hier(avr_fst_writer_t * fst)
{
	if (fst->error)
		return;
	fst->bits_buf.len = 0;
	fst->bits_buf.err = 0;
	_fst_buf_put_u8(&fst->bits_buf, FST_ST_VCD_SCOPE);
	_fst_buf_put_u8(&fst->bits_buf, FST_ST_VCD_MODULE);
	_fst_buf_put_bytes(&fst->bits_buf, "logic", 6);
	_fst_buf_put_u8(&fst->bits_buf, 0); /* empty component name */

	for (int i = 0; i < fst->signal_count; i++) {
		_fst_buf_put_u8(&fst->bits_buf, FST_VT_VCD_WIRE);
		_fst_buf_put_u8(&fst->bits_buf, FST_VD_IMPLICIT);
		size_t nlen = strlen(fst->sig_names[i]);
		_fst_buf_put_bytes(&fst->bits_buf, fst->sig_names[i], nlen + 1);
		_fst_buf_put_uleb(&fst->bits_buf, fst->sig_bits[i]);
		_fst_buf_put_uleb(&fst->bits_buf, 0); /* alias 0 => new handle */
	}
	_fst_buf_put_u8(&fst->bits_buf, FST_ST_VCD_UPSCOPE);
	if (fst->bits_buf.err) {
		fst->error = -1;
		return;
	}

	fst->sec_buf.len = 0;
	fst->sec_buf.err = 0;
	_fst_buf_put_be64(&fst->sec_buf, fst->bits_buf.len);

#if defined(CONFIG_SIMAVR_LZ4)
	if (fst->bits_buf.len <= (size_t)LZ4_MAX_INPUT_SIZE) {
		int bound = LZ4_compressBound((int)fst->bits_buf.len);
		fst->comp_buf.len = 0;
		fst->comp_buf.err = 0;
		if (bound > 0 && _fst_buf_reserve(&fst->comp_buf, (size_t)bound) == 0) {
			int r = LZ4_compress_default(
					(const char *)fst->bits_buf.data, (char *)fst->comp_buf.data,
					(int)fst->bits_buf.len, bound);
			if (r > 0) {
				_fst_buf_put_bytes(&fst->sec_buf, fst->comp_buf.data, (size_t)r);
				if (fst->sec_buf.err) {
					fst->error = -1;
					return;
				}
				_fst_write_section(fst, FST_BL_HIER_LZ4,
						fst->sec_buf.data, fst->sec_buf.len);
				return;
			}
		}
	}
#elif defined(CONFIG_SIMAVR_ZLIB)
	z_stream zs;
	memset(&zs, 0, sizeof(zs));
	if (deflateInit2(&zs, 1, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) == Z_OK) {
		size_t bound = (size_t)deflateBound(&zs, (uLong)fst->bits_buf.len) + 32;
		fst->comp_buf.len = 0;
		fst->comp_buf.err = 0;
		if (_fst_buf_reserve(&fst->comp_buf, bound) == 0) {
			zs.next_in = fst->bits_buf.data;
			zs.avail_in = (uInt)fst->bits_buf.len;
			zs.next_out = fst->comp_buf.data;
			zs.avail_out = (uInt)bound;
			int r = deflate(&zs, Z_FINISH);
			if (r == Z_STREAM_END) {
				size_t out_len = bound - zs.avail_out;
				deflateEnd(&zs);
				_fst_buf_put_bytes(&fst->sec_buf, fst->comp_buf.data, out_len);
				if (fst->sec_buf.err) {
					fst->error = -1;
					return;
				}
				_fst_write_section(fst, FST_BL_HIER,
						fst->sec_buf.data, fst->sec_buf.len);
				return;
			}
		}
		deflateEnd(&zs);
	}
#endif

	/* Uncompressed valid LZ4 block fallback (no libs, or codec failure) */
	size_t l = _fst_lz4_literal_only(&fst->comp_buf,
			fst->bits_buf.data, fst->bits_buf.len);
	if (l == 0) {
		fst->error = -1;
		return;
	}
	_fst_buf_put_bytes(&fst->sec_buf, fst->comp_buf.data, l);
	if (fst->sec_buf.err) {
		fst->error = -1;
		return;
	}
	_fst_write_section(fst, FST_BL_HIER_LZ4,
			fst->sec_buf.data, fst->sec_buf.len);
}

avr_fst_writer_t *
avr_fst_create(
		FILE * fp,
		const avr_vcd_t * vcd,
		const char * version,
		const char * date)
{
	if (!fp || !vcd || vcd->signal_count < 0 || vcd->signal_count > AVR_VCD_MAX_SIGNALS)
		return NULL;
	avr_fst_writer_t * fst = calloc(1, sizeof(*fst));
	if (!fst)
		return NULL;

	fst->fp = fp;
	fst->signal_count = vcd->signal_count;
	for (int i = 0; i < vcd->signal_count; i++) {
		uint8_t bits = vcd->signal[i].size ? vcd->signal[i].size : 1;
		if (bits > 32) {
			avr_fst_destroy(fst);
			return NULL;
		}
		fst->sig_bits[i] = bits;
		fst->total_bits += bits;
		snprintf(fst->sig_names[i], sizeof(fst->sig_names[i]), "%s",
				vcd->signal[i].name);
	}
	if (version)
		snprintf(fst->version, sizeof(fst->version), "%s", version);
	if (date)
		snprintf(fst->date, sizeof(fst->date), "%s", date);

	/* Write placeholder header (rewritten at offset 0 in avr_fst_finish) */
	_fst_write_header(fst);
	if (fst->error) {
		avr_fst_destroy(fst);
		return NULL;
	}
	return fst;
}

void
avr_fst_set_init(
		avr_fst_writer_t * fst,
		int sigindex,
		uint32_t value,
		int floating)
{
	if (!fst || sigindex < 0 || sigindex >= fst->signal_count)
		return;
	fst->init_val[sigindex] = value;
	fst->init_float[sigindex] = (uint8_t)(!!floating);
	fst->init_known[sigindex] = 1;
	fst->cur_val[sigindex] = value;
	fst->cur_float[sigindex] = (uint8_t)(!!floating);
	fst->cur_known[sigindex] = 1;
	fst->has_init = 1;
}

void
avr_fst_emit(
		avr_fst_writer_t * fst,
		uint8_t sigindex,
		uint64_t time_ns,
		uint32_t value,
		int floating)
{
	if (!fst || fst->error || sigindex >= fst->signal_count)
		return;

	uint64_t sigbit = UINT64_C(1) << sigindex;
	if (fst->has_events) {
		if (time_ns < fst->file_end_t)
			time_ns = fst->file_end_t;
		if (time_ns == fst->file_end_t && (fst->seen_mask & sigbit))
			time_ns++;
	}

	if (fst->block_t_count > 0 && time_ns > fst->block_last_t &&
		fst->block_bytes >= AVR_FST_BLOCK_FLUSH_BYTES) {
		avr_fst_flush_block(fst);
		if (fst->error)
			return;
	}

	if (fst->block_t_count == 0) {
		/*
		 * When initial values were carried over (e.g. ring-tail mode) and the
		 * first transition is at time_ns > 0, set block_start_t < time_table[0]
		 * (time_ns - 1) so GTKWave's FST reader emits the initial frame before
		 * the first value change while keeping the waveform time window tight.
		 */
		uint64_t start_t = (!fst->has_events && fst->has_init && time_ns > 0) ?
				(time_ns - 1) : time_ns;
		if (!fst->has_events || time_ns > fst->file_end_t)
			fst->seen_mask = 0;
		fst->block_start_t = start_t;
		fst->block_last_t = time_ns;
		size_t prev = fst->time_buf.len;
		_fst_buf_put_uleb(&fst->time_buf, time_ns);
		fst->block_bytes += fst->time_buf.len - prev;
		fst->block_t_count = 1;
		if (!fst->has_events) {
			fst->file_start_t = start_t;
			fst->has_events = 1;
		}
	} else if (time_ns > fst->block_last_t) {
		size_t prev = fst->time_buf.len;
		_fst_buf_put_uleb(&fst->time_buf, time_ns - fst->block_last_t);
		fst->block_bytes += fst->time_buf.len - prev;
		fst->block_last_t = time_ns;
		fst->seen_mask = 0;
		fst->block_t_count++;
	}

	fst->seen_mask |= sigbit;
	fst->file_end_t = time_ns;

	uint32_t tidx = fst->block_t_count - 1;
	uint32_t delta = tidx - fst->last_tidx[sigindex];
	fst->last_tidx[sigindex] = tidx;

	avr_fst_buf_t * w = &fst->wave[sigindex];
	size_t prev_wlen = w->len;
	uint8_t bits = fst->sig_bits[sigindex];

	if (bits == 1) {
		if (floating) {
			/* 4-state 'x': bit0=1, bits3..1=0 ('x'), delta shifted by 4 */
			_fst_buf_put_uleb(w, ((uint64_t)delta << 4) | 1u);
		} else {
			/* 2-state '0'/'1': bit0=0, bit1=value, delta shifted by 2 */
			_fst_buf_put_uleb(w, ((uint64_t)delta << 2) | ((uint64_t)(value & 1u) << 1));
		}
	} else if (floating) {
		/* Multi-bit 4-state: bit0=1, followed by ASCII 'x' per bit */
		_fst_buf_put_uleb(w, ((uint64_t)delta << 1) | 1u);
		if (_fst_buf_reserve(w, bits) == 0) {
			memset(w->data + w->len, 'x', bits);
			w->len += bits;
		}
	} else {
		/* Multi-bit 2-state: bit0=0, followed by MSB-aligned big-endian bytes */
		int nbytes = (bits + 7) >> 3;
		_fst_buf_put_uleb(w, ((uint64_t)delta << 1));
		if (_fst_buf_reserve(w, (size_t)nbytes) == 0) {
			uint32_t aligned = value << (nbytes * 8 - bits);
			uint8_t * p = w->data + w->len;
			for (int b = nbytes - 1; b >= 0; b--)
				*p++ = (uint8_t)(aligned >> (b * 8));
			w->len += (size_t)nbytes;
		}
	}

	if (fst->time_buf.err || w->err) {
		fst->error = -1;
		return;
	}

	fst->block_bytes += w->len - prev_wlen;
	fst->cur_val[sigindex] = value;
	fst->cur_float[sigindex] = (uint8_t)(!!floating);
	fst->cur_known[sigindex] = 1;
}

int
avr_fst_finish(avr_fst_writer_t * fst)
{
	if (!fst || !fst->fp || fst->finished)
		return fst ? fst->error : 0;
	fst->finished = 1;

	if (fst->block_t_count > 0) {
		avr_fst_flush_block(fst);
	} else if (!fst->error && fst->num_vc_blocks == 0 && fst->signal_count > 0) {
		/* Emit one empty VC block at t=0 so viewers see initial signal state */
		fst->block_start_t = 0;
		fst->block_last_t = 0;
		_fst_buf_put_uleb(&fst->time_buf, 0);
		fst->block_t_count = 1;
		avr_fst_flush_block(fst);
	}

	_fst_write_geom(fst);
	_fst_write_hier(fst);

	/* Patch header with final time bounds and block count */
	if (!fst->error) {
		if (fseek(fst->fp, 0, SEEK_SET) != 0)
			fst->error = -1;
		else
			_fst_write_header(fst);
	}
	if (fflush(fst->fp) != 0 || ferror(fst->fp))
		fst->error = -1;
	return fst->error;
}

void
avr_fst_destroy(avr_fst_writer_t * fst)
{
	if (!fst)
		return;
	for (int i = 0; i < AVR_VCD_MAX_SIGNALS; i++)
		free(fst->wave[i].data);
	free(fst->time_buf.data);
	free(fst->sec_buf.data);
	free(fst->pos_buf.data);
	free(fst->bits_buf.data);
	free(fst->comp_buf.data);
	free(fst);
}
