/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_cstream.c

	Shared buffered raw/zstd/gzip streaming writer and reader for simavr.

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

#include <limits.h>
#include <stdlib.h>
#include <string.h>
#ifdef CONFIG_SIMAVR_ZSTD
#include <zstd.h>
#endif
#ifdef CONFIG_SIMAVR_ZLIB
#include <zlib.h>
#endif
#include "sim_cstream.h"

#define AVR_CSTREAM_IO_CHUNK	65536

typedef struct avr_cwriter_priv_t {
#ifdef CONFIG_SIMAVR_ZSTD
	ZSTD_CStream *	zstd;
	uint8_t *		zstd_out;
	size_t			zstd_out_cap;
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	z_stream		gz;
	int				gz_init;
	uint8_t *		gz_out;
	size_t			gz_out_cap;
#endif
	int				_dummy;
} avr_cwriter_priv_t;

typedef struct avr_creader_priv_t {
	uint8_t *		in_buf;
	size_t			in_cap;
#ifdef CONFIG_SIMAVR_ZSTD
	ZSTD_DStream *	zstd;
	ZSTD_inBuffer	z_in;
	size_t			z_last_res;
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	z_stream		gz;
	int				gz_init;
#endif
	int				_dummy;
} avr_creader_priv_t;

int
avr_str_ends_with(const char * s, const char * suffix)
{
	if (!s || !suffix)
		return 0;
	size_t sl = strlen(s);
	size_t xl = strlen(suffix);
	return sl >= xl && strcmp(s + sl - xl, suffix) == 0;
}

int
avr_cstream_comp_from_path(const char * path, int * comp_out)
{
	if (!path || !comp_out)
		return -1;
	if (avr_str_ends_with(path, ".zst")) {
#ifdef CONFIG_SIMAVR_ZSTD
		*comp_out = AVR_CSTREAM_ZSTD;
		return 0;
#else
		fprintf(stderr, "simavr: '%s' requires zstd support (CONFIG_SIMAVR_ZSTD)\n", path);
		return -1;
#endif
	}
	if (avr_str_ends_with(path, ".gz")) {
#ifdef CONFIG_SIMAVR_ZLIB
		*comp_out = AVR_CSTREAM_GZIP;
		return 0;
#else
		fprintf(stderr, "simavr: '%s' requires zlib support (CONFIG_SIMAVR_ZLIB)\n", path);
		return -1;
#endif
	}
	*comp_out = AVR_CSTREAM_NONE;
	return 0;
}

static void
_cwriter_free_priv(avr_cwriter_t * w)
{
	avr_cwriter_priv_t * p = (avr_cwriter_priv_t *)w->priv;
	if (!p)
		return;
#ifdef CONFIG_SIMAVR_ZSTD
	if (p->zstd)
		ZSTD_freeCStream(p->zstd);
	free(p->zstd_out);
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	if (p->gz_init)
		deflateEnd(&p->gz);
	free(p->gz_out);
#endif
	free(p);
	w->priv = NULL;
}

int
avr_cwriter_attach(avr_cwriter_t * w, FILE * fp, int comp, size_t buf_cap)
{
	if (!w || !fp)
		return -1;
	memset(w, 0, sizeof(*w));
	w->fp = fp;
	w->comp = comp;

	if (buf_cap > 0) {
		w->buf = malloc(buf_cap);
		if (!w->buf)
			return -1;
		w->cap = buf_cap;
	}

	if (comp == AVR_CSTREAM_NONE)
		return 0;

	avr_cwriter_priv_t * p = calloc(1, sizeof(*p));
	if (!p)
		goto fail;
	w->priv = p;

#ifdef CONFIG_SIMAVR_ZSTD
	if (comp == AVR_CSTREAM_ZSTD) {
		p->zstd = ZSTD_createCStream();
		p->zstd_out_cap = ZSTD_CStreamOutSize();
		p->zstd_out = malloc(p->zstd_out_cap);
		if (!p->zstd || !p->zstd_out)
			goto fail;
		ZSTD_CCtx_setParameter(p->zstd, ZSTD_c_compressionLevel, 1);
		return 0;
	}
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	if (comp == AVR_CSTREAM_GZIP) {
		p->gz_out_cap = AVR_CSTREAM_IO_CHUNK;
		p->gz_out = malloc(p->gz_out_cap);
		if (!p->gz_out ||
			deflateInit2(&p->gz, 1, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK)
			goto fail;
		p->gz_init = 1;
		return 0;
	}
#endif

fail:
	_cwriter_free_priv(w);
	free(w->buf);
	memset(w, 0, sizeof(*w));
	return -1;
}

int
avr_cwriter_open(avr_cwriter_t * w, const char * path, size_t buf_cap)
{
	if (!w || !path || !path[0])
		return -1;
	int comp = AVR_CSTREAM_NONE;
	if (avr_cstream_comp_from_path(path, &comp) < 0)
		return -1;
	FILE * fp = fopen(path, "wb");
	if (!fp) {
		perror(path);
		return -1;
	}
	if (avr_cwriter_attach(w, fp, comp, buf_cap) < 0) {
		fclose(fp);
		return -1;
	}
	w->owns_fp = 1;
	return 0;
}

static int
_cwriter_write_raw(avr_cwriter_t * w, const void * data, size_t len)
{
	if (!len)
		return 0;
	if (!w->fp || w->error)
		return -1;

	if (w->comp == AVR_CSTREAM_NONE) {
		if (fwrite(data, 1, len, w->fp) != len) {
			w->error = -1;
			return -1;
		}
		return 0;
	}

	avr_cwriter_priv_t * p = (avr_cwriter_priv_t *)w->priv;
	if (!p) {
		w->error = -1;
		return -1;
	}

#ifdef CONFIG_SIMAVR_ZSTD
	if (w->comp == AVR_CSTREAM_ZSTD && p->zstd) {
		ZSTD_inBuffer in = { data, len, 0 };
		while (in.pos < in.size) {
			ZSTD_outBuffer out = { p->zstd_out, p->zstd_out_cap, 0 };
			size_t r = ZSTD_compressStream2(p->zstd, &out, &in, ZSTD_e_continue);
			if (ZSTD_isError(r)) {
				fprintf(stderr, "simavr: zstd error: %s\n", ZSTD_getErrorName(r));
				w->error = -1;
				return -1;
			}
			if (out.pos && fwrite(p->zstd_out, 1, out.pos, w->fp) != out.pos) {
				w->error = -1;
				return -1;
			}
		}
		return 0;
	}
#endif

#ifdef CONFIG_SIMAVR_ZLIB
	if (w->comp == AVR_CSTREAM_GZIP && p->gz_init) {
		const uint8_t * src = (const uint8_t *)data;
		size_t rem = len;
		while (rem > 0) {
			uInt chunk = rem > (size_t)(1u << 30) ? (uInt)(1u << 30) : (uInt)rem;
			p->gz.next_in = (Bytef *)src;
			p->gz.avail_in = chunk;
			while (p->gz.avail_in > 0) {
				p->gz.next_out = p->gz_out;
				p->gz.avail_out = (uInt)p->gz_out_cap;
				int r = deflate(&p->gz, Z_NO_FLUSH);
				if (r == Z_STREAM_ERROR) {
					w->error = -1;
					return -1;
				}
				size_t have = p->gz_out_cap - p->gz.avail_out;
				if (have && fwrite(p->gz_out, 1, have, w->fp) != have) {
					w->error = -1;
					return -1;
				}
			}
			src += chunk;
			rem -= chunk;
		}
		return 0;
	}
#endif

	w->error = -1;
	return -1;
}

int
avr_cwriter_drain(avr_cwriter_t * w)
{
	if (!w || !w->pos)
		return w ? w->error : -1;
	size_t n = w->pos;
	w->pos = 0;
	return _cwriter_write_raw(w, w->buf, n);
}

int
avr_cwriter_write(avr_cwriter_t * w, const void * src, size_t len)
{
	if (!w || w->error)
		return -1;
	if (!len)
		return 0;
	if (!w->buf || !w->cap)
		return _cwriter_write_raw(w, src, len);

	if (len <= w->cap - w->pos) {
		memcpy(w->buf + w->pos, src, len);
		w->pos += len;
		return 0;
	}
	if (avr_cwriter_drain(w) < 0)
		return -1;
	if (len >= w->cap)
		return _cwriter_write_raw(w, src, len);
	memcpy(w->buf, src, len);
	w->pos = len;
	return 0;
}

int
avr_cwriter_flush(avr_cwriter_t * w)
{
	if (!w || !w->fp)
		return -1;
	if (avr_cwriter_drain(w) < 0)
		return -1;
	if (w->comp == AVR_CSTREAM_NONE && fflush(w->fp) != 0) {
		w->error = -1;
		return -1;
	}
	return w->error;
}

int
avr_cwriter_close(avr_cwriter_t * w)
{
	if (!w)
		return 0;
	if (w->fp) {
		avr_cwriter_drain(w);
		avr_cwriter_priv_t * p = (avr_cwriter_priv_t *)w->priv;
		(void)p;
#ifdef CONFIG_SIMAVR_ZSTD
		if (!w->error && w->comp == AVR_CSTREAM_ZSTD && p && p->zstd) {
			ZSTD_inBuffer in = { NULL, 0, 0 };
			size_t rem = 1;
			while (rem != 0) {
				ZSTD_outBuffer out = { p->zstd_out, p->zstd_out_cap, 0 };
				rem = ZSTD_compressStream2(p->zstd, &out, &in, ZSTD_e_end);
				if (ZSTD_isError(rem)) {
					fprintf(stderr, "simavr: zstd end error: %s\n", ZSTD_getErrorName(rem));
					w->error = -1;
					break;
				}
				if (out.pos && fwrite(p->zstd_out, 1, out.pos, w->fp) != out.pos) {
					w->error = -1;
					break;
				}
			}
		}
#endif
#ifdef CONFIG_SIMAVR_ZLIB
		if (!w->error && w->comp == AVR_CSTREAM_GZIP && p && p->gz_init) {
			p->gz.next_in = NULL;
			p->gz.avail_in = 0;
			int r;
			do {
				p->gz.next_out = p->gz_out;
				p->gz.avail_out = (uInt)p->gz_out_cap;
				r = deflate(&p->gz, Z_FINISH);
				if (r == Z_STREAM_ERROR) {
					w->error = -1;
					break;
				}
				size_t have = p->gz_out_cap - p->gz.avail_out;
				if (have && fwrite(p->gz_out, 1, have, w->fp) != have) {
					w->error = -1;
					break;
				}
			} while (r == Z_OK);
			if (!w->error && r != Z_STREAM_END)
				w->error = -1;
		}
#endif
		if (fflush(w->fp) != 0 || ferror(w->fp))
			w->error = -1;
		if (w->owns_fp && fclose(w->fp) != 0)
			w->error = -1;
		w->fp = NULL;
	}
	int rc = w->error;
	_cwriter_free_priv(w);
	free(w->buf);
	w->buf = NULL;
	w->pos = 0;
	w->cap = 0;
	w->owns_fp = 0;
	return rc;
}

/* ============================================================================
 * Streaming auto-detecting reader (raw / zstd / gzip)
 * ============================================================================ */

void
avr_creader_close(avr_creader_t * r)
{
	if (!r)
		return;
	avr_creader_priv_t * p = (avr_creader_priv_t *)r->priv;
	if (p) {
#ifdef CONFIG_SIMAVR_ZSTD
		if (p->zstd)
			ZSTD_freeDStream(p->zstd);
#endif
#ifdef CONFIG_SIMAVR_ZLIB
		if (p->gz_init)
			inflateEnd(&p->gz);
#endif
		free(p->in_buf);
		free(p);
		r->priv = NULL;
	}
	free(r->out_buf);
	r->out_buf = NULL;
	if (r->fp) {
		fclose(r->fp);
		r->fp = NULL;
	}
}

int
avr_creader_open(avr_creader_t * r, const char * path)
{
	if (!r || !path)
		return -1;
	memset(r, 0, sizeof(*r));
	r->fp = fopen(path, "rb");
	if (!r->fp) {
		perror(path);
		return -1;
	}

	uint8_t magic[4] = {0};
	size_t got = fread(magic, 1, 4, r->fp);
	if (ferror(r->fp))
		goto fail;

	if (got >= 4 && magic[0] == 0x28 && magic[1] == 0xb5 &&
		magic[2] == 0x2f && magic[3] == 0xfd) {
#ifdef CONFIG_SIMAVR_ZSTD
		r->comp = AVR_CSTREAM_ZSTD;
		avr_creader_priv_t * p = calloc(1, sizeof(*p));
		if (!p)
			goto fail;
		r->priv = p;
		p->zstd = ZSTD_createDStream();
		p->in_cap = ZSTD_DStreamInSize();
		if (p->in_cap < 4)
			p->in_cap = 4;
		r->out_cap = ZSTD_DStreamOutSize();
		p->in_buf = malloc(p->in_cap);
		r->out_buf = malloc(r->out_cap);
		if (!p->zstd || !p->in_buf || !r->out_buf)
			goto fail;
		memcpy(p->in_buf, magic, got);
		p->z_in.src = p->in_buf;
		p->z_in.size = got;
		p->z_in.pos = 0;
		p->z_last_res = 1;
#else
		fprintf(stderr, "simavr: '%s' is zstd-compressed; rebuild with CONFIG_SIMAVR_ZSTD\n", path);
		goto fail;
#endif
	} else if (got >= 2 && magic[0] == 0x1f && magic[1] == 0x8b) {
#ifdef CONFIG_SIMAVR_ZLIB
		r->comp = AVR_CSTREAM_GZIP;
		avr_creader_priv_t * p = calloc(1, sizeof(*p));
		if (!p)
			goto fail;
		r->priv = p;
		p->in_cap = AVR_CSTREAM_IO_CHUNK;
		r->out_cap = AVR_CSTREAM_IO_CHUNK;
		p->in_buf = malloc(p->in_cap);
		r->out_buf = malloc(r->out_cap);
		if (!p->in_buf || !r->out_buf || inflateInit2(&p->gz, 15 + 32) != Z_OK)
			goto fail;
		p->gz_init = 1;
		memcpy(p->in_buf, magic, got);
		p->gz.next_in = p->in_buf;
		p->gz.avail_in = (uInt)got;
#else
		fprintf(stderr, "simavr: '%s' is gzip-compressed; rebuild with CONFIG_SIMAVR_ZLIB\n", path);
		goto fail;
#endif
	} else {
		r->comp = AVR_CSTREAM_NONE;
		r->out_cap = AVR_CSTREAM_IO_CHUNK;
		r->out_buf = malloc(r->out_cap);
		if (!r->out_buf)
			goto fail;
		if (got > 0) {
			memcpy(r->out_buf, magic, got);
			r->out_end = got;
		}
	}
	return 0;

fail:
	avr_creader_close(r);
	return -1;
}

static int
_creader_fill(avr_creader_t * r)
{
	r->out_pos = 0;
	r->out_end = 0;
	if (r->eof || r->error)
		return 0;

	if (r->comp == AVR_CSTREAM_NONE) {
		size_t n = fread(r->out_buf, 1, r->out_cap, r->fp);
		r->out_end = n;
		if (n == 0) {
			if (ferror(r->fp))
				r->error = 1;
			r->eof = 1;
		}
		return (int)n;
	}

	avr_creader_priv_t * p = (avr_creader_priv_t *)r->priv;
	if (!p) {
		r->error = 1;
		r->eof = 1;
		return -1;
	}

#ifdef CONFIG_SIMAVR_ZSTD
	if (r->comp == AVR_CSTREAM_ZSTD) {
		while (r->out_end == 0) {
			if (p->z_in.pos >= p->z_in.size) {
				size_t n = fread(p->in_buf, 1, p->in_cap, r->fp);
				if (n == 0) {
					if (ferror(r->fp) || p->z_last_res != 0)
						r->error = 1;
					r->eof = 1;
					return r->error ? -1 : 0;
				}
				p->z_in.src = p->in_buf;
				p->z_in.size = n;
				p->z_in.pos = 0;
			}
			ZSTD_outBuffer out = { r->out_buf, r->out_cap, 0 };
			size_t res = ZSTD_decompressStream(p->zstd, &out, &p->z_in);
			if (ZSTD_isError(res)) {
				fprintf(stderr, "simavr: zstd decode error: %s\n", ZSTD_getErrorName(res));
				r->error = 1;
				r->eof = 1;
				return -1;
			}
			p->z_last_res = res;
			r->out_end = out.pos;
		}
		return (int)r->out_end;
	}
#endif

#ifdef CONFIG_SIMAVR_ZLIB
	if (r->comp == AVR_CSTREAM_GZIP) {
		while (r->out_end == 0) {
			if (p->gz.avail_in == 0) {
				size_t n = fread(p->in_buf, 1, p->in_cap, r->fp);
				if (n == 0) {
					/* EOF before Z_STREAM_END => truncated gzip stream */
					r->error = 1;
					r->eof = 1;
					return -1;
				}
				p->gz.next_in = p->in_buf;
				p->gz.avail_in = (uInt)n;
			}
			p->gz.next_out = r->out_buf;
			p->gz.avail_out = (uInt)r->out_cap;
			int res = inflate(&p->gz, Z_NO_FLUSH);
			r->out_end = r->out_cap - p->gz.avail_out;
			if (res == Z_STREAM_END) {
				r->eof = 1;
				break;
			}
			if (res != Z_OK && res != Z_BUF_ERROR) {
				r->error = 1;
				r->eof = 1;
				return -1;
			}
		}
		return (int)r->out_end;
	}
#endif

	r->error = 1;
	r->eof = 1;
	return -1;
}

size_t
avr_creader_read(avr_creader_t * r, void * dst, size_t len)
{
	uint8_t * out_p = (uint8_t *)dst;
	size_t got = 0;
	while (got < len) {
		if (r->out_pos == r->out_end) {
			if (_creader_fill(r) <= 0)
				break;
		}
		size_t avail = r->out_end - r->out_pos;
		size_t take = len - got;
		if (take > avail)
			take = avail;
		memcpy(out_p + got, r->out_buf + r->out_pos, take);
		r->out_pos += take;
		got += take;
	}
	return got;
}
