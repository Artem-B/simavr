/*
	SPDX-License-Identifier: GPL-3.0-or-later

	test_fast_tracing.c

	Unit and integration tests for PR 5 (perf/fast-tracing):
	  - Binary instruction trace (streaming, exact-cap & wrapped ring, 0:0 filter,
	    upfront open error, corrupt PC disasm, truncated file rejection, codecs)
	  - Buffered VCD (periodic flush, long comment, ring tail, compression)
	  - Native FST (streaming & ring-tail carried-over init state via fst2vcd)
	  - Structured binary AVR_LOG (typed args, negative %.*s, static %.Ns,
	    oversized fallback, multi-flush ring, singleton guard, JSON non-ASCII
	    escaping, malformed format-type mismatch safety)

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
#include <sys/stat.h>
#include <unistd.h>

#include "sim_avr.h"
#include "sim_cstream.h"
#include "sim_cycle_timers.h"
#include "sim_fst.h"
#include "sim_irq.h"
#include "sim_log.h"
#include "sim_trace.h"
#include "sim_vcd_file.h"
#include "tests.h"

static char tmpdir[128];

static void
mkpath(char * dst, size_t cap, const char * name)
{
	snprintf(dst, cap, "%s/%s", tmpdir, name);
}

static char *
read_all_file(const char * path, size_t * out_len)
{
	FILE * fp = fopen(path, "rb");
	if (!fp)
		fail("failed to open '%s'", path);
	fseek(fp, 0, SEEK_END);
	long sz = ftell(fp);
	if (sz < 0)
		fail("ftell failed on '%s'", path);
	fseek(fp, 0, SEEK_SET);
	char * buf = malloc((size_t)sz + 1);
	if (!buf)
		fail("oom reading '%s'", path);
	size_t n = fread(buf, 1, (size_t)sz, fp);
	fclose(fp);
	buf[n] = '\0';
	if (out_len)
		*out_len = n;
	return buf;
}

#if defined(CONFIG_SIMAVR_ZSTD) || defined(CONFIG_SIMAVR_ZLIB)
static char *
read_cstream_all(const char * path, size_t * out_len)
{
	avr_creader_t r;
	if (avr_creader_open(&r, path) < 0)
		fail("avr_creader_open failed on '%s'", path);
	size_t cap = 4096, len = 0;
	char * buf = malloc(cap);
	if (!buf)
		fail("oom");
	for (;;) {
		if (len + 4096 > cap) {
			cap *= 2;
			buf = realloc(buf, cap);
			if (!buf)
				fail("oom");
		}
		size_t n = avr_creader_read(&r, buf + len, 4096);
		len += n;
		if (n < 4096)
			break;
	}
	int err = r.error;
	avr_creader_close(&r);
	if (err)
		fail("avr_creader error on '%s'", path);
	buf[len] = '\0';
	if (out_len)
		*out_len = len;
	return buf;
}
#endif

static size_t
count_non_comment_lines(const char * s)
{
	size_t n = 0;
	for (const char * p = s; *p; ) {
		const char * nl = strchr(p, '\n');
		if (*p != '#')
			n++;
		if (!nl)
			break;
		p = nl + 1;
	}
	return n;
}

static void
test_binary_trace(void)
{
	char raw_path[256], txt1[256], txt2[256];
	mkpath(raw_path, sizeof(raw_path), "t.simtrace");
	mkpath(txt1, sizeof(txt1), "t1.txt");
	mkpath(txt2, sizeof(txt2), "t2.txt");

	/* 1. Upfront file-open failure even in ring mode */
	avr_t * avr = tests_init_avr("atmega88_example.axf");
	if (avr_trace_open(avr, "/nonexistent_dir_xyz/trace.simtrace", 64) != NULL)
		fail("expected avr_trace_open to fail upfront on invalid path in ring mode");

	/* 2. Full streaming trace */
	avr_trace_t * bt = avr_trace_open(avr, raw_path, 0);
	if (!bt)
		fail("avr_trace_open failed");
	for (int i = 0; i < 200; i++)
		avr_run(avr);
	uint64_t total_stream = bt->total;
	avr_trace_close(avr);
	avr_terminate(avr);

	if (total_stream < 100)
		fail("expected >=100 trace records, got %llu", (unsigned long long)total_stream);

	FILE * f1 = fopen(txt1, "wb");
	if (!f1 || avr_trace_decode_file(raw_path, f1, NULL) != 0)
		fail("avr_trace_decode_file failed on raw trace");
	fclose(f1);
	char * dec_raw = read_all_file(txt1, NULL);
	if (count_non_comment_lines(dec_raw) != total_stream)
		fail("decoded line count mismatch: got %zu expected %llu",
				count_non_comment_lines(dec_raw), (unsigned long long)total_stream);

	/* 3. PC range 0:0 filter must only match PC == 0 */
	avr_trace_decode_opts_t pc0 = { .pc_min = 0, .pc_max = 0, .has_pc_filter = 1 };
	FILE * f2 = fopen(txt2, "wb");
	if (!f2 || avr_trace_decode_file(raw_path, f2, &pc0) != 0)
		fail("avr_trace_decode_file pc 0:0 failed");
	fclose(f2);
	char * dec_pc0 = read_all_file(txt2, NULL);
	if (count_non_comment_lines(dec_pc0) != 1 || !strstr(dec_pc0, " 0000:"))
		fail("pc-range 0:0 expected exactly 1 record at 0000, got:\n%s", dec_pc0);
	free(dec_pc0);

	/* 4. Compression round-trip (zstd / gzip if compiled in) */
#ifdef CONFIG_SIMAVR_ZSTD
	{
		char zpath[256];
		mkpath(zpath, sizeof(zpath), "t.simtrace.zst");
		avr_t * a2 = tests_init_avr("atmega88_example.axf");
		avr_trace_t * bt2 = avr_trace_open(a2, zpath, 0);
		if (!bt2)
			fail("avr_trace_open .zst failed");
		for (int i = 0; i < 200; i++)
			avr_run(a2);
		avr_trace_close(a2);
		avr_terminate(a2);

		FILE * fz = fopen(txt2, "wb");
		if (!fz || avr_trace_decode_file(zpath, fz, NULL) != 0)
			fail("decode .simtrace.zst failed");
		fclose(fz);
		char * dec_z = read_all_file(txt2, NULL);
		if (strcmp(dec_raw, dec_z) != 0)
			fail(".simtrace.zst decoded output differs from raw");
		free(dec_z);
	}
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	{
		char gpath[256];
		mkpath(gpath, sizeof(gpath), "t.simtrace.gz");
		avr_t * a2 = tests_init_avr("atmega88_example.axf");
		avr_trace_t * bt2 = avr_trace_open(a2, gpath, 0);
		if (!bt2)
			fail("avr_trace_open .gz failed");
		for (int i = 0; i < 200; i++)
			avr_run(a2);
		avr_trace_close(a2);
		avr_terminate(a2);

		FILE * fg = fopen(txt2, "wb");
		if (!fg || avr_trace_decode_file(gpath, fg, NULL) != 0)
			fail("decode .simtrace.gz failed");
		fclose(fg);
		char * dec_g = read_all_file(txt2, NULL);
		if (strcmp(dec_raw, dec_g) != 0)
			fail(".simtrace.gz decoded output differs from raw");
		free(dec_g);
	}
#endif
	free(dec_raw);

	/* 5. Exact-capacity ring (total == cap == 64) and wrapped ring (total == 100 > 64) */
	for (int target = 64; target <= 100; target += 36) {
		char rpath[256];
		mkpath(rpath, sizeof(rpath), target == 64 ? "ring64.simtrace" : "ring100.simtrace");
		avr_t * ar = tests_init_avr("atmega88_example.axf");
		avr_trace_t * btr = avr_trace_open(ar, rpath, 64);
		if (!btr)
			fail("avr_trace_open ring failed");
		for (int i = 0; i < target; i++)
			avr_trace_record_fast(btr, (uint64_t)(i + 1) * 2, 0, 0x04ff, 0);
		uint64_t recorded = btr->total;
		avr_trace_close(ar);
		avr_terminate(ar);

		FILE * fr = fopen(txt2, "wb");
		if (!fr || avr_trace_decode_file(rpath, fr, NULL) != 0)
			fail("decode ring trace failed");
		fclose(fr);
		char * dec_r = read_all_file(txt2, NULL);
		size_t lines = count_non_comment_lines(dec_r);
		if (lines != 64)
			fail("ring(cap=64, recorded=%llu) expected 64 lines, got %zu",
					(unsigned long long)recorded, lines);
		int has_tag = strstr(dec_r, "[ring-tail]") != NULL;
		if ((recorded > 64) != has_tag)
			fail("ring-tail header tag mismatch for recorded=%llu",
					(unsigned long long)recorded);
		free(dec_r);
	}

	/* 6. Corrupt PC disasm bounds & truncated trace rejection */
	char dis[64];
	uint8_t dummy_flash[4] = { 0, 0, 0, 0 };
	avr_trace_disasm(dummy_flash, sizeof(dummy_flash), 0xffffffffu, dis, sizeof(dis));
	if (!strstr(dis, "????"))
		fail("expected safe fallback on pc=0xffffffff, got '%s'", dis);

	size_t raw_sz = 0;
	char * raw_bytes = read_all_file(raw_path, &raw_sz);
	char trunc_path[256];
	mkpath(trunc_path, sizeof(trunc_path), "trunc.simtrace");
	FILE * ft = fopen(trunc_path, "wb");
	if (!ft || fwrite(raw_bytes, 1, raw_sz - 3, ft) != raw_sz - 3)
		fail("writing truncated trace failed");
	fclose(ft);
	free(raw_bytes);

	FILE * fnull = fopen("/dev/null", "wb");
	if (avr_trace_decode_file(trunc_path, fnull, NULL) == 0)
		fail("expected truncated trace file to fail decoding");
	fclose(fnull);
}

static void
test_vcd_and_fst(void)
{
	avr_t * avr = avr_make_mcu_by_name("atmega88");
	if (!avr)
		fail("avr_make_mcu_by_name failed");
	avr->frequency = 8000000;
	avr_init(avr);

	const char * names[2] = { "sig1", "sig8" };
	avr_irq_t * irqs = avr_alloc_irq(&avr->irq_pool, 0, 2, names);

	/* 1. Invalid bit size > 32 rejected */
	avr_vcd_t vcd;
	char p_vcd[256], p_zst[256], p_gz[256], p_fst[256], p_rfst[256], p_rvcd[256];
	mkpath(p_vcd, sizeof(p_vcd), "w.vcd");
	mkpath(p_zst, sizeof(p_zst), "w.vcd.zst");
	mkpath(p_gz, sizeof(p_gz), "w.vcd.gz");
	mkpath(p_fst, sizeof(p_fst), "w.fst");
	mkpath(p_rfst, sizeof(p_rfst), "ring.fst");
	mkpath(p_rvcd, sizeof(p_rvcd), "ring.vcd");

	avr_vcd_init(avr, p_vcd, &vcd, 10);
	if (avr_vcd_add_signal(&vcd, &irqs[0], 33, "bad33") == 0)
		fail("expected signal_bit_size=33 to be rejected");
	if (avr_vcd_add_signal(&vcd, &irqs[0], 1, "sig1") != 0 ||
		avr_vcd_add_signal(&vcd, &irqs[1], 8, "sig8") != 0)
		fail("avr_vcd_add_signal failed");

	/* 2. Long comment > 260 chars retains $end, and header is flushed before stop */
	char long_comment[320];
	memset(long_comment, 'A', sizeof(long_comment) - 1);
	long_comment[sizeof(long_comment) - 1] = '\0';
	if (avr_vcd_start_with_comment(&vcd, long_comment) != 0)
		fail("avr_vcd_start_with_comment failed");

	struct stat st;
	if (stat(p_vcd, &st) != 0 || st.st_size == 0)
		fail("expected VCD header flushed to disk before avr_vcd_stop");
	if (avr_vcd_set_ring_buffer(&vcd, 8) == 0)
		fail("expected avr_vcd_set_ring_buffer to fail while recording is active");

	/* Emit 3 transitions on same cycle (100 cycles @ 8 MHz = 12500 ns) */
	avr->cycle = 100;
	avr_raise_irq(&irqs[0], 1);
	avr_raise_irq(&irqs[0], 0);
	avr_raise_irq(&irqs[0], 1);

	/* Advance past vcd->period (10 us = 80 cycles) so _avr_vcd_timer flushes before stop */
	avr->cycle = 200;
	avr_raise_irq(&irqs[1], 0x5a);
	avr_cycle_timer_process(avr);
	char * mid_txt = read_all_file(p_vcd, NULL);
	if (!strstr(mid_txt, "b01011010 \"\n"))
		fail("periodic _avr_vcd_timer did not flush event before avr_vcd_stop");
	free(mid_txt);

	avr->cycle = 300;
	avr_raise_irq(&irqs[1], 0xa5);
	avr_vcd_close(&vcd);

	char * vcd_txt = read_all_file(p_vcd, NULL);
	if (!strstr(vcd_txt, "AAAA $end\n"))
		fail("long VCD comment lost $end");
	if (!strstr(vcd_txt, "#12500\n1!\n#12501\n0!\n#12502\n1!\n"))
		fail("VCD same-ns 3-pulse monotonicity broken:\n%s", vcd_txt);
	if (!strstr(vcd_txt, "b01011010 \"\n") || !strstr(vcd_txt, "b10100101 \"\n"))
		fail("VCD missing expected 8-bit transitions");

	/* 3. Compressed VCD round-trip */
#ifdef CONFIG_SIMAVR_ZSTD
	{
		avr_vcd_t vz;
		avr->cycle = 0;
		avr_vcd_init(avr, p_zst, &vz, 100);
		avr_vcd_add_signal(&vz, &irqs[0], 1, "sig1");
		avr_vcd_add_signal(&vz, &irqs[1], 8, "sig8");
		if (avr_vcd_start(&vz) != 0)
			fail("avr_vcd_start .zst failed");
		avr->cycle = 100;
		avr_raise_irq(&irqs[1], 0x3c);
		avr_vcd_close(&vz);
		char * ztxt = read_cstream_all(p_zst, NULL);
		if (!strstr(ztxt, "b00111100 \"\n"))
			fail(".vcd.zst missing transition");
		free(ztxt);
	}
#endif
#ifdef CONFIG_SIMAVR_ZLIB
	{
		avr_vcd_t vg;
		avr->cycle = 0;
		avr_vcd_init(avr, p_gz, &vg, 100);
		avr_vcd_add_signal(&vg, &irqs[0], 1, "sig1");
		avr_vcd_add_signal(&vg, &irqs[1], 8, "sig8");
		if (avr_vcd_start(&vg) != 0)
			fail("avr_vcd_start .gz failed");
		avr->cycle = 100;
		avr_raise_irq(&irqs[1], 0xc3);
		avr_vcd_close(&vg);
		char * gtxt = read_cstream_all(p_gz, NULL);
		if (!strstr(gtxt, "b11000011 \"\n"))
			fail(".vcd.gz missing transition");
		free(gtxt);
	}
#endif
	free(vcd_txt);

	/* 4. FST streaming + FST ring-tail (verifies carried-over init state via fst2vcd) */
	for (int ring = 0; ring <= 1; ring++) {
		avr_vcd_t vf;
		avr->cycle = 0;
		avr_vcd_init(avr, ring ? p_rfst : p_fst, &vf, 100);
		avr_vcd_add_signal(&vf, &irqs[0], 1, "sig1");
		avr_vcd_add_signal(&vf, &irqs[1], 8, "sig8");
		if (ring && avr_vcd_set_ring_buffer(&vf, 2) != 0)
			fail("avr_vcd_set_ring_buffer failed");
		if (avr_vcd_start(&vf) != 0)
			fail("avr_vcd_start .fst failed");

		/* Evicted early events set carried-over init state: sig8 = 0x55, sig1 = 1 */
		avr->cycle = 80;
		avr_raise_irq(&irqs[1], 0x55);
		avr->cycle = 160;
		avr_raise_irq(&irqs[0], 1);
		/* Retained tail (last 2 events) toggle sig1; in non-ring mode test explicit flush same-ns pulse */
		avr->cycle = 800;
		avr_raise_irq(&irqs[0], 0);
		if (!ring) {
			avr_vcd_flush(&vf);
			avr_raise_irq(&irqs[0], 1);
			avr->cycle = 1600;
			avr_raise_irq(&irqs[0], 0);
		} else {
			avr->cycle = 1600;
			avr_raise_irq(&irqs[0], 1);
		}
		avr_vcd_close(&vf);
	}

	/* Basic FST section-0 header check (runs even without fst2vcd) */
	size_t fst_sz = 0;
	char * fst_raw = read_all_file(p_fst, &fst_sz);
	if (fst_sz < 330 || (uint8_t)fst_raw[0] != 0)
		fail("invalid FST header in w.fst (size=%zu)", fst_sz);
	free(fst_raw);

	if (system("command -v fst2vcd >/dev/null 2>&1") == 0) {
		char cmd[640];
		snprintf(cmd, sizeof(cmd), "fst2vcd -f '%s' -o '%s' >/dev/null 2>&1", p_rfst, p_rvcd);
		if (system(cmd) != 0)
			fail("fst2vcd failed on ring.fst");
		char * rtxt = read_all_file(p_rvcd, NULL);
		if (!strstr(rtxt, "b01010101 \""))
			fail("fst2vcd on ring.fst lost carried-over initial sig8=0x55:\n%s", rtxt);
		free(rtxt);

		snprintf(cmd, sizeof(cmd), "fst2vcd -f '%s' -o '%s' >/dev/null 2>&1", p_fst, p_rvcd);
		if (system(cmd) != 0)
			fail("fst2vcd failed on w.fst");
		char * ftxt = read_all_file(p_rvcd, NULL);
		if (!strstr(ftxt, "b01010101 \"") || !strstr(ftxt, "#100000\n0!\n#100001\n1!\n"))
			fail("fst2vcd on w.fst missing value or post-flush same-ns pulse:\n%s", ftxt);
		free(ftxt);
	}

	avr_free_irq(irqs, 2);
	avr_terminate(avr);
}

static void
test_binary_log(void)
{
	char p_log[256], p_ring[256], p_out[256], p_bad[256];
	mkpath(p_log, sizeof(p_log), "l.simlog");
	mkpath(p_ring, sizeof(p_ring), "l_ring.simlog");
	mkpath(p_out, sizeof(p_out), "l_out.txt");
	mkpath(p_bad, sizeof(p_bad), "bad.simlog");

	avr_t * avr = avr_make_mcu_by_name("atmega88");
	avr_t * avr2 = avr_make_mcu_by_name("atmega88");
	if (!avr || !avr2)
		fail("avr_make_mcu_by_name failed");
	avr_init(avr);
	avr_init(avr2);
	avr->log = LOG_DEBUG;

	avr_binlog_t * bl = avr_binlog_open(avr, p_log, 0, LOG_NONE);
	if (!bl)
		fail("avr_binlog_open failed");

	/* Singleton guard: second AVR must be refused without infinite recursion */
	if (avr_binlog_open(avr2, p_ring, 0, LOG_ERROR) != NULL)
		fail("expected second concurrent avr_binlog_open to fail");

	/* Diverse format specifiers: negative %.*s, static %.4s on non-NUL buffer, oversized args, non-ASCII */
	char non_nul[4] = { 'W', 'X', 'Y', 'Z' };
	char big1[3000], big2[3000];
	memset(big1, 'a', sizeof(big1) - 1);
	big1[sizeof(big1) - 1] = '\0';
	memset(big2, 'b', sizeof(big2) - 1);
	big2[sizeof(big2) - 1] = '\0';

	avr->cycle = 10;
	AVR_LOG(avr, LOG_OUTPUT, "int=%d u64=%llu negprec=%.*s\n", -42, 123456789012ULL, -1, "hello");
	avr->cycle = 20;
	AVR_LOG(avr, LOG_OUTPUT, "static=%.4s\n", non_nul);
	avr->cycle = 30;
	AVR_LOG(avr, LOG_WARNING, "oversized=%s|%s\n", big1, big2);
	avr->cycle = 40;
	AVR_LOG(avr, LOG_ERROR, "after_big=%s bin=\xff\n", "SYNC_OK");
	avr_binlog_close(avr);

	avr_binlog_decode_opts_t jopts = { .json = 1 };
	FILE * fo = fopen(p_out, "wb");
	if (!fo || avr_binlog_decode_file(p_log, fo, &jopts) != 0)
		fail("avr_binlog_decode_file failed");
	fclose(fo);
	char * jtxt = read_all_file(p_out, NULL);
	if (!strstr(jtxt, "int=-42 u64=123456789012 negprec=hello"))
		fail("negative %%.*s or integer decode failed:\n%s", jtxt);
	if (!strstr(jtxt, "static=WXYZ"))
		fail("static %%.4s decode failed:\n%s", jtxt);
	if (!strstr(jtxt, "after_big=SYNC_OK bin=\\u00ff"))
		fail("post-oversized sync or non-ASCII JSON escape failed:\n%s", jtxt);
	free(jtxt);

	/* Multi-flush ring mode must emit newly interned FMT_DEF records */
	bl = avr_binlog_open(avr, p_ring, 8, LOG_NONE);
	if (!bl)
		fail("avr_binlog_open ring failed");
	avr->cycle = 100;
	AVR_LOG(avr, LOG_OUTPUT, "first_fmt=%d\n", 1);
	if (avr_binlog_flush(bl) != 0)
		fail("first avr_binlog_flush failed");
	avr->cycle = 200;
	AVR_LOG(avr, LOG_OUTPUT, "second_fmt=%d\n", 2);
	avr_binlog_close(avr);

	fo = fopen(p_out, "wb");
	if (!fo || avr_binlog_decode_file(p_ring, fo, NULL) != 0)
		fail("multi-flush ring decode failed");
	fclose(fo);
	char * rtxt = read_all_file(p_out, NULL);
	if (!strstr(rtxt, "first_fmt=1") || !strstr(rtxt, "second_fmt=2"))
		fail("multi-flush ring missing records:\n%s", rtxt);
	free(rtxt);

	/* Malformed FMT_DEF with mismatched %s/%n and I32 must not crash */
	FILE * fb = fopen(p_bad, "wb");
	if (!fb)
		fail("fopen bad.simlog failed");
	avr_binlog_file_hdr_t hdr;
	memset(&hdr, 0, sizeof(hdr));
	memcpy(hdr.magic, AVR_BINLOG_MAGIC, 4);
	hdr.version = AVR_BINLOG_VERSION;
	fwrite(&hdr, 1, sizeof(hdr), fb);
	const char * bad_fmt = "x=%s y=%n z=%d";
	uint16_t fid = 1, flen = (uint16_t)strlen(bad_fmt);
	uint8_t fhdr[6] = { AVR_BINLOG_REC_FMT_DEF, 3, 0, 0, 0, 0 };
	memcpy(fhdr + 2, &fid, 2);
	memcpy(fhdr + 4, &flen, 2);
	uint8_t types[3] = { AVR_BINLOG_ARG_I32, AVR_BINLOG_ARG_I32, AVR_BINLOG_ARG_I32 };
	fwrite(fhdr, 1, sizeof(fhdr), fb);
	fwrite(types, 1, sizeof(types), fb);
	fwrite(bad_fmt, 1, flen, fb);
	uint8_t ehdr[16] = { AVR_BINLOG_REC_EVENT, LOG_ERROR, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	memcpy(ehdr + 2, &fid, 2);
	int32_t args[3] = { 1, 2, 77 };
	fwrite(ehdr, 1, sizeof(ehdr), fb);
	fwrite(args, 1, sizeof(args), fb);
	fclose(fb);

	fo = fopen(p_out, "wb");
	if (!fo || avr_binlog_decode_file(p_bad, fo, NULL) != 0)
		fail("malformed format mismatch decode crashed or failed");
	fclose(fo);
	char * btxt = read_all_file(p_out, NULL);
	if (!strstr(btxt, "x=%s y=%n z=77"))
		fail("malformed format mismatch did not print literal specifiers:\n%s", btxt);
	free(btxt);

	avr_terminate(avr2);
	avr_terminate(avr);
}

int
main(int argc, char ** argv)
{
	tests_init(argc, argv);

	snprintf(tmpdir, sizeof(tmpdir), "/tmp/simavr_test_ft_%ld", (long)getpid());
	if (mkdir(tmpdir, 0700) != 0)
		fail("mkdir '%s' failed", tmpdir);

	test_binary_trace();
	test_vcd_and_fst();
	test_binary_log();

	char rm_cmd[200];
	snprintf(rm_cmd, sizeof(rm_cmd), "rm -rf '%s'", tmpdir);
	(void)system(rm_cmd);

	tests_success();
	return 0;
}
