/*
	sim_vcd_file.c

	Implements a Value Change Dump file outout to generate
	traces & curves and display them in gtkwave.

	Copyright 2008, 2009 Michel Pollet <buserror@gmail.com>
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

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <ctype.h>
#include <time.h>
#include "sim_cstream.h"
#include "sim_vcd_file.h"
#include "sim_fst.h"
#include "sim_avr.h"
#include "sim_time.h"
#include "sim_utils.h"
#include "sim_core_config.h"

#define AVR_VCD_OUT_BUF_SIZE	(128 * 1024)

typedef struct avr_vcd_writer_t {
	avr_cwriter_t	cw;
	uint64_t		oldbase;
	uint64_t		seen;
	int				is_fst;
	int				header_written;
	char *			comment;
	avr_fst_writer_t * fst;
	/* Optional circular tail ring buffer */
	avr_vcd_log_t *	ring;
	size_t			ring_cap;
	size_t			ring_head;
	size_t			ring_count;
	uint32_t		init_val[AVR_VCD_MAX_SIGNALS];
	uint8_t			init_float[AVR_VCD_MAX_SIGNALS];
	uint8_t			init_known[AVR_VCD_MAX_SIGNALS];
} avr_vcd_writer_t;

DEFINE_FIFO(avr_vcd_log_t, avr_vcd_fifo);

#define strdupa(__s) strcpy(alloca(strlen(__s)+1), __s)

static void
_avr_vcd_notify(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param);

int
avr_vcd_init(
		struct avr_t * avr,
		const char * filename,
		avr_vcd_t * vcd,
		uint32_t period)
{
	memset(vcd, 0, sizeof(avr_vcd_t));
	vcd->avr = avr;
	if (filename)
		vcd->filename = strdup(filename);
	vcd->period = avr_usec_to_cycles(vcd->avr, period);
	return 0;
}

/*
 * Parse a VCD 'timing' line. The lines are assumed to be:
 * #<absolute timestamp>[\n][<value x/z/0/1><signal alias character>|
 * 		b[x/z/0/1]?<space><signal alias character|
 *		r<real value><space><signal alias character]+
 * For example:
 * #1234 1' 0$
 * Or:
 * #1234
 * b1101x1 '
 * 0$
 *
 * This function tries to handle this transparently, and pushes the
 * signal/values into the FIFO for processing by the timer when
 * convenient.
 * NOTE: Add 'floating' support here. Also, FIX THE TIMING.
 */
static avr_cycle_count_t
avr_vcd_input_parse_line(
		avr_vcd_t * vcd,
		argv_p v )
{
	uint64_t res = 0;
	int vi = 0;

	if (v->argc == 0)
		return res;

	if (v->argv[0][0] == '#') {
		res = atoll(v->argv[0] + 1) * vcd->vcd_to_ns;
		vcd->start = vcd->period;
		vcd->period = res;
		vi++;
	}
	for (int i = vi; i < v->argc; i++) {
		char       * a = v->argv[i];
		uint32_t     val = 0;
		int          floating = 0;
		const char * name = 0;
		int          sigindex;

		if (*a == 'b' || *a == 'B') {	// Binary string
			a++;
			while (*a) {
				if (*a == 'x' || *a == 'z') {
					val <<= 1;
					floating |= (floating << 1) | 1;
				} else if (*a == '0' || *a == '1') {
					val = (val << 1) | (*a - '0');
					floating <<= 1;
				} else {
					name = a;
					break;
				}
				a++;
			}
		} else if (*a == '0' || *a == '1' || *a == 'x' || *a == 'z') {
			if (*a == 'x' || *a == 'z')
				floating = 1;
			else
				val = *a++ - '0';
			if (*a && *a > ' ')
				name = a;
		} else if (*a == 'r' || *a == 'R') {
			val = (uint32_t)strtod(++a, NULL);
		}

		if (!name && (i < v->argc - 1)) {
			const char *n = v->argv[i+1];
			if (strlen(n) == 1) {
				// we've got a name, it was not attached
				name = n;
				i++;	// skip that one
			}
		}
		sigindex = -1;
		if (name) {
			for (int si = 0;
				 si < vcd->signal_count &&
				 sigindex == -1; si++) {
				if (!strcmp(vcd->signal[si].alias, name))
					sigindex = si;
			}
		}
		if (sigindex == -1) {
			printf("Signal name '%s' value %x not found\n",
					name ? name : "?", val);
			continue;
		}
		avr_vcd_log_t e = {
				.when = vcd->period,
				.sigindex = sigindex,
				.floating = !!floating,
				.value = val,
		};
		//printf("VCD %s %10lu %d\n", name, e.when, e.value);
		avr_vcd_fifo_write(&vcd->log, e);
	}
	return res;
}

/*
 * Read some signals from the file and fill the FIFO with it, we read
 * a completely arbitrary amount of stuff to fill the FIFO reasonably well
 */
static int
avr_vcd_input_read(
		avr_vcd_t * vcd )
{
	char line[1024];

	while (fgets(line, sizeof(line), vcd->input)) {
		//printf("VCD: %s", line);
		if (!line[0])	// technically can't happen, but make sure next line works
			continue;
		vcd->input_line = argv_parse(vcd->input_line, line);
		avr_vcd_input_parse_line(vcd, vcd->input_line);
		/* stop once the fifo is full enough */
		if (avr_vcd_fifo_get_read_size(&vcd->log) >= 128)
			break;
	}
	return avr_vcd_fifo_isempty(&vcd->log);
}

/*
 * This is called when we need to change the state of one or more IRQ,
 * so look in the FIFO to know 'our' stamp time, read as much as we can
 * that is still on that same timestamp.
 * When when the FIFO content has too far in the future, re-schedule the
 * timer for that time and shoot off.
 * Also try to top up the FIFO with new read stuff when it's drained
 */
static avr_cycle_count_t
_avr_vcd_input_timer(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	avr_cycle_count_t next;
	avr_vcd_t * vcd = param;

again:
	// get some more if needed
	if (avr_vcd_fifo_get_read_size(&vcd->log) < (vcd->signal_count * 16))
		avr_vcd_input_read(vcd);

	if (avr_vcd_fifo_isempty(&vcd->log)) {
		printf("%s DONE but why are we here?\n", __func__);
		return 0;
	}

	avr_vcd_log_t log = avr_vcd_fifo_read_at(&vcd->log, 0);
	uint64_t stamp = log.when;
	while (!avr_vcd_fifo_isempty(&vcd->log)) {
		log = avr_vcd_fifo_read_at(&vcd->log, 0);
		if (log.when != stamp)	// leave those in the FIFO
			break;
		// we already have it
		avr_vcd_fifo_read_offset(&vcd->log, 1);
		avr_vcd_signal_p signal = &vcd->signal[log.sigindex];
		avr_raise_irq_float(&signal->irq, log.value, log.floating);
	}

	if (avr_vcd_fifo_isempty(&vcd->log)) {
		AVR_LOG(vcd->avr, LOG_TRACE,
				"%s Finished reading%s\n",
				vcd->filename, vcd->stop ? " , ending simavr" : "");
		if (vcd->stop)
			avr->state = cpu_Done;
		return 0;
	}
	log = avr_vcd_fifo_read_at(&vcd->log, 0);

	next = (log.when * avr->frequency) / (1000*1000*1000);
	if (next <= when)
		goto again;
	return next;
}

int
avr_vcd_init_input(
		struct avr_t * avr,
		const char * filename, 	// filename to read
		avr_vcd_t * vcd )	// vcd struct to initialize
{
	memset(vcd, 0, sizeof(avr_vcd_t));
	vcd->avr = avr;
	vcd->filename = strdup(filename);

	vcd->input = fopen(vcd->filename, "r");
	if (!vcd->input) {
		perror(filename);
		return -1;
	}
	char line[1024];
	argv_p v = NULL;

	while (fgets(line, sizeof(line), vcd->input)) {
		if (!line[0])	// technically can't happen, but make sure next line works
			continue;
		v = argv_parse(v, line);

		// we are done reading headers, got our first timestamp
		if (v->line[0] == '#') {
			uint64_t when;

			vcd->start = 0;
			avr_vcd_input_parse_line(vcd, v);
			when = (vcd->period * vcd->avr->frequency) /
				(1000*1000*1000);
			avr_cycle_timer_register(vcd->avr, when,
						 _avr_vcd_input_timer, vcd);
			break;
		}
		// ignore multiline stuff
		if (v->line[0] != '$')
			continue;

		const char * end = !strcmp(v->argv[v->argc - 1], "$end") ?
								v->argv[v->argc - 1] : NULL;
		const char *keyword = v->argv[0];

		if (keyword == end)
			keyword = NULL;
		if (!keyword)
			continue;

		if (!strcmp(keyword, "$timescale")) {
			// sim_vcd header allows only integer factors of ns: 1ns, 2us, 3ms, 10s, ...
			uint64_t cnt = 0;
			char *si = v->argv[1];

			vcd->vcd_to_ns = 1;
			while (si && *si && isdigit(*si))
				cnt = (cnt * 10) + (*si++ - '0');
			while (si && *si == ' ')
				si++;
			if (si && !*si)
				si = v->argv[2];
			if (!strcmp(si, "ns")) {
				// no calculation here
				vcd->vcd_to_ns = cnt;
			} else if (!strcmp(si, "us")) {
				cnt*=1000;
				vcd->vcd_to_ns = cnt;
			} else if (!strcmp(si, "ms")) {
				cnt*=1000*1000;
				vcd->vcd_to_ns = cnt;
			} else if (!strcmp(si, "s")) {
				cnt*=1000*1000*1000;
				vcd->vcd_to_ns = cnt;
			}
			// printf("cnt %dus; unit %s\n", (int)cnt, si);
		} else if (!strcmp(keyword, "$var")) {
			const char *name = v->argv[4];

			if (strlen(v->argv[3]) >=
				 sizeof vcd->signal[vcd->signal_count].alias) {
				AVR_LOG(vcd->avr, LOG_ERROR,
						"Ignoring signal %s as alias %s is too long\n",
						name, v->argv[3]);
				continue;
			}

			strcpy(vcd->signal[vcd->signal_count].alias, v->argv[3]);
			vcd->signal[vcd->signal_count].irq.name =
				vcd->signal[vcd->signal_count].alias;
			vcd->signal[vcd->signal_count].size = atoi(v->argv[2]);
			strncpy(vcd->signal[vcd->signal_count].name, name,
					sizeof(vcd->signal[0].name));

			vcd->signal_count++;
		} else if (!strcmp(keyword, "$comment") &&
				   !strcmp(v->argv[1], "simavr") &&
				   !strcmp(v->argv[2], "exit_at_eof")) {
			vcd->stop = 1;
		}
	}
	// reuse this one
	vcd->input_line = v;

	for (int i = 0; i < vcd->signal_count; i++) {
		AVR_LOG(vcd->avr, LOG_TRACE, "%s %2d '%s' %s : size %d\n",
				__func__, i,
				vcd->signal[i].alias, vcd->signal[i].name,
				vcd->signal[i].size);
		/* format is <four-character ioctl>[_<IRQ index>] */
		if (strlen(vcd->signal[i].name) >= 4) {
			char *dup = strdupa(vcd->signal[i].name);
			char *ioctl = strsep(&dup, "_");
			int index = 0;
			if (dup)
				index = atoi(dup);
			if (strlen(ioctl) == 4) {
				uint32_t ioc = AVR_IOCTL_DEF(
						ioctl[0], ioctl[1], ioctl[2], ioctl[3]);
				avr_irq_t * irq = avr_io_getirq(vcd->avr, ioc, index);
				if (irq) {
					vcd->signal[i].irq.flags = IRQ_FLAG_INIT;
					avr_connect_irq(&vcd->signal[i].irq, irq);
				} else {
					AVR_LOG(vcd->avr, LOG_WARNING,
							"%s IRQ was not found\n",
							vcd->signal[i].name);
                                }
				continue;
			}
			AVR_LOG(vcd->avr, LOG_WARNING,
					"%s is an invalid IRQ format\n",
					vcd->signal[i].name);
		}
	}
	return 0;
}

static avr_vcd_writer_t *
_avr_vcd_ensure_writer(
		avr_vcd_t * vcd)
{
	if (!vcd)
		return NULL;
	if (!vcd->writer)
		vcd->writer = calloc(1, sizeof(avr_vcd_writer_t));
	return vcd->writer;
}

static void
_avr_vcd_writer_free_comp(
		avr_vcd_writer_t * w)
{
	if (w->fst) {
		avr_fst_destroy(w->fst);
		w->fst = NULL;
	}
	avr_cwriter_close(&w->cw);
}

static avr_cycle_count_t
_avr_vcd_timer(
		struct avr_t * avr,
		avr_cycle_count_t when,
		void * param)
{
	avr_vcd_t * vcd = (avr_vcd_t *)param;
	if (!vcd->output || !vcd->writer || vcd->writer->is_fst || vcd->writer->ring_cap > 0)
		return 0;
	avr_vcd_flush(vcd);
	return when + vcd->period;
}

static void
_avr_vcd_writer_finish(
		avr_vcd_t * vcd,
		avr_vcd_writer_t * w)
{
	if (!w || !vcd->output)
		return;
	int rc;
	if (w->is_fst) {
		rc = w->fst ? avr_fst_finish(w->fst) : 0;
		_avr_vcd_writer_free_comp(w);
	} else {
		rc = avr_cwriter_close(&w->cw);
	}
	if (rc < 0)
		AVR_LOG(vcd->avr, LOG_ERROR, "%s: write error on '%s'\n",
				__func__, vcd->filename ? vcd->filename : "");
}

static void
_avr_vcd_buf_puts(
		avr_vcd_writer_t * w,
		const char * s)
{
	avr_cwriter_write(&w->cw, s, strlen(s));
}

static inline uint8_t *
_avr_vcd_fmt_u64(
		uint8_t * dst,
		uint64_t v)
{
	char tmp[24];
	int n = 0;
	do {
		tmp[n++] = (char)('0' + (v % 10));
		v /= 10;
	} while (v);
	while (n > 0)
		*dst++ = (uint8_t)tmp[--n];
	return dst;
}

static inline uint8_t *
_avr_vcd_fmt_signal(
		uint8_t * dst,
		const avr_vcd_signal_t * s,
		uint32_t value,
		int floating)
{
	if (s->size == 1) {
		*dst++ = (uint8_t)(floating ? 'x' : ('0' + (value & 1u)));
		*dst++ = (uint8_t)s->alias[0];
		*dst++ = '\n';
		return dst;
	}
	*dst++ = 'b';
	if (floating) {
		for (int i = s->size; i > 0; i--)
			*dst++ = 'x';
	} else {
		for (int i = s->size - 1; i >= 0; i--)
			*dst++ = (uint8_t)((value & (1u << i)) ? '1' : '0');
	}
	*dst++ = ' ';
	*dst++ = (uint8_t)s->alias[0];
	*dst++ = '\n';
	return dst;
}

static inline void
_avr_vcd_emit_event(
		avr_vcd_t * vcd,
		avr_vcd_writer_t * w,
		uint8_t sigindex,
		uint64_t when,
		uint32_t value,
		int floating)
{
	// 1ns base -- 1GHz should be enough
	uint64_t base = avr_cycles_to_nsec(vcd->avr, when - vcd->start);
	if (w->is_fst) {
		avr_fst_emit(w->fst, sigindex, base, value, floating);
		return;
	}
	if (!w->cw.buf)
		return;
	uint64_t sigbit = UINT64_C(1) << sigindex;

	/*
	 * if that trace was seen in this nsec already, we fudge the
	 * base time to make sure the new value is offset by one nsec,
	 * to make sure we get at least a small pulse on the waveform.
	 */
	if (w->seen && base < w->oldbase)
		base = w->oldbase;
	if (base == w->oldbase && (w->seen & sigbit))
		base++;

	/* Max line size: '#' + 20 digits + '\n' + 'b' + 32 bits + ' ' + alias + '\n' < 64B */
	avr_cwriter_reserve(&w->cw, 64);
	uint8_t * p = w->cw.buf + w->cw.pos;

	if (base > w->oldbase || !w->seen) {
		w->seen = 0;
		*p++ = '#';
		p = _avr_vcd_fmt_u64(p, base);
		*p++ = '\n';
		w->oldbase = base;
	}
	w->seen |= sigbit;
	p = _avr_vcd_fmt_signal(p, &vcd->signal[sigindex], value, floating);
	w->cw.pos = (size_t)(p - w->cw.buf);
}

static void
_avr_vcd_write_header(
		avr_vcd_t * vcd,
		avr_vcd_writer_t * w,
		const char * comment,
		int use_ring_init)
{
	char line[256];
	time_t now;

	if (comment) {
		_avr_vcd_buf_puts(w, "$comment ");
		_avr_vcd_buf_puts(w, comment);
		_avr_vcd_buf_puts(w, " $end\n");
	}
	time(&now);
	int n = snprintf(line, sizeof(line),
			"$date %s$end\n"
			"$version Simavr " CONFIG_SIMAVR_VERSION " $end\n"
			"$comment MCU: %s $end\n"
			"$timescale 1ns $end\n"
			"$scope module logic $end\n",
			ctime(&now), vcd->avr->mmcu);
	if (n > 0)
		avr_cwriter_write(&w->cw, line, (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);

	for (int i = 0; i < vcd->signal_count; i++) {
		n = snprintf(line, sizeof(line), "$var wire %d %s %s $end\n",
				vcd->signal[i].size, vcd->signal[i].alias, vcd->signal[i].name);
		if (n > 0)
			avr_cwriter_write(&w->cw, line, (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);
	}

	_avr_vcd_buf_puts(w, "$upscope $end\n$enddefinitions $end\n$dumpvars\n");
	for (int i = 0; i < vcd->signal_count; i++) {
		avr_vcd_signal_t * s = &vcd->signal[i];
		avr_cwriter_reserve(&w->cw, 48);
		uint8_t * p = w->cw.buf + w->cw.pos;
		if (use_ring_init && w->init_known[i])
			p = _avr_vcd_fmt_signal(p, s, w->init_val[i], w->init_float[i]);
		else
			p = _avr_vcd_fmt_signal(p, s, 0, 1);
		w->cw.pos = (size_t)(p - w->cw.buf);
	}
	_avr_vcd_buf_puts(w, "$end\n");
	w->header_written = 1;
}

int
avr_vcd_set_ring_buffer(
		avr_vcd_t * vcd,
		size_t max_events)
{
	if (!vcd || vcd->output)
		return -1;
	if (max_events > SIZE_MAX / sizeof(avr_vcd_log_t))
		return -1;
	avr_vcd_writer_t * w = _avr_vcd_ensure_writer(vcd);
	if (!w)
		return -1;
	free(w->ring);
	w->ring = NULL;
	w->ring_cap = 0;
	w->ring_head = 0;
	w->ring_count = 0;
	if (max_events > 0) {
		w->ring = malloc(max_events * sizeof(avr_vcd_log_t));
		if (!w->ring)
			return -1;
		w->ring_cap = max_events;
	}
	return 0;
}

void
avr_vcd_flush(
		avr_vcd_t * vcd)
{
	if (!vcd || !vcd->output || !vcd->writer)
		return;
	if (vcd->writer->ring_cap > 0)
		return;
	if (vcd->writer->is_fst) {
		if (vcd->writer->fst)
			avr_fst_flush_block(vcd->writer->fst);
		fflush(vcd->output);
		return;
	}
	avr_cwriter_flush(&vcd->writer->cw);
}

static void
avr_vcd_connect_signals(
		avr_vcd_t * vcd)
{
	if (vcd->signals_connected)
		return;
	for (int i = 0; i < vcd->signal_count; i++)
		if (vcd->source_irq[i])
			avr_connect_irq(vcd->source_irq[i], &vcd->signal[i].irq);
	vcd->signals_connected = 1;
}

static void
avr_vcd_disconnect_signals(
		avr_vcd_t * vcd)
{
	if (!vcd->signals_connected)
		return;
	for (int i = 0; i < vcd->signal_count; i++)
		if (vcd->source_irq[i])
			avr_unconnect_irq(vcd->source_irq[i], &vcd->signal[i].irq);
	vcd->signals_connected = 0;
}

void
avr_vcd_close(
		avr_vcd_t * vcd)
{
	avr_vcd_stop(vcd);
	avr_vcd_disconnect_signals(vcd);

	/* dispose of any link and hooks */
	for (int i = 0; i < vcd->signal_count; i++) {
		avr_vcd_signal_t * s = &vcd->signal[i];

		avr_free_irq(&s->irq, 1);
	}

	if (vcd->writer) {
		_avr_vcd_writer_free_comp(vcd->writer);
		free(vcd->writer->ring);
		free(vcd->writer->comment);
		free(vcd->writer);
		vcd->writer = NULL;
	}

	if (vcd->filename) {
		free(vcd->filename);
		vcd->filename = NULL;
	}
}

/* Write queued output to the VCD file. */

static int
_avr_vcd_open_fst(
		avr_vcd_t * vcd,
		avr_vcd_writer_t * w,
		int use_ring_init)
{
	char version[128];
	char date[119];
	time_t now;
	time(&now);
	snprintf(version, sizeof(version), "Simavr " CONFIG_SIMAVR_VERSION " (%s)",
			vcd->avr->mmcu);
	snprintf(date, sizeof(date), "%s", ctime(&now));
	size_t dlen = strlen(date);
	while (dlen > 0 && (date[dlen - 1] == '\n' || date[dlen - 1] == '\r'))
		date[--dlen] = '\0';

	w->fst = avr_fst_create(vcd->output, vcd, version, date);
	if (!w->fst)
		return -1;
	if (use_ring_init) {
		for (int i = 0; i < vcd->signal_count; i++) {
			if (w->init_known[i])
				avr_fst_set_init(w->fst, i, w->init_val[i], w->init_float[i]);
		}
	}
	w->header_written = 1;
	return 0;
}

static void
avr_vcd_flush_log(
		avr_vcd_t * vcd)
{
	avr_vcd_writer_t * w = vcd->writer;
	if (!vcd->output || !w || w->ring_cap == 0)
		return;

	if (!w->header_written) {
		if (w->is_fst) {
			if (_avr_vcd_open_fst(vcd, w, 1) < 0)
				return;
		} else {
			_avr_vcd_write_header(vcd, w, w->comment, 1);
		}
	}
	size_t idx = w->ring_head;
	for (size_t i = 0; i < w->ring_count; i++) {
		const avr_vcd_log_t * l = &w->ring[idx];
		_avr_vcd_emit_event(vcd, w, l->sigindex, l->when, l->value, l->floating);
		if (++idx == w->ring_cap)
			idx = 0;
	}
	w->ring_head = 0;
	w->ring_count = 0;
}

/* Called for an IRQ that is being recorded. */

static void
_avr_vcd_notify(
		struct avr_irq_t * irq,
		uint32_t value,
		void * param)
{
	avr_vcd_t        * vcd = (avr_vcd_t *)param;

	if (vcd->text) {
		avr_t *avr = vcd->avr;

		printf("%.5f %s: %#x -> %#x\n",
			   ((double)avr->cycle * 1000) / avr->frequency, // mS
			   vcd->signal[irq->irq].name, irq->value, value);
	}
	if (!vcd->output) {
		if (!vcd->text)
			AVR_LOG(vcd->avr, LOG_WARNING, "%s: no output\n", __FUNCTION__);
		return;
	}

	avr_vcd_writer_t * w = vcd->writer;
	int floating = !!(avr_irq_get_flags(irq) & IRQ_FLAG_FLOATING);

	if (w->ring_cap > 0) {
		avr_vcd_log_t l = {
			.sigindex = irq->irq,
			.when = vcd->avr->cycle,
			.value = value,
			.floating = floating,
		};
		if (w->ring_count == w->ring_cap) {
			avr_vcd_log_t old = w->ring[w->ring_head];
			w->init_val[old.sigindex] = old.value;
			w->init_float[old.sigindex] = old.floating;
			w->init_known[old.sigindex] = 1;
			w->ring[w->ring_head] = l;
			if (++w->ring_head == w->ring_cap)
				w->ring_head = 0;
		} else {
			w->ring[w->ring_count++] = l;
		}
		return;
	}

	_avr_vcd_emit_event(vcd, w, (uint8_t)irq->irq, vcd->avr->cycle, value, floating);
}

/* Register an IRQ whose value is to be logged. */

int
avr_vcd_add_signal(
		avr_vcd_t * vcd,
		avr_irq_t * signal_irq,
		int signal_bit_size,
		const char * name )
{
	if (vcd->signal_count == AVR_VCD_MAX_SIGNALS) {
		AVR_LOG(vcd->avr, LOG_ERROR,
			" %s: unable add signal '%s'\n",
			__FUNCTION__, name);
		return -1;
	}
	if (signal_bit_size < 1 || signal_bit_size > 32) {
		AVR_LOG(vcd->avr, LOG_ERROR,
			" %s: invalid signal bit size %d for '%s' (must be 1..32)\n",
			__FUNCTION__, signal_bit_size, name);
		return -1;
	}
	int index = vcd->signal_count++;
	avr_vcd_signal_t * s = &vcd->signal[index];
	strncpy(s->name, name, sizeof(s->name) - 1);
	s->name[sizeof(s->name) - 1] = '\0';
	s->size = signal_bit_size;
	s->alias[0] = ' ' + vcd->signal_count;
	s->alias[1] = 0;

	/* manufacture a nice IRQ name */
	int l = strlen(name);
	char iname[10 + l + 1];
	if (signal_bit_size > 1)
		sprintf(iname, "%d>vcd.%s", signal_bit_size, name);
	else
		sprintf(iname, ">vcd.%s", name);

	const char * names[1] = { iname };
	avr_init_irq(&vcd->avr->irq_pool, &s->irq, index, 1, names);
	avr_irq_register_notify(&s->irq, _avr_vcd_notify, vcd);
	vcd->source_irq[index] = signal_irq;

	if (vcd->signals_connected)
		avr_connect_irq(signal_irq, &s->irq);
	else if (vcd->text)
		avr_vcd_connect_signals(vcd);
	return 0;
}

/* Open the VCD output file and write header.  Does nothing for input. */

int avr_vcd_start(avr_vcd_t * vcd)
{
	return avr_vcd_start_with_comment(vcd, NULL);
}

int
avr_vcd_start_with_comment(
	   avr_vcd_t * vcd,
	   const char *comment)
{
	vcd->start = vcd->avr->cycle;
	avr_vcd_fifo_reset(&vcd->log);

	if (vcd->input) {
		/*
		 * nothing to do here, the first cycle timer will take care
		 * if it.
		 */
		return 0;
	}
	if (vcd->output)
		avr_vcd_stop(vcd);
	if (!vcd->filename) {
		if (vcd->text)
			avr_vcd_connect_signals(vcd);
		return 0; // Text output.
	}

	avr_vcd_writer_t * w = _avr_vcd_ensure_writer(vcd);
	if (!w)
		return -1;

	w->oldbase = 0;
	w->seen = 0;
	w->header_written = 0;
	w->ring_head = 0;
	w->ring_count = 0;
	memset(w->init_known, 0, sizeof(w->init_known));
	free(w->comment);
	w->comment = comment ? strdup(comment) : NULL;

	w->is_fst = avr_str_ends_with(vcd->filename, ".fst");
	int comp = AVR_CSTREAM_NONE;
	if (!w->is_fst && avr_cstream_comp_from_path(vcd->filename, &comp) < 0)
		return -1;

	vcd->output = fopen(vcd->filename, (w->is_fst || comp != AVR_CSTREAM_NONE) ? "wb" : "w");
	if (vcd->output == NULL) {
		perror(vcd->filename);
		return -1;
	}

	if (!w->is_fst && avr_cwriter_attach(&w->cw, vcd->output, comp, AVR_VCD_OUT_BUF_SIZE) < 0) {
		fclose(vcd->output);
		vcd->output = NULL;
		return -1;
	}

	if (w->ring_cap == 0) {
		if (w->is_fst) {
			if (_avr_vcd_open_fst(vcd, w, 0) < 0) {
				fclose(vcd->output);
				vcd->output = NULL;
				return -1;
			}
		} else {
			_avr_vcd_write_header(vcd, w, comment, 0);
			avr_vcd_flush(vcd);
			if (vcd->period > 0)
				avr_cycle_timer_register(vcd->avr, vcd->period, _avr_vcd_timer, vcd);
		}
	}

	avr_vcd_connect_signals(vcd);
	return 0;
}

int
avr_vcd_stop(
		avr_vcd_t * vcd)
{
	avr_cycle_timer_cancel(vcd->avr, _avr_vcd_timer, vcd);
	avr_cycle_timer_cancel(vcd->avr, _avr_vcd_input_timer, vcd);

	avr_vcd_flush_log(vcd);

	if (vcd->input_line)
		free(vcd->input_line);
	vcd->input_line = NULL;
	if (vcd->input)
		fclose(vcd->input);
	vcd->input = NULL;
	if (vcd->output) {
		if (!vcd->text)
			avr_vcd_disconnect_signals(vcd);
		if (vcd->writer)
			_avr_vcd_writer_finish(vcd, vcd->writer);
		fclose(vcd->output);
	}
	vcd->output = NULL;
	return 0;
}


