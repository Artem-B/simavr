/*
	SPDX-License-Identifier: GPL-3.0-or-later

	simavr_trace_dump.c

	Offline decoder/disassembler for simavr binary instruction traces
	(.simtrace, .simtrace.zst, .simtrace.gz).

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
#include "sim_trace.h"
#include "sim_utils.h"

static void
usage(const char * prog)
{
	fprintf(stderr,
		"Usage: %s [options] <trace.simtrace[.zst|.gz]>\n"
		"  -e, --elf <file>           Load symbols from ELF/AXF firmware\n"
		"  -s, --skip <N>             Skip first N matching records\n"
		"  -n, --limit <N>            Print at most N records\n"
		"  -t, --tail <N>             Print only the last N matching records\n"
		"  --pc-range <min:max>       Filter byte PC range (hex or dec)\n"
		"  --cycle-range <min:max>    Filter cycle range\n"
		"  -h, --help                 Show this help\n",
		prog);
}

static int
need_arg(int argc, char ** argv, int * idx)
{
	if (*idx + 1 >= argc) {
		fprintf(stderr, "Missing argument for %s\n", argv[*idx]);
		usage(argv[0]);
		return -1;
	}
	(*idx)++;
	return 0;
}

int
main(int argc, char ** argv)
{
	avr_trace_decode_opts_t opts;
	memset(&opts, 0, sizeof(opts));
	const char * path = NULL;

	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
			usage(argv[0]);
			return 0;
		} else if (!strcmp(argv[i], "-e") || !strcmp(argv[i], "--elf")) {
			if (need_arg(argc, argv, &i) < 0)
				return 1;
			opts.elf_path = argv[i];
		} else if (!strcmp(argv[i], "-s") || !strcmp(argv[i], "--skip")) {
			if (need_arg(argc, argv, &i) < 0 || avr_parse_u64(argv[i], &opts.skip) < 0) {
				fprintf(stderr, "Invalid --skip value\n");
				return 1;
			}
		} else if (!strcmp(argv[i], "-n") || !strcmp(argv[i], "--limit")) {
			if (need_arg(argc, argv, &i) < 0 || avr_parse_u64(argv[i], &opts.limit) < 0) {
				fprintf(stderr, "Invalid --limit value\n");
				return 1;
			}
		} else if (!strcmp(argv[i], "-t") || !strcmp(argv[i], "--tail")) {
			if (need_arg(argc, argv, &i) < 0 || avr_parse_u64(argv[i], &opts.tail) < 0) {
				fprintf(stderr, "Invalid --tail value\n");
				return 1;
			}
		} else if (!strcmp(argv[i], "--pc-range")) {
			uint64_t lo = 0, hi = UINT32_MAX;
			if (need_arg(argc, argv, &i) < 0 ||
				avr_parse_range_u64(argv[i], &lo, &hi, UINT32_MAX) < 0) {
				fprintf(stderr, "Invalid --pc-range value (expected min:max)\n");
				return 1;
			}
			opts.pc_min = (uint32_t)lo;
			opts.pc_max = (uint32_t)hi;
			opts.has_pc_filter = 1;
		} else if (!strcmp(argv[i], "--cycle-range")) {
			if (need_arg(argc, argv, &i) < 0 ||
				avr_parse_range_u64(argv[i], &opts.cycle_min, &opts.cycle_max, UINT64_MAX) < 0) {
				fprintf(stderr, "Invalid --cycle-range value (expected min:max)\n");
				return 1;
			}
			opts.has_cycle_filter = 1;
		} else if (argv[i][0] != '-') {
			path = argv[i];
		} else {
			fprintf(stderr, "Unknown option: %s\n", argv[i]);
			usage(argv[0]);
			return 1;
		}
	}

	if (!path) {
		usage(argv[0]);
		return 1;
	}

	return avr_trace_decode_file(path, stdout, &opts) == 0 ? 0 : 1;
}
