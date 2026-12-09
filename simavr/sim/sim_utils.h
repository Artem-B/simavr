/*
	sim_utils.h

	Implements a Value Change Dump file outout to generate
	traces & curves and display them in gtkwave.

	Copyright 2008, 2009 Michel Pollet <buserror@gmail.com>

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

#ifndef __SIM_UTILS_H__
#define __SIM_UTILS_H__

#include <stdint.h>


#ifdef __MINGW32__
char *strsep(char **stringp, const char *delim);
#endif

typedef struct argv_t {
	uint32_t size, argc;
	char * line;
	char * argv[];
} argv_t, *argv_p;

/*
 * Allocate a argv_t structure, split 'line' into words (destructively)
 * and fills up argc, and argv fields with pointers to the individual
 * words. The line is stripped of any \r\n as well
 * You can pass an already allocated argv_t for it to be reused (and
 * grown to fit).
 *
 * You are still responsible, as the caller, to (free) the resulting
 * pointer, and the 'line' text, if appropriate, no duplication is made
 */
argv_p
argv_parse(
	argv_p	argv,
	char * line );

/*
 * Parse an unsigned 64-bit integer (decimal or 0x hex), rejecting negative
 * values, overflow, or trailing garbage. Returns 0 on success, -1 on error.
 */
int
avr_parse_u64(
	const char * s,
	uint64_t * out );

/*
 * Parse an inclusive "min:max" range (either side optional, max <= max_val).
 * Rejects invalid numbers or min > max. Returns 0 on success, -1 on error.
 */
int
avr_parse_range_u64(
	const char * s,
	uint64_t * lo,
	uint64_t * hi,
	uint64_t max_val );

#endif /* __SIM_UTILS_H__ */
