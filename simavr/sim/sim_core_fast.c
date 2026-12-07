/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_core_fast.c

	Optional portable pre-decoded direct-threaded AVR core for simavr.
	Enabled via SIMAVR_CORE=threaded (or SIMAVR_CORE=sljit as interpreter
	fallback) when CONFIG_SIMAVR_TRACE is disabled.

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

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_core.h"
#include "sim_gdb.h"
#include "avr_flash.h"
#include "avr_watchdog.h"

#if defined(SIMAVR_CORE_THREADED) && !CONFIG_SIMAVR_TRACE && defined(__GNUC__)

/* Slow-path helpers defined in sim_core.c */
extern void _avr_set_io_slow(avr_t * avr, uint16_t r, uint8_t v);
extern uint8_t _avr_get_ram_slow(avr_t * avr, uint16_t addr);
extern void _avr_set_ram_slow(avr_t * avr, uint16_t addr, uint8_t v);
extern void _avr_invalid_opcode(avr_t * avr);
extern avr_flashaddr_t _avr_pop_addr(avr_t * avr);
extern void crash(avr_t * avr);

static inline uint16_t
_avr_flash_read16le(avr_t * avr, avr_flashaddr_t addr)
{
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	uint16_t v;
	memcpy(&v, &avr->flash[addr], sizeof(v));
	return v;
#else
	return (uint16_t)(avr->flash[addr] | (avr->flash[addr + 1] << 8));
#endif
}

static inline avr_flashaddr_t
_avr_flash_wrap(avr_t * avr, avr_flashaddr_t pc)
{
	if (likely(((avr->flashend + 1) & avr->flashend) == 0))
		return pc & avr->flashend;
	return pc % (avr->flashend + 1);
}

static inline int
_avr_is_instruction_32_bits(avr_t * avr, avr_flashaddr_t pc)
{
	uint16_t o = _avr_flash_read16le(avr, pc) & 0xfe0f;
	return	o == 0x9200 || // STS
			o == 0x9000 || // LDS
			o == 0x940c || // JMP
			o == 0x940d || // JMP
			o == 0x940e || // CALL
			o == 0x940f;   // CALL
}

static inline void
_avr_push8_slow(avr_t * avr, uint8_t v)
{
	uint16_t sp = _avr_sp_get(avr);
	_avr_set_ram_slow(avr, sp, v);
	_avr_sp_set(avr, sp - 1);
}

static inline uint8_t
_avr_pop8_slow(avr_t * avr)
{
	uint16_t sp = _avr_sp_get(avr) + 1;
	uint8_t res = _avr_get_ram_slow(avr, sp);
	_avr_sp_set(avr, sp);
	return res;
}

static inline void
_avr_flags_zns(struct avr_t * avr, uint8_t res)
{
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = (res >> 7) & 1;
	avr->sreg[S_S] = avr->sreg[S_N] ^ avr->sreg[S_V];
}

static inline void
_avr_flags_zns16(struct avr_t * avr, uint16_t res)
{
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = (res >> 15) & 1;
	avr->sreg[S_S] = avr->sreg[S_N] ^ avr->sreg[S_V];
}

static inline void
_avr_flags_add_zns(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	uint8_t x = rd ^ rr;
	uint8_t h = ((x ^ res) >> 4) & 1;
	uint8_t c = (((rd & rr) | (x & ~res)) >> 7) & 1;
	uint8_t v = ((~x & (rd ^ res)) >> 7) & 1;
	uint8_t n = res >> 7;
	avr->sreg[S_C] = c;
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
	avr->sreg[S_H] = h;
}

static inline void
_avr_flags_sub_zns(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	uint8_t x = rd ^ rr;
	uint8_t h = ((x ^ res) >> 4) & 1;
	uint8_t c = (((~rd & rr) | (~x & res)) >> 7) & 1;
	uint8_t v = ((x & (rd ^ res)) >> 7) & 1;
	uint8_t n = res >> 7;
	avr->sreg[S_C] = c;
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
	avr->sreg[S_H] = h;
}

static inline void
_avr_flags_sub_Rzns(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	uint8_t x = rd ^ rr;
	uint8_t h = ((x ^ res) >> 4) & 1;
	uint8_t c = (((~rd & rr) | (~x & res)) >> 7) & 1;
	uint8_t v = ((x & (rd ^ res)) >> 7) & 1;
	uint8_t n = res >> 7;
	avr->sreg[S_C] = c;
	if (res)
		avr->sreg[S_Z] = 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
	avr->sreg[S_H] = h;
}

static inline void
_avr_flags_zcvs(struct avr_t * avr, uint8_t res, uint8_t vr)
{
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_C] = vr & 1;
	avr->sreg[S_V] = avr->sreg[S_N] ^ avr->sreg[S_C];
	avr->sreg[S_S] = avr->sreg[S_N] ^ avr->sreg[S_V];
}

static inline void
_avr_flags_zcnvs(struct avr_t * avr, uint8_t res, uint8_t vr)
{
	uint8_t c = vr & 1;
	uint8_t n = res >> 7;
	uint8_t v = n ^ c;
	avr->sreg[S_C] = c;
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
}

static inline void
_avr_flags_znv0s(struct avr_t * avr, uint8_t res)
{
	uint8_t n = res >> 7;
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = 0;
	avr->sreg[S_S] = n;
}

void
avr_core_invalidate_decode_cache(avr_t * avr)
{
	if (avr->decode_cache) {
		free(avr->decode_cache);
		avr->decode_cache = NULL;
	}
}

enum {
	OP_NOP = 0,
	OP_CPC,
	OP_ADD,
	OP_SBC,
	OP_MOVW,
	OP_MULS,
	OP_MULSU_FMUL,
	OP_SUB,
	OP_CPSE,
	OP_CP,
	OP_ADC,
	OP_AND,
	OP_TST,
	OP_EOR,
	OP_CLR,
	OP_OR,
	OP_MOV,
	OP_CPI,
	OP_SBCI,
	OP_SUBI,
	OP_ORI,
	OP_ANDI,
	OP_LDD_Z,
	OP_STD_Z,
	OP_LDD_Y,
	OP_STD_Y,
	OP_SREG_BIT,
	OP_SEI_CLI,
	OP_SLEEP,
	OP_BREAK,
	OP_WDR,
	OP_SPM,
	OP_IJMP_ICALL,
	OP_RET,
	OP_RETI,
	OP_LPM,
	OP_ELPM,
	OP_LDS,
	OP_STS,
	OP_LD_PLAIN,
	OP_LD_POSTINC,
	OP_LD_PREDEC,
	OP_ST_PLAIN,
	OP_ST_POSTINC,
	OP_ST_PREDEC,
	OP_POP,
	OP_PUSH,
	OP_COM,
	OP_NEG,
	OP_SWAP,
	OP_INC,
	OP_ASR,
	OP_LSR,
	OP_ROR,
	OP_DEC,
	OP_JMP,
	OP_CALL,
	OP_ADIW,
	OP_SBIW,
	OP_CBI,
	OP_SBIC,
	OP_SBI,
	OP_SBIS,
	OP_MUL,
	OP_IN,
	OP_OUT,
	OP_RJMP,
	OP_RCALL,
	OP_LDI,
	OP_OVERFLOW,
	OP_BRBS,
	OP_BRBC,
	OP_BLD,
	OP_BST,
	OP_SBRC,
	OP_SBRS,
	OP_SBRC_RJMP,
	OP_SBRS_RJMP,
	OP_SBIC_RJMP,
	OP_SBIS_RJMP,
	OP_CPI_BRNE,
	OP_CPI_BREQ,
	OP_CPI_BRCS,
	OP_CPI_BRCC,
	OP_SUBI_BRNE,
	OP_SUBI_BREQ,
	OP_DEC_BRNE,
	OP_DEC_BREQ,
	OP_SBIW_BRNE,
	OP_SBIW_BREQ,
	OP_ADD_ADC,
	OP_SUBI_SBCI,
	OP_LDI_EOR,
	OP_LSR_ROR,
	OP_PUSH_PAIR,
	OP_POP_PAIR,
	OP_TST_BREQ,
	OP_TST_BRNE,
	OP_CP_BRNE,
	OP_CP_BREQ,
	OP_CP_BRCS,
	OP_CP_BRCC,
	OP_ANDI_BREQ,
	OP_ANDI_BRNE,
	OP_LDI_LDI,
	OP_SUB_SBC,
	OP_CP_CPC,
	OP_INVALID,
	OP_OOB,
};

typedef struct avr_decoded_insn_t {
	const void * handler;
	uint8_t      d;
	uint8_t      r;
	int16_t      imm;
	uint32_t     imm32;
} avr_decoded_insn_t;

static __attribute__((noinline)) avr_decoded_insn_t *
_avr_build_decode_cache(avr_t * avr, const void * const * op_table)
{
	uint32_t flash_words = (avr->flashend + 1) >> 1;
	avr_decoded_insn_t * cache = calloc(flash_words + 4, sizeof(*cache));
	if (!cache)
		return NULL;

	for (uint32_t w = 0; w < flash_words; w++) {
		avr_flashaddr_t pc = w << 1;
		avr_flashaddr_t new_pc = pc + 2;
		uint32_t opcode = _avr_flash_read16le(avr, pc);
		avr_decoded_insn_t * insn = &cache[w];
		int op_id = OP_INVALID;

		switch (opcode & 0xf000) {
			case 0x0000:
				switch (opcode) {
					case 0x0000:
						op_id = OP_NOP;
						break;
					default:
						switch (opcode & 0xfc00) {
							case 0x0400:
								insn->d = (opcode >> 4) & 0x1f;
								insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
								op_id = OP_CPC;
								break;
							case 0x0c00:
								insn->d = (opcode >> 4) & 0x1f;
								insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
								op_id = OP_ADD;
								break;
							case 0x0800:
								insn->d = (opcode >> 4) & 0x1f;
								insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
								op_id = OP_SBC;
								break;
							default:
								switch (opcode & 0xff00) {
									case 0x0100:
										insn->d = ((opcode >> 4) & 0xf) << 1;
										insn->r = (opcode & 0xf) << 1;
										op_id = OP_MOVW;
										break;
									case 0x0200:
										insn->d = 16 + ((opcode >> 4) & 0xf);
										insn->r = 16 + (opcode & 0xf);
										op_id = OP_MULS;
										break;
									case 0x0300:
										insn->d = 16 + ((opcode >> 4) & 0x7);
										insn->r = 16 + (opcode & 0x7);
										insn->imm = opcode & 0x88;
										op_id = OP_MULSU_FMUL;
										break;
									default:
										op_id = OP_INVALID;
										break;
								}
						}
				}
				break;

			case 0x1000:
				insn->d = (opcode >> 4) & 0x1f;
				insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
				switch (opcode & 0xfc00) {
					case 0x1000:
						insn->imm = _avr_is_instruction_32_bits(avr, new_pc) ? 3 : 2;
						op_id = OP_CPSE;
						break;
					case 0x1400: op_id = OP_CP; break;
					case 0x1800: op_id = OP_SUB; break;
					case 0x1c00: op_id = OP_ADC; break;
				}
				break;

			case 0x2000:
				insn->d = (opcode >> 4) & 0x1f;
				insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
				switch (opcode & 0xfc00) {
					case 0x2000: op_id = (insn->d == insn->r) ? OP_TST : OP_AND; break;
					case 0x2400: op_id = (insn->d == insn->r) ? OP_CLR : OP_EOR; break;
					case 0x2800: op_id = OP_OR; break;
					case 0x2c00: op_id = OP_MOV; break;
				}
				break;

			case 0x3000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_CPI;
				break;
			case 0x4000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_SBCI;
				break;
			case 0x5000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_SUBI;
				break;
			case 0x6000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_ORI;
				break;
			case 0x7000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_ANDI;
				break;

			case 0xa000:
			case 0x8000:
				insn->d = (opcode >> 4) & 0x1f;
				insn->r = ((opcode & 0x2000) >> 8) | ((opcode & 0x0c00) >> 7) | (opcode & 0x7);
				if (opcode & 0x0008)
					op_id = (opcode & 0x0200) ? OP_STD_Y : OP_LDD_Y;
				else
					op_id = (opcode & 0x0200) ? OP_STD_Z : OP_LDD_Z;
				break;

			case 0x9000:
				if ((opcode & 0xff0f) == 0x9408) {
					uint8_t b = (opcode >> 4) & 7;
					insn->d = b;
					insn->r = (opcode & 0x0080) == 0;
					op_id = (b == S_I) ? OP_SEI_CLI : OP_SREG_BIT;
				} else switch (opcode) {
					case 0x9588: op_id = OP_SLEEP; break;
					case 0x9598: op_id = OP_BREAK; break;
					case 0x95a8: op_id = OP_WDR; break;
					case 0x95e8: op_id = OP_SPM; break;
					case 0x9409:
					case 0x9419:
					case 0x9509:
					case 0x9519:
						insn->d = (opcode & 0x10) != 0;
						insn->r = (opcode & 0x100) != 0;
						op_id = OP_IJMP_ICALL;
						break;
					case 0x9508: op_id = OP_RET; break;
					case 0x9518: op_id = OP_RETI; break;
					case 0x95c8:
						insn->d = 0;
						insn->r = 0;
						op_id = OP_LPM;
						break;
					case 0x95d8:
						insn->d = 0;
						insn->r = 0;
						op_id = OP_ELPM;
						break;
					default:
						switch (opcode & 0xfe0f) {
							case 0x9000:
								insn->d = (opcode >> 4) & 0x1f;
								insn->imm32 = _avr_flash_read16le(avr, new_pc);
								op_id = OP_LDS;
								break;
							case 0x9200:
								insn->d = (opcode >> 4) & 0x1f;
								insn->imm32 = _avr_flash_read16le(avr, new_pc);
								op_id = OP_STS;
								break;
							case 0x9004:
							case 0x9005:
								insn->d = (opcode >> 4) & 0x1f;
								insn->r = opcode & 1;
								op_id = OP_LPM;
								break;
							case 0x9006:
							case 0x9007:
								insn->d = (opcode >> 4) & 0x1f;
								insn->r = opcode & 1;
								op_id = OP_ELPM;
								break;
							case 0x900c: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_LD_PLAIN; break;
							case 0x900d: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_LD_POSTINC; break;
							case 0x900e: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_LD_PREDEC; break;
							case 0x920c: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_ST_PLAIN; break;
							case 0x920d: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_ST_POSTINC; break;
							case 0x920e: insn->d = (opcode >> 4) & 0x1f; insn->r = R_XL; op_id = OP_ST_PREDEC; break;
							case 0x9009: insn->d = (opcode >> 4) & 0x1f; insn->r = R_YL; op_id = OP_LD_POSTINC; break;
							case 0x900a: insn->d = (opcode >> 4) & 0x1f; insn->r = R_YL; op_id = OP_LD_PREDEC; break;
							case 0x9209: insn->d = (opcode >> 4) & 0x1f; insn->r = R_YL; op_id = OP_ST_POSTINC; break;
							case 0x920a: insn->d = (opcode >> 4) & 0x1f; insn->r = R_YL; op_id = OP_ST_PREDEC; break;
							case 0x9001: insn->d = (opcode >> 4) & 0x1f; insn->r = R_ZL; op_id = OP_LD_POSTINC; break;
							case 0x9002: insn->d = (opcode >> 4) & 0x1f; insn->r = R_ZL; op_id = OP_LD_PREDEC; break;
							case 0x9201: insn->d = (opcode >> 4) & 0x1f; insn->r = R_ZL; op_id = OP_ST_POSTINC; break;
							case 0x9202: insn->d = (opcode >> 4) & 0x1f; insn->r = R_ZL; op_id = OP_ST_PREDEC; break;
							case 0x900f: insn->d = (opcode >> 4) & 0x1f; op_id = OP_POP; break;
							case 0x920f: insn->d = (opcode >> 4) & 0x1f; op_id = OP_PUSH; break;
							case 0x9400: insn->d = (opcode >> 4) & 0x1f; op_id = OP_COM; break;
							case 0x9401: insn->d = (opcode >> 4) & 0x1f; op_id = OP_NEG; break;
							case 0x9402: insn->d = (opcode >> 4) & 0x1f; op_id = OP_SWAP; break;
							case 0x9403: insn->d = (opcode >> 4) & 0x1f; op_id = OP_INC; break;
							case 0x9405: insn->d = (opcode >> 4) & 0x1f; op_id = OP_ASR; break;
							case 0x9406: insn->d = (opcode >> 4) & 0x1f; op_id = OP_LSR; break;
							case 0x9407: insn->d = (opcode >> 4) & 0x1f; op_id = OP_ROR; break;
							case 0x940a: insn->d = (opcode >> 4) & 0x1f; op_id = OP_DEC; break;
							case 0x940c:
							case 0x940d: {
								avr_flashaddr_t a = ((opcode & 0x01f0) >> 3) | (opcode & 1);
								uint16_t x = _avr_flash_read16le(avr, new_pc);
								uint32_t target = (a << 16) | x;
								insn->imm32 = target < flash_words ? target : flash_words;
								op_id = OP_JMP;
							}	break;
							case 0x940e:
							case 0x940f: {
								avr_flashaddr_t a = ((opcode & 0x01f0) >> 3) | (opcode & 1);
								uint16_t x = _avr_flash_read16le(avr, new_pc);
								uint32_t target = (a << 16) | x;
								insn->imm32 = target < flash_words ? target : flash_words;
								op_id = OP_CALL;
							}	break;
							default:
								switch (opcode & 0xff00) {
									case 0x9600:
										insn->d = 24 + ((opcode >> 3) & 0x6);
										insn->r = ((opcode & 0x00c0) >> 2) | (opcode & 0xf);
										op_id = OP_ADIW;
										break;
									case 0x9700:
										insn->d = 24 + ((opcode >> 3) & 0x6);
										insn->r = ((opcode & 0x00c0) >> 2) | (opcode & 0xf);
										op_id = OP_SBIW;
										break;
									case 0x9800:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = opcode & 0x7;
										op_id = OP_CBI;
										break;
									case 0x9900:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = _avr_is_instruction_32_bits(avr, new_pc) ? 3 : 2;
										op_id = OP_SBIC;
										break;
									case 0x9a00:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = opcode & 0x7;
										op_id = OP_SBI;
										break;
									case 0x9b00:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = _avr_is_instruction_32_bits(avr, new_pc) ? 3 : 2;
										op_id = OP_SBIS;
										break;
									default:
										if ((opcode & 0xfc00) == 0x9c00) {
											insn->d = (opcode >> 4) & 0x1f;
											insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
											op_id = OP_MUL;
										} else {
											op_id = OP_INVALID;
										}
										break;
								}
						}
				}
				break;

			case 0xb000:
				insn->d = (opcode >> 4) & 0x1f;
				insn->r = ((((opcode >> 9) & 3) << 4) | (opcode & 0xf)) + 32;
				op_id = (opcode & 0x0800) ? OP_OUT : OP_IN;
				break;

			case 0xc000: {
				int16_t o = ((int16_t)((opcode << 4) & 0xffff)) >> 3;
				avr_flashaddr_t target_pc = _avr_flash_wrap(avr, new_pc + o);
				insn->imm32 = (target_pc >> 1) < flash_words ? (target_pc >> 1) : flash_words;
				op_id = OP_RJMP;
			}	break;

			case 0xd000: {
				int16_t o = ((int16_t)((opcode << 4) & 0xffff)) >> 3;
				avr_flashaddr_t target_pc = _avr_flash_wrap(avr, new_pc + o);
				insn->imm32 = (target_pc >> 1) < flash_words ? (target_pc >> 1) : flash_words;
				op_id = OP_RCALL;
			}	break;

			case 0xe000:
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = OP_LDI;
				break;

			case 0xf000:
				switch (opcode & 0xfe00) {
					case 0xf100:
						op_id = (opcode == AVR_OVERFLOW_OPCODE) ? OP_OVERFLOW : OP_NOP;
						break;
					case 0xf000:
					case 0xf200:
					case 0xf400:
					case 0xf600: {
						int16_t o = ((int16_t)(opcode << 6)) >> 9;
						uint32_t target_pc = new_pc + o * 2;
						insn->d = opcode & 7;
						insn->imm32 = (target_pc < avr->flashend) ? (target_pc >> 1) : flash_words;
						op_id = ((opcode & 0x0400) == 0) ? OP_BRBS : OP_BRBC;
					}	break;
					case 0xf800:
					case 0xf900:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = 1 << (opcode & 7);
						op_id = OP_BLD;
						break;
					case 0xfa00:
					case 0xfb00:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = opcode & 7;
						op_id = OP_BST;
						break;
					case 0xfc00:
					case 0xfe00:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = 1 << (opcode & 7);
						insn->imm = _avr_is_instruction_32_bits(avr, new_pc) ? 3 : 2;
						op_id = (opcode & 0x0200) ? OP_SBRS : OP_SBRC;
						break;
					default:
						op_id = OP_INVALID;
						break;
				}
				break;
		}
		insn->handler = op_table[op_id];
	}

	for (uint32_t i = 0; i < 4; i++)
		cache[flash_words + i].handler = op_table[OP_OOB];

	/*
	 * Second pass: fuse common adjacent 16-bit instruction pairs into
	 * macro-ops in cache[w] while leaving cache[w + 1] untouched so any
	 * branch/jump/skip targeting w + 1 still executes standalone.
	 */
	for (uint32_t w = 0; w + 1 < flash_words; w++) {
		avr_decoded_insn_t * a = &cache[w];
		const avr_decoded_insn_t * b = &cache[w + 1];
		const void * ha = a->handler;
		const void * hb = b->handler;

		if (ha == op_table[OP_SBRC] && hb == op_table[OP_RJMP]) {
			a->imm32 = b->imm32;
			a->handler = op_table[OP_SBRC_RJMP];
		} else if (ha == op_table[OP_SBRS] && hb == op_table[OP_RJMP]) {
			a->imm32 = b->imm32;
			a->handler = op_table[OP_SBRS_RJMP];
		} else if (ha == op_table[OP_SBIC] && hb == op_table[OP_RJMP]) {
			a->imm32 = b->imm32;
			a->handler = op_table[OP_SBIC_RJMP];
		} else if (ha == op_table[OP_SBIS] && hb == op_table[OP_RJMP]) {
			a->imm32 = b->imm32;
			a->handler = op_table[OP_SBIS_RJMP];
		} else if (ha == op_table[OP_CPI]) {
			if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CPI_BRNE];
			} else if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CPI_BREQ];
			} else if (hb == op_table[OP_BRBS] && b->d == S_C) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CPI_BRCS];
			} else if (hb == op_table[OP_BRBC] && b->d == S_C) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CPI_BRCC];
			}
		} else if (ha == op_table[OP_SUBI]) {
			if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_SUBI_BRNE];
			} else if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_SUBI_BREQ];
			} else if (hb == op_table[OP_SBCI]) {
				a->imm = (int16_t)(b->d | ((uint16_t)b->r << 8));
				a->handler = op_table[OP_SUBI_SBCI];
			}
		} else if (ha == op_table[OP_DEC]) {
			if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_DEC_BRNE];
			} else if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_DEC_BREQ];
			}
		} else if (ha == op_table[OP_SBIW]) {
			if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_SBIW_BRNE];
			} else if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_SBIW_BREQ];
			}
		} else if (ha == op_table[OP_ADD] && hb == op_table[OP_ADC]) {
			a->imm = (int16_t)(b->d | ((uint16_t)b->r << 8));
			a->handler = op_table[OP_ADD_ADC];
		} else if (ha == op_table[OP_LDI] && hb == op_table[OP_EOR] &&
				   b->r == a->d && b->d != a->d) {
			a->imm = (int16_t)b->d;
			a->handler = op_table[OP_LDI_EOR];
		} else if (ha == op_table[OP_LSR] && hb == op_table[OP_ROR]) {
			a->r = b->d;
			a->handler = op_table[OP_LSR_ROR];
		} else if (ha == op_table[OP_PUSH] && hb == op_table[OP_PUSH]) {
			a->r = b->d;
			a->handler = op_table[OP_PUSH_PAIR];
		} else if (ha == op_table[OP_POP] && hb == op_table[OP_POP]) {
			a->r = b->d;
			a->handler = op_table[OP_POP_PAIR];
		} else if (ha == op_table[OP_TST]) {
			if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_TST_BREQ];
			} else if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_TST_BRNE];
			}
		} else if (ha == op_table[OP_CP]) {
			if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CP_BRNE];
			} else if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CP_BREQ];
			} else if (hb == op_table[OP_BRBS] && b->d == S_C) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CP_BRCS];
			} else if (hb == op_table[OP_BRBC] && b->d == S_C) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_CP_BRCC];
			} else if (hb == op_table[OP_CPC]) {
				a->imm = (int16_t)(b->d | ((uint16_t)b->r << 8));
				a->handler = op_table[OP_CP_CPC];
			}
		} else if (ha == op_table[OP_ANDI]) {
			if (hb == op_table[OP_BRBS] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_ANDI_BREQ];
			} else if (hb == op_table[OP_BRBC] && b->d == S_Z) {
				a->imm32 = b->imm32;
				a->handler = op_table[OP_ANDI_BRNE];
			}
		} else if (ha == op_table[OP_LDI] && hb == op_table[OP_LDI]) {
			a->imm = (int16_t)(b->d | ((uint16_t)b->r << 8));
			a->handler = op_table[OP_LDI_LDI];
		} else if (ha == op_table[OP_SUB] && hb == op_table[OP_SBC]) {
			a->imm = (int16_t)(b->d | ((uint16_t)b->r << 8));
			a->handler = op_table[OP_SUB_SBC];
		}
	}

	avr->decode_cache = cache;
	return cache;
}

avr_flashaddr_t
avr_run_one(avr_t * avr)
{
	static const void * const op_table[] = {
		[OP_NOP]        = &&op_nop,
		[OP_CPC]        = &&op_cpc,
		[OP_ADD]        = &&op_add,
		[OP_SBC]        = &&op_sbc,
		[OP_MOVW]       = &&op_movw,
		[OP_MULS]       = &&op_muls,
		[OP_MULSU_FMUL] = &&op_mulsu_fmul,
		[OP_SUB]        = &&op_sub,
		[OP_CPSE]       = &&op_cpse,
		[OP_CP]         = &&op_cp,
		[OP_ADC]        = &&op_adc,
		[OP_AND]        = &&op_and,
		[OP_TST]        = &&op_tst,
		[OP_EOR]        = &&op_eor,
		[OP_CLR]        = &&op_clr,
		[OP_OR]         = &&op_or,
		[OP_MOV]        = &&op_mov,
		[OP_CPI]        = &&op_cpi,
		[OP_SBCI]       = &&op_sbci,
		[OP_SUBI]       = &&op_subi,
		[OP_ORI]        = &&op_ori,
		[OP_ANDI]       = &&op_andi,
		[OP_LDD_Z]      = &&op_ldd_z,
		[OP_STD_Z]      = &&op_std_z,
		[OP_LDD_Y]      = &&op_ldd_y,
		[OP_STD_Y]      = &&op_std_y,
		[OP_SREG_BIT]   = &&op_sreg_bit,
		[OP_SEI_CLI]    = &&op_sei_cli,
		[OP_SLEEP]      = &&op_sleep,
		[OP_BREAK]      = &&op_break,
		[OP_WDR]        = &&op_wdr,
		[OP_SPM]        = &&op_spm,
		[OP_IJMP_ICALL] = &&op_ijmp_icall,
		[OP_RET]        = &&op_ret,
		[OP_RETI]       = &&op_reti,
		[OP_LPM]        = &&op_lpm,
		[OP_ELPM]       = &&op_elpm,
		[OP_LDS]        = &&op_lds,
		[OP_STS]        = &&op_sts,
		[OP_LD_PLAIN]   = &&op_ld_plain,
		[OP_LD_POSTINC] = &&op_ld_postinc,
		[OP_LD_PREDEC]  = &&op_ld_predec,
		[OP_ST_PLAIN]   = &&op_st_plain,
		[OP_ST_POSTINC] = &&op_st_postinc,
		[OP_ST_PREDEC]  = &&op_st_predec,
		[OP_POP]        = &&op_pop,
		[OP_PUSH]       = &&op_push,
		[OP_COM]        = &&op_com,
		[OP_NEG]        = &&op_neg,
		[OP_SWAP]       = &&op_swap,
		[OP_INC]        = &&op_inc,
		[OP_ASR]        = &&op_asr,
		[OP_LSR]        = &&op_lsr,
		[OP_ROR]        = &&op_ror,
		[OP_DEC]        = &&op_dec,
		[OP_JMP]        = &&op_jmp,
		[OP_CALL]       = &&op_call,
		[OP_ADIW]       = &&op_adiw,
		[OP_SBIW]       = &&op_sbiw,
		[OP_CBI]        = &&op_cbi,
		[OP_SBIC]       = &&op_sbic,
		[OP_SBI]        = &&op_sbi,
		[OP_SBIS]       = &&op_sbis,
		[OP_MUL]        = &&op_mul,
		[OP_IN]         = &&op_in,
		[OP_OUT]        = &&op_out,
		[OP_RJMP]       = &&op_rjmp,
		[OP_RCALL]      = &&op_rcall,
		[OP_LDI]        = &&op_ldi,
		[OP_OVERFLOW]   = &&op_overflow,
		[OP_BRBS]       = &&op_brbs,
		[OP_BRBC]       = &&op_brbc,
		[OP_BLD]        = &&op_bld,
		[OP_BST]        = &&op_bst,
		[OP_SBRC]       = &&op_sbrc,
		[OP_SBRS]       = &&op_sbrs,
		[OP_SBRC_RJMP]  = &&op_sbrc_rjmp,
		[OP_SBRS_RJMP]  = &&op_sbrs_rjmp,
		[OP_SBIC_RJMP]  = &&op_sbic_rjmp,
		[OP_SBIS_RJMP]  = &&op_sbis_rjmp,
		[OP_CPI_BRNE]   = &&op_cpi_brne,
		[OP_CPI_BREQ]   = &&op_cpi_breq,
		[OP_CPI_BRCS]   = &&op_cpi_brcs,
		[OP_CPI_BRCC]   = &&op_cpi_brcc,
		[OP_SUBI_BRNE]  = &&op_subi_brne,
		[OP_SUBI_BREQ]  = &&op_subi_breq,
		[OP_DEC_BRNE]   = &&op_dec_brne,
		[OP_DEC_BREQ]   = &&op_dec_breq,
		[OP_SBIW_BRNE]  = &&op_sbiw_brne,
		[OP_SBIW_BREQ]  = &&op_sbiw_breq,
		[OP_ADD_ADC]    = &&op_add_adc,
		[OP_SUBI_SBCI]  = &&op_subi_sbci,
		[OP_LDI_EOR]    = &&op_ldi_eor,
		[OP_LSR_ROR]    = &&op_lsr_ror,
		[OP_PUSH_PAIR]  = &&op_push_pair,
		[OP_POP_PAIR]   = &&op_pop_pair,
		[OP_TST_BREQ]   = &&op_tst_breq,
		[OP_TST_BRNE]   = &&op_tst_brne,
		[OP_CP_BRNE]    = &&op_cp_brne,
		[OP_CP_BREQ]    = &&op_cp_breq,
		[OP_CP_BRCS]    = &&op_cp_brcs,
		[OP_CP_BRCC]    = &&op_cp_brcc,
		[OP_ANDI_BREQ]  = &&op_andi_breq,
		[OP_ANDI_BRNE]  = &&op_andi_brne,
		[OP_LDI_LDI]    = &&op_ldi_ldi,
		[OP_SUB_SBC]    = &&op_sub_sbc,
		[OP_CP_CPC]     = &&op_cp_cpc,
		[OP_INVALID]    = &&op_invalid,
		[OP_OOB]        = &&op_oob,
	};

	if (unlikely(avr->pc >= avr->flashend)) {
		crash(avr);
		return 0;
	}

	const avr_decoded_insn_t * base = (const avr_decoded_insn_t *)avr->decode_cache;
	if (unlikely(!base)) {
		base = _avr_build_decode_cache(avr, op_table);
		if (unlikely(!base)) {
			crash(avr);
			return 0;
		}
	}

	uint8_t * const data = avr->data;
	uint8_t * const sreg = avr->sreg;
	const uint16_t ioend = avr->ioend;
	const uint16_t ramend = avr->ramend;
	const uint32_t flash_words = (avr->flashend + 1) >> 1;
	const int has_gdb = avr->gdb != NULL;
	const int has_sram_tp = avr->sram_tracepoint_count != 0;
	const avr_io_addr_t sp_io = AVR_DATA_TO_IO(R_SPL);
	const int fast_sp = !has_gdb && !has_sram_tp &&
		!avr->io[sp_io].w.c && !avr->io[sp_io].irq &&
		!avr->io[sp_io + 1].w.c && !avr->io[sp_io + 1].irq;

	avr_cycle_count_t raw_rem = avr->interrupt_state ? 1 : avr->run_cycle_count;
	if (unlikely(raw_rem > (1ULL << 60)))
		raw_rem = (1ULL << 60);
	int64_t rem = (int64_t)raw_rem;
	avr_cycle_count_t end_cycle = avr->cycle + raw_rem;
	const avr_decoded_insn_t * ip = base + (avr->pc >> 1);

#define DISPATCH_PURE(cyc, next_ip) do { \
	rem -= (cyc); \
	if (unlikely(rem <= 0)) { \
		avr->pc = (uint32_t)(ip - base) << 1; \
		avr->cycle = (avr_cycle_count_t)((int64_t)end_cycle - rem); \
		return (uint32_t)((next_ip) - base) << 1; \
	} \
	ip = (next_ip); \
	__asm__ volatile("" : "+r"(ip) : "i"(__LINE__)); \
	goto *ip->handler; \
} while (0)

#define DISPATCH_FUSED(cyc, next_ip, last_ip) do { \
	rem -= (cyc); \
	if (unlikely(rem <= 0)) { \
		avr->pc = (uint32_t)((last_ip) - base) << 1; \
		avr->cycle = (avr_cycle_count_t)((int64_t)end_cycle - rem); \
		return (uint32_t)((next_ip) - base) << 1; \
	} \
	ip = (next_ip); \
	__asm__ volatile("" : "+r"(ip) : "i"(__LINE__)); \
	goto *ip->handler; \
} while (0)

#define SYNC_BEFORE_CALL() do { \
	avr->pc = (uint32_t)(ip - base) << 1; \
	avr->cycle = (avr_cycle_count_t)((int64_t)end_cycle - rem); \
	avr->run_cycle_count = (avr_cycle_count_t)rem; \
} while (0)

#define DISPATCH_AFTER_CALL(cyc, next_ip) do { \
	int64_t _c = (cyc); \
	avr_cycle_count_t _new_cyc = avr->cycle + (avr_cycle_count_t)_c; \
	avr->cycle = _new_cyc; \
	avr_cycle_count_t _raw = avr->run_cycle_count; \
	if (unlikely(_raw > (1ULL << 60))) \
		_raw = (1ULL << 60); \
	int64_t _new_rem = (int64_t)_raw; \
	if (unlikely(avr->state != cpu_Running || \
				 _new_rem <= _c || \
				 avr->interrupt_state != 0 || \
				 !avr->decode_cache)) { \
		return (uint32_t)((next_ip) - base) << 1; \
	} \
	rem = _new_rem - _c; \
	avr->run_cycle_count = (avr_cycle_count_t)rem; \
	end_cycle = _new_cyc + (avr_cycle_count_t)rem; \
	ip = (next_ip); \
	goto *ip->handler; \
} while (0)

	goto *ip->handler;

op_nop:
	DISPATCH_PURE(1, ip + 1);

op_cpc: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr - sreg[S_C];
	_avr_flags_sub_Rzns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_add: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd + vr;
	data[ip->d] = res;
	_avr_flags_add_zns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_sbc: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr - sreg[S_C];
	data[ip->d] = res;
	_avr_flags_sub_Rzns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_movw: {
	uint8_t d = ip->d, r = ip->r;
	data[d] = data[r];
	data[d + 1] = data[r + 1];
	DISPATCH_PURE(1, ip + 1);
}

op_muls: {
	int16_t res = ((int8_t)data[ip->r]) * ((int8_t)data[ip->d]);
	data[0] = (uint8_t)res;
	data[1] = (uint8_t)((uint16_t)res >> 8);
	sreg[S_C] = (res >> 15) & 1;
	sreg[S_Z] = res == 0;
	DISPATCH_PURE(2, ip + 1);
}

op_mulsu_fmul: {
	int16_t res = 0;
	uint8_t c = 0;
	switch (ip->imm) {
		case 0x00:
			res = ((uint8_t)data[ip->r]) * ((int8_t)data[ip->d]);
			c = (res >> 15) & 1;
			break;
		case 0x08:
			res = ((uint8_t)data[ip->r]) * ((uint8_t)data[ip->d]);
			c = (res >> 15) & 1;
			res <<= 1;
			break;
		case 0x80:
			res = ((int8_t)data[ip->r]) * ((int8_t)data[ip->d]);
			c = (res >> 15) & 1;
			res <<= 1;
			break;
		case 0x88:
			res = ((uint8_t)data[ip->r]) * ((int8_t)data[ip->d]);
			c = (res >> 15) & 1;
			res <<= 1;
			break;
	}
	data[0] = (uint8_t)res;
	data[1] = (uint8_t)((uint16_t)res >> 8);
	sreg[S_C] = c;
	sreg[S_Z] = res == 0;
	DISPATCH_PURE(2, ip + 1);
}

op_sub: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	data[ip->d] = res;
	_avr_flags_sub_zns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_cpse:
	if (data[ip->d] == data[ip->r]) {
		int skip = ip->imm;
		DISPATCH_PURE(skip, ip + skip);
	}
	DISPATCH_PURE(1, ip + 1);

op_cp: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	_avr_flags_sub_zns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_adc: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd + vr + sreg[S_C];
	data[ip->d] = res;
	_avr_flags_add_zns(avr, res, vd, vr);
	DISPATCH_PURE(1, ip + 1);
}

op_and: {
	uint8_t res = data[ip->d] & data[ip->r];
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_tst: {
	uint8_t res = data[ip->d];
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_eor: {
	uint8_t res = data[ip->d] ^ data[ip->r];
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_clr:
	data[ip->d] = 0;
	sreg[S_Z] = 1;
	sreg[S_N] = 0;
	sreg[S_V] = 0;
	sreg[S_S] = 0;
	DISPATCH_PURE(1, ip + 1);

op_or: {
	uint8_t res = data[ip->d] | data[ip->r];
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_mov:
	data[ip->d] = data[ip->r];
	DISPATCH_PURE(1, ip + 1);

op_cpi: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	_avr_flags_sub_zns(avr, res, vh, k);
	DISPATCH_PURE(1, ip + 1);
}

op_sbci: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k - sreg[S_C];
	data[ip->d] = res;
	_avr_flags_sub_Rzns(avr, res, vh, k);
	DISPATCH_PURE(1, ip + 1);
}

op_subi: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	data[ip->d] = res;
	_avr_flags_sub_zns(avr, res, vh, k);
	DISPATCH_PURE(1, ip + 1);
}

op_ori: {
	uint8_t res = data[ip->d] | ip->r;
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_andi: {
	uint8_t res = data[ip->d] & ip->r;
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_ldd_z: {
	uint16_t addr = (uint16_t)((data[R_ZL] | (data[R_ZH] << 8)) + ip->r);
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		data[ip->d] = data[addr];
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_std_z: {
	uint16_t addr = (uint16_t)((data[R_ZL] | (data[R_ZH] << 8)) + ip->r);
	uint8_t v = data[ip->d];
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = v;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, v);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_ldd_y: {
	uint16_t addr = (uint16_t)((data[R_YL] | (data[R_YH] << 8)) + ip->r);
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		data[ip->d] = data[addr];
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_std_y: {
	uint16_t addr = (uint16_t)((data[R_YL] | (data[R_YH] << 8)) + ip->r);
	uint8_t v = data[ip->d];
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = v;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, v);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_sreg_bit:
	sreg[ip->d] = ip->r;
	DISPATCH_PURE(1, ip + 1);

op_sei_cli:
	avr_sreg_set(avr, S_I, ip->r);
	if (unlikely(avr->interrupt_state != 0)) {
		avr->pc = (uint32_t)(ip - base) << 1;
		avr->cycle = (avr_cycle_count_t)((int64_t)end_cycle - rem + 1);
		return (uint32_t)((ip + 1) - base) << 1;
	}
	DISPATCH_PURE(1, ip + 1);

op_sleep:
	SYNC_BEFORE_CALL();
	if (!avr_has_pending_interrupts(avr) || !sreg[S_I])
		avr->state = cpu_Sleeping;
	DISPATCH_AFTER_CALL(1, ip + 1);

op_break:
	SYNC_BEFORE_CALL();
	if (avr->gdb) {
		avr->state = cpu_Stopped;
		avr_gdb_handle_break(avr);
	}
	DISPATCH_AFTER_CALL(1, ip + 1);

op_wdr:
	SYNC_BEFORE_CALL();
	if (likely(avr->watchdog_reset_cb))
		avr->watchdog_reset_cb(avr, avr->watchdog_reset_param);
	else
		avr_ioctl(avr, AVR_IOCTL_WATCHDOG_RESET, 0);
	DISPATCH_AFTER_CALL(1, ip + 1);

op_spm: {
	avr_flashaddr_t next_pc = (uint32_t)((ip + 1) - base) << 1;
	SYNC_BEFORE_CALL();
	avr_ioctl(avr, AVR_IOCTL_FLASH_SPM, 0);
	avr->cycle += 1;
	return next_pc;
}

op_ijmp_icall: {
	int e = ip->d;
	int p = ip->r;
	if (e && !avr->eind) {
		SYNC_BEFORE_CALL();
		_avr_invalid_opcode(avr);
	}
	uint32_t z = data[R_ZL] | (data[R_ZH] << 8);
	if (e)
		z |= data[avr->eind] << 16;
	int cyc = 2;
	const avr_decoded_insn_t * target = base + (z < flash_words ? z : flash_words);
	if (p) {
		avr_flashaddr_t ret_pc = (uint32_t)((ip + 1) - base) << 1;
		SYNC_BEFORE_CALL();
		cyc += _avr_push_addr(avr, ret_pc) - 1;
		DISPATCH_AFTER_CALL(cyc, target);
	}
	if (unlikely(e && !avr->eind))
		DISPATCH_AFTER_CALL(cyc, target);
	DISPATCH_PURE(cyc, target);
}

op_ret: {
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = (data[R_SPL] | (data[R_SPH] << 8)) + 1;
		if (likely(sp > ioend && (uint32_t)sp + 1 <= ramend)) {
			uint32_t res = ((uint32_t)data[sp] << 8) | data[sp + 1];
			uint16_t new_sp = sp + 1;
			data[R_SPL] = new_sp;
			data[R_SPH] = new_sp >> 8;
			const avr_decoded_insn_t * target =
				base + (res < flash_words ? res : flash_words);
			DISPATCH_PURE(4, target);
		}
	}
	SYNC_BEFORE_CALL();
	avr_flashaddr_t new_pc = _avr_pop_addr(avr);
	uint32_t tw = new_pc >> 1;
	const avr_decoded_insn_t * target = base + (tw < flash_words ? tw : flash_words);
	DISPATCH_AFTER_CALL(2 + avr->address_size, target);
}

op_reti: {
	SYNC_BEFORE_CALL();
	avr_sreg_set(avr, S_I, 1);
	avr_interrupt_reti(avr);
	avr_flashaddr_t new_pc = _avr_pop_addr(avr);
	uint32_t tw = new_pc >> 1;
	const avr_decoded_insn_t * target = base + (tw < flash_words ? tw : flash_words);
	DISPATCH_AFTER_CALL(2 + avr->address_size, target);
}

op_lpm: {
	uint16_t z = data[R_ZL] | (data[R_ZH] << 8);
	uint8_t v = avr->flash[z];
	if (unlikely(avr->selfprgen_active)) {
		SYNC_BEFORE_CALL();
		avr_ioctl(avr, AVR_IOCTL_FLASH_LPM, &v);
		data[ip->d] = v;
		if (ip->r) {
			z++;
			data[R_ZH] = z >> 8;
			data[R_ZL] = z;
		}
		DISPATCH_AFTER_CALL(3, ip + 1);
	}
	data[ip->d] = v;
	if (ip->r) {
		z++;
		data[R_ZH] = z >> 8;
		data[R_ZL] = z;
	}
	DISPATCH_PURE(3, ip + 1);
}

op_elpm: {
	int slow = avr->selfprgen_active;
	if (unlikely(!avr->rampz)) {
		SYNC_BEFORE_CALL();
		_avr_invalid_opcode(avr);
		slow = 1;
	}
	uint32_t z = data[R_ZL] | (data[R_ZH] << 8) | (data[avr->rampz] << 16);
	uint8_t v = avr->flash[z];
	if (unlikely(avr->selfprgen_active)) {
		if (!slow)
			SYNC_BEFORE_CALL();
		avr_ioctl(avr, AVR_IOCTL_FLASH_LPM, &v);
		slow = 1;
	}
	data[ip->d] = v;
	if (ip->r) {
		z++;
		if (!slow)
			SYNC_BEFORE_CALL();
		if (avr->rampz > 31)
			_avr_set_io_slow(avr, avr->rampz, z >> 16);
		else
			data[avr->rampz] = z >> 16;
		data[R_ZH] = z >> 8;
		data[R_ZL] = z;
		DISPATCH_AFTER_CALL(3, ip + 1);
	}
	if (unlikely(slow))
		DISPATCH_AFTER_CALL(3, ip + 1);
	DISPATCH_PURE(3, ip + 1);
}

op_lds: {
	uint16_t addr = (uint16_t)ip->imm32;
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		data[ip->d] = data[addr];
		DISPATCH_PURE(2, ip + 2);
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, ip + 2);
}

op_sts: {
	uint16_t addr = (uint16_t)ip->imm32;
	uint8_t v = data[ip->d];
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = v;
		DISPATCH_PURE(2, ip + 2);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, v);
	DISPATCH_AFTER_CALL(2, ip + 2);
}

op_ld_plain: {
	uint8_t reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		data[ip->d] = data[addr];
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_ld_postinc: {
	uint8_t reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		uint8_t vd = data[addr];
		uint16_t next = addr + 1;
		data[reg + 1] = next >> 8;
		data[reg] = next;
		data[ip->d] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t vd = _avr_get_ram_slow(avr, addr);
	uint16_t next = addr + 1;
	data[reg + 1] = next >> 8;
	data[reg] = next;
	data[ip->d] = vd;
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_ld_predec: {
	uint8_t reg = ip->r;
	uint16_t addr = ((data[reg + 1] << 8) | data[reg]) - 1;
	if (likely(addr > ioend && addr <= ramend && !has_gdb)) {
		uint8_t vd = data[addr];
		data[reg + 1] = addr >> 8;
		data[reg] = addr;
		data[ip->d] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t vd = _avr_get_ram_slow(avr, addr);
	data[reg + 1] = addr >> 8;
	data[reg] = addr;
	data[ip->d] = vd;
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_st_plain: {
	uint8_t reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	uint8_t vd = data[ip->d];
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_st_postinc: {
	uint8_t reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	uint8_t vd = data[ip->d];
	uint16_t next = addr + 1;
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = vd;
		data[reg + 1] = next >> 8;
		data[reg] = next;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	data[reg + 1] = next >> 8;
	data[reg] = next;
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_st_predec: {
	uint8_t reg = ip->r;
	uint16_t addr = ((data[reg + 1] << 8) | data[reg]) - 1;
	uint8_t vd = data[ip->d];
	if (likely(addr > ioend && addr <= ramend && !has_gdb && !has_sram_tp &&
			   (addr >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))) {
		data[addr] = vd;
		data[reg + 1] = addr >> 8;
		data[reg] = addr;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	data[reg + 1] = addr >> 8;
	data[reg] = addr;
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_pop: {
	if (likely(fast_sp)) {
		uint16_t sp = (data[R_SPL] | (data[R_SPH] << 8)) + 1;
		if (likely(sp > ioend && sp <= ramend)) {
			data[ip->d] = data[sp];
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(2, ip + 1);
		}
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_pop8_slow(avr);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_push: {
	uint8_t vd = data[ip->d];
	if (likely(fast_sp)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(sp > ioend && sp <= ramend &&
				   (sp >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(sp)].irq))) {
			data[sp] = vd;
			sp--;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(2, ip + 1);
		}
	}
	SYNC_BEFORE_CALL();
	_avr_push8_slow(avr, vd);
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_com: {
	uint8_t res = 0xff - data[ip->d];
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	sreg[S_C] = 1;
	DISPATCH_PURE(1, ip + 1);
}

op_neg: {
	uint8_t vd = data[ip->d];
	uint8_t res = 0x00 - vd;
	data[ip->d] = res;
	sreg[S_H] = ((res >> 3) | (vd >> 3)) & 1;
	sreg[S_V] = res == 0x80;
	sreg[S_C] = res != 0;
	_avr_flags_zns(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_swap: {
	uint8_t vd = data[ip->d];
	data[ip->d] = (vd >> 4) | (vd << 4);
	DISPATCH_PURE(1, ip + 1);
}

op_inc: {
	uint8_t res = data[ip->d] + 1;
	data[ip->d] = res;
	sreg[S_V] = res == 0x80;
	_avr_flags_zns(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_asr: {
	uint8_t vd = data[ip->d];
	uint8_t res = (vd >> 1) | (vd & 0x80);
	data[ip->d] = res;
	_avr_flags_zcnvs(avr, res, vd);
	DISPATCH_PURE(1, ip + 1);
}

op_lsr: {
	uint8_t vd = data[ip->d];
	uint8_t res = vd >> 1;
	data[ip->d] = res;
	sreg[S_N] = 0;
	_avr_flags_zcvs(avr, res, vd);
	DISPATCH_PURE(1, ip + 1);
}

op_ror: {
	uint8_t vd = data[ip->d];
	uint8_t res = (sreg[S_C] ? 0x80 : 0) | (vd >> 1);
	data[ip->d] = res;
	_avr_flags_zcnvs(avr, res, vd);
	DISPATCH_PURE(1, ip + 1);
}

op_dec: {
	uint8_t res = data[ip->d] - 1;
	data[ip->d] = res;
	sreg[S_V] = res == 0x7f;
	_avr_flags_zns(avr, res);
	DISPATCH_PURE(1, ip + 1);
}

op_jmp:
	DISPATCH_PURE(3, base + ip->imm32);

op_call: {
	const avr_decoded_insn_t * target = base + ip->imm32;
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(sp > ioend + 1 && sp <= ramend &&
				   (sp >= MAX_IOs + 32 ||
				    (!avr->io[AVR_DATA_TO_IO(sp)].irq &&
				     !avr->io[AVR_DATA_TO_IO(sp - 1)].irq)))) {
			uint16_t ret_word = (uint16_t)((ip + 2) - base);
			data[sp] = (uint8_t)ret_word;
			data[sp - 1] = (uint8_t)(ret_word >> 8);
			sp -= 2;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(4, target);
		}
	}
	avr_flashaddr_t ret_pc = (uint32_t)((ip + 2) - base) << 1;
	SYNC_BEFORE_CALL();
	int pushed = _avr_push_addr(avr, ret_pc);
	DISPATCH_AFTER_CALL(2 + pushed, target);
}

op_adiw: {
	uint8_t p = ip->d, k = ip->r;
	uint16_t vp = data[p] | (data[p + 1] << 8);
	uint16_t res = vp + k;
	data[p + 1] = res >> 8;
	data[p] = res;
	sreg[S_V] = ((~vp & res) >> 15) & 1;
	sreg[S_C] = ((~res & vp) >> 15) & 1;
	_avr_flags_zns16(avr, res);
	DISPATCH_PURE(2, ip + 1);
}

op_sbiw: {
	uint8_t p = ip->d, k = ip->r;
	uint16_t vp = data[p] | (data[p + 1] << 8);
	uint16_t res = vp - k;
	data[p + 1] = res >> 8;
	data[p] = res;
	sreg[S_V] = ((vp & ~res) >> 15) & 1;
	sreg[S_C] = ((res & ~vp) >> 15) & 1;
	_avr_flags_zns16(avr, res);
	DISPATCH_PURE(2, ip + 1);
}

op_cbi: {
	uint8_t io = ip->r;
	uint8_t io_idx = io - 32;
	uint8_t bit = (uint8_t)ip->imm;
	uint8_t mask = ip->d;
	SYNC_BEFORE_CALL();
	if (unlikely(avr->bit_io[io_idx].c &&
				 avr->bit_io[io_idx].c(avr, bit, 0, avr->bit_io[io_idx].param))) {
		/* handled by bit_io callback */
	} else {
		uint8_t res = _avr_get_ram_slow(avr, io) & ~mask;
		_avr_set_io_slow(avr, io, res);
	}
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_sbic: {
	uint8_t io = ip->r;
	uint8_t mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (!(data[io] & mask)) {
			int skip = ip->imm;
			DISPATCH_PURE(skip, ip + skip);
		}
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t res = _avr_get_ram_slow(avr, io) & mask;
	if (!res) {
		int skip = ip->imm;
		DISPATCH_AFTER_CALL(skip, ip + skip);
	}
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_sbi: {
	uint8_t io = ip->r;
	uint8_t io_idx = io - 32;
	uint8_t bit = (uint8_t)ip->imm;
	uint8_t mask = ip->d;
	SYNC_BEFORE_CALL();
	if (unlikely(avr->bit_io[io_idx].c &&
				 avr->bit_io[io_idx].c(avr, bit, 1, avr->bit_io[io_idx].param))) {
		/* handled by bit_io callback */
	} else {
		uint8_t res = _avr_get_ram_slow(avr, io) | mask;
		_avr_set_io_slow(avr, io, res);
	}
	DISPATCH_AFTER_CALL(2, ip + 1);
}

op_sbis: {
	uint8_t io = ip->r;
	uint8_t mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (data[io] & mask) {
			int skip = ip->imm;
			DISPATCH_PURE(skip, ip + skip);
		}
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t res = _avr_get_ram_slow(avr, io) & mask;
	if (res) {
		int skip = ip->imm;
		DISPATCH_AFTER_CALL(skip, ip + skip);
	}
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_mul: {
	uint16_t res = (uint16_t)data[ip->d] * (uint16_t)data[ip->r];
	data[0] = (uint8_t)res;
	data[1] = (uint8_t)(res >> 8);
	sreg[S_Z] = res == 0;
	sreg[S_C] = (res >> 15) & 1;
	DISPATCH_PURE(2, ip + 1);
}

op_in: {
	uint8_t io = ip->r;
	if (likely(io != R_SREG && !avr->io[io - 32].r.c && !has_gdb)) {
		data[ip->d] = data[io];
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[ip->d] = _avr_get_ram_slow(avr, io);
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_out: {
	uint8_t io = ip->r;
	uint8_t v = data[ip->d];
	if (likely(io != R_SREG && !avr->io[io - 32].w.c &&
			   !avr->io[io - 32].irq && !has_sram_tp)) {
		data[io] = v;
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_io_slow(avr, io, v);
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_rjmp:
	DISPATCH_PURE(2, base + ip->imm32);

op_rcall: {
	const avr_decoded_insn_t * target = base + ip->imm32;
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(sp > ioend + 1 && sp <= ramend &&
				   (sp >= MAX_IOs + 32 ||
				    (!avr->io[AVR_DATA_TO_IO(sp)].irq &&
				     !avr->io[AVR_DATA_TO_IO(sp - 1)].irq)))) {
			uint16_t ret_word = (uint16_t)((ip + 1) - base);
			data[sp] = (uint8_t)ret_word;
			data[sp - 1] = (uint8_t)(ret_word >> 8);
			sp -= 2;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(3, target);
		}
	}
	avr_flashaddr_t ret_pc = (uint32_t)((ip + 1) - base) << 1;
	SYNC_BEFORE_CALL();
	int pushed = _avr_push_addr(avr, ret_pc);
	DISPATCH_AFTER_CALL(1 + pushed, target);
}

op_ldi:
	data[ip->d] = ip->r;
	DISPATCH_PURE(1, ip + 1);

op_overflow:
	printf("FLASH overflow, soft reset\n");
	DISPATCH_PURE(1, base);

op_brbs:
	if (sreg[ip->d])
		DISPATCH_PURE(2, base + ip->imm32);
	DISPATCH_PURE(1, ip + 1);

op_brbc:
	if (!sreg[ip->d])
		DISPATCH_PURE(2, base + ip->imm32);
	DISPATCH_PURE(1, ip + 1);

op_bld: {
	uint8_t vd = data[ip->d];
	uint8_t mask = ip->r;
	data[ip->d] = (vd & ~mask) | (sreg[S_T] ? mask : 0);
	DISPATCH_PURE(1, ip + 1);
}

op_bst:
	sreg[S_T] = (data[ip->d] >> ip->r) & 1;
	DISPATCH_PURE(1, ip + 1);

op_sbrc:
	if (!(data[ip->d] & ip->r)) {
		int skip = ip->imm;
		DISPATCH_PURE(skip, ip + skip);
	}
	DISPATCH_PURE(1, ip + 1);

op_sbrs:
	if (data[ip->d] & ip->r) {
		int skip = ip->imm;
		DISPATCH_PURE(skip, ip + skip);
	}
	DISPATCH_PURE(1, ip + 1);

op_sbrc_rjmp:
	if (!(data[ip->d] & ip->r))
		DISPATCH_PURE(2, ip + 2);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (ip->imm32 == (uint32_t)(ip - base)) {
		int64_t iters = (rem - 1) / 3;
		rem -= iters * 3;
		if (rem == 1)
			DISPATCH_PURE(1, ip + 1);
		DISPATCH_FUSED(3, ip, ip + 1);
	}
	DISPATCH_FUSED(3, base + ip->imm32, ip + 1);

op_sbrs_rjmp:
	if (data[ip->d] & ip->r)
		DISPATCH_PURE(2, ip + 2);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (ip->imm32 == (uint32_t)(ip - base)) {
		int64_t iters = (rem - 1) / 3;
		rem -= iters * 3;
		if (rem == 1)
			DISPATCH_PURE(1, ip + 1);
		DISPATCH_FUSED(3, ip, ip + 1);
	}
	DISPATCH_FUSED(3, base + ip->imm32, ip + 1);

op_sbic_rjmp: {
	uint8_t io = ip->r;
	uint8_t mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (!(data[io] & mask))
			DISPATCH_PURE(2, ip + 2);
		if (unlikely(rem <= 1))
			DISPATCH_PURE(1, ip + 1);
		if (ip->imm32 == (uint32_t)(ip - base)) {
			int64_t iters = (rem - 1) / 3;
			rem -= iters * 3;
			if (rem == 1)
				DISPATCH_PURE(1, ip + 1);
			DISPATCH_FUSED(3, ip, ip + 1);
		}
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t res = _avr_get_ram_slow(avr, io) & mask;
	if (!res)
		DISPATCH_AFTER_CALL(2, ip + 2);
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_sbis_rjmp: {
	uint8_t io = ip->r;
	uint8_t mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (data[io] & mask)
			DISPATCH_PURE(2, ip + 2);
		if (unlikely(rem <= 1))
			DISPATCH_PURE(1, ip + 1);
		if (ip->imm32 == (uint32_t)(ip - base)) {
			int64_t iters = (rem - 1) / 3;
			rem -= iters * 3;
			if (rem == 1)
				DISPATCH_PURE(1, ip + 1);
			DISPATCH_FUSED(3, ip, ip + 1);
		}
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t res = _avr_get_ram_slow(avr, io) & mask;
	if (res)
		DISPATCH_AFTER_CALL(2, ip + 2);
	DISPATCH_AFTER_CALL(1, ip + 1);
}

op_cpi_brne: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cpi_breq: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cpi_brcs: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (vh < k)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cpi_brcc: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (vh >= k)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_subi_brne: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	data[ip->d] = res;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_subi_breq: {
	uint8_t vh = data[ip->d], k = ip->r;
	uint8_t res = vh - k;
	data[ip->d] = res;
	_avr_flags_sub_zns(avr, res, vh, k);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_dec_brne: {
	uint8_t res = data[ip->d] - 1;
	data[ip->d] = res;
	sreg[S_V] = res == 0x7f;
	_avr_flags_zns(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_dec_breq: {
	uint8_t res = data[ip->d] - 1;
	data[ip->d] = res;
	sreg[S_V] = res == 0x7f;
	_avr_flags_zns(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_sbiw_brne: {
	uint8_t p = ip->d, k = ip->r;
	uint16_t vp = data[p] | (data[p + 1] << 8);
	uint16_t res = vp - k;
	data[p + 1] = res >> 8;
	data[p] = res;
	sreg[S_V] = ((vp & ~res) >> 15) & 1;
	sreg[S_C] = ((res & ~vp) >> 15) & 1;
	_avr_flags_zns16(avr, res);
	if (unlikely(rem <= 2))
		DISPATCH_PURE(2, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(4, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(3, ip + 2, ip + 1);
}

op_sbiw_breq: {
	uint8_t p = ip->d, k = ip->r;
	uint16_t vp = data[p] | (data[p + 1] << 8);
	uint16_t res = vp - k;
	data[p + 1] = res >> 8;
	data[p] = res;
	sreg[S_V] = ((vp & ~res) >> 15) & 1;
	sreg[S_C] = ((res & ~vp) >> 15) & 1;
	_avr_flags_zns16(avr, res);
	if (unlikely(rem <= 2))
		DISPATCH_PURE(2, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(4, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(3, ip + 2, ip + 1);
}

op_add_adc: {
	uint8_t d1 = ip->d, r1 = ip->r;
	uint8_t vd1 = data[d1], vr1 = data[r1];
	uint16_t sum1 = (uint16_t)vd1 + (uint16_t)vr1;
	data[d1] = (uint8_t)sum1;
	if (unlikely(rem <= 1)) {
		_avr_flags_add_zns(avr, (uint8_t)sum1, vd1, vr1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = (uint16_t)ip->imm;
	uint8_t d2 = p2 & 0xff, r2 = p2 >> 8;
	uint8_t vd2 = data[d2], vr2 = data[r2];
	uint8_t res2 = vd2 + vr2 + (uint8_t)(sum1 >> 8);
	data[d2] = res2;
	_avr_flags_add_zns(avr, res2, vd2, vr2);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_subi_sbci: {
	uint8_t d1 = ip->d, k1 = ip->r;
	uint8_t vh1 = data[d1];
	uint8_t res1 = vh1 - k1;
	data[d1] = res1;
	if (unlikely(rem <= 1)) {
		_avr_flags_sub_zns(avr, res1, vh1, k1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = (uint16_t)ip->imm;
	uint8_t d2 = p2 & 0xff, k2 = p2 >> 8;
	uint8_t vh2 = data[d2];
	uint8_t res2 = vh2 - k2 - (vh1 < k1);
	data[d2] = res2;
	sreg[S_Z] = (res1 == 0) & (res2 == 0);
	uint8_t x = vh2 ^ k2;
	uint8_t n = res2 >> 7;
	uint8_t v = ((x & (vh2 ^ res2)) >> 7) & 1;
	sreg[S_C] = (((~vh2 & k2) | (~x & res2)) >> 7) & 1;
	sreg[S_N] = n;
	sreg[S_V] = v;
	sreg[S_S] = n ^ v;
	sreg[S_H] = ((x ^ res2) >> 4) & 1;
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_ldi_eor: {
	uint8_t d1 = ip->d, k = ip->r;
	data[d1] = k;
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	uint8_t d2 = (uint8_t)ip->imm;
	uint8_t res = data[d2] ^ k;
	data[d2] = res;
	_avr_flags_znv0s(avr, res);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_lsr_ror: {
	uint8_t d1 = ip->d;
	uint8_t v1 = data[d1];
	uint8_t r1 = v1 >> 1;
	data[d1] = r1;
	if (unlikely(rem <= 1)) {
		sreg[S_N] = 0;
		_avr_flags_zcvs(avr, r1, v1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint8_t d2 = ip->r;
	uint8_t v2 = data[d2];
	uint8_t r2 = ((v1 & 1) ? 0x80 : 0) | (v2 >> 1);
	data[d2] = r2;
	_avr_flags_zcnvs(avr, r2, v2);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_push_pair: {
	if (likely(fast_sp && rem > 2)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(sp > ioend + 1 && sp <= ramend &&
				   (sp >= MAX_IOs + 32 ||
				    (!avr->io[AVR_DATA_TO_IO(sp)].irq &&
				     !avr->io[AVR_DATA_TO_IO(sp - 1)].irq)))) {
			data[sp] = data[ip->d];
			data[sp - 1] = data[ip->r];
			sp -= 2;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_FUSED(4, ip + 2, ip + 1);
		}
	}
	goto op_push;
}

op_pop_pair: {
	if (likely(fast_sp && rem > 2)) {
		uint16_t sp = (data[R_SPL] | (data[R_SPH] << 8)) + 1;
		if (likely(sp > ioend && (uint32_t)sp + 1 <= ramend)) {
			data[ip->d] = data[sp];
			data[ip->r] = data[sp + 1];
			sp += 1;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_FUSED(4, ip + 2, ip + 1);
		}
	}
	goto op_pop;
}

op_tst_breq: {
	uint8_t res = data[ip->d];
	_avr_flags_znv0s(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_tst_brne: {
	uint8_t res = data[ip->d];
	_avr_flags_znv0s(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_brne: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	_avr_flags_sub_zns(avr, res, vd, vr);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_breq: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	_avr_flags_sub_zns(avr, res, vd, vr);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_brcs: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	_avr_flags_sub_zns(avr, res, vd, vr);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (vd < vr)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_brcc: {
	uint8_t vd = data[ip->d], vr = data[ip->r];
	uint8_t res = vd - vr;
	_avr_flags_sub_zns(avr, res, vd, vr);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (vd >= vr)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_andi_breq: {
	uint8_t res = data[ip->d] & ip->r;
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res == 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_andi_brne: {
	uint8_t res = data[ip->d] & ip->r;
	data[ip->d] = res;
	_avr_flags_znv0s(avr, res);
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	if (res != 0)
		DISPATCH_FUSED(3, base + ip->imm32, ip + 1);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_ldi_ldi: {
	data[ip->d] = ip->r;
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	uint16_t p2 = (uint16_t)ip->imm;
	data[p2 & 0xff] = (uint8_t)(p2 >> 8);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_sub_sbc: {
	uint8_t d1 = ip->d, r1 = ip->r;
	uint8_t vd1 = data[d1], vr1 = data[r1];
	uint8_t res1 = vd1 - vr1;
	data[d1] = res1;
	if (unlikely(rem <= 1)) {
		_avr_flags_sub_zns(avr, res1, vd1, vr1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = (uint16_t)ip->imm;
	uint8_t d2 = p2 & 0xff, r2 = p2 >> 8;
	uint8_t vd2 = data[d2], vr2 = data[r2];
	uint8_t res2 = vd2 - vr2 - (vd1 < vr1);
	data[d2] = res2;
	sreg[S_Z] = (res1 == 0) & (res2 == 0);
	uint8_t x = vd2 ^ vr2;
	uint8_t n = res2 >> 7;
	uint8_t v = ((x & (vd2 ^ res2)) >> 7) & 1;
	sreg[S_C] = (((~vd2 & vr2) | (~x & res2)) >> 7) & 1;
	sreg[S_N] = n;
	sreg[S_V] = v;
	sreg[S_S] = n ^ v;
	sreg[S_H] = ((x ^ res2) >> 4) & 1;
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_cpc: {
	uint8_t vd1 = data[ip->d], vr1 = data[ip->r];
	uint8_t res1 = vd1 - vr1;
	if (unlikely(rem <= 1)) {
		_avr_flags_sub_zns(avr, res1, vd1, vr1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = (uint16_t)ip->imm;
	uint8_t vd2 = data[p2 & 0xff], vr2 = data[p2 >> 8];
	uint8_t res2 = vd2 - vr2 - (vd1 < vr1);
	sreg[S_Z] = (res1 == 0) & (res2 == 0);
	uint8_t x = vd2 ^ vr2;
	uint8_t n = res2 >> 7;
	uint8_t v = ((x & (vd2 ^ res2)) >> 7) & 1;
	sreg[S_C] = (((~vd2 & vr2) | (~x & res2)) >> 7) & 1;
	sreg[S_N] = n;
	sreg[S_V] = v;
	sreg[S_S] = n ^ v;
	sreg[S_H] = ((x ^ res2) >> 4) & 1;
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_invalid:
	SYNC_BEFORE_CALL();
	_avr_invalid_opcode(avr);
	avr->cycle += 1;
	return avr->pc;

op_oob:
	avr->pc = (uint32_t)(ip - base) << 1;
	avr->cycle = (avr_cycle_count_t)((int64_t)end_cycle - rem);
	crash(avr);
	return 0;

#undef DISPATCH_PURE
#undef DISPATCH_FUSED
#undef SYNC_BEFORE_CALL
#undef DISPATCH_AFTER_CALL
}

#endif /* SIMAVR_CORE_THREADED && !CONFIG_SIMAVR_TRACE && __GNUC__ */
