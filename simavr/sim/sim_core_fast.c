/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_core_fast.c

	Optional portable pre-decoded direct-threaded AVR core for simavr.
	Enabled via SIMAVR_CORE=threaded when CONFIG_SIMAVR_TRACE is disabled.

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
#include "sim_jit.h"
#include "sim_trace.h"
#include "sim_gdb.h"
#include "avr_flash.h"
#include "avr_watchdog.h"

#if SIMAVR_USE_THREADED_CORE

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
	uint8_t n = res >> 7;
	uint8_t v = ((~x & (rd ^ res)) >> 7) & 1;
	avr->sreg[S_C] = (((rd & rr) | (x & ~res)) >> 7) & 1;
	avr->sreg[S_Z] = res == 0;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
	avr->sreg[S_H] = ((x ^ res) >> 4) & 1;
}

static inline void
_avr_flags_sub_cnvsh(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	uint8_t x = rd ^ rr;
	uint8_t n = res >> 7;
	uint8_t v = ((x & (rd ^ res)) >> 7) & 1;
	avr->sreg[S_C] = (((~rd & rr) | (~x & res)) >> 7) & 1;
	avr->sreg[S_N] = n;
	avr->sreg[S_V] = v;
	avr->sreg[S_S] = n ^ v;
	avr->sreg[S_H] = ((x ^ res) >> 4) & 1;
}

static inline void
_avr_flags_sub_zns(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	avr->sreg[S_Z] = res == 0;
	_avr_flags_sub_cnvsh(avr, res, rd, rr);
}

static inline void
_avr_flags_sub_Rzns(struct avr_t * avr, uint8_t res, uint8_t rd, uint8_t rr)
{
	if (res)
		avr->sreg[S_Z] = 0;
	_avr_flags_sub_cnvsh(avr, res, rd, rr);
}

static inline void
_avr_flags_sub_pair(struct avr_t * avr, uint8_t res1, uint8_t res2,
					uint8_t rd2, uint8_t rr2)
{
	avr->sreg[S_Z] = (res1 == 0) & (res2 == 0);
	_avr_flags_sub_cnvsh(avr, res2, rd2, rr2);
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
	avr_jit_invalidate(avr);
}

#define SIMAVR_OP_LIST(X) \
	X(NOP, nop)               X(CPC, cpc)             X(ADD, add) \
	X(SBC, sbc)               X(MOVW, movw)           X(MULS, muls) \
	X(MULSU_FMUL, mulsu_fmul) X(SUB, sub)             X(CPSE, cpse) \
	X(CP, cp)                 X(ADC, adc)             X(AND, and) \
	X(TST, tst)               X(EOR, eor)             X(CLR, clr) \
	X(OR, or)                 X(MOV, mov)             X(CPI, cpi) \
	X(SBCI, sbci)             X(SUBI, subi)           X(ORI, ori) \
	X(ANDI, andi)             X(LDD, ldd)             X(STD, std) \
	X(SREG_BIT, sreg_bit)     X(SEI_CLI, sei_cli)     X(SLEEP, sleep) \
	X(BREAK, break)           X(WDR, wdr)             X(SPM, spm) \
	X(IJMP_ICALL, ijmp_icall) X(RET, ret)             X(RETI, reti) \
	X(LPM, lpm)               X(ELPM, elpm)           X(LDS, lds) \
	X(STS, sts)               X(LD_PLAIN, ld_plain)   X(LD_POSTINC, ld_postinc) \
	X(LD_PREDEC, ld_predec)   X(ST_PLAIN, st_plain)   X(ST_POSTINC, st_postinc) \
	X(ST_PREDEC, st_predec)   X(POP, pop)             X(PUSH, push) \
	X(COM, com)               X(NEG, neg)             X(SWAP, swap) \
	X(INC, inc)               X(ASR, asr)             X(LSR, lsr) \
	X(ROR, ror)               X(DEC, dec)             X(JMP, jmp) \
	X(CALL, call)             X(ADIW, adiw)           X(SBIW, sbiw) \
	X(CBI, cbi)               X(SBIC, sbic)           X(SBI, sbi) \
	X(SBIS, sbis)             X(MUL, mul)             X(IN, in) \
	X(OUT, out)               X(RJMP, rjmp)           X(RCALL, rcall) \
	X(LDI, ldi)               X(BRBS, brbs)           X(BRBC, brbc) \
	X(BLD, bld)               X(BST, bst)             X(SBRC, sbrc) \
	X(SBRS, sbrs)             X(SBRC_RJMP, sbrc_rjmp) X(SBRS_RJMP, sbrs_rjmp) \
	X(SBIC_RJMP, sbic_rjmp)   X(SBIS_RJMP, sbis_rjmp) X(CPI_BRNE, cpi_brne) \
	X(CPI_BREQ, cpi_breq)     X(CPI_BRCS, cpi_brcs)   X(CPI_BRCC, cpi_brcc) \
	X(SUBI_BRNE, subi_brne)   X(SUBI_BREQ, subi_breq) X(DEC_BRNE, dec_brne) \
	X(DEC_BREQ, dec_breq)     X(SBIW_BRNE, sbiw_brne) X(SBIW_BREQ, sbiw_breq) \
	X(ADD_ADC, add_adc)       X(SUBI_SBCI, subi_sbci) X(LDI_EOR, ldi_eor) \
	X(LSR_ROR, lsr_ror)       X(PUSH_PAIR, push_pair) X(POP_PAIR, pop_pair) \
	X(TST_BREQ, tst_breq)     X(TST_BRNE, tst_brne)   X(CP_BRNE, cp_brne) \
	X(CP_BREQ, cp_breq)       X(CP_BRCS, cp_brcs)     X(CP_BRCC, cp_brcc) \
	X(ANDI_BREQ, andi_breq)   X(ANDI_BRNE, andi_brne) X(LDI_LDI, ldi_ldi) \
	X(SUB_SBC, sub_sbc)       X(CP_CPC, cp_cpc)       X(INVALID, invalid) \
	X(OOB, oob)

enum {
#define DEF_OP_ENUM(name, lbl) OP_##name,
	SIMAVR_OP_LIST(DEF_OP_ENUM)
#undef DEF_OP_ENUM
};

typedef struct avr_decoded_insn_t {
	const void * handler;
	uint8_t      d;
	uint8_t      r;
	uint16_t     imm;
	uint32_t     imm32;
} avr_decoded_insn_t;

static __attribute__((noinline)) avr_decoded_insn_t *
_avr_build_decode_cache(avr_t * avr, const void * const * op_table)
{
	uint32_t flash_words = (avr->flashend + 1) >> 1;
	avr_decoded_insn_t * cache = calloc(flash_words + 4, sizeof(*cache));
	if (!cache)
		return NULL;

#define SKIP_WORDS() \
	((w + 1 < flash_words && _avr_is_instruction_32_bits(avr, new_pc)) ? 3 : 2)
#define NEXT_WORD() \
	((w + 1 < flash_words) ? _avr_flash_read16le(avr, new_pc) : 0)

	for (uint32_t w = 0; w < flash_words; w++) {
		avr_flashaddr_t pc = w << 1;
		avr_flashaddr_t new_pc = pc + 2;
		uint32_t opcode = _avr_flash_read16le(avr, pc);
		avr_decoded_insn_t * insn = &cache[w];
		int op_id = OP_INVALID;

		switch (opcode & 0xf000) {
			case 0x0000:
				if (opcode == 0x0000) {
					op_id = OP_NOP;
				} else {
					switch (opcode & 0xfc00) {
						case 0x0400: op_id = OP_CPC; goto r5d5;
						case 0x0800: op_id = OP_SBC; goto r5d5;
						case 0x0c00: op_id = OP_ADD; goto r5d5;
						r5d5:
							insn->d = (opcode >> 4) & 0x1f;
							insn->r = ((opcode >> 5) & 0x10) | (opcode & 0xf);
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
					case 0x1000: insn->imm = SKIP_WORDS(); op_id = OP_CPSE; break;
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
			case 0x4000:
			case 0x5000:
			case 0x6000:
			case 0x7000:
			case 0xe000: {
				static const uint8_t imm_ops[] = {
					[3] = OP_CPI, [4] = OP_SBCI, [5] = OP_SUBI,
					[6] = OP_ORI, [7] = OP_ANDI, [14] = OP_LDI,
				};
				insn->d = 16 + ((opcode >> 4) & 0xf);
				insn->r = ((opcode & 0x0f00) >> 4) | (opcode & 0xf);
				op_id = imm_ops[opcode >> 12];
			}	break;

			case 0xa000:
			case 0x8000:
				insn->d = (opcode >> 4) & 0x1f;
				insn->r = ((opcode & 0x2000) >> 8) | ((opcode & 0x0c00) >> 7) | (opcode & 0x7);
				insn->imm = (opcode & 0x0008) ? R_YL : R_ZL;
				op_id = (opcode & 0x0200) ? OP_STD : OP_LDD;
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
					case 0x95c8: insn->d = 0; insn->r = 0; op_id = OP_LPM; break;
					case 0x95d8: insn->d = 0; insn->r = 0; op_id = OP_ELPM; break;
					default:
						insn->d = (opcode >> 4) & 0x1f;
						switch (opcode & 0xfe0f) {
							case 0x9000: insn->imm32 = NEXT_WORD(); op_id = OP_LDS; break;
							case 0x9200: insn->imm32 = NEXT_WORD(); op_id = OP_STS; break;
							case 0x9004:
							case 0x9005: insn->r = opcode & 1; op_id = OP_LPM; break;
							case 0x9006:
							case 0x9007: insn->r = opcode & 1; op_id = OP_ELPM; break;
							case 0x9001: case 0x9002: case 0x9009: case 0x900a:
							case 0x900c: case 0x900d: case 0x900e:
							case 0x9201: case 0x9202: case 0x9209: case 0x920a:
							case 0x920c: case 0x920d: case 0x920e: {
								static const uint8_t ptr_reg[4] = { R_ZL, 0, R_YL, R_XL };
								static const uint8_t ld_ops[3] = {
									OP_LD_PLAIN, OP_LD_POSTINC, OP_LD_PREDEC
								};
								static const uint8_t st_ops[3] = {
									OP_ST_PLAIN, OP_ST_POSTINC, OP_ST_PREDEC
								};
								insn->r = ptr_reg[(opcode >> 2) & 3];
								op_id = ((opcode & 0x0200) ? st_ops : ld_ops)[opcode & 3];
							}	break;
							case 0x900f: op_id = OP_POP; break;
							case 0x920f: op_id = OP_PUSH; break;
							case 0x9400: op_id = OP_COM; break;
							case 0x9401: op_id = OP_NEG; break;
							case 0x9402: op_id = OP_SWAP; break;
							case 0x9403: op_id = OP_INC; break;
							case 0x9405: op_id = OP_ASR; break;
							case 0x9406: op_id = OP_LSR; break;
							case 0x9407: op_id = OP_ROR; break;
							case 0x940a: op_id = OP_DEC; break;
							case 0x940c:
							case 0x940d:
							case 0x940e:
							case 0x940f: {
								avr_flashaddr_t a = ((opcode & 0x01f0) >> 3) | (opcode & 1);
								uint32_t target = (a << 16) | NEXT_WORD();
								/* Clamp OOB targets to OP_OOB sentinel (flashend + 1) */
								insn->imm32 = target < flash_words ? target : flash_words;
								op_id = (opcode & 2) ? OP_CALL : OP_JMP;
							}	break;
							default:
								switch (opcode & 0xff00) {
									case 0x9600:
									case 0x9700:
										insn->d = 24 + ((opcode >> 3) & 0x6);
										insn->r = ((opcode & 0x00c0) >> 2) | (opcode & 0xf);
										op_id = (opcode & 0x0100) ? OP_SBIW : OP_ADIW;
										break;
									case 0x9800:
									case 0x9a00:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = opcode & 0x7;
										op_id = (opcode & 0x0200) ? OP_SBI : OP_CBI;
										break;
									case 0x9900:
									case 0x9b00:
										insn->r = ((opcode >> 3) & 0x1f) + 32;
										insn->d = 1 << (opcode & 0x7);
										insn->imm = SKIP_WORDS();
										op_id = (opcode & 0x0200) ? OP_SBIS : OP_SBIC;
										break;
									default:
										if ((opcode & 0xfc00) == 0x9c00) {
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

			case 0xc000:
			case 0xd000: {
				int32_t o = ((((int32_t)(opcode & 0x0fff)) ^ 0x800) - 0x800) * 2;
				avr_flashaddr_t target_pc = _avr_flash_wrap(avr, new_pc + (uint32_t)o);
				insn->imm32 = (target_pc >> 1) < flash_words ? (target_pc >> 1) : flash_words;
				op_id = (opcode & 0x1000) ? OP_RCALL : OP_RJMP;
			}	break;

			case 0xf000:
				switch (opcode & 0xfe00) {
					case 0xf000:
					case 0xf200:
					case 0xf400:
					case 0xf600: {
						int32_t o = (((int32_t)((opcode >> 3) & 0x7f)) ^ 0x40) - 0x40;
						uint32_t target_pc = new_pc + (uint32_t)(o * 2);
						insn->d = opcode & 7;
						insn->imm32 = (target_pc < avr->flashend) ? (target_pc >> 1) : flash_words;
						op_id = ((opcode & 0x0400) == 0) ? OP_BRBS : OP_BRBC;
					}	break;
					case 0xf800:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = 1 << (opcode & 7);
						op_id = OP_BLD;
						break;
					case 0xfa00:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = opcode & 7;
						op_id = OP_BST;
						break;
					case 0xfc00:
					case 0xfe00:
						insn->d = (opcode >> 4) & 0x1f;
						insn->r = 1 << (opcode & 7);
						insn->imm = SKIP_WORDS();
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

#undef SKIP_WORDS
#undef NEXT_WORD

	for (uint32_t i = 0; i < 4; i++)
		cache[flash_words + i].handler = op_table[OP_OOB];

	/*
	 * Second pass: fuse common adjacent 16-bit instruction pairs into
	 * macro-ops in cache[w] while leaving cache[w + 1] untouched so any
	 * branch/jump/skip targeting w + 1 still executes standalone.
	 * Skip fusion while binary instruction tracing is active so every
	 * instruction is recorded individually.
	 */
	enum { FUSE_BR, FUSE_PACK2, FUSE_R_FROM_D, FUSE_LDI_EOR };
	static const struct {
		uint8_t op_a, op_b, fused_op, kind;
		int8_t  flag;
	} fuse_rules[] = {
		{ OP_SBRC, OP_RJMP, OP_SBRC_RJMP, FUSE_BR,       -1 },
		{ OP_SBRS, OP_RJMP, OP_SBRS_RJMP, FUSE_BR,       -1 },
		{ OP_SBIC, OP_RJMP, OP_SBIC_RJMP, FUSE_BR,       -1 },
		{ OP_SBIS, OP_RJMP, OP_SBIS_RJMP, FUSE_BR,       -1 },
		{ OP_CPI,  OP_BRBC, OP_CPI_BRNE,  FUSE_BR,       S_Z },
		{ OP_CPI,  OP_BRBS, OP_CPI_BREQ,  FUSE_BR,       S_Z },
		{ OP_CPI,  OP_BRBS, OP_CPI_BRCS,  FUSE_BR,       S_C },
		{ OP_CPI,  OP_BRBC, OP_CPI_BRCC,  FUSE_BR,       S_C },
		{ OP_SUBI, OP_BRBC, OP_SUBI_BRNE, FUSE_BR,       S_Z },
		{ OP_SUBI, OP_BRBS, OP_SUBI_BREQ, FUSE_BR,       S_Z },
		{ OP_DEC,  OP_BRBC, OP_DEC_BRNE,  FUSE_BR,       S_Z },
		{ OP_DEC,  OP_BRBS, OP_DEC_BREQ,  FUSE_BR,       S_Z },
		{ OP_SBIW, OP_BRBC, OP_SBIW_BRNE, FUSE_BR,       S_Z },
		{ OP_SBIW, OP_BRBS, OP_SBIW_BREQ, FUSE_BR,       S_Z },
		{ OP_TST,  OP_BRBS, OP_TST_BREQ,  FUSE_BR,       S_Z },
		{ OP_TST,  OP_BRBC, OP_TST_BRNE,  FUSE_BR,       S_Z },
		{ OP_CP,   OP_BRBC, OP_CP_BRNE,   FUSE_BR,       S_Z },
		{ OP_CP,   OP_BRBS, OP_CP_BREQ,   FUSE_BR,       S_Z },
		{ OP_CP,   OP_BRBS, OP_CP_BRCS,   FUSE_BR,       S_C },
		{ OP_CP,   OP_BRBC, OP_CP_BRCC,   FUSE_BR,       S_C },
		{ OP_ANDI, OP_BRBS, OP_ANDI_BREQ, FUSE_BR,       S_Z },
		{ OP_ANDI, OP_BRBC, OP_ANDI_BRNE, FUSE_BR,       S_Z },
		{ OP_SUBI, OP_SBCI, OP_SUBI_SBCI, FUSE_PACK2,    -1 },
		{ OP_ADD,  OP_ADC,  OP_ADD_ADC,   FUSE_PACK2,    -1 },
		{ OP_SUB,  OP_SBC,  OP_SUB_SBC,   FUSE_PACK2,    -1 },
		{ OP_CP,   OP_CPC,  OP_CP_CPC,    FUSE_PACK2,    -1 },
		{ OP_LDI,  OP_LDI,  OP_LDI_LDI,   FUSE_PACK2,    -1 },
		{ OP_LDI,  OP_EOR,  OP_LDI_EOR,   FUSE_LDI_EOR,  -1 },
		{ OP_LSR,  OP_ROR,  OP_LSR_ROR,   FUSE_R_FROM_D, -1 },
		{ OP_PUSH, OP_PUSH, OP_PUSH_PAIR, FUSE_R_FROM_D, -1 },
		{ OP_POP,  OP_POP,  OP_POP_PAIR,  FUSE_R_FROM_D, -1 },
	};

	for (uint32_t w = 0; !avr->bin_trace && w + 1 < flash_words; w++) {
		avr_decoded_insn_t * a = &cache[w];
		const avr_decoded_insn_t * b = &cache[w + 1];
		const void * ha = a->handler;
		const void * hb = b->handler;

		for (size_t i = 0; i < ARRAY_SIZE(fuse_rules); i++) {
			if (ha != op_table[fuse_rules[i].op_a] ||
				hb != op_table[fuse_rules[i].op_b])
				continue;
			if (fuse_rules[i].flag >= 0 && b->d != (uint8_t)fuse_rules[i].flag)
				continue;
			switch (fuse_rules[i].kind) {
				case FUSE_BR:
					a->imm32 = b->imm32;
					break;
				case FUSE_PACK2:
					a->imm = (uint16_t)(b->d | ((uint16_t)b->r << 8));
					break;
				case FUSE_R_FROM_D:
					a->r = b->d;
					break;
				case FUSE_LDI_EOR:
					if (b->r != a->d || b->d == a->d)
						continue;
					a->imm = b->d;
					break;
			}
			a->handler = op_table[fuse_rules[i].fused_op];
			break;
		}
	}

	avr->decode_cache = cache;
	return cache;
}

static avr_flashaddr_t
_avr_run_fast(avr_t * avr, int batched, avr_cycle_count_t batch_end,
			  avr_cycle_count_t tracked_limit)
{
#if CONFIG_SIMAVR_TRACE
	if (unlikely(avr->trace))
		return avr_run_one_trace(avr);
#endif
	static const void * const op_table[] = {
#define DEF_OP_TABLE(name, lbl) [OP_##name] = &&op_##lbl,
		SIMAVR_OP_LIST(DEF_OP_TABLE)
#undef DEF_OP_TABLE
	};

	if (unlikely(avr->pc >= avr->flashend)) {
		crash(avr);
		return 0;
	}

	const avr_decoded_insn_t * base = (const avr_decoded_insn_t *)avr->decode_cache;
	if (unlikely(!base)) {
		base = _avr_build_decode_cache(avr, op_table);
		if (unlikely(!base)) {
			AVR_LOG(avr, LOG_ERROR, "CORE: failed to allocate decode cache\n");
			crash(avr);
			return 0;
		}
	}

	/*
	 * Per-call cached predicates: GDB, SRAM tracepoints, and SP IO hooks are
	 * configured outside avr_run_one() (crash() sets cpu_Stopped/cpu_Crashed).
	 */
	uint8_t * const data = avr->data;
	uint8_t * const sreg = avr->sreg;
	const uint16_t ioend = avr->ioend;
	const uint16_t ramend = avr->ramend;
	const uint32_t flash_words = (avr->flashend + 1) >> 1;
	const int has_gdb = avr->gdb != NULL;
	const int has_sram_tp = avr->sram_tracepoint_count != 0;
	const avr_io_addr_t sp_io = AVR_DATA_TO_IO(R_SPL);
#define FAST_SP_NOW() \
	(!has_gdb && !has_sram_tp && \
	 !avr->io[sp_io].w.c && !avr->io[sp_io].irq && \
	 !avr->io[sp_io + 1].w.c && !avr->io[sp_io + 1].irq)
	const int fast_sp = FAST_SP_NOW();

	avr_trace_t * const bin_trace = (avr_trace_t *)avr->bin_trace;
	const avr_cycle_count_t start_cycle = avr->cycle;
	avr_flashaddr_t exit_next_pc = 0;

	/*
	 * When interrupt_state != 0, execute a single instruction before returning
	 * to avr_service_interrupts() so pure dispatches need not test it per-op.
	 */
	avr_cycle_count_t raw_rem;
	if (batched) {
		raw_rem = _avr_batch_slice_cycles(avr, batch_end);
		if (unlikely(raw_rem > (1ULL << 60)))
			raw_rem = (1ULL << 60);
		avr->run_cycle_count = raw_rem;
	} else {
		raw_rem = avr->interrupt_state ? 1 : avr->run_cycle_count;
		if (unlikely(raw_rem > (1ULL << 60)))
			raw_rem = (1ULL << 60);
	}
	int64_t rem = (int64_t)raw_rem;
	avr_cycle_count_t end_cycle = avr->cycle + raw_rem;
	const avr_decoded_insn_t * ip = base + (avr->pc >> 1);
	uint32_t cur_w = 0;

#define FAST_RAM_READ_OK(addr) \
	((addr) > ioend && (addr) <= ramend && !has_gdb)

#define FAST_RAM_WRITE_OK(addr) \
	((addr) > ioend && (addr) <= ramend && !has_gdb && !has_sram_tp && \
	 ((addr) >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(addr)].irq))

#define FAST_SP_PUSH2_OK(sp) \
	((sp) > ioend + 1 && (sp) <= ramend && \
	 ((sp) > MAX_IOs + 32 || \
	  ((sp) < MAX_IOs + 32 && \
	   !avr->io[AVR_DATA_TO_IO(sp)].irq && \
	   !avr->io[AVR_DATA_TO_IO((sp) - 1)].irq)))

#define RECORD_BIN_TRACE(cyc, cur_ip) do { \
	if (unlikely(bin_trace != NULL)) { \
		avr_trace_record_fast(bin_trace, (cyc), \
			(uint32_t)((cur_ip) - base) << 1, \
			(uint16_t)(data[R_SPL] | ((uint16_t)data[R_SPH] << 8)), \
			avr_trace_pack_sreg(sreg)); \
	} \
} while (0)

#define DISPATCH_FUSED(cyc, next_ip, last_ip) do { \
	rem -= (cyc); \
	if (unlikely(rem <= 0)) { \
		avr->pc = (uint32_t)((last_ip) - base) << 1; \
		avr->cycle = end_cycle - (avr_cycle_count_t)rem; \
		exit_next_pc = (uint32_t)((next_ip) - base) << 1; \
		goto slice_done; \
	} \
	ip = (next_ip); \
	RECORD_BIN_TRACE(end_cycle - (avr_cycle_count_t)rem, ip); \
	__asm__ volatile("" : "+r"(ip) : "i"(__LINE__)); \
	goto *ip->handler; \
} while (0)

#define DISPATCH_PURE(cyc, next_ip) DISPATCH_FUSED(cyc, next_ip, ip)

#define DISPATCH_FUSED_BR(first_cyc, cond) do { \
	if (unlikely(rem <= (first_cyc))) \
		DISPATCH_PURE((first_cyc), ip + 1); \
	if (cond) \
		DISPATCH_FUSED((first_cyc) + 2, base + ip->imm32, ip + 1); \
	DISPATCH_FUSED((first_cyc) + 1, ip + 2, ip + 1); \
} while (0)

#define DISPATCH_SKIP_RJMP_NOT_TAKEN() do { \
	if (unlikely(rem <= 1)) \
		DISPATCH_PURE(1, ip + 1); \
	if (ip->imm32 == (uint32_t)(ip - base)) { \
		int64_t iters = (rem - 1) / 3; \
		rem -= iters * 3; \
		if (rem == 1) \
			DISPATCH_PURE(1, ip + 1); \
		DISPATCH_FUSED(3, ip, ip + 1); \
	} \
	DISPATCH_FUSED(3, base + ip->imm32, ip + 1); \
} while (0)

#define SYNC_BEFORE_CALL() do { \
	cur_w = (uint32_t)(ip - base); \
	avr->pc = cur_w << 1; \
	avr->cycle = end_cycle - (avr_cycle_count_t)rem; \
	avr->run_cycle_count = (avr_cycle_count_t)rem; \
} while (0)

#define DISPATCH_AFTER_CALL(cyc, next_pc_arg) do { \
	int64_t _c = (cyc); \
	avr_flashaddr_t _npc = (next_pc_arg); \
	avr_cycle_count_t _new_cyc = avr->cycle + (avr_cycle_count_t)_c; \
	avr->cycle = _new_cyc; \
	avr_cycle_count_t _raw = avr->run_cycle_count; \
	if (unlikely(_raw > (1ULL << 60))) \
		_raw = (1ULL << 60); \
	int64_t _new_rem = (int64_t)_raw; \
	if (unlikely(avr->state != cpu_Running || \
				 _new_rem <= _c || \
				 avr->interrupt_state != 0 || \
				 avr->decode_cache != base || \
				 avr->bin_trace != bin_trace || \
				 (avr->sram_tracepoint_count != 0) != has_sram_tp || \
				 (avr->gdb != NULL) != has_gdb || \
				 FAST_SP_NOW() != fast_sp || \
				 (batched && (avr->batch_end_cycle == 0 || \
				  (tracked_limit ? avr->run_cycle_limit != tracked_limit \
				                 : avr->run_cycle_limit <= 1))) || \
				 _AVR_TRACE_ACTIVE(avr))) { \
		exit_next_pc = _npc; \
		goto slice_done; \
	} \
	rem = _new_rem - _c; \
	avr->run_cycle_count = (avr_cycle_count_t)rem; \
	end_cycle = _new_cyc + (avr_cycle_count_t)rem; \
	uint32_t _nw = _npc >> 1; \
	ip = base + (_nw < flash_words ? _nw : flash_words); \
	goto jit_reenter; \
} while (0)

jit_reenter:
#if SIMAVR_HAVE_JIT
	if (likely(!has_gdb && !has_sram_tp && !bin_trace && rem > 2)) {
		uint32_t _jw = (uint32_t)(ip - base);
		if (likely(_jw < flash_words) && avr_jit_should_try(avr, _jw)) {
			int64_t _jrem = rem;
			avr_jit_run_args_t _jargs = {
				.batch_start  = start_cycle,
				.decode_cache = base,
				.exit_mode    = AVR_JIT_EXIT_NORMAL,
			};
			avr->jit_end_cycle = end_cycle;
			_jw = avr_jit_run(avr, _jw, &_jrem, &_jargs);
			rem = _jrem;
			end_cycle = avr->jit_end_cycle;
			if (_jargs.exit_mode == AVR_JIT_EXIT_RETURN)
				return avr->pc;
			if (unlikely(_jargs.exit_mode == AVR_JIT_EXIT_CRASH)) {
				crash(avr);
				return 0;
			}
			if (batched && likely(avr->batch_end_cycle)) {
				batch_end = avr->batch_end_cycle;
				tracked_limit = avr->batch_tracked_limit;
			}
			if (_jargs.exit_mode == AVR_JIT_EXIT_INTERP) {
				ip = base + _jw;
			} else {
				if (unlikely(_jw >= flash_words)) {
					avr->pc = _jw << 1;
					avr->cycle = end_cycle - (avr_cycle_count_t)rem;
					crash(avr);
					return 0;
				}
				if (unlikely(rem <= 0 || avr->state != cpu_Running ||
							 avr->interrupt_state != 0 || avr->decode_cache != base ||
							 avr->bin_trace != NULL ||
							 _AVR_TRACE_ACTIVE(avr))) {
					avr->pc = _jw << 1;
					avr->cycle = end_cycle - (avr_cycle_count_t)rem;
					exit_next_pc = avr->pc;
					goto slice_done;
				}
				ip = base + _jw;
			}
		}
	}
#endif
	RECORD_BIN_TRACE(end_cycle - (avr_cycle_count_t)rem, ip);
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
	uint16_t res = (uint16_t)(int16_t)(((int8_t)data[ip->r]) * ((int8_t)data[ip->d]));
	data[0] = (uint8_t)res;
	data[1] = (uint8_t)(res >> 8);
	sreg[S_C] = (res >> 15) & 1;
	sreg[S_Z] = res == 0;
	DISPATCH_PURE(2, ip + 1);
}

op_mulsu_fmul: {
	uint16_t res = 0;
	uint8_t c = 0;
	switch (ip->imm) {
		case 0x00:
			res = (uint16_t)(int16_t)(((uint8_t)data[ip->r]) * ((int8_t)data[ip->d]));
			c = (res >> 15) & 1;
			break;
		case 0x08:
			res = (uint16_t)(((uint8_t)data[ip->r]) * ((uint8_t)data[ip->d]));
			c = (res >> 15) & 1;
			res = (uint16_t)(res << 1);
			break;
		case 0x80:
			res = (uint16_t)(int16_t)(((int8_t)data[ip->r]) * ((int8_t)data[ip->d]));
			c = (res >> 15) & 1;
			res = (uint16_t)(res << 1);
			break;
		case 0x88:
			res = (uint16_t)(int16_t)(((uint8_t)data[ip->r]) * ((int8_t)data[ip->d]));
			c = (res >> 15) & 1;
			res = (uint16_t)(res << 1);
			break;
	}
	data[0] = (uint8_t)res;
	data[1] = (uint8_t)(res >> 8);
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

op_ldd: {
	uint8_t d = ip->d, reg = (uint8_t)ip->imm;
	uint16_t addr = (uint16_t)((data[reg] | (data[reg + 1] << 8)) + ip->r);
	if (likely(FAST_RAM_READ_OK(addr))) {
		data[d] = data[addr];
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_std: {
	uint8_t reg = (uint8_t)ip->imm, v = data[ip->d];
	uint16_t addr = (uint16_t)((data[reg] | (data[reg + 1] << 8)) + ip->r);
	if (likely(FAST_RAM_WRITE_OK(addr))) {
		data[addr] = v;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, v);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_sreg_bit:
	sreg[ip->d] = ip->r;
	DISPATCH_PURE(1, ip + 1);

op_sei_cli:
	if (ip->r) {
		if (!sreg[S_I]) {
			sreg[S_I] = 1;
			if (unlikely(rem <= 1 || avr_has_pending_interrupts(avr))) {
				avr->interrupt_state = -1;
				avr->pc = (uint32_t)(ip - base) << 1;
				avr->cycle = end_cycle - (avr_cycle_count_t)rem + 1;
				exit_next_pc = (uint32_t)((ip + 1) - base) << 1;
				goto slice_done;
			}
		}
	} else {
		sreg[S_I] = 0;
		avr->interrupt_state = 0;
	}
	DISPATCH_PURE(1, ip + 1);

op_sleep:
	SYNC_BEFORE_CALL();
	if (!avr_has_pending_interrupts(avr) || !sreg[S_I])
		avr->state = cpu_Sleeping;
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);

op_break:
	SYNC_BEFORE_CALL();
	if (avr->gdb) {
		avr->state = cpu_Stopped;
		avr_gdb_handle_break(avr);
	}
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);

op_wdr:
	SYNC_BEFORE_CALL();
	if (likely(avr->watchdog))
		avr->watchdog->ioctl(avr->watchdog, AVR_IOCTL_WATCHDOG_RESET, 0);
	else
		avr_ioctl(avr, AVR_IOCTL_WATCHDOG_RESET, 0);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);

op_spm:
	SYNC_BEFORE_CALL();
	avr_ioctl(avr, AVR_IOCTL_FLASH_SPM, 0);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);

op_ijmp_icall: {
	int e = ip->d, p = ip->r, slow = 0;
	avr_flashaddr_t ret_pc = (uint32_t)((ip + 1) - base) << 1;
	if (unlikely(e && !avr->eind)) {
		SYNC_BEFORE_CALL();
		_avr_invalid_opcode(avr);
		ret_pc = avr->pc;
		slow = 1;
	}
	uint32_t z = data[R_ZL] | (data[R_ZH] << 8);
	if (e)
		z |= data[avr->eind] << 16;
	int cyc = 2;
	if (p) {
		if (!slow)
			SYNC_BEFORE_CALL();
		cyc += _avr_push_addr(avr, ret_pc) - 1;
		DISPATCH_AFTER_CALL(cyc, z << 1);
	}
	if (unlikely(slow))
		DISPATCH_AFTER_CALL(cyc, z << 1);
	DISPATCH_PURE(cyc, base + (z < flash_words ? z : flash_words));
}

op_ret: {
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = (data[R_SPL] | (data[R_SPH] << 8)) + 1;
		if (likely(sp > ioend && (uint32_t)sp + 1 <= ramend)) {
			uint32_t res = ((uint32_t)data[sp] << 8) | data[sp + 1];
			uint16_t new_sp = sp + 1;
			data[R_SPL] = new_sp;
			data[R_SPH] = new_sp >> 8;
			/* Clamp OOB return target to OP_OOB sentinel (also avoids OOB JMP_TO_SELF) */
			const avr_decoded_insn_t * target =
				base + (res < flash_words ? res : flash_words);
			DISPATCH_PURE(4, target);
		}
	}
	SYNC_BEFORE_CALL();
	avr_flashaddr_t new_pc = _avr_pop_addr(avr);
	DISPATCH_AFTER_CALL(2 + avr->address_size, new_pc);
}

op_reti: {
	uint32_t cyc = 2u + avr->address_size;
	SYNC_BEFORE_CALL();
	avr_sreg_set(avr, S_I, 1);
	avr_interrupt_reti(avr);
	avr_flashaddr_t new_pc = _avr_pop_addr(avr);
	if (avr->interrupt_state < 0 && avr->state == cpu_Running && sreg[S_I] &&
		avr->run_cycle_count > (avr_cycle_count_t)cyc &&
		!avr_has_pending_interrupts(avr))
		avr->interrupt_state = 0;
	DISPATCH_AFTER_CALL(cyc, new_pc);
}

op_lpm: {
	uint8_t d = ip->d, postinc = ip->r;
	uint16_t z = data[R_ZL] | (data[R_ZH] << 8);
	uint8_t v = avr->flash[z];
	int slow = 0;
	if (unlikely(avr_regbit_get(avr, avr->selfprgen))) {
		SYNC_BEFORE_CALL();
		avr_ioctl(avr, AVR_IOCTL_FLASH_LPM, &v);
		slow = 1;
	}
	data[d] = v;
	if (postinc) {
		z++;
		data[R_ZH] = z >> 8;
		data[R_ZL] = z;
	}
	if (unlikely(slow))
		DISPATCH_AFTER_CALL(3, (avr_flashaddr_t)(cur_w + 1) << 1);
	DISPATCH_PURE(3, ip + 1);
}

op_elpm: {
	uint8_t d = ip->d, postinc = ip->r;
	int slow = 0;
	avr_flashaddr_t next_pc = (uint32_t)((ip + 1) - base) << 1;
	if (unlikely(!avr->rampz)) {
		SYNC_BEFORE_CALL();
		_avr_invalid_opcode(avr);
		next_pc = avr->pc;
		slow = 1;
	}
	uint32_t z = data[R_ZL] | (data[R_ZH] << 8) | (data[avr->rampz] << 16);
	uint8_t v = avr->flash[z];
	if (unlikely(avr_regbit_get(avr, avr->selfprgen))) {
		if (!slow)
			SYNC_BEFORE_CALL();
		avr_ioctl(avr, AVR_IOCTL_FLASH_LPM, &v);
		slow = 1;
	}
	data[d] = v;
	if (postinc) {
		z++;
		if (!slow)
			SYNC_BEFORE_CALL();
		if (avr->rampz > 31)
			_avr_set_io_slow(avr, avr->rampz, z >> 16);
		else
			data[avr->rampz] = z >> 16;
		data[R_ZH] = z >> 8;
		data[R_ZL] = z;
		slow = 1;
	}
	if (unlikely(slow))
		DISPATCH_AFTER_CALL(3, next_pc);
	DISPATCH_PURE(3, ip + 1);
}

op_lds: {
	uint8_t d = ip->d;
	uint16_t addr = (uint16_t)ip->imm32;
	if (likely(FAST_RAM_READ_OK(addr))) {
		data[d] = data[addr];
		DISPATCH_PURE(2, ip + 2);
	}
	SYNC_BEFORE_CALL();
	data[d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 2) << 1);
}

op_sts: {
	uint16_t addr = (uint16_t)ip->imm32;
	uint8_t v = data[ip->d];
	if (likely(FAST_RAM_WRITE_OK(addr))) {
		data[addr] = v;
		DISPATCH_PURE(2, ip + 2);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, v);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 2) << 1);
}

op_ld_plain: {
	uint8_t d = ip->d, reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	if (likely(FAST_RAM_READ_OK(addr))) {
		data[d] = data[addr];
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[d] = _avr_get_ram_slow(avr, addr);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_ld_postinc: {
	uint8_t d = ip->d, reg = ip->r;
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	uint16_t next = addr + 1;
	if (likely(FAST_RAM_READ_OK(addr))) {
		uint8_t vd = data[addr];
		data[reg + 1] = next >> 8;
		data[reg] = next;
		data[d] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t vd = _avr_get_ram_slow(avr, addr);
	data[reg + 1] = next >> 8;
	data[reg] = next;
	data[d] = vd;
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_ld_predec: {
	uint8_t d = ip->d, reg = ip->r;
	uint16_t addr = ((data[reg + 1] << 8) | data[reg]) - 1;
	if (likely(FAST_RAM_READ_OK(addr))) {
		uint8_t vd = data[addr];
		data[reg + 1] = addr >> 8;
		data[reg] = addr;
		data[d] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	uint8_t vd = _avr_get_ram_slow(avr, addr);
	data[reg + 1] = addr >> 8;
	data[reg] = addr;
	data[d] = vd;
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_st_plain: {
	uint8_t reg = ip->r, vd = data[ip->d];
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	if (likely(FAST_RAM_WRITE_OK(addr))) {
		data[addr] = vd;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_st_postinc: {
	uint8_t reg = ip->r, vd = data[ip->d];
	uint16_t addr = (data[reg + 1] << 8) | data[reg];
	uint16_t next = addr + 1;
	if (likely(FAST_RAM_WRITE_OK(addr))) {
		data[addr] = vd;
		data[reg + 1] = next >> 8;
		data[reg] = next;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	data[reg + 1] = next >> 8;
	data[reg] = next;
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_st_predec: {
	uint8_t reg = ip->r, vd = data[ip->d];
	uint16_t addr = ((data[reg + 1] << 8) | data[reg]) - 1;
	if (likely(FAST_RAM_WRITE_OK(addr))) {
		data[addr] = vd;
		data[reg + 1] = addr >> 8;
		data[reg] = addr;
		DISPATCH_PURE(2, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_ram_slow(avr, addr, vd);
	data[reg + 1] = addr >> 8;
	data[reg] = addr;
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_pop: {
	uint8_t d = ip->d;
	if (likely(fast_sp)) {
		uint16_t sp = (data[R_SPL] | (data[R_SPH] << 8)) + 1;
		if (likely(sp > ioend && sp <= ramend)) {
			data[d] = data[sp];
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(2, ip + 1);
		}
	}
	SYNC_BEFORE_CALL();
	data[d] = _avr_pop8_slow(avr);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_push: {
	uint8_t vd = data[ip->d];
	if (likely(fast_sp)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(FAST_RAM_WRITE_OK(sp))) {
			data[sp] = vd;
			sp--;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(2, ip + 1);
		}
	}
	SYNC_BEFORE_CALL();
	_avr_push8_slow(avr, vd);
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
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
	uint32_t target_w = ip->imm32;
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(FAST_SP_PUSH2_OK(sp))) {
			uint16_t ret_word = (uint16_t)((ip + 2) - base);
			data[sp] = (uint8_t)ret_word;
			data[sp - 1] = (uint8_t)(ret_word >> 8);
			sp -= 2;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(4, base + target_w);
		}
	}
	avr_flashaddr_t ret_pc = (uint32_t)((ip + 2) - base) << 1;
	SYNC_BEFORE_CALL();
	int pushed = _avr_push_addr(avr, ret_pc);
	DISPATCH_AFTER_CALL(2 + pushed, (avr_flashaddr_t)target_w << 1);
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
	uint8_t io = ip->r, io_idx = io - 32;
	uint8_t bit = (uint8_t)ip->imm, mask = ip->d;
	SYNC_BEFORE_CALL();
	if (unlikely(avr->bit_io[io_idx].c &&
				 avr->bit_io[io_idx].c(avr, bit, 0, avr->bit_io[io_idx].param))) {
		/* handled by bit_io callback */
	} else {
		uint8_t res = _avr_get_ram_slow(avr, io) & ~mask;
		_avr_set_io_slow(avr, io, res);
	}
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_sbic: {
	uint8_t io = ip->r, mask = ip->d;
	int skip = ip->imm;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (!(data[io] & mask))
			DISPATCH_PURE(skip, ip + skip);
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	if (!(_avr_get_ram_slow(avr, io) & mask))
		DISPATCH_AFTER_CALL(skip, (avr_flashaddr_t)(cur_w + skip) << 1);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_sbi: {
	uint8_t io = ip->r, io_idx = io - 32;
	uint8_t bit = (uint8_t)ip->imm, mask = ip->d;
	SYNC_BEFORE_CALL();
	if (unlikely(avr->bit_io[io_idx].c &&
				 avr->bit_io[io_idx].c(avr, bit, 1, avr->bit_io[io_idx].param))) {
		/* handled by bit_io callback */
	} else {
		uint8_t res = _avr_get_ram_slow(avr, io) | mask;
		_avr_set_io_slow(avr, io, res);
	}
	DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_sbis: {
	uint8_t io = ip->r, mask = ip->d;
	int skip = ip->imm;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (data[io] & mask)
			DISPATCH_PURE(skip, ip + skip);
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	if (_avr_get_ram_slow(avr, io) & mask)
		DISPATCH_AFTER_CALL(skip, (avr_flashaddr_t)(cur_w + skip) << 1);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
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
	uint8_t d = ip->d, io = ip->r;
	if (likely(io != R_SREG && !avr->io[io - 32].r.c && !has_gdb)) {
		data[d] = data[io];
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	data[d] = _avr_get_ram_slow(avr, io);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_out: {
	uint8_t io = ip->r, v = data[ip->d];
	if (likely(io != R_SREG && !avr->io[io - 32].w.c &&
			   !avr->io[io - 32].irq && !has_sram_tp)) {
		data[io] = v;
		DISPATCH_PURE(1, ip + 1);
	}
	SYNC_BEFORE_CALL();
	_avr_set_io_slow(avr, io, v);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_rjmp:
	/*
	 * "rjmp .-2" with interrupts off: return after this one iteration, so
	 * avr_callback_run_*() quits on this cycle (JMP_TO_SELF()) instead of
	 * spinning out the rest of the batch.
	 */
	if (unlikely(ip->imm32 == (uint32_t)(ip - base)) && !sreg[S_I]) {
		rem -= 2;
		avr->pc = (uint32_t)(ip - base) << 1;
		avr->cycle = end_cycle - (avr_cycle_count_t)rem;
		exit_next_pc = avr->pc;
		goto slice_done;
	}
	DISPATCH_PURE(2, base + ip->imm32);

op_rcall: {
	uint32_t target_w = ip->imm32;
	if (likely(fast_sp && avr->address_size == 2)) {
		uint16_t sp = data[R_SPL] | (data[R_SPH] << 8);
		if (likely(FAST_SP_PUSH2_OK(sp))) {
			uint16_t ret_word = (uint16_t)((ip + 1) - base);
			data[sp] = (uint8_t)ret_word;
			data[sp - 1] = (uint8_t)(ret_word >> 8);
			sp -= 2;
			data[R_SPL] = sp;
			data[R_SPH] = sp >> 8;
			DISPATCH_PURE(3, base + target_w);
		}
	}
	avr_flashaddr_t ret_pc = (uint32_t)((ip + 1) - base) << 1;
	SYNC_BEFORE_CALL();
	int pushed = _avr_push_addr(avr, ret_pc);
	DISPATCH_AFTER_CALL(1 + pushed, (avr_flashaddr_t)target_w << 1);
}

op_ldi:
	data[ip->d] = ip->r;
	DISPATCH_PURE(1, ip + 1);

op_brbs:
	if (sreg[ip->d])
		DISPATCH_PURE(2, base + ip->imm32);
	DISPATCH_PURE(1, ip + 1);

op_brbc:
	if (!sreg[ip->d])
		DISPATCH_PURE(2, base + ip->imm32);
	DISPATCH_PURE(1, ip + 1);

op_bld: {
	uint8_t vd = data[ip->d], mask = ip->r;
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
	DISPATCH_SKIP_RJMP_NOT_TAKEN();

op_sbrs_rjmp:
	if (data[ip->d] & ip->r)
		DISPATCH_PURE(2, ip + 2);
	DISPATCH_SKIP_RJMP_NOT_TAKEN();

op_sbic_rjmp: {
	uint8_t io = ip->r, mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (!(data[io] & mask))
			DISPATCH_PURE(2, ip + 2);
		DISPATCH_SKIP_RJMP_NOT_TAKEN();
	}
	SYNC_BEFORE_CALL();
	if (!(_avr_get_ram_slow(avr, io) & mask))
		DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 2) << 1);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
}

op_sbis_rjmp: {
	uint8_t io = ip->r, mask = ip->d;
	if (likely(!avr->io[io - 32].r.c && !has_gdb)) {
		if (data[io] & mask)
			DISPATCH_PURE(2, ip + 2);
		DISPATCH_SKIP_RJMP_NOT_TAKEN();
	}
	SYNC_BEFORE_CALL();
	if (_avr_get_ram_slow(avr, io) & mask)
		DISPATCH_AFTER_CALL(2, (avr_flashaddr_t)(cur_w + 2) << 1);
	DISPATCH_AFTER_CALL(1, (avr_flashaddr_t)(cur_w + 1) << 1);
}

#define DEF_CPI_BR(lbl, cond) \
lbl: { \
	uint8_t vh = data[ip->d], k = ip->r, res = vh - k; \
	_avr_flags_sub_zns(avr, res, vh, k); \
	DISPATCH_FUSED_BR(1, cond); \
}

#define DEF_CP_BR(lbl, cond) \
lbl: { \
	uint8_t vd = data[ip->d], vr = data[ip->r], res = vd - vr; \
	_avr_flags_sub_zns(avr, res, vd, vr); \
	DISPATCH_FUSED_BR(1, cond); \
}

#define DEF_SUBI_BR(lbl, cond) \
lbl: { \
	uint8_t vh = data[ip->d], k = ip->r, res = vh - k; \
	data[ip->d] = res; \
	_avr_flags_sub_zns(avr, res, vh, k); \
	DISPATCH_FUSED_BR(1, cond); \
}

#define DEF_DEC_BR(lbl, cond) \
lbl: { \
	uint8_t res = data[ip->d] - 1; \
	data[ip->d] = res; \
	sreg[S_V] = res == 0x7f; \
	_avr_flags_zns(avr, res); \
	DISPATCH_FUSED_BR(1, cond); \
}

#define DEF_SBIW_BR(lbl, cond) \
lbl: { \
	uint8_t p = ip->d, k = ip->r; \
	uint16_t vp = data[p] | (data[p + 1] << 8), res = vp - k; \
	data[p + 1] = res >> 8; \
	data[p] = res; \
	sreg[S_V] = ((vp & ~res) >> 15) & 1; \
	sreg[S_C] = ((res & ~vp) >> 15) & 1; \
	_avr_flags_zns16(avr, res); \
	DISPATCH_FUSED_BR(2, cond); \
}

#define DEF_TST_BR(lbl, cond) \
lbl: { \
	uint8_t res = data[ip->d]; \
	_avr_flags_znv0s(avr, res); \
	DISPATCH_FUSED_BR(1, cond); \
}

#define DEF_ANDI_BR(lbl, cond) \
lbl: { \
	uint8_t res = data[ip->d] & ip->r; \
	data[ip->d] = res; \
	_avr_flags_znv0s(avr, res); \
	DISPATCH_FUSED_BR(1, cond); \
}

DEF_CPI_BR(op_cpi_brne,   res != 0)
DEF_CPI_BR(op_cpi_breq,   res == 0)
DEF_CPI_BR(op_cpi_brcs,   vh < k)
DEF_CPI_BR(op_cpi_brcc,   vh >= k)
DEF_SUBI_BR(op_subi_brne, res != 0)
DEF_SUBI_BR(op_subi_breq, res == 0)
DEF_DEC_BR(op_dec_brne,   res != 0)
DEF_DEC_BR(op_dec_breq,   res == 0)
DEF_SBIW_BR(op_sbiw_brne, res != 0)
DEF_SBIW_BR(op_sbiw_breq, res == 0)
DEF_TST_BR(op_tst_breq,   res == 0)
DEF_TST_BR(op_tst_brne,   res != 0)
DEF_CP_BR(op_cp_brne,     res != 0)
DEF_CP_BR(op_cp_breq,     res == 0)
DEF_CP_BR(op_cp_brcs,     vd < vr)
DEF_CP_BR(op_cp_brcc,     vd >= vr)
DEF_ANDI_BR(op_andi_breq, res == 0)
DEF_ANDI_BR(op_andi_brne, res != 0)

#undef DEF_CPI_BR
#undef DEF_CP_BR
#undef DEF_SUBI_BR
#undef DEF_DEC_BR
#undef DEF_SBIW_BR
#undef DEF_TST_BR
#undef DEF_ANDI_BR

op_add_adc: {
	uint8_t d1 = ip->d, r1 = ip->r;
	uint8_t vd1 = data[d1], vr1 = data[r1];
	uint16_t sum1 = (uint16_t)vd1 + (uint16_t)vr1;
	data[d1] = (uint8_t)sum1;
	if (unlikely(rem <= 1)) {
		_avr_flags_add_zns(avr, (uint8_t)sum1, vd1, vr1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = ip->imm;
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
	uint16_t p2 = ip->imm;
	uint8_t d2 = p2 & 0xff, k2 = p2 >> 8;
	uint8_t vh2 = data[d2];
	uint8_t res2 = vh2 - k2 - (vh1 < k1);
	data[d2] = res2;
	_avr_flags_sub_pair(avr, res1, res2, vh2, k2);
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
		if (likely(FAST_SP_PUSH2_OK(sp))) {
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

op_ldi_ldi: {
	data[ip->d] = ip->r;
	if (unlikely(rem <= 1))
		DISPATCH_PURE(1, ip + 1);
	uint16_t p2 = ip->imm;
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
	uint16_t p2 = ip->imm;
	uint8_t d2 = p2 & 0xff, r2 = p2 >> 8;
	uint8_t vd2 = data[d2], vr2 = data[r2];
	uint8_t res2 = vd2 - vr2 - (vd1 < vr1);
	data[d2] = res2;
	_avr_flags_sub_pair(avr, res1, res2, vd2, vr2);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_cp_cpc: {
	uint8_t vd1 = data[ip->d], vr1 = data[ip->r];
	uint8_t res1 = vd1 - vr1;
	if (unlikely(rem <= 1)) {
		_avr_flags_sub_zns(avr, res1, vd1, vr1);
		DISPATCH_PURE(1, ip + 1);
	}
	uint16_t p2 = ip->imm;
	uint8_t vd2 = data[p2 & 0xff], vr2 = data[p2 >> 8];
	uint8_t res2 = vd2 - vr2 - (vd1 < vr1);
	_avr_flags_sub_pair(avr, res1, res2, vd2, vr2);
	DISPATCH_FUSED(2, ip + 2, ip + 1);
}

op_invalid:
	SYNC_BEFORE_CALL();
	_avr_invalid_opcode(avr);
	DISPATCH_AFTER_CALL(1, avr->pc);

op_oob:
	avr->pc = (uint32_t)(ip - base) << 1;
	avr->cycle = end_cycle - (avr_cycle_count_t)rem;
	crash(avr);
	return 0;

slice_done:
	if (!batched)
		return exit_next_pc;
	avr->pc = exit_next_pc;
#if CONFIG_SIMAVR_TRACE
	if (unlikely(avr->trace))
		avr_dump_state(avr);
#endif
	{
		avr_cycle_count_t prev_cycle = avr->cycle;
		if (avr->cycle >= avr->next_timer_cycle)
			avr_cycle_timer_process(avr);
		if (unlikely(avr->batch_end_cycle == 0 || avr->cycle < prev_cycle))
			return avr->pc;

		if (unlikely(!sreg[S_I] && avr->state == cpu_Running &&
					 avr->pc <= avr->flashend && JMP_TO_SELF(avr))) {
			_avr_gracefully_quit(avr, "rjmp .-2 with interrupts off");
			return avr->pc;
		}

		if (unlikely(avr->state != cpu_Running))
			return avr->pc;

		if (avr->interrupt_state) {
			if (unlikely(avr->interrupt_state < 0)) {
				if (likely(sreg[S_I])) {
					if (++avr->interrupt_state == 0)
						avr->interrupt_state = (int8_t)avr_has_pending_interrupts(avr);
				}
			} else if (likely(sreg[S_I])) {
				avr_service_interrupts(avr);
			}
		}

		if (unlikely(avr->state != cpu_Running || avr->gdb != NULL ||
					 _AVR_TRACE_ACTIVE(avr) ||
					 avr->bin_trace != bin_trace ||
					 avr->decode_cache != base ||
					 (avr->sram_tracepoint_count != 0) != has_sram_tp ||
					 FAST_SP_NOW() != fast_sp ||
					 avr->run_cycle_limit <= 1))
			return avr->pc;

		if (unlikely(tracked_limit && avr->run_cycle_limit != tracked_limit)) {
			tracked_limit = avr->run_cycle_limit;
			avr->batch_tracked_limit = tracked_limit;
			batch_end = start_cycle + tracked_limit;
			if (batch_end < start_cycle)
				batch_end = UINT64_MAX - 1;
			avr->batch_end_cycle = batch_end;
		}

		if (avr->cycle >= batch_end)
			return avr->pc;

		if (unlikely(avr->pc >= avr->flashend)) {
			crash(avr);
			return 0;
		}

		raw_rem = _avr_batch_slice_cycles(avr, batch_end);
		if (unlikely(raw_rem > (1ULL << 60)))
			raw_rem = (1ULL << 60);
		avr->run_cycle_count = raw_rem;
		rem = (int64_t)raw_rem;
		end_cycle = avr->cycle + raw_rem;
		ip = base + (avr->pc >> 1);
		goto jit_reenter;
	}

#undef FAST_SP_NOW
#undef FAST_RAM_READ_OK
#undef FAST_RAM_WRITE_OK
#undef FAST_SP_PUSH2_OK
#undef RECORD_BIN_TRACE
#undef DISPATCH_PURE
#undef DISPATCH_FUSED
#undef DISPATCH_FUSED_BR
#undef DISPATCH_SKIP_RJMP_NOT_TAKEN
#undef SYNC_BEFORE_CALL
#undef DISPATCH_AFTER_CALL
}

avr_flashaddr_t
avr_run_one(avr_t * avr)
{
	return _avr_run_fast(avr, 0, 0, 0);
}

void
avr_core_run_batch(avr_t * avr, avr_cycle_count_t batch_end,
				   avr_cycle_count_t tracked_limit)
{
	avr->pc = _avr_run_fast(avr, 1, batch_end, tracked_limit);
}

#endif /* SIMAVR_USE_THREADED_CORE */
