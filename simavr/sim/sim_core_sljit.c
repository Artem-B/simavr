/*
	SPDX-License-Identifier: GPL-3.0-or-later

	sim_core_sljit.c

	Optional portable SLJIT basic-block / superblock micro-JIT for simavr.
	Enabled via SIMAVR_CORE=sljit when CONFIG_SIMAVR_TRACE is disabled.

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
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_core.h"
#include "sim_jit.h"
#include "avr_watchdog.h"

#if SIMAVR_HAVE_JIT

#include "sljitLir.h"

#define JIT_MAX_BLK_INS    64
#define JIT_MAX_WORK       64
#define JIT_MAX_BATCH_J    256
#define JIT_MAX_SIDE_EXITS (JIT_MAX_BLK_INS * 2 + 4)

/* SREG flag bit masks */
#define FL_C (1u << S_C)
#define FL_Z (1u << S_Z)
#define FL_N (1u << S_N)
#define FL_V (1u << S_V)
#define FL_S (1u << S_S)
#define FL_H (1u << S_H)
#define FL_T (1u << S_T)
#define FL_ALU_ALL  (FL_C | FL_Z | FL_N | FL_V | FL_S | FL_H)
#define FL_LOGICAL  (FL_Z | FL_N | FL_V | FL_S)
#define FL_SHIFT    (FL_C | FL_Z | FL_N | FL_V | FL_S)

/* Portable SLJIT register assignment (all targets guarantee >= 12 regs, >= 6 saved) */
#define REG_AVR   SLJIT_S0
#define REG_DATA  SLJIT_S1
#define REG_SREG  SLJIT_S2
#define REG_REM   SLJIT_S3
#define REG_BLKS  SLJIT_S4
#define REG_CTX   SLJIT_S5

#define JIT_NUM_SAVED   6
#if (SLJIT_NUMBER_OF_REGISTERS - JIT_NUM_SAVED) > 8
#define JIT_NUM_SCRATCH 8
#else
#define JIT_NUM_SCRATCH (SLJIT_NUMBER_OF_REGISTERS - JIT_NUM_SAVED)
#endif

#if (JIT_NUM_SCRATCH - 3) > 5
#define JIT_MAX_PROMOTED 5
#elif (JIT_NUM_SCRATCH - 3) > 0
#define JIT_MAX_PROMOTED (JIT_NUM_SCRATCH - 3)
#else
#define JIT_MAX_PROMOTED 0
#endif

typedef struct jit_ctx_t {
	avr_t *              avr;
	uint8_t *            data;
	uint8_t *            sreg;
	void **              blocks;
	void *               entry;
	sljit_sw             rem;
	uint32_t             exit_word;
	avr_jit_run_args_t * args;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
	int64_t              rem_excess;
#endif
} jit_ctx_t;

typedef sljit_uw (SLJIT_FUNC *jit_trampoline_fn)(jit_ctx_t * ctx);

typedef struct jit_reloc_t {
	sljit_uw jump_addr;
	sljit_sw exec_offset;
	uint32_t target_word;
} jit_reloc_t;

typedef struct avr_jit_state_t {
	avr_jit_head_t    head;         /* MUST be first (read by avr_jit_should_try) */
	void **           blocks;       /* flash_words + 1 pointers to compiled blocks */
	void **           chunks;       /* generated SLJIT code chunks to free on invalidate */
	uint32_t          chunk_count;
	uint32_t          chunk_cap;
	jit_reloc_t *     relocs;
	uint32_t          reloc_count;
	uint32_t          reloc_cap;
	jit_trampoline_fn trampoline;
	void *            trampoline_code;
	void *            slice_stub;
	uint32_t          sram_store_min; /* lowest pure SRAM addr without register IRQs */
	int               fast_sp;
	int               executing;
	int               pending_invalidate;
	int               deadline_changed;
} avr_jit_state_t;

typedef struct batch_blk_t {
	uint32_t             word_pc;
	struct sljit_label * label;
} batch_blk_t;

typedef struct batch_jmp_t {
	struct sljit_jump *  jump;
	uint32_t             target_word;
} batch_jmp_t;

typedef struct side_exit_t {
	struct sljit_jump *  jump;
	uint32_t             cyc_so_far;
	uint32_t             word_pc;
} side_exit_t;

typedef struct jit_emit_t {
	struct sljit_compiler * C;
	const int8_t *          gpr_map; /* maps AVR r0..r31 -> SLJIT_R3.. or -1 */
	batch_blk_t *           batch_blks;
	uint32_t                batch_blk_n;
	batch_jmp_t *           batch_jmps;
	uint32_t                batch_jmp_n;
	uint32_t                batch_jmp_cap;
	side_exit_t             side_exits[JIT_MAX_SIDE_EXITS];
	uint32_t                side_exit_n;
	int                     oom;
} jit_emit_t;

enum {
	DPAT_NONE = 0,
	DPAT_SKIP1,     /* skip next single pure instruction */
	DPAT_SKIP_RJMP, /* skip over RJMP around pure arm */
	DPAT_BRANCH,    /* BRBS/BRBC over pure arm */
};

enum {
	FUSE_NONE = 0,
	FUSE_Z,        /* R0 holds masked 8/16-bit result: Z=1 iff R0 == 0 */
	FUSE_SUB_C,    /* R2 holds signed diff: C=1 iff R2 < 0 */
	FUSE_ADD_C8,   /* R2 holds 8-bit sum: C=1 iff R2 >= 256 */
	FUSE_ADD_C16,  /* R2 holds 16-bit sum: C=1 iff R2 >= 65536 */
	FUSE_N8,       /* R0 holds 8-bit result: N=1 iff R0 >= 128 */
	FUSE_N16,      /* R0 holds 16-bit result: N=1 iff R0 >= 32768 */
};

static inline uint16_t read_flash16(avr_t * avr, avr_flashaddr_t pc) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	uint16_t v;
	memcpy(&v, &avr->flash[pc], sizeof(v));
	return v;
#else
	return (uint16_t)(avr->flash[pc] | (avr->flash[pc + 1] << 8));
#endif
}

static inline int is_insn_32bit(avr_t * avr, avr_flashaddr_t pc) {
	uint16_t o = read_flash16(avr, pc) & 0xfe0f;
	return o == 0x9200 || o == 0x9000 ||
		   o == 0x940c || o == 0x940d || o == 0x940e || o == 0x940f;
}

static inline avr_flashaddr_t wrap_flash(avr_t * avr, avr_flashaddr_t pc) {
	if (likely(((avr->flashend + 1) & avr->flashend) == 0))
		return pc & avr->flashend;
	return pc % (avr->flashend + 1);
}

/* ============================================================================
 * Low-level SLJIT emission helpers
 * ============================================================================ */

static inline void emit_ld_gpr(jit_emit_t * e, sljit_s32 dst, uint16_t addr) {
	if (addr < 32 && e->gpr_map && e->gpr_map[addr] >= 0) {
		sljit_s32 h = e->gpr_map[addr];
		if (h != dst)
			sljit_emit_op1(e->C, SLJIT_MOV32, dst, 0, h, 0);
		return;
	}
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, dst, 0, SLJIT_MEM1(REG_DATA), (sljit_sw)addr);
}

static inline void emit_st_gpr(jit_emit_t * e, sljit_s32 src, uint16_t addr) {
	if (addr < 32 && e->gpr_map && e->gpr_map[addr] >= 0) {
		sljit_s32 h = e->gpr_map[addr];
		sljit_emit_op1(e->C, SLJIT_MOV32_U8, h, 0, src, 0);
		return;
	}
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), (sljit_sw)addr, src, 0);
}

static inline void emit_st_gpr_imm8(jit_emit_t * e, uint16_t addr, uint8_t imm) {
	if (addr < 32 && e->gpr_map && e->gpr_map[addr] >= 0) {
		sljit_emit_op1(e->C, SLJIT_MOV32, e->gpr_map[addr], 0, SLJIT_IMM, imm);
		return;
	}
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), (sljit_sw)addr, SLJIT_IMM, imm);
}

/* Load 16-bit little-endian register pair into word-sized dst (0..65535); may clobber tmp. */
static inline void emit_ld16_gpr(jit_emit_t * e, sljit_s32 dst, uint16_t addr, sljit_s32 tmp) {
#if defined(SLJIT_LITTLE_ENDIAN) && SLJIT_LITTLE_ENDIAN
#if defined(SLJIT_UNALIGNED) && SLJIT_UNALIGNED
	(void)tmp;
	sljit_emit_op1(e->C, SLJIT_MOV_U16, dst, 0, SLJIT_MEM1(REG_DATA), (sljit_sw)addr);
	return;
#else
	if ((addr & 1) == 0) {
		(void)tmp;
		sljit_emit_op1(e->C, SLJIT_MOV_U16, dst, 0, SLJIT_MEM1(REG_DATA), (sljit_sw)addr);
		return;
	}
#endif
#endif
	sljit_emit_op1(e->C, SLJIT_MOV_U8, dst, 0, SLJIT_MEM1(REG_DATA), (sljit_sw)addr);
	sljit_emit_op1(e->C, SLJIT_MOV_U8, tmp, 0, SLJIT_MEM1(REG_DATA), (sljit_sw)(addr + 1));
	sljit_emit_op2(e->C, SLJIT_SHL, tmp, 0, tmp, 0, SLJIT_IMM, 8);
	sljit_emit_op2(e->C, SLJIT_OR, dst, 0, dst, 0, tmp, 0);
}

/* Store low 16 bits of src (32-bit if is32, word-sized otherwise) to register pair; may clobber tmp. */
static inline void emit_st16_gpr(jit_emit_t * e, sljit_s32 src, uint16_t addr,
								 sljit_s32 tmp, int is32) {
#if defined(SLJIT_LITTLE_ENDIAN) && SLJIT_LITTLE_ENDIAN
#if defined(SLJIT_UNALIGNED) && SLJIT_UNALIGNED
	(void)tmp;
	sljit_emit_op1(e->C, is32 ? SLJIT_MOV32_U16 : SLJIT_MOV_U16,
				   SLJIT_MEM1(REG_DATA), (sljit_sw)addr, src, 0);
	return;
#else
	if ((addr & 1) == 0) {
		(void)tmp;
		sljit_emit_op1(e->C, is32 ? SLJIT_MOV32_U16 : SLJIT_MOV_U16,
					   SLJIT_MEM1(REG_DATA), (sljit_sw)addr, src, 0);
		return;
	}
#endif
#endif
	sljit_s32 mov8 = is32 ? SLJIT_MOV32_U8 : SLJIT_MOV_U8;
	sljit_emit_op1(e->C, mov8, SLJIT_MEM1(REG_DATA), (sljit_sw)addr, src, 0);
	sljit_emit_op2(e->C, is32 ? SLJIT_LSHR32 : SLJIT_LSHR, tmp, 0, src, 0, SLJIT_IMM, 8);
	sljit_emit_op1(e->C, mov8, SLJIT_MEM1(REG_DATA), (sljit_sw)(addr + 1), tmp, 0);
}

static inline void emit_st_sreg_imm(jit_emit_t * e, uint8_t bit, uint8_t val) {
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), (sljit_sw)bit, SLJIT_IMM, val);
}

/*
 * Jump taken if avr->interrupts.pending is non-empty, i.e.
 * avr_has_pending_interrupts(avr) != 0 (clobbers t0, t1).
 */
typedef char jit_pending_cursor_size_check[
	(sizeof(((avr_t *)0)->interrupts.pending.read) <= 2 &&
	 sizeof(((avr_t *)0)->interrupts.pending.read) ==
	 sizeof(((avr_t *)0)->interrupts.pending.write)) ? 1 : -1];

static inline struct sljit_jump * emit_irq_pending_jump(jit_emit_t * e, sljit_s32 t0, sljit_s32 t1) {
	sljit_s32 mv = (sizeof(((avr_t *)0)->interrupts.pending.read) == 1) ?
		SLJIT_MOV32_U8 : SLJIT_MOV32_U16;
	sljit_emit_op1(e->C, mv, t0, 0, SLJIT_MEM1(REG_AVR),
				   (sljit_sw)offsetof(avr_t, interrupts.pending.read));
	sljit_emit_op1(e->C, mv, t1, 0, SLJIT_MEM1(REG_AVR),
				   (sljit_sw)offsetof(avr_t, interrupts.pending.write));
	return sljit_emit_cmp(e->C, SLJIT_NOT_EQUAL | SLJIT_32, t0, 0, t1, 0);
}

static inline void emit_sreg_z(jit_emit_t * e, sljit_s32 reg, sljit_s32 tmp) {
	sljit_emit_op2u(e->C, SLJIT_SUB32 | SLJIT_SET_Z, reg, 0, SLJIT_IMM, 0);
	sljit_emit_op_flags(e->C, SLJIT_MOV32, tmp, 0, SLJIT_EQUAL);
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_Z, tmp, 0);
}

static inline void emit_sreg_bit(jit_emit_t * e, sljit_s32 src, int shift, int mask1,
								 uint8_t bit, sljit_s32 tmp) {
	sljit_s32 cur = src;
	if (shift > 0) {
		sljit_emit_op2(e->C, SLJIT_LSHR32, tmp, 0, cur, 0, SLJIT_IMM, shift);
		cur = tmp;
	}
	if (mask1) {
		sljit_emit_op2(e->C, SLJIT_AND32, tmp, 0, cur, 0, SLJIT_IMM, 1);
		cur = tmp;
	}
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), (sljit_sw)bit, cur, 0);
}

static inline void emit_sub_rem(jit_emit_t * e, int32_t cyc) {
	if (cyc > 0)
		sljit_emit_op2(e->C, SLJIT_SUB, REG_REM, 0, REG_REM, 0, SLJIT_IMM, cyc);
}

static inline int jit_fast_sp_now(const avr_t * avr) {
	avr_io_addr_t sp_io = AVR_DATA_TO_IO(R_SPL);
	return !avr->io[sp_io].w.c && !avr->io[sp_io].irq &&
		   !avr->io[sp_io + 1].w.c && !avr->io[sp_io + 1].irq;
}

static inline void emit_store_ctx_field(struct sljit_compiler * C, sljit_s32 op,
										sljit_sw offset, sljit_s32 src, sljit_s32 tmp) {
#if defined(SLJIT_CONFIG_X86_32) && SLJIT_CONFIG_X86_32
	sljit_emit_op1(C, SLJIT_MOV, tmp, 0, REG_CTX, 0);
	sljit_emit_op1(C, op, SLJIT_MEM1(tmp), offset, src, 0);
#else
	(void)tmp;
	sljit_emit_op1(C, op, SLJIT_MEM1(REG_CTX), offset, src, 0);
#endif
}

static inline void emit_load_ctx_field(struct sljit_compiler * C, sljit_s32 op,
									   sljit_s32 dst, sljit_sw offset, sljit_s32 tmp) {
#if defined(SLJIT_CONFIG_X86_32) && SLJIT_CONFIG_X86_32
	sljit_emit_op1(C, SLJIT_MOV, tmp, 0, REG_CTX, 0);
	sljit_emit_op1(C, op, dst, 0, SLJIT_MEM1(tmp), offset);
#else
	(void)tmp;
	sljit_emit_op1(C, op, dst, 0, SLJIT_MEM1(REG_CTX), offset);
#endif
}

static inline void emit_exit_word(jit_emit_t * e, uint32_t word_pc) {
	emit_store_ctx_field(e->C, SLJIT_MOV, (sljit_sw)offsetof(jit_ctx_t, rem), REG_REM, SLJIT_R1);
	sljit_emit_return(e->C, SLJIT_MOV, SLJIT_IMM, (sljit_sw)word_pc);
}

static inline void emit_exit_reg(jit_emit_t * e, sljit_s32 reg) {
	sljit_s32 tmp = (reg == SLJIT_R1) ? SLJIT_R2 : SLJIT_R1;
	emit_store_ctx_field(e->C, SLJIT_MOV, (sljit_sw)offsetof(jit_ctx_t, rem), REG_REM, tmp);
	sljit_emit_return(e->C, SLJIT_MOV, reg, 0);
}

static inline void emit_slice_exit_word(jit_emit_t * e, avr_jit_state_t * jit, uint32_t word_pc) {
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R0, 0, SLJIT_IMM, (sljit_sw)word_pc);
	struct sljit_jump * j = sljit_emit_jump(e->C, SLJIT_JUMP);
	sljit_set_target(j, (sljit_uw)(uintptr_t)jit->slice_stub);
}

static inline void record_side_exit(jit_emit_t * e, struct sljit_jump * j,
									uint32_t cyc_so_far, uint32_t word_pc) {
	if (e->side_exit_n >= JIT_MAX_SIDE_EXITS) {
		e->oom = 1;
		return;
	}
	e->side_exits[e->side_exit_n].jump = j;
	e->side_exits[e->side_exit_n].cyc_so_far = cyc_so_far;
	e->side_exits[e->side_exit_n].word_pc = word_pc;
	e->side_exit_n++;
}

static void flush_side_exits(jit_emit_t * e) {
	struct sljit_label * prev_lbl = NULL;
	for (uint32_t i = 0; i < e->side_exit_n; i++) {
		if (i > 0 &&
			e->side_exits[i].word_pc == e->side_exits[i - 1].word_pc &&
			e->side_exits[i].cyc_so_far == e->side_exits[i - 1].cyc_so_far) {
			sljit_set_label(e->side_exits[i].jump, prev_lbl);
			continue;
		}
		prev_lbl = sljit_emit_label(e->C);
		sljit_set_label(e->side_exits[i].jump, prev_lbl);
		emit_sub_rem(e, (int32_t)e->side_exits[i].cyc_so_far);
		emit_exit_word(e, e->side_exits[i].word_pc);
	}
	e->side_exit_n = 0;
}

/* Jump if word-sized `reg` is outside [min_a, max_a] (clobbers SLJIT_R2). */
static inline struct sljit_jump * emit_range_check(jit_emit_t * e, sljit_s32 reg,
												   uint32_t min_a, uint32_t max_a) {
	uint32_t span = (max_a >= min_a) ? (max_a - min_a + 1) : 0;
	sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R2, 0, reg, 0, SLJIT_IMM, (sljit_sw)min_a);
	return sljit_emit_cmp(e->C, SLJIT_GREATER_EQUAL, SLJIT_R2, 0, SLJIT_IMM, (sljit_sw)span);
}

static inline struct sljit_label * find_batch_label(jit_emit_t * e, uint32_t word_pc) {
	for (uint32_t i = 0; i < e->batch_blk_n; i++) {
		if (e->batch_blks[i].word_pc == word_pc)
			return e->batch_blks[i].label;
	}
	return NULL;
}

static void work_enqueue(avr_jit_state_t * jit, uint32_t * work,
						 uint32_t * work_tail, uint32_t target_word) {
	if (target_word >= jit->head.flash_words ||
		jit->head.block_tried[target_word] != 0 || *work_tail >= JIT_MAX_WORK)
		return;
	for (uint32_t i = 0; i < *work_tail; i++) {
		if (work[i] == target_word)
			return;
	}
	work[(*work_tail)++] = target_word;
}

static void record_batch_jump(jit_emit_t * e, struct sljit_jump * j, uint32_t target_word) {
	if (e->batch_jmp_n >= e->batch_jmp_cap) {
		uint32_t ncap = e->batch_jmp_cap ? (e->batch_jmp_cap * 2) : JIT_MAX_BATCH_J;
		batch_jmp_t * nj = realloc(e->batch_jmps, ncap * sizeof(*nj));
		if (!nj) {
			e->oom = 1;
			return;
		}
		e->batch_jmps = nj;
		e->batch_jmp_cap = ncap;
	}
	e->batch_jmps[e->batch_jmp_n].jump = j;
	e->batch_jmps[e->batch_jmp_n].target_word = target_word;
	e->batch_jmp_n++;
}

static void emit_jump_target(jit_emit_t * e, avr_jit_state_t * jit,
							 uint32_t * work, uint32_t * work_tail,
							 uint32_t target_word) {
	if (target_word >= jit->head.flash_words) {
		emit_exit_word(e, jit->head.flash_words);
		return;
	}
	struct sljit_label * lbl = find_batch_label(e, target_word);
	if (lbl) {
		struct sljit_jump * j = sljit_emit_jump(e->C, SLJIT_JUMP);
		sljit_set_label(j, lbl);
		return;
	}
	if (jit->blocks[target_word]) {
		struct sljit_jump * j = sljit_emit_jump(e->C, SLJIT_JUMP);
		sljit_set_target(j, (sljit_uw)(uintptr_t)jit->blocks[target_word]);
		return;
	}
	if (jit->head.block_tried[target_word] == 2) {
		emit_exit_word(e, target_word);
		return;
	}
	work_enqueue(jit, work, work_tail, target_word);
	struct sljit_jump * j = sljit_emit_jump(e->C, SLJIT_JUMP | SLJIT_REWRITABLE_JUMP);
	record_batch_jump(e, j, target_word);
}

/* Indirect dispatch via jit->blocks[R0] (word-sized word PC in R0). */
static void emit_indirect_dispatch(jit_emit_t * e, uint32_t flash_words) {
	struct sljit_jump * j_oob = sljit_emit_cmp(
		e->C, SLJIT_GREATER_EQUAL, SLJIT_R0, 0, SLJIT_IMM, (sljit_sw)flash_words);
#if defined(SLJIT_CONFIG_X86_32) && SLJIT_CONFIG_X86_32
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R2, 0, REG_BLKS, 0);
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_MEM2(SLJIT_R2, SLJIT_R0), SLJIT_WORD_SHIFT);
#else
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_MEM2(REG_BLKS, SLJIT_R0), SLJIT_WORD_SHIFT);
#endif
	struct sljit_jump * j_null = sljit_emit_cmp(e->C, SLJIT_EQUAL, SLJIT_R1, 0, SLJIT_IMM, 0);
	sljit_emit_ijump(e->C, SLJIT_JUMP, SLJIT_R1, 0);

	struct sljit_label * lbl_oob = sljit_emit_label(e->C);
	sljit_set_label(j_oob, lbl_oob);
	emit_exit_word(e, flash_words);

	struct sljit_label * lbl_null = sljit_emit_label(e->C);
	sljit_set_label(j_null, lbl_null);
	emit_exit_reg(e, SLJIT_R0);
}

/* ============================================================================
 * Flag emission helpers (exact 8-bit & 16-bit AVR semantics on 32-bit SLJIT)
 * ============================================================================ */

/*
 * Emit ALU flags from:
 *   R0 = vd (0..255)
 *   R1 = vr (0..255)
 *   R2 = sum (0..511 if is_add) or diff (-256..255 if !is_add)
 * On exit:
 *   R2 is preserved (still sum/diff).
 *   If want_r0_res8 is non-zero, R0 holds (R2 & 0xff).
 */
static void emit_alu_flags(jit_emit_t * e, uint8_t live, int is_add, int is_carry_z, int want_r0_res8) {
	if (live & (FL_H | FL_V | FL_S)) {
		/* R1 = x = vd ^ vr; R0 = y = vd ^ res */
		sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R0, 0);
		sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R2, 0);
		if (live & (FL_V | FL_S)) {
			if (is_add) {
				sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, -1);
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				if (live & FL_H)
					sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, -1);
			} else {
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
			}
			/* R0 bit 7 = V, R1 = x, R2 = sum/diff */
		}
		if (live & FL_H) {
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R2, 0);
			emit_sreg_bit(e, SLJIT_R1, 4, 1, S_H, SLJIT_R1);
		}
		if (live & FL_V)
			emit_sreg_bit(e, SLJIT_R0, 7, 1, S_V, SLJIT_R1);
		if (live & FL_S) {
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R0, 0, SLJIT_R2, 0);
			emit_sreg_bit(e, SLJIT_R1, 7, 1, S_S, SLJIT_R1);
		}
	}
	if (live & FL_N)
		emit_sreg_bit(e, SLJIT_R2, 7, 1, S_N, SLJIT_R1);
	if (live & FL_C)
		emit_sreg_bit(e, SLJIT_R2, is_add ? 8 : 31, 0, S_C, SLJIT_R1);
	if ((live & FL_Z) || want_r0_res8) {
		sljit_emit_op2(e->C, SLJIT_AND32 | ((live & FL_Z) ? SLJIT_SET_Z : 0),
					   SLJIT_R0, 0, SLJIT_R2, 0, SLJIT_IMM, 0xff);
		if (live & FL_Z) {
			if (is_carry_z) {
				/* SLJIT_MOV32_U8 preserves flags from SLJIT_AND32 | SLJIT_SET_Z */
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R1, 0, SLJIT_MEM1(REG_SREG), S_Z);
				sljit_emit_op_flags(e->C, SLJIT_AND32, SLJIT_R1, 0, SLJIT_EQUAL);
			} else {
				sljit_emit_op_flags(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_EQUAL);
			}
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_Z, SLJIT_R1, 0);
		}
	}
}

/* Logical flags from R0 (0..255). Preserves R0. */
static void emit_logical_flags(jit_emit_t * e, uint8_t live) {
	if (live & FL_V)
		emit_st_sreg_imm(e, S_V, 0);
	if (live & (FL_N | FL_S)) {
		sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R1, 0, SLJIT_R0, 0, SLJIT_IMM, 7);
		if (live & FL_N)
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_N, SLJIT_R1, 0);
		if (live & FL_S)
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_S, SLJIT_R1, 0);
	}
	if (live & FL_Z)
		emit_sreg_z(e, SLJIT_R0, SLJIT_R1);
}

/* INC / DEC flags from R0 (0..255). ov_val is 0x80 for INC, 0x7f for DEC. Preserves R0. */
static void emit_incdec_flags(jit_emit_t * e, uint8_t live, uint8_t ov_val) {
	if (live & FL_Z)
		emit_sreg_z(e, SLJIT_R0, SLJIT_R1);
	if (live & (FL_V | FL_S)) {
		sljit_emit_op2u(e->C, SLJIT_SUB32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, ov_val);
		sljit_emit_op_flags(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_EQUAL);
		if (live & FL_V)
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_V, SLJIT_R1, 0);
	}
	if (live & (FL_N | FL_S)) {
		sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_IMM, 7);
		if (live & FL_N)
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_N, SLJIT_R2, 0);
		if (live & FL_S) {
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_R1, 0);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_S, SLJIT_R2, 0);
		}
	}
}

/* ADIW/SBIW flag emitter: R1 = vp, R2 = sum/diff, R0 = res16 (0..65535). Preserves R0 & R2. */
static void emit_adiw_flags_exact(jit_emit_t * e, uint8_t live, int is_add) {
	if (live & (FL_V | FL_S)) {
		if (is_add) {
			/* V = (~vp & res16) >> 15 */
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, -1);
			sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R0, 0);
		} else {
			/* V = (vp & ~res16) >> 15 == ((vp | res16) ^ res16) >> 15 */
			sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R0, 0);
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R0, 0);
		}
		sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 15);
		if (live & FL_V)
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_V, SLJIT_R1, 0);
		if (live & FL_S) {
			/* S = N ^ V; R1 holds V (0/1), R0 holds res16 (0..65535) */
			sljit_emit_op2(e->C, SLJIT_SHL32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 15);
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_R0, 0);
			emit_sreg_bit(e, SLJIT_R1, 15, 0, S_S, SLJIT_R1);
		}
	}
	if (live & FL_N)
		emit_sreg_bit(e, SLJIT_R0, 15, 0, S_N, SLJIT_R1);
	if (live & FL_C)
		emit_sreg_bit(e, SLJIT_R2, is_add ? 16 : 31, 0, S_C, SLJIT_R1);
	if (live & FL_Z)
		emit_sreg_z(e, SLJIT_R0, SLJIT_R1);
}

/* ============================================================================
 * AVR Instruction Decoder for JIT
 * ============================================================================ */

enum {
	JK_UNSUPPORTED = 0,
	JK_NOP,
	JK_ADD, JK_ADC, JK_SUB, JK_SBC, JK_CP, JK_CPC,
	JK_AND, JK_EOR, JK_OR, JK_MOV, JK_MOVW,
	JK_CPI, JK_SUBI, JK_SBCI, JK_ORI, JK_ANDI, JK_LDI,
	JK_COM, JK_NEG, JK_SWAP, JK_INC, JK_DEC, JK_ASR, JK_LSR, JK_ROR,
	JK_ADIW, JK_SBIW, JK_MUL, JK_MULS,
	JK_BLD, JK_BST, JK_SREG_BIT,
	JK_LDD_Z, JK_STD_Z, JK_LDD_Y, JK_STD_Y,
	JK_LD_X, JK_LD_XP, JK_LD_MX, JK_ST_X, JK_ST_XP, JK_ST_MX,
	JK_LD_YP, JK_LD_MY, JK_ST_YP, JK_ST_MY,
	JK_LD_ZP, JK_LD_MZ, JK_ST_ZP, JK_ST_MZ,
	JK_LDS, JK_STS, JK_LPM,
	JK_PUSH, JK_POP,
	JK_IN_FAST, JK_OUT_FAST, JK_IN_IO, JK_OUT_IO, JK_IN_SREG, JK_OUT_SREG,
	JK_CLI, JK_SEI, JK_SBI_FAST, JK_CBI_FAST, JK_SBI_IO, JK_CBI_IO, JK_WDR,
	JK_LDS_IO, JK_STS_IO,
	/* Terminators (must stay >= JK_RJMP, see is_terminator()) */
	JK_RJMP, JK_JMP, JK_RCALL, JK_CALL, JK_RET, JK_IJMP, JK_ICALL,
	JK_BRBS, JK_BRBC,
	JK_SBRC, JK_SBRS, JK_SBIC_FAST, JK_SBIS_FAST, JK_CPSE,
	JK_SBIC_IO, JK_SBIS_IO, JK_RETI,
};

typedef struct jins_t {
	uint8_t  kind;
	uint8_t  words;
	uint8_t  cycles;   /* body cycle count, or worst-case cycles for terminators */
	uint8_t  d;        /* dest GPR, SREG bit, or bit mask (SBIC/SBIS/SBI/CBI) */
	uint8_t  r;        /* src GPR, imm8, LDD/STD offset, IO data addr, or bit mask (SBRC/SBRS/BLD) */
	uint8_t  reads;    /* SREG flag mask read */
	uint8_t  writes;   /* SREG flag mask unconditionally written */
	uint8_t  live_out; /* SREG flag mask live after this instruction */
	uint16_t imm16;    /* LDS/STS addr, SBI/CBI bit index, or skip cycles (2/3) */
	uint32_t target;   /* branch/jump/call target word PC */
	uint32_t pc_word;  /* instruction word PC */
} jins_t;

static inline int is_terminator(uint8_t kind) {
	return kind >= JK_RJMP;
}

static inline int is_io_helper_ins(uint8_t kind) {
	return kind == JK_IN_IO || kind == JK_OUT_IO ||
		   kind == JK_SBI_IO || kind == JK_CBI_IO || kind == JK_WDR ||
		   kind == JK_LDS_IO || kind == JK_STS_IO;
}

static int decode_jins(avr_t * avr, avr_jit_state_t * jit, uint32_t w, jins_t * ins) {
	memset(ins, 0, sizeof(*ins));
	ins->pc_word = w;
	ins->words = 1;
	ins->cycles = 1;
	avr_flashaddr_t pc = w << 1;
	avr_flashaddr_t new_pc = pc + 2;
	uint16_t op = read_flash16(avr, pc);

	switch (op & 0xf000) {
		case 0x0000:
			if (op == 0x0000) { ins->kind = JK_NOP; return 1; }
			switch (op & 0xfc00) {
				case 0x0400:
					ins->kind = JK_CPC;
					ins->d = (op >> 4) & 0x1f;
					ins->r = ((op >> 5) & 0x10) | (op & 0xf);
					ins->reads = FL_C | FL_Z;
					ins->writes = FL_ALU_ALL & ~FL_Z;
					return 1;
				case 0x0800:
					ins->kind = JK_SBC;
					ins->d = (op >> 4) & 0x1f;
					ins->r = ((op >> 5) & 0x10) | (op & 0xf);
					ins->reads = FL_C | FL_Z;
					ins->writes = FL_ALU_ALL & ~FL_Z;
					return 1;
				case 0x0c00:
					ins->kind = JK_ADD;
					ins->d = (op >> 4) & 0x1f;
					ins->r = ((op >> 5) & 0x10) | (op & 0xf);
					ins->writes = FL_ALU_ALL;
					return 1;
			}
			switch (op & 0xff00) {
				case 0x0100:
					ins->kind = JK_MOVW;
					ins->d = ((op >> 4) & 0xf) << 1;
					ins->r = (op & 0xf) << 1;
					return 1;
				case 0x0200:
					ins->kind = JK_MULS;
					ins->d = 16 + ((op >> 4) & 0xf);
					ins->r = 16 + (op & 0xf);
					ins->cycles = 2;
					ins->writes = FL_C | FL_Z;
					return 1;
			}
			return 0;

		case 0x1000:
			ins->d = (op >> 4) & 0x1f;
			ins->r = ((op >> 5) & 0x10) | (op & 0xf);
			switch (op & 0xfc00) {
				case 0x1000:
					if (w + 1 >= jit->head.flash_words) return 0;
					ins->kind = JK_CPSE;
					ins->imm16 = is_insn_32bit(avr, new_pc) ? 3 : 2;
					ins->cycles = (uint8_t)ins->imm16;
					return 1;
				case 0x1400: ins->kind = JK_CP; ins->writes = FL_ALU_ALL; return 1;
				case 0x1800: ins->kind = JK_SUB; ins->writes = FL_ALU_ALL; return 1;
				case 0x1c00: ins->kind = JK_ADC; ins->reads = FL_C; ins->writes = FL_ALU_ALL; return 1;
			}
			return 0;

		case 0x2000:
			ins->d = (op >> 4) & 0x1f;
			ins->r = ((op >> 5) & 0x10) | (op & 0xf);
			switch (op & 0xfc00) {
				case 0x2000: ins->kind = JK_AND; ins->writes = FL_LOGICAL; return 1;
				case 0x2400: ins->kind = JK_EOR; ins->writes = FL_LOGICAL; return 1;
				case 0x2800: ins->kind = JK_OR;  ins->writes = FL_LOGICAL; return 1;
				case 0x2c00: ins->kind = JK_MOV; return 1;
			}
			return 0;

		case 0x3000:
			ins->kind = JK_CPI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			ins->writes = FL_ALU_ALL;
			return 1;
		case 0x4000:
			ins->kind = JK_SBCI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			ins->reads = FL_C | FL_Z;
			ins->writes = FL_ALU_ALL & ~FL_Z;
			return 1;
		case 0x5000:
			ins->kind = JK_SUBI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			ins->writes = FL_ALU_ALL;
			return 1;
		case 0x6000:
			ins->kind = JK_ORI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			ins->writes = FL_LOGICAL;
			return 1;
		case 0x7000:
			ins->kind = JK_ANDI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			ins->writes = FL_LOGICAL;
			return 1;

		case 0x8000:
		case 0xa000:
			ins->d = (op >> 4) & 0x1f;
			ins->r = ((op & 0x2000) >> 8) | ((op & 0x0c00) >> 7) | (op & 0x7);
			ins->cycles = 2;
			if (op & 0x0008)
				ins->kind = (op & 0x0200) ? JK_STD_Y : JK_LDD_Y;
			else
				ins->kind = (op & 0x0200) ? JK_STD_Z : JK_LDD_Z;
			return 1;

		case 0x9000:
			if ((op & 0xff0f) == 0x9408) {
				uint8_t b = (op >> 4) & 7;
				uint8_t val = (op & 0x0080) == 0;
				if (b == S_I) {
					ins->kind = val ? JK_SEI : JK_CLI;
					return 1;
				}
				ins->kind = JK_SREG_BIT;
				ins->d = b;
				ins->r = val;
				ins->writes = (uint8_t)(1u << b);
				return 1;
			}
			if (op == 0x9508) {
				if (!jit->fast_sp || avr->address_size != 2) return 0;
				ins->kind = JK_RET;
				ins->cycles = 4;
				return 1;
			}
			if (op == 0x9518) {
				/* RETI: in-JIT helper preserves avr_interrupt_reti() IRQs and running stack */
				ins->kind = JK_RETI;
				ins->cycles = (uint8_t)(2 + avr->address_size);
				return 1;
			}
			if (op == 0x9409) {
				if (avr->address_size != 2) return 0;
				ins->kind = JK_IJMP;
				ins->cycles = 2;
				return 1;
			}
			if (op == 0x9509) {
				if (!jit->fast_sp || avr->address_size != 2) return 0;
				ins->kind = JK_ICALL;
				ins->cycles = 3;
				return 1;
			}
			if (op == 0x95a8) {
				if (!avr->watchdog) return 0;
				ins->kind = JK_WDR;
				ins->cycles = 1;
				return 1;
			}
			if (op == 0x95c8) {
				ins->kind = JK_LPM; ins->d = 0; ins->r = 0; ins->cycles = 3;
				return 1;
			}
			switch (op & 0xfe0f) {
				case 0x9000: {
					if (w + 1 >= jit->head.flash_words) return 0;
					ins->kind = JK_LDS; ins->d = (op >> 4) & 0x1f;
					ins->imm16 = read_flash16(avr, new_pc);
					ins->words = 2; ins->cycles = 2;
					uint16_t a = ins->imm16;
					if (a > avr->ioend)
						return a <= avr->ramend;
					if (a < 32)
						return 1;           /* GPR: plain data[] load (self-loop promotion skips this GPR) */
					if (a >= MAX_IOs + 32)
						return 0;           /* undefined IO hole (e.g. mega2560): interpreter */
					if (a == R_SREG) {
						/* Same as IN SREG (r.c is never consulted for SREG reads) */
						ins->kind = JK_IN_SREG;
						ins->reads = 0x7f;
						return 1;
					}
					/* Same hook test as IN: only a read callback has side effects */
					if (avr->io[AVR_DATA_TO_IO(a)].r.c)
						ins->kind = JK_LDS_IO;
					return 1;
				}
				case 0x9200: {
					if (w + 1 >= jit->head.flash_words) return 0;
					ins->kind = JK_STS; ins->d = (op >> 4) & 0x1f;
					ins->imm16 = read_flash16(avr, new_pc);
					ins->words = 2; ins->cycles = 2;
					uint16_t a = ins->imm16;
					if (a > avr->ioend)
						return (a <= avr->ramend &&
								(a >= MAX_IOs + 32 || !avr->io[AVR_DATA_TO_IO(a)].irq));
					if (a < 32)
						return 1;           /* GPR: plain data[] store (self-loop promotion skips this GPR) */
					if (a >= MAX_IOs + 32)
						return 0;           /* undefined IO hole: interpreter logs an error */
					avr_io_addr_t io = AVR_DATA_TO_IO(a);
					if (a == R_SREG) {
						/* Same as OUT SREG */
						if (avr->io[io].w.c || avr->io[io].irq) return 0;
						ins->kind = JK_OUT_SREG;
						ins->writes = 0x7f;
						return 1;
					}
					/* Same hook test as OUT */
					if (avr->io[io].w.c || avr->io[io].irq)
						ins->kind = JK_STS_IO;
					return 1;
				}
				case 0x9004:
				case 0x9005:
					ins->kind = JK_LPM; ins->d = (op >> 4) & 0x1f;
					ins->r = op & 1; ins->cycles = 3;
					return 1;
				case 0x900c: ins->kind = JK_LD_X;  ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x900d: ins->kind = JK_LD_XP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x900e: ins->kind = JK_LD_MX; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x920c: ins->kind = JK_ST_X;  ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x920d: ins->kind = JK_ST_XP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x920e: ins->kind = JK_ST_MX; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9009: ins->kind = JK_LD_YP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x900a: ins->kind = JK_LD_MY; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9209: ins->kind = JK_ST_YP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x920a: ins->kind = JK_ST_MY; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9001: ins->kind = JK_LD_ZP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9002: ins->kind = JK_LD_MZ; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9201: ins->kind = JK_ST_ZP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9202: ins->kind = JK_ST_MZ; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x900f:
					if (!jit->fast_sp) return 0;
					ins->kind = JK_POP; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x920f:
					if (!jit->fast_sp) return 0;
					ins->kind = JK_PUSH; ins->d = (op >> 4) & 0x1f; ins->cycles = 2; return 1;
				case 0x9400: ins->kind = JK_COM;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_LOGICAL | FL_C; return 1;
				case 0x9401: ins->kind = JK_NEG;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_ALU_ALL; return 1;
				case 0x9402: ins->kind = JK_SWAP; ins->d = (op >> 4) & 0x1f; return 1;
				case 0x9403: ins->kind = JK_INC;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_LOGICAL; return 1;
				case 0x9405: ins->kind = JK_ASR;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_SHIFT; return 1;
				case 0x9406: ins->kind = JK_LSR;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_SHIFT; return 1;
				case 0x9407: ins->kind = JK_ROR;  ins->d = (op >> 4) & 0x1f; ins->reads = FL_C; ins->writes = FL_SHIFT; return 1;
				case 0x940a: ins->kind = JK_DEC;  ins->d = (op >> 4) & 0x1f; ins->writes = FL_LOGICAL; return 1;
				case 0x940c:
				case 0x940d: {
					if (w + 1 >= jit->head.flash_words) return 0;
					avr_flashaddr_t a = ((op & 0x01f0) >> 3) | (op & 1);
					uint32_t t = (a << 16) | read_flash16(avr, new_pc);
					ins->kind = JK_JMP; ins->words = 2; ins->cycles = 3;
					ins->target = t < jit->head.flash_words ? t : jit->head.flash_words;
					return 1;
				}
				case 0x940e:
				case 0x940f: {
					if (!jit->fast_sp || avr->address_size != 2 || w + 1 >= jit->head.flash_words) return 0;
					avr_flashaddr_t a = ((op & 0x01f0) >> 3) | (op & 1);
					uint32_t t = (a << 16) | read_flash16(avr, new_pc);
					ins->kind = JK_CALL; ins->words = 2; ins->cycles = 4;
					ins->target = t < jit->head.flash_words ? t : jit->head.flash_words;
					return 1;
				}
			}
			switch (op & 0xff00) {
				case 0x9600:
					ins->kind = JK_ADIW;
					ins->d = 24 + ((op >> 3) & 0x6);
					ins->r = ((op & 0x00c0) >> 2) | (op & 0xf);
					ins->cycles = 2; ins->writes = FL_SHIFT;
					return 1;
				case 0x9700:
					ins->kind = JK_SBIW;
					ins->d = 24 + ((op >> 3) & 0x6);
					ins->r = ((op & 0x00c0) >> 2) | (op & 0xf);
					ins->cycles = 2; ins->writes = FL_SHIFT;
					return 1;
				case 0x9800:
				case 0x9a00: {
					uint8_t io_idx = (op >> 3) & 0x1f;
					uint8_t io = io_idx + 32;
					int hooked = (avr->bit_io[io_idx].c ||
								  avr->io[io_idx].r.c ||
								  avr->io[io_idx].w.c ||
								  avr->io[io_idx].irq);
					if (hooked)
						ins->kind = (op & 0x0200) ? JK_SBI_IO : JK_CBI_IO;
					else
						ins->kind = (op & 0x0200) ? JK_SBI_FAST : JK_CBI_FAST;
					ins->r = io;
					ins->d = 1 << (op & 0x7);
					ins->imm16 = op & 0x7;
					ins->cycles = 2;
					return 1;
				}
				case 0x9900:
				case 0x9b00: {
					uint8_t io = ((op >> 3) & 0x1f) + 32;
					if (w + 1 >= jit->head.flash_words) return 0;
					if (avr->io[io - 32].r.c)
						ins->kind = (op & 0x0200) ? JK_SBIS_IO : JK_SBIC_IO;
					else
						ins->kind = (op & 0x0200) ? JK_SBIS_FAST : JK_SBIC_FAST;
					ins->r = io;
					ins->d = 1 << (op & 0x7);
					ins->imm16 = is_insn_32bit(avr, new_pc) ? 3 : 2;
					ins->cycles = (uint8_t)ins->imm16;
					return 1;
				}
			}
			if ((op & 0xfc00) == 0x9c00) {
				ins->kind = JK_MUL;
				ins->d = (op >> 4) & 0x1f;
				ins->r = ((op >> 5) & 0x10) | (op & 0xf);
				ins->cycles = 2; ins->writes = FL_C | FL_Z;
				return 1;
			}
			return 0;

		case 0xb000: {
			uint8_t d = (op >> 4) & 0x1f;
			uint8_t io = ((((op >> 9) & 3) << 4) | (op & 0xf)) + 32;
			if (io == R_SREG) {
				if (op & 0x0800) {
					if (avr->io[io - 32].w.c || avr->io[io - 32].irq) return 0;
					ins->kind = JK_OUT_SREG; ins->d = d;
					ins->writes = 0x7f;
					return 1;
				}
				ins->kind = JK_IN_SREG; ins->d = d;
				ins->reads = 0x7f;
				return 1;
			}
			if (op & 0x0800) {
				ins->kind = (avr->io[io - 32].w.c || avr->io[io - 32].irq) ? JK_OUT_IO : JK_OUT_FAST;
				ins->d = d; ins->r = io;
				return 1;
			} else {
				ins->kind = avr->io[io - 32].r.c ? JK_IN_IO : JK_IN_FAST;
				ins->d = d; ins->r = io;
				return 1;
			}
		}

		case 0xc000: {
			int16_t o = ((int16_t)((op << 4) & 0xffff)) >> 3;
			avr_flashaddr_t tpc = wrap_flash(avr, new_pc + o);
			ins->kind = JK_RJMP; ins->cycles = 2;
			ins->target = (tpc >> 1) < jit->head.flash_words ? (tpc >> 1) : jit->head.flash_words;
			return 1;
		}

		case 0xd000: {
			if (!jit->fast_sp || avr->address_size != 2) return 0;
			int16_t o = ((int16_t)((op << 4) & 0xffff)) >> 3;
			avr_flashaddr_t tpc = wrap_flash(avr, new_pc + o);
			ins->kind = JK_RCALL; ins->cycles = 3;
			ins->target = (tpc >> 1) < jit->head.flash_words ? (tpc >> 1) : jit->head.flash_words;
			return 1;
		}

		case 0xe000:
			ins->kind = JK_LDI;
			ins->d = 16 + ((op >> 4) & 0xf);
			ins->r = ((op & 0x0f00) >> 4) | (op & 0xf);
			return 1;

		case 0xf000:
			switch (op & 0xfe00) {
				case 0xf000: case 0xf200: case 0xf400: case 0xf600: {
					int16_t o = ((int16_t)(op << 6)) >> 9;
					uint32_t tpc = new_pc + o * 2;
					ins->d = op & 7;
					ins->reads = (uint8_t)(1u << ins->d);
					ins->cycles = 2;
					ins->target = (tpc < avr->flashend) ? (tpc >> 1) : jit->head.flash_words;
					ins->kind = ((op & 0x0400) == 0) ? JK_BRBS : JK_BRBC;
					return 1;
				}
				case 0xf800:
					ins->kind = JK_BLD; ins->d = (op >> 4) & 0x1f;
					ins->r = 1 << (op & 7); ins->reads = FL_T;
					return 1;
				case 0xfa00:
					ins->kind = JK_BST; ins->d = (op >> 4) & 0x1f;
					ins->r = op & 7; ins->writes = FL_T;
					return 1;
				case 0xfc00: case 0xfe00:
					if (w + 1 >= jit->head.flash_words) return 0;
					ins->kind = (op & 0x0200) ? JK_SBRS : JK_SBRC;
					ins->d = (op >> 4) & 0x1f;
					ins->r = 1 << (op & 7);
					ins->imm16 = is_insn_32bit(avr, new_pc) ? 3 : 2;
					ins->cycles = (uint8_t)ins->imm16;
					return 1;
			}
			return 0;
	}
	return 0;
}

/* ============================================================================
 * Dynamic SRAM load / store (bounds-checked; word-sized addr in R1, 32-bit byte in R0)
 * ============================================================================ */

static void emit_dyn_mem(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
						 int is_store, uint32_t cyc_so_far, uint32_t ins_word) {
	uint32_t min_a = is_store ? jit->sram_store_min : ((uint32_t)avr->ioend + 1);
	struct sljit_jump * j_slow = emit_range_check(e, SLJIT_R1, min_a, avr->ramend);
	record_side_exit(e, j_slow, cyc_so_far, ins_word);
	if (is_store)
		sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM2(REG_DATA, SLJIT_R1), 0, SLJIT_R0, 0);
	else
		sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM2(REG_DATA, SLJIT_R1), 0);
}

/* ============================================================================
 * Body instruction emitter
 * ============================================================================ */

static int check_br_fuse(const jins_t * prev, const jins_t * br) {
	if (!prev || !br)
		return FUSE_NONE;
	uint8_t k = prev->kind;
	if (k == JK_ADD || k == JK_ADC || k == JK_SUB || k == JK_SBC ||
		k == JK_CP || k == JK_CPC || k == JK_CPI || k == JK_SUBI ||
		k == JK_SBCI) {
		int is_carry_z = (k == JK_SBC || k == JK_SBCI || k == JK_CPC);
		int is_add = (k == JK_ADD || k == JK_ADC);
		if (br->d == S_Z && !is_carry_z) return FUSE_Z;
		if (br->d == S_C) return is_add ? FUSE_ADD_C8 : FUSE_SUB_C;
		if (br->d == S_N) return FUSE_N8;
		return FUSE_NONE;
	}
	if (k == JK_AND || k == JK_OR || k == JK_ANDI || k == JK_ORI ||
		(k == JK_EOR && prev->d != prev->r) || k == JK_COM) {
		if (br->d == S_Z) return FUSE_Z;
		if (br->d == S_N || br->d == S_S) return FUSE_N8;
		return FUSE_NONE;
	}
	if (k == JK_INC || k == JK_DEC || k == JK_NEG) {
		if (br->d == S_Z) return FUSE_Z;
		if (br->d == S_N) return FUSE_N8;
		return FUSE_NONE;
	}
	if (k == JK_LSR || k == JK_ASR || k == JK_ROR) {
		if (br->d == S_Z) return FUSE_Z;
		return FUSE_NONE;
	}
	if (k == JK_ADIW || k == JK_SBIW) {
		if (br->d == S_Z) return FUSE_Z;
		if (br->d == S_C) return (k == JK_ADIW) ? FUSE_ADD_C16 : FUSE_SUB_C;
		if (br->d == S_N) return FUSE_N16;
		return FUSE_NONE;
	}
	return FUSE_NONE;
}

static struct sljit_jump * emit_fused_branch(jit_emit_t * e, int fuse, const jins_t * br, int jump_if_taken) {
	int is_bs = (br->kind == JK_BRBS);
	int cond_true = jump_if_taken ? is_bs : !is_bs;
	switch (fuse) {
		case FUSE_Z:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_EQUAL : SLJIT_NOT_EQUAL) | SLJIT_32,
								  SLJIT_R0, 0, SLJIT_IMM, 0);
		case FUSE_SUB_C:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_SIG_LESS : SLJIT_SIG_GREATER_EQUAL) | SLJIT_32,
								  SLJIT_R2, 0, SLJIT_IMM, 0);
		case FUSE_ADD_C8:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_GREATER_EQUAL : SLJIT_LESS) | SLJIT_32,
								  SLJIT_R2, 0, SLJIT_IMM, 256);
		case FUSE_ADD_C16:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_GREATER_EQUAL : SLJIT_LESS) | SLJIT_32,
								  SLJIT_R2, 0, SLJIT_IMM, 65536);
		case FUSE_N8:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_GREATER_EQUAL : SLJIT_LESS) | SLJIT_32,
								  SLJIT_R0, 0, SLJIT_IMM, 128);
		case FUSE_N16:
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_GREATER_EQUAL : SLJIT_LESS) | SLJIT_32,
								  SLJIT_R0, 0, SLJIT_IMM, 32768);
		default:
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_SREG), (sljit_sw)br->d);
			return sljit_emit_cmp(e->C, (cond_true ? SLJIT_NOT_EQUAL : SLJIT_EQUAL) | SLJIT_32,
								  SLJIT_R0, 0, SLJIT_IMM, 0);
	}
}

static inline int jit_sreg_swar_ok(avr_t * avr) {
#if (defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE) && \
	(defined SLJIT_LITTLE_ENDIAN && SLJIT_LITTLE_ENDIAN)
#if defined(SLJIT_UNALIGNED) && SLJIT_UNALIGNED
	(void)avr;
	return 1;
#else
	return ((uintptr_t)avr->sreg & 7) == 0;
#endif
#else
	(void)avr;
	return 0;
#endif
}

static void emit_body_ins(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
						  const jins_t * ins, uint32_t cyc_so_far, int fuse_out) {
	uint8_t live = ins->live_out;
	int want_r0 = (fuse_out == FUSE_Z || fuse_out == FUSE_N8 || fuse_out == FUSE_N16);

	switch (ins->kind) {
		case JK_NOP:
			break;

		case JK_MOV:
		case JK_IN_FAST:
			emit_ld_gpr(e, SLJIT_R0, ins->r);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			break;

		case JK_OUT_FAST:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_st_gpr(e, SLJIT_R0, ins->r);
			break;

		case JK_MOVW:
			emit_ld_gpr(e, SLJIT_R0, ins->r);
			emit_ld_gpr(e, SLJIT_R1, ins->r + 1);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			emit_st_gpr(e, SLJIT_R1, ins->d + 1);
			break;

		case JK_LDI:
			emit_st_gpr_imm8(e, ins->d, ins->r);
			break;

		case JK_SBI_FAST:
		case JK_CBI_FAST:
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_DATA), ins->r);
			sljit_emit_op2(e->C, (ins->kind == JK_SBI_FAST) ? SLJIT_OR32 : SLJIT_AND32,
						   SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM,
						   (ins->kind == JK_SBI_FAST) ? ins->d : (uint8_t)~ins->d);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), ins->r, SLJIT_R0, 0);
			break;

		case JK_IN_SREG:
#if (defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE) && \
	(defined SLJIT_LITTLE_ENDIAN && SLJIT_LITTLE_ENDIAN)
			if (jit_sreg_swar_ok(avr)) {
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R0, 0, SLJIT_MEM1(REG_SREG), 0);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)0x0102040810204080ULL);
				sljit_emit_op2(e->C, SLJIT_MUL, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				sljit_emit_op2(e->C, SLJIT_LSHR, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 56);
				sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R0, 0, SLJIT_R0, 0);
			} else
#endif
			{
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_SREG), 0);
				for (int b = 1; b < 8; b++) {
					sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R1, 0, SLJIT_MEM1(REG_SREG), b);
					sljit_emit_op2(e->C, SLJIT_SHL32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, b);
					sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				}
			}
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), R_SREG, SLJIT_R0, 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			break;

		case JK_OUT_SREG: {
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			/*
			 * I: 0 -> 1 with an interrupt pending: exit to the interpreter for
			 * the exact 1-insn IRQ delay. With nothing pending the interpreter's
			 * interrupt_state -1 countdown collapses to 0 at the next boundary,
			 * so setting I in-JIT is equivalent (interrupt_state is 0 here).
			 */
			sljit_emit_op2u(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, 0x80);
			struct sljit_jump * j_unpack = sljit_emit_jump(e->C, SLJIT_EQUAL);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R1, 0, SLJIT_MEM1(REG_SREG), S_I);
			struct sljit_jump * j_was_on = sljit_emit_cmp(e->C, SLJIT_NOT_EQUAL | SLJIT_32, SLJIT_R1, 0, SLJIT_IMM, 0);
			struct sljit_jump * j_slow = emit_irq_pending_jump(e, SLJIT_R1, SLJIT_R2);
			record_side_exit(e, j_slow, cyc_so_far, ins->pc_word);

			struct sljit_label * l_unpack = sljit_emit_label(e->C);
			sljit_set_label(j_unpack, l_unpack);
			sljit_set_label(j_was_on, l_unpack);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), R_SREG, SLJIT_R0, 0);
#if (defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE) && \
	(defined SLJIT_LITTLE_ENDIAN && SLJIT_LITTLE_ENDIAN)
			if (jit_sreg_swar_ok(avr)) {
				sljit_emit_op1(e->C, SLJIT_MOV_U32, SLJIT_R0, 0, SLJIT_R0, 0);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)0x0101010101010101ULL);
				sljit_emit_op2(e->C, SLJIT_MUL, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)0x8040201008040201ULL);
				sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)0x7f7f7f7f7f7f7f7fULL);
				sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)0x8080808080808080ULL);
				sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				sljit_emit_op2(e->C, SLJIT_LSHR, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 7);
				sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_MEM1(REG_SREG), 0, SLJIT_R0, 0);
			} else
#endif
			{
				for (int b = 0; b < 8; b++)
					emit_sreg_bit(e, SLJIT_R0, b, 1, (uint8_t)b, SLJIT_R1);
			}
		}	break;

		case JK_CLI:
			emit_st_sreg_imm(e, S_I, 0);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_AVR),
						   (sljit_sw)offsetof(avr_t, interrupt_state), SLJIT_IMM, 0);
			break;

		case JK_SEI: {
			/*
			 * I already set: no-op. I clear with an interrupt pending: exit so the
			 * interpreter runs SEI and provides the exact 1-insn IRQ delay.
			 * I clear with nothing pending: the interpreter's interrupt_state -1
			 * countdown would collapse to 0 at the next boundary (no cycle timer
			 * can be due inside a block), so just set I and stay in the JIT.
			 */
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_SREG), S_I);
			struct sljit_jump * j_on = sljit_emit_cmp(
				e->C, SLJIT_NOT_EQUAL | SLJIT_32, SLJIT_R0, 0, SLJIT_IMM, 0);
			struct sljit_jump * j_slow = emit_irq_pending_jump(e, SLJIT_R0, SLJIT_R1);
			record_side_exit(e, j_slow, cyc_so_far, ins->pc_word);
			emit_st_sreg_imm(e, S_I, 1);
			sljit_set_label(j_on, sljit_emit_label(e->C));
		}	break;

		case JK_ADD:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld_gpr(e, SLJIT_R1, ins->r);
			sljit_emit_op2(e->C, SLJIT_ADD32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_R1, 0);
			emit_st_gpr(e, SLJIT_R2, ins->d);
			emit_alu_flags(e, live, 1, 0, want_r0);
			break;

		case JK_ADC:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld_gpr(e, SLJIT_R1, ins->r);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R2, 0, SLJIT_MEM1(REG_SREG), S_C);
			sljit_emit_op2(e->C, SLJIT_ADD32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_R0, 0);
			sljit_emit_op2(e->C, SLJIT_ADD32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_R1, 0);
			emit_st_gpr(e, SLJIT_R2, ins->d);
			emit_alu_flags(e, live, 1, 0, want_r0);
			break;

		case JK_SUB:
		case JK_CP:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld_gpr(e, SLJIT_R1, ins->r);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_R1, 0);
			if (ins->kind == JK_SUB)
				emit_st_gpr(e, SLJIT_R2, ins->d);
			emit_alu_flags(e, live, 0, 0, want_r0);
			break;

		case JK_SBC:
		case JK_CPC:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld_gpr(e, SLJIT_R1, ins->r);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R2, 0, SLJIT_MEM1(REG_SREG), S_C);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_R2, 0);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_R1, 0);
			if (ins->kind == JK_SBC)
				emit_st_gpr(e, SLJIT_R2, ins->d);
			emit_alu_flags(e, live, 0, 1, want_r0);
			break;

		case JK_SUBI:
		case JK_CPI:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_IMM, ins->r);
			if (ins->kind == JK_SUBI)
				emit_st_gpr(e, SLJIT_R2, ins->d);
			if (live & (FL_H | FL_V | FL_S))
				sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_IMM, ins->r);
			emit_alu_flags(e, live, 0, 0, want_r0);
			break;

		case JK_SBCI:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R2, 0, SLJIT_MEM1(REG_SREG), S_C);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_R2, 0);
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_IMM, ins->r);
			emit_st_gpr(e, SLJIT_R2, ins->d);
			if (live & (FL_H | FL_V | FL_S))
				sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_IMM, ins->r);
			emit_alu_flags(e, live, 0, 1, want_r0);
			break;

		case JK_AND:
		case JK_OR:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			if (ins->d != ins->r) {
				emit_ld_gpr(e, SLJIT_R1, ins->r);
				sljit_emit_op2(e->C, (ins->kind == JK_AND) ? SLJIT_AND32 : SLJIT_OR32,
							   SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				emit_st_gpr(e, SLJIT_R0, ins->d);
			}
			emit_logical_flags(e, live);
			break;

		case JK_EOR:
			if (ins->d == ins->r) {
				emit_st_gpr_imm8(e, ins->d, 0);
				if (live & FL_Z) emit_st_sreg_imm(e, S_Z, 1);
				if (live & FL_N) emit_st_sreg_imm(e, S_N, 0);
				if (live & FL_V) emit_st_sreg_imm(e, S_V, 0);
				if (live & FL_S) emit_st_sreg_imm(e, S_S, 0);
			} else {
				emit_ld_gpr(e, SLJIT_R0, ins->d);
				emit_ld_gpr(e, SLJIT_R1, ins->r);
				sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				emit_st_gpr(e, SLJIT_R0, ins->d);
				emit_logical_flags(e, live);
			}
			break;

		case JK_ANDI:
		case JK_ORI:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, (ins->kind == JK_ANDI) ? SLJIT_AND32 : SLJIT_OR32,
						   SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, ins->r);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			emit_logical_flags(e, live);
			break;

		case JK_COM:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 0xff);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			emit_logical_flags(e, live);
			if (live & FL_C)
				emit_st_sreg_imm(e, S_C, 1);
			break;

		case JK_NEG:
			emit_ld_gpr(e, SLJIT_R1, ins->d); /* R1 = vd */
			sljit_emit_op2(e->C, SLJIT_SUB32, SLJIT_R0, 0, SLJIT_IMM, 0, SLJIT_R1, 0);
			sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 0xff);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			if (live & FL_H) {
				sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_R1, 0);
				emit_sreg_bit(e, SLJIT_R2, 3, 1, S_H, SLJIT_R2);
			}
			if (live & FL_C) {
				sljit_emit_op2u(e->C, SLJIT_SUB32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, 0);
				sljit_emit_op_flags(e->C, SLJIT_MOV32, SLJIT_R2, 0, SLJIT_NOT_EQUAL);
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_C, SLJIT_R2, 0);
			}
			emit_incdec_flags(e, (uint8_t)(live & FL_LOGICAL), 0x80);
			break;

		case JK_SWAP:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R1, 0, SLJIT_R0, 0, SLJIT_IMM, 4);
			sljit_emit_op2(e->C, SLJIT_SHL32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 4);
			sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			break;

		case JK_INC:
		case JK_DEC:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, (ins->kind == JK_INC) ? SLJIT_ADD32 : SLJIT_SUB32,
						   SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 1);
			sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 0xff);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			emit_incdec_flags(e, live, (ins->kind == JK_INC) ? 0x80 : 0x7f);
			break;

		case JK_LSR:
			emit_ld_gpr(e, SLJIT_R1, ins->d); /* R1 = vd */
			sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R0, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			if (live & FL_N) emit_st_sreg_imm(e, S_N, 0);
			if (live & (FL_C | FL_V | FL_S)) {
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R2, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
				if (live & FL_C) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_C, SLJIT_R2, 0);
				if (live & FL_V) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_V, SLJIT_R2, 0);
				if (live & FL_S) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_S, SLJIT_R2, 0);
			}
			if (live & FL_Z) emit_sreg_z(e, SLJIT_R0, SLJIT_R2);
			break;

		case JK_ASR:
		case JK_ROR:
			emit_ld_gpr(e, SLJIT_R1, ins->d); /* R1 = vd */
			sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R0, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			if (ins->kind == JK_ASR) {
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R2, 0, SLJIT_R1, 0, SLJIT_IMM, 0x80);
			} else {
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R2, 0, SLJIT_MEM1(REG_SREG), S_C);
				sljit_emit_op2(e->C, SLJIT_SHL32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_IMM, 7);
			}
			sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R2, 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			if (live & (FL_C | FL_V | FL_S)) {
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1); /* R1 = new_C */
				if (live & FL_C) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_C, SLJIT_R1, 0);
				if (live & FL_S) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_S, SLJIT_R1, 0);
			}
			if (live & (FL_N | FL_V)) {
				sljit_emit_op2(e->C, SLJIT_LSHR32, SLJIT_R2, 0, SLJIT_R0, 0, SLJIT_IMM, 7); /* R2 = N */
				if (live & FL_N) sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_N, SLJIT_R2, 0);
				if (live & FL_V) {
					sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R2, 0, SLJIT_R2, 0, SLJIT_R1, 0);
					sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_V, SLJIT_R2, 0);
				}
			}
			if (live & FL_Z) emit_sreg_z(e, SLJIT_R0, SLJIT_R2);
			break;

		case JK_ADIW:
		case JK_SBIW: {
			int is_add = (ins->kind == JK_ADIW);
			emit_ld16_gpr(e, SLJIT_R1, ins->d, SLJIT_R0);
			sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_R1, 0);
			sljit_emit_op2(e->C, is_add ? SLJIT_ADD32 : SLJIT_SUB32, SLJIT_R2, 0, SLJIT_R1, 0, SLJIT_IMM, ins->r);
			sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R2, 0, SLJIT_IMM, 0xffff);
			emit_adiw_flags_exact(e, live, is_add);
			emit_st16_gpr(e, SLJIT_R0, ins->d, SLJIT_R1, 1);
		}	break;

		case JK_MUL:
		case JK_MULS:
			if (ins->kind == JK_MUL) {
				emit_ld_gpr(e, SLJIT_R0, ins->d);
				emit_ld_gpr(e, SLJIT_R1, ins->r);
			} else {
				sljit_emit_op1(e->C, SLJIT_MOV32_S8, SLJIT_R0, 0, SLJIT_MEM1(REG_DATA), ins->d);
				sljit_emit_op1(e->C, SLJIT_MOV32_S8, SLJIT_R1, 0, SLJIT_MEM1(REG_DATA), ins->r);
			}
			sljit_emit_op2(e->C, SLJIT_MUL32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R1, 0);
			emit_st16_gpr(e, SLJIT_R0, 0, SLJIT_R1, 1);
			if (live & FL_C)
				emit_sreg_bit(e, SLJIT_R0, 15, 1, S_C, SLJIT_R1);
			if (live & FL_Z) {
				sljit_emit_op2(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 0xffff);
				sljit_emit_op_flags(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_EQUAL);
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_SREG), S_Z, SLJIT_R1, 0);
			}
			break;

		case JK_SREG_BIT:
			emit_st_sreg_imm(e, ins->d, ins->r);
			break;

		case JK_BST:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_sreg_bit(e, SLJIT_R0, ins->r, 1, S_T, SLJIT_R0);
			break;

		case JK_BLD: {
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, (uint8_t)~ins->r);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R1, 0, SLJIT_MEM1(REG_SREG), S_T);
			struct sljit_jump * j_zero = sljit_emit_cmp(
				e->C, SLJIT_EQUAL | SLJIT_32, SLJIT_R1, 0, SLJIT_IMM, 0);
			sljit_emit_op2(e->C, SLJIT_OR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, ins->r);
			sljit_set_label(j_zero, sljit_emit_label(e->C));
			emit_st_gpr(e, SLJIT_R0, ins->d);
		}	break;

		case JK_LDS:
			emit_ld_gpr(e, SLJIT_R0, ins->imm16);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			break;

		case JK_STS:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_st_gpr(e, SLJIT_R0, ins->imm16);
			break;

		case JK_LPM: {
			if (avr->selfprgen.reg) {
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0,
							   SLJIT_MEM1(REG_DATA), (sljit_sw)avr->selfprgen.reg);
				sljit_emit_op2u(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0,
								SLJIT_IMM, (sljit_sw)(avr->selfprgen.mask << avr->selfprgen.bit));
				struct sljit_jump * j_slow = sljit_emit_jump(e->C, SLJIT_NOT_ZERO);
				record_side_exit(e, j_slow, cyc_so_far, ins->pc_word);
			}
			emit_ld16_gpr(e, SLJIT_R1, R_ZL, SLJIT_R2);
			if (avr->flashend < 0xffff) {
				struct sljit_jump * j_oob = sljit_emit_cmp(
					e->C, SLJIT_GREATER, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)avr->flashend);
				record_side_exit(e, j_oob, cyc_so_far, ins->pc_word);
			}
			sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R2, 0,
						   SLJIT_MEM1(REG_AVR), (sljit_sw)offsetof(avr_t, flash));
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM2(SLJIT_R2, SLJIT_R1), 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			if (ins->r) {
				sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
				emit_st16_gpr(e, SLJIT_R1, R_ZL, SLJIT_R2, 0);
			}
		}	break;

		case JK_LDD_Z:
		case JK_LDD_Y:
		case JK_STD_Z:
		case JK_STD_Y: {
			int is_store = (ins->kind == JK_STD_Z || ins->kind == JK_STD_Y);
			uint8_t base_r = (ins->kind == JK_LDD_Z || ins->kind == JK_STD_Z) ? R_ZL : R_YL;
			emit_ld16_gpr(e, SLJIT_R1, base_r, SLJIT_R2);
			if (ins->r) {
				sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, ins->r);
				sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			}
			if (is_store)
				emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_dyn_mem(e, avr, jit, is_store, cyc_so_far, ins->pc_word);
			if (!is_store)
				emit_st_gpr(e, SLJIT_R0, ins->d);
		}	break;

		case JK_LD_X: case JK_LD_XP: case JK_LD_MX:
		case JK_LD_YP: case JK_LD_MY:
		case JK_LD_ZP: case JK_LD_MZ: {
			uint8_t reg = (ins->kind <= JK_LD_MX) ? R_XL :
						  (ins->kind <= JK_LD_MY) ? R_YL : R_ZL;
			int is_pre = (ins->kind == JK_LD_MX || ins->kind == JK_LD_MY || ins->kind == JK_LD_MZ);
			int is_post = (ins->kind == JK_LD_XP || ins->kind == JK_LD_YP || ins->kind == JK_LD_ZP);
			emit_ld16_gpr(e, SLJIT_R1, reg, SLJIT_R2);
			if (is_pre) {
				sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
				sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			}
			emit_dyn_mem(e, avr, jit, 0, cyc_so_far, ins->pc_word);
			if (is_post)
				sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			if (is_pre || is_post)
				emit_st16_gpr(e, SLJIT_R1, reg, SLJIT_R2, 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
		}	break;

		case JK_ST_X: case JK_ST_XP: case JK_ST_MX:
		case JK_ST_YP: case JK_ST_MY:
		case JK_ST_ZP: case JK_ST_MZ: {
			uint8_t reg = (ins->kind <= JK_ST_MX) ? R_XL :
						  (ins->kind <= JK_ST_MY) ? R_YL : R_ZL;
			int is_pre = (ins->kind == JK_ST_MX || ins->kind == JK_ST_MY || ins->kind == JK_ST_MZ);
			int is_post = (ins->kind == JK_ST_XP || ins->kind == JK_ST_YP || ins->kind == JK_ST_ZP);
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld16_gpr(e, SLJIT_R1, reg, SLJIT_R2);
			if (is_pre) {
				sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
				sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			}
			emit_dyn_mem(e, avr, jit, 1, cyc_so_far, ins->pc_word);
			if (is_post)
				sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			if (is_pre || is_post)
				emit_st16_gpr(e, SLJIT_R1, reg, SLJIT_R2, 0);
		}	break;

		case JK_PUSH:
			emit_ld_gpr(e, SLJIT_R0, ins->d);
			emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
			emit_dyn_mem(e, avr, jit, 1, cyc_so_far, ins->pc_word);
			sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
			break;

		case JK_POP:
			emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			emit_dyn_mem(e, avr, jit, 0, cyc_so_far, ins->pc_word);
			emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
			emit_st_gpr(e, SLJIT_R0, ins->d);
			break;
	}
}

/* Pure instructions: never side-exit or call C helpers (arm, self-loop, and liveness contract). */
static int is_pure_arm_ins(uint8_t k) {
	switch (k) {
		case JK_NOP:
		case JK_ADD: case JK_ADC: case JK_SUB: case JK_SBC: case JK_CP: case JK_CPC:
		case JK_AND: case JK_EOR: case JK_OR: case JK_MOV: case JK_MOVW:
		case JK_CPI: case JK_SUBI: case JK_SBCI: case JK_ORI: case JK_ANDI: case JK_LDI:
		case JK_COM: case JK_NEG: case JK_SWAP: case JK_INC: case JK_DEC:
		case JK_ASR: case JK_LSR: case JK_ROR:
		case JK_ADIW: case JK_SBIW: case JK_MUL: case JK_MULS:
		case JK_BLD: case JK_BST: case JK_SREG_BIT:
		case JK_LDS: case JK_STS:
		case JK_IN_FAST: case JK_OUT_FAST: case JK_IN_SREG: case JK_CLI:
		case JK_SBI_FAST: case JK_CBI_FAST:
			return 1;
		default:
			return 0;
	}
}

/* ============================================================================
 * In-JIT C helpers for hooked I/O registers
 * ============================================================================ */

static inline void jit_write_io_byte(avr_t * avr, avr_io_addr_t io, uint16_t addr, uint8_t v) {
	if (avr->io[io].w.c) {
		avr->io[io].w.c(avr, addr, v, avr->io[io].w.param);
	} else {
		avr->data[addr] = v;
		if (avr->io[io].irq) {
			avr_raise_irq(avr->io[io].irq + AVR_IOMEM_IRQ_ALL, v);
			for (int i = 0; i < 8; i++)
				avr_raise_irq(avr->io[io].irq + i, (v >> i) & 1);
		}
	}
}

static inline sljit_sw avr_jit_io_finish(avr_t * avr, avr_cycle_count_t cur,
										 sljit_sw rem, uint32_t insn_cyc) {
	avr_jit_state_t * jit = (avr_jit_state_t *)avr->jit_state;
	if (unlikely(avr->state != cpu_Running || avr->interrupt_state != 0 ||
				 (avr->sreg[S_I] && avr_has_pending_interrupts(avr)) ||
				 avr->cycle != cur ||
				 (avr->batch_end_cycle &&
				  (avr->batch_tracked_limit
					   ? avr->run_cycle_limit != avr->batch_tracked_limit
					   : avr->run_cycle_limit <= 1)) ||
				 _AVR_TRACE_ACTIVE(avr) ||
				 avr->bin_trace != NULL ||
				 avr->sram_tracepoint_count != 0 ||
				 avr->gdb != NULL ||
				 (jit && jit->pending_invalidate))) {
		avr->jit_end_cycle = avr->cycle + insn_cyc;
		if (jit)
			jit->deadline_changed = 1;
		return 0;
	}
	if (unlikely(avr->run_cycle_count != (avr_cycle_count_t)rem)) {
		avr_cycle_count_t raw = avr->run_cycle_count;
		if (unlikely(raw > (1ULL << 60)))
			raw = (1ULL << 60);
		int64_t new_rem = (int64_t)raw;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
		if (new_rem > 0x3fffffffLL)
			new_rem = 0x3fffffffLL;
#endif
		avr->jit_end_cycle = avr->cycle + (avr_cycle_count_t)new_rem;
		if (jit)
			jit->deadline_changed = 1;
		return (sljit_sw)(new_rem - (int64_t)insn_cyc);
	}
	return rem - (sljit_sw)insn_cyc;
}

static inline avr_cycle_count_t jit_io_sync(avr_t * avr, sljit_uw pc_bytes, sljit_sw rem) {
	avr_cycle_count_t cur = (avr_cycle_count_t)((int64_t)avr->jit_end_cycle - (int64_t)rem);
	avr->pc = (avr_flashaddr_t)pc_bytes;
	avr->cycle = cur;
	avr->run_cycle_count = (avr_cycle_count_t)rem;
	return cur;
}

/* IN / LDS hooked read. packed: addr[15:0] | d[23:16] | insn_cyc[31:24] */
static sljit_sw SLJIT_FUNC avr_jit_io_read(avr_t * avr, sljit_uw packed,
										   sljit_uw pc_bytes, sljit_sw rem) {
	uint16_t addr = (uint16_t)(packed & 0xffffu);
	uint8_t d = (uint8_t)((packed >> 16) & 0xffu);
	uint32_t cyc = (uint32_t)((packed >> 24) & 0xffu);
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	avr_io_addr_t io = AVR_DATA_TO_IO(addr);
	if (likely(avr->io[io].r.c))
		avr->data[addr] = avr->io[io].r.c(avr, addr, avr->io[io].r.param);
	avr->data[d] = avr->data[addr];
	return avr_jit_io_finish(avr, cur, rem, cyc);
}

/* OUT / STS hooked write. packed: addr[15:0] | d[23:16] | insn_cyc[31:24] */
static sljit_sw SLJIT_FUNC avr_jit_io_write(avr_t * avr, sljit_uw packed,
											sljit_uw pc_bytes, sljit_sw rem) {
	uint16_t addr = (uint16_t)(packed & 0xffffu);
	uint8_t d = (uint8_t)((packed >> 16) & 0xffu);
	uint32_t cyc = (uint32_t)((packed >> 24) & 0xffu);
	uint8_t v = avr->data[d];
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	jit_write_io_byte(avr, AVR_DATA_TO_IO(addr), addr, v);
	return avr_jit_io_finish(avr, cur, rem, cyc);
}

/*
 * Hooked SBIC / SBIS. packed: addr[7:0] | mask[15:8] | skip_cyc[23:16] | is_sbis[24].
 * Leaves the read value in data[addr] for the JIT to re-test the bit; charges
 * 1 cycle (no skip) or skip_cyc (2 / 3) exactly like the interpreter.
 */
static sljit_sw SLJIT_FUNC avr_jit_io_skip(avr_t * avr, sljit_uw packed,
										   sljit_uw pc_bytes, sljit_sw rem) {
	uint16_t addr = (uint16_t)(packed & 0xffu);
	uint8_t mask = (uint8_t)((packed >> 8) & 0xffu);
	uint32_t skip_cyc = (uint32_t)((packed >> 16) & 0xffu);
	int is_sbis = (int)((packed >> 24) & 1u);
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	avr_io_addr_t io = AVR_DATA_TO_IO(addr);
	if (likely(avr->io[io].r.c))
		avr->data[addr] = avr->io[io].r.c(avr, addr, avr->io[io].r.param);
	int bit = (avr->data[addr] & mask) != 0;
	return avr_jit_io_finish(avr, cur, rem, (bit == is_sbis) ? skip_cyc : 1u);
}

/*
 * RETI: same order as the interpreter (set I, avr_interrupt_reti() IRQs and
 * running-stack pop, pop return address). Leaves the new PC in avr->pc.
 *
 * If I was clear, avr_sreg_set() leaves interrupt_state = -1, which makes the
 * interpreter return to avr_callback_run_raw(); avr_service_interrupts() then
 * collapses it to avr_has_pending_interrupts(). Collapse it here only when
 * that outcome is certainly 0 and no cycle timer can be due at the RETI
 * boundary (strictly before the deadline); otherwise keep -1 and force a JIT
 * exit so the outer loop handles it exactly as before.
 */
static sljit_sw SLJIT_FUNC avr_jit_reti(avr_t * avr, sljit_uw packed,
										sljit_uw pc_bytes, sljit_sw rem) {
	(void)packed;
	uint32_t cyc = 2u + avr->address_size;
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	avr_sreg_set(avr, S_I, 1);
	avr_interrupt_reti(avr);
	avr->pc = _avr_pop_addr(avr);
	if (avr->interrupt_state < 0 && avr->state == cpu_Running && avr->sreg[S_I] &&
		avr->run_cycle_count > (avr_cycle_count_t)cyc &&
		!avr_has_pending_interrupts(avr))
		avr->interrupt_state = 0;
	return avr_jit_io_finish(avr, cur, rem, cyc);
}

static sljit_sw SLJIT_FUNC avr_jit_io_rmw(avr_t * avr, sljit_uw packed,
										  sljit_uw pc_bytes, sljit_sw rem) {
	uint16_t addr = (uint16_t)(packed & 0xffffu);
	uint8_t bit = (uint8_t)((packed >> 16) & 0x7u);
	uint8_t is_sbi = (uint8_t)((packed >> 24) & 0x1u);
	uint8_t mask = (uint8_t)(1u << bit);
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	avr_io_addr_t io = AVR_DATA_TO_IO(addr);
	if (avr->bit_io[io].c && avr->bit_io[io].c(avr, bit, is_sbi, avr->bit_io[io].param)) {
		/* handled by special bit_io callback */
	} else {
		uint8_t v;
		if (avr->io[io].r.c) {
			v = avr->io[io].r.c(avr, addr, avr->io[io].r.param);
			avr->data[addr] = v;
		} else {
			v = avr->data[addr];
		}
		v = is_sbi ? (uint8_t)(v | mask) : (uint8_t)(v & ~mask);
		jit_write_io_byte(avr, io, addr, v);
	}
	return avr_jit_io_finish(avr, cur, rem, 2);
}

static sljit_sw SLJIT_FUNC avr_jit_wdr(avr_t * avr, sljit_uw packed,
									   sljit_uw pc_bytes, sljit_sw rem) {
	(void)packed;
	avr_cycle_count_t cur = jit_io_sync(avr, pc_bytes, rem);
	avr->watchdog->ioctl(avr->watchdog, AVR_IOCTL_WATCHDOG_RESET, 0);
	return avr_jit_io_finish(avr, cur, rem, 1);
}

/* Call fn(avr, packed, pc_bytes, rem) and store the returned rem in REG_REM. */
static void emit_io_call(jit_emit_t * e, sljit_sw fn_addr, uint32_t packed, uint32_t pc_bytes) {
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R0, 0, REG_AVR, 0);
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_IMM, (sljit_sw)packed);
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R2, 0, SLJIT_IMM, (sljit_sw)pc_bytes);
	sljit_emit_op1(e->C, SLJIT_MOV, SLJIT_R3, 0, REG_REM, 0);
	sljit_emit_icall(e->C, SLJIT_CALL, SLJIT_ARGS4(W, P, W, W, W), SLJIT_IMM, fn_addr);
	sljit_emit_op1(e->C, SLJIT_MOV, REG_REM, 0, SLJIT_RETURN_REG, 0);
}

static void emit_io_helper_call(jit_emit_t * e, avr_jit_state_t * jit,
								sljit_sw fn_addr, uint32_t packed,
								uint32_t pc_bytes, uint32_t tail_max_cyc, uint32_t next_word) {
	emit_io_call(e, fn_addr, packed, pc_bytes);

	struct sljit_jump * j_cont = sljit_emit_cmp(
		e->C, SLJIT_SIG_GREATER, REG_REM, 0, SLJIT_IMM, (sljit_sw)tail_max_cyc);
	emit_slice_exit_word(e, jit, next_word);
	sljit_set_label(j_cont, sljit_emit_label(e->C));
}

/* ============================================================================
 * Body sequence emitter (batched PUSH/POP, LDI+EOR fold, in-JIT IO helpers)
 * ============================================================================ */

static void emit_body_seq(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
						  const jins_t * seq, int count,
						  uint32_t * cyc_so_far_io, int last_fuse,
						  uint32_t tail_after_seq_max_cyc) {
	uint32_t cyc_so_far = *cyc_so_far_io;

	for (int i = 0; i < count; i++) {
		/* Hooked I/O helpers with segmented rem guard */
		if (is_io_helper_ins(seq[i].kind)) {
			emit_sub_rem(e, (int32_t)cyc_so_far);
			uint32_t seg_max = 0;
			int hit_next_io = 0;
			for (int j = i + 1; j < count; j++) {
				seg_max += seq[j].cycles;
				if (is_io_helper_ins(seq[j].kind)) {
					hit_next_io = 1;
					break;
				}
			}
			if (!hit_next_io)
				seg_max += tail_after_seq_max_cyc;
			uint32_t pc_b = seq[i].pc_word << 1;
			uint32_t next_w = seq[i].pc_word + seq[i].words;
			uint32_t cyc_b = (uint32_t)seq[i].cycles << 24;
			if (seq[i].kind == JK_IN_IO || seq[i].kind == JK_LDS_IO) {
				uint32_t addr = (seq[i].kind == JK_LDS_IO) ? seq[i].imm16 : seq[i].r;
				uint32_t packed = addr | ((uint32_t)seq[i].d << 16) | cyc_b;
				emit_io_helper_call(e, jit, SLJIT_FUNC_ADDR(avr_jit_io_read),
									packed, pc_b, seg_max, next_w);
			} else if (seq[i].kind == JK_OUT_IO || seq[i].kind == JK_STS_IO) {
				uint32_t addr = (seq[i].kind == JK_STS_IO) ? seq[i].imm16 : seq[i].r;
				uint32_t packed = addr | ((uint32_t)seq[i].d << 16) | cyc_b;
				emit_io_helper_call(e, jit, SLJIT_FUNC_ADDR(avr_jit_io_write),
									packed, pc_b, seg_max, next_w);
			} else if (seq[i].kind == JK_WDR) {
				emit_io_helper_call(e, jit, SLJIT_FUNC_ADDR(avr_jit_wdr),
									0, pc_b, seg_max, next_w);
			} else {
				uint32_t is_sbi = (seq[i].kind == JK_SBI_IO) ? 1u : 0u;
				uint32_t packed = (uint32_t)seq[i].r | ((uint32_t)seq[i].imm16 << 16) | (is_sbi << 24);
				emit_io_helper_call(e, jit, SLJIT_FUNC_ADDR(avr_jit_io_rmw),
									packed, pc_b, seg_max, next_w);
			}
			cyc_so_far = 0;
			continue;
		}

		/* Batch consecutive PUSH (2..16) with single SP load/bounds-check/update */
		if (seq[i].kind == JK_PUSH && i + 1 < count && seq[i + 1].kind == JK_PUSH) {
			int k = 1;
			while (i + k < count && k < 16 && seq[i + k].kind == JK_PUSH)
				k++;
			emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
			struct sljit_jump * j_slow = emit_range_check(
				e, SLJIT_R1, jit->sram_store_min + (uint32_t)(k - 1), avr->ramend);
			record_side_exit(e, j_slow, cyc_so_far, seq[i].pc_word);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R2, 0, REG_DATA, 0, SLJIT_R1, 0);
			for (int j = 0; j < k; j++) {
				emit_ld_gpr(e, SLJIT_R0, seq[i + j].d);
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(SLJIT_R2), (sljit_sw)(-j), SLJIT_R0, 0);
			}
			sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, k);
			emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
			cyc_so_far += (uint32_t)(2 * k);
			i += k - 1;
			continue;
		}

		/* Batch consecutive POP (2..16) with single SP load/bounds-check/update */
		if (seq[i].kind == JK_POP && i + 1 < count && seq[i + 1].kind == JK_POP) {
			int k = 1;
			while (i + k < count && k < 16 && seq[i + k].kind == JK_POP)
				k++;
			uint32_t max_sp1 = (avr->ramend >= (uint32_t)(k - 1)) ? ((uint32_t)avr->ramend - (uint32_t)(k - 1)) : 0;
			emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			struct sljit_jump * j_slow = emit_range_check(e, SLJIT_R1, (uint32_t)avr->ioend + 1, max_sp1);
			record_side_exit(e, j_slow, cyc_so_far, seq[i].pc_word);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R2, 0, REG_DATA, 0, SLJIT_R1, 0);
			for (int j = 0; j < k; j++) {
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(SLJIT_R2), (sljit_sw)j);
				emit_st_gpr(e, SLJIT_R0, seq[i + j].d);
			}
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, k - 1);
			emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
			cyc_so_far += (uint32_t)(2 * k);
			i += k - 1;
			continue;
		}

		/* Fold adjacent LDI d1, k; EOR d2, d1 (d2 != d1) */
		if (seq[i].kind == JK_LDI && i + 1 < count &&
			seq[i + 1].kind == JK_EOR &&
			seq[i + 1].r == seq[i].d && seq[i + 1].d != seq[i].d) {
			uint8_t k = seq[i].r;
			emit_st_gpr_imm8(e, seq[i].d, k);
			emit_ld_gpr(e, SLJIT_R0, seq[i + 1].d);
			sljit_emit_op2(e->C, SLJIT_XOR32, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, k);
			emit_st_gpr(e, SLJIT_R0, seq[i + 1].d);
			emit_logical_flags(e, seq[i + 1].live_out);
			cyc_so_far += 2;
			i++;
			continue;
		}

		int fuse_here = (i == count - 1) ? last_fuse : FUSE_NONE;
		emit_body_ins(e, avr, jit, &seq[i], cyc_so_far, fuse_here);
		cyc_so_far += seq[i].cycles;
	}
	*cyc_so_far_io = cyc_so_far;
}

static void run_liveness(jins_t * seq, int count, uint8_t * live_io) {
	uint8_t live = *live_io;
	for (int i = count - 1; i >= 0; i--) {
		uint8_t z_eff = (seq[i].kind == JK_SBC || seq[i].kind == JK_SBCI || seq[i].kind == JK_CPC) ? FL_Z : 0;
		seq[i].live_out = live & (seq[i].writes | z_eff);
		live &= (uint8_t)~seq[i].writes;
		live |= seq[i].reads;
		/* Non-pure instructions may side-exit to interpreter or invoke I/O callbacks */
		if (!is_pure_arm_ins(seq[i].kind))
			live |= 0x7f;
	}
	*live_io = live;
}

static void flush_promoted_gprs(jit_emit_t * e, const int8_t * gpr_map,
								uint32_t gpr_written_mask, int num_promoted) {
	e->gpr_map = NULL;
	if (num_promoted <= 0)
		return;
	for (int r = 0; r < 32; r++) {
		if (gpr_map[r] >= 0 && (gpr_written_mask & (1u << r)))
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(REG_DATA), (sljit_sw)r, gpr_map[r], 0);
	}
}

static int scan_pure_arm(avr_t * avr, avr_jit_state_t * jit,
						 uint32_t start_w, uint32_t end_w,
						 jins_t * arm, int * arm_n_out, uint32_t * arm_cyc_out) {
	uint32_t aw = start_w, acyc = 0;
	int an = 0;
	while (aw < end_w && an < 8 && aw < jit->head.flash_words) {
		if (!decode_jins(avr, jit, aw, &arm[an]) || !is_pure_arm_ins(arm[an].kind))
			return 0;
		acyc += arm[an].cycles;
		aw += arm[an].words;
		an++;
	}
	if (aw != end_w || an == 0)
		return 0;
	*arm_n_out = an;
	*arm_cyc_out = acyc;
	return 1;
}

/* Emit SP bounds check + 2-byte return address push for RCALL/CALL/ICALL. */
static void emit_call_push_ret(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
							   uint32_t * work, uint32_t * work_tail,
							   uint32_t ret_word, uint32_t cyc_so_far, uint32_t term_word) {
	emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
	struct sljit_jump * j_slow = emit_range_check(e, SLJIT_R1, jit->sram_store_min + 1, avr->ramend);
	record_side_exit(e, j_slow, cyc_so_far, term_word);
	sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R2, 0, REG_DATA, 0, SLJIT_R1, 0);
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(SLJIT_R2), 0, SLJIT_IMM, (uint8_t)ret_word);
	sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_MEM1(SLJIT_R2), -1, SLJIT_IMM, (uint8_t)(ret_word >> 8));
	sljit_emit_op2(e->C, SLJIT_SUB, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 2);
	emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
	work_enqueue(jit, work, work_tail, ret_word);
}

static void emit_self_loop_term(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
								uint32_t * work, uint32_t * work_tail,
								const jins_t * term, const jins_t * last_ins,
								int can_defer_last, uint8_t loop_killed, int t_fuse,
								const int8_t * gpr_map, uint32_t gpr_written_mask, int num_promoted,
								uint32_t start_word, uint32_t cyc_so_far,
								uint32_t body_cyc, uint32_t max_cyc,
								struct sljit_label * entry_label,
								struct sljit_label * loop_body_label) {
	if (can_defer_last) {
		struct sljit_jump * j_slow_last = sljit_emit_cmp(
			e->C, SLJIT_SIG_LESS_EQUAL, REG_REM, 0, SLJIT_IMM, (sljit_sw)(body_cyc + 2 + max_cyc));

		/* Fast path: omit loop_killed flags during hot loop iteration */
		jins_t fast_li = *last_ins;
		fast_li.live_out = (uint8_t)(last_ins->live_out & ~loop_killed);
		emit_body_ins(e, avr, jit, &fast_li, cyc_so_far, t_fuse);
		struct sljit_jump * j_exit_nt = emit_fused_branch(e, t_fuse, term, 0);

		/* Hot taken back-edge */
		emit_sub_rem(e, (int32_t)(body_cyc + 2));
		struct sljit_jump * j_back = sljit_emit_jump(e->C, SLJIT_JUMP);
		sljit_set_label(j_back, loop_body_label);

		/* Cold not-taken loop exit: materialize missing flags cleanly */
		sljit_set_label(j_exit_nt, sljit_emit_label(e->C));
		uint8_t missing = (uint8_t)(last_ins->live_out & loop_killed);
		switch (last_ins->kind) {
			case JK_SUBI:
				sljit_emit_op2(e->C, SLJIT_ADD32, SLJIT_R0, 0, SLJIT_R2, 0, SLJIT_IMM, last_ins->r);
				sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_IMM, last_ins->r);
				emit_alu_flags(e, missing, 0, 0, 0);
				break;
			case JK_CPI:
				emit_ld_gpr(e, SLJIT_R0, last_ins->d);
				sljit_emit_op1(e->C, SLJIT_MOV32, SLJIT_R1, 0, SLJIT_IMM, last_ins->r);
				emit_alu_flags(e, missing, 0, 0, 0);
				break;
			case JK_CP:
				emit_ld_gpr(e, SLJIT_R0, last_ins->d);
				emit_ld_gpr(e, SLJIT_R1, last_ins->r);
				emit_alu_flags(e, missing, 0, 0, 0);
				break;
			case JK_SUB:
			case JK_ADD: {
				int is_add = (last_ins->kind == JK_ADD);
				emit_ld_gpr(e, SLJIT_R1, last_ins->r);
				sljit_emit_op2(e->C, is_add ? SLJIT_SUB32 : SLJIT_ADD32,
							   SLJIT_R0, 0, SLJIT_R2, 0, SLJIT_R1, 0);
				emit_alu_flags(e, missing, is_add, 0, 0);
			}	break;
			case JK_INC:
			case JK_DEC:
				emit_ld_gpr(e, SLJIT_R0, last_ins->d);
				emit_incdec_flags(e, missing, (last_ins->kind == JK_INC) ? 0x80 : 0x7f);
				break;
			case JK_AND: case JK_OR: case JK_ANDI: case JK_ORI:
				emit_ld_gpr(e, SLJIT_R0, last_ins->d);
				emit_logical_flags(e, missing);
				break;
			case JK_ADIW:
			case JK_SBIW: {
				int is_add = (last_ins->kind == JK_ADIW);
				sljit_emit_op2(e->C, is_add ? SLJIT_SUB32 : SLJIT_ADD32,
							   SLJIT_R1, 0, SLJIT_R2, 0, SLJIT_IMM, last_ins->r);
				sljit_emit_op2(e->C, SLJIT_AND32, SLJIT_R0, 0, SLJIT_R2, 0, SLJIT_IMM, 0xffff);
				emit_adiw_flags_exact(e, missing, is_add);
			}	break;
		}
		flush_promoted_gprs(e, gpr_map, gpr_written_mask, num_promoted);
		emit_sub_rem(e, (int32_t)(body_cyc + 1));
		emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);

		/* Cold path when rem <= body_cyc + 2 + max_cyc */
		sljit_set_label(j_slow_last, sljit_emit_label(e->C));
		if (num_promoted > 0)
			e->gpr_map = gpr_map;
		emit_body_ins(e, avr, jit, last_ins, cyc_so_far, FUSE_NONE);
		flush_promoted_gprs(e, gpr_map, gpr_written_mask, num_promoted);
		struct sljit_jump * j_slow_taken = emit_fused_branch(e, FUSE_NONE, term, 1);
		emit_sub_rem(e, (int32_t)(body_cyc + 1));
		emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);

		sljit_set_label(j_slow_taken, sljit_emit_label(e->C));
		emit_sub_rem(e, (int32_t)(body_cyc + 2));
		struct sljit_jump * j_to_entry = sljit_emit_jump(e->C, SLJIT_JUMP);
		sljit_set_label(j_to_entry, entry_label);
	} else {
		struct sljit_jump * j_nt = emit_fused_branch(e, t_fuse, term, 0);
		emit_sub_rem(e, (int32_t)(body_cyc + 2));
		struct sljit_jump * j_back = sljit_emit_cmp(
			e->C, SLJIT_SIG_GREATER, REG_REM, 0, SLJIT_IMM, (sljit_sw)max_cyc);
		sljit_set_label(j_back, loop_body_label);
		flush_promoted_gprs(e, gpr_map, gpr_written_mask, num_promoted);
		emit_exit_word(e, start_word);

		sljit_set_label(j_nt, sljit_emit_label(e->C));
		flush_promoted_gprs(e, gpr_map, gpr_written_mask, num_promoted);
		emit_sub_rem(e, (int32_t)(body_cyc + 1));
		emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);
	}
}

static void emit_term(jit_emit_t * e, avr_t * avr, avr_jit_state_t * jit,
					  uint32_t * work, uint32_t * work_tail,
					  const jins_t * term, uint32_t cyc_so_far, int t_fuse,
					  int term_skip_rjmp, uint32_t skip_rjmp_target) {
	switch (term->kind) {
		case JK_RJMP:
		case JK_JMP:
			if (term->kind == JK_RJMP && term->target == term->pc_word) {
				/*
				 * "rjmp .-2" with interrupts off: leave before it, so the
				 * interpreter runs one iteration and returns, and the run
				 * loop quits on that cycle (JMP_TO_SELF()).
				 */
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0,
						SLJIT_MEM1(REG_SREG), S_I);
				struct sljit_jump * j_ie = sljit_emit_cmp(e->C, SLJIT_NOT_EQUAL,
						SLJIT_R0, 0, SLJIT_IMM, 0);
				emit_sub_rem(e, (int32_t)cyc_so_far);
				emit_exit_word(e, term->pc_word);
				sljit_set_label(j_ie, sljit_emit_label(e->C));
			}
			emit_sub_rem(e, (int32_t)(cyc_so_far + term->cycles));
			emit_jump_target(e, jit, work, work_tail, term->target);
			break;

		case JK_BRBS:
		case JK_BRBC: {
			struct sljit_jump * j_taken = emit_fused_branch(e, t_fuse, term, 1);
			emit_sub_rem(e, (int32_t)(cyc_so_far + 1));
			emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);
			sljit_set_label(j_taken, sljit_emit_label(e->C));
			emit_sub_rem(e, (int32_t)(cyc_so_far + 2));
			emit_jump_target(e, jit, work, work_tail, term->target);
		}	break;

		case JK_SBRC:
		case JK_SBRS:
		case JK_SBIC_FAST:
		case JK_SBIS_FAST: {
			uint8_t reg_addr = (term->kind == JK_SBRC || term->kind == JK_SBRS) ? term->d : term->r;
			uint8_t mask = (term->kind == JK_SBRC || term->kind == JK_SBRS) ? term->r : term->d;
			int is_set = (term->kind == JK_SBRS || term->kind == JK_SBIS_FAST);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_DATA), reg_addr);
			sljit_emit_op2u(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, mask);
			struct sljit_jump * j_skip = sljit_emit_jump(e->C, is_set ? SLJIT_NOT_EQUAL : SLJIT_EQUAL);
			if (term_skip_rjmp) {
				if (skip_rjmp_target == term->pc_word) {
					/* Pure self-spinning bit wait: exit to interpreter O(1) handler */
					emit_sub_rem(e, (int32_t)cyc_so_far);
					emit_exit_word(e, term->pc_word);
				} else {
					emit_sub_rem(e, (int32_t)(cyc_so_far + 3));
					emit_jump_target(e, jit, work, work_tail, skip_rjmp_target);
				}
				sljit_set_label(j_skip, sljit_emit_label(e->C));
				emit_sub_rem(e, (int32_t)(cyc_so_far + 2));
				emit_jump_target(e, jit, work, work_tail, term->pc_word + 2);
			} else {
				emit_sub_rem(e, (int32_t)(cyc_so_far + 1));
				emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);
				sljit_set_label(j_skip, sljit_emit_label(e->C));
				emit_sub_rem(e, (int32_t)(cyc_so_far + term->imm16));
				emit_jump_target(e, jit, work, work_tail, term->pc_word + term->imm16);
			}
		}	break;

		case JK_SBIC_IO:
		case JK_SBIS_IO: {
			/*
			 * Hooked read: the helper calls r.c, stores the value in data[io]
			 * and charges 1 / 2 / 3 cycles. A forced exit returns rem = 0, which
			 * every jump target's entry guard / exit stub turns into an exit at
			 * the correct (skip-dependent) word.
			 */
			int is_set = (term->kind == JK_SBIS_IO);
			uint32_t packed = (uint32_t)term->r | ((uint32_t)term->d << 8) |
							  ((uint32_t)term->imm16 << 16) | ((uint32_t)is_set << 24);
			emit_sub_rem(e, (int32_t)cyc_so_far);
			emit_io_call(e, SLJIT_FUNC_ADDR(avr_jit_io_skip), packed, term->pc_word << 1);
			sljit_emit_op1(e->C, SLJIT_MOV32_U8, SLJIT_R0, 0, SLJIT_MEM1(REG_DATA), term->r);
			sljit_emit_op2u(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, term->d);
			struct sljit_jump * j_skip = sljit_emit_jump(e->C, is_set ? SLJIT_NOT_EQUAL : SLJIT_EQUAL);
			emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);
			sljit_set_label(j_skip, sljit_emit_label(e->C));
			emit_jump_target(e, jit, work, work_tail, term->pc_word + term->imm16);
		}	break;

		case JK_RETI: {
			emit_sub_rem(e, (int32_t)cyc_so_far);
			emit_io_call(e, SLJIT_FUNC_ADDR(avr_jit_reti), 0, term->pc_word << 1);
			sljit_emit_op1(e->C, SLJIT_MOV_U32, SLJIT_R0, 0,
						   SLJIT_MEM1(REG_AVR), (sljit_sw)offsetof(avr_t, pc));
			sljit_emit_op2(e->C, SLJIT_LSHR, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 1);
			/*
			 * No rem check needed: every compiled block's entry guard exits when
			 * rem <= its cycle budget (>= 1), so a forced exit (rem = 0) leaves at
			 * the popped PC; an uncompiled / out-of-range target exits too.
			 */
			emit_indirect_dispatch(e, jit->head.flash_words);
		}	break;

		case JK_CPSE: {
			emit_ld_gpr(e, SLJIT_R0, term->d);
			emit_ld_gpr(e, SLJIT_R1, term->r);
			struct sljit_jump * j_skip = sljit_emit_cmp(
				e->C, SLJIT_EQUAL | SLJIT_32, SLJIT_R0, 0, SLJIT_R1, 0);
			emit_sub_rem(e, (int32_t)(cyc_so_far + 1));
			emit_jump_target(e, jit, work, work_tail, term->pc_word + 1);
			sljit_set_label(j_skip, sljit_emit_label(e->C));
			emit_sub_rem(e, (int32_t)(cyc_so_far + term->imm16));
			emit_jump_target(e, jit, work, work_tail, term->pc_word + term->imm16);
		}	break;

		case JK_RCALL:
		case JK_CALL:
			emit_call_push_ret(e, avr, jit, work, work_tail,
							   term->pc_word + term->words, cyc_so_far, term->pc_word);
			emit_sub_rem(e, (int32_t)(cyc_so_far + term->cycles));
			emit_jump_target(e, jit, work, work_tail, term->target);
			break;

		case JK_IJMP:
			emit_ld16_gpr(e, SLJIT_R0, R_ZL, SLJIT_R2);
			emit_sub_rem(e, (int32_t)(cyc_so_far + 2));
			emit_indirect_dispatch(e, jit->head.flash_words);
			break;

		case JK_ICALL:
			emit_call_push_ret(e, avr, jit, work, work_tail,
							   term->pc_word + 1, cyc_so_far, term->pc_word);
			emit_ld16_gpr(e, SLJIT_R0, R_ZL, SLJIT_R2);
			emit_sub_rem(e, (int32_t)(cyc_so_far + 3));
			emit_indirect_dispatch(e, jit->head.flash_words);
			break;

		case JK_RET: {
			uint32_t max_sp1 = avr->ramend ? ((uint32_t)avr->ramend - 1) : 0;
			emit_ld16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			sljit_emit_op2(e->C, SLJIT_AND, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 0xffff);
			struct sljit_jump * j_slow = emit_range_check(e, SLJIT_R1, (uint32_t)avr->ioend + 1, max_sp1);
			record_side_exit(e, j_slow, cyc_so_far, term->pc_word);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R2, 0, REG_DATA, 0, SLJIT_R1, 0);
			/* AVR pushes low byte at sp, high byte at sp-1 -> pop high at sp+1, low at sp+2 */
			sljit_emit_op1(e->C, SLJIT_MOV_U8, SLJIT_R0, 0, SLJIT_MEM1(SLJIT_R2), 0);
			sljit_emit_op2(e->C, SLJIT_SHL, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_IMM, 8);
			sljit_emit_op1(e->C, SLJIT_MOV_U8, SLJIT_R2, 0, SLJIT_MEM1(SLJIT_R2), 1);
			sljit_emit_op2(e->C, SLJIT_OR, SLJIT_R0, 0, SLJIT_R0, 0, SLJIT_R2, 0);
			sljit_emit_op2(e->C, SLJIT_ADD, SLJIT_R1, 0, SLJIT_R1, 0, SLJIT_IMM, 1);
			emit_st16_gpr(e, SLJIT_R1, R_SPL, SLJIT_R2, 0);
			emit_sub_rem(e, (int32_t)(cyc_so_far + 4));
			emit_indirect_dispatch(e, jit->head.flash_words);
		}	break;
	}
}

/* ============================================================================
 * Basic-block / Superblock Compiler
 * ============================================================================ */

static void compile_block(avr_t * avr, avr_jit_state_t * jit, jit_emit_t * e,
						  uint32_t start_word, uint32_t * work, uint32_t * work_tail) {
	if (start_word >= jit->head.flash_words ||
		jit->head.block_tried[start_word] != 0 ||
		find_batch_label(e, start_word) != NULL)
		return;

	jins_t pre[JIT_MAX_BLK_INS];
	jins_t arm[8];
	jins_t post[JIT_MAX_BLK_INS];
	jins_t d_branch;
	jins_t term_ins;

	int pre_n = 0, arm_n = 0, post_n = 0;
	int has_diamond = 0;
	int d_pat = DPAT_NONE;
	uint32_t d_skip_cyc = 0, d_exec_cyc = 0;
	int has_term = 0;

	uint32_t cur_w = start_word;
	uint32_t pre_cyc = 0, post_cyc = 0;

	/* Phase 1: scan pre-diamond instructions */
	while (pre_n < JIT_MAX_BLK_INS && cur_w < jit->head.flash_words) {
		jins_t ins;
		if (!decode_jins(avr, jit, cur_w, &ins))
			break;
		if (is_terminator(ins.kind)) {
			if (ins.kind == JK_SBRC || ins.kind == JK_SBRS ||
				ins.kind == JK_SBIC_FAST || ins.kind == JK_SBIS_FAST) {
				uint32_t nw = ins.pc_word + 1;
				jins_t next_i;
				if (nw < jit->head.flash_words && decode_jins(avr, jit, nw, &next_i)) {
					if (next_i.kind == JK_RJMP && next_i.target > nw + 1 &&
						next_i.target <= nw + 1 + 12) {
						uint32_t acyc = 0;
						int an = 0;
						if (scan_pure_arm(avr, jit, nw + 1, next_i.target, arm, &an, &acyc)) {
							has_diamond = 1; d_pat = DPAT_SKIP_RJMP; d_branch = ins;
							arm_n = an; d_skip_cyc = 3; d_exec_cyc = 2 + acyc;
							cur_w = next_i.target;
							break;
						}
					} else if (is_pure_arm_ins(next_i.kind)) {
						has_diamond = 1; d_pat = DPAT_SKIP1; d_branch = ins;
						arm[0] = next_i; arm_n = 1;
						d_skip_cyc = 1u + next_i.words;
						d_exec_cyc = 1u + next_i.cycles;
						cur_w = nw + next_i.words;
						break;
					}
				}
			} else if (ins.kind == JK_CPSE) {
				uint32_t nw = ins.pc_word + 1;
				jins_t next_i;
				if (nw < jit->head.flash_words && decode_jins(avr, jit, nw, &next_i) &&
					is_pure_arm_ins(next_i.kind)) {
					has_diamond = 1; d_pat = DPAT_SKIP1; d_branch = ins;
					arm[0] = next_i; arm_n = 1;
					d_skip_cyc = 1u + next_i.words;
					d_exec_cyc = 1u + next_i.cycles;
					cur_w = nw + next_i.words;
					break;
				}
			} else if ((ins.kind == JK_BRBS || ins.kind == JK_BRBC) &&
					   ins.target > ins.pc_word + 1 && ins.target <= ins.pc_word + 1 + 12) {
				uint32_t acyc = 0;
				int an = 0;
				if (scan_pure_arm(avr, jit, ins.pc_word + 1, ins.target, arm, &an, &acyc)) {
					has_diamond = 1; d_pat = DPAT_BRANCH; d_branch = ins;
					arm_n = an; d_skip_cyc = 2; d_exec_cyc = 1 + acyc;
					cur_w = ins.target;
					break;
				}
			}
			term_ins = ins;
			has_term = 1;
			break;
		}
		pre[pre_n++] = ins;
		pre_cyc += ins.cycles;
		cur_w += ins.words;
	}

	/* Phase 2: scan post-diamond instructions up to terminator */
	if (has_diamond) {
		while (pre_n + arm_n + post_n < JIT_MAX_BLK_INS && cur_w < jit->head.flash_words) {
			jins_t ins;
			if (!decode_jins(avr, jit, cur_w, &ins))
				break;
			if (is_terminator(ins.kind)) {
				term_ins = ins;
				has_term = 1;
				break;
			}
			post[post_n++] = ins;
			post_cyc += ins.cycles;
			cur_w += ins.words;
		}
	}

	if (pre_n == 0 && !has_diamond && !has_term) {
		jit->head.block_tried[start_word] = 2;
		return;
	}

	const jins_t * term = has_term ? &term_ins : NULL;

	/* Detect SBRC/SBRS/SBIC/SBIS + RJMP pair on terminator */
	int term_skip_rjmp = 0;
	uint32_t skip_rjmp_target = 0;
	if (term && (term->kind == JK_SBRC || term->kind == JK_SBRS ||
				 term->kind == JK_SBIC_FAST || term->kind == JK_SBIS_FAST)) {
		uint32_t next_w = term->pc_word + 1;
		if (next_w < jit->head.flash_words) {
			jins_t rj;
			if (decode_jins(avr, jit, next_w, &rj) && rj.kind == JK_RJMP) {
				term_skip_rjmp = 1;
				skip_rjmp_target = rj.target;
			}
		}
	}

	uint32_t d_base_cyc = has_diamond ? (d_skip_cyc < d_exec_cyc ? d_skip_cyc : d_exec_cyc) : 0;
	uint32_t d_max_cyc  = has_diamond ? (d_skip_cyc > d_exec_cyc ? d_skip_cyc : d_exec_cyc) : 0;
	uint32_t body_cyc = pre_cyc + d_base_cyc + post_cyc;
	uint32_t max_cyc  = pre_cyc + d_max_cyc  + post_cyc;
	if (term)
		max_cyc += term_skip_rjmp ? 3u : term->cycles;

	/* Backward SREG liveness */
	uint8_t live = 0x7f;
	if (has_diamond) {
		run_liveness(post, post_n, &live);
		uint8_t live_arm = live;
		run_liveness(arm, arm_n, &live_arm);
		live = (uint8_t)(live | live_arm | d_branch.reads);
		run_liveness(pre, pre_n, &live);
	} else {
		run_liveness(pre, pre_n, &live);
	}

	/* Detect pure self-loop superblock */
	int is_self_loop = 0;
	if (term && (term->kind == JK_BRBS || term->kind == JK_BRBC) &&
		term->target == start_word && (pre_n + post_n) > 0) {
		is_self_loop = 1;
		for (int i = 0; i < pre_n; i++)
			if (!is_pure_arm_ins(pre[i].kind)) { is_self_loop = 0; break; }
		for (int i = 0; is_self_loop && i < post_n; i++)
			if (!is_pure_arm_ins(post[i].kind)) { is_self_loop = 0; break; }
	}

	int d_fuse = (has_diamond && d_pat == DPAT_BRANCH && pre_n > 0) ? check_br_fuse(&pre[pre_n - 1], &d_branch) : FUSE_NONE;
	const jins_t * t_prev = has_diamond ? ((post_n > 0) ? &post[post_n - 1] : NULL)
										: ((pre_n > 0) ? &pre[pre_n - 1] : NULL);
	int t_fuse = (term && (term->kind == JK_BRBS || term->kind == JK_BRBC)) ? check_br_fuse(t_prev, term) : FUSE_NONE;

	/* Self-loop GPR register promotion & cross-iteration dead-flag deferral */
	int8_t gpr_map[32];
	uint32_t gpr_written_mask = 0;
	int num_promoted = 0;
	uint8_t loop_killed = 0;
	int can_defer_last = 0;
	jins_t * last_ins = NULL;

	memset(gpr_map, -1, sizeof(gpr_map));
	if (is_self_loop) {
		uint8_t seen_read = 0, killed = 0;
		for (int i = 0; i < pre_n; i++) {
			seen_read |= (uint8_t)(pre[i].reads & ~killed);
			killed |= (uint8_t)(pre[i].writes & ~seen_read);
		}
		if (has_diamond) {
			seen_read |= (uint8_t)(d_branch.reads & ~killed);
			for (int i = 0; i < arm_n; i++)
				seen_read |= (uint8_t)(arm[i].reads & ~killed);
		}
		for (int i = 0; i < post_n; i++) {
			seen_read |= (uint8_t)(post[i].reads & ~killed);
			killed |= (uint8_t)(post[i].writes & ~seen_read);
		}
		seen_read |= (uint8_t)(term->reads & ~killed);
		loop_killed = killed;

		jins_t * lseq = has_diamond ? post : pre;
		int ln = has_diamond ? post_n : pre_n;
		if (ln > 0 && loop_killed && t_fuse != FUSE_NONE) {
			jins_t * li = &lseq[ln - 1];
			int ok_kind = (li->kind == JK_SUBI || li->kind == JK_CPI || li->kind == JK_CP ||
						   li->kind == JK_DEC || li->kind == JK_INC ||
						   (li->kind == JK_AND && li->d != li->r) ||
						   li->kind == JK_OR || li->kind == JK_ANDI || li->kind == JK_ORI ||
						   li->kind == JK_ADIW || li->kind == JK_SBIW ||
						   ((li->kind == JK_SUB || li->kind == JK_ADD) && li->d != li->r));
			if (ok_kind && (li->live_out & loop_killed)) {
				can_defer_last = 1;
				last_ins = li;
			}
		}

		if (JIT_MAX_PROMOTED > 0) {
			uint8_t acc[32] = {0};
			uint32_t forb = 0;
			const jins_t * seqs[3] = { pre, arm, post };
			int ns[3] = { pre_n, has_diamond ? arm_n : 0, has_diamond ? post_n : 0 };
			for (int s = 0; s < 3; s++) {
				for (int i = 0; i < ns[s]; i++) {
					const jins_t * x = &seqs[s][i];
					switch (x->kind) {
						case JK_ADD: case JK_ADC: case JK_SUB: case JK_SBC:
						case JK_AND: case JK_EOR: case JK_OR:
							acc[x->d] += 2; acc[x->r]++; gpr_written_mask |= (1u << x->d); break;
						case JK_CP: case JK_CPC:
							acc[x->d]++; acc[x->r]++; break;
						case JK_MOV:
							acc[x->d]++; acc[x->r]++; gpr_written_mask |= (1u << x->d); break;
						case JK_MOVW:
							acc[x->d]++; acc[x->d + 1]++; acc[x->r]++; acc[x->r + 1]++;
							gpr_written_mask |= (3u << x->d); break;
						case JK_CPI:
							acc[x->d]++; break;
						case JK_SUBI: case JK_SBCI: case JK_ORI: case JK_ANDI:
						case JK_COM: case JK_NEG: case JK_SWAP:
						case JK_INC: case JK_DEC: case JK_ASR: case JK_LSR: case JK_ROR:
						case JK_BLD:
							acc[x->d] += 2; gpr_written_mask |= (1u << x->d); break;
						case JK_LDS:
						case JK_STS:
							/* LDS/STS of a GPR address: keep that GPR in data[] */
							if (x->imm16 < 32)
								forb |= (1u << x->imm16);
							acc[x->d]++;
							if (x->kind == JK_LDS)
								gpr_written_mask |= (1u << x->d);
							break;
						case JK_LDI: case JK_IN_FAST: case JK_IN_SREG:
							acc[x->d]++; gpr_written_mask |= (1u << x->d); break;
						case JK_BST: case JK_OUT_FAST:
							acc[x->d]++; break;
						case JK_ADIW: case JK_SBIW:
							forb |= (3u << x->d); break;
						case JK_MUL: case JK_MULS:
							forb |= 3u | (1u << x->d) | (1u << x->r); break;
						default:
							break;
					}
				}
			}
			if (has_diamond) {
				if (d_branch.kind == JK_SBRC || d_branch.kind == JK_SBRS)
					acc[d_branch.d]++;
				else if (d_branch.kind == JK_CPSE) {
					acc[d_branch.d]++; acc[d_branch.r]++;
				}
			}
			for (int slot = 0; slot < JIT_MAX_PROMOTED; slot++) {
				int best = -1;
				uint8_t best_c = 1;
				for (int r = 0; r < 32; r++) {
					if (gpr_map[r] < 0 && !(forb & (1u << r)) && acc[r] > best_c) {
						best_c = acc[r];
						best = r;
					}
				}
				if (best < 0)
					break;
				gpr_map[best] = (int8_t)SLJIT_R(3 + slot);
				num_promoted++;
			}
		}
	}

	/* Record block entry label */
	struct sljit_label * entry_label = sljit_emit_label(e->C);
	e->batch_blks[e->batch_blk_n].word_pc = start_word;
	e->batch_blks[e->batch_blk_n].label = entry_label;
	e->batch_blk_n++;

	/* Compute segmented entry rem guard */
	uint32_t entry_guard_cyc = max_cyc;
	uint32_t first_io_cyc = 0;
	int has_pre_io = 0;
	for (int i = 0; i < pre_n; i++) {
		first_io_cyc += pre[i].cycles;
		if (is_io_helper_ins(pre[i].kind)) {
			has_pre_io = 1;
			break;
		}
	}
	if (has_pre_io) {
		entry_guard_cyc = first_io_cyc;
	} else if (has_diamond) {
		uint32_t post_io_cyc = pre_cyc + d_max_cyc;
		for (int i = 0; i < post_n; i++) {
			post_io_cyc += post[i].cycles;
			if (is_io_helper_ins(post[i].kind)) {
				entry_guard_cyc = post_io_cyc;
				break;
			}
		}
	}

	struct sljit_jump * j_exit_entry = sljit_emit_cmp(
		e->C, SLJIT_SIG_LESS_EQUAL, REG_REM, 0, SLJIT_IMM, (sljit_sw)entry_guard_cyc);

	/* Load promoted GPRs once on self-loop entry */
	e->gpr_map = NULL;
	if (is_self_loop && num_promoted > 0) {
		for (int r = 0; r < 32; r++) {
			if (gpr_map[r] >= 0)
				sljit_emit_op1(e->C, SLJIT_MOV32_U8, gpr_map[r], 0, SLJIT_MEM1(REG_DATA), (sljit_sw)r);
		}
	}

	struct sljit_label * loop_body_label = sljit_emit_label(e->C);
	if (is_self_loop && num_promoted > 0)
		e->gpr_map = gpr_map;

	uint32_t term_max_cyc = max_cyc - (pre_cyc + d_max_cyc + post_cyc);
	uint32_t post_first_seg_max = post_cyc + term_max_cyc;
	if (has_diamond) {
		uint32_t acc_p = 0;
		for (int i = 0; i < post_n; i++) {
			acc_p += post[i].cycles;
			if (is_io_helper_ins(post[i].kind)) {
				post_first_seg_max = acc_p;
				break;
			}
		}
	}
	uint32_t cyc_so_far = 0;
	int pre_emit_n = (is_self_loop && can_defer_last && !has_diamond) ? (pre_n - 1) : pre_n;
	int pre_fuse = has_diamond ? d_fuse : (is_self_loop && can_defer_last ? FUSE_NONE : t_fuse);
	emit_body_seq(e, avr, jit, pre, pre_emit_n, &cyc_so_far, pre_fuse, d_max_cyc + post_first_seg_max);

	/* Emit fused diamond if present */
	if (has_diamond) {
		struct sljit_jump * j_skip_arm = NULL;
		if (d_pat == DPAT_SKIP1 || d_pat == DPAT_SKIP_RJMP) {
			if (d_branch.kind == JK_CPSE) {
				emit_ld_gpr(e, SLJIT_R0, d_branch.d);
				emit_ld_gpr(e, SLJIT_R1, d_branch.r);
				j_skip_arm = sljit_emit_cmp(e->C, SLJIT_EQUAL | SLJIT_32, SLJIT_R0, 0, SLJIT_R1, 0);
			} else {
				uint8_t reg_addr = (d_branch.kind == JK_SBRC || d_branch.kind == JK_SBRS) ? d_branch.d : d_branch.r;
				uint8_t mask = (d_branch.kind == JK_SBRC || d_branch.kind == JK_SBRS) ? d_branch.r : d_branch.d;
				int is_set = (d_branch.kind == JK_SBRS || d_branch.kind == JK_SBIS_FAST);
				emit_ld_gpr(e, SLJIT_R0, reg_addr);
				sljit_emit_op2u(e->C, SLJIT_AND32 | SLJIT_SET_Z, SLJIT_R0, 0, SLJIT_IMM, mask);
				int skip_if_nz = (d_pat == DPAT_SKIP1) ? is_set : !is_set;
				j_skip_arm = sljit_emit_jump(e->C, skip_if_nz ? SLJIT_NOT_EQUAL : SLJIT_EQUAL);
			}
		} else {
			j_skip_arm = emit_fused_branch(e, d_fuse, &d_branch, 1);
		}

		uint32_t dummy_cyc = 0;
		emit_body_seq(e, avr, jit, arm, arm_n, &dummy_cyc, FUSE_NONE, 0);
		if (d_exec_cyc > d_skip_cyc) {
			emit_sub_rem(e, (int32_t)(d_exec_cyc - d_skip_cyc));
			sljit_set_label(j_skip_arm, sljit_emit_label(e->C));
		} else if (d_skip_cyc > d_exec_cyc) {
			struct sljit_jump * j_join = sljit_emit_jump(e->C, SLJIT_JUMP);
			sljit_set_label(j_skip_arm, sljit_emit_label(e->C));
			emit_sub_rem(e, (int32_t)(d_skip_cyc - d_exec_cyc));
			sljit_set_label(j_join, sljit_emit_label(e->C));
		} else {
			sljit_set_label(j_skip_arm, sljit_emit_label(e->C));
		}
		cyc_so_far += d_base_cyc;
		int post_emit_n = (is_self_loop && can_defer_last) ? (post_n - 1) : post_n;
		int post_fuse = (is_self_loop && can_defer_last) ? FUSE_NONE : t_fuse;
		emit_body_seq(e, avr, jit, post, post_emit_n, &cyc_so_far, post_fuse, term_max_cyc);
	}

	if (is_self_loop) {
		emit_self_loop_term(e, avr, jit, work, work_tail, term, last_ins,
							can_defer_last, loop_killed, t_fuse,
							gpr_map, gpr_written_mask, num_promoted,
							start_word, cyc_so_far, body_cyc, max_cyc,
							entry_label, loop_body_label);
	} else if (!term) {
		e->gpr_map = NULL;
		emit_sub_rem(e, (int32_t)cyc_so_far);
		emit_exit_word(e, cur_w);
	} else {
		e->gpr_map = NULL;
		emit_term(e, avr, jit, work, work_tail, term, cyc_so_far, t_fuse,
				  term_skip_rjmp, skip_rjmp_target);
	}

	/* Entry guard failure and out-of-line slow-path stubs */
	sljit_set_label(j_exit_entry, sljit_emit_label(e->C));
	emit_slice_exit_word(e, jit, start_word);
	flush_side_exits(e);
}

/* ============================================================================
 * Lifecycle, Trampoline, Batch Compilation, and Execution
 * ============================================================================ */

static int jit_add_chunk(avr_jit_state_t * jit, void * code) {
	if (jit->chunk_count >= jit->chunk_cap) {
		uint32_t ncap = jit->chunk_cap ? (jit->chunk_cap * 2) : 32;
		void ** nc = realloc(jit->chunks, ncap * sizeof(void *));
		if (!nc)
			return 0;
		jit->chunks = nc;
		jit->chunk_cap = ncap;
	}
	jit->chunks[jit->chunk_count++] = code;
	return 1;
}

static void jit_add_reloc(avr_jit_state_t * jit, sljit_uw jump_addr,
						  sljit_sw exec_offset, uint32_t target_word) {
	if (jit->reloc_count >= jit->reloc_cap) {
		uint32_t ncap = jit->reloc_cap ? (jit->reloc_cap * 2) : 256;
		jit_reloc_t * nr = realloc(jit->relocs, ncap * sizeof(*nr));
		if (!nr)
			return;
		jit->relocs = nr;
		jit->reloc_cap = ncap;
	}
	jit->relocs[jit->reloc_count].jump_addr = jump_addr;
	jit->relocs[jit->reloc_count].exec_offset = exec_offset;
	jit->relocs[jit->reloc_count].target_word = target_word;
	jit->reloc_count++;
}

static void * SLJIT_FUNC avr_jit_slice_continue(avr_t * avr, sljit_uw word_pc,
												sljit_sw rem, jit_ctx_t * ctx);

static jit_trampoline_fn jit_build_trampoline(void ** code_out, void ** slice_stub_out) {
	struct sljit_compiler * C = sljit_create_compiler(NULL);
	if (!C)
		return NULL;
	sljit_emit_enter(C, 0, SLJIT_ARGS1(W, P), JIT_NUM_SCRATCH, JIT_NUM_SAVED, 0);
	/* Arg 1 (ctx) is in SLJIT_S0; copy to REG_CTX (SLJIT_S5) and R1 for loads */
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_S0, 0);
	sljit_emit_op1(C, SLJIT_MOV, REG_CTX, 0, SLJIT_R1, 0);
	sljit_emit_op1(C, SLJIT_MOV, REG_AVR,  0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, avr));
	sljit_emit_op1(C, SLJIT_MOV, REG_DATA, 0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, data));
	sljit_emit_op1(C, SLJIT_MOV, REG_SREG, 0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, sreg));
	sljit_emit_op1(C, SLJIT_MOV, REG_BLKS, 0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, blocks));
	sljit_emit_op1(C, SLJIT_MOV, REG_REM,  0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, rem));
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R0, 0, SLJIT_MEM1(SLJIT_R1), (sljit_sw)offsetof(jit_ctx_t, entry));
	sljit_emit_ijump(C, SLJIT_JUMP, SLJIT_R0, 0);

	/*
	 * Shared slice-boundary stub: entered via jump with SLJIT_R0 = word_pc,
	 * REG_REM = current rem.
	 *   - REG_REM > 0: store ctx->rem and return word_pc (normal tail exit).
	 *   - REG_REM <= 0: call avr_jit_slice_continue(avr, word_pc, rem, ctx);
	 *     if non-NULL, reload REG_REM from ctx->rem and jump directly into the
	 *     next compiled block; otherwise return ctx->exit_word.
	 */
	struct sljit_label * lbl_slice = sljit_emit_label(C);
	struct sljit_jump * j_slice_end = sljit_emit_cmp(
		C, SLJIT_SIG_LESS_EQUAL, REG_REM, 0, SLJIT_IMM, 0);
	emit_store_ctx_field(C, SLJIT_MOV, (sljit_sw)offsetof(jit_ctx_t, rem), REG_REM, SLJIT_R1);
	sljit_emit_return(C, SLJIT_MOV, SLJIT_R0, 0);

	sljit_set_label(j_slice_end, sljit_emit_label(C));
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R1, 0, SLJIT_R0, 0);
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R0, 0, REG_AVR, 0);
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R2, 0, REG_REM, 0);
	sljit_emit_op1(C, SLJIT_MOV, SLJIT_R3, 0, REG_CTX, 0);
	sljit_emit_icall(C, SLJIT_CALL, SLJIT_ARGS4(P, P, W, W, P),
					 SLJIT_IMM, SLJIT_FUNC_ADDR(avr_jit_slice_continue));
	struct sljit_jump * j_exit = sljit_emit_cmp(C, SLJIT_EQUAL, SLJIT_RETURN_REG, 0, SLJIT_IMM, 0);
	emit_load_ctx_field(C, SLJIT_MOV, REG_REM, (sljit_sw)offsetof(jit_ctx_t, rem), SLJIT_R1);
	sljit_emit_ijump(C, SLJIT_JUMP, SLJIT_RETURN_REG, 0);

	sljit_set_label(j_exit, sljit_emit_label(C));
	emit_load_ctx_field(C, SLJIT_MOV_U32, SLJIT_R0, (sljit_sw)offsetof(jit_ctx_t, exit_word), SLJIT_R1);
	sljit_emit_return(C, SLJIT_MOV, SLJIT_R0, 0);

	void * code = sljit_generate_code(C, 0, NULL);
	if (!code) {
		sljit_free_compiler(C);
		return NULL;
	}
	*code_out = code;
	*slice_stub_out = (void *)(uintptr_t)sljit_get_label_addr(lbl_slice);
	sljit_free_compiler(C);
	return (jit_trampoline_fn)(uintptr_t)code;
}

static avr_jit_state_t * jit_init(avr_t * avr) {
	avr_jit_state_t * jit = calloc(1, sizeof(*jit));
	if (!jit)
		return NULL;
	uint32_t fw = (avr->flashend + 1) >> 1;
	jit->blocks = calloc(fw + 1, sizeof(void *));
	jit->head.block_tried = calloc(fw + 1, 1);
	jit->trampoline = jit_build_trampoline(&jit->trampoline_code, &jit->slice_stub);
	if (!jit->blocks || !jit->head.block_tried || !jit->trampoline || !jit->slice_stub) {
		if (jit->trampoline_code)
			sljit_free_code(jit->trampoline_code, NULL);
		free(jit->blocks);
		free(jit->head.block_tried);
		/* Keep a disabled sentinel (flash_words == 0) so avr_jit_should_try stays false */
		memset(jit, 0, sizeof(*jit));
		avr->jit_state = jit;
		return NULL;
	}
	jit->head.flash_words = fw;

	jit->fast_sp = jit_fast_sp_now(avr);
	jit->sram_store_min = (uint32_t)avr->ioend + 1;
	for (uint32_t a = avr->ioend + 1; a < (uint32_t)(MAX_IOs + 32) && a <= avr->ramend; a++) {
		if (avr->io[AVR_DATA_TO_IO(a)].irq) {
			jit->sram_store_min = (uint32_t)(MAX_IOs + 32);
			break;
		}
	}

	avr->jit_state = jit;
	return jit;
}

static void jit_compile_from(avr_t * avr, avr_jit_state_t * jit, uint32_t start_word) {
	if (start_word >= jit->head.flash_words || jit->head.block_tried[start_word] != 0)
		return;

	struct sljit_compiler * C = sljit_create_compiler(NULL);
	if (!C) {
		jit->head.block_tried[start_word] = 2;
		return;
	}
	sljit_set_context(C, 0, SLJIT_ARGS1(W, P), JIT_NUM_SCRATCH, JIT_NUM_SAVED, 0);

	uint32_t work[JIT_MAX_WORK];
	uint32_t head = 0, tail = 0;
	work[tail++] = start_word;

	batch_blk_t batch_blks[JIT_MAX_WORK];
	jit_emit_t e;
	memset(&e, 0, sizeof(e));
	e.C = C;
	e.batch_blks = batch_blks;

	while (head < tail && !e.oom) {
		uint32_t w = work[head++];
		compile_block(avr, jit, &e, w, work, &tail);
	}

	if (e.oom || e.batch_blk_n == 0) {
		if (e.oom)
			jit->head.block_tried[start_word] = 2;
		free(e.batch_jmps);
		sljit_free_compiler(C);
		return;
	}

	/* Resolve intra-batch jumps directly; emit exit stubs for unresolved targets */
	uint8_t * is_unresolved = e.batch_jmp_n ? calloc(e.batch_jmp_n, 1) : NULL;
	for (uint32_t i = 0; i < e.batch_jmp_n; i++) {
		uint32_t tw = e.batch_jmps[i].target_word;
		struct sljit_label * lbl = find_batch_label(&e, tw);
		if (lbl) {
			sljit_set_label(e.batch_jmps[i].jump, lbl);
		} else if (tw < jit->head.flash_words && jit->blocks[tw]) {
			sljit_set_target(e.batch_jmps[i].jump, (sljit_uw)(uintptr_t)jit->blocks[tw]);
		} else {
			struct sljit_label * stub = sljit_emit_label(C);
			emit_exit_word(&e, tw);
			sljit_set_label(e.batch_jmps[i].jump, stub);
			if (is_unresolved && tw < jit->head.flash_words && jit->head.block_tried[tw] != 2)
				is_unresolved[i] = 1;
		}
	}

	void * code = sljit_generate_code(C, 0, NULL);
	if (!code || !jit_add_chunk(jit, code)) {
		if (code)
			sljit_free_code(code, NULL);
		for (uint32_t i = 0; i < e.batch_blk_n; i++)
			jit->head.block_tried[batch_blks[i].word_pc] = 2;
		free(is_unresolved);
		free(e.batch_jmps);
		sljit_free_compiler(C);
		return;
	}

	sljit_sw exec_off = sljit_get_executable_offset(C);
	for (uint32_t i = 0; i < e.batch_blk_n; i++) {
		uint32_t w = batch_blks[i].word_pc;
		jit->blocks[w] = (void *)(uintptr_t)sljit_get_label_addr(batch_blks[i].label);
		jit->head.block_tried[w] = 1;
	}
	for (uint32_t i = 0; i < e.batch_jmp_n; i++) {
		if (is_unresolved && is_unresolved[i]) {
			jit_add_reloc(jit, sljit_get_jump_addr(e.batch_jmps[i].jump),
						  exec_off, e.batch_jmps[i].target_word);
		}
	}

	free(is_unresolved);
	free(e.batch_jmps);
	sljit_free_compiler(C);

	/* Patch pending relocations whose target blocks are now compiled */
	for (uint32_t i = 0; i < jit->reloc_count; ) {
		uint32_t tw = jit->relocs[i].target_word;
		if (tw < jit->head.flash_words && jit->blocks[tw]) {
			sljit_set_jump_addr(jit->relocs[i].jump_addr,
								(sljit_uw)(uintptr_t)jit->blocks[tw],
								jit->relocs[i].exec_offset);
			jit->relocs[i] = jit->relocs[--jit->reloc_count];
		} else {
			i++;
		}
	}
}

/*
 * Direct in-JIT slice-boundary continuation called from jit->slice_stub when
 * REG_REM <= 0. Maintains exact parity with slice_done in sim_core_fast.c.
 * Returns the next compiled block address to jump directly into (updating
 * ctx->rem), or NULL to exit the trampoline with ctx->exit_word / ctx->exit_mode.
 */
static void * SLJIT_FUNC avr_jit_slice_continue(avr_t * avr, sljit_uw word_pc,
												sljit_sw rem, jit_ctx_t * ctx) {
	avr_jit_state_t * jit = (avr_jit_state_t *)avr->jit_state;
	if (unlikely(!ctx->args || !avr->batch_end_cycle || _AVR_TRACE_ACTIVE(avr))) {
		ctx->rem = rem;
		ctx->exit_word = (uint32_t)word_pc;
		if (ctx->args)
			ctx->args->exit_mode = AVR_JIT_EXIT_NORMAL;
		return NULL;
	}

	avr->pc = (avr_flashaddr_t)(word_pc << 1);
	avr->cycle = avr->jit_end_cycle - (avr_cycle_count_t)(int64_t)rem;

	avr_cycle_count_t prev_cycle = avr->cycle;
	if (avr->cycle >= avr->next_timer_cycle)
		avr_cycle_timer_process(avr);
	if (unlikely(avr->batch_end_cycle == 0 || avr->cycle < prev_cycle))
		goto exit_return;

	if (unlikely(!avr->sreg[S_I] && avr->state == cpu_Running &&
				 avr->pc <= avr->flashend && JMP_TO_SELF(avr))) {
		_avr_gracefully_quit(avr, "rjmp .-2 with interrupts off");
		goto exit_return;
	}

	if (unlikely(avr->state != cpu_Running))
		goto exit_return;

	if (avr->interrupt_state) {
		if (unlikely(avr->interrupt_state < 0)) {
			if (likely(avr->sreg[S_I])) {
				if (++avr->interrupt_state == 0)
					avr->interrupt_state = (int8_t)avr_has_pending_interrupts(avr);
			}
		} else if (likely(avr->sreg[S_I])) {
			avr_service_interrupts(avr);
		}
	}

	if (unlikely(avr->state != cpu_Running || avr->gdb != NULL ||
				 _AVR_TRACE_ACTIVE(avr) || avr->bin_trace != NULL ||
				 avr->decode_cache != ctx->args->decode_cache ||
				 avr->sram_tracepoint_count != 0 ||
				 jit_fast_sp_now(avr) != jit->fast_sp ||
				 avr->run_cycle_limit <= 1))
		goto exit_return;

	if (unlikely(avr->batch_tracked_limit &&
				 avr->run_cycle_limit != avr->batch_tracked_limit)) {
		avr->batch_tracked_limit = avr->run_cycle_limit;
		avr_cycle_count_t new_end = ctx->args->batch_start + avr->batch_tracked_limit;
		if (new_end < ctx->args->batch_start)
			new_end = UINT64_MAX - 1;
		avr->batch_end_cycle = new_end;
	}

	if (avr->cycle >= avr->batch_end_cycle)
		goto exit_return;

	if (unlikely(avr->pc >= avr->flashend)) {
		ctx->rem = 0;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
		ctx->rem_excess = 0;
#endif
		jit->deadline_changed = 1;
		ctx->exit_word = avr->pc >> 1;
		ctx->args->exit_mode = AVR_JIT_EXIT_CRASH;
		return NULL;
	}

	avr_cycle_count_t raw_rem = _avr_batch_slice_cycles(avr, avr->batch_end_cycle);
	if (unlikely(raw_rem > (1ULL << 60)))
		raw_rem = (1ULL << 60);
	avr->run_cycle_count = raw_rem;

	int64_t next_rem = (int64_t)raw_rem;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
	int64_t next_excess = 0;
	if (next_rem > 0x3fffffffLL) {
		next_excess = next_rem - 0x3fffffffLL;
		next_rem = 0x3fffffffLL;
	}
	ctx->rem_excess = next_excess;
#endif
	avr->jit_end_cycle = avr->cycle + (avr_cycle_count_t)next_rem;
	jit->deadline_changed = 0;
	ctx->rem = (sljit_sw)next_rem;

	uint32_t new_w = avr->pc >> 1;
	ctx->exit_word = new_w;

	if (likely(!jit->pending_invalidate && next_rem > 2 && new_w < jit->head.flash_words)) {
		void * blk = jit->blocks[new_w];
		if (unlikely(!blk && jit->head.block_tried[new_w] == 0)) {
			jit_compile_from(avr, jit, new_w);
			blk = jit->blocks[new_w];
		}
		if (likely(blk != NULL))
			return blk;
	}

	ctx->args->exit_mode = AVR_JIT_EXIT_INTERP;
	return NULL;

exit_return:
	ctx->rem = 0;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
	ctx->rem_excess = 0;
#endif
	jit->deadline_changed = 1;
	ctx->exit_word = avr->pc >> 1;
	ctx->args->exit_mode = AVR_JIT_EXIT_RETURN;
	return NULL;
}

void avr_jit_invalidate(avr_t * avr) {
	avr_jit_state_t * jit = (avr_jit_state_t *)avr->jit_state;
	if (!jit)
		return;
	if (jit->executing) {
		jit->pending_invalidate = 1;
		return;
	}
	for (uint32_t i = 0; i < jit->chunk_count; i++)
		sljit_free_code(jit->chunks[i], NULL);
	if (jit->trampoline_code)
		sljit_free_code(jit->trampoline_code, NULL);
	free(jit->chunks);
	free(jit->blocks);
	free(jit->head.block_tried);
	free(jit->relocs);
	free(jit);
	avr->jit_state = NULL;
}

uint32_t avr_jit_run(avr_t * avr, uint32_t start_word, int64_t * rem_io,
					 avr_jit_run_args_t * args) {
	if (args)
		args->exit_mode = AVR_JIT_EXIT_NORMAL;

	avr_jit_state_t * jit = (avr_jit_state_t *)avr->jit_state;
	if (unlikely(!jit)) {
		jit = jit_init(avr);
		if (unlikely(!jit))
			return start_word;
	}
	if (unlikely(start_word >= jit->head.flash_words))
		return start_word;

	void * entry = jit->blocks[start_word];
	if (unlikely(!entry)) {
		if (jit->head.block_tried[start_word] == 2)
			return start_word;
		jit_compile_from(avr, jit, start_word);
		entry = jit->blocks[start_word];
		if (!entry)
			return start_word;
	}

	int64_t rem_in = *rem_io;
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
	int64_t rem_excess = 0;
	if (rem_in > 0x3fffffffLL) {
		rem_excess = rem_in - 0x3fffffffLL;
		rem_in = 0x3fffffffLL;
		avr->jit_end_cycle -= (avr_cycle_count_t)rem_excess;
	}
#endif

	jit_ctx_t ctx = {
		.avr       = avr,
		.data      = avr->data,
		.sreg      = avr->sreg,
		.blocks    = jit->blocks,
		.entry     = entry,
		.rem       = (sljit_sw)rem_in,
		.exit_word = start_word,
		.args      = args,
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
		.rem_excess = rem_excess,
#endif
	};

	jit->deadline_changed = 0;
	uint32_t exit_word;
	for (;;) {
		if (args)
			args->exit_mode = AVR_JIT_EXIT_NORMAL;
		jit->executing = 1;
		exit_word = (uint32_t)jit->trampoline(&ctx);
		jit->executing = 0;

		if (unlikely(jit->pending_invalidate))
			break;

		if ((!args || args->exit_mode == AVR_JIT_EXIT_NORMAL) &&
			ctx.rem > 2 &&
			exit_word < jit->head.flash_words &&
			jit->head.block_tried[exit_word] == 0) {
			jit_compile_from(avr, jit, exit_word);
			if (jit->blocks[exit_word]) {
				ctx.entry = jit->blocks[exit_word];
#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
				if (jit->deadline_changed) {
					ctx.rem_excess = 0;
					jit->deadline_changed = 0;
				}
#endif
				continue;
			}
		}
		break;
	}

	int deadline_changed = jit->deadline_changed;
	(void)deadline_changed;

	if (unlikely(jit->pending_invalidate))
		avr_jit_invalidate(avr);

#if !(defined SLJIT_64BIT_ARCHITECTURE && SLJIT_64BIT_ARCHITECTURE)
	if (ctx.rem_excess > 0 && !deadline_changed) {
		*rem_io = (int64_t)ctx.rem + ctx.rem_excess;
		avr->jit_end_cycle += (avr_cycle_count_t)ctx.rem_excess;
	} else {
		*rem_io = (int64_t)ctx.rem;
	}
#else
	*rem_io = (int64_t)ctx.rem;
#endif
	return exit_word;
}

#endif /* SIMAVR_HAVE_JIT */
