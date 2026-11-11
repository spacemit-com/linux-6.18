/* SPDX-License-Identifier: GPL-2.0-only */

#include <linux/linkage.h>
#include <asm/asm.h>
#include <asm/asm-extable.h>
#include <asm/csr.h>

#define pDst a0
#define pSrc a1
#define iNum a2

#define iVL a3

#define ELEM_LMUL_SETTING m8
#define vData v0

	.macro fixup op reg addr lbl
100:
	\op \reg, \addr
	_asm_extable	100b, \lbl
	.endm

SYM_FUNC_START(__asm_vector_usercopy)
	/* Enable access to user memory */
	li	t6, SR_SUM
	csrs	CSR_STATUS, t6
	mv	t6, ra

	call 	__asm_vector_usercopy_sum_enabled

	/* Disable access to user memory */
	mv 	ra, t6
	li 	t6, SR_SUM
	csrc	CSR_STATUS, t6
	ret
SYM_FUNC_END(__asm_vector_usercopy)

SYM_FUNC_START(__asm_vector_usercopy_sum_enabled)
#ifdef CONFIG_RISCV_ERRATA_SPACEMIT_VSTORE
	/*
	 * On SpacemiT K3 (X100) a vector store issues accesses for the
	 * whole store window (vlenb << log2(LMUL) bytes) and applies the vl
	 * mask only afterwards, so a store with vl < VLMAX writes past the end
	 * of the requested range.  Run the vector loop only while at least one
	 * full window is left, and hand the remainder to the scalar routine,
	 * which is exception-table protected and reports the short count.
	 *
	 * The scalar routine must preserve t6: __asm_vector_usercopy keeps the
	 * return address there while we run with SUM enabled.
	 */
	vsetvli	iVL, zero, e8, ELEM_LMUL_SETTING, ta, ma
.Lk3_loop:
	bltu	iNum, iVL, .Lk3_tail
	vsetvli	zero, iVL, e8, ELEM_LMUL_SETTING, ta, ma
	fixup vle8.v vData, (pSrc), 10f
	sub iNum, iNum, iVL
	add pSrc, pSrc, iVL
	fixup vse8.v vData, (pDst), 11f
	add pDst, pDst, iVL
	bnez iNum, .Lk3_loop

.Lk3_tail:
	/* SUM is already enabled by __asm_vector_usercopy. */
	tail fallback_scalar_usercopy_sum_enabled
#else
loop:
	vsetvli iVL, iNum, e8, ELEM_LMUL_SETTING, ta, ma
	fixup vle8.v vData, (pSrc), 10f
	sub iNum, iNum, iVL
	add pSrc, pSrc, iVL
	fixup vse8.v vData, (pDst), 11f
	add pDst, pDst, iVL
	bnez iNum, loop
#endif

	/* Exception fixup for vector load is shared with normal exit */
10:
	mv	a0, iNum
	ret

	/* Exception fixup code for vector store. */
11:
	/* Undo the subtraction after vle8.v */
	add	iNum, iNum, iVL
	/* Make sure the scalar fallback skip already processed bytes */
	csrr	t2, CSR_VSTART
	sub	iNum, iNum, t2
	j	10b
SYM_FUNC_END(__asm_vector_usercopy_sum_enabled)
