/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2021 SiFive
 */
#include <linux/linkage.h>
#include <linux/export.h>
#include <asm/asm.h>
#include <asm/csr.h>
#include <asm/vec-store-safe-macros.h>

/*
 * On SpacemiT K3 the vector store issues accesses for the whole store window
 * and applies the vl mask only afterwards, so a store with vl < VLMAX writes
 * past the end of the requested range.  Therefore only full VLMAX batches are
 * stored with vse8.v here; the remainder is done with scalars.
 */

SYM_FUNC_START(xor_regs_2_)
	csrr a3, CSR_VLENB
	slli a3, a3, 3			/* one e8/m8 window in bytes */
	bltu a0, a3, 2f
1:
	vsetvli zero, a3, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	sub a0, a0, a3
	vxor.vv v16, v0, v8
	add a2, a2, a3
	vse8.v v16, (a1)
	add a1, a1, a3
	bltu a0, a3, 2f
	bnez a0, 1b
	ret
2:
	beqz a0, 3f
	vsetvli zero, a0, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	vxor.vv v16, v0, v8
	vec_stb_nr v16, a0, a1, t3, t4, t5
3:
	ret
SYM_FUNC_END(xor_regs_2_)
EXPORT_SYMBOL(xor_regs_2_)

SYM_FUNC_START(xor_regs_3_)
	csrr a4, CSR_VLENB
	slli a4, a4, 3
	bltu a0, a4, 2f
1:
	vsetvli zero, a4, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	sub a0, a0, a4
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	add a2, a2, a4
	vxor.vv v16, v0, v16
	add a3, a3, a4
	vse8.v v16, (a1)
	add a1, a1, a4
	bltu a0, a4, 2f
	bnez a0, 1b
	ret
2:
	beqz a0, 3f
	vsetvli zero, a0, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	vxor.vv v16, v0, v16
	vec_stb_nr v16, a0, a1, t3, t4, t5
3:
	ret
SYM_FUNC_END(xor_regs_3_)
EXPORT_SYMBOL(xor_regs_3_)

SYM_FUNC_START(xor_regs_4_)
	csrr a5, CSR_VLENB
	slli a5, a5, 3
	bltu a0, a5, 2f
1:
	vsetvli zero, a5, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	sub a0, a0, a5
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	add a2, a2, a5
	vxor.vv v0, v0, v16
	vle8.v v24, (a4)
	add a3, a3, a5
	vxor.vv v16, v0, v24
	add a4, a4, a5
	vse8.v v16, (a1)
	add a1, a1, a5
	bltu a0, a5, 2f
	bnez a0, 1b
	ret
2:
	beqz a0, 3f
	vsetvli zero, a0, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	vxor.vv v0, v0, v16
	vle8.v v24, (a4)
	vxor.vv v16, v0, v24
	vec_stb_nr v16, a0, a1, t3, t4, t5
3:
	ret
SYM_FUNC_END(xor_regs_4_)
EXPORT_SYMBOL(xor_regs_4_)

SYM_FUNC_START(xor_regs_5_)
	csrr a6, CSR_VLENB
	slli a6, a6, 3
	bltu a0, a6, 2f
1:
	vsetvli zero, a6, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	sub a0, a0, a6
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	add a2, a2, a6
	vxor.vv v0, v0, v16
	vle8.v v24, (a4)
	add a3, a3, a6
	vxor.vv v0, v0, v24
	vle8.v v8, (a5)
	add a4, a4, a6
	vxor.vv v16, v0, v8
	add a5, a5, a6
	vse8.v v16, (a1)
	add a1, a1, a6
	bltu a0, a6, 2f
	bnez a0, 1b
	ret
2:
	beqz a0, 3f
	vsetvli zero, a0, e8, m8, ta, ma
	vle8.v v0, (a1)
	vle8.v v8, (a2)
	vxor.vv v0, v0, v8
	vle8.v v16, (a3)
	vxor.vv v0, v0, v16
	vle8.v v24, (a4)
	vxor.vv v0, v0, v24
	vle8.v v8, (a5)
	vxor.vv v16, v0, v8
	vec_stb_nr v16, a0, a1, t3, t4, t5
3:
	ret
SYM_FUNC_END(xor_regs_5_)
EXPORT_SYMBOL(xor_regs_5_)
