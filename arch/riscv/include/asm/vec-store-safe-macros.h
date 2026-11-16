/*
 * Helpers for storing a partial vector with scalar instructions.
 *
 * On SpacemiT K3 (X100/A100) the vector unit performs the accesses of the
 * whole store window (vlenb << log2(LMUL) bytes) and only then applies the vl
 * mask, so a vector store with vl < VLMAX writes the masked-off elements as
 * well.  Code that must not overrun the destination extracts the elements with
 * vmv.x.s and stores them with scalar instructions instead.
 *
 * Extraction happens on the data register itself at the caller's live
 * SEW/LMUL, so no scratch vector register group is needed.  A separate group
 * would instead have to respect the ISA constraints on vector register
 * groups: the first register number must be a multiple of LMUL, and the group
 * must not extend past v31.  A group that breaks either rule -- for example
 * one starting at v30 with LMUL=4, which would span v30..v33 -- is a reserved
 * encoding and cannot be used as scratch space at all.
 *
 * vslidedown.vi shifts within the active vl, so after k shifts element 0 holds
 * the k-th original element.  All call sites guarantee n <= vl.
 *
 * \v is CLOBBERED (shifted out).  Copy it first with vmv.v.v if needed later.
 *
 * Arguments:
 *	\v	data vector register (clobbered)
 *	\n element/byte count, <= vl, not modified
 *	\addr	destination pointer
 *	\gp	scratch GPR, destination pointer (clobbered)
 *	\gc	scratch GPR, counter (clobbered)
 *	\gd	scratch GPR, extracted element (clobbered)
 */

#ifndef __ASM_RISCV_VEC_STORE_SAFE_MACROS_H
#define __ASM_RISCV_VEC_STORE_SAFE_MACROS_H

/* 32-bit stores, immediate element count. */
	.macro	vec_stw_ni v, ne, addr, gp, gc, gd
	mv		\gp, \addr
	li		\gc, \ne
	beqz		\gc, .Lvswi_done\@
.Lvswi_loop\@:
	vmv.x.s		\gd, \v
	sw		\gd, 0(\gp)
	addi		\gp, \gp, 4
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvswi_loop\@
.Lvswi_done\@:
	.endm

/* 32-bit stores, runtime element count in \ncnt (not modified). */
	.macro	vec_stw_nr v, ncnt, addr, gp, gc, gd
	mv		\gp, \addr
	mv		\gc, \ncnt
	beqz		\gc, .Lvswr_done\@
.Lvswr_loop\@:
	vmv.x.s		\gd, \v
	sw		\gd, 0(\gp)
	addi		\gp, \gp, 4
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvswr_loop\@
.Lvswr_done\@:
	.endm

/* 32-bit stores, runtime count in \ncnt with signed byte stride in \stride. */
	.macro	vec_stw_ns v, ncnt, addr, stride, gp, gc, gd
	mv		\gp, \addr
	mv		\gc, \ncnt
	beqz		\gc, .Lvsws_done\@
.Lvsws_loop\@:
	vmv.x.s		\gd, \v
	sw		\gd, 0(\gp)
	add		\gp, \gp, \stride
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvsws_loop\@
.Lvsws_done\@:
	.endm

/* 32-bit stores, immediate count with signed byte stride in \stride. */
	.macro	vec_stw_nsi v, ne, addr, stride, gp, gc, gd
	mv		\gp, \addr
	li		\gc, \ne
	beqz		\gc, .Lvswsi_done\@
.Lvswsi_loop\@:
	vmv.x.s		\gd, \v
	sw		\gd, 0(\gp)
	add		\gp, \gp, \stride
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvswsi_loop\@
.Lvswsi_done\@:
	.endm

/* Byte stores, immediate count. */
	.macro	vec_stb_ni v, nb, addr, gp, gc, gd
	mv		\gp, \addr
	li		\gc, \nb
	beqz		\gc, .Lvsbi_done\@
.Lvsbi_loop\@:
	vmv.x.s		\gd, \v
	sb		\gd, 0(\gp)
	addi		\gp, \gp, 1
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvsbi_loop\@
.Lvsbi_done\@:
	.endm

/* Byte stores, runtime count in \nb (not modified). */
	.macro	vec_stb_nr v, nb, addr, gp, gc, gd
	mv		\gp, \addr
	mv		\gc, \nb
	beqz		\gc, .Lvsbr_done\@
.Lvsbr_loop\@:
	vmv.x.s		\gd, \v
	sb		\gd, 0(\gp)
	addi		\gp, \gp, 1
	vslidedown.vi	\v, \v, 1
	addi		\gc, \gc, -1
	bnez		\gc, .Lvsbr_loop\@
.Lvsbr_done\@:
	.endm

#endif /* __ASM_RISCV_VEC_STORE_SAFE_MACROS_H */
