/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2025 SpacemiT
 *
 * Errata handling for SpacemiT SoCs.
 */

#ifndef _ASM_RISCV_ERRATA_SPACEMIT_H
#define _ASM_RISCV_ERRATA_SPACEMIT_H

#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/types.h>

/*
 * The vector store on the X100 and A100 cores issues the accesses of the
 * whole store window (vlenb << log2(LMUL) bytes) and applies the vl mask
 * only afterwards.  A loop that advances by less than the window therefore
 * touches memory past the bytes it has processed.
 *
 * The answer is taken from the machine compatible rather than at build time,
 * so a kernel that carries support for the affected SoC keeps using the
 * vector paths when it boots on a machine that is not affected.
 */
static __always_inline bool spacemit_vstore_erratum(void)
{
	if (!IS_ENABLED(CONFIG_RISCV_ERRATA_SPACEMIT_VSTORE))
		return false;

	/*
	 * Without a populated device tree there is no machine to match
	 * against, so stay on the safe side instead of assuming an
	 * unaffected machine.
	 */
	if (!of_have_populated_dt())
		return true;

	return of_machine_is_compatible("spacemit,k3");
}

#endif /* _ASM_RISCV_ERRATA_SPACEMIT_H */
