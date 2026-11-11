# SPDX-License-Identifier: GPL-2.0-only

# When the SpacemiT K3 vector store window errata workaround is enabled the
# K3-safe variants of the assembly helpers are built instead of the generic
# upstream ones.  The calling conventions and exported symbols are identical,
# so the glue code does not change.
ifeq ($(CONFIG_RISCV_ERRATA_SPACEMIT_VSTORE),y)
aes_suffix := -k3
ghash_suffix := -k3
sm3_suffix := -k3
sm4_suffix := -k3
endif

obj-$(CONFIG_CRYPTO_AES_RISCV64) += aes-riscv64.o
aes-riscv64-y := aes-riscv64-glue.o aes-riscv64-zvkned$(aes_suffix).o \
		 aes-riscv64-zvkned-zvbb-zvkg$(aes_suffix).o aes-riscv64-zvkned-zvkb$(aes_suffix).o

obj-$(CONFIG_CRYPTO_GHASH_RISCV64) += ghash-riscv64.o
ghash-riscv64-y := ghash-riscv64-glue.o ghash-riscv64-zvkg$(ghash_suffix).o

obj-$(CONFIG_CRYPTO_SM3_RISCV64) += sm3-riscv64.o
sm3-riscv64-y := sm3-riscv64-glue.o sm3-riscv64-zvksh-zvkb$(sm3_suffix).o

obj-$(CONFIG_CRYPTO_SM4_RISCV64) += sm4-riscv64.o
sm4-riscv64-y := sm4-riscv64-glue.o sm4-riscv64-zvksed-zvkb$(sm4_suffix).o
