/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_SPACEMIT_RESET_PROXY_H
#define _UAPI_SPACEMIT_RESET_PROXY_H

#include <linux/types.h>

#define SPACEMIT_RESET_PROXY_VERSION	1
#define SPACEMIT_RESET_PROXY_SERVICE	"spacemit-reset"

enum spacemit_reset_proxy_opcode {
	SPACEMIT_RESET_OP_HELLO = 0,
	SPACEMIT_RESET_OP_GET_STATE,
	SPACEMIT_RESET_OP_ASSERT,
	SPACEMIT_RESET_OP_DEASSERT,
	SPACEMIT_RESET_OP_RESET,
};

#define SPACEMIT_RESET_PROXY_FLAG_STATE_UNAVAILABLE	(1U << 0)

struct spacemit_reset_proxy_msg {
	__le16 version;
	__le16 opcode;
	__le32 seq;
	__le32 client_id;
	__le32 provider;
	__le32 local_id;
} __attribute__((packed));

struct spacemit_reset_proxy_rsp {
	__le16 version;
	__le16 opcode;
	__le32 seq;
	__le32 status;
	__le32 state;
	__le32 flags;
} __attribute__((packed));

#endif
