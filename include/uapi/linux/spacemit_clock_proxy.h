/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_SPACEMIT_CLOCK_PROXY_H
#define _UAPI_SPACEMIT_CLOCK_PROXY_H

#include <linux/types.h>

#define SPACEMIT_CLK_PROXY_VERSION	1
#define SPACEMIT_CLK_PROXY_SERVICE	"spacemit-clock"

enum spacemit_clk_proxy_opcode {
	SPACEMIT_CLK_OP_HELLO = 0,
	SPACEMIT_CLK_OP_GET_STATE,
	SPACEMIT_CLK_OP_PREPARE,
	SPACEMIT_CLK_OP_UNPREPARE,
	SPACEMIT_CLK_OP_ENABLE,
	SPACEMIT_CLK_OP_DISABLE,
	SPACEMIT_CLK_OP_SET_RATE,
	SPACEMIT_CLK_OP_SET_PARENT,
	SPACEMIT_CLK_OP_ON,
	SPACEMIT_CLK_OP_OFF,
};

#define SPACEMIT_CLK_PROXY_FLAG_PARENT_UNKNOWN	(1U << 0)

struct spacemit_clk_proxy_msg {
	__le16 version;
	__le16 opcode;
	__le32 seq;
	__le32 client_id;
	__le32 provider;
	__le32 local_id;
	__le64 rate;
	__le32 parent_provider;
	__le32 parent_local_id;
} __attribute__((packed));

struct spacemit_clk_proxy_rsp {
	__le16 version;
	__le16 opcode;
	__le32 seq;
	__le32 status;
	__le64 rate;
	__le32 parent_provider;
	__le32 parent_local_id;
	__le32 prepare_count;
	__le32 enable_count;
	__le32 flags;
} __attribute__((packed));

#endif
