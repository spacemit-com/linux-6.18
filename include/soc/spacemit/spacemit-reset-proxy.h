/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_SPACEMIT_RESET_PROXY_H__
#define __SOC_SPACEMIT_RESET_PROXY_H__

#include <linux/types.h>

#define SPACEMIT_RESET_ID_INVALID		((u32)~0U)
#define SPACEMIT_RESET_STATE_UNKNOWN		0
#define SPACEMIT_RESET_STATE_ASSERTED		1
#define SPACEMIT_RESET_STATE_DEASSERTED		2
#define SPACEMIT_RESET_STATE_UNAVAILABLE	(1U << 0)

struct spacemit_reset_client {
	u32 id;
};

struct spacemit_reset_state {
	u32 state;
	u32 flags;
};

int spacemit_reset_assert(struct spacemit_reset_client *client,
				  u32 provider, u32 local_id);
int spacemit_reset_deassert(struct spacemit_reset_client *client,
				    u32 provider, u32 local_id);
int spacemit_reset_reset(struct spacemit_reset_client *client,
				  u32 provider, u32 local_id);
int spacemit_reset_get_state(u32 provider, u32 local_id,
				     struct spacemit_reset_state *state);

#endif
