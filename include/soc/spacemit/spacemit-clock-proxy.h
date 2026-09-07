/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_SPACEMIT_CLOCK_PROXY_H__
#define __SOC_SPACEMIT_CLOCK_PROXY_H__

#include <linux/bitops.h>
#include <linux/types.h>

#define SPACEMIT_CLK_ID_INVALID	((u32)~0U)
#define SPACEMIT_CLK_STATE_PARENT_UNKNOWN	BIT(0)

struct spacemit_clk_client {
	u32 id;
};

struct spacemit_clk_state {
	u64 rate;
	u32 parent_provider;
	u32 parent_local_id;
	u32 prepare_count;
	u32 enable_count;
	u32 flags;
};

int spacemit_clk_prepare(struct spacemit_clk_client *client,
				u32 provider, u32 local_id);
int spacemit_clk_unprepare(struct spacemit_clk_client *client,
				  u32 provider, u32 local_id);
int spacemit_clk_enable(struct spacemit_clk_client *client,
				   u32 provider, u32 local_id);
int spacemit_clk_disable(struct spacemit_clk_client *client,
				    u32 provider, u32 local_id);
int spacemit_clk_on(struct spacemit_clk_client *client,
			       u32 provider, u32 local_id);
int spacemit_clk_off(struct spacemit_clk_client *client,
				 u32 provider, u32 local_id);
int spacemit_clk_set_rate(struct spacemit_clk_client *client,
				     u32 provider, u32 local_id,
				     unsigned long rate,
				     unsigned long *actual_rate);
int spacemit_clk_set_parent(struct spacemit_clk_client *client,
				       u32 provider, u32 local_id,
				       u32 parent_provider, u32 parent_local_id);
int spacemit_clk_get_state(u32 provider, u32 local_id,
				      struct spacemit_clk_state *state);

#endif
