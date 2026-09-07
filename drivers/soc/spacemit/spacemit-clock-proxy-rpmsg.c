// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/byteorder/generic.h>

#include <soc/spacemit/spacemit-clock-proxy.h>
#include <uapi/linux/spacemit_clock_proxy.h>

struct spacemit_clk_rpmsg_request {
	struct work_struct work;
	struct rpmsg_device *rpdev;
	struct workqueue_struct *wq;
	void *data;
};

static void spacemit_clk_rpmsg_fill_state(struct spacemit_clk_proxy_rsp *rsp,
					const struct spacemit_clk_state *state)
{
	rsp->rate = cpu_to_le64(state->rate);
	rsp->parent_provider = cpu_to_le32(state->parent_provider);
	rsp->parent_local_id = cpu_to_le32(state->parent_local_id);
	rsp->prepare_count = cpu_to_le32(state->prepare_count);
	rsp->enable_count = cpu_to_le32(state->enable_count);
	rsp->flags = cpu_to_le32(state->flags);
}

static void spacemit_clk_rpmsg_work(struct work_struct *work)
{
	struct spacemit_clk_rpmsg_request *req = container_of(work, typeof(*req), work);
	struct spacemit_clk_proxy_msg *msg = req->data;
	struct spacemit_clk_proxy_rsp rsp = { };
	struct spacemit_clk_client client = {
		.id = le32_to_cpu(msg->client_id),
	};
	struct spacemit_clk_state state;
	u16 opcode, version;
	u32 provider, local_id;
	unsigned long actual_rate = 0;
	int ret = 0;

	rsp.version = cpu_to_le16(SPACEMIT_CLK_PROXY_VERSION);
	rsp.opcode = msg->opcode;
	rsp.seq = msg->seq;
	version = le16_to_cpu(msg->version);
	opcode = le16_to_cpu(msg->opcode);
	provider = le32_to_cpu(msg->provider);
	local_id = le32_to_cpu(msg->local_id);

	if (version != SPACEMIT_CLK_PROXY_VERSION) {
		ret = -EPROTO;
		goto send;
	}

	switch (opcode) {
	case SPACEMIT_CLK_OP_HELLO:
		break;
	case SPACEMIT_CLK_OP_GET_STATE:
		ret = spacemit_clk_get_state(provider, local_id, &state);
		if (!ret)
			spacemit_clk_rpmsg_fill_state(&rsp, &state);
		break;
	case SPACEMIT_CLK_OP_PREPARE:
		ret = spacemit_clk_prepare(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_UNPREPARE:
		ret = spacemit_clk_unprepare(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_ENABLE:
		ret = spacemit_clk_enable(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_DISABLE:
		ret = spacemit_clk_disable(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_ON:
		ret = spacemit_clk_on(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_OFF:
		ret = spacemit_clk_off(&client, provider, local_id);
		break;
	case SPACEMIT_CLK_OP_SET_RATE:
		ret = spacemit_clk_set_rate(&client, provider, local_id,
						       le64_to_cpu(msg->rate),
						       &actual_rate);
		if (!ret)
			rsp.rate = cpu_to_le64(actual_rate);
		break;
	case SPACEMIT_CLK_OP_SET_PARENT:
		ret = spacemit_clk_set_parent(&client, provider, local_id,
						 le32_to_cpu(msg->parent_provider),
						 le32_to_cpu(msg->parent_local_id));
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}

send:
	rsp.status = cpu_to_le32((u32)ret);
	if (rpmsg_send(req->rpdev->ept, &rsp, sizeof(rsp)))
		dev_warn(&req->rpdev->dev, "failed to send clock response\n");
	kfree(req->data);
	kfree(req);
}

static int spacemit_clk_rpmsg_callback(struct rpmsg_device *rpdev, void *data,
					 int len, void *priv, u32 src)
{
	struct spacemit_clk_rpmsg_request *req;
	struct workqueue_struct *wq;

	(void)priv;
	(void)src;

	if (len != sizeof(struct spacemit_clk_proxy_msg))
		return -EINVAL;

	req = kzalloc(sizeof(*req), GFP_ATOMIC);
	if (!req)
		return -ENOMEM;
	req->data = kmemdup(data, len, GFP_ATOMIC);
	if (!req->data) {
		kfree(req);
		return -ENOMEM;
	}
	req->rpdev = rpdev;
	wq = dev_get_drvdata(&rpdev->dev);
	if (!wq) {
		kfree(req->data);
		kfree(req);
		return -ENODEV;
	}
	req->wq = wq;
	INIT_WORK(&req->work, spacemit_clk_rpmsg_work);
	if (!queue_work(req->wq, &req->work)) {
		kfree(req->data);
		kfree(req);
	}
	return 0;
}

static int spacemit_clk_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct workqueue_struct *wq;

	wq = alloc_ordered_workqueue("spacemit-clock-rpmsg", 0);
	if (!wq)
		return -ENOMEM;
	dev_set_drvdata(&rpdev->dev, wq);
	/*
	 * This channel was created from the remote NS announcement, so rpmsg
	 * defaults to not announcing it back.  The remote endpoint needs our
	 * dynamically allocated local address before it can send the first RPC.
	 */
	rpdev->announce = true;
	dev_info(&rpdev->dev, "clock proxy RPMsg service ready\n");
	return 0;
}

static void spacemit_clk_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct workqueue_struct *wq = dev_get_drvdata(&rpdev->dev);

	if (wq) {
		destroy_workqueue(wq);
		dev_set_drvdata(&rpdev->dev, NULL);
	}
}

static const struct rpmsg_device_id spacemit_clk_rpmsg_id_table[] = {
	{ .name = SPACEMIT_CLK_PROXY_SERVICE },
	{ },
};
MODULE_DEVICE_TABLE(rpmsg, spacemit_clk_rpmsg_id_table);

static struct rpmsg_driver spacemit_clk_rpmsg_driver = {
	.drv.name = "spacemit-clock-proxy-rpmsg",
	.id_table = spacemit_clk_rpmsg_id_table,
	.probe = spacemit_clk_rpmsg_probe,
	.callback = spacemit_clk_rpmsg_callback,
	.remove = spacemit_clk_rpmsg_remove,
};
module_rpmsg_driver(spacemit_clk_rpmsg_driver);

MODULE_DESCRIPTION("SpacemiT clock proxy RPMsg frontend");
MODULE_LICENSE("GPL");
