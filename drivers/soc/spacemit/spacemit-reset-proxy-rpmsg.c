// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/byteorder/generic.h>

#include <soc/spacemit/spacemit-reset-proxy.h>
#include <uapi/linux/spacemit_reset_proxy.h>

struct spacemit_reset_rpmsg_request {
	struct work_struct work;
	struct rpmsg_device *rpdev;
	struct workqueue_struct *wq;
	void *data;
};

static void spacemit_reset_rpmsg_work(struct work_struct *work)
{
	struct spacemit_reset_rpmsg_request *req =
		container_of(work, typeof(*req), work);
	struct spacemit_reset_proxy_msg *msg = req->data;
	struct spacemit_reset_proxy_rsp rsp = { };
	struct spacemit_reset_client client = {
		.id = le32_to_cpu(msg->client_id),
	};
	struct spacemit_reset_state state = { };
	u16 opcode, version;
	u32 provider, local_id;
	int ret = 0;

	rsp.version = cpu_to_le16(SPACEMIT_RESET_PROXY_VERSION);
	rsp.opcode = msg->opcode;
	rsp.seq = msg->seq;
	version = le16_to_cpu(msg->version);
	opcode = le16_to_cpu(msg->opcode);
	provider = le32_to_cpu(msg->provider);
	local_id = le32_to_cpu(msg->local_id);

	if (version != SPACEMIT_RESET_PROXY_VERSION) {
		ret = -EPROTO;
		goto send;
	}

	switch (opcode) {
	case SPACEMIT_RESET_OP_HELLO:
		break;
	case SPACEMIT_RESET_OP_GET_STATE:
		ret = spacemit_reset_get_state(provider, local_id, &state);
		break;
	case SPACEMIT_RESET_OP_ASSERT:
		ret = spacemit_reset_assert(&client, provider, local_id);
		break;
	case SPACEMIT_RESET_OP_DEASSERT:
		ret = spacemit_reset_deassert(&client, provider, local_id);
		break;
	case SPACEMIT_RESET_OP_RESET:
		ret = spacemit_reset_reset(&client, provider, local_id);
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}

	if (!ret && opcode != SPACEMIT_RESET_OP_HELLO &&
	    opcode != SPACEMIT_RESET_OP_GET_STATE) {
		/* State is diagnostic; never turn a successful operation into an error. */
		if (spacemit_reset_get_state(provider, local_id, &state)) {
			state.state = SPACEMIT_RESET_STATE_UNKNOWN;
			state.flags = SPACEMIT_RESET_PROXY_FLAG_STATE_UNAVAILABLE;
		}
	}
send:
	rsp.status = cpu_to_le32((u32)ret);
	rsp.state = cpu_to_le32(state.state);
	rsp.flags = cpu_to_le32(state.flags);
	if (rpmsg_send(req->rpdev->ept, &rsp, sizeof(rsp)))
		dev_warn(&req->rpdev->dev, "failed to send reset response\n");
	kfree(req->data);
	kfree(req);
}

static int spacemit_reset_rpmsg_callback(struct rpmsg_device *rpdev, void *data,
						 int len, void *priv, u32 src)
{
	struct spacemit_reset_rpmsg_request *req;
	struct workqueue_struct *wq;

	(void)priv;
	(void)src;
	if (len != sizeof(struct spacemit_reset_proxy_msg))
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
	INIT_WORK(&req->work, spacemit_reset_rpmsg_work);
	if (!queue_work(req->wq, &req->work)) {
		kfree(req->data);
		kfree(req);
	}
	return 0;
}

static int spacemit_reset_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct workqueue_struct *wq;

	wq = alloc_ordered_workqueue("spacemit-reset-rpmsg", 0);
	if (!wq)
		return -ENOMEM;
	dev_set_drvdata(&rpdev->dev, wq);
	rpdev->announce = true;
	dev_info(&rpdev->dev, "reset proxy RPMsg service ready\n");
	return 0;
}

static void spacemit_reset_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct workqueue_struct *wq = dev_get_drvdata(&rpdev->dev);

	if (wq) {
		destroy_workqueue(wq);
		dev_set_drvdata(&rpdev->dev, NULL);
	}
}

static const struct rpmsg_device_id spacemit_reset_rpmsg_id_table[] = {
	{ .name = SPACEMIT_RESET_PROXY_SERVICE },
	{ },
};
MODULE_DEVICE_TABLE(rpmsg, spacemit_reset_rpmsg_id_table);

static struct rpmsg_driver spacemit_reset_rpmsg_driver = {
	.drv.name = "spacemit-reset-proxy-rpmsg",
	.id_table = spacemit_reset_rpmsg_id_table,
	.probe = spacemit_reset_rpmsg_probe,
	.callback = spacemit_reset_rpmsg_callback,
	.remove = spacemit_reset_rpmsg_remove,
};
module_rpmsg_driver(spacemit_reset_rpmsg_driver);

MODULE_DESCRIPTION("SpacemiT reset proxy RPMsg frontend");
MODULE_LICENSE("GPL");
