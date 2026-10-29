// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Bluetooth HCI UART driver for AIC8800 SDIO WiFi + UART BT combo chips.
 * The BSP driver sets the chip up out of band, so only H4 runs here.
 *
 * Copyright (C) 2026 SpacemiT
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/suspend.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "hci_uart.h"

/* Public interface of the AIC8800 SDIO BSP driver, which owns the chip */
#include "aic_bsp_export.h"

/* AICBT_UART_BAUD_DEFAULT, used until the BSP reports what the chip got */
#define AIC_BT_DEFAULT_BAUD	1500000

/* Reset pulse width and the settle time before the core accepts commands */
#define AIC_BT_RESET_MS		100
#define AIC_BT_STARTUP_MS	20

/* Long enough not to fight the controller's own idle timer */
#define AIC_BT_AUTOSUSPEND_MS	5000

/* Settle time after BT_WAKE before the controller listens on the UART */
#define AIC_BT_WAKE_MS		15

struct aic_h4 {
	struct sk_buff		*rx_skb;
	struct sk_buff_head	txq;
};

struct aic_bt {
	/* Must be first: hci_serdev.c casts the serdev drvdata to struct hci_uart */
	struct hci_uart		hu;
	struct device		*dev;
	struct gpio_desc	*enable_gpio;
	struct gpio_desc	*device_wake_gpio;
	int			host_wake_irq;
	/* The IRQ is armed as a wakeup source; the number above can be
	 * valid without this being set.
	 */
	bool			wakeup_armed;
	unsigned int		baudrate;
	bool			flow_control;
	bool			lpm_enable;
	bool			device_awake;
	/* BT subsystem raised in the BSP; pairs every ON with one OFF */
	bool			powered;
};

static struct aic_bt *aic_bt_from_hu(struct hci_uart *hu)
{
	return serdev_device_get_drvdata(hu->serdev);
}

static struct aic_bt *aic_bt_from_dev(struct device *dev)
{
	return serdev_device_get_drvdata(to_serdev_device(dev));
}

/* HOST_WAKE: asserted by the controller when it needs the host again */
static irqreturn_t aic_host_wake(int irq, void *data)
{
	struct aic_bt *aic = data;

	/* An edge while the controller is held in reset is not a request */
	if (!aic->powered)
		return IRQ_HANDLED;

	/* Threaded, so a synchronous resume is allowed.  Rearm the
	 * autosuspend timer or the controller is parked again right away.
	 */
	pm_runtime_get_sync(aic->dev);
	pm_runtime_mark_last_busy(aic->dev);
	pm_runtime_put_autosuspend(aic->dev);

	pm_wakeup_event(aic->dev, 0);
	pm_system_wakeup();

	return IRQ_HANDLED;
}

/* BT_WAKE: the host side of the controller's low power handshake */
static void aic_bt_device_wake(struct aic_bt *aic, bool assert)
{
	/* Without LPM on the chip side the line is not part of the protocol */
	if (!aic->device_wake_gpio || !aic->lpm_enable)
		return;

	/* Nothing to wake while the chip is held in reset */
	if (assert && !aic->powered)
		return;

	if (aic->device_awake == assert)
		return;

	gpiod_set_value_cansleep(aic->device_wake_gpio, assert);
	aic->device_awake = assert;
}

static int aic_bt_uart_config(struct aic_bt *aic)
{
	struct aicbsp_feature_t feature;
	int err;

	err = aicbsp_get_feature(&feature, NULL);
	if (err)
		return err;

	/* MB port means the chip runs BT over the micro bridge, not UART */
	if (feature.btport != AICBSP_BT_PORT_UART) {
		dev_err(aic->dev, "chip BT port is %u, not UART, cannot attach\n",
			feature.btport);
		return -ENODEV;
	}

	if (feature.bt_baudrate)
		aic->baudrate = feature.bt_baudrate;
	aic->flow_control = feature.bt_flow_control;
	aic->lpm_enable = feature.bt_lpm_enable;

	/* LPM is a two-way handshake, and the chip side is a firmware
	 * setting we cannot turn off from here.  Without BT_WAKE the
	 * controller would be left in low power with no way back.
	 */
	if (aic->lpm_enable && !aic->device_wake_gpio) {
		dev_err(aic->dev,
			"chip LPM is on but there is no device-wake gpio\n");
		return -EINVAL;
	}

	/* Without a host wake line the controller could not ask to be
	 * resumed, so hold runtime PM active and keep BT_WAKE asserted
	 * instead of releasing it on the first autosuspend.
	 */
	if (aic->lpm_enable && !aic->wakeup_armed) {
		dev_warn(aic->dev,
			 "no usable host wake line, keeping BT_WAKE asserted\n");
		pm_runtime_forbid(aic->dev);
	}

	dev_info(aic->dev, "chip BT port %u, %u baud, flow control %s, lpm %s\n",
		 feature.btport, aic->baudrate,
		 aic->flow_control ? "on" : "off",
		 aic->lpm_enable ? "on" : "off");

	return 0;
}

static int aic_bt_power_on(struct aic_bt *aic)
{
	int ret;

	/* The core needs a reset pulse to start up */
	gpiod_set_value_cansleep(aic->enable_gpio, 0);
	msleep(AIC_BT_RESET_MS);
	gpiod_set_value_cansleep(aic->enable_gpio, 1);
	msleep(AIC_BT_STARTUP_MS);

	/* The BSP tracks chip users in a bitmap, so WiFi is not disturbed */
	ret = aicbsp_set_subsys(AIC_BLUETOOTH, AIC_PWR_ON);
	if (ret < 0) {
		dev_err(aic->dev, "failed to power on the BT subsystem\n");
		gpiod_set_value_cansleep(aic->enable_gpio, 0);
		return -EIO;
	}

	aic->powered = true;

	return 0;
}

/* Safe to call when already off */
static void aic_bt_power_off(struct aic_bt *aic)
{
	aic_bt_device_wake(aic, false);

	if (!aic->powered)
		return;

	/* Drop the BT bit; the chip only goes down once nobody wants it.
	 * Keep powered if the BSP refused, it still holds the bit.
	 */
	if (aicbsp_set_subsys(AIC_BLUETOOTH, AIC_PWR_OFF) < 0) {
		dev_warn(aic->dev, "failed to power off the BT subsystem\n");
		return;
	}

	aic->powered = false;

	/* BT's own reset line, not shared with WiFi */
	gpiod_set_value_cansleep(aic->enable_gpio, 0);
}

static int aic_open(struct hci_uart *hu)
{
	struct aic_h4 *h4;

	BT_DBG("hu %p", hu);

	h4 = kzalloc(sizeof(*h4), GFP_KERNEL);
	if (!h4)
		return -ENOMEM;

	skb_queue_head_init(&h4->txq);
	hu->priv = h4;

	return 0;
}

/* Close protocol: driver teardown or a failed registration, never BT off */
static int aic_close(struct hci_uart *hu)
{
	struct aic_h4 *h4 = hu->priv;

	BT_DBG("hu %p", hu);

	skb_queue_purge(&h4->txq);
	kfree_skb(h4->rx_skb);

	hu->priv = NULL;
	kfree(h4);

	return 0;
}

static int aic_flush(struct hci_uart *hu)
{
	struct aic_h4 *h4 = hu->priv;

	BT_DBG("hu %p", hu);

	skb_queue_purge(&h4->txq);

	return 0;
}

static int aic_enqueue(struct hci_uart *hu, struct sk_buff *skb)
{
	struct aic_h4 *h4 = hu->priv;

	BT_DBG("hu %p skb %p", hu, skb);

	/* The frame is only queued here; aic_dequeue() takes the runtime PM
	 * reference, because that is where the controller has to be awake.
	 */
	memcpy(skb_push(skb, 1), &hci_skb_pkt_type(skb), 1);
	skb_queue_tail(&h4->txq, skb);

	return 0;
}

static struct sk_buff *aic_dequeue(struct hci_uart *hu)
{
	struct aic_bt *aic = aic_bt_from_hu(hu);
	struct aic_h4 *h4 = hu->priv;
	struct sk_buff *skb;

	/* Synchronous: the controller must be awake before the first byte
	 * reaches the UART.  Cannot fail, runtime_resume() only drives a
	 * GPIO.
	 */
	pm_runtime_get_sync(aic->dev);

	skb = skb_dequeue(&h4->txq);

	pm_runtime_mark_last_busy(aic->dev);
	pm_runtime_put_autosuspend(aic->dev);

	return skb;
}

static const struct h4_recv_pkt aic_recv_pkts[] = {
	{ H4_RECV_ACL,   .recv = hci_recv_frame },
	{ H4_RECV_SCO,   .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = hci_recv_frame },
	{ H4_RECV_ISO,   .recv = hci_recv_frame },
};

static int aic_recv(struct hci_uart *hu, const void *data, int count)
{
	struct aic_bt *aic = aic_bt_from_hu(hu);
	struct aic_h4 *h4 = hu->priv;

	if (!test_bit(HCI_UART_REGISTERED, &hu->flags))
		return -EUNATCH;

	h4->rx_skb = h4_recv_buf(hu, h4->rx_skb, data, count,
				 aic_recv_pkts, ARRAY_SIZE(aic_recv_pkts));
	if (IS_ERR(h4->rx_skb)) {
		int err = PTR_ERR(h4->rx_skb);

		bt_dev_err(hu->hdev, "Frame reassembly failed (%d)", err);
		h4->rx_skb = NULL;
		return err;
	}

	/* Downlink-only traffic raises no further host-wake edge */
	pm_runtime_mark_last_busy(aic->dev);

	return count;
}

static int aic_setup(struct hci_uart *hu)
{
	struct aic_bt *aic = aic_bt_from_hu(hu);
	struct hci_dev *hdev = hu->hdev;
	struct hci_cp_write_ssp_mode ssp;
	unsigned int baudrate;
	int err;

	/* hci_init2() sends commands back to back, hold a reference so runtime
	 * PM does not park the controller in the middle of the sequence.
	 */
	pm_runtime_get_sync(aic->dev);

	/* No flow control while the lines settle, it is enabled below */
	serdev_device_set_flow_control(hu->serdev, false);

	/* Start from a clean BT core; the chip itself only powers down if no
	 * other subsystem holds it in the BSP bitmap.
	 */
	aic_bt_power_off(aic);

	err = aic_bt_power_on(aic);
	if (err)
		goto out_rpm;

	err = aic_bt_uart_config(aic);
	if (err) {
		bt_dev_err(hdev, "no usable BT UART configuration from the BSP (%d)",
			   err);
		goto err_power_off;
	}

	/* The controller rate is fixed by the BSP, so a host rate that does
	 * not match it cannot work and would only surface as a timeout.
	 */
	baudrate = serdev_device_set_baudrate(hu->serdev, aic->baudrate);
	if (baudrate != aic->baudrate) {
		bt_dev_err(hdev, "UART is at %u baud, chip is at %u baud",
			   baudrate, aic->baudrate);
		err = -EINVAL;
		goto err_power_off;
	}

	aic_bt_device_wake(aic, true);

	usleep_range(10000, 20000);
	serdev_device_set_flow_control(hu->serdev, aic->flow_control);

	bt_dev_info(hdev, "AIC: H4 at %u baud, flow control %s",
		    aic->baudrate, aic->flow_control ? "on" : "off");

	/* hci_init2() sends Write_EIR while HCI_SSP_ENABLED is clear and this
	 * controller does not answer it then, so enable SSP first.
	 */
	ssp.mode = 0x01;
	err = __hci_cmd_sync_status(hdev, HCI_OP_WRITE_SSP_MODE, sizeof(ssp),
				    &ssp, HCI_INIT_TIMEOUT);

	/* Negative is a transport failure, positive the controller's HCI
	 * status.  A refusal is fatal: the Simple Pairing bit is still
	 * advertised, so the Write_EIR that follows would stall.
	 */
	if (err < 0)
		goto err_power_off;

	if (err > 0) {
		bt_dev_err(hdev,
			   "controller rejected Write SSP Mode (status 0x%2.2x)",
			   err);
		err = -EIO;
		goto err_power_off;
	}

out_rpm:
	pm_runtime_mark_last_busy(aic->dev);
	pm_runtime_put_autosuspend(aic->dev);

	return err;

err_power_off:
	aic_bt_power_off(aic);
	goto out_rpm;
}

static const struct hci_uart_proto aic_proto = {
	/* Not registered as a proto: id 0 is taken by H4 inside hci_uart */
	.id		= HCI_UART_H4,
	.name		= "AIC",
	.open		= aic_open,
	.close		= aic_close,
	.flush		= aic_flush,
	.setup		= aic_setup,
	.recv		= aic_recv,
	.enqueue	= aic_enqueue,
	.dequeue	= aic_dequeue,
};

static int aic_serdev_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct aic_bt *aic;
	int err;

	aic = devm_kzalloc(dev, sizeof(*aic), GFP_KERNEL);
	if (!aic)
		return -ENOMEM;

	aic->dev = dev;
	aic->hu.serdev = serdev;
	aic->baudrate = AIC_BT_DEFAULT_BAUD;
	aic->flow_control = true;
	serdev_device_set_drvdata(serdev, aic);

	aic->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(aic->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(aic->enable_gpio),
				     "failed to get enable gpio\n");

	/* Start inactive so the cached state matches the line */
	aic->device_wake_gpio = devm_gpiod_get_optional(dev, "device-wake",
							GPIOD_OUT_LOW);
	if (IS_ERR(aic->device_wake_gpio))
		return dev_err_probe(dev, PTR_ERR(aic->device_wake_gpio),
				     "failed to get device-wake gpio\n");

	/* Single interrupt, taken by index so a DT without interrupt-names
	 * works.  Only -EPROBE_DEFER is worth a retry.
	 */
	aic->host_wake_irq = of_irq_get(dev->of_node, 0);
	if (aic->host_wake_irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (aic->host_wake_irq < 0)
		aic->host_wake_irq = 0;

	if (aic->host_wake_irq > 0) {
		/* A failure here only costs the wakeup capability. */
		err = devm_request_threaded_irq(dev, aic->host_wake_irq, NULL,
						aic_host_wake, IRQF_ONESHOT,
						"bt_host_wake", aic);
		if (err) {
			dev_warn(dev, "failed to set up host wakeup (%d)\n", err);
			aic->host_wake_irq = 0;
		} else {
			err = device_init_wakeup(dev, true);
			if (!err)
				err = dev_pm_set_wake_irq(dev, aic->host_wake_irq);
			if (err) {
				/* The IRQ stays requested; keep its number so
				 * teardown still disables it.
				 */
				dev_warn(dev, "failed to arm host wakeup (%d)\n", err);
				device_init_wakeup(dev, false);
			} else {
				aic->wakeup_armed = true;
			}
		}
	}

	/* Runtime PM drives the BT_WAKE handshake, and the timer must outlast
	 * the controller's own idle timeout.
	 */
	pm_runtime_set_autosuspend_delay(dev, AIC_BT_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	/* Nothing is powered here; aic_setup() powers the chip on first open */
	err = hci_uart_register_device(&aic->hu, &aic_proto);
	if (err) {
		if (err != -EPROBE_DEFER)
			dev_err(dev, "failed to register the HCI device (%d)\n",
				err);
		goto err_pm;
	}

	dev_info(dev, "AIC8800 Bluetooth over H4/serdev\n");

	return 0;

err_pm:
	if (aic->host_wake_irq > 0)
		disable_irq(aic->host_wake_irq);

	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);

	if (aic->wakeup_armed) {
		dev_pm_clear_wake_irq(dev);
		device_init_wakeup(dev, false);
	}

	return err;
}

static void aic_serdev_remove(struct serdev_device *serdev)
{
	struct aic_bt *aic = serdev_device_get_drvdata(serdev);

	/* The handler drives runtime PM, so it has to be gone before the
	 * runtime PM state is torn down.  devm frees the IRQ later.
	 */
	if (aic->host_wake_irq > 0)
		disable_irq(aic->host_wake_irq);

	/* Unregistering runs aic_close(), so the port is closed first */
	hci_uart_unregister_device(&aic->hu);

	/* Quiesce runtime PM before the final power-off */
	pm_runtime_disable(aic->dev);
	pm_runtime_set_suspended(aic->dev);

	aic_bt_power_off(aic);

	if (aic->wakeup_armed) {
		dev_pm_clear_wake_irq(aic->dev);
		device_init_wakeup(aic->dev, false);
	}
}

#ifdef CONFIG_PM
static int aic_serdev_runtime_suspend(struct device *dev)
{
	aic_bt_device_wake(aic_bt_from_dev(dev), false);

	return 0;
}

static int aic_serdev_runtime_resume(struct device *dev)
{
	aic_bt_device_wake(aic_bt_from_dev(dev), true);
	msleep(AIC_BT_WAKE_MS);

	return 0;
}
#endif

static const struct dev_pm_ops aic_serdev_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(aic_serdev_runtime_suspend, aic_serdev_runtime_resume,
			   NULL)
};

static const struct of_device_id aic_bluetooth_of_match[] = {
	{ .compatible = "aicsemi,aic8800-bt" },
	{ }
};
MODULE_DEVICE_TABLE(of, aic_bluetooth_of_match);

static struct serdev_device_driver aic_serdev_driver = {
	.probe	= aic_serdev_probe,
	.remove	= aic_serdev_remove,
	.driver	= {
		.name		= "hci_aic",
		.of_match_table	= aic_bluetooth_of_match,
		.pm		= pm_ptr(&aic_serdev_pm_ops),
	},
};
module_serdev_device_driver(aic_serdev_driver);

MODULE_DESCRIPTION("AIC8800 Bluetooth HCI UART driver");
MODULE_LICENSE("GPL");
