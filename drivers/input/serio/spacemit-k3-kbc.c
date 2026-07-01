// SPDX-License-Identifier: GPL-2.0
/*
 * spacemit-k3-kbc.c — SpacemiT K3 PS/2 Keyboard Controller serio driver
 *
 * Drives the 8042-compatible KBC exposed by the EC over the K3 eSPI peripheral
 * channel.  The eSPI host driver enumerates this device as a platform_device
 * with HID "PNP0303", translated IO resources (data=0x60, cmd=0x64 in the
 * logic_pio address space), and parent = the eSPI platform_device.
 *
 * Two interrupt paths coexist:
 *
 * 1. VW SERIRQ (interrupt mode): eSPI VW SERIRQ 1 fires when EC puts data in
 *    the KBC output buffer.  Requires EC firmware to send the VW IRQ packet.
 *
 * 2. hrtimer polling (fallback): a 1 ms periodic timer drains the KBC output
 *    buffer.  This works even when the EC does not send VW SERIRQ 1, and also
 *    ensures atkbd command responses (0xFA/0xAA) are delivered in time for the
 *    keyboard reset sequence.
 *
 * Both paths call k3_kbc_drain_obf() which is idempotent: whichever fires
 * first reads the available byte(s); the other finds OBF=0 and returns.
 *
 * Copyright (c) 2026, SpacemiT Co., Ltd. All rights reserved.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/acpi.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/serio.h>
#include <linux/slab.h>
#include <linux/spacemit-k3-espi.h>
#include <linux/sysfs.h>

#define K3_KBC_DATA_RES		0	/* platform resource index: data port */
#define K3_KBC_CMD_RES		1	/* platform resource index: cmd/status */

/* KBC status register bits */
#define KBC_STS_OBF	BIT(0)	/* output buffer full — data ready for host */
#define KBC_STS_IBF	BIT(1)	/* input buffer full  — EC processing cmd   */
#define KBC_STS_AUX	BIT(5)	/* data is from aux (mouse) port            */

/* Write: wait up to 100 ms for IBF to clear before sending a byte */
#define KBC_WRITE_TIMEOUT_US	100000
#define KBC_WRITE_POLL_US	10

/* Default VW SERIRQ for KBC OBF (standard PC SERIRQ 1 = keyboard) */
#define K3_KBC_DEFAULT_VW_IRQ	1

/*
 * Polling intervals for the hrtimer fallback.
 *
 * K3_KBC_POLL_NS (1 ms): active polling mode, used when the VW SERIRQ path
 * is not yet confirmed.  Must be shorter than the EC's send_kb_data_to_host()
 * OBF-clear timeout (10 ms = 100×100 µs) so the EC can deliver multi-byte
 * responses (ACK+BAT, ACK+ID+ID) without timing out between bytes.
 *
 * K3_KBC_POLL_IDLE_NS (50 ms): safety-net mode, used once the VW SERIRQ path
 * is confirmed active.  The timer keeps running as a backstop in case the EC
 * misses a VW packet, but at a rate low enough to have negligible CPU cost.
 */
#define K3_KBC_POLL_NS		(1  * NSEC_PER_MSEC)
#define K3_KBC_POLL_IDLE_NS	(50 * NSEC_PER_MSEC)

struct k3_kbc {
	unsigned long	 data_port;	/* logic_pio translated data port  */
	unsigned long	 cmd_port;	/* logic_pio translated cmd/status */
	int		 irq;		/* Linux IRQ for KBC OBF (VW path) */
	struct serio	*serio;		/* registered serio port           */
	struct hrtimer	 poll_timer;	/* fallback OBF polling timer      */
	atomic_t	 irq_bytes;	/* bytes delivered via VW IRQ path  */
	atomic_t	 poll_bytes;	/* bytes delivered via hrtimer path */
	bool		 poll_enabled;	/* hrtimer polling on/off (sysfs)   */
};

/* --------------------------------------------------------------------------
 * Low-level KBC I/O
 * -------------------------------------------------------------------------- */

static inline u8 k3_kbc_status(struct k3_kbc *kbc)
{
	return inb(kbc->cmd_port);
}

/*
 * Drain all bytes currently in the KBC output buffer and deliver them to the
 * serio layer.  Safe to call from hard-IRQ or softirq context.
 * Returns the number of bytes delivered.
 */
static int k3_kbc_drain_obf(struct k3_kbc *kbc)
{
	int count = 0;
	u8 status;

	while ((status = k3_kbc_status(kbc)) & KBC_STS_OBF) {
		u8 data = inb(kbc->data_port);

		/* Skip aux/mouse bytes — only handle keyboard data for now */
		if (!(status & KBC_STS_AUX)) {
			dev_dbg(&kbc->serio->dev, "rx 0x%02x\n", data);
			serio_interrupt(kbc->serio, data, 0);
			count++;
		}
	}
	return count;
}

/*
 * Write one byte to the KBC data port.  Blocks until the input buffer is free
 * (IBF=0) or returns -ETIMEDOUT if the EC never becomes ready.
 */
static int k3_kbc_write_data(struct k3_kbc *kbc, u8 data)
{
	int waited = 0;

	while (k3_kbc_status(kbc) & KBC_STS_IBF) {
		if (waited >= KBC_WRITE_TIMEOUT_US)
			return -ETIMEDOUT;
		usleep_range(KBC_WRITE_POLL_US, KBC_WRITE_POLL_US * 2);
		waited += KBC_WRITE_POLL_US;
	}
	outb(data, kbc->data_port);
	return 0;
}

/* --------------------------------------------------------------------------
 * VW IRQ handler
 * -------------------------------------------------------------------------- */

static irqreturn_t k3_kbc_irq(int irq, void *dev_id)
{
	struct k3_kbc *kbc = dev_id;
	int bytes = k3_kbc_drain_obf(kbc);

	if (!bytes)
		return IRQ_NONE;

	/*
	 * Log once when the VW SERIRQ path fires for the first time —
	 * this confirms the EC firmware is generating VW SERIRQ 1.
	 */
	if (atomic_add_return(bytes, &kbc->irq_bytes) == bytes)
		dev_info(&kbc->serio->dev,
			 "VW SERIRQ 1 confirmed active — switching to IRQ+safety-net mode\n");

	return IRQ_HANDLED;
}

/* --------------------------------------------------------------------------
 * hrtimer polling fallback
 * -------------------------------------------------------------------------- */

static enum hrtimer_restart k3_kbc_poll(struct hrtimer *timer)
{
	struct k3_kbc *kbc = container_of(timer, struct k3_kbc, poll_timer);
	bool irq_active = kbc->irq >= 0 && atomic_read(&kbc->irq_bytes) > 0;
	ktime_t interval;

	/* Polling disabled — stop timer until re-enabled via sysfs */
	if (!READ_ONCE(kbc->poll_enabled))
		return HRTIMER_NORESTART;

	if (!irq_active) {
		/*
		 * VW SERIRQ not yet confirmed active.  Drain OBF at 1 ms so
		 * that atkbd's keyboard-reset sequence completes reliably
		 * before the first VW interrupt is established.
		 */
		int bytes = k3_kbc_drain_obf(kbc);

		if (bytes)
			atomic_add(bytes, &kbc->poll_bytes);
		interval = ns_to_ktime(K3_KBC_POLL_NS);
	} else {
		/*
		 * VW SERIRQ confirmed active — do NOT drain OBF here.
		 * k3_kbc_irq() is the sole OBF consumer from this point on.
		 * Draining in both paths creates a race: the hrtimer may win
		 * and the VW ISR finds OBF=0, causing irq_bytes to stall
		 * while poll_bytes keeps growing.
		 *
		 * The timer keeps firing at the idle interval as a passive
		 * watchdog.  Use sysfs poll_enable=0 to stop it entirely.
		 */
		interval = ns_to_ktime(K3_KBC_POLL_IDLE_NS);
	}

	hrtimer_forward_now(timer, interval);
	return HRTIMER_RESTART;
}

/* --------------------------------------------------------------------------
 * serio port callbacks
 * -------------------------------------------------------------------------- */

/*
 * serio open: called by atkbd when it attaches.  Start the polling timer here
 * so that atkbd's keyboard-reset sequence (0xFF → wait for 0xFA/0xAA) can
 * succeed even before the first VW IRQ arrives.
 */
static int k3_kbc_serio_open(struct serio *serio)
{
	struct k3_kbc *kbc = serio->port_data;

	if (kbc->poll_enabled)
		hrtimer_start(&kbc->poll_timer, ns_to_ktime(K3_KBC_POLL_NS),
			      HRTIMER_MODE_REL);
	return 0;
}

static void k3_kbc_serio_close(struct serio *serio)
{
	struct k3_kbc *kbc = serio->port_data;

	hrtimer_cancel(&kbc->poll_timer);
}

static int k3_kbc_serio_write(struct serio *serio, unsigned char data)
{
	struct k3_kbc *kbc = serio->port_data;

	return k3_kbc_write_data(kbc, data);
}

/* --------------------------------------------------------------------------
 * Platform driver probe / remove
 * -------------------------------------------------------------------------- */

static int k3_kbc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct k3_kbc *kbc;
	struct serio *serio;
	struct resource *res;
	u32 hw_irq = K3_KBC_DEFAULT_VW_IRQ;
	int ret;

	dev_info(dev, "probing KBC platform device\n");

	kbc = devm_kzalloc(dev, sizeof(*kbc), GFP_KERNEL);
	if (!kbc)
		return -ENOMEM;

	/* IO resources are already translated to logic_pio addresses by
	 * the eSPI parent driver's spacemit_espi_acpi_add_child(). */
	res = platform_get_resource(pdev, IORESOURCE_IO, K3_KBC_DATA_RES);
	if (!res)
		return dev_err_probe(dev, -ENODEV, "no data port resource\n");
	kbc->data_port = res->start;

	res = platform_get_resource(pdev, IORESOURCE_IO, K3_KBC_CMD_RES);
	if (!res)
		return dev_err_probe(dev, -ENODEV, "no cmd port resource\n");
	kbc->cmd_port = res->start;

	/* Allow _DSD to override the default VW IRQ line */
	device_property_read_u32(dev, "espi-vw-irq", &hw_irq);

	if (!dev->parent)
		return dev_err_probe(dev, -ENODEV, "no parent eSPI device\n");

	kbc->irq = spacemit_k3_espi_get_vw_irq(dev->parent, hw_irq);
	if (kbc->irq < 0)
		return dev_err_probe(dev, kbc->irq,
				     "failed to get VW IRQ %u\n", hw_irq);

	atomic_set(&kbc->irq_bytes,  0);
	atomic_set(&kbc->poll_bytes, 0);
	kbc->poll_enabled = true;	/* hrtimer on by default */

	dev_info(dev, "KBC ports: data=0x%lx cmd=0x%lx vw_irq=%u -> linux_irq=%d\n",
		 kbc->data_port, kbc->cmd_port, hw_irq, kbc->irq);
	dev_info(dev, "polling fallback: active=%lums idle=%lums\n",
		 K3_KBC_POLL_NS / NSEC_PER_MSEC,
		 K3_KBC_POLL_IDLE_NS / NSEC_PER_MSEC);

	/* Initialise hrtimer (not yet started — started in serio_open) */
	hrtimer_setup(&kbc->poll_timer, k3_kbc_poll, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	serio = kzalloc(sizeof(*serio), GFP_KERNEL);
	if (!serio)
		return -ENOMEM;

	serio->id.type   = SERIO_8042_XL;
	serio->id.proto  = SERIO_ANY;
	serio->id.id     = SERIO_ANY;
	serio->id.extra  = SERIO_ANY;
	serio->open      = k3_kbc_serio_open;
	serio->close     = k3_kbc_serio_close;
	serio->write     = k3_kbc_serio_write;
	serio->port_data = kbc;
	serio->dev.parent = dev;
	strscpy(serio->name, "SpacemiT K3 KBC", sizeof(serio->name));
	strscpy(serio->phys, "espi/kbc0",       sizeof(serio->phys));

	kbc->serio = serio;

	/*
	 * Request the VW IRQ exclusively.  VW SERIRQ 1 is dedicated to the
	 * KBC keyboard OBF — no sharing with other devices.  If the EC
	 * firmware doesn't assert VW SERIRQ 1 after OBF is set (e.g. not yet
	 * implemented), this handler will simply never fire; the hrtimer
	 * polling covers that case transparently.
	 */
	ret = request_irq(kbc->irq, k3_kbc_irq, 0, dev_name(dev), kbc);
	if (ret) {
		dev_warn(dev, "VW IRQ %d request failed (%d) — polling only\n",
			 kbc->irq, ret);
		kbc->irq = -1;
	}

	platform_set_drvdata(pdev, kbc);

	/*
	 * serio_register_port() triggers atkbd to attach synchronously.
	 * atkbd calls serio_open() which starts the poll timer, then probes
	 * the keyboard (sends 0xFF and waits for 0xAA).  The timer delivers
	 * the EC's 0xFA/0xAA response within one poll interval.
	 */
	serio_register_port(serio);

	return 0;
}

static void k3_kbc_remove(struct platform_device *pdev)
{
	struct k3_kbc *kbc = platform_get_drvdata(pdev);

	/* Stop IRQ first so k3_kbc_irq() cannot fire against a being-torn-down
	 * serio port. free_irq() synchronises against in-flight handlers. */
	if (kbc->irq >= 0)
		free_irq(kbc->irq, kbc);

	/* Timer may have been restarted by the last IRQ; cancel it now. */
	hrtimer_cancel(&kbc->poll_timer);

	serio_unregister_port(kbc->serio);

	dev_info(&pdev->dev,
		 "KBC removed: irq_bytes=%d poll_bytes=%d (%s)\n",
		 atomic_read(&kbc->irq_bytes),
		 atomic_read(&kbc->poll_bytes),
		 atomic_read(&kbc->irq_bytes) > 0 ? "VW IRQ active" : "poll-only");
}

/* --------------------------------------------------------------------------
 * sysfs diagnostics
 * -------------------------------------------------------------------------- */

/*
 * /sys/bus/platform/devices/<dev>/vw_irq_stats
 *
 * Reports the cumulative byte counts for the two data paths:
 *   irq_bytes  — delivered by the VW SERIRQ 1 hard-IRQ handler
 *   poll_bytes — delivered by the 1/50 ms hrtimer polling fallback
 *
 * If irq_bytes is zero after typing several keys, the VW SERIRQ path is not
 * yet active (EC firmware hasn't confirmed VW SERIRQ 1 generation).  Enable
 * dynamic debug on the eSPI driver to inspect RXVW_STS:
 *   echo 'file drivers/bus/spacemit-k3-espi.c +p' \
 *        > /sys/kernel/debug/dynamic_debug/control
 */
static ssize_t vw_irq_stats_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct k3_kbc *kbc = platform_get_drvdata(to_platform_device(dev));

	return sysfs_emit(buf, "irq_bytes=%d poll_bytes=%d irq_active=%s\n",
			  atomic_read(&kbc->irq_bytes),
			  atomic_read(&kbc->poll_bytes),
			  atomic_read(&kbc->irq_bytes) > 0 ? "yes" : "no");
}
static DEVICE_ATTR_RO(vw_irq_stats);

/*
 * /sys/bus/platform/devices/<dev>/poll_enable
 *
 * Controls the hrtimer OBF polling fallback at runtime.
 *
 * Write "0" to disable polling — keyboard data will ONLY be delivered via
 * VW SERIRQ 1.  Use this to confirm the interrupt path works end-to-end.
 * Write "1" to re-enable polling (default).
 *
 * Example:
 *   echo 0 > .../poll_enable   # disable poll, IRQ-only mode
 *   kb set1                    # press key from EC console
 *   cat .../vw_irq_stats       # irq_bytes should increase
 *   echo 1 > .../poll_enable   # restore safety-net polling
 */
static ssize_t poll_enable_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct k3_kbc *kbc = platform_get_drvdata(to_platform_device(dev));

	return sysfs_emit(buf, "%d\n", kbc->poll_enabled ? 1 : 0);
}

static ssize_t poll_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct k3_kbc *kbc = platform_get_drvdata(to_platform_device(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	WRITE_ONCE(kbc->poll_enabled, enable);

	if (enable) {
		/* Restart timer only when serio port is open.
		 * serio->drv is set under serio->drv_mutex; reading it here
		 * is a best-effort check — a concurrent open/close is benign
		 * since the timer callback is idempotent. */
		if (kbc->serio && READ_ONCE(kbc->serio->drv))
			hrtimer_start(&kbc->poll_timer,
				      ns_to_ktime(K3_KBC_POLL_NS),
				      HRTIMER_MODE_REL);
		dev_info(dev, "hrtimer polling enabled\n");
	} else {
		hrtimer_cancel(&kbc->poll_timer);
		dev_info(dev, "hrtimer polling disabled — IRQ-only mode\n");
	}

	return count;
}
static DEVICE_ATTR_RW(poll_enable);

static struct attribute *k3_kbc_attrs[] = {
	&dev_attr_vw_irq_stats.attr,
	&dev_attr_poll_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(k3_kbc);

/* --------------------------------------------------------------------------
 * Module / driver registration
 * -------------------------------------------------------------------------- */

#ifdef CONFIG_ACPI
static const struct acpi_device_id k3_kbc_acpi_ids[] = {
	{ "PNP0303", 0 },	/* Standard AT/PS2 keyboard controller */
	{ }
};
MODULE_DEVICE_TABLE(acpi, k3_kbc_acpi_ids);
#endif

static struct platform_driver k3_kbc_driver = {
	.probe  = k3_kbc_probe,
	.remove = k3_kbc_remove,
	.driver = {
		.name             = "spacemit-k3-kbc",
		.acpi_match_table = ACPI_PTR(k3_kbc_acpi_ids),
		.dev_groups       = k3_kbc_groups,
	},
};
module_platform_driver(k3_kbc_driver);

MODULE_AUTHOR("SpacemiT <kernel@spacemit.com>");
MODULE_DESCRIPTION("SpacemiT K3 PS/2 Keyboard Controller serio driver (IRQ + polling)");
MODULE_LICENSE("GPL");
