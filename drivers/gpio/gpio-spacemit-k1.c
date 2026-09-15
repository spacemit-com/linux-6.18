// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Copyright (C) 2023-2025 SpacemiT (Hangzhou) Technology Co. Ltd
 * Copyright (C) 2025 Yixun Lan <dlan@gentoo.org>
 */

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/version.h>

#include <asm/sbi.h>
#include <asm/smp.h>

/* register offset structure */
struct spacemit_gpio_reg_offsets {
	u32 gplr;      /* port level - R */
	u32 gpdr;      /* port direction - R/W */
	u32 gpsr;      /* port set - W */
	u32 gpcr;      /* port clear - W */
	u32 grer;      /* port rising edge R/W */
	u32 gfer;      /* port falling edge R/W */
	u32 gedr;      /* edge detect status - R/W1C */
	u32 gsdr;      /* (set) direction - W */
	u32 gcdr;      /* (clear) direction - W */
	u32 gsrer;     /* (set) rising edge detect enable - W */
	u32 gcrer;     /* (clear) rising edge detect enable - W */
	u32 gsfer;     /* (set) falling edge detect enable - W */
	u32 gcfer;     /* (clear) falling edge detect enable - W */
	u32 gapmask;   /* interrupt mask , 0 disable, 1 enable - R/W */
	u32 gcpmask;   /* interrupt mask for K3 */
};

#define SPACEMIT_NR_BANKS		4
#define SPACEMIT_NR_GPIOS_PER_BANK	32
#define SPACEMIT_NR_GPIOS_TOTAL		(SPACEMIT_NR_BANKS * SPACEMIT_NR_GPIOS_PER_BANK)

/* K1 reg_offsets */
static const struct spacemit_gpio_reg_offsets k1_regs = {
	.gplr    = 0x00,
	.gpdr    = 0x0c,
	.gpsr    = 0x18,
	.gpcr    = 0x24,
	.grer    = 0x30,
	.gfer    = 0x3c,
	.gedr    = 0x48,
	.gsdr    = 0x54,
	.gcdr    = 0x60,
	.gsrer   = 0x6c,
	.gcrer   = 0x78,
	.gsfer   = 0x84,
	.gcfer   = 0x90,
	.gapmask = 0x9c,
	.gcpmask = 0xA8,
};

/* K3 reg_offsets */
static const struct spacemit_gpio_reg_offsets k3_regs = {
	.gplr    = 0x0,
	.gpdr    = 0x4,
	.gpsr    = 0x8,
	.gpcr    = 0xc,
	.grer    = 0x10,
	.gfer    = 0x14,
	.gedr    = 0x18,
	.gsdr    = 0x1c,
	.gcdr    = 0x20,
	.gsrer   = 0x24,
	.gcrer   = 0x28,
	.gsfer   = 0x2c,
	.gcfer   = 0x30,
	.gapmask = 0x34,
	.gcpmask = 0x38,
};

/* K1 bank_offsets */
static const u32 k1_bank_offsets[] = { 0x0, 0x4, 0x8, 0x100 };

/* K3 bank_offsets */
static const u32 k3_bank_offsets[] = { 0x0, 0x40, 0x80, 0x100 };

/*
 * GPIO M-mode IRQ dispatcher vendor SBI function IDs.
 *
 * REGISTER_ROUTE:   a0=pin, a1=hartid, a2=eiid, a3=edge type
 * UNREGISTER_ROUTE: a0=pin
 * UPDATE_ROUTE:     a0=pin, a1=hartid, a2=eiid
 */
#define K3_GPIO_SBI_REGISTER_ROUTE	0x100
#define K3_GPIO_SBI_UNREGISTER_ROUTE	0x101
#define K3_GPIO_SBI_UPDATE_ROUTE	0x103

enum k3_gpio_irq_type {
	K3_GPIO_IRQ_NONE = 0,
	K3_GPIO_IRQ_RISING = 1,
	K3_GPIO_IRQ_FALLING = 2,
	K3_GPIO_IRQ_BOTH = 3,
};


/* Use a raw spinlock for regmap access from atomic irq chip callbacks. */
static const struct regmap_config spacemit_gpio_regmap_config = {
	.reg_bits        = 32,
	.val_bits        = 32,
	.reg_stride      = 4,
	.use_raw_spinlock = true,
};

#define to_spacemit_gpio_bank(x) container_of((x), struct spacemit_gpio_bank, gc)

struct spacemit_gpio;

struct spacemit_gpio_data {
	const struct spacemit_gpio_reg_offsets *reg_offsets;
	const u32 *bank_offsets;
};

struct spacemit_gpio_bank {
	struct gpio_generic_chip chip;
	struct spacemit_gpio *sg;
	u32 bank_offset;
	u32 irq_mask;
	u32 irq_rising_edge;
	u32 irq_falling_edge;
};

struct spacemit_gpio;

/*
 * Per-pin M-mode dispatcher route state: the IMSIC S-file vector allocated
 * for the pin's IRQ consumer, and the local child IRQ it is forwarded to.
 */
struct spacemit_gpio_irq_route {
	struct spacemit_gpio *sg;
	unsigned int pin;
	struct msi_map map;
	unsigned int child_irq;
	/* CPU and trigger type used by REGISTER_ROUTE during irq_startup. */
	unsigned int cpu;
	unsigned int irq_type;
	/* Local IMSIC EIEx gate applied by the irq_mask/irq_unmask callbacks. */
	bool msi_masked;
	bool registered;
};

struct spacemit_gpio {
	struct device *dev;
	struct regmap *rm_gpio;
	struct regmap *rm_gpio_edge;
	const struct spacemit_gpio_data *data;
	struct spacemit_gpio_bank sgb[SPACEMIT_NR_BANKS];
	/*
	 * ACPI describes the controller as a single GPIO device and numbers
	 * GpioInt pins across all banks (0..127), so in that case a single
	 * unified chip covering every bank is registered instead of one chip
	 * per bank. See spacemit_gpio_probe().
	 */
	struct gpio_chip gc;
	bool unified;
	struct spacemit_gpio_irq_route routes[SPACEMIT_NR_GPIOS_TOTAL];
};

/* Bank and in-bank bit for a unified-chip GPIO offset. */
static struct spacemit_gpio_bank *spacemit_gpio_offs_to_bank(struct spacemit_gpio *sg,
							     unsigned int offset,
							     u32 *bit)
{
	if (bit)
		*bit = BIT(offset % SPACEMIT_NR_GPIOS_PER_BANK);

	return &sg->sgb[offset / SPACEMIT_NR_GPIOS_PER_BANK];
}

static u32 spacemit_gpio_bank_index(struct spacemit_gpio_bank *gb)
{
	return (u32)(gb - gb->sg->sgb);
}

/* Service one bank; returns true if any interrupt was dispatched. */
static bool spacemit_gpio_handle_bank(struct spacemit_gpio_bank *gb,
				      struct irq_domain *domain,
				      unsigned int hwirq_base)
{
	u32 reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gedr;
	unsigned long pending;
	u32 n, gedr;

	regmap_read(gb->sg->rm_gpio, reg_offset, &gedr);
	if (!gedr)
		return false;
	regmap_write(gb->sg->rm_gpio, reg_offset, gedr);

	pending = gedr & gb->irq_mask;
	if (!pending)
		return false;

	for_each_set_bit(n, &pending, SPACEMIT_NR_GPIOS_PER_BANK) {
		unsigned int irq = irq_find_mapping(domain, hwirq_base + n);
		if (irq)
			handle_nested_irq(irq);
	}

	return true;
}

static irqreturn_t spacemit_gpio_irq_handler(int irq, void *dev_id)
{
	struct spacemit_gpio_bank *gb = dev_id;

	if (!spacemit_gpio_handle_bank(gb, gb->chip.gc.irq.domain, 0))
		return IRQ_NONE;

	return IRQ_HANDLED;
}

/*
 * Unified-chip variant: all banks share one irq and one irq domain, so poll
 * every bank and translate each pending pin to its chip-wide hwirq.
 */
static irqreturn_t spacemit_gpio_irq_handler_unified(int irq, void *dev_id)
{
	struct spacemit_gpio *sg = dev_id;
	bool handled = false;
	unsigned int i;

	for (i = 0; i < SPACEMIT_NR_BANKS; i++)
		handled |= spacemit_gpio_handle_bank(&sg->sgb[i], sg->gc.irq.domain,
						     i * SPACEMIT_NR_GPIOS_PER_BANK);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * Resolve the bank and in-bank bit an irq_data refers to.
 *
 * gpiolib stores the struct gpio_chip as the irq chip data. For the per-bank
 * chips that chip is embedded in the bank itself and the hwirq is already
 * bank-relative. For the unified ACPI chip the hwirq spans all banks, so it
 * has to be split into bank index and bit.
 */
static struct spacemit_gpio_bank *spacemit_gpio_irqd_to_bank(struct irq_data *d, u32 *bit)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	struct spacemit_gpio_bank *gb = gpiochip_get_data(gc);

	if (gb->sg->unified)
		return spacemit_gpio_offs_to_bank(gb->sg, hwirq, bit);

	if (bit)
		*bit = BIT(hwirq);

	return gb;
}

static void spacemit_gpio_irq_ack(struct irq_data *d)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);
	u32 reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gedr;

	regmap_write(gb->sg->rm_gpio, reg_offset, bit);
}

static void spacemit_gpio_irq_mask(struct irq_data *d)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);

	gb->irq_mask &= ~bit;
	regmap_write(gb->sg->rm_gpio,
		     gb->bank_offset + gb->sg->data->reg_offsets->gapmask,
		     gb->irq_mask);

	if (gb->irq_rising_edge & bit)
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gcrer,
			     bit);

	if (gb->irq_falling_edge & bit)
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gcfer,
			     bit);

}

static void spacemit_gpio_irq_unmask(struct irq_data *d)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);

	gb->irq_mask |= bit;

	if (gb->irq_rising_edge & bit)
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gsrer,
			     bit);

	if (gb->irq_falling_edge & bit)
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gsfer,
			     bit);

	regmap_write(gb->sg->rm_gpio,
		     gb->bank_offset + gb->sg->data->reg_offsets->gapmask,
		     gb->irq_mask);
}

static int spacemit_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);

	if (type & IRQ_TYPE_EDGE_RISING) {
		gb->irq_rising_edge |= bit;
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gsrer,
			     bit);
	} else {
		gb->irq_rising_edge &= ~bit;
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gcrer,
			     bit);
	}

	if (type & IRQ_TYPE_EDGE_FALLING) {
		gb->irq_falling_edge |= bit;
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gsfer,
			     bit);
	} else {
		gb->irq_falling_edge &= ~bit;
		regmap_write(gb->sg->rm_gpio,
			     gb->bank_offset + gb->sg->data->reg_offsets->gcfer,
			     bit);
	}

	return 0;
}

static void spacemit_gpio_irq_print_chip(struct irq_data *data, struct seq_file *p)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(data, NULL);

	/*
	 * The per-bank chips are one chip per bank, so the bank index
	 * identifies the chip. The unified chip spans all banks, so printing a
	 * bank index there would make one chip look like four.
	 */
	if (gb->sg->unified)
		seq_printf(p, "%s", dev_name(gb->sg->dev));
	else
		seq_printf(p, "%s-%d", dev_name(gb->sg->dev), spacemit_gpio_bank_index(gb));
}

static struct irq_chip spacemit_gpio_chip = {
	.name		= "spacemit-gpio-irqchip",
	.irq_ack	= spacemit_gpio_irq_ack,
	.irq_mask	= spacemit_gpio_irq_mask,
	.irq_unmask	= spacemit_gpio_irq_unmask,
	.irq_set_type	= spacemit_gpio_irq_set_type,
	.irq_print_chip	= spacemit_gpio_irq_print_chip,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_SKIP_SET_WAKE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

/*
 * M-mode dispatcher path: the physical GPIO interrupt is handled in M-mode,
 * and a pin with an IRQ consumer registers a synthetic MSI route during
 * irq_startup() and releases it in irq_shutdown().
 */

static unsigned int spacemit_gpio_global_pin(struct spacemit_gpio_bank *gb,
					     unsigned int offset)
{
	return spacemit_gpio_bank_index(gb) * SPACEMIT_NR_GPIOS_PER_BANK + offset;
}

static unsigned long spacemit_gpio_sbi_ext(void)
{
	return SBI_EXT_VENDOR_START +
	       (riscv_cached_mvendorid(0) &
		(SBI_EXT_VENDOR_END - SBI_EXT_VENDOR_START));
}

static int spacemit_gpio_sbi_call(unsigned long fid, unsigned long arg0,
				  unsigned long arg1, unsigned long arg2,
				  unsigned long arg3)
{
	struct sbiret ret;

	ret = sbi_ecall(spacemit_gpio_sbi_ext(), fid, arg0, arg1, arg2,
			arg3, 0, 0);
	return ret.error ? sbi_err_map_linux_errno(ret.error) : 0;
}

static int spacemit_gpio_dispatcher_route_register(struct spacemit_gpio *sg,
						   unsigned int pin,
						   unsigned long hart,
						   unsigned int eiid,
						   unsigned int type)
{
	int ret;

	ret = spacemit_gpio_sbi_call(K3_GPIO_SBI_REGISTER_ROUTE, pin, hart,
				     eiid, type);
	if (ret)
		dev_err(sg->dev,
			"GPIO%u dispatcher: REGISTER_ROUTE failed (hart=%lu eiid=%u type=%u): %d\n",
			pin, hart, eiid, type, ret);
	return ret;
}

static int spacemit_gpio_dispatcher_route_unregister(struct spacemit_gpio *sg,
						     unsigned int pin)
{
	int ret;

	ret = spacemit_gpio_sbi_call(K3_GPIO_SBI_UNREGISTER_ROUTE, pin, 0, 0, 0);
	if (ret)
		dev_warn_ratelimited(sg->dev,
				     "GPIO%u dispatcher: UNREGISTER_ROUTE failed: %d;"
				     " retaining route and MSI\n",
				     pin, ret);
	return ret;
}

static int spacemit_gpio_dispatcher_route_update(struct spacemit_gpio *sg,
						 unsigned int pin,
						 unsigned long hart,
						 unsigned int eiid)
{
	int ret;

	ret = spacemit_gpio_sbi_call(K3_GPIO_SBI_UPDATE_ROUTE, pin, hart,
				     eiid, 0);
	if (ret)
		dev_err(sg->dev,
			"GPIO%u dispatcher: UPDATE_ROUTE failed (hart=%lu eiid=%u): %d\n",
			pin, hart, eiid, ret);
	return ret;
}

static irqreturn_t spacemit_gpio_dispatcher_irq(int irq, void *dev_id)
{
	struct spacemit_gpio_irq_route *route = dev_id;

	(void)irq;
	/* The MSI vector is the S-file event forwarded by M-mode. */
	handle_nested_irq(route->child_irq);
	return IRQ_HANDLED;
}

static void spacemit_gpio_dispatcher_msi_write_msg(struct irq_data *d,
						   struct msi_msg *msg)
{
	irq_data_get_msi_desc(d)->msg = *msg;
}

static void spacemit_gpio_dispatcher_msi_set_desc(msi_alloc_info_t *arg,
						  struct msi_desc *desc)
{
	arg->desc = desc;
	arg->hwirq = desc->msi_index;
}

/*
 * Move the MSI vector, then retarget the OpenSBI route to the endpoint the
 * vector landed on.
 */
static int spacemit_gpio_dispatcher_msi_set_affinity(struct irq_data *d,
						     const struct cpumask *dest,
						     bool force)
{
	struct spacemit_gpio_irq_route *route = irq_data_get_irq_handler_data(d);
	const struct cpumask *effective;
	struct msi_msg msg;
	unsigned long hart;
	unsigned int cpu;
	int moved;

	if (!route || route->map.index < 0)
		return irq_chip_set_affinity_parent(d, dest, force);

	/* The parent reports IRQ_SET_MASK_OK* on success, negative errno otherwise. */
	moved = irq_chip_set_affinity_parent(d, dest, force);
	if (moved < 0)
		return moved;

	effective = irq_get_effective_affinity_mask(route->map.virq);
	if (!effective || cpumask_weight(effective) != 1)
		return -EINVAL;
	cpu = cpumask_first(effective);
	if (cpu >= nr_cpu_ids || !cpu_online(cpu))
		return -ENODEV;

	/* Record the endpoint before the route check below. */
	route->cpu = cpu;

	if (route->registered) {
		get_cached_msi_msg(route->map.virq, &msg);
		hart = cpuid_to_hartid_map(cpu);
		spacemit_gpio_dispatcher_route_update(route->sg, route->pin,
						      hart, msg.data);
	}

	/* Report the parent's code so the core records the new affinity. */
	return moved;
}

static const struct msi_domain_template spacemit_gpio_dispatcher_msi_template = {
	.chip = {
		.name = "GPIO-DISPATCHER-MSI",
		.irq_mask = irq_chip_mask_parent,
		.irq_unmask = irq_chip_unmask_parent,
		.irq_write_msi_msg = spacemit_gpio_dispatcher_msi_write_msg,
		.irq_set_affinity = spacemit_gpio_dispatcher_msi_set_affinity,
	},
	.ops = {
		.set_desc = spacemit_gpio_dispatcher_msi_set_desc,
	},
	.info = {
		.bus_token = DOMAIN_BUS_DEVICE_MSI,
	},
};

static void spacemit_gpio_dispatcher_msi_remove(void *data)
{
	struct device *dev = data;

	msi_remove_device_irq_domain(dev, MSI_DEFAULT_DOMAIN);
}

static int spacemit_gpio_dispatcher_irq_request_resources(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int offset = irqd_to_hwirq(d);
	unsigned int pin = spacemit_gpio_global_pin(gb, offset);
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];
	const struct cpumask *effective;
	struct msi_msg msg;
	unsigned int cpu;
	int ret;

	if (route->registered || route->map.index >= 0)
		return -EBUSY;

	route->sg = sg;
	route->pin = pin;
	route->map = (struct msi_map) { .index = -1 };
	route->child_irq = 0;
	route->cpu = 0;
	route->msi_masked = false;
	route->registered = false;

	ret = gpiochip_irq_reqres(d);
	if (ret)
		return ret;

	/* Keep the vector endpoint stable until irq_startup registers it. */
	cpus_read_lock();

	route->map = msi_domain_alloc_irq_at(sg->dev, MSI_DEFAULT_DOMAIN,
					     MSI_ANY_INDEX, NULL, NULL);
	if (route->map.index < 0) {
		ret = route->map.index;
		dev_err(sg->dev, "GPIO%u dispatcher: MSI allocation failed: %d\n",
			pin, ret);
		goto err_gpio;
	}

	route->child_irq = irq_find_mapping(gb->chip.gc.irq.domain, offset);
	if (!route->child_irq) {
		ret = -ENXIO;
		dev_err(sg->dev, "GPIO%u dispatcher: no child IRQ mapping\n",
			pin);
		goto err_msi;
	}

	/* The synthetic MSI starts independently; the route is registered later. */
	ret = request_threaded_irq(route->map.virq, NULL,
				   spacemit_gpio_dispatcher_irq,
				   IRQF_ONESHOT | IRQF_NOBALANCING,
				   gb->chip.gc.label, route);
	if (ret) {
		dev_err(sg->dev,
			"GPIO%u dispatcher: synthetic IRQ request failed: %d\n",
			pin, ret);
		goto err_msi;
	}

	effective = irq_get_effective_affinity_mask(route->map.virq);
	if (!effective || cpumask_weight(effective) != 1) {
		ret = -EINVAL;
		dev_err(sg->dev, "GPIO%u dispatcher: no single effective CPU\n",
			pin);
		goto err_irq;
	}
	cpu = cpumask_first(effective);
	if (cpu >= nr_cpu_ids || !cpu_online(cpu)) {
		ret = -ENODEV;
		dev_err(sg->dev, "GPIO%u dispatcher: effective CPU %u not online\n",
			pin, cpu);
		goto err_irq;
	}

	get_cached_msi_msg(route->map.virq, &msg);
	route->cpu = cpu;
	irq_set_handler_data(route->map.virq, route);
	cpus_read_unlock();
	return 0;

err_irq:
	free_irq(route->map.virq, route);
err_msi:
	irq_set_handler_data(route->map.virq, NULL);
	msi_domain_free_irqs_range(sg->dev, MSI_DEFAULT_DOMAIN,
				   route->map.index, route->map.index);
	route->map = (struct msi_map) { .index = -1 };
	route->child_irq = 0;
	route->cpu = 0;
err_gpio:
	cpus_read_unlock();
	gpiochip_irq_relres(d);
	return ret;
}

static void spacemit_gpio_dispatcher_irq_release_resources(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];

	/* Release local resources only after irq_shutdown() unregistered the route. */
	cpus_read_lock();
	if (route->registered) {
		cpus_read_unlock();
		dev_warn_ratelimited(sg->dev,
				     "GPIO%u dispatcher: route remains registered; retaining local MSI\n",
				     pin);
		return;
	}

	if (route->map.index >= 0) {
		free_irq(route->map.virq, route);
		irq_set_handler_data(route->map.virq, NULL);
		msi_domain_free_irqs_range(sg->dev, MSI_DEFAULT_DOMAIN,
					   route->map.index, route->map.index);
		route->map = (struct msi_map) { .index = -1 };
		route->child_irq = 0;
		route->cpu = 0;
		route->msi_masked = false;
		route->irq_type = K3_GPIO_IRQ_NONE;
	}
	cpus_read_unlock();
	gpiochip_irq_relres(d);
}

static unsigned int spacemit_gpio_dispatcher_type(unsigned int type)
{
	if ((type & IRQ_TYPE_EDGE_BOTH) == IRQ_TYPE_EDGE_BOTH)
		return K3_GPIO_IRQ_BOTH;
	if (type & IRQ_TYPE_EDGE_RISING)
		return K3_GPIO_IRQ_RISING;
	if (type & IRQ_TYPE_EDGE_FALLING)
		return K3_GPIO_IRQ_FALLING;
	return K3_GPIO_IRQ_NONE;
}

static unsigned int spacemit_gpio_dispatcher_irq_startup(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];
	struct msi_msg msg;
	unsigned int type;
	unsigned long hart;
	int ret;

	if (route->registered)
		return 0;
	if (route->map.index < 0)
		return (unsigned int)-ENODEV;

	type = spacemit_gpio_dispatcher_type(irqd_get_trigger_type(d));
	if (type == K3_GPIO_IRQ_NONE)
		type = route->irq_type;
	if (type == K3_GPIO_IRQ_NONE) {
		dev_err(sg->dev, "GPIO%u dispatcher: no edge trigger type\n", pin);
		return (unsigned int)-EINVAL;
	}

	get_cached_msi_msg(route->map.virq, &msg);
	hart = cpuid_to_hartid_map(route->cpu);
	ret = spacemit_gpio_dispatcher_route_register(sg, pin, hart, msg.data,
						      type);
	if (ret)
		return (unsigned int)ret;

	route->irq_type = type;
	route->registered = true;
	return 0;
}

static void spacemit_gpio_dispatcher_irq_shutdown(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];

	if (!route->registered)
		return;

	if (spacemit_gpio_dispatcher_route_unregister(sg, pin))
		return;

	route->registered = false;
}

/*
 * Mask/unmask gate the local synthetic MSI through the template chip's parent
 * IMSIC.
 */
static void spacemit_gpio_dispatcher_irq_mask(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];

	if (route->map.index >= 0 && !route->msi_masked) {
		disable_irq_nosync(route->map.virq);
		route->msi_masked = true;
	}
}

static void spacemit_gpio_dispatcher_irq_unmask(struct irq_data *d)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];

	if (route->map.index >= 0 && route->msi_masked) {
		enable_irq(route->map.virq);
		route->msi_masked = false;
	}
}

/* The GEDR status is acknowledged in M-mode before the synthetic MSI. */
static void spacemit_gpio_dispatcher_irq_ack(struct irq_data *d)
{
}

static int spacemit_gpio_dispatcher_irq_set_type(struct irq_data *d,
						 unsigned int type)
{
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, NULL);
	struct spacemit_gpio *sg = gb->sg;
	unsigned int pin = spacemit_gpio_global_pin(gb, irqd_to_hwirq(d));
	struct spacemit_gpio_irq_route *route = &sg->routes[pin];
	unsigned int irq_type = spacemit_gpio_dispatcher_type(type);

	if (route->registered && route->irq_type != irq_type)
		return -EOPNOTSUPP;

	route->irq_type = irq_type;
	return 0;
}

static struct irq_chip spacemit_gpio_dispatcher_irq_chip = {
	.name		= "spacemit-gpio-dispatcher-irqchip",
	.irq_startup	= spacemit_gpio_dispatcher_irq_startup,
	.irq_shutdown	= spacemit_gpio_dispatcher_irq_shutdown,
	.irq_ack	= spacemit_gpio_dispatcher_irq_ack,
	.irq_mask	= spacemit_gpio_dispatcher_irq_mask,
	.irq_unmask	= spacemit_gpio_dispatcher_irq_unmask,
	.irq_set_type	= spacemit_gpio_dispatcher_irq_set_type,
	.irq_print_chip	= spacemit_gpio_irq_print_chip,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_SKIP_SET_WAKE,
	.irq_request_resources = spacemit_gpio_dispatcher_irq_request_resources,
	.irq_release_resources = spacemit_gpio_dispatcher_irq_release_resources,
};

/* Match a per-bank gpio_chip instance to its bank index. */
static bool spacemit_of_node_instance_match(struct gpio_chip *gc, unsigned int i)
{
	struct spacemit_gpio_bank *gb = gpiochip_get_data(gc);
	struct spacemit_gpio *sg = gb->sg;

	if (i >= SPACEMIT_NR_BANKS)
		return false;
	return (gc == &sg->sgb[i].chip.gc);
}

/*
 * Map a chip-relative GPIO offset to its bank and bit mask.
 *
 * For per-bank chips the offset is already bank-relative. For the unified
 * ACPI chip it spans all banks and gets split here.
 */
static struct spacemit_gpio_bank *spacemit_gpio_resolve(struct gpio_chip *gc,
							unsigned int offset,
							u32 *bit)
{
	struct spacemit_gpio_bank *gb = gpiochip_get_data(gc);

	if (gb->sg->unified)
		return spacemit_gpio_offs_to_bank(gb->sg, offset, bit);

	if (bit)
		*bit = BIT(offset);

	return gb;
}

static int spacemit_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	u32 bit, val;
	struct spacemit_gpio_bank *gb = spacemit_gpio_resolve(gc, offset, &bit);
	u32 reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gplr;

	regmap_read(gb->sg->rm_gpio, reg_offset, &val);
	return !!(val & bit);
}

static int spacemit_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_resolve(gc, offset, &bit);
	u32 reg_offset;

	if (value)
		reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gpsr;
	else
		reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gpcr;

	return regmap_write(gb->sg->rm_gpio, reg_offset, bit);
}

static int spacemit_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_resolve(gc, offset, &bit);
	u32 reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gcdr;

	regmap_write(gb->sg->rm_gpio, reg_offset, bit);
	return 0;
}

static int spacemit_gpio_direction_output(struct gpio_chip *gc, unsigned int offset, int value)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_resolve(gc, offset, &bit);
	u32 reg_offset = gb->bank_offset + gb->sg->data->reg_offsets->gsdr;

	regmap_write(gb->sg->rm_gpio, reg_offset, bit);
	spacemit_gpio_set(gc, offset, value);
	return 0;
}

/* Mask and clear all interrupt/edge-detect state for one bank. */
static void spacemit_gpio_init_bank_hw(struct spacemit_gpio_bank *gb)
{
	const struct spacemit_gpio_reg_offsets *regs = gb->sg->data->reg_offsets;
	struct regmap *rm = gb->sg->rm_gpio;

	/* Disable Interrupt */
	regmap_write(rm, gb->bank_offset + regs->gapmask, 0);
	/* Disable Edge Detection Settings */
	regmap_write(rm, gb->bank_offset + regs->grer, 0x0);
	regmap_write(rm, gb->bank_offset + regs->gfer, 0x0);
	/* Clear Interrupt */
	regmap_write(rm, gb->bank_offset + regs->gcrer, 0xffffffff);
	regmap_write(rm, gb->bank_offset + regs->gcfer, 0xffffffff);
	/* Clear edge detect status */
	regmap_write(rm, gb->bank_offset + regs->gedr, 0xffffffff);
}

/*
 * Register one unified gpio_chip covering all banks, with chip-wide GPIO
 * numbering. Used on ACPI, where the firmware describes a single GPIO device
 * and GpioInt pin numbers are relative to it rather than to a bank.
 */
static int spacemit_gpio_add_unified(struct spacemit_gpio *sg, int irq)
{
	struct gpio_chip *gc = &sg->gc;
	struct device *dev = sg->dev;
	struct gpio_irq_chip *girq;
	unsigned int i;
	int ret;

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		sg->sgb[i].sg = sg;
		sg->sgb[i].bank_offset = sg->data->bank_offsets[i];
		spacemit_gpio_init_bank_hw(&sg->sgb[i]);
	}

	/* dev_name() outlives the chip, no need to copy it. */
	gc->label	= dev_name(dev);
	gc->request	= gpiochip_generic_request;
	gc->free	= gpiochip_generic_free;
	gc->get		= spacemit_gpio_get;
	gc->set		= spacemit_gpio_set;
	gc->parent	= dev;
	gc->direction_input	= spacemit_gpio_direction_input;
	gc->direction_output	= spacemit_gpio_direction_output;
	gc->base	= -1;
	gc->ngpio	= SPACEMIT_NR_GPIOS_TOTAL;

	girq			= &gc->irq;
	girq->threaded		= true;
	girq->handler		= handle_simple_irq;
	gpio_irq_chip_set_chip(girq, &spacemit_gpio_chip);

	ret = devm_request_threaded_irq(dev, irq, NULL,
					spacemit_gpio_irq_handler_unified,
					IRQF_ONESHOT | IRQF_SHARED,
					gc->label, sg);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to register IRQ\n");

	/*
	 * gpiochip_get_data() returns this for every offset; the per-offset
	 * bank is resolved from sg in spacemit_gpio_resolve().
	 *
	 * Unlike the per-bank chips this deliberately does not mark the domain
	 * with DOMAIN_BUS_WIRED: that token exists to select the DT three-cell
	 * form in gpiochip_irq_select(), and there is neither a bank to select
	 * nor a three-cell form here.
	 */
	return devm_gpiochip_add_data(dev, gc, &sg->sgb[0]);
}

static int spacemit_gpio_add_bank(struct spacemit_gpio *sg,
				  int index, int irq, bool dispatcher)
{
	struct spacemit_gpio_bank *gb = &sg->sgb[index];
	struct gpio_chip *gc = &gb->chip.gc;
	struct device *dev = sg->dev;
	struct gpio_irq_chip *girq;
	int ret;

	gb->bank_offset = sg->data->bank_offsets[index];
	gc->label	= devm_kasprintf(dev, GFP_KERNEL, "%s-bank%d", dev_name(dev), index);
	if (!gc->label)
		return -ENOMEM;

	gc->request	= gpiochip_generic_request;
	gc->free	= gpiochip_generic_free;
	gc->get		= spacemit_gpio_get;
	gc->set		= spacemit_gpio_set;
	gc->parent	= dev;
	gc->direction_input	= spacemit_gpio_direction_input;
	gc->direction_output	= spacemit_gpio_direction_output;

	gb->sg = sg;

	gc->base		= index * SPACEMIT_NR_GPIOS_PER_BANK;
	gc->ngpio		= SPACEMIT_NR_GPIOS_PER_BANK;
	gc->of_gpio_n_cells	= 3;
	gc->of_node_instance_match = spacemit_of_node_instance_match;

	girq			= &gc->irq;
	girq->threaded		= true;
	girq->handler		= handle_simple_irq;

	if (dispatcher) {
		gpio_irq_chip_set_chip(girq, &spacemit_gpio_dispatcher_irq_chip);
	} else {
		gpio_irq_chip_set_chip(girq, &spacemit_gpio_chip);
	}

	if (!dispatcher) {
		spacemit_gpio_init_bank_hw(gb);

		/* Request the physical bank interrupt. */
		ret = devm_request_threaded_irq(dev, irq, NULL,
						spacemit_gpio_irq_handler,
						IRQF_ONESHOT | IRQF_SHARED,
						gb->chip.gc.label, gb);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to register IRQ\n");
	}

	ret = devm_gpiochip_add_data(dev, gc, gb);
	if (ret)
		return ret;

	/* Select the wired IRQ domain token for three-cell GPIO specifiers. */
	irq_domain_update_bus_token(girq->domain, DOMAIN_BUS_WIRED);

	return 0;
}

static int spacemit_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *gpio_np;
	struct spacemit_gpio *sg;
	struct clk *core_clk, *bus_clk;
	const struct spacemit_gpio_data *data;
	void __iomem *base;
	bool dispatcher;
	int i, irq = 0, ret;

	sg = devm_kzalloc(dev, sizeof(*sg), GFP_KERNEL);
	if (!sg)
		return -ENOMEM;

	sg->dev = dev;
	sg->unified = has_acpi_companion(dev);

	data = device_get_match_data(dev);
	if (!data)
		return dev_err_probe(dev, -EINVAL, "Unsupported compatible\n");

	sg->data = data;

	/* All routes start unallocated (map.index is a signed error/idx). */
	for (i = 0; i < SPACEMIT_NR_GPIOS_TOTAL; i++)
		sg->routes[i].map.index = -1;

	/*
	 * Create a private MMIO regmap with use_raw_spinlock instead of using
	 * the syscon regmap. On PREEMPT_RT, the MMIO regmap bus sets fast_io=true
	 * which selects spinlock_t; spinlock_t becomes rt_spin_lock (a sleeping
	 * lock) on PREEMPT_RT, making it illegal to call from the atomic context
	 * of irq chip callbacks (__setup_irq holds desc->lock, a raw_spinlock).
	 * use_raw_spinlock keeps raw_spin_lock_irqsave semantics on all configs.
	 */
	/*
	 * ACPI describes both register windows as MMIO resources, while DT
	 * points at them through syscon phandles.
	 */
	if (has_acpi_companion(dev)) {
		base = devm_platform_ioremap_resource(pdev, 0);
	} else {
		gpio_np = of_parse_phandle(np, "syscon-gpio-regs", 0);
		base = devm_of_iomap(dev, gpio_np, 0, NULL);
		of_node_put(gpio_np);
	}
	if (IS_ERR(base))
		return dev_err_probe(dev, PTR_ERR(base),
				     "Failed to iomap gpio registers\n");

	sg->rm_gpio = devm_regmap_init_mmio(dev, base, &spacemit_gpio_regmap_config);
	if (IS_ERR(sg->rm_gpio))
		return dev_err_probe(dev, PTR_ERR(sg->rm_gpio),
				     "Failed to init gpio regmap\n");

	if (has_acpi_companion(dev)) {
		/*
		 * The edge-detect register window is currently unused by this
		 * driver; treat it as optional so firmware that omits it does
		 * not prevent probe from succeeding.
		 */
		base = devm_platform_ioremap_resource(pdev, 1);
		if (!IS_ERR(base)) {
			sg->rm_gpio_edge = devm_regmap_init_mmio(dev, base,
								 &spacemit_gpio_regmap_config);
			if (IS_ERR(sg->rm_gpio_edge))
				return dev_err_probe(dev, PTR_ERR(sg->rm_gpio_edge),
						     "Failed to init gpio edge regmap\n");
		} else if (PTR_ERR(base) != -ENOENT) {
			return dev_err_probe(dev, PTR_ERR(base),
					     "Failed to ioremap gpio edge registers\n");
		} else {
			dev_dbg(dev, "No gpio edge MMIO resource, ignoring\n");
		}
	} else {
		sg->rm_gpio_edge = syscon_regmap_lookup_by_phandle(np, "syscon-gpio-edge");
		if (IS_ERR(sg->rm_gpio_edge))
			return dev_err_probe(dev, PTR_ERR(sg->rm_gpio_edge),
					     "Failed to get gpio edge regmap\n");
	}

	/* Dispatcher mode is an explicit DT opt-in. */
	dispatcher = false;
	dispatcher = !has_acpi_companion(dev) &&
		     of_property_read_bool(np, "spacemit,m-mode-gpio-dispatcher");
	if (dispatcher) {
		if (sbi_probe_extension(spacemit_gpio_sbi_ext()) <= 0)
			return dev_err_probe(dev, -ENODEV,
					     "dispatcher SBI extension unavailable\n");
		if (!dev_get_msi_domain(dev)) {
			of_msi_configure(dev, dev->of_node);
			if (!dev_get_msi_domain(dev))
				return dev_err_probe(dev, -ENODEV,
						     "dispatcher: no MSI parent\n");
		}
		if (!msi_create_device_irq_domain(dev, MSI_DEFAULT_DOMAIN,
						  &spacemit_gpio_dispatcher_msi_template,
						  SPACEMIT_NR_GPIOS_TOTAL, sg, sg))
			return dev_err_probe(dev, -ENODEV,
					     "failed to create GPIO dispatcher MSI domain\n");

		ret = devm_add_action_or_reset(dev,
					       spacemit_gpio_dispatcher_msi_remove, dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register dispatcher MSI cleanup\n");
	}
	if (!dispatcher) {
		irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return irq;
	}

	/*
	 * ACPI firmware enables the controller clocks itself and exposes no
	 * named clock references; use optional variants there. DT must
	 * describe the clocks and probe fails if they are absent.
	 */
	if (has_acpi_companion(dev)) {
		core_clk = devm_clk_get_optional_enabled(dev, "core");
		if (IS_ERR(core_clk))
			return dev_err_probe(dev, PTR_ERR(core_clk), "failed to get core clock\n");
		bus_clk = devm_clk_get_optional_enabled(dev, "bus");
	} else {
		core_clk = devm_clk_get_enabled(dev, "core");
		if (IS_ERR(core_clk))
			return dev_err_probe(dev, PTR_ERR(core_clk), "failed to get core clock\n");
		bus_clk = devm_clk_get_enabled(dev, "bus");
	}
	if (IS_ERR(bus_clk))
		return dev_err_probe(dev, PTR_ERR(bus_clk), "failed to get bus clock\n");

	/*
	 * ACPI describes one GPIO device for the whole controller and numbers
	 * GpioInt pins across all banks, so register a single chip there. DT
	 * keeps one chip per bank: its bindings number GPIOs per bank and rely
	 * on of_node_instance_match() for the three-cell form.
	 */
	if (sg->unified)
		return spacemit_gpio_add_unified(sg, irq);

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		ret = spacemit_gpio_add_bank(sg, i, irq, dispatcher);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct spacemit_gpio_data k1_data = {
	.reg_offsets = &k1_regs,
	.bank_offsets = k1_bank_offsets,
};

static const struct spacemit_gpio_data k3_data = {
	.reg_offsets = &k3_regs,
	.bank_offsets = k3_bank_offsets,
};

#ifdef CONFIG_ACPI
static const struct acpi_device_id spacemit_gpio_acpi_match[] = {
	{ "SPMT0011", (kernel_ulong_t)&k3_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(acpi, spacemit_gpio_acpi_match);
#endif

static const struct of_device_id spacemit_gpio_dt_ids[] = {
	{ .compatible = "spacemit,k1-gpio", .data = &k1_data },
	{ .compatible = "spacemit,k3-gpio", .data = &k3_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, spacemit_gpio_dt_ids);

static struct platform_driver spacemit_gpio_driver = {
	.probe		= spacemit_gpio_probe,
	.driver		= {
		.name	= "spacemit-gpio",
		.of_match_table = spacemit_gpio_dt_ids,
		.acpi_match_table = ACPI_PTR(spacemit_gpio_acpi_match),
	},
};
module_platform_driver(spacemit_gpio_driver);

MODULE_AUTHOR("Yixun Lan <dlan@gentoo.org>");
MODULE_DESCRIPTION("GPIO driver for SpacemiT K1/K3 SoC");
MODULE_LICENSE("GPL");
