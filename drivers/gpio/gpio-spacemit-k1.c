// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Copyright (C) 2023-2025 SpacemiT (Hangzhou) Technology Co. Ltd
 * Copyright (C) 2025 Yixun Lan <dlan@gentoo.org>
 */

#include <linux/acpi.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/version.h>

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

/* MFPR pad edge-detect wake control bits (ACPI pad-wake path) */
#define SPACEMIT_MFPR_EDGE_RISE		BIT(4)
#define SPACEMIT_MFPR_EDGE_FALL		BIT(5)
#define SPACEMIT_MFPR_EDGE_CLEAR	BIT(6)
#define SPACEMIT_MFPR_EDGE_MASK		(SPACEMIT_MFPR_EDGE_RISE | \
					 SPACEMIT_MFPR_EDGE_FALL | \
					 SPACEMIT_MFPR_EDGE_CLEAR)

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
 * Use raw spinlock so the regmap can be accessed from irq chip callbacks
 * (irq_set_type, irq_mask, irq_unmask, irq_ack) which run in atomic context
 * on PREEMPT_RT where regular spinlock_t becomes a sleeping rt_spin_lock.
 */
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
	u32 irq_wake_mask;
	u32 irq_wake_armed;
};

struct spacemit_gpio {
	struct device *dev;
	struct regmap *rm_gpio;
	struct regmap *rm_gpio_edge;
	struct regmap *rm_mfpr;
	const struct spacemit_gpio_data *data;
	struct spacemit_gpio_bank sgb[SPACEMIT_NR_BANKS];
	/*
	 * ACPI describes the controller as a single GPIO device and numbers
	 * GpioInt pins across all banks (0..127), so in that case a single
	 * unified chip covering every bank is registered instead of one chip
	 * per bank. See spacemit_gpio_probe().
	 */
	struct gpio_chip gc;
	/* Serializes nested IRQ dispatch across normal and wake IRQ paths. */
	struct mutex dispatch_lock;
	raw_spinlock_t wake_lock;
	int wake_irq;
	bool unified;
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

	guard(mutex)(&sg->dispatch_lock);

	for (i = 0; i < SPACEMIT_NR_BANKS; i++)
		handled |= spacemit_gpio_handle_bank(&sg->sgb[i], sg->gc.irq.domain,
						     i * SPACEMIT_NR_GPIOS_PER_BANK);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/* Clear and disable MFPR pad edge-detect latch for a pin. */
static void spacemit_gpio_disarm_pad_wake(struct spacemit_gpio *sg,
					  unsigned int pin)
{
	regmap_update_bits(sg->rm_mfpr, pin * sizeof(u32),
			   SPACEMIT_MFPR_EDGE_MASK, SPACEMIT_MFPR_EDGE_CLEAR);
}

/* Arm MFPR pad edge-detect wake on the requested edges for a pin. */
static void spacemit_gpio_arm_pad_wake(struct spacemit_gpio *sg,
				       unsigned int pin,
				       bool rising, bool falling)
{
	u32 edges = 0;

	if (rising)
		edges |= SPACEMIT_MFPR_EDGE_RISE;
	if (falling)
		edges |= SPACEMIT_MFPR_EDGE_FALL;
	if (!edges)
		return;

	/* Clear any stale latch first, then release PAD_EDGE_CLEAR to arm. */
	regmap_update_bits(sg->rm_mfpr, pin * sizeof(u32),
			   SPACEMIT_MFPR_EDGE_MASK,
			   edges | SPACEMIT_MFPR_EDGE_CLEAR);
	regmap_update_bits(sg->rm_mfpr, pin * sizeof(u32),
			   SPACEMIT_MFPR_EDGE_MASK, edges);
}

/* Restore normal GPIO edge detection for a pin after pad-wake disarm. */
static void spacemit_gpio_restore_bank_edge(struct spacemit_gpio_bank *gb,
					    u32 bit)
{
	const struct spacemit_gpio_reg_offsets *regs = gb->sg->data->reg_offsets;

	if (!(gb->irq_mask & bit))
		return;

	if (gb->irq_rising_edge & bit)
		regmap_write(gb->sg->rm_gpio, gb->bank_offset + regs->gsrer, bit);
	if (gb->irq_falling_edge & bit)
		regmap_write(gb->sg->rm_gpio, gb->bank_offset + regs->gsfer, bit);
}

/* Drain latched pad-wake events from rm_gpio_edge and dispatch armed lines. */
static bool spacemit_gpio_process_pad_wake(struct spacemit_gpio *sg)
{
	bool handled = false;
	unsigned int i;

	guard(mutex)(&sg->dispatch_lock);

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		struct spacemit_gpio_bank *gb = &sg->sgb[i];
		unsigned long pending;
		u32 edge = 0, n;

		/*
		 * rm_gpio_edge is a read-only summary of per-pin MFPR edge
		 * latches; asserting SPACEMIT_MFPR_EDGE_CLEAR in rm_mfpr is
		 * what clears the latched status and deasserts wake_irq.
		 */
		regmap_read(sg->rm_gpio_edge, i * sizeof(u32), &edge);
		if (!edge)
			continue;

		pending = edge;
		for_each_set_bit(n, &pending, SPACEMIT_NR_GPIOS_PER_BANK) {
			unsigned int pin = i * SPACEMIT_NR_GPIOS_PER_BANK + n;
			u32 bit = BIT(n);
			bool dispatch = false;

			/*
			 * Always clear the pad latch first so MFPR detection is
			 * off before normal GPIO edge detection is restored and
			 * so wake_irq deasserts even for unarmed pins.
			 */
			scoped_guard(raw_spinlock_irqsave, &sg->wake_lock) {
				spacemit_gpio_disarm_pad_wake(sg, pin);
				if (gb->irq_wake_armed & bit) {
					gb->irq_wake_armed &= ~bit;
					spacemit_gpio_restore_bank_edge(gb, bit);
					dispatch = true;
				}
			}
			handled = true;

			if (dispatch) {
				unsigned int virq = irq_find_mapping(sg->gc.irq.domain, pin);

				if (virq)
					handle_nested_irq(virq);
			}
		}
	}

	return handled;
}

static irqreturn_t spacemit_gpio_wake_irq_handler(int irq, void *dev_id)
{
	struct spacemit_gpio *sg = dev_id;

	return spacemit_gpio_process_pad_wake(sg) ? IRQ_HANDLED : IRQ_NONE;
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

	guard(raw_spinlock_irqsave)(&gb->sg->wake_lock);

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

	guard(raw_spinlock_irqsave)(&gb->sg->wake_lock);

	gb->irq_mask |= bit;

	if (!(gb->irq_wake_armed & bit)) {
		if (gb->irq_rising_edge & bit)
			regmap_write(gb->sg->rm_gpio,
				     gb->bank_offset + gb->sg->data->reg_offsets->gsrer,
				     bit);

		if (gb->irq_falling_edge & bit)
			regmap_write(gb->sg->rm_gpio,
				     gb->bank_offset + gb->sg->data->reg_offsets->gsfer,
				     bit);
	}

	regmap_write(gb->sg->rm_gpio,
		     gb->bank_offset + gb->sg->data->reg_offsets->gapmask,
		     gb->irq_mask);
}

static int spacemit_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);

	guard(raw_spinlock_irqsave)(&gb->sg->wake_lock);

	if ((gb->irq_wake_mask & bit) && !(type & IRQ_TYPE_EDGE_BOTH))
		return -EINVAL;

	if (type & IRQ_TYPE_EDGE_RISING) {
		gb->irq_rising_edge |= bit;
		if (!(gb->irq_wake_armed & bit))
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
		if (!(gb->irq_wake_armed & bit))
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

static int spacemit_gpio_irq_set_wake(struct irq_data *d, unsigned int on)
{
	u32 bit;
	struct spacemit_gpio_bank *gb = spacemit_gpio_irqd_to_bank(d, &bit);
	struct spacemit_gpio *sg = gb->sg;
	int ret;

	/* MFPR pad wake hardware only supports edge detection. */
	if (on && !(irqd_get_trigger_type(d) & IRQ_TYPE_EDGE_BOTH))
		return -EINVAL;

	ret = irq_set_irq_wake(sg->wake_irq, on);
	if (ret)
		return ret;

	guard(raw_spinlock_irqsave)(&sg->wake_lock);

	if (on)
		gb->irq_wake_mask |= bit;
	else
		gb->irq_wake_mask &= ~bit;

	return 0;
}

static const struct irq_chip spacemit_gpio_chip = {
	.name		= "spacemit-gpio-irqchip",
	.irq_ack	= spacemit_gpio_irq_ack,
	.irq_mask	= spacemit_gpio_irq_mask,
	.irq_unmask	= spacemit_gpio_irq_unmask,
	.irq_set_type	= spacemit_gpio_irq_set_type,
	.irq_print_chip	= spacemit_gpio_irq_print_chip,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_SKIP_SET_WAKE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static const struct irq_chip spacemit_gpio_wake_chip = {
	.name		= "spacemit-gpio-wake-irqchip",
	.irq_ack	= spacemit_gpio_irq_ack,
	.irq_mask	= spacemit_gpio_irq_mask,
	.irq_unmask	= spacemit_gpio_irq_unmask,
	.irq_set_type	= spacemit_gpio_irq_set_type,
	.irq_set_wake	= spacemit_gpio_irq_set_wake,
	.irq_print_chip	= spacemit_gpio_irq_print_chip,
	.flags		= IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

/*
 * Only meaningful for the per-bank chips, where each bank is a separate
 * gpio_chip that a DT phandle can name. It is deliberately not installed on
 * the unified ACPI chip: there is a single chip covering all banks, so no
 * instance to select. Were it installed, the comparison below could never
 * match &sg->gc and would silently reject every lookup.
 */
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

static void spacemit_gpio_cleanup_wake(void *data)
{
	struct spacemit_gpio *sg = data;
	unsigned int i, n;

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		struct spacemit_gpio_bank *gb = &sg->sgb[i];
		unsigned long wake_mask;

		scoped_guard(raw_spinlock_irqsave, &sg->wake_lock) {
			wake_mask = gb->irq_wake_mask;
			gb->irq_wake_mask = 0;
			gb->irq_wake_armed = 0;
		}

		for_each_set_bit(n, &wake_mask, SPACEMIT_NR_GPIOS_PER_BANK) {
			spacemit_gpio_disarm_pad_wake(sg,
						      i * SPACEMIT_NR_GPIOS_PER_BANK + n);
			irq_set_irq_wake(sg->wake_irq, 0);
		}
	}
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
	gpio_irq_chip_set_chip(girq, sg->wake_irq > 0 ?
			       &spacemit_gpio_wake_chip : &spacemit_gpio_chip);

	if (sg->wake_irq > 0) {
		ret = devm_add_action_or_reset(dev, spacemit_gpio_cleanup_wake, sg);
		if (ret)
			return ret;
	}

	/*
	 * gpiochip_get_data() returns this for every offset; the per-offset
	 * bank is resolved from sg in spacemit_gpio_resolve().
	 *
	 * Unlike the per-bank chips this deliberately does not mark the domain
	 * with DOMAIN_BUS_WIRED: that token exists to select the DT three-cell
	 * form in gpiochip_irq_select(), and there is neither a bank to select
	 * nor a three-cell form here.
	 */
	ret = devm_gpiochip_add_data(dev, gc, &sg->sgb[0]);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL,
					spacemit_gpio_irq_handler_unified,
					IRQF_ONESHOT | IRQF_SHARED,
					gc->label, sg);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to register IRQ\n");

	if (sg->wake_irq > 0) {
		ret = devm_request_threaded_irq(dev, sg->wake_irq, NULL,
						spacemit_gpio_wake_irq_handler,
						IRQF_ONESHOT | IRQF_SHARED,
						"spacemit-gpio-wake", sg);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to register wake IRQ\n");
	}

	return 0;
}

static int spacemit_gpio_add_bank(struct spacemit_gpio *sg,
				  int index, int irq)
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

	gpio_irq_chip_set_chip(girq, &spacemit_gpio_chip);

	spacemit_gpio_init_bank_hw(gb);

	ret = devm_request_threaded_irq(dev, irq, NULL,
					spacemit_gpio_irq_handler,
					IRQF_ONESHOT | IRQF_SHARED,
					gb->chip.gc.label, gb);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to register IRQ\n");

	ret = devm_gpiochip_add_data(dev, gc, gb);
	if (ret)
		return ret;

	/* Distuingish IRQ domain, for selecting threecells mode */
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
	int i, irq, ret, wake_irq;

	sg = devm_kzalloc(dev, sizeof(*sg), GFP_KERNEL);
	if (!sg)
		return -ENOMEM;

	sg->dev = dev;
	sg->unified = has_acpi_companion(dev);
	raw_spin_lock_init(&sg->wake_lock);
	ret = devm_mutex_init(dev, &sg->dispatch_lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, sg);

	data = device_get_match_data(dev);
	if (!data)
		return dev_err_probe(dev, -EINVAL, "Unsupported compatible\n");

	sg->data = data;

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
		struct resource *res;

		/*
		 * The edge-detect and MFPR windows plus the secondary wake IRQ
		 * are optional so older firmware that omits them still probes.
		 */
		res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
		if (res) {
			base = devm_ioremap_resource(dev, res);
			if (IS_ERR(base))
				return dev_err_probe(dev, PTR_ERR(base),
						     "Failed to ioremap gpio edge registers\n");

			sg->rm_gpio_edge = devm_regmap_init_mmio(dev, base,
								 &spacemit_gpio_regmap_config);
			if (IS_ERR(sg->rm_gpio_edge))
				return dev_err_probe(dev, PTR_ERR(sg->rm_gpio_edge),
						     "Failed to init gpio edge regmap\n");
		}

		res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
		if (res) {
			base = devm_ioremap_resource(dev, res);
			if (IS_ERR(base))
				return dev_err_probe(dev, PTR_ERR(base),
						     "Failed to ioremap mfpr registers\n");

			sg->rm_mfpr = devm_regmap_init_mmio(dev, base,
							    &spacemit_gpio_regmap_config);
			if (IS_ERR(sg->rm_mfpr))
				return dev_err_probe(dev, PTR_ERR(sg->rm_mfpr),
						     "Failed to init mfpr regmap\n");
		}

		if (sg->rm_gpio_edge && sg->rm_mfpr) {
			wake_irq = platform_get_irq_optional(pdev, 1);

			if (wake_irq < 0 && wake_irq != -ENXIO)
				return wake_irq;
			if (wake_irq > 0)
				sg->wake_irq = wake_irq;
		}
	} else {
		sg->rm_gpio_edge = syscon_regmap_lookup_by_phandle(np, "syscon-gpio-edge");
		if (IS_ERR(sg->rm_gpio_edge))
			return dev_err_probe(dev, PTR_ERR(sg->rm_gpio_edge),
					     "Failed to get gpio edge regmap\n");
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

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
		ret = spacemit_gpio_add_bank(sg, i, irq);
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

/* Arm MFPR pad wake for all wake-enabled GPIO lines on system suspend. */
static int spacemit_gpio_suspend_noirq(struct device *dev)
{
	struct spacemit_gpio *sg = dev_get_drvdata(dev);
	unsigned int i, n;

	if (sg->wake_irq <= 0)
		return 0;

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		const struct spacemit_gpio_reg_offsets *regs = sg->data->reg_offsets;
		struct spacemit_gpio_bank *gb = &sg->sgb[i];
		unsigned long wake_mask;

		guard(raw_spinlock_irqsave)(&sg->wake_lock);
		wake_mask = gb->irq_wake_mask &
			    (gb->irq_rising_edge | gb->irq_falling_edge);
		gb->irq_wake_armed = wake_mask;
		if (!wake_mask)
			continue;

		/*
		 * Disable normal GPIO edge latching before arming MFPR pad
		 * wake so both edge detectors are never enabled together.
		 */
		regmap_write(sg->rm_gpio, gb->bank_offset + regs->gcrer, wake_mask);
		regmap_write(sg->rm_gpio, gb->bank_offset + regs->gcfer, wake_mask);

		for_each_set_bit(n, &wake_mask, SPACEMIT_NR_GPIOS_PER_BANK) {
			u32 bit = BIT(n);

			spacemit_gpio_arm_pad_wake(sg,
						   i * SPACEMIT_NR_GPIOS_PER_BANK + n,
						   gb->irq_rising_edge & bit,
						   gb->irq_falling_edge & bit);
		}
	}

	return 0;
}

/* Drain pending wake events and disarm MFPR pad wake latches on resume. */
static int spacemit_gpio_resume_early(struct device *dev)
{
	struct spacemit_gpio *sg = dev_get_drvdata(dev);
	unsigned int i, n;

	if (sg->wake_irq <= 0)
		return 0;

	/*
	 * Drain any latched wake event that has not yet entered the threaded
	 * wake_irq handler, then wait for any in-flight handler to finish.
	 */
	spacemit_gpio_process_pad_wake(sg);
	synchronize_irq(sg->wake_irq);

	for (i = 0; i < SPACEMIT_NR_BANKS; i++) {
		struct spacemit_gpio_bank *gb = &sg->sgb[i];
		unsigned long armed;

		guard(raw_spinlock_irqsave)(&sg->wake_lock);
		armed = gb->irq_wake_armed;
		gb->irq_wake_armed = 0;

		for_each_set_bit(n, &armed, SPACEMIT_NR_GPIOS_PER_BANK) {
			spacemit_gpio_disarm_pad_wake(sg,
						      i * SPACEMIT_NR_GPIOS_PER_BANK + n);
			spacemit_gpio_restore_bank_edge(gb, BIT(n));
		}
	}

	return 0;
}

static const struct dev_pm_ops spacemit_gpio_pm_ops = {
	.suspend_noirq = pm_sleep_ptr(spacemit_gpio_suspend_noirq),
	.resume_early = pm_sleep_ptr(spacemit_gpio_resume_early),
};

static struct platform_driver spacemit_gpio_driver = {
	.probe		= spacemit_gpio_probe,
	.driver		= {
		.name	= "spacemit-gpio",
		.of_match_table = spacemit_gpio_dt_ids,
		.acpi_match_table = ACPI_PTR(spacemit_gpio_acpi_match),
		.pm = pm_sleep_ptr(&spacemit_gpio_pm_ops),
	},
};
module_platform_driver(spacemit_gpio_driver);

MODULE_AUTHOR("Yixun Lan <dlan@gentoo.org>");
MODULE_DESCRIPTION("GPIO driver for SpacemiT K1/K3 SoC");
MODULE_LICENSE("GPL");
