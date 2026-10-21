// SPDX-License-Identifier: GPL-2.0-only

#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/of_device.h>
#include <linux/thermal.h>
#include <linux/reset.h>
#include <linux/nvmem-consumer.h>
#include <linux/slab.h>
#include "thermal_hwmon.h"
#include "k3-thermal.h"

static int k3_thermal_read_dt_trim(struct device *dev, const char *name,
				   unsigned char *trim)
{
	struct nvmem_cell *cell;
	void *buf;
	size_t len;
	int ret;

	/* Calibration remains optional when the NVMEM framework is disabled. */
	if (!IS_ENABLED(CONFIG_NVMEM))
		return 0;

	cell = nvmem_cell_get(dev, name);
	if (IS_ERR(cell)) {
		ret = PTR_ERR(cell);
		if (ret == -ENOENT) {
			dev_dbg(dev, "NVMEM cell %s is not defined\n", name);
			return 0;
		}

		dev_err(dev, "failed to get NVMEM cell %s: %d\n", name, ret);
		return ret;
	}

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf)) {
		ret = PTR_ERR(buf);
		dev_err(dev, "failed to read NVMEM cell %s: %d\n", name, ret);
		return ret;
	}

	if (len)
		*trim = *(unsigned char *)buf;
	else
		dev_warn(dev, "NVMEM cell %s is empty\n", name);
	kfree(buf);

	return 0;
}

static int init_sensors(struct platform_device *pdev)
{
	int ret;
	unsigned int val;
	u8 vref_trim = 0;
	unsigned int tsensor_map[MAX_SENSOR_NUMBER];
	int i;
	struct k3_thermal_sensor *s = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	/* read the sensor range */
	ret = of_property_read_u32_array(dev->of_node, "sensor_range", s->sr, 2);
	if (ret) {
		dev_err(dev, "get sensor range error: %d\n", ret);
		return ret;
	}

	if (s->sr[0] > s->sr[1] || s->sr[1] >= MAX_SENSOR_NUMBER) {
		dev_err(dev, "invalid sensor range %u-%u\n", s->sr[0], s->sr[1]);
		return -EINVAL;
	}

	ret = of_property_read_u32_array(dev->of_node, "tsensor_map", tsensor_map,
					 s->sr[1] - s->sr[0] + 1);
	if (ret) {
		dev_err(dev, "failed to get definition of tsensor_map: %d\n", ret);
		return ret;
	}

	for (i = 0; i <= s->sr[1] - s->sr[0]; i++) {
		if (tsensor_map[i] > 1) {
			dev_err(dev, "invalid tsensor_map value %u for sensor %u\n",
				tsensor_map[i], s->sr[0] + i);
			return -EINVAL;
		}

		s->tsen_enable_map[s->sr[0] + i] = tsensor_map[i];
	}

	/* first: disable all the interrupts */
	writel(0xffffffff, s->base + REG_TSEN_LITE_INT_CLR);
	writel(0xffffffff, s->base + REG_TSEN_LITE_INT_ENB);

	/* select clk div 26M/4 */
	val = readl(s->base + REG_TSEN_LITE_CFG);
	val &= ~BITS_D_CK_DIV_SEL;
	val |= BITS_CK_DIV_SEL_DIV4;

	/* vref calibration: read from efuse */
	/* Try to read soc_rtemp_trim from efuse bank7 first */
	ret = k3_thermal_read_dt_trim(dev, "soc_rtemp_trim", &vref_trim);
	if (ret)
		return ret;
	if (vref_trim >= 8)
		dev_info(dev, "read soc_rtemp_trim from bank7: 0x%02x\n", vref_trim);

	if (vref_trim < 8) {
		ret = k3_thermal_read_dt_trim(dev, "soc_rtemp_trim1", &vref_trim);
		if (ret)
			return ret;
		if (vref_trim >= 8)
			dev_info(dev, "read soc_rtemp_trim1 from bank0: 0x%02x\n",
				 vref_trim);
	}

	if (vref_trim < 8) {
		vref_trim = CALIB_VREF_DEFAULT;
		dev_info(dev, "using default vref: 0x%02x\n", vref_trim);
	}

	/* Apply vref calibration value */
	val &= ~BITS_D_REG_VREF_CTRL;
	val |= ((vref_trim & 0xff) << BITS_D_REG_VREF_OFFSET);

	writel(val, s->base + REG_TSEN_LITE_CFG);

	return 0;
}

static void enable_sensors(struct platform_device *pdev)
{
	struct k3_thermal_sensor *s = platform_get_drvdata(pdev);

	mutex_lock(&s->lock);
	writel(readl(s->base + REG_TSEN_LITE_CFG) | BIT_TSEN_EN,
			s->base + REG_TSEN_LITE_CFG);
	s->sensors_enabled = true;
	mutex_unlock(&s->lock);
}

static void k3_thermal_disable_sensors(void *data)
{
	struct k3_thermal_sensor *s = data;

	mutex_lock(&s->lock);
	s->sensors_enabled = false;
	writel(readl(s->base + REG_TSEN_LITE_CFG) & ~BIT_TSEN_EN,
	       s->base + REG_TSEN_LITE_CFG);
	/* Complete the disable before a later devres action gates its clocks. */
	readl(s->base + REG_TSEN_LITE_CFG);
	mutex_unlock(&s->lock);
}

static void k3_thermal_disable_clk(void *data)
{
	clk_disable_unprepare(data);
}

static void k3_thermal_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int k3_thermal_read_temp(struct k3_thermal_sensor_desc *desc, int *temp)
{
	mutex_lock(&desc->ks->lock);
	if (!desc->ks->sensors_enabled) {
		mutex_unlock(&desc->ks->lock);
		return -EAGAIN;
	}
	if (!(readl(desc->base + REG_TSEN_LITE_CFG) & BIT_TSEN_EN)) {
		mutex_unlock(&desc->ks->lock);
		return -EIO;
	}
	/* select which sensor */
	writel(desc->index, desc->base + REG_TSEN_LITE_CFG2);
	msleep(1);
	*temp = readl(desc->base + REG_TSEN_LITE_TEMP_DATA);
	mutex_unlock(&desc->ks->lock);

	*temp &= BITS_TEMP_DATA;
	*temp /= TEMP_RAW_DATA_DIV;

	*temp -= desc->temp_offset;

	*temp *= 1000;

	return 0;
}

static int k3_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return k3_thermal_read_temp(thermal_zone_device_priv(tz), temp);
}

/**
 * static int k3_thermal_set_trips(struct thermal_zone_device *tz, int low, int high)
 * {
 *	int index;
 *	unsigned int temp;
 *	int over_thrsh = high;
 *	int under_thrsh = low;
 *	struct k3_thermal_sensor_desc *desc = (struct k3_thermal_sensor_desc *)tz->devdata;
 *
 *	index = desc - desc;
 *	writel(index, desc->base + REG_TSEN_LITE_CFG2);
 *
 *	over_thrsh /= 1000;
 *	over_thrsh += desc->temp_offset;
 *	over_thrsh *= TEMP_RAW_DATA_DIV;
 *
 *	temp = readl(desc->base + REG_TSEN_LITE_TEMP_THRESH);
 *	temp &= ~0xffff0000;
 *	temp |= (over_thrsh << TSEN_HIGH_THRESH_OFFSET);
 *	writel(temp, desc->base + REG_TSEN_LITE_TEMP_THRESH);
 *
 *	if (low < 0)
 *		under_thrsh = 0;
 *
 *	under_thrsh /= 1000;
 *	under_thrsh += desc->temp_offset;
 *	under_thrsh *= TEMP_RAW_DATA_DIV;
 *	temp = readl(desc->base + REG_TSEN_LITE_TEMP_THRESH);
 *	temp &= ~0xffff;
 *	temp |= (under_thrsh << TSEN_LOW_THRESH_OFFSET);
 *	writel(temp, desc->base + REG_TSEN_LITE_TEMP_THRESH);
 *
 *	return 0;
 * }
 */
static const struct thermal_zone_device_ops k3_of_thermal_ops = {
	.get_temp = k3_thermal_get_temp,
	/* .set_trips = k3_thermal_set_trips, */
};

/**
 * static irqreturn_t k3_thermal_irq_thread(int irq, void *data)
 * {
 *	struct k3_thermal_sensor_desc *desc = (struct k3_thermal_sensor_desc *)data;
 *
 *	thermal_zone_device_update(desc->tzd, THERMAL_EVENT_UNSPECIFIED);
 *
 *	return IRQ_HANDLED;
 * }
 */

static int k3_thermal_probe(struct platform_device *pdev)
{
	unsigned int value;
	int ret, i;
	struct resource *res;
	struct k3_thermal_sensor *s;
	struct device *dev = &pdev->dev;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->dev = dev;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	s->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(s->base))
		return PTR_ERR(s->base);

	ret = of_property_read_u32(dev->of_node, "temperature_offset", &s->temp_offset);
	if (ret) {
		dev_err(dev, "Get temperature_offset failed\n");
		return -EINVAL;
	}

/**
 *	s->irq = platform_get_irq(pdev, 0);
 *	if (s->irq < 0) {
 *		dev_err(dev, "failed to get irq number\n");
 *		return -EINVAL;
 *	}
 */
	s->resets = devm_reset_control_get_optional(&pdev->dev, NULL);
	if (IS_ERR(s->resets))
		return PTR_ERR(s->resets);

	if (s->resets) {
		ret = reset_control_deassert(s->resets);
		if (ret)
			return ret;

		ret = devm_add_action_or_reset(dev, k3_thermal_assert_reset,
					       s->resets);
		if (ret)
			return ret;
	}

	s->fclk = devm_clk_get(dev, "func");
	if (IS_ERR(s->fclk))
		return PTR_ERR(s->fclk);

	ret = clk_prepare_enable(s->fclk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, k3_thermal_disable_clk, s->fclk);
	if (ret)
		return ret;

	s->bclk = devm_clk_get(dev, "bus");
	if (IS_ERR(s->bclk))
		return PTR_ERR(s->bclk);

	ret = clk_prepare_enable(s->bclk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, k3_thermal_disable_clk, s->bclk);
	if (ret)
		return ret;

	mutex_init(&s->lock);

	s->sdesc = (struct k3_thermal_sensor_desc *)devm_kzalloc(dev,
			sizeof(struct k3_thermal_sensor_desc) * MAX_SENSOR_NUMBER,
			GFP_KERNEL);
	if (!s->sdesc)
		return -ENOMEM;

	platform_set_drvdata(pdev, s);

	/* initialize the sensors */
	ret = init_sensors(pdev);
	if (ret)
		return ret;

	/* enable the sensors & using auto mode */
	enable_sensors(pdev);
	ret = devm_add_action_or_reset(dev, k3_thermal_disable_sensors, s);
	if (ret)
		return ret;

	pr_debug("test cfg d_out_sel[26] and d_en_autozero[25]\n");
	value = readl(s->base);
	value |= ((1 << 25) | (1 << 26));
	writel(value, s->base);
	value = readl(s->base);
	pr_debug("cfg_val: 0x%x\n", value);
	value &= ~((1 << 25) | (1 << 26));
	writel(value, s->base);
	value = readl(s->base);
	pr_debug("cfg_val: 0x%x\n", value);

	/* then register the thermal zone */
	for (i = s->sr[0]; i <= s->sr[1]; ++i) {
		if (s->tsen_enable_map[i] == 0)
			continue;

		s->sdesc[i].base = s->base;
		s->sdesc[i].index = i;
		s->sdesc[i].ks = s;
		s->sdesc[i].temp_offset = s->temp_offset;
		s->sdesc[i].tzd = devm_thermal_of_zone_register(dev,
				i, s->sdesc + i, &k3_of_thermal_ops);
		if (IS_ERR(s->sdesc[i].tzd)) {
			ret = PTR_ERR(s->sdesc[i].tzd);
			dev_err(dev, "faild to register sensor id %d: %d\n",
					i, ret);
			return ret;
		}

		/* register the thermal sensor to hwmon */
		if (devm_thermal_add_hwmon_sysfs(dev, s->sdesc[i].tzd))
			dev_warn(dev, "Failed to add hwmon sysfs attributes\n");
	}

	return 0;
}

static const struct of_device_id of_k3_thermal_match[] = {
	{
		.compatible = "spacemit,k3-tsensor",
	},
	{ /* end */ }
};

MODULE_DEVICE_TABLE(of, of_k3_thermal_match);

static struct platform_driver k3_thermal_driver = {
	.driver = {
		.name		= "k3_thermal",
		.of_match_table = of_k3_thermal_match,
	},
	.probe	= k3_thermal_probe,
};

module_platform_driver(k3_thermal_driver);
