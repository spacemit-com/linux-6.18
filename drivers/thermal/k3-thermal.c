// SPDX-License-Identifier: GPL-2.0-only

#include <linux/cpufreq.h>
#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/of_device.h>
#include <linux/property.h>
#include <linux/thermal.h>
#include <linux/reset.h>
#include <linux/nvmem-consumer.h>
#include <linux/slab.h>
#include <linux/units.h>
#include "thermal_hwmon.h"
#include "k3-thermal.h"

#ifdef CONFIG_ACPI
/* This context may outlive unbind, but never owns the sensor's MMIO. */
struct k3_thermal_acpi {
	struct kref ref;
	struct device *dev;
	struct acpi_device *adev;
	struct k3_thermal_sensor *sensor;
	/* Scan takes this after the ACPI scan lock; unbind never takes both. */
	struct mutex lock;
	struct list_head node;
	struct delayed_work scan_work;
	acpi_handle zones_handle;
	unsigned int ready_retries;
	bool zones_ready;
	bool stopping;
};

/* A callback's opaque ACPI identity must not point at devres-owned storage. */
static LIST_HEAD(k3_thermal_regions);
static DEFINE_MUTEX(k3_thermal_regions_lock);
/* Serialize handler reuse/publication against an older bind's teardown. */
static DEFINE_MUTEX(k3_thermal_handler_lock);
static void k3_thermal_restart_scan(struct k3_thermal_sensor *s);
#endif

static int k3_thermal_read_trim(struct device *dev, const char *name,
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
	ret = device_property_read_u32_array(dev, "sensor_range", s->sr, 2);
	if (ret) {
		dev_err(dev, "get sensor range error: %d\n", ret);
		return ret;
	}

	if (s->sr[0] > s->sr[1] || s->sr[1] >= MAX_SENSOR_NUMBER) {
		dev_err(dev, "invalid sensor range %u-%u\n", s->sr[0], s->sr[1]);
		return -EINVAL;
	}

	ret = device_property_read_u32_array(dev, "tsensor_map", tsensor_map,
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
	/* Prefer the primary trim, then the legacy fallback cell. */
	ret = k3_thermal_read_trim(dev, "soc_rtemp_trim", &vref_trim);
	if (ret)
		return ret;
	if (vref_trim >= 8)
		dev_info(dev, "read primary soc_rtemp_trim: 0x%02x\n",
			 vref_trim);

	if (vref_trim < 8) {
		ret = k3_thermal_read_trim(dev, "soc_rtemp_trim1", &vref_trim);
		if (ret)
			return ret;
		if (vref_trim >= 8)
			dev_info(dev,
				 "read fallback soc_rtemp_trim1: 0x%02x\n",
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
	if (desc->ks->suspended || !desc->ks->sensors_enabled) {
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

#ifdef CONFIG_ACPI
static int k3_thermal_suspend(struct device *dev)
{
	struct k3_thermal_sensor *s = dev_get_drvdata(dev);

	if (!s->acpi)
		return 0;

	mutex_lock(&s->region_lock);
	/* A health generation must not combine pre- and post-sleep samples. */
	s->sample_mask = 0;
	s->sample_start = 0;
	mutex_lock(&s->lock);
	s->suspended = true;
	if (s->sensors_enabled) {
		s->sensors_enabled = false;
		writel(readl(s->base + REG_TSEN_LITE_CFG) & ~BIT_TSEN_EN,
		       s->base + REG_TSEN_LITE_CFG);
	}
	mutex_unlock(&s->lock);
	mutex_unlock(&s->region_lock);

	return 0;
}

static int k3_thermal_resume(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct k3_thermal_sensor *s = platform_get_drvdata(pdev);
	int ret;

	if (!s->acpi)
		return 0;

	/* ACPI restores gates/reset; restore only TSEN's local configuration. */
	mutex_lock(&s->region_lock);
	ret = init_sensors(pdev);
	if (ret) {
		mutex_unlock(&s->region_lock);
		return ret;
	}

	enable_sensors(pdev);
	mutex_lock(&s->lock);
	s->suspended = false;
	mutex_unlock(&s->lock);
	mutex_unlock(&s->region_lock);
	k3_thermal_restart_scan(s);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(k3_thermal_pm_ops, k3_thermal_suspend,
				 k3_thermal_resume);
#endif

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

#ifdef CONFIG_ACPI
static int k3_thermal_match_nvmem(struct device *dev, const void *data)
{
	return dev->parent == data;
}

static void k3_thermal_remove_lookup(void *data)
{
	nvmem_del_cell_lookups(data, 1);
}

/* Resolve firmware references before using NVMEM's non-DT cell lookup API. */
static int k3_thermal_add_lookup(struct device *dev, const char *property,
				 const char *cell_name)
{
	struct nvmem_cell_lookup *lookup;
	struct fwnode_handle *fwnode;
	struct nvmem_device *nvmem;
	struct nvmem_cell *cell;
	struct device *supplier;
	int ret;

	fwnode = fwnode_find_reference(dev_fwnode(dev), property, 0);
	if (IS_ERR(fwnode))
		return dev_err_probe(dev, PTR_ERR(fwnode),
				     "invalid %s reference\n", property);
	supplier = bus_find_device_by_fwnode(&platform_bus_type, fwnode);
	fwnode_handle_put(fwnode);
	if (!supplier)
		return -EPROBE_DEFER;

	if (!device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		ret = -EINVAL;
		goto put_supplier;
	}
	if (!device_is_bound(supplier)) {
		ret = -EPROBE_DEFER;
		goto put_supplier;
	}
	nvmem = nvmem_device_find(supplier, k3_thermal_match_nvmem);
	if (IS_ERR_OR_NULL(nvmem)) {
		ret = nvmem ? PTR_ERR(nvmem) : -EOPNOTSUPP;
		/* Required suppliers publish NVMEM before completing their probe. */
		if (ret == -EPROBE_DEFER && device_is_bound(supplier))
			ret = dev_err_probe(dev, -ENODEV,
					    "%s supplier has no NVMEM provider\n",
					    property);
		goto put_supplier;
	}
	lookup = devm_kzalloc(dev, sizeof(*lookup), GFP_KERNEL);
	if (!lookup) {
		ret = -ENOMEM;
		goto put_nvmem;
	}
	lookup->nvmem_name =
		devm_kstrdup(dev, nvmem_dev_name(nvmem), GFP_KERNEL);
	if (!lookup->nvmem_name) {
		ret = -ENOMEM;
		goto put_nvmem;
	}
	lookup->dev_id = dev_name(dev);
	lookup->cell_name = cell_name;
	lookup->con_id = cell_name;
	nvmem_add_cell_lookups(lookup, 1);
	ret = devm_add_action_or_reset(dev, k3_thermal_remove_lookup, lookup);
	if (ret)
		goto put_nvmem;

	/* Missing cells are a broken ACPI contract, not optional calibration. */
	cell = nvmem_cell_get(dev, cell_name);
	if (IS_ERR(cell))
		ret = PTR_ERR(cell);
	else
		nvmem_cell_put(cell);
put_nvmem:
	nvmem_device_put(nvmem);
put_supplier:
	put_device(supplier);
	return ret;
}

static int k3_thermal_prepare_nvmem(struct device *dev)
{
	int ret;

	ret = k3_thermal_add_lookup(dev, "spacemit,trim-primary",
				    "soc_rtemp_trim");
	if (ret)
		return ret;
	return k3_thermal_add_lookup(dev, "spacemit,trim-fallback",
				     "soc_rtemp_trim1");
}

/* K3-private, read-only ABI: version at 0, then eight 64-bit channel slots. */
#define K3_TSEN_SPACE_ID 0x80
#define K3_TSEN_ABI_VERSION 1
#define K3_TSEN_CHANNEL_BASE 8
#define K3_TSEN_CHANNEL_SIZE 8
#define K3_TSEN_READY_RETRIES 30

/* The registry lock also drains callbacks before their sensor is detached. */
static struct k3_thermal_acpi *k3_thermal_find_region(void *context)
{
	struct k3_thermal_acpi *data;

	list_for_each_entry(data, &k3_thermal_regions, node)
		if (data->adev == context)
			return data;
	return NULL;
}

static acpi_status k3_thermal_region(u32 function,
				     acpi_physical_address address, u32 bits,
				     u64 *value, void *context,
				     void *region_context)
{
	struct k3_thermal_acpi *data;
	struct k3_thermal_sensor *s;
	acpi_status status = AE_BAD_PARAMETER;
	unsigned int channel;
	int ret, temp;

	mutex_lock(&k3_thermal_regions_lock);
	data = k3_thermal_find_region(context);
	if (!data) {
		status = AE_NOT_EXIST;
		goto out;
	}
	s = data->sensor;
	if (function != ACPI_READ)
		goto out;
	if (!address && bits == 32) {
		*value = K3_TSEN_ABI_VERSION;
		status = AE_OK;
		goto out;
	}
	if (bits != 64 || address < K3_TSEN_CHANNEL_BASE ||
	    address >= K3_TSEN_CHANNEL_BASE +
			       MAX_SENSOR_NUMBER * K3_TSEN_CHANNEL_SIZE ||
	    (address - K3_TSEN_CHANNEL_BASE) % K3_TSEN_CHANNEL_SIZE)
		goto out;
	channel = (address - K3_TSEN_CHANNEL_BASE) / K3_TSEN_CHANNEL_SIZE;

	mutex_lock(&s->region_lock);
	if (!s->tsen_enable_map[channel]) {
		mutex_unlock(&s->region_lock);
		goto out;
	}
	ret = k3_thermal_read_temp(&s->sdesc[channel], &temp);
	if (ret || temp < -273150) {
		s->sample_mask = 0;
		mutex_unlock(&s->region_lock);
		status = AE_ERROR;
		goto out;
	}
	/* This fixed freshness window is not proof of a governor decision. */
	if (!s->sample_mask || time_after(jiffies, s->sample_start + HZ)) {
		s->sample_mask = 0;
		s->sample_start = jiffies;
	}
	s->sample_mask |= BIT(channel) & s->enabled_mask;
	*value = millicelsius_to_deci_kelvin(temp);
	if (s->sample_mask == s->enabled_mask) {
		if (!++s->sample_generation)
			s->sample_generation++;
		*value |= (u64)s->sample_generation << 32;
		s->sample_mask = 0;
	}
	mutex_unlock(&s->region_lock);

	dev_dbg(s->dev, "OpRegion channel %u: %d mC\n", channel, temp);
	status = AE_OK;
out:
	mutex_unlock(&k3_thermal_regions_lock);
	return status;
}

static acpi_status k3_thermal_ready(struct k3_thermal_acpi *data, bool ready,
				    unsigned long long *result)
{
	union acpi_object arg = { .type = ACPI_TYPE_INTEGER };
	struct acpi_object_list args = { .count = 1, .pointer = &arg };

	arg.integer.value = ready;
	return acpi_evaluate_integer(data->adev->handle, "TRDY", &args,
				     result);
}

/* Caller holds the scan lock; trim even a partially enumerated subtree. */
static void k3_thermal_hide_zones(struct k3_thermal_acpi *data)
{
	struct acpi_device *zones;
	unsigned long long ready;
	acpi_status status;

	if (!data->zones_ready)
		return;

	status = k3_thermal_ready(data, false, &ready);
	if (ACPI_FAILURE(status))
		dev_err(data->dev, "failed to clear thermal readiness: %s\n",
			acpi_format_exception(status));
	data->zones_ready = false;
	zones = acpi_fetch_acpi_dev(data->zones_handle);
	if (zones)
		acpi_bus_trim(zones);
}

static void k3_thermal_release_acpi(struct kref *ref)
{
	struct k3_thermal_acpi *data = container_of(ref, struct k3_thermal_acpi, ref);

	acpi_dev_put(data->adev);
	put_device(data->dev);
	kfree(data);
	module_put(THIS_MODULE);
}

/* Each queued execution holds one reference, including deferred teardown. */
static void k3_thermal_queue_scan(struct k3_thermal_acpi *data,
				  unsigned long delay)
{
	kref_get(&data->ref);
	if (mod_delayed_work(system_freezable_wq, &data->scan_work, delay))
		kref_put(&data->ref, k3_thermal_release_acpi);
}

static void k3_thermal_restart_scan(struct k3_thermal_sensor *s)
{
	struct k3_thermal_acpi *data = s->acpi_data;

	if (!data)
		return;
	mutex_lock(&data->lock);
	if (!data->stopping) {
		data->ready_retries = 0;
		k3_thermal_queue_scan(data, 0);
	}
	mutex_unlock(&data->lock);
}

struct k3_thermal_native_devices {
	unsigned int zones;
	bool fan;
};

static int k3_thermal_check_native(struct acpi_device *adev, void *arg)
{
	struct k3_thermal_native_devices *devices = arg;
	struct device *dev = &adev->dev;

	if (adev->device_type == ACPI_BUS_TYPE_THERMAL) {
		devices->zones++;
	} else if (!strcmp(acpi_device_hid(adev), "PNP0C0B")) {
		devices->fan = true;
		/* ACPI fan binds to its physical platform device, unlike zones. */
		dev = acpi_get_first_physical_node(adev);
	} else {
		return 0;
	}
	return dev && device_is_bound(dev) ? 0 : -EAGAIN;
}

static int k3_thermal_check_zones(struct k3_thermal_acpi *data)
{
	struct k3_thermal_native_devices devices = {};
	struct acpi_device *zones = acpi_fetch_acpi_dev(data->zones_handle);
	int ret;

	if (!zones)
		return -EAGAIN;
	ret = acpi_dev_for_each_child(zones, k3_thermal_check_native, &devices);
	if (ret)
		return ret;
	if (devices.zones != hweight32(data->sensor->enabled_mask) || !devices.fan)
		return -EAGAIN;
	return 0;
}

static void k3_thermal_scan_work(struct work_struct *work)
{
	struct k3_thermal_acpi *data = container_of(to_delayed_work(work),
							 struct k3_thermal_acpi, scan_work);
	struct k3_thermal_sensor *s;
	unsigned long long ready;
	acpi_status status;
	int i, ret, temp;

	/* Never hold data->lock while waiting for the initial scan to finish. */
	acpi_scan_lock_acquire();
	mutex_lock(&data->lock);
	if (data->stopping) {
		struct acpi_device *zones;
		bool replaced;

		mutex_lock(&k3_thermal_handler_lock);
		mutex_lock(&k3_thermal_regions_lock);
		replaced = k3_thermal_find_region(data->adev);
		mutex_unlock(&k3_thermal_regions_lock);
		/* A later bind owns the subtree now; do not trim its devices. */
		if (!replaced) {
			if (ACPI_SUCCESS(acpi_get_handle(data->adev->handle, "TZON",
							 &data->zones_handle))) {
				zones = acpi_fetch_acpi_dev(data->zones_handle);
				if (zones)
					acpi_bus_trim(zones);
			}
			/* Native AML callers have drained before handler removal. */
			acpi_remove_address_space_handler(data->adev->handle,
							  K3_TSEN_SPACE_ID, k3_thermal_region);
		}
		mutex_unlock(&k3_thermal_handler_lock);
		data->zones_ready = false;
		goto out;
	}
	s = data->sensor;
	/* Only channels covered by native thermal zones gate their readiness. */
	mutex_lock(&s->region_lock);
	for (i = 0; i < MAX_SENSOR_NUMBER; i++) {
		if (!(s->enabled_mask & BIT(i)))
			continue;
		ret = k3_thermal_read_temp(&s->sdesc[i], &temp);
		if (ret || temp < -273150) {
			mutex_unlock(&s->region_lock);
			if (ret == -EAGAIN)
				goto retry;
			dev_err(data->dev, "initial temperature read failed: %d\n",
				ret ?: -ERANGE);
			goto out;
		}
	}
	/* The worker's own validation is not an OSPM sampling generation. */
	s->sample_mask = 0;
	mutex_unlock(&s->region_lock);

	status = k3_thermal_ready(data, true, &ready);
	if (ACPI_FAILURE(status)) {
		dev_err(data->dev, "thermal readiness failed: %s\n",
			acpi_format_exception(status));
		goto out;
	}
	if (!ready)
		goto retry;
	if (ready != 1) {
		dev_err(data->dev, "incompatible EC thermal ABI\n");
		goto out;
	}
	data->zones_ready = true;
	ret = acpi_bus_scan(data->zones_handle);
	if (!ret)
		ret = k3_thermal_check_zones(data);
	if (!ret) {
		data->ready_retries = 0;
		goto out;
	}
	/* Scan success alone does not mean every native driver registered. */
	k3_thermal_hide_zones(data);
retry:
	if (data->ready_retries < K3_TSEN_READY_RETRIES &&
	    ++data->ready_retries == K3_TSEN_READY_RETRIES)
		dev_warn(data->dev, "thermal dependencies unavailable; retrying slowly\n");
	k3_thermal_queue_scan(data, data->ready_retries < K3_TSEN_READY_RETRIES ?
			       HZ : 30 * HZ);
out:
	mutex_unlock(&data->lock);
	acpi_scan_lock_release();
	kref_put(&data->ref, k3_thermal_release_acpi);
}

static void k3_thermal_unpublish(struct k3_thermal_acpi *data)
{
	mutex_lock(&k3_thermal_regions_lock);
	list_del_init(&data->node);
	data->sensor = NULL;
	mutex_unlock(&k3_thermal_regions_lock);
}

static void k3_thermal_remove_region(void *arg)
{
	struct k3_thermal_acpi *data = arg;
	unsigned long long ready;

	mutex_lock(&data->lock);
	data->stopping = true;
	/* Drain MMIO callbacks before devres can release the sampling storage. */
	k3_thermal_unpublish(data);
	if (data->zones_ready)
		k3_thermal_ready(data, false, &ready);
	/* Removal may hold the scan lock. Only the retained context can wait. */
	k3_thermal_queue_scan(data, 0);
	mutex_unlock(&data->lock);
	kref_put(&data->ref, k3_thermal_release_acpi);
}

static int k3_thermal_register_acpi(struct k3_thermal_sensor *s)
{
	struct k3_thermal_acpi *data;
	acpi_status status;
	u32 mask;
	int ret;

	ret = device_property_read_u32(s->dev, "spacemit,thermal-zone-mask",
				       &mask);
	if (ret || !mask || (mask & ~s->enabled_mask))
		return ret ? ret : -EINVAL;
	s->enabled_mask = mask;
	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	/* ACPI callbacks and deferred teardown must not outlive module text. */
	if (!try_module_get(THIS_MODULE)) {
		kfree(data);
		return -ENODEV;
	}
	kref_init(&data->ref);
	data->dev = get_device(s->dev);
	data->adev = acpi_dev_get(ACPI_COMPANION(s->dev));
	data->sensor = s;
	mutex_init(&data->lock);
	INIT_LIST_HEAD(&data->node);
	INIT_DELAYED_WORK(&data->scan_work, k3_thermal_scan_work);
	status = acpi_get_handle(data->adev->handle, "TZON", &data->zones_handle);
	if (ACPI_FAILURE(status)) {
		ret = -ENODEV;
		goto put_data;
	}
	mutex_lock(&k3_thermal_handler_lock);
	mutex_lock(&k3_thermal_regions_lock);
	if (k3_thermal_find_region(data->adev)) {
		mutex_unlock(&k3_thermal_regions_lock);
		mutex_unlock(&k3_thermal_handler_lock);
		ret = -EBUSY;
		goto put_data;
	}
	list_add(&data->node, &k3_thermal_regions);
	mutex_unlock(&k3_thermal_regions_lock);
	status = acpi_install_address_space_handler(ACPI_HANDLE(s->dev),
						    K3_TSEN_SPACE_ID,
						    k3_thermal_region, NULL, data->adev);
	/* The previous bind's retained handler has this same stable identity. */
	if (ACPI_FAILURE(status) && status != AE_SAME_HANDLER) {
		ret = -EIO;
		dev_err(s->dev, "failed to install sampling handler: %s\n",
			acpi_format_exception(status));
		if (status == AE_ALREADY_EXISTS) {
			k3_thermal_unpublish(data);
			mutex_unlock(&k3_thermal_handler_lock);
			goto put_data;
		}
		/* A namespace walk can fail after publishing our new handler. */
		k3_thermal_remove_region(data);
		mutex_unlock(&k3_thermal_handler_lock);
		return ret;
	}
	mutex_unlock(&k3_thermal_handler_lock);
	s->acpi_data = data;
	ret = devm_add_action_or_reset(s->dev, k3_thermal_remove_region, data);
	if (ret)
		return ret;
	k3_thermal_queue_scan(data, 1);
	return 0;
put_data:
	kref_put(&data->ref, k3_thermal_release_acpi);
	return ret;
}
#else
static int k3_thermal_prepare_nvmem(struct device *dev)
{
	return -ENODEV;
}

static int k3_thermal_register_acpi(struct k3_thermal_sensor *s)
{
	return -ENODEV;
}
#endif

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

	s->acpi = has_acpi_companion(dev);
#ifdef CONFIG_ACPI
	if (s->acpi)
		mutex_init(&s->region_lock);
#endif

	ret = device_property_read_u32(dev, "temperature_offset",
				       &s->temp_offset);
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
	if (!s->acpi) {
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

		ret = devm_add_action_or_reset(dev, k3_thermal_disable_clk,
					       s->fclk);
		if (ret)
			return ret;

		s->bclk = devm_clk_get(dev, "bus");
		if (IS_ERR(s->bclk))
			return PTR_ERR(s->bclk);

		ret = clk_prepare_enable(s->bclk);
		if (ret)
			return ret;

		ret = devm_add_action_or_reset(dev, k3_thermal_disable_clk,
					       s->bclk);
		if (ret)
			return ret;
	}

	mutex_init(&s->lock);

	s->sdesc = (struct k3_thermal_sensor_desc *)devm_kzalloc(dev,
			sizeof(struct k3_thermal_sensor_desc) * MAX_SENSOR_NUMBER,
			GFP_KERNEL);
	if (!s->sdesc)
		return -ENOMEM;

	platform_set_drvdata(pdev, s);

	if (s->acpi) {
		ret = k3_thermal_prepare_nvmem(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to bind trim cells\n");
	}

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

	for (i = s->sr[0]; i <= s->sr[1]; i++) {
		s->sdesc[i].base = s->base;
		s->sdesc[i].index = i;
		s->sdesc[i].ks = s;
		s->sdesc[i].temp_offset = s->temp_offset;
		if (s->tsen_enable_map[i])
			s->enabled_mask |= BIT(i);
	}
	if (s->acpi)
		return k3_thermal_register_acpi(s);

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
		.pm = ACPI_PTR(pm_sleep_ptr(&k3_thermal_pm_ops)),
	},
	.probe	= k3_thermal_probe,
};

module_platform_driver(k3_thermal_driver);
