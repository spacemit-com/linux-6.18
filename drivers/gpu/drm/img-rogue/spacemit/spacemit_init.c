#if defined(SUPPORT_ION)
#include "ion_sys.h"
#endif /* defined(SUPPORT_ION) */

#if defined(SUPPORT_PDVFS)
#include "rgxpdvfs.h"
#endif

#include <linux/clkdev.h>
#include <linux/hardirq.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/version.h>
#include <linux/property.h>
#include <linux/acpi.h>
#if defined(CONFIG_POWERVR_THERMAL) && defined(SUPPORT_LINUX_DVFS)
#include <linux/thermal.h>
#include <linux/devfreq_cooling.h>
#endif
#include "power.h"
#include "sysconfig.h"
#include "spacemit_init.h"
#include "pvrsrv_device.h"
#include "syscommon.h"
#include <linux/clk-provider.h>
#include <linux/pm_runtime.h>
#include <linux/pm_opp.h>
#include <linux/reset.h>
#include "rgxdevice.h"

#if defined(SUPPORT_LINUX_DVFS) && !defined(NO_HARDWARE)
void stSetFrequency(IMG_HANDLE hSysData, IMG_UINT32 ui32Frequency)
{
	struct st_context *platform = hSysData;
	int ret = 0;

	if (!platform)
		panic("oops");

	if (!platform->gpu_clk || platform->firmware_managed) {
		PVR_DPF((PVR_DBG_VERBOSE,
			 "gpu clock frequency request ignored: no clk handle"));
		return;
	}

	mutex_lock(&platform->set_power_state);
	if (platform->bEnablePd)
		ret = clk_set_rate(platform->gpu_clk, ui32Frequency);
	if (!ret)
		platform->gpu_rate = ui32Frequency;
	mutex_unlock(&platform->set_power_state);
	PVR_DPF((PVR_DBG_VERBOSE, "gpu target frequency: %d", ui32Frequency));
	if (ret)
		PVR_DPF((PVR_DBG_ERROR, "failed to set gpu clock rate: %d", ret));
}

void stSetVoltage(IMG_HANDLE hSysData, IMG_UINT32 ui32Volt)
{
	struct st_context *platform = hSysData;

	if (!platform)
		panic("oops");
	PVR_DPF((PVR_DBG_VERBOSE, "entry %s", __func__));
}
#endif

#if defined(CONFIG_POWERVR_THERMAL) && defined(SUPPORT_LINUX_DVFS)

#define FALLBACK_STATIC_TEMPERATURE 55000

static u32 dynamic_coefficient;
static u32 static_coefficient;
static s32 ts[4];
static struct thermal_zone_device *gpu_tz;

static int model_real_power(struct devfreq *df, u32 *power, unsigned long freq, unsigned long voltage)
{
	int temperature;
	unsigned long temp;
	unsigned long temp_squared, temp_cubed, temp_scaling_factor;
	const unsigned long voltage_cubed = (voltage * voltage * voltage) >> 10;
	unsigned long static_power, dynamic_power;

	if (gpu_tz) {
		int ret;

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 18, 0))
		ret = thermal_zone_get_temp(gpu_tz, &temperature);
#else
		ret = gpu_tz->ops->get_temp(gpu_tz, &temperature);
#endif
		if (ret) {
			pr_warn_ratelimited("Error reading temperature for gpu thermal zone: %d\n",
					ret);
			temperature = FALLBACK_STATIC_TEMPERATURE;
		}
	} else {
		temperature = FALLBACK_STATIC_TEMPERATURE;
	}

	/* Calculate the temperature scaling factor. To be applied to the
	 * voltage scaled power.
	 */
	temp = temperature / 1000;
	temp_squared = temp * temp;
	temp_cubed = temp_squared * temp;
	temp_scaling_factor =
		  (ts[3] * temp_cubed)
		+ (ts[2] * temp_squared)
		+ (ts[1] * temp)
		+ ts[0];

	static_power = (((static_coefficient * voltage_cubed) >> 20)
					* temp_scaling_factor)
					/ 1000000;

	/* Calculate dynamic power */
	const unsigned long v2 = (voltage * voltage) / 1000; /* m*(V*V) */
	const unsigned long f_mhz = freq / 1000000; /* MHz */
	dynamic_power = (dynamic_coefficient * v2 * f_mhz) / 1000000; /* mW */

	*power = static_power + dynamic_power;

	/* Log thermal events for debugging */
	if (temperature > 80000) { /* Above 80°C */
		pr_warn_ratelimited("GPU thermal warning: temp=%d°C, power=%umW, freq=%luMHz\n",
				    temperature / 1000, *power, f_mhz);
	}

	return 0;
}

struct devfreq_cooling_power spacemit_power_model_simple_ops = {
	.get_real_power = model_real_power,
};

int spacemit_power_model_simple_init(struct device *dev)
{
	struct fwnode_handle *power_model_node;
	const char *tz_name;

	power_model_node = device_get_named_child_node(dev, "power_model");
	if (!power_model_node) {
		/* Fallback to reading thermal-zone from the device firmware node */
		if (device_property_read_string(dev, "thermal-zone", &tz_name)) {
			dev_err(dev, "could not find power_model node or thermal-zone\n");
			return -ENODEV;
		}
		dev_info(dev, "Using default thermal zone: %s with default power model parameters\n", tz_name);

		/* Use default parameters when no power_model node exists */
		dynamic_coefficient = 1024;
		static_coefficient = 512;
		ts[0] = 10;
		ts[1] = -100;
		ts[2] = 500;
		ts[3] = -200;
	} else {
		/* Original logic when power_model node exists */
		if (fwnode_property_match_string(power_model_node, "compatible",
						 "img,pvr-simple-power-model") < 0) {
			dev_err(dev, "power_model incompatible with simple power model\n");
			fwnode_handle_put(power_model_node);
			return -ENODEV;
		}

		if (fwnode_property_read_string(power_model_node, "thermal-zone", &tz_name)) {
			dev_err(dev, "thermal-zone in power_model not available\n");
			fwnode_handle_put(power_model_node);
			return -EINVAL;
		}

		if (fwnode_property_read_u32(power_model_node,
					     "dynamic-coefficient",
					     &dynamic_coefficient)) {
			dev_err(dev, "dynamic-coefficient in power_model not available\n");
			fwnode_handle_put(power_model_node);
			return -EINVAL;
		}
		if (fwnode_property_read_u32(power_model_node,
					     "static-coefficient",
					     &static_coefficient)) {
			dev_err(dev, "static-coefficient in power_model not available\n");
			fwnode_handle_put(power_model_node);
			return -EINVAL;
		}
		if (fwnode_property_read_u32_array(power_model_node, "ts", (u32 *)ts, 4)) {
			dev_err(dev, "ts in power_model not available\n");
			fwnode_handle_put(power_model_node);
			return -EINVAL;
		}

		fwnode_handle_put(power_model_node);
	}

	/* Initialize thermal zone for both cases */
	gpu_tz = thermal_zone_get_zone_by_name(tz_name);
	if (IS_ERR(gpu_tz)) {
		pr_warn_ratelimited("Error getting gpu thermal zone (%ld), not yet ready?\n",
				PTR_ERR(gpu_tz));
		gpu_tz = NULL;
		return -EPROBE_DEFER;
	}

	return 0;
}
#endif
static int RgxEnableClock(struct st_context *platform)
{
	int ret;

	if (platform->firmware_managed) {
		platform->gpu_active = IMG_TRUE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock firmware-managed"));
		return 0;
	}

	if (!platform->gpu_clk) {
		PVR_DPF((PVR_DBG_ERROR, "%s: gpu_clk is null", __func__));
		return -ENODEV;
	}

	if (!platform->gpu_active) {
		ret = clk_prepare_enable(platform->gpu_clk);
		if (ret)
			return ret;
		platform->gpu_active = IMG_TRUE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock on gpu_active:%d", platform->gpu_active));
	} else {
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock already on!"));
	}

	return 0;
}

static void RgxDisableClock(struct st_context *platform)
{
	if (platform->firmware_managed) {
		platform->gpu_active = IMG_FALSE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock firmware-managed"));
		return;
	}

	if (!platform->gpu_clk) {
		PVR_DPF((PVR_DBG_ERROR, "%s: gpu_clk is null", __func__));
		return;
	}

	if (platform->gpu_active) {
		clk_disable_unprepare(platform->gpu_clk);
		platform->gpu_active = IMG_FALSE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock off gpu_active:%d", platform->gpu_active));
	} else {
		PVR_DPF((PVR_DBG_VERBOSE, "gpu clock already off!"));
	}
}

static int RgxEnablePower(struct st_context *platform)
{
	struct device *dev = (struct device *)platform->dev_config->pvOSDevice;
	int ret;

	if (!platform->bEnablePd) {
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			pm_runtime_put_noidle(dev);
			dev_err(dev, "img-rogue runtime PM resume failed: %d\n", ret);
			return ret;
		}
		platform->bEnablePd = IMG_TRUE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu power on bEnablePd:%d", platform->bEnablePd));
	} else {
		PVR_DPF((PVR_DBG_VERBOSE, "gpu already power on!"));
	}

	return 0;
}

static void RgxDisablePower(struct st_context *platform)
{
	struct device *dev = (struct device *)platform->dev_config->pvOSDevice;

	if (platform->bEnablePd) {
		pm_runtime_put(dev);
		platform->bEnablePd = IMG_FALSE;
		PVR_DPF((PVR_DBG_VERBOSE, "gpu power off bEnablePd:%d", platform->bEnablePd));
	} else {
		PVR_DPF((PVR_DBG_VERBOSE, "gpu already power off!"));
	}
}

static void RgxSuspend(struct st_context *platform)
{
	struct device *dev = platform->dev_config->pvOSDevice;
	int ret;

	PVR_DPF((PVR_DBG_VERBOSE, "%s", __func__));
	if (!platform->bEnablePd)
		return;

	ret = reset_control_assert(platform->gpu_reset);
	if (ret)
		dev_err(dev, "failed to assert GPU reset: %d\n", ret);

	RgxDisableClock(platform);
	RgxDisablePower(platform);
}

static int RgxResume(struct st_context *platform)
{
	struct device *dev = (struct device *)platform->dev_config->pvOSDevice;
	int ret;

	PVR_DPF((PVR_DBG_VERBOSE, "%s", __func__));
	ret = RgxEnablePower(platform);
	if (ret)
		return ret;

	ret = RgxEnableClock(platform);
	if (ret) {
		dev_err(dev, "failed to enable GPU clock: %d\n", ret);
		goto disable_power;
	}

	/* Power-on must provide a safe clock rate for reset release. */
	ret = reset_control_deassert(platform->gpu_reset);
	if (ret) {
		dev_err(dev, "failed to release GPU reset: %d\n", ret);
		goto suspend;
	}

	if (platform->gpu_clk) {
		ret = clk_set_rate(platform->gpu_clk, platform->gpu_rate);
		if (ret) {
			dev_err(dev, "failed to restore GPU clock rate %lu: %d\n",
				platform->gpu_rate, ret);
			goto suspend;
		}
	}

	return 0;

suspend:
	RgxSuspend(platform);
	return ret;

disable_power:
	RgxDisablePower(platform);
	return ret;
}

PVRSRV_ERROR STPrePowerState(IMG_HANDLE hSysData,
							 PVRSRV_SYS_POWER_STATE eNewPowerState,
							 PVRSRV_SYS_POWER_STATE eCurrentPowerState,
							 PVRSRV_POWER_FLAGS ePwrFlags)
{
	struct st_context *platform = (struct st_context *)hSysData;
	int ret;

	PVR_DPF((PVR_DBG_VERBOSE, "STPrePowerState new:%d, curr:%d", eNewPowerState, eCurrentPowerState));
	mutex_lock(&platform->set_power_state);
	if (eNewPowerState == PVRSRV_SYS_POWER_STATE_ON &&
	    eCurrentPowerState == PVRSRV_SYS_POWER_STATE_OFF) {
		ret = RgxResume(platform);
		if (ret) {
			mutex_unlock(&platform->set_power_state);
			return PVRSRV_ERROR_DEVICE_POWER_CHANGE_FAILURE;
		}
	}
	mutex_unlock(&platform->set_power_state);
	return PVRSRV_OK;
}

PVRSRV_ERROR STPostPowerState(IMG_HANDLE hSysData,
							  PVRSRV_SYS_POWER_STATE eNewPowerState,
							  PVRSRV_SYS_POWER_STATE eCurrentPowerState,
							  PVRSRV_POWER_FLAGS ePwrFlags)
{
	struct st_context *platform = (struct st_context *)hSysData;

	PVR_DPF((PVR_DBG_VERBOSE, "STPostPowerState new:%d, curr:%d", eNewPowerState, eCurrentPowerState));
	mutex_lock(&platform->set_power_state);
	if (eNewPowerState == PVRSRV_SYS_POWER_STATE_OFF &&
	    eCurrentPowerState == PVRSRV_SYS_POWER_STATE_ON) {
		RgxSuspend(platform);
	}
	mutex_unlock(&platform->set_power_state);
	return PVRSRV_OK;
}

void RgxStUnInit(struct st_context *platform)
{
	struct device *dev = (struct device *)platform->dev_config->pvOSDevice;

	mutex_lock(&platform->set_power_state);
	RgxSuspend(platform);
	mutex_unlock(&platform->set_power_state);

#if defined(CONFIG_POWERVR_THERMAL) && defined(SUPPORT_LINUX_DVFS)
	/* Unregister thermal zone if it was registered */
	if (platform->thermal_zone) {
		thermal_zone_device_unregister(platform->thermal_zone);
		platform->thermal_zone = NULL;
	}
#endif

	if (platform->gpu_clk) {
		devm_clk_put(dev, platform->gpu_clk);
		platform->gpu_clk = NULL;
	}

	pm_runtime_disable(dev);
	devm_kfree(dev, platform);
}

struct st_context *RgxStInit(PVRSRV_DEVICE_CONFIG* psDevConfig)
{
	struct device *dev = (struct device *)psDevConfig->pvOSDevice;
	struct st_context *platform;
	const IMG_BOOL bHasACPI = has_acpi_companion(dev);
	int ret;

	platform = devm_kzalloc(dev, sizeof(struct st_context), GFP_KERNEL);
	if (!platform)
		return ERR_PTR(-ENOMEM);

	if (!dev->dma_mask)
		dev->dma_mask = &dev->coherent_dma_mask;

	platform->dev_config = psDevConfig;
	platform->gpu_active = IMG_FALSE;
	platform->bEnablePd = IMG_FALSE;
	platform->firmware_managed = IMG_FALSE;
	platform->gpu_rate = RGX_ST_CORE_CLOCK_SPEED;

	if (bHasACPI) {
		platform->gpu_clk = NULL;
		platform->firmware_managed = IMG_TRUE;
	} else if (dev->of_node) {
		platform->gpu_clk = devm_clk_get(dev, "clk_rgx");
		if (IS_ERR(platform->gpu_clk))
			return ERR_PTR(dev_err_probe(dev, PTR_ERR(platform->gpu_clk),
						     "failed to get GPU clock\n"));
		if (!platform->gpu_clk)
			return ERR_PTR(-ENODEV);

		platform->gpu_reset = devm_reset_control_get_optional_exclusive(dev, NULL);
		if (IS_ERR(platform->gpu_reset))
			return ERR_PTR(dev_err_probe(dev, PTR_ERR(platform->gpu_reset),
						     "failed to get GPU reset\n"));
	} else {
		platform->gpu_clk = NULL;
	}

	mutex_init(&platform->set_power_state);

	ret = pm_runtime_set_active(dev);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "failed to set GPU runtime PM active\n"));
	pm_runtime_enable(dev);

#if defined(CONFIG_POWERVR_THERMAL) && defined(SUPPORT_LINUX_DVFS)
	/* Initialize power model for thermal cooling */
	if (spacemit_power_model_simple_init(dev) == 0) {
		/* Configure power model for thermal cooling */
		psDevConfig->sDVFS.sDVFSDeviceCfg.psPowerOps = &spacemit_power_model_simple_ops;
	} else {
		dev_warn(dev, "Failed to initialize GPU power model, thermal cooling may not work\n");
	}
	/* Don't register a separate thermal zone - use the existing thermal_gpu zone from DTS */
	platform->thermal_zone = NULL;
#endif

	return platform;
}
