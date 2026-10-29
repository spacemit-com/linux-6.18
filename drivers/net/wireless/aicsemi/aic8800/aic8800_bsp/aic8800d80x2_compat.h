#ifndef _AIC8800D80x2_COMPAT_H_
#define _AIC8800D80x2_COMPAT_H_

#include "aicsdio.h"

#define CHAN_GRP_IN_USE_MASK_DEFAULT	0x0000007F

typedef struct {
	u8 enable;
	u32 chan_grp_mask;
	u32 calres_in_flash_flags;
} wf_rf_calib_conf_t;

int aicwifi_patch_config_8800d80x2(struct aic_sdio_dev *sdiodev);
void get_bsp_userconfig_rf_calib_settings_8800d80x2(
	wf_rf_calib_conf_t *rf_calib);
int rwnx_plat_bsp_userconfig_upload_8800d80x2(
	struct aic_sdio_dev *sdiodev, char *filename);



#endif

