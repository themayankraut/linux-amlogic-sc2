// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Based on rtw8822cs.c, Copyright(c) Martin Blumenstingl <martin.blumenstingl@googlemail.com>
 */

#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>
#include <linux/module.h>
#include "main.h"
#include "rtw8822e.h"
#include "sdio.h"

static const struct sdio_device_id rtw_8822es_id_table[] =  {
	{
		SDIO_DEVICE(SDIO_VENDOR_ID_REALTEK,
			    SDIO_DEVICE_ID_REALTEK_RTW8822ES),
		.driver_data = (kernel_ulong_t)&rtw8822e_hw_spec,
	},
	{}
};
MODULE_DEVICE_TABLE(sdio, rtw_8822es_id_table);

static struct sdio_driver rtw_8822es_driver = {
	.name = KBUILD_MODNAME,
	.probe = rtw_sdio_probe,
	.remove = rtw_sdio_remove,
	.shutdown = rtw_sdio_shutdown,
	.id_table = rtw_8822es_id_table,
	.drv = {
		.pm = &rtw_sdio_pm_ops,
	}
};
module_sdio_driver(rtw_8822es_driver);

MODULE_AUTHOR("Mayank Raut <msingh2127@gmail.com>");
MODULE_DESCRIPTION("Realtek 802.11ac wireless 8822es driver");
MODULE_LICENSE("Dual BSD/GPL");
