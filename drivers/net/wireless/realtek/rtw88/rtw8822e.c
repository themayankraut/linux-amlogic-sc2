// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2018-2019  Realtek Corporation
 */

#include <linux/iopoll.h>
#include <linux/module.h>
#include "main.h"
#include "coex.h"
#include "fw.h"
#include "tx.h"
#include "rx.h"
#include "phy.h"
#include "rtw8822c.h"
#include "rtw8822x.h"
#include "rtw8822e.h"
#include "rtw8822e_table.h"
#include "mac.h"
#include "reg.h"
#include "debug.h"
#include "util.h"
#include "bf.h"
#include "efuse.h"

#define IQK_DONE_8822E 0xaa

#define REG_SYS_ISO_CTRL_8822E		0x0000
#define BIT_ISO_EB2CORE			BIT(8)
#define BIT_PWC_EV2EF_S			BIT(14)
#define BIT_PWC_EV2EF_B			BIT(15)
#define REG_PMC_DBG_CTRL2_8822E		0x00cc
#define BIT_SYSON_DIS_PMCREG_WRMSK	BIT(2)
#define REG_EFUSE_CTRL_1_8822E		0x00a4
#define BIT_EF_BURST			BIT(19)
#define BIT_EF_RDY			BIT(29)
#define BIT_MASK_EF_ADDR_V1		GENMASK(26, 16)
#define BIT_MASK_EF_DATA_V1		GENMASK(7, 0)
#define RTW8822E_EFUSE_SEC_CTRL_SIZE	4

static void rtw8822e_efuse_power(struct rtw_dev *rtwdev, bool on)
{
	if (on) {
		rtw_write8_set(rtwdev, REG_PMC_DBG_CTRL2_8822E,
			       BIT_SYSON_DIS_PMCREG_WRMSK);
		rtw_write16_set(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_PWC_EV2EF_S);
		usleep_range(1000, 1100);
		rtw_write16_set(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_PWC_EV2EF_B);
		rtw_write16_clr(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_ISO_EB2CORE);
	} else {
		rtw_write16_set(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_ISO_EB2CORE);
		rtw_write16_clr(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_PWC_EV2EF_B);
		usleep_range(1000, 1100);
		rtw_write16_clr(rtwdev, REG_SYS_ISO_CTRL_8822E, BIT_PWC_EV2EF_S);
		rtw_write8_clr(rtwdev, REG_PMC_DBG_CTRL2_8822E,
			       BIT_SYSON_DIS_PMCREG_WRMSK);
	}
}

static int rtw8822e_read_phy_efuse(struct rtw_dev *rtwdev, u32 offset,
				   u8 *map, u32 size)
{
	u32 addr, val;
	int ret = 0;

	rtw8822e_efuse_power(rtwdev, true);
	rtw_write32_set(rtwdev, REG_EFUSE_CTRL_1_8822E, BIT_EF_BURST);

	for (addr = offset; addr < offset + size; addr++) {
		rtw_write32(rtwdev, REG_EFUSE_CTRL,
			    u32_encode_bits(addr, BIT_MASK_EF_ADDR_V1));
		ret = read_poll_timeout(rtw_read32, val, val & BIT_EF_RDY,
					1, 10000, false, rtwdev, REG_EFUSE_CTRL);
		if (ret)
			break;
		map[addr - offset] = u32_get_bits(val, BIT_MASK_EF_DATA_V1);
	}

	rtw_write32_clr(rtwdev, REG_EFUSE_CTRL_1_8822E, BIT_EF_BURST);
	rtw8822e_efuse_power(rtwdev, false);

	return ret;
}

/* Wi-Fi entries always have a two byte header: block index in hdr[3:0]
 * (high part) and hdr2[7:4], word enable (active low) in hdr2[3:0].
 */
static int rtw8822e_parse_efuse(struct rtw_dev *rtwdev, const u8 *phy_map,
				u8 *log_map)
{
	u32 phy_size = rtwdev->efuse.physical_size;
	u32 log_size = rtwdev->efuse.logical_size;
	u32 phy_idx = RTW8822E_EFUSE_SEC_CTRL_SIZE, log_idx;
	u8 hdr, hdr2, blk_idx, word_en;
	int i;

	while (phy_idx + 1 < phy_size) {
		hdr = phy_map[phy_idx];
		hdr2 = phy_map[phy_idx + 1];
		if (hdr == 0xff || hdr2 == 0xff)
			break;
		phy_idx += 2;

		blk_idx = (hdr2 >> 4) | ((hdr & 0x0f) << 4);
		word_en = hdr2 & 0x0f;

		for (i = 0; i < 4; i++) {
			if (word_en & BIT(i))
				continue;

			log_idx = (blk_idx << 3) + (i << 1);
			if (phy_idx + 1 >= phy_size || log_idx + 1 >= log_size)
				return -EINVAL;

			log_map[log_idx] = phy_map[phy_idx];
			log_map[log_idx + 1] = phy_map[phy_idx + 1];
			phy_idx += 2;
		}
	}

	return 0;
}

static int rtw8822e_dump_efuse_map(struct rtw_dev *rtwdev, u8 *phy_map,
				   u8 *log_map)
{
	int ret;

	ret = rtw8822e_read_phy_efuse(rtwdev, 0, phy_map,
				      rtwdev->efuse.physical_size);
	if (ret) {
		rtw_err(rtwdev, "failed to read efuse: %d\n", ret);
		return ret;
	}

	ret = rtw8822e_parse_efuse(rtwdev, phy_map, log_map);
	if (ret)
		rtw_err(rtwdev, "invalid efuse content\n");

	return ret;
}

/* DAC calibration of the RTL8822E (automatic, per path). Path B uses the
 * path A registers at +0x2900 (BB) and +0x100 (AFE). AFE digital registers
 * must be written twice.
 */
#define RTW8822E_BB_PATH_OFS(p)		((p) == RF_PATH_A ? 0 : 0x2900)
#define RTW8822E_AFE_PATH_OFS(p)	((p) == RF_PATH_A ? 0 : 0x100)

struct rtw8822e_dack_res {
	u8 msbk[2][16];
	u16 biask;
	u8 dadck[2];
};

static void rtw8822e_wdack(struct rtw_dev *rtwdev, u32 addr, u32 mask, u32 val)
{
	rtw_write32_mask(rtwdev, addr, mask, val);
	rtw_write32_mask(rtwdev, addr, mask, val);
}

static void rtw8822e_dac_fifo_reset(struct rtw_dev *rtwdev)
{
	rtw_write32_mask(rtwdev, 0x3800, BIT(21), 0);
	rtw_write32_mask(rtwdev, 0x382c, BIT(21), 0);
	rtw_write32_mask(rtwdev, 0x3800, BIT(21), 1);
	rtw_write32_mask(rtwdev, 0x382c, BIT(21), 1);
	rtw_write32_mask(rtwdev, 0x3900, BIT(21), 0);
	rtw_write32_mask(rtwdev, 0x392c, BIT(21), 0);
	rtw_write32_mask(rtwdev, 0x3900, BIT(21), 1);
	rtw_write32_mask(rtwdev, 0x392c, BIT(21), 1);
}

static void rtw8822e_dack_reset(struct rtw_dev *rtwdev)
{
	rtw_write32_mask(rtwdev, 0x1818, BIT(25), 0);
	rtw_write32_mask(rtwdev, 0x1818, BIT(25), 1);
	usleep_range(1000, 1100);
	rtw_write32_mask(rtwdev, 0x4118, BIT(25), 0);
	rtw_write32_mask(rtwdev, 0x4118, BIT(25), 1);
	usleep_range(1000, 1100);
}

static void rtw8822e_dack_from_reg(struct rtw_dev *rtwdev, bool from_reg)
{
	rtw8822e_wdack(rtwdev, 0x38d0, BIT(0), from_reg);
	rtw8822e_wdack(rtwdev, 0x38e4, BIT(0), from_reg);
	rtw8822e_wdack(rtwdev, 0x39d0, BIT(0), from_reg);
	rtw8822e_wdack(rtwdev, 0x39e4, BIT(0), from_reg);
}

static bool rtw8822e_dack_wait(struct rtw_dev *rtwdev, u32 reg_i, u32 reg_q,
			       u32 bit)
{
	u32 cnt;

	for (cnt = 0; cnt < 10000; cnt++) {
		if (rtw_read32_mask(rtwdev, reg_i, bit) &&
		    rtw_read32_mask(rtwdev, reg_q, bit))
			return true;
		udelay(1);
	}

	return false;
}

/* ADC DC offset calibration */
static void rtw8822e_addck(struct rtw_dev *rtwdev, u8 path)
{
	u32 o = RTW8822E_BB_PATH_OFS(path), a = RTW8822E_AFE_PATH_OFS(path);
	u32 ic, qc;

	rtw_write32_mask(rtwdev, 0x1830 + o, BIT(30), 0x0);
	rtw_write32_mask(rtwdev, 0x1860 + o, 0xf0000000, 0xf);
	rtw_write32_mask(rtwdev, 0x1860 + o, BIT(26), 0x0);
	/* ADC input short */
	rtw_write32_mask(rtwdev, 0x1860 + o, BIT(12), 0x0);
	rtw_write32_mask(rtwdev, 0x1810 + o, BIT(19), 0x1);

	/* average the SAR ADC */
	rtw8822e_wdack(rtwdev, 0x381c + a, 0x60000, 0x3);
	rtw8822e_wdack(rtwdev, 0x381c + a, BIT(16), 0x0);
	rtw8822e_wdack(rtwdev, 0x381c + a, BIT(16), 0x1);
	rtw8822e_wdack(rtwdev, 0x381c + a, BIT(16), 0x1);
	if (!rtw8822e_dack_wait(rtwdev, 0x3878 + a, 0x38a8 + a, BIT(12)))
		rtw_warn(rtwdev, "ADDCK path %u timed out\n", path);

	ic = 0x800 - rtw_read32_mask(rtwdev, 0x3878 + a, 0xfff);
	qc = 0x800 - rtw_read32_mask(rtwdev, 0x38a8 + a, 0xfff);
	rtw_write32(rtwdev, 0x1868 + o, (ic & 0x3ff) | ((qc & 0x3ff) << 10));

	rtw_write32_mask(rtwdev, 0x1810 + o, BIT(19), 0x0);
	rtw_write32_mask(rtwdev, 0x1860 + o, BIT(12), 0x1);
	rtw_write32_mask(rtwdev, 0x1830 + o, BIT(30), 0x1);
}

static void rtw8822e_dack_backup(struct rtw_dev *rtwdev, u8 path,
				 struct rtw8822e_dack_res *res)
{
	u32 a = RTW8822E_AFE_PATH_OFS(path);
	u8 i;

	for (i = 0; i < 16; i++) {
		rtw8822e_wdack(rtwdev, 0x3800 + a, 0x1e, i);
		res->msbk[0][i] = rtw_read32_mask(rtwdev, 0x3870 + a, 0xff000000);
		rtw8822e_wdack(rtwdev, 0x382c + a, 0x1e, i);
		res->msbk[1][i] = rtw_read32_mask(rtwdev, 0x38a0 + a, 0xff000000);
	}
	res->biask = rtw_read32_mask(rtwdev, 0x3878 + a, 0xffc00000);
	res->dadck[0] = rtw_read32_mask(rtwdev, 0x3874 + a, 0xff000000);
	res->dadck[1] = rtw_read32_mask(rtwdev, 0x38a4 + a, 0xff000000);
}

static void rtw8822e_dack_reload(struct rtw_dev *rtwdev, u8 path,
				 const struct rtw8822e_dack_res *res)
{
	u32 a = RTW8822E_AFE_PATH_OFS(path), t, val;
	u8 iq, i, j;

	for (iq = 0; iq < 2; iq++) {
		t = a + (iq ? 0x14 : 0);
		/* MSB calibration results 15..0, four per register */
		for (j = 0; j < 4; j++) {
			val = 0;
			for (i = 0; i < 4; i++)
				val |= res->msbk[iq][(3 - j) * 4 + i] << (i * 8);
			rtw8822e_wdack(rtwdev, 0x38c0 + t + j * 4, MASKDWORD, val);
		}
		rtw8822e_wdack(rtwdev, 0x38d0 + t, MASKDWORD,
			       (res->biask << 16) | (res->dadck[iq] << 8));
	}
}

static bool rtw8822e_dack_path(struct rtw_dev *rtwdev, u8 path)
{
	u32 o = RTW8822E_BB_PATH_OFS(path), a = RTW8822E_AFE_PATH_OFS(path);
	struct rtw8822e_dack_res res;
	bool ok = true;
	u32 clk;

	/* 160 MHz DAC clock for the calibration */
	clk = rtw_read32(rtwdev, 0x9b4);
	rtw_write32_mask(rtwdev, 0x9b4, 0x1ff00, 0xdb);

	rtw_write32_mask(rtwdev, 0x1830 + o, BIT(30), 0x0);
	rtw_write32_mask(rtwdev, 0x1860 + o, BIT(30), 0x1);
	rtw_write32_mask(rtwdev, 0x1860 + o, BIT(27), 0x0);
	rtw_write32_mask(rtwdev, 0x1810 + o, BIT(15), 0x1);
	rtw_write32_mask(rtwdev, 0x1818 + o, 0x0c000000, 0x3);
	rtw8822e_wdack(rtwdev, 0x3804 + a, 0x3ff00000, 0x58);
	rtw8822e_wdack(rtwdev, 0x3830 + a, 0x3ff00000, 0x58);
	rtw8822e_dac_fifo_reset(rtwdev);
	rtw8822e_wdack(rtwdev, 0x380c + a, BIT(1), 0x0);
	rtw8822e_wdack(rtwdev, 0x3804 + a, BIT(0), 0x1);

	udelay(1);
	if (!rtw8822e_dack_wait(rtwdev, 0x385c + a, 0x388c + a, BIT(1))) {
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[DACK] path %u MSBK timeout\n", path);
		ok = false;
	}

	rtw_write32_mask(rtwdev, 0x1818 + o, 0x0c000000, 0x0);
	rtw8822e_wdack(rtwdev, 0x380c + a, BIT(1), 0x1);

	udelay(1);
	if (!rtw8822e_dack_wait(rtwdev, 0x3870 + a, 0x38a0 + a, BIT(2))) {
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[DACK] path %u DCK timeout\n", path);
		ok = false;
	}

	rtw8822e_wdack(rtwdev, 0x3804 + a, BIT(0), 0x0);
	rtw_write32_mask(rtwdev, 0x1810 + o, BIT(15), 0x0);

	rtw8822e_dack_backup(rtwdev, path, &res);
	rtw8822e_dack_reload(rtwdev, path, &res);

	rtw_write32(rtwdev, 0x9b4, clk);
	rtw8822e_dac_fifo_reset(rtwdev);
	rtw_write32_mask(rtwdev, 0x1830 + o, BIT(30), 0x1);

	return ok;
}

static bool rtw8822e_dack_failed(struct rtw_dev *rtwdev)
{
	return !rtw_read32_mask(rtwdev, 0x3800, BIT(17)) ||
	       !rtw_read32_mask(rtwdev, 0x3900, BIT(17));
}

static void rtw8822e_rf_dac_cal(struct rtw_dev *rtwdev)
{
	int i;

	rtw8822e_addck(rtwdev, RF_PATH_A);
	rtw8822e_addck(rtwdev, RF_PATH_B);

	for (i = 0; i < 11; i++) {
		rtw8822e_dack_reset(rtwdev);
		rtw8822e_dack_from_reg(rtwdev, false);
		rtw8822e_dack_path(rtwdev, RF_PATH_A);
		rtw8822e_dack_path(rtwdev, RF_PATH_B);
		if (!rtw8822e_dack_failed(rtwdev))
			break;
	}
	rtw8822e_dack_from_reg(rtwdev, true);

	if (i == 11)
		rtw_warn(rtwdev, "DAC calibration failed\n");
	else
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[DACK] done after %d retries\n", i);
}

/* RF trim values in the protected efuse area */
#define RTW8822E_PPG_BASE		0x5a0
#define RTW8822E_PPG_SIZE		0x40
#define PPG_THERMAL_B_8822E		0x5a0
#define PPG_2GH_TXAB_8822E		0x5c2
#define PPG_2GL_TXAB_8822E		0x5c4
#define PPG_PABIAS_2GB_8822E		0x5c5
#define PPG_PABIAS_2GA_8822E		0x5c6
#define PPG_PABIAS_5GB_8822E		0x5c7
#define PPG_PABIAS_5GA_8822E		0x5c8
#define PPG_5GH1_TXB_8822E		0x5cb
#define PPG_5GH1_TXA_8822E		0x5cc
#define PPG_5GM2_TXB_8822E		0x5cf
#define PPG_5GM2_TXA_8822E		0x5d0
#define PPG_5GM1_TXB_8822E		0x5d3
#define PPG_5GM1_TXA_8822E		0x5d4
#define PPG_5GL2_TXB_8822E		0x5d7
#define PPG_5GL2_TXA_8822E		0x5d8
#define PPG_5GL1_TXB_8822E		0x5db
#define PPG_5GL1_TXA_8822E		0x5dc
#define PPG_2GM_TXAB_8822E		0x5de
#define PPG_THERMAL_A_8822E		0x5df
#define PPG(_ppg, _addr)		((_ppg)[(_addr) - RTW8822E_PPG_BASE])

static u8 rtw8822e_ppg_or_zero(const u8 *ppg, u16 addr)
{
	u8 v = PPG(ppg, addr);

	return v == 0xff ? 0 : v;
}

static void rtw8822e_thermal_trim(struct rtw_dev *rtwdev, const u8 *ppg)
{
	u16 addr[2] = {PPG_THERMAL_A_8822E, PPG_THERMAL_B_8822E};
	u8 pg_therm, thermal, path;

	if (PPG(ppg, PPG_THERMAL_A_8822E) == 0xff)
		return;

	for (path = 0; path < 2; path++) {
		pg_therm = PPG(ppg, addr[path]) & 0x1f;
		thermal = FIELD_GET(GENMASK(3, 1), pg_therm);
		thermal |= FIELD_PREP(BIT(3), pg_therm & BIT(0));
		rtw_write_rf(rtwdev, path, 0x43, RF_THEMAL_MASK, thermal);
	}
}

static void rtw8822e_power_trim(struct rtw_dev *rtwdev, const u8 *ppg)
{
	static const u16 txa_5g[5] = {PPG_5GL1_TXA_8822E, PPG_5GL2_TXA_8822E,
				      PPG_5GM1_TXA_8822E, PPG_5GM2_TXA_8822E,
				      PPG_5GH1_TXA_8822E};
	static const u16 txb_5g[5] = {PPG_5GL1_TXB_8822E, PPG_5GL2_TXB_8822E,
				      PPG_5GM1_TXB_8822E, PPG_5GM2_TXB_8822E,
				      PPG_5GH1_TXB_8822E};
	s8 bb_gain[2][8] = {};
	u8 v, i;

	if (PPG(ppg, PPG_2GL_TXAB_8822E) == 0xff &&
	    PPG(ppg, PPG_2GM_TXAB_8822E) == 0xff &&
	    PPG(ppg, PPG_2GH_TXAB_8822E) == 0xff &&
	    PPG(ppg, PPG_5GL1_TXA_8822E) == 0xff &&
	    PPG(ppg, PPG_5GL1_TXB_8822E) == 0xff)
		goto out;

	/* the vendor driver uses the 2G middle value for all 2G groups */
	v = rtw8822e_ppg_or_zero(ppg, PPG_2GM_TXAB_8822E);
	for (i = 0; i < 3; i++) {
		bb_gain[RF_PATH_A][i] = FIELD_GET(PPG_2G_A_MASK, v);
		bb_gain[RF_PATH_B][i] = FIELD_GET(PPG_2G_B_MASK, v);
	}
	for (i = 0; i < 5; i++) {
		bb_gain[RF_PATH_A][i + 3] =
			FIELD_GET(PPG_5G_MASK, rtw8822e_ppg_or_zero(ppg, txa_5g[i]));
		bb_gain[RF_PATH_B][i + 3] =
			FIELD_GET(PPG_5G_MASK, rtw8822e_ppg_or_zero(ppg, txb_5g[i]));
	}
	rtw8822x_set_power_trim(rtwdev, bb_gain);
out:
	rtw_write32_mask(rtwdev, REG_DIS_DPD, DIS_DPD_MASK, DIS_DPD_RATEALL);
}

static void rtw8822e_pa_bias(struct rtw_dev *rtwdev, const u8 *ppg)
{
	if (PPG(ppg, PPG_PABIAS_2GA_8822E) == 0xff)
		return;

	rtw_write_rf(rtwdev, RF_PATH_A, RF_PA, RF_PABIAS_2G_MASK,
		     PPG(ppg, PPG_PABIAS_2GA_8822E) & 0xf);
	rtw_write_rf(rtwdev, RF_PATH_B, RF_PA, RF_PABIAS_2G_MASK,
		     PPG(ppg, PPG_PABIAS_2GB_8822E) & 0xf);
	rtw_write_rf(rtwdev, RF_PATH_A, RF_PA, RF_PABIAS_5G_MASK,
		     PPG(ppg, PPG_PABIAS_5GA_8822E) & 0xf);
	rtw_write_rf(rtwdev, RF_PATH_B, RF_PA, RF_PABIAS_5G_MASK,
		     PPG(ppg, PPG_PABIAS_5GB_8822E) & 0xf);
}

static void rtw8822e_rf_trim(struct rtw_dev *rtwdev)
{
	u8 ppg[RTW8822E_PPG_SIZE];

	if (rtw8822e_read_phy_efuse(rtwdev, RTW8822E_PPG_BASE, ppg, sizeof(ppg))) {
		rtw_warn(rtwdev, "failed to read RF trim values\n");
		return;
	}

	rtw8822e_thermal_trim(rtwdev, ppg);
	rtw8822e_power_trim(rtwdev, ppg);
	rtw8822e_pa_bias(rtwdev, ppg);
}

static void rtw8822e_rf_init(struct rtw_dev *rtwdev)
{
	rtw8822e_rf_dac_cal(rtwdev);
	rtw8822x_rf_x2_check(rtwdev);
	rtw8822e_rf_trim(rtwdev);
}

static void rtw8822e_phy_set_param(struct rtw_dev *rtwdev)
{
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;
	struct rtw_hal *hal = &rtwdev->hal;
	u8 crystal_cap;
	u8 cck_gi_u_bnd_msb = 0;
	u8 cck_gi_u_bnd_lsb = 0;
	u8 cck_gi_l_bnd_msb = 0;
	u8 cck_gi_l_bnd_lsb = 0;
	bool is_tx2_path;

	/* power on BB/RF domain */
	rtw_write8_set(rtwdev, REG_SYS_FUNC_EN,
		       BIT_FEN_BB_GLB_RST | BIT_FEN_BB_RSTB);
	rtw_write8_set(rtwdev, REG_RF_CTRL,
		       BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
	rtw_write32_set(rtwdev, REG_WLRF1, BIT_WLRF1_BBRF_EN);

	/* disable low rate DPD */
	rtw_write32_mask(rtwdev, REG_DIS_DPD, DIS_DPD_MASK, DIS_DPD_RATEALL);

	/* pre init before header files config */
	rtw8822x_header_file_init(rtwdev, true);

	rtw_write32_set(rtwdev, 0x180c, BIT(31));
	rtw_write32_set(rtwdev, 0x410c, BIT(31));

	rtw_phy_load_tables(rtwdev);

	crystal_cap = rtwdev->efuse.crystal_cap & 0x7f;
	rtw_write32_mask(rtwdev, REG_ANAPAR_XTAL_0, 0xfffc00,
			 crystal_cap | (crystal_cap << 7));

	/* post init after header files config */
	rtw8822x_header_file_init(rtwdev, false);

	is_tx2_path = false;
	rtw8822x_config_trx_mode(rtwdev, hal->antenna_tx, hal->antenna_rx,
				 is_tx2_path);
	rtw_phy_init(rtwdev);

	cck_gi_u_bnd_msb = (u8)rtw_read32_mask(rtwdev, 0x1a98, 0xc000);
	cck_gi_u_bnd_lsb = (u8)rtw_read32_mask(rtwdev, 0x1aa8, 0xf0000);
	cck_gi_l_bnd_msb = (u8)rtw_read32_mask(rtwdev, 0x1a98, 0xc0);
	cck_gi_l_bnd_lsb = (u8)rtw_read32_mask(rtwdev, 0x1a70, 0x0f000000);

	dm_info->cck_gi_u_bnd = ((cck_gi_u_bnd_msb << 4) | (cck_gi_u_bnd_lsb));
	dm_info->cck_gi_l_bnd = ((cck_gi_l_bnd_msb << 4) | (cck_gi_l_bnd_lsb));

	rtw8822e_rf_init(rtwdev);
	rtw8822x_pwrtrack_init(rtwdev);

	rtw_bf_phy_init(rtwdev);
}

#define WLAN_SIFS_CCK_CONT_TX	0x0A
#define WLAN_SIFS_OFDM_CONT_TX	0x0E
#define WLAN_SIFS_CCK_TRX	0x0A
#define WLAN_SIFS_OFDM_TRX	0x10
#define WLAN_MAC_OPT_LB_FUNC1		0x80
#define EFUSE_PCB_INFO_OFFSET	0xCA

#define FWCD_SIZE_REG_8822E 0x2000
#define FWCD_SIZE_DMEM_8822E 0x10000
#define FWCD_SIZE_IMEM_8822E 0x10000
#define FWCD_SIZE_EMEM_8822E 0x20000
#define FWCD_SIZE_ROM_8822E 0x10000

static const u32 __fwcd_segs_8822e[] = {
	FWCD_SIZE_REG_8822E,
	FWCD_SIZE_DMEM_8822E,
	FWCD_SIZE_IMEM_8822E,
	FWCD_SIZE_EMEM_8822E,
	FWCD_SIZE_ROM_8822E,
};

static const struct rtw_fwcd_segs rtw8822e_fwcd_segs = {
	.segs = __fwcd_segs_8822e,
	.num = ARRAY_SIZE(__fwcd_segs_8822e),
};

static int rtw8822e_dump_fw_crash(struct rtw_dev *rtwdev)
{
#define __dump_fw_8822e(_dev, _mem) \
	rtw_dump_fw(_dev, OCPBASE_ ## _mem ## _88XX, \
		    FWCD_SIZE_ ## _mem ## _8822E, RTW_FWCD_ ## _mem)
	int ret;

	ret = rtw_dump_reg(rtwdev, 0x0, FWCD_SIZE_REG_8822E);
	if (ret)
		return ret;
	ret = __dump_fw_8822e(rtwdev, DMEM);
	if (ret)
		return ret;
	ret = __dump_fw_8822e(rtwdev, IMEM);
	if (ret)
		return ret;
	ret = __dump_fw_8822e(rtwdev, EMEM);
	if (ret)
		return ret;
	ret = __dump_fw_8822e(rtwdev, ROM);
	if (ret)
		return ret;

	return 0;

#undef __dump_fw_8822e
}

static void rtw8822e_set_channel_rf(struct rtw_dev *rtwdev, u8 channel, u8 bw)
{
#define RF18_BAND_MASK		(BIT(16) | BIT(9) | BIT(8))
#define RF18_BAND_2G		(0)
#define RF18_BAND_5G		(BIT(16) | BIT(8))
#define RF18_CHANNEL_MASK	(MASKBYTE0)
#define RF18_RFSI_MASK		(BIT(18) | BIT(17))
#define RF18_RFSI_GE_CH80	(BIT(17))
#define RF18_RFSI_GT_CH140	(BIT(18))
#define RF18_BW_MASK		(BIT(13) | BIT(12))
#define RF18_BW_20M		(BIT(13) | BIT(12))
#define RF18_BW_40M		(BIT(13))
#define RF18_BW_80M		(BIT(12))
#define RF1A_TRXBB_MASK		GENMASK(14, 10)

	u32 rf_reg18 = 0;
	u32 rf_reg1a = 0;

	rf_reg18 = rtw_read_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK);
	rf_reg1a = rtw_read_rf(rtwdev, RF_PATH_A, 0x1a, RFREG_MASK);
	rf_reg1a &= ~RF1A_TRXBB_MASK;

	rf_reg18 &= ~(RF18_BAND_MASK | RF18_CHANNEL_MASK | RF18_RFSI_MASK |
		      RF18_BW_MASK);

	rf_reg18 |= (IS_CH_2G_BAND(channel) ? RF18_BAND_2G : RF18_BAND_5G);
	rf_reg18 |= (channel & RF18_CHANNEL_MASK);
	if (IS_CH_5G_BAND_4(channel))
		rf_reg18 |= RF18_RFSI_GT_CH140;
	else if (IS_CH_5G_BAND_3(channel))
		rf_reg18 |= RF18_RFSI_GE_CH80;

	switch (bw) {
	case RTW_CHANNEL_WIDTH_5:
	case RTW_CHANNEL_WIDTH_10:
	case RTW_CHANNEL_WIDTH_20:
	default:
		rf_reg18 |= RF18_BW_20M;
		rf_reg1a |= BIT(11) | BIT(10);
		break;
	case RTW_CHANNEL_WIDTH_40:
		/* RF bandwidth */
		rf_reg18 |= RF18_BW_40M;
		rf_reg1a |= BIT(12) | BIT(11);
		break;
	case RTW_CHANNEL_WIDTH_80:
		rf_reg18 |= RF18_BW_80M;
		rf_reg1a |= BIT(13) | BIT(10);
		break;
	}

	rtw_write_rf(rtwdev, RF_PATH_A, RF_CFGCH, RFREG_MASK, rf_reg18);
	rtw_write_rf(rtwdev, RF_PATH_B, RF_CFGCH, RFREG_MASK, rf_reg18);
	rtw_write_rf(rtwdev, RF_PATH_A, 0x1a, RFREG_MASK, rf_reg1a);
	rtw_write_rf(rtwdev, RF_PATH_B, 0x1a, RFREG_MASK, rf_reg1a);

	/* TX_CCK_IND workaround */
	if (bw == RTW_CHANNEL_WIDTH_40) {
		rtw_write_rf(rtwdev, RF_PATH_A, 0x1a, BIT(0), 0x1);
		rtw_write_rf(rtwdev, RF_PATH_B, 0x1a, BIT(0), 0x1);
		rtw_write_rf(rtwdev, RF_PATH_A, 0x1a, BIT(16), 0x0);
		rtw_write_rf(rtwdev, RF_PATH_B, 0x1a, BIT(16), 0x0);
	} else {
		rtw_write_rf(rtwdev, RF_PATH_A, 0x1a, BIT(0), 0x0);
		rtw_write_rf(rtwdev, RF_PATH_B, 0x1a, BIT(0), 0x0);
	}
}

static void rtw8822e_set_channel_bb(struct rtw_dev *rtwdev, u8 channel, u8 bw,
				    u8 primary_ch_idx)
{
	if (IS_CH_2G_BAND(channel)) {
		rtw_write32_clr(rtwdev, REG_BGCTRL, BITS_RX_IQ_WEIGHT);
		rtw_write32_set(rtwdev, REG_TXF4, BIT(20));
		rtw_write32_clr(rtwdev, REG_CCK_CHECK, BIT_CHECK_CCK_EN);
		rtw_write32_clr(rtwdev, REG_CCKTXONLY, BIT_BB_CCK_CHECK_EN);
		rtw_write32_mask(rtwdev, REG_CCAMSK, 0x3F000000, 0xF);

		switch (bw) {
		case RTW_CHANNEL_WIDTH_20:
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_CCK,
					 0x5);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_CCK,
					 0x5);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_OFDM,
					 0x6);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_OFDM,
					 0x6);
			break;
		case RTW_CHANNEL_WIDTH_40:
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_CCK,
					 0x4);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_CCK,
					 0x4);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_OFDM,
					 0x0);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_OFDM,
					 0x0);
			break;
		}
		if (channel == 13 || channel == 14)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x969);
		else if (channel == 11 || channel == 12)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x96a);
		else
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x9aa);
		if (channel == 14) {
			rtw_write32_mask(rtwdev, REG_TXF0, MASKHWORD, 0x3da0);
			rtw_write32_mask(rtwdev, REG_TXF1, MASKDWORD,
					 0x4962c931);
			rtw_write32_mask(rtwdev, REG_TXF2, MASKLWORD, 0x6aa3);
			rtw_write32_mask(rtwdev, REG_TXF3, MASKHWORD, 0xaa7b);
			rtw_write32_mask(rtwdev, REG_TXF4, MASKLWORD, 0xf3d7);
			rtw_write32_mask(rtwdev, REG_TXF5, MASKDWORD, 0x0);
			rtw_write32_mask(rtwdev, REG_TXF6, MASKDWORD,
					 0xff012455);
			rtw_write32_mask(rtwdev, REG_TXF7, MASKDWORD, 0xffff);
		} else {
			rtw_write32_mask(rtwdev, REG_TXF0, MASKHWORD, 0x5284);
			rtw_write32_mask(rtwdev, REG_TXF1, MASKDWORD,
					 0x3e18fec8);
			rtw_write32_mask(rtwdev, REG_TXF2, MASKLWORD, 0x0a88);
			rtw_write32_mask(rtwdev, REG_TXF3, MASKHWORD, 0xacc4);
			rtw_write32_mask(rtwdev, REG_TXF4, MASKLWORD, 0xc8b2);
			rtw_write32_mask(rtwdev, REG_TXF5, MASKDWORD,
					 0x00faf0de);
			rtw_write32_mask(rtwdev, REG_TXF6, MASKDWORD,
					 0x00122344);
			rtw_write32_mask(rtwdev, REG_TXF7, MASKDWORD,
					 0x0fffffff);
		}
		if (channel == 13)
			rtw_write32_mask(rtwdev, REG_TXDFIR0, 0x70, 0x3);
		else
			rtw_write32_mask(rtwdev, REG_TXDFIR0, 0x70, 0x1);
	} else if (IS_CH_5G_BAND(channel)) {
		rtw_write32_set(rtwdev, REG_CCKTXONLY, BIT_BB_CCK_CHECK_EN);
		rtw_write32_set(rtwdev, REG_CCK_CHECK, BIT_CHECK_CCK_EN);
		rtw_write32_set(rtwdev, REG_BGCTRL, BITS_RX_IQ_WEIGHT);
		rtw_write32_clr(rtwdev, REG_TXF4, BIT(20));
		rtw_write32_mask(rtwdev, REG_CCAMSK, 0x3F000000, 0x22);
		rtw_write32_mask(rtwdev, REG_TXDFIR0, 0x70, 0x3);
		if (IS_CH_5G_BAND_1(channel) || IS_CH_5G_BAND_2(channel)) {
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_OFDM,
					 0x1);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_OFDM,
					 0x1);
		} else if (IS_CH_5G_BAND_3(channel)) {
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_OFDM,
					 0x2);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_OFDM,
					 0x2);
		} else if (IS_CH_5G_BAND_4(channel)) {
			rtw_write32_mask(rtwdev, REG_RXAGCCTL0, BITS_RXAGC_OFDM,
					 0x3);
			rtw_write32_mask(rtwdev, REG_RXAGCCTL, BITS_RXAGC_OFDM,
					 0x3);
		}

		if (channel >= 36 && channel <= 51)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x494);
		else if (channel >= 52 && channel <= 55)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x493);
		else if (channel >= 56 && channel <= 111)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x453);
		else if (channel >= 112 && channel <= 119)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x452);
		else if (channel >= 120 && channel <= 172)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x412);
		else if (channel >= 173 && channel <= 177)
			rtw_write32_mask(rtwdev, REG_SCOTRK, 0xfff, 0x411);
	}

	switch (bw) {
	case RTW_CHANNEL_WIDTH_20:
		rtw_write32_mask(rtwdev, REG_DFIRBW, 0x3FF0, 0x19B);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xf, 0x0);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xffc0, 0x0);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700, 0x6);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700000, 0x6);
		rtw_write32_mask(rtwdev, REG_CCK_SOURCE, BIT_NBI_EN, 0x0);
		rtw_write32_mask(rtwdev, REG_SBD, BITS_SUBTUNE, 0x1);
		rtw_write32_mask(rtwdev, REG_PT_CHSMO, BIT_PT_OPT, 0x0);
		break;
	case RTW_CHANNEL_WIDTH_40:
		rtw_write32_mask(rtwdev, REG_CCKSB, BIT(4),
				 (primary_ch_idx == RTW_SC_20_UPPER ? 1 : 0));
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xf, 0x5);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xc0, 0x0);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xff00,
				 (primary_ch_idx | (primary_ch_idx << 4)));
		rtw_write32_mask(rtwdev, REG_CCK_SOURCE, BIT_NBI_EN, 0x1);
		rtw_write32_mask(rtwdev, REG_SBD, BITS_SUBTUNE, 0x1);
		rtw_write32_mask(rtwdev, REG_PT_CHSMO, BIT_PT_OPT, 0x1);
		break;
	case RTW_CHANNEL_WIDTH_80:
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xf, 0xa);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xc0, 0x0);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xff00,
				 (primary_ch_idx | (primary_ch_idx << 4)));
		rtw_write32_mask(rtwdev, REG_SBD, BITS_SUBTUNE, 0x6);
		rtw_write32_mask(rtwdev, REG_PT_CHSMO, BIT_PT_OPT, 0x1);
		break;
	case RTW_CHANNEL_WIDTH_5:
		rtw_write32_mask(rtwdev, REG_DFIRBW, 0x3FF0, 0x2AB);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xf, 0x0);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xffc0, 0x1);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700, 0x2);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700000, 0x4);
		rtw_write32_mask(rtwdev, REG_CCK_SOURCE, BIT_NBI_EN, 0x0);
		rtw_write32_mask(rtwdev, REG_SBD, BITS_SUBTUNE, 0x1);
		rtw_write32_mask(rtwdev, REG_PT_CHSMO, BIT_PT_OPT, 0x0);
		break;
	case RTW_CHANNEL_WIDTH_10:
		rtw_write32_mask(rtwdev, REG_DFIRBW, 0x3FF0, 0x2AB);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xf, 0x0);
		rtw_write32_mask(rtwdev, REG_TXBWCTL, 0xffc0, 0x2);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700, 0x4);
		rtw_write32_mask(rtwdev, REG_TXCLK, 0x700000, 0x5);
		rtw_write32_mask(rtwdev, REG_CCK_SOURCE, BIT_NBI_EN, 0x0);
		rtw_write32_mask(rtwdev, REG_SBD, BITS_SUBTUNE, 0x1);
		rtw_write32_mask(rtwdev, REG_PT_CHSMO, BIT_PT_OPT, 0x0);
		break;
	}
}

/* Write an AFE register and check that it was not lost: these writes can
 * race with the DAC clock.
 */
static void rtw8822e_write_check_afe(struct rtw_dev *rtwdev, u32 addr, u32 data)
{
	u32 wa = (addr >> 8) == 0x38 ? 0x3800 : 0x3900;
	u32 wd = (addr == 0x3800 || addr == 0x3900) ? data : 0xee32001f;
	int i;

	for (i = 0; i < 100; i++) {
		rtw_write32(rtwdev, 0x2dd4, 0x0);
		rtw_write32(rtwdev, addr, data);
		rtw_write32(rtwdev, addr, data);
		rtw_write32(rtwdev, 0x2dd4, 0x0);
		if (rtw_read32(rtwdev, wa))
			return;
		rtw_write32(rtwdev, wa, wd);
		rtw_write32(rtwdev, wa, wd);
	}
}

/* reset the DAC FIFOs after the TX clock was changed */
static void rtw8822e_dac_fifo_soft_reset(struct rtw_dev *rtwdev)
{
	static const u32 addrs[] = {0x3800, 0x382c, 0x3900, 0x392c};
	int i;

	for (i = 0; i < ARRAY_SIZE(addrs); i++) {
		rtw8822e_write_check_afe(rtwdev, addrs[i], 0xee30001f);
		rtw8822e_write_check_afe(rtwdev, addrs[i], 0xee32001f);
	}
}

/* TX backoff, scaling and spectral shaping, per band and bandwidth */
static void rtw8822e_set_channel_tx(struct rtw_dev *rtwdev, u8 channel, u8 bw)
{
	bool is_2g = IS_CH_2G_BAND(channel);

	if (is_2g && channel == 14) {
		rtw_write32_mask(rtwdev, 0x818, 0xf8000000, 0x1e); /* CCK backoff */
		rtw_write32_mask(rtwdev, 0x818, 0x07c00000, 0x7);  /* OFDM backoff */
		rtw_write32_mask(rtwdev, 0x81c, 0x001fc000, 0x8);  /* TX scaling */
	} else if (is_2g) {
		rtw_write32_mask(rtwdev, 0x818, 0xf8000000, 0x1a);
		rtw_write32_mask(rtwdev, 0x818, 0x07c00000, 0xc);
		rtw_write32_mask(rtwdev, 0x81c, 0x001fc000, 0x4);
	} else {
		rtw_write32_mask(rtwdev, 0x818, 0x07c00000, 0xc);
		rtw_write32_mask(rtwdev, 0x81c, 0x001fc000, 0x4);
	}

	if (bw == RTW_CHANNEL_WIDTH_5 || bw == RTW_CHANNEL_WIDTH_10) {
		/* CFR, no triangular shaping */
		rtw_write32_mask(rtwdev, 0xa74, BIT(31), 0x0);
		rtw_write32_mask(rtwdev, 0xa74, 0x3ff, 0x15);
		rtw_write32_mask(rtwdev, 0xa74, 0xffc00, 0x13);
		rtw_write32_mask(rtwdev, 0x808, 0x70, 0x1);
		rtw_write32_mask(rtwdev, 0x80c, 0xf, 0x5);
		rtw_write32_mask(rtwdev, 0x81c, MASKBYTE0, 0x0);
		rtw_write32_mask(rtwdev, 0x81c, 0xf000000, 0x0);
		rtw_write32_mask(rtwdev, 0x8a0, 0xf0000000, 0x0);
	} else {
		/* CFR and triangular shaping */
		rtw_write32_mask(rtwdev, 0xa74, BIT(31), 0x1);
		rtw_write32_mask(rtwdev, 0x808, 0x70, 0x3);
		rtw_write32_mask(rtwdev, 0xa74, 0x3ff, is_2g ? 0x15 : 0x3f);
		rtw_write32_mask(rtwdev, 0xa74, 0xffc00, is_2g ? 0x13 : 0x3f);
		rtw_write32_mask(rtwdev, 0x80c, 0xf, is_2g ? 0x5 : 0x8);
		rtw_write32_mask(rtwdev, 0x81c, MASKBYTE0, is_2g ? 0xff : 0x55);
		rtw_write32_mask(rtwdev, 0x81c, 0xf000000, is_2g ? 0x0 : 0x7);
		rtw_write32_mask(rtwdev, 0x8a0, 0xf0000000, is_2g ? 0xb : 0x0);
	}

	rtw8822e_dac_fifo_soft_reset(rtwdev);
}

static void rtw8822e_set_csi_mask(struct rtw_dev *rtwdev, u32 tone_idx, u8 weight)
{
	rtw_write32_mask(rtwdev, 0x1ee8, 0x3, 0x3);
	rtw_write32_mask(rtwdev, 0x1d94, BIT(31) | BIT(30), 0x1);
	rtw_write32_mask(rtwdev, 0x1d94, MASKBYTE2, (tone_idx >> 1) & 0xff);
	rtw_write32_mask(rtwdev, 0x1d94, tone_idx & 0x1 ? 0xf0 : 0xf, weight);
	rtw_write32_mask(rtwdev, 0x1ee8, 0x3, 0x0);
}

static void rtw8822e_clean_csi_mask(struct rtw_dev *rtwdev)
{
	static const u8 tone_idx[] = {7, 8, 16, 55, 56, 103, 104, 112};
	int i;

	rtw_write32_mask(rtwdev, 0x1ee8, 0x3, 0x3);
	rtw_write32_mask(rtwdev, 0x1d94, BIT(31) | BIT(30), 0x1);
	for (i = 0; i < ARRAY_SIZE(tone_idx); i++) {
		rtw_write32_mask(rtwdev, 0x1d94, MASKBYTE2, tone_idx[i]);
		rtw_write32_mask(rtwdev, 0x1d94, MASKBYTE0, 0x0);
	}
	rtw_write32_mask(rtwdev, 0x1ee8, 0x3, 0x0);
}

static void rtw8822e_set_manual_nbi(struct rtw_dev *rtwdev, bool en, u32 tone_idx)
{
	rtw_write32_mask(rtwdev, 0x1944, 0x001ff000, en ? tone_idx : 0);
	rtw_write32_mask(rtwdev, 0x4044, 0x001ff000, en ? tone_idx : 0);
	rtw_write32_mask(rtwdev, 0x1940, BIT(31), en);
	rtw_write32_mask(rtwdev, 0x4040, BIT(31), en);
	rtw_write32_mask(rtwdev, 0x818, BIT(11), en);
	rtw_write32_mask(rtwdev, 0x1d3c, 0x78000000, en ? 0xf : 0x0);
}

static void rtw8822e_set_nbi_wa(struct rtw_dev *rtwdev, bool en, u8 bw)
{
	u32 v1944 = (en && bw == RTW_CHANNEL_WIDTH_40) ? 0x0 : 0x3;

	rtw_write32_mask(rtwdev, 0x810, 0xf, en ? 0x7 : 0x0);
	rtw_write32_mask(rtwdev, 0x810, 0xf0000, en ? 0x7 : 0x0);
	rtw_write32_mask(rtwdev, 0x88c, 0x30000, en ? 0x3 : 0x2);
	rtw_write32_mask(rtwdev, 0x1944, 0x300, v1944);
	rtw_write32_mask(rtwdev, 0x4044, 0x300, v1944);
}

struct rtw8822e_spur {
	u8 cch;
	u8 bw;
	bool nbi;		/* manual NBI at tone 'nbi_tone' */
	u16 nbi_tone;
	u8 n_csi;
	u8 csi_tone[3];
	u8 csi_weight;
	u16 pd;			/* packet detection, 0xc24[15:0] */
};

static const struct rtw8822e_spur rtw8822e_spurs[] = {
	{153, RTW_CHANNEL_WIDTH_20, true, 112, 3, {111, 112, 113}, 0xa, 0x60e0},
	{161, RTW_CHANNEL_WIDTH_20, true, 112, 1, {112}, 0xa, 0x60e0},
	{169, RTW_CHANNEL_WIDTH_20, true, 112, 1, {112}, 0xa, 0x60e0},
	{151, RTW_CHANNEL_WIDTH_40, true, 16, 3, {15, 16, 17}, 0xa, 0x00e0},
	{159, RTW_CHANNEL_WIDTH_40, true, 16, 1, {16}, 0xa, 0x00e0},
	{167, RTW_CHANNEL_WIDTH_40, true, 16, 1, {16}, 0xa, 0x00e0},
	{155, RTW_CHANNEL_WIDTH_80, true, 208, 3, {207, 208, 209}, 0xa, 0xc0e0},
	{171, RTW_CHANNEL_WIDTH_80, true, 208, 1, {208}, 0xa, 0xc0e0},
	{54, RTW_CHANNEL_WIDTH_40, false, 0, 1, {32}, 0xc, 0x00ff},
	{102, RTW_CHANNEL_WIDTH_40, false, 0, 1, {32}, 0xc, 0x00ff},
	{118, RTW_CHANNEL_WIDTH_40, false, 0, 1, {32}, 0xc, 0x00ff},
	{58, RTW_CHANNEL_WIDTH_80, false, 0, 1, {224}, 0xa, 0x00ff},
	{106, RTW_CHANNEL_WIDTH_80, false, 0, 1, {224}, 0xa, 0x00ff},
	{122, RTW_CHANNEL_WIDTH_80, false, 0, 1, {224}, 0xa, 0x00ff},
};

/* mask the known spurs of the chip on the channels they fall into */
static void rtw8822e_spur_eliminate(struct rtw_dev *rtwdev, u8 cch, u8 bw)
{
	const struct rtw8822e_spur *s = NULL;
	int i;

	for (i = 0; i < ARRAY_SIZE(rtw8822e_spurs); i++) {
		if (rtw8822e_spurs[i].cch == cch && rtw8822e_spurs[i].bw == bw) {
			s = &rtw8822e_spurs[i];
			break;
		}
	}

	/* no automatic NBI detection */
	rtw_write32_mask(rtwdev, 0x818, BIT(3), 0x0);
	rtw_write32_mask(rtwdev, 0x1d3c, 0x78000000, 0x0);

	if (!s) {
		rtw8822e_set_manual_nbi(rtwdev, false, 0);
		rtw8822e_set_nbi_wa(rtwdev, false, bw);
		rtw8822e_clean_csi_mask(rtwdev);
		rtw_write32_mask(rtwdev, 0xc0c, BIT(3), 0x0);
		rtw_write32_mask(rtwdev, 0xc24, MASKLWORD, 0x00ff);
		return;
	}

	rtw_write32_mask(rtwdev, 0xc0c, BIT(3), 0x1);
	rtw8822e_clean_csi_mask(rtwdev);
	rtw8822e_set_manual_nbi(rtwdev, s->nbi, s->nbi_tone);
	rtw8822e_set_nbi_wa(rtwdev, s->nbi, bw);
	for (i = 0; i < s->n_csi; i++)
		rtw8822e_set_csi_mask(rtwdev, s->csi_tone[i], s->csi_weight);
	rtw_write32_mask(rtwdev, 0xc24, MASKLWORD, s->pd);
}

static void rtw8822e_set_channel(struct rtw_dev *rtwdev, u8 channel, u8 bw,
				 u8 primary_chan_idx)
{
	rtw8822e_set_channel_bb(rtwdev, channel, bw, primary_chan_idx);
	rtw_set_channel_mac(rtwdev, channel, bw, primary_chan_idx);
	rtw8822e_set_channel_rf(rtwdev, channel, bw);
	rtw8822e_set_channel_tx(rtwdev, channel, bw);
	rtw8822e_spur_eliminate(rtwdev, channel, bw);
	rtw8822x_toggle_igi(rtwdev);
}

static void rtw8822e_do_lck(struct rtw_dev *rtwdev)
{
	u32 val;

	/* AAC (amplitude) calibration */
	rtw_write_rf(rtwdev, RF_PATH_A, 0xca, BIT(0), 0x0);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xca, BIT(0), 0x1);
	if (read_poll_timeout(rtw_read_rf, val, val != 0x1, 1000, 100000, true,
			      rtwdev, RF_PATH_A, 0xc9, BIT(5)))
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[LCK] AAC timeout\n");

	/* RT (resistor tuning) calibration */
	rtw_write_rf(rtwdev, RF_PATH_A, 0xcc, BIT(18), 0x0);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xcc, BIT(18), 0x1);
	if (read_poll_timeout(rtw_read_rf, val, val != 0x1, 1000, 100000, true,
			      rtwdev, RF_PATH_A, 0xce, BIT(11)))
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[LCK] RT timeout\n");
	rtw_write_rf(rtwdev, RF_PATH_A, 0xcc, BIT(18), 0x0);
}

static void rtw8822e_do_iqk(struct rtw_dev *rtwdev)
{
	struct rtw_iqk_para para = {0};
	u8 iqk_chk;
	int ret;

	para.clear = 1;
	rtw_fw_do_iqk(rtwdev, &para);

	ret = read_poll_timeout(rtw_read8, iqk_chk, iqk_chk == IQK_DONE_8822E,
				20000, 300000, false, rtwdev, REG_RPT_CIP);
	if (ret)
		rtw_warn(rtwdev, "failed to poll iqk status bit\n");

	/* clear the IQK status of both paths */
	rtw_write32_mask(rtwdev, REG_NCTL0, 0x6, 0x1);
	rtw_write8(rtwdev, REG_IQKSTAT, 0x0);
	rtw_write32_mask(rtwdev, REG_NCTL0, 0x6, 0x0);
	rtw_write8(rtwdev, REG_IQKSTAT, 0x0);
}

struct dpk_cfg_pair {
	u32 addr;
	u32 bitmask;
	u32 data;
};

void rtw8822e_parse_tbl_dpk(struct rtw_dev *rtwdev,
			    const struct rtw_table *tbl)
{
	const struct dpk_cfg_pair *p = tbl->data;
	const struct dpk_cfg_pair *end = p + tbl->size / 3;

	BUILD_BUG_ON(sizeof(struct dpk_cfg_pair) != sizeof(u32) * 3);

	for (; p < end; p++)
		rtw_write32_mask(rtwdev, p->addr, p->bitmask, p->data);
}

/* DPK (digital predistortion) of the RTL8822E: different from the RTL8822C,
 * the calibration runs in the KIP engine and is driven by one-shot commands.
 */
#define RTW8822E_DPK_PATH_NUM		2

enum rtw8822e_dpk_action {
	RTW8822E_DPK_SYNC_DC,
	RTW8822E_DPK_DAGC,
	RTW8822E_DPK_MDPK_DC,
	RTW8822E_DPK_GAIN_LOSS,
	RTW8822E_DPK_DO_DPK,
	RTW8822E_DPK_ON,
	RTW8822E_DPK_LBK_RXIQK,
};

static const u32 rtw8822e_dpk_bb_regs[] = {
	0x520, 0x1d58, 0x1a00, 0x1864, 0x4164, 0x180c, 0x410c, 0x186c,
	0x416c, 0x1e70, 0x80c, 0x1d70, 0x1e7c, 0x18a4, 0x41a4,
};

static const u32 rtw8822e_dpk_kip_regs[] = {0x1b3c, 0x1b70};

static const u32 rtw8822e_dpk_rf_regs[] = {0x1a, 0x55, 0x87, 0x90, 0xde, 0xdf};

static void rtw8822e_dpk_set_page(struct rtw_dev *rtwdev, u8 page)
{
	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1), page);
}

static u8 rtw8822e_dpk_thermal_read(struct rtw_dev *rtwdev, u8 path)
{
	rtw_write_rf(rtwdev, path, 0x42, BIT(19), 0x1);
	rtw_write_rf(rtwdev, path, 0x42, BIT(19), 0x0);
	rtw_write_rf(rtwdev, path, 0x42, BIT(19), 0x1);
	fsleep(15);

	return (u8)rtw_read_rf(rtwdev, path, 0x42, 0x7e);
}

/* returns true on timeout */
static bool rtw8822e_dpk_one_shot(struct rtw_dev *rtwdev, u8 path, u8 action)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u8 bw = dpk_info->dpk_bw == 0x1 ? 2 : 1;	/* RF 0x18 bandwidth 1 = 80 MHz */
	u16 dpk_cmd;
	u8 cmd, val;
	int ret;

	switch (action) {
	case RTW8822E_DPK_SYNC_DC:
		cmd = 0x10 + bw;
		break;
	case RTW8822E_DPK_DAGC:
		cmd = 0x13 + path;
		break;
	case RTW8822E_DPK_MDPK_DC:
		cmd = 0x15 + bw;
		break;
	case RTW8822E_DPK_GAIN_LOSS:
		cmd = 0x18 + path;
		break;
	case RTW8822E_DPK_DO_DPK:
		cmd = 0x1a + path;
		break;
	case RTW8822E_DPK_ON:
		cmd = 0x1c + path;
		break;
	case RTW8822E_DPK_LBK_RXIQK:
	default:
		cmd = 0xe;
		break;
	}

	rtw8822x_dpk_set_gnt_wl(rtwdev, true);

	if (action != RTW8822E_DPK_ON)
		rtw_write_rf(rtwdev, path, 0x00, 0xf0000, 0x5);

	if (action == RTW8822E_DPK_LBK_RXIQK)
		dpk_cmd = (cmd << 8) | (0x19 + path * 0x10);
	else
		dpk_cmd = (cmd << 8) | 0x4c;

	rtw_write32(rtwdev, REG_NCTL0, dpk_cmd);
	rtw_write32(rtwdev, REG_NCTL0, dpk_cmd + 1);

	ret = read_poll_timeout(rtw_read8, val, val == 0x55, 10, 20000, false,
				rtwdev, REG_RPT_CIP);

	rtw8822x_dpk_set_gnt_wl(rtwdev, false);
	rtw_write8(rtwdev, REG_IQKSTAT, 0x0);

	if (ret)
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[DPK] path %u action %u timeout\n",
			path, action);

	return ret != 0;
}

static void rtw8822e_dpk_information(struct rtw_dev *rtwdev)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u32 rf18 = rtw_read_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK);

	dpk_info->dpk_band = (rf18 & BIT(16)) >> 16;	/* 0: 2G, 1: 5G */
	dpk_info->dpk_ch = rf18 & 0xff;
	dpk_info->dpk_bw = (rf18 & 0x3000) >> 12;	/* 3/2/1: 20/40/80 */
}

static void rtw8822e_dpk_result_reset(struct rtw_dev *rtwdev)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u8 path;

	bitmap_zero(dpk_info->dpk_path_ok, DPK_RF_PATH_NUM);
	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		dpk_info->dpk_txagc[path] = 0;
		dpk_info->dpk_gs[path] = 0x5b;
		dpk_info->pre_pwsf[path] = 0;
	}
}

static void rtw8822e_dpk_mac_bb_setting(struct rtw_dev *rtwdev)
{
	rtw8822x_dpk_tx_pause(rtwdev);

	/* TSSI mode off during the calibration (restored with the BB regs) */
	if (rtw_read32_mask(rtwdev, 0x1e7c, BIT(30))) {
		rtw_write32_mask(rtwdev, 0x1e7c, BIT(30), 0x0);
		rtw_write32_mask(rtwdev, 0x18a4, BIT(28), 0x0);
		rtw_write32_mask(rtwdev, 0x41a4, BIT(28), 0x0);
	}

	rtw_write32_mask(rtwdev, 0x1e24, BIT(17), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, 0xf0000000, 0x7);
	rtw_write32_mask(rtwdev, 0x1d58, 0xff8, 0x1ff);	/* OFDM CCA off */
	rtw_write32_mask(rtwdev, 0x1a00, BIT(1) | BIT(0), 0x2);	/* CCK CCA off */
	rtw_write32_mask(rtwdev, 0x1864, BIT(31), 0x1);
	rtw_write32_mask(rtwdev, 0x4164, BIT(31), 0x1);
	rtw_write32_mask(rtwdev, 0x180c, BIT(27), 0x1);
	rtw_write32_mask(rtwdev, 0x410c, BIT(27), 0x1);
	rtw_write32_mask(rtwdev, 0x186c, BIT(7), 0x1);
	rtw_write32_mask(rtwdev, 0x416c, BIT(7), 0x1);
	rtw_write32_mask(rtwdev, 0x180c, BIT(1) | BIT(0), 0x0);
	rtw_write32_mask(rtwdev, 0x410c, BIT(1) | BIT(0), 0x0);
	rtw_write32_mask(rtwdev, 0x80c, 0xf, 0x8);
}

static void rtw8822e_dpk_afe_setting(struct rtw_dev *rtwdev, bool is_do_dpk)
{
	rtw_write32(rtwdev, 0x1c38, 0x0);
	if (is_do_dpk) {
		rtw_write32_mask(rtwdev, 0x1830, BIT(30), 0x0);
		rtw_write32_mask(rtwdev, 0x1860, 0xfffff000, 0xf0001);
		rtw_write32_mask(rtwdev, 0x4130, BIT(30), 0x0);
		rtw_write32_mask(rtwdev, 0x4160, 0xfffff000, 0xf0001);
		rtw_write32(rtwdev, 0x1c38, 0xffffffff);
	} else {
		rtw_write32_mask(rtwdev, 0x1830, BIT(30), 0x1);
		rtw_write32_mask(rtwdev, 0x4130, BIT(30), 0x1);
		rtw_write32(rtwdev, 0x1c38, 0xffa1005e);
	}
	rtw8822e_dac_fifo_soft_reset(rtwdev);
}

static void rtw8822e_dpk_pre_setting(struct rtw_dev *rtwdev)
{
	u8 path;

	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		rtw8822e_dpk_set_page(rtwdev, path);
		rtw_write32(rtwdev, 0x1b08, 0x00000080);
		rtw_write32_mask(rtwdev, 0x1b20, 0xc0000000, 0x3);
		rtw_write32_mask(rtwdev, 0x1b20, BIT(25), 0x0);
	}
	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32(rtwdev, 0x1b08, 0xb000c000);
}

static void rtw8822e_dpk_rf_setting(struct rtw_dev *rtwdev, u8 path)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;

	if (dpk_info->dpk_band == 0x0) {
		rtw_write_rf(rtwdev, path, 0x00, RFREG_MASK, 0x50014);
		rtw_write_rf(rtwdev, path, 0x88, BIT(6) | BIT(5) | BIT(4), 0x1);
		rtw_write_rf(rtwdev, path, 0x88, 0xf, 0x1);
		rtw_write_rf(rtwdev, path, 0xdf, BIT(16), 0x1);
		rtw_write_rf(rtwdev, path, 0x87, BIT(19) | BIT(18), 0x1);
	} else {
		rtw_write_rf(rtwdev, path, 0x00, RFREG_MASK, 0x50016);
		rtw_write_rf(rtwdev, path, 0x8b, BIT(10) | BIT(9) | BIT(8), 0x2);
		rtw_write_rf(rtwdev, path, 0xdf, BIT(17), 0x1);
		rtw_write_rf(rtwdev, path, 0x89, BIT(1) | BIT(0), 0x1);
	}
	rtw_write_rf(rtwdev, path, 0x89, BIT(12), 0x1);
	rtw_write_rf(rtwdev, path, 0xdf, BIT(3), 0x1);
	rtw_write_rf(rtwdev, path, 0x8a, 0xf0000, 0xe);
	rtw_write_rf(rtwdev, path, 0x00, 0x3e0, 0xc);	/* PGA2 */
	rtw_write_rf(rtwdev, path, 0x1a, BIT(11) | BIT(10), 0x0);	/* RXBB BW */

	fsleep(100);	/* TIA loop */
}

static void rtw8822e_rx_dck(struct rtw_dev *rtwdev, u8 path)
{
	rtw_write_rf(rtwdev, path, 0x92, BIT(0), 0x0);
	rtw_write_rf(rtwdev, path, 0x93, BIT(6), 0x0);
	rtw_write_rf(rtwdev, path, 0x92, BIT(0), 0x1);
	usleep_range(1500, 1600);
	rtw_write_rf(rtwdev, path, 0x92, BIT(0), 0x0);
	rtw_write_rf(rtwdev, path, 0x93, BIT(6), 0x1);
	rtw_write_rf(rtwdev, path, 0x92, BIT(0), 0x1);
	usleep_range(1500, 1600);
	rtw_write_rf(rtwdev, path, 0x92, BIT(0), 0x0);
}

static void rtw8822e_dpk_rxdck(struct rtw_dev *rtwdev, u8 path)
{
	rtw8822x_dpk_set_gnt_wl(rtwdev, true);
	rtw_write_rf(rtwdev, path, 0x00, 0xf0000, 0x5);
	rtw8822e_rx_dck(rtwdev, path);
	rtw8822x_dpk_set_gnt_wl(rtwdev, false);
}

static u16 rtw8822e_dpk_dgain_read(struct rtw_dev *rtwdev)
{
	rtw_write32_mask(rtwdev, 0x1bd4, 0x001f0000, 0x0);

	return rtw_read32_mask(rtwdev, 0x1bfc, 0x0fff0000);
}

/* returns true if the DC offset or the correlation is out of range */
static bool rtw8822e_dpk_dc_corr_check(struct rtw_dev *rtwdev, u8 path)
{
	u16 dc_i, dc_q;
	u8 corr_val;

	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, 0x1bd4, 0x003f0000, 0x9);
	dc_i = rtw_read32_mask(rtwdev, 0x1bfc, 0x0fff0000);
	dc_q = rtw_read32_mask(rtwdev, 0x1bfc, 0x00000fff);
	if (dc_i >> 11)
		dc_i = 0x1000 - dc_i;
	if (dc_q >> 11)
		dc_q = 0x1000 - dc_q;

	rtw_write32_mask(rtwdev, 0x1bd4, 0x001f0000, 0x0);
	corr_val = rtw_read32_mask(rtwdev, 0x1bfc, 0x0000ff00);

	return dc_i > 200 || dc_q > 200 || corr_val < 150;
}

static bool rtw8822e_dpk_sync(struct rtw_dev *rtwdev, u8 path)
{
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_SYNC_DC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_DAGC);

	return rtw8822e_dpk_dc_corr_check(rtwdev, path);
}

/* leave the KIP SRAM read mode the vendor uses to dump it after a failed sync */
static void rtw8822e_dpk_rxsram(struct rtw_dev *rtwdev)
{
	rtw_write32(rtwdev, REG_NCTL0, 0x0);
	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32(rtwdev, 0x1bd4, 0x000200f1);
	rtw_write32(rtwdev, 0x1bd4, 0x000200f0);
	rtw_write32(rtwdev, 0x1bf4, 0x15020010);
	rtw_write32(rtwdev, 0x1bd4, 0x13040000);
}

static void rtw8822e_dpk_lbk_rxiqk(struct rtw_dev *rtwdev, u8 path)
{
	u32 reg_rf0;

	rtw8822e_dpk_set_page(rtwdev, path);
	reg_rf0 = rtw_read_rf(rtwdev, path, 0x00, RFREG_MASK);
	rtw_write32_mask(rtwdev, 0x1b20, 0xc0000000, 0x3);
	rtw_write32_mask(rtwdev, 0x1b24, RFREG_MASK, 0x501ec);
	rtw_write32_mask(rtwdev, 0x1bcc, 0x3f, 0x1b);
	rtw_write32_mask(rtwdev, 0x1b2c, 0x3f, 0x18);

	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_LBK_RXIQK);

	rtw_write_rf(rtwdev, path, 0x00, RFREG_MASK, reg_rf0);
	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, 0x1b20, 0xc0000000, 0x3);
	rtw_write32_mask(rtwdev, 0x1b20, BIT(25), 0x0);
}

static u8 rtw8822e_dpk_gainloss(struct rtw_dev *rtwdev, u8 path)
{
	u8 result;

	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_SYNC_DC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_DAGC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_MDPK_DC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_GAIN_LOSS);

	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, 0x1b48, BIT(14), 0x1);
	rtw_write32_mask(rtwdev, 0x1bd4, 0x003f0000, 0x6);
	result = rtw_read32_mask(rtwdev, 0x1bfc, 0x000000f0);
	rtw_write32_mask(rtwdev, 0x1b48, BIT(14), 0x0);

	return result;
}

/* The vendor driver compares the first PA scan sample with itself (it
 * derives the second value from the first read), so its check reduces to
 * "the first sample is zero". Keep that tested behaviour.
 */
static u8 rtw8822e_dpk_pas_check(struct rtw_dev *rtwdev, u8 path)
{
	u32 val, i, q;

	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32(rtwdev, 0x1bd4, 0x00060000);
	rtw_write32(rtwdev, 0x1b4c, 0x00080000);
	val = rtw_read32(rtwdev, 0x1bfc);
	rtw_write32(rtwdev, 0x1b4c, 0x3f080000);
	rtw_read32(rtwdev, 0x1bfc);
	rtw_write32(rtwdev, 0x1b4c, 0x00000000);

	q = val >> 16;
	i = val & 0xffff;
	if (i >> 15)
		i = 0x10000 - i;
	if (q >> 15)
		q = 0x10000 - q;

	return (i * i + q * q) ? 0 : 1;
}

enum rtw8822e_dpk_agc_state {
	RTW8822E_DPK_AGC_SYNC,
	RTW8822E_DPK_AGC_GAIN_HIGH,
	RTW8822E_DPK_AGC_GAIN_LOW,
	RTW8822E_DPK_AGC_GAINLOSS,
	RTW8822E_DPK_AGC_GL_HIGH,
	RTW8822E_DPK_AGC_GL_LOW,
	RTW8822E_DPK_AGC_DONE,
};

/* find the PGA gain and TX AGC for the calibration; true if the sync failed */
static bool rtw8822e_dpk_pas_agc(struct rtw_dev *rtwdev, u8 path)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u8 state = RTW8822E_DPK_AGC_SYNC, agc_cnt = 0, pas_ind;
	bool is_fail = false, goout = false, limited_pga = false;
	int tmp_pga = 0, tmp_txagc = 0, tmp_gl_idx = 0;
	u16 dgain;

	do {
		switch (state) {
		case RTW8822E_DPK_AGC_SYNC:
			is_fail = rtw8822e_dpk_sync(rtwdev, path);
			dgain = rtw8822e_dpk_dgain_read(rtwdev);
			tmp_pga = rtw_read_rf(rtwdev, path, 0x00, 0x003e0);
			tmp_txagc = rtw_read_rf(rtwdev, path, 0x00, 0x0001f);
			if (is_fail) {
				rtw8822e_dpk_rxsram(rtwdev);
				goout = true;
				break;
			}
			if (agc_cnt == 0)
				rtw8822e_dpk_lbk_rxiqk(rtwdev, path);
			if (dgain > 1535 && !limited_pga)
				state = RTW8822E_DPK_AGC_GAIN_LOW;
			else if (dgain < 768 && !limited_pga)
				state = RTW8822E_DPK_AGC_GAIN_HIGH;
			else
				state = RTW8822E_DPK_AGC_GAINLOSS;
			break;
		case RTW8822E_DPK_AGC_GAIN_HIGH:
			if (tmp_pga > 0xe)
				rtw_write_rf(rtwdev, path, 0x00, 0x003e0, 0xc);
			else if (tmp_pga > 0xb)
				rtw_write_rf(rtwdev, path, 0x00, 0x003e0, 0x0);
			else
				limited_pga = true;
			state = RTW8822E_DPK_AGC_SYNC;
			agc_cnt++;
			break;
		case RTW8822E_DPK_AGC_GAIN_LOW:
			if (tmp_pga < 0xc)
				rtw_write_rf(rtwdev, path, 0x00, 0x003e0, 0xc);
			else if (tmp_pga < 0xf)
				rtw_write_rf(rtwdev, path, 0x00, 0x003e0, 0xf);
			else
				limited_pga = true;
			state = RTW8822E_DPK_AGC_SYNC;
			agc_cnt++;
			break;
		case RTW8822E_DPK_AGC_GAINLOSS:
			tmp_gl_idx = rtw8822e_dpk_gainloss(rtwdev, path);
			pas_ind = rtw8822e_dpk_pas_check(rtwdev, path);
			if (pas_ind == 2 && tmp_gl_idx > 0)
				state = RTW8822E_DPK_AGC_GL_LOW;
			else if ((tmp_gl_idx == 0 && pas_ind == 1) || tmp_gl_idx >= 5)
				state = RTW8822E_DPK_AGC_GL_HIGH;
			else if (tmp_gl_idx == 0)
				state = RTW8822E_DPK_AGC_GL_LOW;
			else
				state = RTW8822E_DPK_AGC_DONE;
			break;
		case RTW8822E_DPK_AGC_GL_HIGH:
			if (tmp_txagc == 0x0) {
				goout = true;
				break;
			}
			/* the vendor driver lets this wrap around; stay at 0 */
			tmp_txagc = max(tmp_txagc - 3, 0);
			rtw_write_rf(rtwdev, path, 0x00, 0x0001f, tmp_txagc);
			limited_pga = false;
			state = RTW8822E_DPK_AGC_GAINLOSS;
			agc_cnt++;
			break;
		case RTW8822E_DPK_AGC_GL_LOW:
			if (tmp_txagc == 0x1f) {
				goout = true;
				break;
			}
			tmp_txagc = min(tmp_txagc + 2, 0x1f);
			rtw_write_rf(rtwdev, path, 0x00, 0x0001f, tmp_txagc);
			limited_pga = false;
			state = RTW8822E_DPK_AGC_GAINLOSS;
			agc_cnt++;
			break;
		case RTW8822E_DPK_AGC_DONE:
		default:
			tmp_txagc = max(tmp_txagc - tmp_gl_idx, 0);
			rtw_write_rf(rtwdev, path, 0x00, 0x0001f, tmp_txagc);
			rtw8822e_dpk_set_page(rtwdev, path);
			rtw_write32_mask(rtwdev, 0x1b64, MASKBYTE3, tmp_txagc);
			dpk_info->dpk_txagc[path] = tmp_txagc;
			goout = true;
			break;
		}
	} while (!goout && agc_cnt < 6);

	return is_fail;
}

static void rtw8822e_dpk_mdpk(struct rtw_dev *rtwdev, u8 path)
{
	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32_mask(rtwdev, 0x1bd4, 0x000000f0, 0xf);	/* clocks on */

	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_SYNC_DC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_DAGC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_MDPK_DC);
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_DO_DPK);

	rtw_write_rf(rtwdev, path, 0x00, 0xf0000, 0x3);	/* RX mode */
}

static void rtw8822e_dpk_by_path(struct rtw_dev *rtwdev, u8 path)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u8 t1, t2;

	dpk_info->thermal_dpk[path] = rtw8822e_dpk_thermal_read(rtwdev, path);
	rtw8822e_dpk_rf_setting(rtwdev, path);
	rtw8822e_dpk_rxdck(rtwdev, path);
	t1 = rtw8822e_dpk_thermal_read(rtwdev, path);

	if (rtw8822e_dpk_pas_agc(rtwdev, path))
		return;

	rtw8822e_dpk_mdpk(rtwdev, path);
	t2 = rtw8822e_dpk_thermal_read(rtwdev, path);
	dpk_info->thermal_dpk_delta[path] = abs(t2 - t1);

	set_bit(path, dpk_info->dpk_path_ok);
}

static void rtw8822e_dpk_on(struct rtw_dev *rtwdev, u8 path)
{
	rtw8822e_dpk_one_shot(rtwdev, path, RTW8822E_DPK_ON);
	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, 0x1b20, BIT(31) | BIT(30), 0x0);
	rtw_write32(rtwdev, 0x1b08, 0x00000000);
}

static void rtw8822e_dpk_enable_disable(struct rtw_dev *rtwdev)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	bool en_a = test_bit(RF_PATH_A, dpk_info->dpk_path_ok);
	bool en_b = test_bit(RF_PATH_B, dpk_info->dpk_path_ok);

	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32_mask(rtwdev, 0x1b08, BIT(15), !en_a);
	rtw_write32_mask(rtwdev, 0x1b04, 0xff, dpk_info->dpk_gs[RF_PATH_A]);
	rtw_write32_mask(rtwdev, 0x1b60, BIT(15), !en_b);
	rtw_write32_mask(rtwdev, 0x1b5c, 0xff, dpk_info->dpk_gs[RF_PATH_B]);
	rtw8822e_dpk_set_page(rtwdev, 0x0);
}

static void rtw8822e_dpk_force_bypass(struct rtw_dev *rtwdev)
{
	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32_mask(rtwdev, 0x1b08, BIT(15) | BIT(14), 0x3);
	rtw_write32_mask(rtwdev, 0x1b04, 0xff, 0x5b);
	rtw_write32_mask(rtwdev, 0x1b60, BIT(15) | BIT(14), 0x3);
	rtw_write32_mask(rtwdev, 0x1b5c, 0xff, 0x5b);
	rtw8822e_dpk_set_page(rtwdev, 0x0);
}

static void rtw8822e_do_dpk(struct rtw_dev *rtwdev)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	struct rtw_efuse *efuse = &rtwdev->efuse;
	u32 bb_backup[ARRAY_SIZE(rtw8822e_dpk_bb_regs)];
	u32 kip_backup[ARRAY_SIZE(rtw8822e_dpk_kip_regs)][RTW8822E_DPK_PATH_NUM];
	u32 rf_backup[ARRAY_SIZE(rtw8822e_dpk_rf_regs)][RTW8822E_DPK_PATH_NUM];
	bool is_2g = rtwdev->hal.current_band_type == RTW_BAND_2G;
	u8 rfe = efuse->rfe_option;
	int i, path;

	if ((is_2g && efuse->ext_pa_2g) || (!is_2g && efuse->ext_pa_5g) ||
	    rfe == 21 || rfe == 22 || ((rfe == 23 || rfe == 24) && is_2g)) {
		rtw8822e_dpk_force_bypass(rtwdev);
		return;
	}

	rtw8822e_dpk_information(rtwdev);

	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_bb_regs); i++)
		bb_backup[i] = rtw_read32(rtwdev, rtw8822e_dpk_bb_regs[i]);
	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_rf_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++)
			rf_backup[i][path] = rtw_read_rf(rtwdev, path,
							 rtw8822e_dpk_rf_regs[i],
							 RFREG_MASK);
	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_kip_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rtw8822e_dpk_set_page(rtwdev, path);
			kip_backup[i][path] = rtw_read32(rtwdev,
							 rtw8822e_dpk_kip_regs[i]);
		}

	rtw8822e_dpk_result_reset(rtwdev);
	rtw8822e_dpk_mac_bb_setting(rtwdev);
	rtw8822e_dpk_afe_setting(rtwdev, true);
	rtw8822e_dpk_pre_setting(rtwdev);

	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++)
		rtw8822e_dpk_by_path(rtwdev, path);
	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++)
		rtw8822e_dpk_on(rtwdev, path);

	rtw8822e_dpk_afe_setting(rtwdev, false);
	rtw8822e_dpk_enable_disable(rtwdev);

	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_kip_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rtw8822e_dpk_set_page(rtwdev, path);
			rtw_write32(rtwdev, rtw8822e_dpk_kip_regs[i],
				    kip_backup[i][path]);
		}
	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_rf_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++)
			rtw_write_rf(rtwdev, path, rtw8822e_dpk_rf_regs[i],
				     RFREG_MASK, rf_backup[i][path]);

	rtw8822x_dpk_set_gnt_wl(rtwdev, true);
	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		rtw_write_rf(rtwdev, path, 0x00, RFREG_MASK, 0x30000);
		rtw8822e_rx_dck(rtwdev, path);
	}
	rtw8822x_dpk_set_gnt_wl(rtwdev, false);

	rtw_write32(rtwdev, 0x1d70, 0x50505050);	/* toggle IGI */
	for (i = 0; i < ARRAY_SIZE(rtw8822e_dpk_bb_regs); i++)
		rtw_write32(rtwdev, rtw8822e_dpk_bb_regs[i], bb_backup[i]);

	/* KIP clock off */
	rtw8822e_dpk_set_page(rtwdev, 0x2);
	rtw_write32_mask(rtwdev, 0x1bd4, 0x000000f0, 0x4);
	rtw8822e_dpk_set_page(rtwdev, 0x0);

	rtw_dbg(rtwdev, RTW_DBG_RFK, "[DPK] path ok 0x%lx, txagc %u/%u\n",
		*dpk_info->dpk_path_ok, dpk_info->dpk_txagc[RF_PATH_A],
		dpk_info->dpk_txagc[RF_PATH_B]);
}

/* TX gap calibration (TXGAPK) of the RTL8822E: the KIP measures the gain step
 * error between neighbouring TX gain table entries, and the entries of the
 * current band are corrected by half steps (RF 0x3f bit 18 of the written
 * value, bit 12 of the gain).
 */
static const u32 rtw8822e_txgapk_bb_regs[] = {0x520, 0x1e70, REG_NCTL0};
static const u32 rtw8822e_txgapk_kip_regs[] = {0x1b38, 0x1b20};

static void rtw8822e_txgapk_bb_iqk(struct rtw_dev *rtwdev, u8 path)
{
	rtw_write32_mask(rtwdev, 0x1e24, BIT(17), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(28), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(29), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(30), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(31), 0x0);

	if (path == RF_PATH_A) {
		rtw_write32_mask(rtwdev, 0x1864, BIT(31), 0x1);
		rtw_write32_mask(rtwdev, 0x180c, BIT(27), 0x1);
		rtw_write32_mask(rtwdev, 0x186c, BIT(7), 0x1);
		rtw_write32_mask(rtwdev, 0x180c, BIT(1) | BIT(0), 0x0);
	} else {
		rtw_write32_mask(rtwdev, 0x4164, BIT(31), 0x1);
		rtw_write32_mask(rtwdev, 0x410c, BIT(27), 0x1);
		rtw_write32_mask(rtwdev, 0x416c, BIT(7), 0x1);
		rtw_write32_mask(rtwdev, 0x410c, BIT(1) | BIT(0), 0x0);
	}

	rtw_write32_mask(rtwdev, 0x1a00, BIT(1) | BIT(0), 0x2);
	rtw_write32(rtwdev, 0x1b08, 0x00000080);
}

static void rtw8822e_txgapk_bb_iqk_restore(struct rtw_dev *rtwdev, u8 path)
{
	rtw_write_rf(rtwdev, path, 0xde, BIT(16), 0x0);
	rtw8822e_dpk_set_page(rtwdev, 0x0);
	rtw_write32(rtwdev, 0x1b08, 0x00000000);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x0);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x1);

	if (path == RF_PATH_A) {
		rtw_write32_mask(rtwdev, 0x1864, BIT(31), 0x0);
		rtw_write32_mask(rtwdev, 0x180c, BIT(27), 0x0);
		rtw_write32_mask(rtwdev, 0x186c, BIT(7), 0x0);
		rtw_write32_mask(rtwdev, 0x180c, BIT(1) | BIT(0), 0x3);
	} else {
		rtw_write32_mask(rtwdev, 0x4164, BIT(31), 0x0);
		rtw_write32_mask(rtwdev, 0x410c, BIT(27), 0x0);
		rtw_write32_mask(rtwdev, 0x416c, BIT(7), 0x0);
		rtw_write32_mask(rtwdev, 0x410c, BIT(1) | BIT(0), 0x3);
	}

	rtw_write32_mask(rtwdev, 0x1a00, BIT(1) | BIT(0), 0x0);
}

static void rtw8822e_txgapk_afe_iqk(struct rtw_dev *rtwdev, u8 path)
{
	u32 reg = path == RF_PATH_A ? REG_ANAPAR_A : REG_ANAPAR_B;
	u32 i;

	rtw_write32(rtwdev, REG_IQK_CTRL, 0xffffffff);
	/* ramp the AFE clock settings up in 16 steps */
	rtw_write32(rtwdev, reg, 0x700f0001);
	for (i = 0; i < 16; i++)
		rtw_write32(rtwdev, reg, 0x700f0001 | (i << 20));
	rtw_write32(rtwdev, reg, 0x70ff0001);
	rtw8822e_dac_fifo_soft_reset(rtwdev);
}

static void rtw8822e_txgapk_afe_iqk_restore(struct rtw_dev *rtwdev, u8 path)
{
	static const u32 anapar[] = {
		0x700b8041, 0x70144041, 0x70244041, 0x70344041, 0x70444041,
		0x705b8041, 0x70644041, 0x707b8041, 0x708b8041, 0x709b8041,
		0x70ab8041, 0x70bb8041, 0x70cb8041, 0x70db8041, 0x70eb8041,
		0x70fb8041,
	};
	u32 reg = path == RF_PATH_A ? REG_ANAPAR_A : REG_ANAPAR_B;
	u32 i;

	rtw_write32(rtwdev, REG_IQK_CTRL, 0xffa1005e);
	for (i = 0; i < ARRAY_SIZE(anapar); i++)
		rtw_write32(rtwdev, reg, anapar[i]);
	rtw8822e_dac_fifo_soft_reset(rtwdev);
}

static u8 rtw8822e_txgapk_table_sel(u8 channel)
{
	if (channel <= 14)
		return 0x0;
	if (channel <= 96)
		return 0x2;
	if (channel <= 144)
		return 0x3;
	return 0x4;
}

static void rtw8822e_txgapk_calculate_offset(struct rtw_dev *rtwdev, u8 path)
{
	static const u32 set_pi[] = {0x1c, 0xec};
	static const u32 cfg_1b00[] = {0x00000d19, 0x00000d29};
	struct rtw_gapk_info *txgapk = &rtwdev->dm_info.gapk;
	bool is_2g = txgapk->channel <= 14;
	u32 backup_pi, val;
	int i;

	if (is_2g)
		rtw8822x_dpk_set_gnt_wl(rtwdev, true);

	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write_rf(rtwdev, path, 0xde, BIT(16), 0x1);
	rtw_write_rf(rtwdev, path, 0x00, 0xf0000, 0x5);
	if (is_2g) {
		rtw_write_rf(rtwdev, path, 0x88, 0x00070, 0x1);
		rtw_write_rf(rtwdev, path, 0x88, 0x0000f, 0x1);
		rtw_write_rf(rtwdev, path, 0xdf, BIT(16), 0x1);
		rtw_write_rf(rtwdev, path, 0x87, 0xc0000, 0x3);
	} else {
		rtw_write_rf(rtwdev, path, 0x8b, 0x00700, 0x0);
		rtw_write_rf(rtwdev, path, 0xdf, BIT(17), 0x1);
		rtw_write_rf(rtwdev, path, 0x89, 0x00003, 0x3);
	}
	rtw_write_rf(rtwdev, path, 0x00, 0x003e0, 0x0f);
	rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_Q_GAIN_SEL,
			 rtw8822e_txgapk_table_sel(txgapk->channel));

	backup_pi = rtw_read32_mask(rtwdev, set_pi[path], 0xc0000000);
	rtw_write32_mask(rtwdev, set_pi[path], 0xc0000000, 0x0);
	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, 0x1bcc, 0x3f, 0x12);
	rtw_write32_mask(rtwdev, 0x1b2c, 0xfff, 0x038);
	rtw_write32(rtwdev, REG_NCTL0, cfg_1b00[path]);
	usleep_range(10000, 11000);

	/* the vendor driver waits up to 3 ms for each and goes on regardless */
	if (read_poll_timeout(rtw_read8, val, val == 0x55, 100, 3000, false,
			      rtwdev, REG_RPT_CIP))
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[TXGAPK] path %u: no KIP report\n",
			path);
	if (read_poll_timeout(rtw_read32_mask, val, val == 0x8000, 100, 3000,
			      false, rtwdev, REG_STAT_RPT, 0xffff))
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[TXGAPK] path %u: not done\n",
			path);

	rtw_write32_mask(rtwdev, 0x1b10, MASKBYTE0, 0x00);
	fsleep(100);
	rtw_write32_mask(rtwdev, set_pi[path], 0xc0000000, backup_pi);

	if (is_2g)
		rtw8822x_dpk_set_gnt_wl(rtwdev, false);

	rtw8822e_dpk_set_page(rtwdev, path);
	rtw_write32_mask(rtwdev, REG_RXSRAM_CTL, BIT_RPT_EN, 0x1);
	rtw_write32_mask(rtwdev, REG_RXSRAM_CTL, BIT_RPT_SEL, 0x12);

	rtw_write32_mask(rtwdev, REG_TX_GAIN_SET, BIT_GAPK_RPT_IDX, 0x3);
	val = rtw_read32(rtwdev, REG_STAT_RPT);
	for (i = 0; i < 8; i++)
		txgapk->offset[i][path] = (val >> (4 * i)) & 0xf;

	rtw_write32_mask(rtwdev, REG_TX_GAIN_SET, BIT_GAPK_RPT_IDX, 0x4);
	val = rtw_read32(rtwdev, REG_STAT_RPT);
	txgapk->offset[8][path] = val & 0xf;
	txgapk->offset[9][path] = (val >> 4) & 0xf;

	/* 4-bit two's complement */
	for (i = 0; i < RF_HW_OFFSET_NUM; i++)
		txgapk->offset[i][path] = sign_extend32(txgapk->offset[i][path], 3);

	rtw_dbg(rtwdev, RTW_DBG_RFK,
		"[TXGAPK] path %u offsets %d %d %d %d %d %d %d %d %d %d\n", path,
		txgapk->offset[0][path], txgapk->offset[1][path],
		txgapk->offset[2][path], txgapk->offset[3][path],
		txgapk->offset[4][path], txgapk->offset[5][path],
		txgapk->offset[6][path], txgapk->offset[7][path],
		txgapk->offset[8][path], txgapk->offset[9][path]);
}

static void rtw8822e_txgapk_rf_restore(struct rtw_dev *rtwdev, u8 path)
{
	rtw_write_rf(rtwdev, path, 0x00, 0xf0000, 0x3);
	rtw_write_rf(rtwdev, path, 0xde, BIT(16), 0x0);
	rtw_write_rf(rtwdev, path, 0xdf, BIT(17) | BIT(16), 0x0);
}

/* gain entries whose next entry has the same PAD/TXBB setting do not count */
static bool rtw8822e_txgapk_same_step(struct rtw_gapk_info *txgapk, u8 band,
				      u8 gain, u8 path)
{
	if (gain >= RF_GAIN_NUM - 1)
		return false;

	return (txgapk->rf3f_bp[band][gain][path] & 0xfe0) ==
	       (txgapk->rf3f_bp[band][gain + 1][path] & 0xfe0);
}

/* offsets are in half steps; an odd offset sets the half step bit (12) */
static u32 rtw8822e_txgapk_cal_gain(u32 gain, s8 offset)
{
	u32 new_gain = gain + (offset >> 1);

	if (offset & 1)
		new_gain += BIT_GAIN_EXT;

	return new_gain & (BIT_GAIN_EXT | BIT_DATA_L);
}

static void rtw8822e_txgapk_write_tx_gain(struct rtw_dev *rtwdev)
{
	struct rtw_gapk_info *txgapk = &rtwdev->dm_info.gapk;
	u8 channel = txgapk->channel;
	s8 offset_tmp[RF_GAIN_NUM];
	u32 base, tmp_3f;
	u8 path, band, i, j;

	if (channel <= 14) {
		base = 0x20;
		band = RF_BAND_2G_OFDM;
	} else if (channel <= 96) {
		base = 0x200;
		band = RF_BAND_5G_L;
	} else if (channel <= 144) {
		base = 0x280;
		band = RF_BAND_5G_M;
	} else {
		base = 0x300;
		band = RF_BAND_5G_H;
	}

	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		memset(offset_tmp, 0, sizeof(offset_tmp));
		for (i = 0; i < RF_HW_OFFSET_NUM; i++) {
			for (j = i; j < RF_HW_OFFSET_NUM; j++) {
				if (rtw8822e_txgapk_same_step(txgapk, band, j, path))
					continue;
				offset_tmp[i] += txgapk->offset[j][path];
			}
			txgapk->fianl_offset[i][path] = offset_tmp[i];
		}

		rtw_write_rf(rtwdev, path, RF_LUTWE2, RFREG_MASK, 0x10000);
		for (i = 0; i < RF_GAIN_NUM; i++) {
			rtw_write_rf(rtwdev, path, RF_LUTWA, RFREG_MASK, base + i);
			tmp_3f = rtw8822e_txgapk_cal_gain(txgapk->rf3f_bp[band][i][path],
							  offset_tmp[i]);
			rtw_write_rf(rtwdev, path, RF_LUTWD0, 0x7ffff, tmp_3f << 6);
		}
		rtw_write_rf(rtwdev, path, RF_LUTWE2, RFREG_MASK, 0x0);
	}
}

static void rtw8822e_txgapk_write_gain_bb_table(struct rtw_dev *rtwdev)
{
	static const u8 table_sel[RF_BAND_MAX] = {0x0, 0x0, 0x2, 0x3, 0x4};
	struct rtw_gapk_info *txgapk = &rtwdev->dm_info.gapk;
	u8 path, band, gain;

	/* the 2G CCK entries share table 0 with 2G OFDM, which wins */
	for (band = RF_BAND_2G_OFDM; band < RF_BAND_MAX; band++) {
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rtw8822e_dpk_set_page(rtwdev, path);
			rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_Q_GAIN_SEL,
					 table_sel[band]);
			rtw_write32_mask(rtwdev, REG_TX_GAIN_SET, MASKBYTE0, 0x88);

			for (gain = 0; gain < RF_GAIN_NUM; gain++) {
				rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_Q_GAIN,
						 txgapk->rf3f_bp[band][gain][path] & BIT_DATA_L);
				rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_I_GAIN, gain);
				rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_GAIN_RST, 0x1);
				rtw_write32_mask(rtwdev, REG_TABLE_SEL, BIT_GAIN_RST, 0x0);
			}
		}
	}
}

static void rtw8822e_txgapk_save_all_tx_gain_table(struct rtw_dev *rtwdev)
{
	static const u32 three_wire[2] = {REG_3WIRE, REG_3WIRE2};
	static const u8 ch_num[RF_BAND_MAX] = {1, 1, 36, 100, 149};
	static const u8 ch_setting[RF_BAND_MAX] = {0, 0, 1, 1, 1};
	static const u8 band_num[RF_BAND_MAX] = {0x0, 0x0, 0x1, 0x3, 0x5};
	static const u8 cck[RF_BAND_MAX] = {0x1, 0x0, 0x0, 0x0, 0x0};
	struct rtw_gapk_info *txgapk = &rtwdev->dm_info.gapk;
	u8 path, band, gain, rf0_idx;
	u32 rf18;

	if (txgapk->read_txgain) {
		rtw8822e_txgapk_write_gain_bb_table(rtwdev);
		return;
	}

	for (band = 0; band < RF_BAND_MAX; band++) {
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rf18 = rtw_read_rf(rtwdev, path, RF_CFGCH, RFREG_MASK);

			rtw_write32_mask(rtwdev, three_wire[path], BIT_3WIRE_EN, 0x0);
			rtw_write_rf(rtwdev, path, RF_CFGCH, MASKBYTE0, ch_num[band]);
			rtw_write_rf(rtwdev, path, RF_CFGCH, 0x70000, band_num[band]);
			rtw_write_rf(rtwdev, path, RF_CFGCH, BIT(8), ch_setting[band]);
			rtw_write_rf(rtwdev, path, RF_BW_TRXBB, BIT(0), cck[band]);
			rtw_write_rf(rtwdev, path, RF_BW_TRXBB, BIT(16), cck[band]);

			gain = 0;
			for (rf0_idx = 1; rf0_idx < 32; rf0_idx += 3) {
				rtw_write_rf(rtwdev, path, RF_MODE_TRXAGC, MASKBYTE0,
					     rf0_idx);
				txgapk->rf3f_bp[band][gain][path] =
					rtw_read_rf(rtwdev, path, RF_TX_RESULT,
						    RFREG_MASK);
				gain++;
			}

			rtw_write_rf(rtwdev, path, RF_CFGCH, RFREG_MASK, rf18);
			rtw_write32_mask(rtwdev, three_wire[path], BIT_3WIRE_EN, 0x3);
		}
	}

	rtw8822e_txgapk_write_gain_bb_table(rtwdev);
	txgapk->read_txgain = 1;
}

static void rtw8822e_txgapk(struct rtw_dev *rtwdev)
{
	struct rtw_gapk_info *txgapk = &rtwdev->dm_info.gapk;
	u32 bb_backup[ARRAY_SIZE(rtw8822e_txgapk_bb_regs)];
	u32 kip_backup[ARRAY_SIZE(rtw8822e_txgapk_kip_regs)][RTW8822E_DPK_PATH_NUM];
	u8 path;
	int i;

	/* TSSI power tracking does its own gain control */
	if (rtwdev->efuse.power_track_type >= 4 &&
	    rtwdev->efuse.power_track_type <= 7)
		return;

	rtw8822e_txgapk_save_all_tx_gain_table(rtwdev);
	txgapk->channel = rtw_read_rf(rtwdev, RF_PATH_A, RF_CFGCH, MASKBYTE0);

	for (i = 0; i < ARRAY_SIZE(rtw8822e_txgapk_bb_regs); i++)
		bb_backup[i] = rtw_read32(rtwdev, rtw8822e_txgapk_bb_regs[i]);
	for (i = 0; i < ARRAY_SIZE(rtw8822e_txgapk_kip_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rtw8822e_dpk_set_page(rtwdev, path);
			kip_backup[i][path] =
				rtw_read32(rtwdev, rtw8822e_txgapk_kip_regs[i]);
		}

	rtw8822x_dpk_tx_pause(rtwdev);

	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		rtw8822e_txgapk_bb_iqk(rtwdev, path);
		rtw8822e_txgapk_afe_iqk(rtwdev, path);
		rtw8822e_txgapk_calculate_offset(rtwdev, path);
		rtw8822e_txgapk_rf_restore(rtwdev, path);
		rtw8822e_txgapk_afe_iqk_restore(rtwdev, path);
		rtw8822e_txgapk_bb_iqk_restore(rtwdev, path);
	}

	rtw8822e_txgapk_write_tx_gain(rtwdev);

	for (i = 0; i < ARRAY_SIZE(rtw8822e_txgapk_kip_regs); i++)
		for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
			rtw8822e_dpk_set_page(rtwdev, path);
			rtw_write32(rtwdev, rtw8822e_txgapk_kip_regs[i],
				    kip_backup[i][path]);
		}
	for (i = 0; i < ARRAY_SIZE(rtw8822e_txgapk_bb_regs); i++)
		rtw_write32(rtwdev, rtw8822e_txgapk_bb_regs[i], bb_backup[i]);
}

static void rtw8822e_do_gapk(struct rtw_dev *rtwdev)
{
	if (rtwdev->dm_info.dm_flags & BIT(RTW_DM_CAP_TXGAPK))
		return;

	rtw8822x_rfk_handshake(rtwdev, true);
	rtw8822e_txgapk(rtwdev);
	rtw8822x_rfk_handshake(rtwdev, false);
}

/* RX spur calibration of the RTL8822E: on the upper 5 GHz channels a clock
 * spur falls into the RX band. Measure the PSD at the spur frequency for each
 * clock phase setting (REG 0x2c[16:13], with and without the clock inversion
 * of 0x1814/0x4114 bit 30) and keep the quietest one. Other channels get the
 * default setting.
 */
#define RTW8822E_SPURK_IDX_START	4
#define RTW8822E_SPURK_IDX_END		16
#define RTW8822E_SPURK_IDX_NUM		(RTW8822E_SPURK_IDX_END - RTW8822E_SPURK_IDX_START)
#define RTW8822E_SPURK_IDX_DEFAULT	8

static void rtw8822e_rxspurk_set(struct rtw_dev *rtwdev, u8 idx, bool inv)
{
	rtw_write32_mask(rtwdev, 0x1814, BIT(30), inv);
	rtw_write32_mask(rtwdev, 0x4114, BIT(30), inv);
	rtw_write32_mask(rtwdev, 0x2c, 0x0001e000, idx);
}

static u32 rtw8822e_rxspurk_psd(struct rtw_dev *rtwdev, u8 center_ch)
{
	u32 val1, val2, tone;

	if (center_ch == 151 || center_ch == 159 || center_ch == 167)
		tone = 0x20;
	else if (center_ch == 153 || center_ch == 161 || center_ch == 169)
		tone = 0x3e0;
	else
		tone = 0x3a0;

	rtw_write32(rtwdev, 0x1b2c, 0x00000010);
	rtw_write32_mask(rtwdev, 0x1b2c, 0x0fff0000, tone);
	rtw_write32(rtwdev, 0x1b34, 0x00000001);
	rtw_write32(rtwdev, 0x1b34, 0x00000000);
	usleep_range(500, 600);

	rtw_write32(rtwdev, REG_RXSRAM_CTL, 0x00250001);
	val1 = rtw_read32_mask(rtwdev, REG_STAT_RPT, 0x07ff0000);
	rtw_write32(rtwdev, REG_RXSRAM_CTL, 0x002e0001);
	val2 = rtw_read32(rtwdev, REG_STAT_RPT);

	return (val1 << 21) + (val2 >> 11);
}

static void rtw8822e_rxspurk(struct rtw_dev *rtwdev)
{
	static const u32 kip_regs[] = {
		0x1b08, 0x1b0c, 0x1b14, 0x1b18, 0x1b20, 0x1b28, 0x1b2c, 0x1b34,
		REG_RXSRAM_CTL,
	};
	u8 center_ch = rtw_read_rf(rtwdev, RF_PATH_A, RF_CFGCH, MASKBYTE0);
	u32 kip_bak[ARRAY_SIZE(kip_regs)], nctl0;
	u32 psd[RTW8822E_SPURK_IDX_NUM * 2];
	u32 reg_824, reg_1b1c, reg_1d58, reg_1c38, rf0_b;
	u32 min, zero = 0;
	u8 i, k = 0;
	bool inv;

	switch (center_ch) {
	case 151: case 153: case 155: case 159:
	case 161: case 167: case 169: case 171:
		break;
	case 54: case 58:
		rtw8822e_rxspurk_set(rtwdev, RTW8822E_SPURK_IDX_DEFAULT, false);
		return;
	default:
		rtw8822e_rxspurk_set(rtwdev, RTW8822E_SPURK_IDX_DEFAULT, true);
		return;
	}

	/* the vendor driver leaves most of these KIP registers changed, which
	 * spoils the TX gap calibration and the DPK that follow: keep them
	 */
	nctl0 = rtw_read32(rtwdev, REG_NCTL0);
	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1), 0x1);
	for (i = 0; i < ARRAY_SIZE(kip_regs); i++)
		kip_bak[i] = rtw_read32(rtwdev, kip_regs[i]);

	reg_824 = rtw_read32_mask(rtwdev, 0x824, 0x000f0000);
	reg_1b1c = rtw_read32(rtwdev, 0x1b1c);
	reg_1d58 = rtw_read32(rtwdev, 0x1d58);
	reg_1c38 = rtw_read32(rtwdev, REG_IQK_CTRL);

	/* BB: CCA off, path B in calibration mode */
	rtw_write32_mask(rtwdev, 0x1d58, 0xff8, 0x1ff);
	rtw_write32_mask(rtwdev, 0x824, 0x000f0000, 0x3);
	rtw_write32_mask(rtwdev, 0x1e24, BIT(17), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(28), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(29), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(30), 0x1);
	rtw_write32_mask(rtwdev, 0x1cd0, BIT(31), 0x0);
	rtw_write32_mask(rtwdev, 0x4164, BIT(31), 0x1);
	rtw_write32_mask(rtwdev, 0x410c, BIT(27), 0x1);
	rtw_write32_mask(rtwdev, 0x416c, BIT(7), 0x1);
	rtw_write32_mask(rtwdev, 0x410c, BIT(1) | BIT(0), 0x0);
	rtw_write32_mask(rtwdev, 0x1a00, BIT(1) | BIT(0), 0x2);
	rtw_write32(rtwdev, 0x1b08, 0x00000080);	/* CIP power */
	rtw_write32(rtwdev, REG_IQK_CTRL, 0x00000000);	/* AFE on */
	rtw_write32(rtwdev, REG_IQK_CTRL, 0xffffffff);

	rf0_b = rtw_read_rf(rtwdev, RF_PATH_B, RF_MODE_TRXAGC, RFREG_MASK);
	rtw8822x_dpk_set_gnt_wl(rtwdev, true);
	rtw_write_rf(rtwdev, RF_PATH_B, RF_MODE_TRXAGC, RFREG_MASK, 0x31daf);

	/* KIP: PSD measurement on path B */
	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1), 0x1);
	rtw_write32(rtwdev, 0x1b08, 0x00000080);
	rtw_write32_mask(rtwdev, 0x1b0c, 0x00000c00, 0x3);
	rtw_write32(rtwdev, 0x1b14, 0x00000000);
	rtw_write32(rtwdev, 0x1b18, 0x00000001);
	rtw_write32(rtwdev, 0x1b1c, 0x82183d21);
	rtw_write32_mask(rtwdev, 0x1b20, BIT(29), 0x0);
	rtw_write32(rtwdev, 0x1b28, 0x00000000);

	for (inv = false, k = 0; k < ARRAY_SIZE(psd); k++) {
		inv = k >= RTW8822E_SPURK_IDX_NUM;
		rtw8822e_rxspurk_set(rtwdev, RTW8822E_SPURK_IDX_START +
				     k % RTW8822E_SPURK_IDX_NUM, inv);
		psd[k] = rtw8822e_rxspurk_psd(rtwdev, center_ch);
	}

	rtw8822x_dpk_set_gnt_wl(rtwdev, false);

	for (i = 0; i < ARRAY_SIZE(psd); i++)
		if (!psd[i])
			zero++;

	if (zero == ARRAY_SIZE(psd)) {
		rtw8822e_rxspurk_set(rtwdev, RTW8822E_SPURK_IDX_DEFAULT, true);
		rtw_dbg(rtwdev, RTW_DBG_RFK, "[RXSPURK] ch %u: no PSD, default\n",
			center_ch);
	} else {
		for (min = psd[0], k = 0, i = 1; i < ARRAY_SIZE(psd); i++) {
			if (psd[i] < min) {
				min = psd[i];
				k = i;
			}
		}

		/* spur gone: the narrow band / CSI masks are not needed */
		if (psd[k] < 0x7fff && center_ch >= 159) {
			rtw_write32_mask(rtwdev, 0x1944, 0x0001f000, 0x0);
			rtw_write32_mask(rtwdev, 0x4044, 0x0001f000, 0x0);
			rtw_write32_mask(rtwdev, 0x1940, BIT(31), 0x0);
			rtw_write32_mask(rtwdev, 0x4040, BIT(31), 0x0);
			rtw_write32_mask(rtwdev, 0x818, BIT(11), 0x0);
			rtw_write32_mask(rtwdev, 0x1d3c, 0x78000000, 0x0);
			rtw_write32_mask(rtwdev, 0x810, 0x0000000f, 0x0);
			rtw_write32_mask(rtwdev, 0x810, 0x000f0000, 0x0);
			rtw_write32_mask(rtwdev, 0x88c, 0x00030000, 0x2);
			rtw_write32_mask(rtwdev, 0x1944, 0x00000300, 0x3);
			rtw_write32_mask(rtwdev, 0x4044, 0x00000300, 0x3);
		}

		rtw8822e_rxspurk_set(rtwdev, RTW8822E_SPURK_IDX_START +
				     k % RTW8822E_SPURK_IDX_NUM,
				     k >= RTW8822E_SPURK_IDX_NUM);
		rtw_dbg(rtwdev, RTW_DBG_RFK,
			"[RXSPURK] ch %u: idx %u inv %u psd 0x%x (idx 8 inv 1: 0x%x)\n",
			center_ch, RTW8822E_SPURK_IDX_START + k % RTW8822E_SPURK_IDX_NUM,
			k >= RTW8822E_SPURK_IDX_NUM, psd[k],
			psd[RTW8822E_SPURK_IDX_NUM + RTW8822E_SPURK_IDX_DEFAULT -
			    RTW8822E_SPURK_IDX_START]);
	}

	/* restore AFE, KIP, BB and RF */
	rtw_write32(rtwdev, REG_IQK_CTRL, 0x00000000);
	rtw_write32(rtwdev, REG_IQK_CTRL, reg_1c38);
	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1), 0x1);
	rtw_write32(rtwdev, 0x1b08, 0x00000000);
	rtw_write32_mask(rtwdev, 0x4164, BIT(31), 0x0);
	rtw_write32_mask(rtwdev, 0x410c, BIT(27), 0x0);
	rtw_write32_mask(rtwdev, 0x416c, BIT(7), 0x0);
	rtw_write32_mask(rtwdev, 0x410c, BIT(1) | BIT(0), 0x3);
	rtw_write32_mask(rtwdev, 0x1a00, BIT(1) | BIT(0), 0x0);
	rtw_write32_mask(rtwdev, 0x1b20, BIT(29), 0x1);
	rtw_write32(rtwdev, 0x1b1c, reg_1b1c);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x0);
	rtw_write32_mask(rtwdev, 0x1d0c, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x0, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x0, BIT(16), 0x0);
	rtw_write32_mask(rtwdev, 0x0, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x824, 0x000f0000, reg_824);
	/* the vendor driver writes the whole saved register into the CCA field
	 * here; restore the register as it was instead
	 */
	rtw_write32(rtwdev, 0x1d58, reg_1d58);
	rtw_write_rf(rtwdev, RF_PATH_B, RF_MODE_TRXAGC, RFREG_MASK, rf0_b);

	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1), 0x1);
	for (i = 0; i < ARRAY_SIZE(kip_regs); i++)
		rtw_write32(rtwdev, kip_regs[i], kip_bak[i]);
	rtw_write32_mask(rtwdev, REG_NCTL0, BIT(2) | BIT(1),
			 (nctl0 >> 1) & 0x3);
}

static void rtw8822e_do_rxspurk(struct rtw_dev *rtwdev)
{
	rtw8822x_rfk_handshake(rtwdev, true);
	rtw8822e_rxspurk(rtwdev);
	rtw8822x_rfk_handshake(rtwdev, false);
}

static void rtw8822e_phy_calibration(struct rtw_dev *rtwdev)
{
	rtw8822x_rfk_power_save(rtwdev, false);
	rtw8822e_do_rxspurk(rtwdev);
	rtw8822e_do_gapk(rtwdev);
	rtw8822e_do_iqk(rtwdev);
	rtw8822e_do_dpk(rtwdev);
	rtw8822x_rfk_power_save(rtwdev, true);
}

static void rtw8822e_dpk_track(struct rtw_dev *rtwdev)
{
	struct rtw_dpk_info *dpk_info = &rtwdev->dm_info.dpk_info;
	u8 rfe = rtwdev->efuse.rfe_option;
	u8 path, cur_thermal;
	s8 offset;

	if (!dpk_info->thermal_dpk[RF_PATH_A] && !dpk_info->thermal_dpk[RF_PATH_B])
		return;
	if (rfe == 21 || rfe == 22)
		return;
	/* a calibration is running */
	if (rtw_read32_mask(rtwdev, 0x1b68, BIT(0)))
		return;

	for (path = 0; path < RTW8822E_DPK_PATH_NUM; path++) {
		ewma_thermal_add(&dpk_info->avg_thermal[path],
				 rtw8822e_dpk_thermal_read(rtwdev, path));
		cur_thermal = ewma_thermal_read(&dpk_info->avg_thermal[path]);

		offset = (dpk_info->thermal_dpk[path] - cur_thermal -
			  dpk_info->thermal_dpk_delta[path]) & 0x7f;
		if (offset == dpk_info->pre_pwsf[path])
			continue;

		rtw8822e_dpk_set_page(rtwdev, path);
		rtw_write32_mask(rtwdev, 0x1b58, 0x0000007f, offset);
		dpk_info->pre_pwsf[path] = offset;
	}
}

static void __rtw8822e_pwr_track(struct rtw_dev *rtwdev)
{
	struct rtw_swing_table swing_table;
	u8 i;

	rtw_phy_config_swing_table(rtwdev, &swing_table);

	for (i = 0; i < rtwdev->hal.rf_path_num; i++)
		rtw8822x_pwr_track_stats(rtwdev, i);
	if (rtw_phy_pwrtrack_need_lck(rtwdev))
		rtw8822e_do_lck(rtwdev);
	for (i = 0; i < rtwdev->hal.rf_path_num; i++)
		rtw8822x_pwr_track_path(rtwdev, &swing_table, i);
}

static void rtw8822e_pwr_track(struct rtw_dev *rtwdev)
{
	struct rtw_efuse *efuse = &rtwdev->efuse;
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;

	if (efuse->power_track_type != 0)
		return;

	if (!dm_info->pwr_trk_triggered) {
		rtw_write_rf(rtwdev, RF_PATH_A, RF_T_METER, BIT(19), 0x01);
		rtw_write_rf(rtwdev, RF_PATH_A, RF_T_METER, BIT(19), 0x00);
		rtw_write_rf(rtwdev, RF_PATH_A, RF_T_METER, BIT(19), 0x01);

		rtw_write_rf(rtwdev, RF_PATH_B, RF_T_METER, BIT(19), 0x01);
		rtw_write_rf(rtwdev, RF_PATH_B, RF_T_METER, BIT(19), 0x00);
		rtw_write_rf(rtwdev, RF_PATH_B, RF_T_METER, BIT(19), 0x01);

		dm_info->pwr_trk_triggered = true;
		return;
	}

	__rtw8822e_pwr_track(rtwdev);
	dm_info->pwr_trk_triggered = false;
}

static const struct rtw_pwr_seq_cmd trans_carddis_to_cardemu_8822e[] = {
	{0x0086,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_SDIO,
	 RTW_PWR_CMD_WRITE, BIT(0), 0},
	{0x0086,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_SDIO,
	 RTW_PWR_CMD_POLLING, BIT(1), BIT(1)},
	{0x002E,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(2), BIT(2)},
	{0x002D,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), 0},
	{0x007F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(7), 0},
	{0x004A,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), 0},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(3) | BIT(4) | BIT(7), 0},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

static const struct rtw_pwr_seq_cmd trans_cardemu_to_act_8822e[] = {
	{0x0000,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK | RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(5), 0},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(4) | BIT(3) | BIT(2)), 0},
	{0x0075,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0006,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, BIT(1), BIT(1)},
	{0x0075,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), 0},
	{0xFF1A,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0},
	{0x002E,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(3), 0},
	{0x0006,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(4) | BIT(3)), 0},
	{0x1018,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(2), BIT(2)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, BIT(0), 0},
	{0x0074,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(5), BIT(5)},
	{0x0071,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(4), 0},
	{0x0062,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(7) | BIT(6) | BIT(5)),
	 (BIT(7) | BIT(6) | BIT(5))},
	{0x0061,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(7) | BIT(6) | BIT(5)), 0},
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(7) | BIT(6)), BIT(7)},
	{0x00EF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, (BIT(7) | BIT(6)), BIT(7)},
	{0x1045,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(4), BIT(4)},
	{0x0010,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(2), BIT(2)},
	{0x1064,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), BIT(1)},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

static const struct rtw_pwr_seq_cmd trans_act_to_cardemu_8822e[] = {
	{0x0093,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(3), 0},
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0},
	{0x00EF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0},
	{0x1045,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(4), 0},
	{0xFF1A,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0x30},
	{0x0049,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), 0},
	{0x0006,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0002,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), 0},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), BIT(1)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, BIT(1), 0},
	{0x0000,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK | RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(5), BIT(5)},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

static const struct rtw_pwr_seq_cmd trans_cardemu_to_carddis_8822e[] = {
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(7), BIT(7)},
	{0x0007,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK | RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0x00},
	{0x0067,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(5), 0},
	{0x004A,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), 0},
	{0x0081,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(7) | BIT(6), 0},
	{0x0090,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), 0},
	{0x0092,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0x20},
	{0x0093,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0x04},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK | RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(3) | BIT(4), BIT(3)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_PCI_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(2), BIT(2)},
	{0x0086,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_SDIO,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

static const struct rtw_pwr_seq_cmd * const card_enable_flow_8822e[] = {
	trans_carddis_to_cardemu_8822e,
	trans_cardemu_to_act_8822e,
	NULL
};

static const struct rtw_pwr_seq_cmd * const card_disable_flow_8822e[] = {
	trans_act_to_cardemu_8822e,
	trans_cardemu_to_carddis_8822e,
	NULL
};

static const struct rtw_intf_phy_para usb2_param_8822e[] = {
	{0xFFFF, 0x00,
	 RTW_IP_SEL_PHY,
	 RTW_INTF_PHY_CUT_ALL,
	 RTW_INTF_PHY_PLATFORM_ALL},
};

static const struct rtw_intf_phy_para usb3_param_8822e[] = {
	{0xFFFF, 0x0000,
	 RTW_IP_SEL_PHY,
	 RTW_INTF_PHY_CUT_ALL,
	 RTW_INTF_PHY_PLATFORM_ALL},
};

static const struct rtw_intf_phy_para pcie_gen1_param_8822e[] = {
	{0xFFFF, 0x0000,
	 RTW_IP_SEL_PHY,
	 RTW_INTF_PHY_CUT_ALL,
	 RTW_INTF_PHY_PLATFORM_ALL},
};

static const struct rtw_intf_phy_para pcie_gen2_param_8822e[] = {
	{0xFFFF, 0x0000,
	 RTW_IP_SEL_PHY,
	 RTW_INTF_PHY_CUT_ALL,
	 RTW_INTF_PHY_PLATFORM_ALL},
};

static const struct rtw_intf_phy_para_table phy_para_table_8822e = {
	.usb2_para	= usb2_param_8822e,
	.usb3_para	= usb3_param_8822e,
	.gen1_para	= pcie_gen1_param_8822e,
	.gen2_para	= pcie_gen2_param_8822e,
	.n_usb2_para	= ARRAY_SIZE(usb2_param_8822e),
	.n_usb3_para	= ARRAY_SIZE(usb2_param_8822e),
	.n_gen1_para	= ARRAY_SIZE(pcie_gen1_param_8822e),
	.n_gen2_para	= ARRAY_SIZE(pcie_gen2_param_8822e),
};

static const struct rtw_page_table page_table_8822e[] = {
	{64, 64, 64, 64, 1},
	{64, 64, 64, 64, 1},
	{64, 64, 0, 0, 1},
	{64, 64, 64, 0, 1},
	{64, 64, 64, 64, 1},
};

static const struct rtw_rqpn rqpn_table_8822e[] = {
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_HIGH,
	 RTW_DMA_MAPPING_HIGH, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_HIGH, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
};

static const struct rtw_prioq_addrs prioq_addrs_8822e = {
	.prio[RTW_DMA_MAPPING_EXTRA] = {
		.rsvd = REG_FIFOPAGE_INFO_4, .avail = REG_FIFOPAGE_INFO_4 + 2,
	},
	.prio[RTW_DMA_MAPPING_LOW] = {
		.rsvd = REG_FIFOPAGE_INFO_2, .avail = REG_FIFOPAGE_INFO_2 + 2,
	},
	.prio[RTW_DMA_MAPPING_NORMAL] = {
		.rsvd = REG_FIFOPAGE_INFO_3, .avail = REG_FIFOPAGE_INFO_3 + 2,
	},
	.prio[RTW_DMA_MAPPING_HIGH] = {
		.rsvd = REG_FIFOPAGE_INFO_1, .avail = REG_FIFOPAGE_INFO_1 + 2,
	},
	.wsize = true,
};

static const struct rtw_chip_ops rtw8822e_ops = {
	.power_on		= rtw_power_on,
	.power_off		= rtw_power_off,
	.phy_set_param		= rtw8822e_phy_set_param,
	.read_efuse		= rtw8822x_read_efuse,
	.dump_efuse_map		= rtw8822e_dump_efuse_map,
	.query_phy_status	= rtw8822x_query_phy_status,
	.set_channel		= rtw8822e_set_channel,
	.mac_init		= rtw8822x_mac_init,
	.mac_postinit		= NULL,
	.dump_fw_crash		= rtw8822e_dump_fw_crash,
	.read_rf		= rtw_phy_read_rf,
	.write_rf		= rtw_phy_write_rf_reg_mix,
	.set_tx_power_index	= rtw8822x_set_tx_power_index,
	.set_antenna		= rtw8822x_set_antenna,
	.cfg_ldo25		= rtw8822x_cfg_ldo25,
	.set_ampdu_factor	= NULL,
	.false_alarm_statistics	= rtw8822x_false_alarm_statistics,
	.dpk_track		= rtw8822e_dpk_track,
	.phy_calibration	= rtw8822e_phy_calibration,
	.cck_pd_set		= rtw8822x_phy_cck_pd_set,
	.pwr_track		= rtw8822e_pwr_track,
	.config_bfee		= rtw8822x_bf_config_bfee,
	.set_gid_table		= rtw_bf_set_gid_table,
	.cfg_csi_rate		= rtw_bf_cfg_csi_rate,
	.adaptivity_init	= rtw8822x_adaptivity_init,
	.adaptivity		= rtw8822x_adaptivity,
	.cfo_init		= rtw8822x_cfo_init,
	.cfo_track		= rtw8822x_cfo_track,
	.config_tx_path		= rtw8822x_config_tx_path,
	.config_txrx_mode	= rtw8822x_config_trx_mode,
	.led_set		= rtw8822x_led_set,
	.fill_txdesc_checksum	= rtw8822x_fill_txdesc_checksum,

	.coex_set_init		= rtw8822x_coex_cfg_init,
	.coex_set_ant_switch	= NULL,
	.coex_set_gnt_fix	= rtw8822x_coex_cfg_gnt_fix,
	.coex_set_gnt_debug	= rtw8822x_coex_cfg_gnt_debug,
	.coex_set_rfe_type	= rtw8822x_coex_cfg_rfe_type,
	.coex_set_wl_tx_power	= rtw8822x_coex_cfg_wl_tx_power,
	.coex_set_wl_rx_gain	= rtw8822x_coex_cfg_wl_rx_gain,
};

/* Shared-Antenna Coex Table */
static const struct coex_table_para table_sant_8822e[] = {
	{0xffffffff, 0xffffffff}, /* case-0 */
	{0x55555555, 0x55555555},
	{0x66555555, 0x66555555},
	{0xaaaaaaaa, 0xaaaaaaaa},
	{0x5a5a5a5a, 0x5a5a5a5a},
	{0xfafafafa, 0xfafafafa}, /* case-5 */
	{0x6a5a5555, 0xaaaaaaaa},
	{0x6a5a56aa, 0x6a5a56aa},
	{0x6a5a5a5a, 0x6a5a5a5a},
	{0x66555555, 0x5a5a5a5a},
	{0x66555555, 0x6a5a5a5a}, /* case-10 */
	{0x66555555, 0x6a5a5aaa},
	{0x66555555, 0x5a5a5aaa},
	{0x66555555, 0x6aaa5aaa},
	{0x66555555, 0xaaaa5aaa},
	{0x66555555, 0xaaaaaaaa}, /* case-15 */
	{0xffff55ff, 0xfafafafa},
	{0xffff55ff, 0x6afa5afa},
	{0xaaffffaa, 0xfafafafa},
	{0xaa5555aa, 0x5a5a5a5a},
	{0xaa5555aa, 0x6a5a5a5a}, /* case-20 */
	{0xaa5555aa, 0xaaaaaaaa},
	{0xffffffff, 0x5a5a5a5a},
	{0xffffffff, 0x5a5a5a5a},
	{0xffffffff, 0x55555555},
	{0xffffffff, 0x5a5a5aaa}, /* case-25 */
	{0x55555555, 0x5a5a5a5a},
	{0x55555555, 0xaaaaaaaa},
	{0x55555555, 0x6a5a6a5a},
	{0x66556655, 0x66556655},
	{0x66556aaa, 0x6a5a6aaa}, /*case-30*/
	{0xffffffff, 0x5aaa5aaa},
	{0x56555555, 0x5a5a5aaa},
	{0xdaffdaff, 0xdaffdaff},
	{0xddffddff, 0xddffddff},
	{0xe5555555, 0xe5555555}, /* case-35 */
	{0xea5a5a5a, 0xea5a5a5a},
	{0xea6a6a6a, 0xea6a6a6a},
};

/* Non-Shared-Antenna Coex Table */
static const struct coex_table_para table_nsant_8822e[] = {
	{0xffffffff, 0xffffffff}, /* case-100 */
	{0x55555555, 0x55555555},
	{0x66555555, 0x66555555},
	{0xaaaaaaaa, 0xaaaaaaaa},
	{0x5a5a5a5a, 0x5a5a5a5a},
	{0xfafafafa, 0xfafafafa}, /* case-105 */
	{0x5afa5afa, 0x5afa5afa},
	{0x55555555, 0xfafafafa},
	{0x66555555, 0xfafafafa},
	{0x66555555, 0x5a5a5a5a},
	{0x66555555, 0x6a5a5a5a}, /* case-110 */
	{0x66555555, 0xaaaaaaaa},
	{0xffff55ff, 0xfafafafa},
	{0xffff55ff, 0x5afa5afa},
	{0xffff55ff, 0xaaaaaaaa},
	{0xffff55ff, 0xffff55ff}, /* case-115 */
	{0xaaffffaa, 0x5afa5afa},
	{0xaaffffaa, 0xaaaaaaaa},
	{0xffffffff, 0xfafafafa},
	{0xffffffff, 0x5afa5afa},
	{0xffffffff, 0xaaaaaaaa}, /* case-120 */
	{0x55ff55ff, 0x5afa5afa},
	{0x55ff55ff, 0xaaaaaaaa},
	{0x55ff55ff, 0x55ff55ff}
};

/* Shared-Antenna TDMA */
static const struct coex_tdma_para tdma_sant_8822e[] = {
	{ {0x00, 0x00, 0x00, 0x00, 0x00} }, /* case-0 */
	{ {0x61, 0x45, 0x03, 0x11, 0x11} }, /* case-1 */
	{ {0x61, 0x3a, 0x03, 0x11, 0x11} },
	{ {0x61, 0x30, 0x03, 0x11, 0x11} },
	{ {0x61, 0x20, 0x03, 0x11, 0x11} },
	{ {0x61, 0x10, 0x03, 0x11, 0x11} }, /* case-5 */
	{ {0x61, 0x45, 0x03, 0x11, 0x10} },
	{ {0x61, 0x3a, 0x03, 0x11, 0x10} },
	{ {0x61, 0x30, 0x03, 0x11, 0x10} },
	{ {0x61, 0x20, 0x03, 0x11, 0x10} },
	{ {0x61, 0x10, 0x03, 0x11, 0x10} }, /* case-10 */
	{ {0x61, 0x08, 0x03, 0x11, 0x14} },
	{ {0x61, 0x08, 0x03, 0x10, 0x14} },
	{ {0x51, 0x08, 0x03, 0x10, 0x54} },
	{ {0x51, 0x08, 0x03, 0x10, 0x55} },
	{ {0x51, 0x08, 0x07, 0x10, 0x54} }, /* case-15 */
	{ {0x51, 0x45, 0x03, 0x10, 0x50} },
	{ {0x51, 0x3a, 0x03, 0x10, 0x50} },
	{ {0x51, 0x30, 0x03, 0x10, 0x50} },
	{ {0x51, 0x20, 0x03, 0x10, 0x50} },
	{ {0x51, 0x10, 0x03, 0x10, 0x50} }, /* case-20 */
	{ {0x51, 0x4a, 0x03, 0x10, 0x50} },
	{ {0x51, 0x0c, 0x03, 0x10, 0x54} },
	{ {0x55, 0x08, 0x03, 0x10, 0x54} },
	{ {0x65, 0x10, 0x03, 0x11, 0x10} },
	{ {0x51, 0x10, 0x03, 0x10, 0x51} }, /* case-25 */
	{ {0x51, 0x08, 0x03, 0x10, 0x50} },
	{ {0x61, 0x08, 0x03, 0x11, 0x11} }
};

/* Non-Shared-Antenna TDMA */
static const struct coex_tdma_para tdma_nsant_8822e[] = {
	{ {0x00, 0x00, 0x00, 0x00, 0x00} }, /* case-100 */
	{ {0x61, 0x45, 0x03, 0x11, 0x11} },
	{ {0x61, 0x3a, 0x03, 0x11, 0x11} },
	{ {0x61, 0x30, 0x03, 0x11, 0x11} },
	{ {0x61, 0x20, 0x03, 0x11, 0x11} },
	{ {0x61, 0x10, 0x03, 0x11, 0x11} }, /* case-105 */
	{ {0x61, 0x45, 0x03, 0x11, 0x10} },
	{ {0x61, 0x3a, 0x03, 0x11, 0x10} },
	{ {0x61, 0x30, 0x03, 0x11, 0x10} },
	{ {0x61, 0x20, 0x03, 0x11, 0x10} },
	{ {0x61, 0x10, 0x03, 0x11, 0x10} }, /* case-110 */
	{ {0x61, 0x08, 0x03, 0x11, 0x14} },
	{ {0x61, 0x08, 0x03, 0x10, 0x14} },
	{ {0x51, 0x08, 0x03, 0x10, 0x54} },
	{ {0x51, 0x08, 0x03, 0x10, 0x55} },
	{ {0x51, 0x08, 0x07, 0x10, 0x54} }, /* case-115 */
	{ {0x51, 0x45, 0x03, 0x10, 0x50} },
	{ {0x51, 0x3a, 0x03, 0x10, 0x50} },
	{ {0x51, 0x30, 0x03, 0x10, 0x50} },
	{ {0x51, 0x20, 0x03, 0x10, 0x50} },
	{ {0x51, 0x10, 0x03, 0x10, 0x50} }, /* case-120 */
	{ {0x51, 0x08, 0x03, 0x10, 0x50} }
};

/* rssi in percentage % (dbm = % - 100) */
static const u8 wl_rssi_step_8822e[] = {60, 50, 44, 30};
static const u8 bt_rssi_step_8822e[] = {8, 15, 20, 25};
static const struct coex_5g_afh_map afh_5g_8822e[] = { {0, 0, 0} };

/* wl_tx_dec_power, bt_tx_dec_power, wl_rx_gain, bt_rx_lna_constrain */
static const struct coex_rf_para rf_para_tx_8822e[] = {
	{0, 0, false, 7},  /* for normal */
	{0, 16, false, 7}, /* for WL-CPT */
	{8, 17, true, 4},
	{7, 18, true, 4},
	{6, 19, true, 4},
	{5, 20, true, 4},
	{0, 21, true, 4}   /* for gamg hid */
};

static const struct coex_rf_para rf_para_rx_8822e[] = {
	{0, 0, false, 7},  /* for normal */
	{0, 16, false, 7}, /* for WL-CPT */
	{3, 24, true, 5},
	{2, 26, true, 5},
	{1, 27, true, 5},
	{0, 28, true, 5},
	{0, 28, true, 5}   /* for gamg hid */
};

static_assert(ARRAY_SIZE(rf_para_tx_8822e) == ARRAY_SIZE(rf_para_rx_8822e));

static const u8
rtw8822e_pwrtrk_5gb_n[RTW_PWR_TRK_5G_NUM][RTW_PWR_TRK_TBL_SZ] = {
	{ 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	  0,  0,  0,  0,  0,  0,  0,  0,  0,  0 },
	{ 0,  1,  1,  2,  2,  3,  3,  4,  4,  5,
	  5,  5,  6,  6,  7,  7,  8,  8,  9,  9,
	 10, 10, 11, 11, 12, 12, 13, 13, 14, 14 },
	{ 0,  1,  1,  1,  2,  2,  2,  3,  3,  4,
	  4,  4,  5,  5,  5,  6,  6,  7,  7,  7,
	  8,  8,  8,  9,  9, 10, 10, 10, 11, 11 },
};

static const u8
rtw8822e_pwrtrk_5gb_p[RTW_PWR_TRK_5G_NUM][RTW_PWR_TRK_TBL_SZ] = {
	{ 0,  1,  1,  2,  3,  3,  4,  4,  5,  5,
	  6,  7,  7,  8,  8,  9,  9, 10, 11, 11,
	 12, 12, 13, 14, 14, 15, 15, 16, 16, 17 },
	{ 0,  1,  2,  3,  3,  4,  5,  6,  7,  8,
	  8,  9, 10, 11, 12, 12, 13, 14, 15, 16,
	 16, 17, 18, 19, 20, 21, 21, 22, 23, 24 },
	{ 0,  1,  2,  2,  3,  4,  4,  5,  6,  6,
	  7,  8,  8,  9, 10, 11, 11, 12, 13, 13,
	 14, 15, 15, 16, 17, 17, 18, 19, 19, 20 },
};

static const u8
rtw8822e_pwrtrk_5ga_n[RTW_PWR_TRK_5G_NUM][RTW_PWR_TRK_TBL_SZ] = {
	{ 0,  0,  0,  0,  0,  0,  0,  0,  1,  1,
	  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,
	  1,  1,  1,  1,  1,  1,  1,  1,  1,  1 },
	{ 0,  1,  1,  2,  2,  2,  3,  3,  4,  4,
	  5,  5,  5,  6,  6,  7,  7,  8,  8,  9,
	  9,  9, 10, 10, 11, 11, 12, 12, 12, 13 },
	{ 0,  1,  1,  1,  2,  2,  2,  3,  3,  4,
	  4,  4,  5,  5,  5,  6,  6,  6,  7,  7,
	  8,  8,  8,  9,  9,  9, 10, 10, 10, 11 },
};

static const u8
rtw8822e_pwrtrk_5ga_p[RTW_PWR_TRK_5G_NUM][RTW_PWR_TRK_TBL_SZ] = {
	{ 0,  1,  1,  2,  2,  3,  3,  3,  4,  4,
	  5,  5,  6,  6,  7,  7,  8,  8,  8,  9,
	  9, 10, 10, 11, 11, 12, 12, 13, 13, 13 },
	{ 0,  1,  2,  2,  3,  4,  4,  5,  6,  7,
	  7,  8,  9,  9, 10, 11, 12, 12, 13, 14,
	 14, 15, 16, 17, 17, 18, 19, 19, 20, 21 },
	{ 0,  1,  2,  3,  3,  4,  5,  6,  6,  7,
	  8,  9,  9, 10, 11, 12, 12, 13, 14, 15,
	 15, 16, 17, 18, 18, 19, 20, 21, 22, 22 },
};

static const u8 rtw8822e_pwrtrk_2gb_n[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  3,  3,  4,  5,  6,  7,  7,
	 8,  9, 10, 10, 11, 12, 13, 14, 14, 15,
	16, 17, 17, 18, 19, 20, 21, 21, 22, 23
};

static const u8 rtw8822e_pwrtrk_2gb_p[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  3,  4,  4,  5,  6,  7,  8,
	 9, 10, 10, 11, 12, 13, 14, 15, 15, 16,
	17, 18, 19, 20, 20, 21, 22, 23, 24, 25
};

static const u8 rtw8822e_pwrtrk_2ga_n[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  1,  2,  3,  3,  4,  5,  5,  6,
	 6,  7,  8,  8,  9, 10, 10, 11, 11, 12,
	13, 13, 14, 14, 15, 16, 16, 17, 18, 18
};

static const u8 rtw8822e_pwrtrk_2ga_p[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  2,  3,  4,  5,  5,  6,  7,
	 8,  8,  9, 10, 11, 11, 12, 13, 14, 14,
	15, 16, 17, 17, 18, 19, 20, 20, 21, 22
};

static const u8 rtw8822e_pwrtrk_2g_cck_b_n[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  3,  4,  4,  5,  6,  7,  8,
	 8,  9, 10, 11, 12, 13, 13, 14, 15, 16,
	17, 17, 18, 19, 20, 21, 22, 22, 23, 24
};

static const u8 rtw8822e_pwrtrk_2g_cck_b_p[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
	10, 11, 11, 12, 13, 14, 15, 16, 17, 18,
	19, 20, 21, 22, 23, 24, 24, 25, 26, 27
};

static const u8 rtw8822e_pwrtrk_2g_cck_a_n[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  2,  3,  4,  5,  5,  6,  7,
	 8,  8,  9, 10, 11, 11, 12, 13, 14, 14,
	15, 16, 17, 17, 18, 19, 20, 20, 21, 22
};

static const u8 rtw8822e_pwrtrk_2g_cck_a_p[RTW_PWR_TRK_TBL_SZ] = {
	 0,  1,  2,  3,  4,  4,  5,  6,  7,  8,
	 8,  9, 10, 11, 12, 13, 13, 14, 15, 16,
	17, 17, 18, 19, 20, 21, 21, 22, 23, 24
};

static const struct rtw_pwr_track_tbl rtw8822e_pwr_track_type0_tbl = {
	.pwrtrk_5gb_n[RTW_PWR_TRK_5G_1] = rtw8822e_pwrtrk_5gb_n[RTW_PWR_TRK_5G_1],
	.pwrtrk_5gb_n[RTW_PWR_TRK_5G_2] = rtw8822e_pwrtrk_5gb_n[RTW_PWR_TRK_5G_2],
	.pwrtrk_5gb_n[RTW_PWR_TRK_5G_3] = rtw8822e_pwrtrk_5gb_n[RTW_PWR_TRK_5G_3],
	.pwrtrk_5gb_p[RTW_PWR_TRK_5G_1] = rtw8822e_pwrtrk_5gb_p[RTW_PWR_TRK_5G_1],
	.pwrtrk_5gb_p[RTW_PWR_TRK_5G_2] = rtw8822e_pwrtrk_5gb_p[RTW_PWR_TRK_5G_2],
	.pwrtrk_5gb_p[RTW_PWR_TRK_5G_3] = rtw8822e_pwrtrk_5gb_p[RTW_PWR_TRK_5G_3],
	.pwrtrk_5ga_n[RTW_PWR_TRK_5G_1] = rtw8822e_pwrtrk_5ga_n[RTW_PWR_TRK_5G_1],
	.pwrtrk_5ga_n[RTW_PWR_TRK_5G_2] = rtw8822e_pwrtrk_5ga_n[RTW_PWR_TRK_5G_2],
	.pwrtrk_5ga_n[RTW_PWR_TRK_5G_3] = rtw8822e_pwrtrk_5ga_n[RTW_PWR_TRK_5G_3],
	.pwrtrk_5ga_p[RTW_PWR_TRK_5G_1] = rtw8822e_pwrtrk_5ga_p[RTW_PWR_TRK_5G_1],
	.pwrtrk_5ga_p[RTW_PWR_TRK_5G_2] = rtw8822e_pwrtrk_5ga_p[RTW_PWR_TRK_5G_2],
	.pwrtrk_5ga_p[RTW_PWR_TRK_5G_3] = rtw8822e_pwrtrk_5ga_p[RTW_PWR_TRK_5G_3],
	.pwrtrk_2gb_n = rtw8822e_pwrtrk_2gb_n,
	.pwrtrk_2gb_p = rtw8822e_pwrtrk_2gb_p,
	.pwrtrk_2ga_n = rtw8822e_pwrtrk_2ga_n,
	.pwrtrk_2ga_p = rtw8822e_pwrtrk_2ga_p,
	.pwrtrk_2g_cckb_n = rtw8822e_pwrtrk_2g_cck_b_n,
	.pwrtrk_2g_cckb_p = rtw8822e_pwrtrk_2g_cck_b_p,
	.pwrtrk_2g_ccka_n = rtw8822e_pwrtrk_2g_cck_a_n,
	.pwrtrk_2g_ccka_p = rtw8822e_pwrtrk_2g_cck_a_p,
};

static const struct rtw_rfe_def rtw8822e_rfe_defs[] = {
	[0] = RTW_DEF_RFE(8822e, 0, 0, 0),
	[1] = RTW_DEF_RFE(8822e, 0, 0, 0),
	[2] = RTW_DEF_RFE(8822e, 0, 0, 0),
	[3] = RTW_DEF_RFE(8822e, 0, 0, 0),
	[4] = RTW_DEF_RFE(8822e, 0, 0, 0),
	[5] = RTW_DEF_RFE(8822e, 0, 5, 0),
	[6] = RTW_DEF_RFE(8822e, 0, 0, 0),
};

#ifdef CONFIG_PM
static const struct wiphy_wowlan_support rtw_wowlan_stub_8822e = {
	.flags = WIPHY_WOWLAN_MAGIC_PKT | WIPHY_WOWLAN_GTK_REKEY_FAILURE |
		 WIPHY_WOWLAN_DISCONNECT | WIPHY_WOWLAN_SUPPORTS_GTK_REKEY |
		 WIPHY_WOWLAN_NET_DETECT,
	.n_patterns = RTW_MAX_PATTERN_NUM,
	.pattern_max_len = RTW_MAX_PATTERN_SIZE,
	.pattern_min_len = 1,
	.max_nd_match_sets = 4,
};
#endif

static const struct rtw_reg_domain coex_info_hw_regs_8822e[] = {
	{0x1860, BIT(3), RTW_REG_DOMAIN_MAC8},
	{0x4160, BIT(3), RTW_REG_DOMAIN_MAC8},
	{0x1c32, BIT(6), RTW_REG_DOMAIN_MAC8},
	{0x1c38, BIT(28), RTW_REG_DOMAIN_MAC32},
	{0, 0, RTW_REG_DOMAIN_NL},
	{0x430, MASKDWORD, RTW_REG_DOMAIN_MAC32},
	{0x434, MASKDWORD, RTW_REG_DOMAIN_MAC32},
	{0x42a, MASKLWORD, RTW_REG_DOMAIN_MAC16},
	{0x426, MASKBYTE0, RTW_REG_DOMAIN_MAC8},
	{0x45e, BIT(3), RTW_REG_DOMAIN_MAC8},
	{0x454, MASKLWORD, RTW_REG_DOMAIN_MAC16},
	{0, 0, RTW_REG_DOMAIN_NL},
	{0x4c, BIT(24) | BIT(23), RTW_REG_DOMAIN_MAC32},
	{0x64, BIT(0), RTW_REG_DOMAIN_MAC8},
	{0x4c6, BIT(4), RTW_REG_DOMAIN_MAC8},
	{0x40, BIT(5), RTW_REG_DOMAIN_MAC8},
	{0x1, RFREG_MASK, RTW_REG_DOMAIN_RF_B},
	{0, 0, RTW_REG_DOMAIN_NL},
	{0x550, MASKDWORD, RTW_REG_DOMAIN_MAC32},
	{0x522, MASKBYTE0, RTW_REG_DOMAIN_MAC8},
	{0x953, BIT(1), RTW_REG_DOMAIN_MAC8},
	{0xc50, MASKBYTE0, RTW_REG_DOMAIN_MAC8},
};

const struct rtw_chip_info rtw8822e_hw_spec = {
	.ops = &rtw8822e_ops,
	.id = RTW_CHIP_TYPE_8822E,
	.fw_name = "rtw88/rtw8822e_fw.bin",
	.wlan_cpu = RTW_WCPU_3081,
	.tx_pkt_desc_sz = 48,
	.tx_buf_desc_sz = 16,
	.rx_pkt_desc_sz = 24,
	.rx_buf_desc_sz = 8,
	.phy_efuse_size = 1216,
	.log_efuse_size = 2048,
	.ptct_efuse_size = 832,
	.txff_size = 262144,
	.rxff_size = 24576,
	.fw_rxff_size = 12288,
	.rsvd_drv_pg_num = 16,
	.txgi_factor = 2,
	.is_pwr_by_rate_dec = false,
	.max_power_index = 0x7f,
	.csi_buf_pg_num = 50,
	.band = RTW_BAND_2G | RTW_BAND_5G,
	.page_size = TX_PAGE_SIZE,
	.dig_min = 0x20,
	.amsdu_in_ampdu = true,
	.usb_tx_agg_desc_num = 3,
	.hw_feature_report = true,
	.c2h_ra_report_size = 7,
	.old_datarate_fb_limit = false,
	.default_1ss_tx_path = BB_PATH_A,
	.path_div_supported = true,
	.ht_supported = true,
	.vht_supported = true,
	.lps_deep_mode_supported = BIT(LPS_DEEP_MODE_LCLK) | BIT(LPS_DEEP_MODE_PG),
	.sys_func_en = 0xD8,
	.pwr_on_seq = card_enable_flow_8822e,
	.pwr_off_seq = card_disable_flow_8822e,
	.page_table = page_table_8822e,
	.rqpn_table = rqpn_table_8822e,
	.prioq_addrs = &prioq_addrs_8822e,
	.intf_table = &phy_para_table_8822e,
	.dig = rtw8822x_dig,
	.dig_cck = NULL,
	.rf_base_addr = {0x3c00, 0x4c00},
	.rf_sipi_addr = {0x1808, 0x4108},
	.ltecoex_addr = &rtw8822x_ltecoex_addr,
	.mac_tbl = &rtw8822e_mac_tbl,
	.agc_tbl = &rtw8822e_agc_tbl,
	.bb_tbl = &rtw8822e_bb_tbl,
	.rfk_init_tbl = &rtw8822e_array_mp_cal_init_tbl,
	.rf_tbl = {&rtw8822e_rf_b_tbl, &rtw8822e_rf_a_tbl},
	.rfe_defs = rtw8822e_rfe_defs,
	.rfe_defs_size = ARRAY_SIZE(rtw8822e_rfe_defs),
	.en_dis_dpd = true,
	.dpd_ratemask = DIS_DPD_RATEALL,
	.iqk_threshold = 8,
	.lck_threshold = 4,
	.bfer_su_max_num = 2,
	.bfer_mu_max_num = 1,
	.rx_ldpc = true,
	.tx_stbc = true,
	.edcca_th = rtw8822x_edcca_th,
	.l2h_th_ini_cs = 60,
	.l2h_th_ini_ad = 45,
	.ampdu_density = IEEE80211_HT_MPDU_DENSITY_2,

#ifdef CONFIG_PM
	.wow_fw_name = "rtw88/rtw8822e_wow_fw.bin",
	.wowlan_stub = &rtw_wowlan_stub_8822e,
	.max_sched_scan_ssids = 4,
#endif
	.max_scan_ie_len = (RTW_PROBE_PG_CNT - 1) * TX_PAGE_SIZE,
	.coex_para_ver = 0x2409130a,
	.bt_desired_ver = 0x0a,
	.scbd_support = true,
	.new_scbd10_def = true,
	.ble_hid_profile_support = true,
	.wl_mimo_ps_support = true,
	.pstdma_type = COEX_PSTDMA_FORCE_LPSOFF,
	.bt_rssi_type = COEX_BTRSSI_DBM,
	.ant_isolation = 15,
	.rssi_tolerance = 2,
	.wl_rssi_step = wl_rssi_step_8822e,
	.bt_rssi_step = bt_rssi_step_8822e,
	.table_sant_num = ARRAY_SIZE(table_sant_8822e),
	.table_sant = table_sant_8822e,
	.table_nsant_num = ARRAY_SIZE(table_nsant_8822e),
	.table_nsant = table_nsant_8822e,
	.tdma_sant_num = ARRAY_SIZE(tdma_sant_8822e),
	.tdma_sant = tdma_sant_8822e,
	.tdma_nsant_num = ARRAY_SIZE(tdma_nsant_8822e),
	.tdma_nsant = tdma_nsant_8822e,
	.wl_rf_para_num = ARRAY_SIZE(rf_para_tx_8822e),
	.wl_rf_para_tx = rf_para_tx_8822e,
	.wl_rf_para_rx = rf_para_rx_8822e,
	.bt_afh_span_bw20 = 0x24,
	.bt_afh_span_bw40 = 0x36,
	.afh_5g_num = ARRAY_SIZE(afh_5g_8822e),
	.afh_5g = afh_5g_8822e,

	.coex_info_hw_regs_num = ARRAY_SIZE(coex_info_hw_regs_8822e),
	.coex_info_hw_regs = coex_info_hw_regs_8822e,

	.fw_fifo_addr = {0x780, 0x700, 0x780, 0x660, 0x650, 0x680},
	.fwcd_segs = &rtw8822e_fwcd_segs,
};
EXPORT_SYMBOL(rtw8822e_hw_spec);

MODULE_FIRMWARE("rtw88/rtw8822e_fw.bin");
MODULE_FIRMWARE("rtw88/rtw8822e_wow_fw.bin");

MODULE_AUTHOR("Realtek Corporation");
MODULE_AUTHOR("Mayank Raut <msingh2127@gmail.com>");
MODULE_DESCRIPTION("Realtek 802.11ac wireless 8822e driver");
MODULE_LICENSE("Dual BSD/GPL");
