/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/* Copyright(c) 2018-2019  Realtek Corporation
 */

#ifndef __RTW8822X_H__
#define __RTW8822X_H__

void __rtw8822x_dac_iq_sort(struct rtw_dev *rtwdev, u32 *v1, u32 *v2);
void rtw8822x_query_phy_status(struct rtw_dev *rtwdev, u8 *phy_status,
			       struct rtw_rx_pkt_stat *pkt_stat);
void rtw8822x_adaptivity(struct rtw_dev *rtwdev);
void rtw8822x_adaptivity_init(struct rtw_dev *rtwdev);
void rtw8822x_bf_config_bfee(struct rtw_dev *rtwdev, struct rtw_vif *vif,
			     struct rtw_bfee *bfee, bool enable);
void rtw8822x_cfg_ldo25(struct rtw_dev *rtwdev, bool enable);
void rtw8822x_cfo_init(struct rtw_dev *rtwdev);
void rtw8822x_cfo_track(struct rtw_dev *rtwdev);
void rtw8822x_coex_cfg_gnt_debug(struct rtw_dev *rtwdev);
void rtw8822x_coex_cfg_gnt_fix(struct rtw_dev *rtwdev);
void rtw8822x_coex_cfg_init(struct rtw_dev *rtwdev);
void rtw8822x_coex_cfg_rfe_type(struct rtw_dev *rtwdev);
void rtw8822x_coex_cfg_wl_rx_gain(struct rtw_dev *rtwdev, bool low_gain);
void rtw8822x_coex_cfg_wl_tx_power(struct rtw_dev *rtwdev, u8 wl_pwr);
void rtw8822x_config_trx_mode(struct rtw_dev *rtwdev, u8 tx_path,
			      u8 rx_path, bool is_tx2_path);
void rtw8822x_config_tx_path(struct rtw_dev *rtwdev, u8 tx_path,
			     enum rtw_bb_path tx_path_sel_1ss,
			     enum rtw_bb_path tx_path_cck,
			     bool is_tx2_path);
bool rtw8822x_dac_iq_check(struct rtw_dev *rtwdev, u32 value);
extern const struct rtw_hw_reg rtw8822x_dig[];
void rtw8822x_dpk_set_gnt_wl(struct rtw_dev *rtwdev, bool is_before_k);
void rtw8822x_dpk_tx_pause(struct rtw_dev *rtwdev);
extern const struct rtw_hw_reg_offset rtw8822x_edcca_th[];
void rtw8822x_false_alarm_statistics(struct rtw_dev *rtwdev);
void rtw8822x_fill_txdesc_checksum(struct rtw_dev *rtwdev,
				   struct rtw_tx_pkt_info *pkt_info,
				   u8 *txdesc);
void rtw8822x_header_file_init(struct rtw_dev *rtwdev, bool pre);
void rtw8822x_led_set(struct led_classdev *led,
		      enum led_brightness brightness);
extern const struct rtw_ltecoex_addr rtw8822x_ltecoex_addr;
int rtw8822x_mac_init(struct rtw_dev *rtwdev);
void rtw8822x_phy_cck_pd_set(struct rtw_dev *rtwdev, u8 new_lvl);
void rtw8822x_pwr_track_path(struct rtw_dev *rtwdev,
			     struct rtw_swing_table *swing_table,
			     u8 path);
void rtw8822x_pwr_track_stats(struct rtw_dev *rtwdev, u8 path);
void rtw8822x_pwrtrack_init(struct rtw_dev *rtwdev);
int rtw8822x_read_efuse(struct rtw_dev *rtwdev, u8 *log_map);
void rtw8822x_rf_minmax_cmp(struct rtw_dev *rtwdev, u32 value,
			    u32 *min, u32 *max);
void rtw8822x_rf_x2_check(struct rtw_dev *rtwdev);
void rtw8822x_rfk_handshake(struct rtw_dev *rtwdev, bool is_before_k);
void rtw8822x_rfk_power_save(struct rtw_dev *rtwdev,
			     bool is_power_save);
int rtw8822x_set_antenna(struct rtw_dev *rtwdev,
			 int radio_idx,
			 u32 antenna_tx,
			 u32 antenna_rx);
void rtw8822x_set_power_trim(struct rtw_dev *rtwdev, s8 bb_gain[2][8]);
void rtw8822x_set_tx_power_index(struct rtw_dev *rtwdev);
void rtw8822x_toggle_igi(struct rtw_dev *rtwdev);

#endif
