/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/* Copyright(c) 2018-2019  Realtek Corporation
 */

#ifndef __RTW8822E_H__
#define __RTW8822E_H__

extern const struct rtw_chip_info rtw8822e_hw_spec;

void rtw8822e_parse_tbl_dpk(struct rtw_dev *rtwdev,
			    const struct rtw_table *tbl);

#endif
