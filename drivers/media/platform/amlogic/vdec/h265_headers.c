// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Rebuild HEVC VPS, SPS and PPS NAL units from the V4L2 stateless controls.
 *
 * The HEVC microcode parses the parameter sets and the slice headers itself;
 * there is no way to hand it the values directly.  A stateless client sends
 * only slice NAL units and puts the parameter sets in controls, so the driver
 * writes them back out as NAL units in front of every access unit, as it does
 * for H.264 (h264_headers.c).
 *
 * What the microcode needs from them is what the slice header syntax and the
 * decoding process depend on.  Everything else - VUI, the conformance window,
 * HRD, extensions - is left out: the driver sizes its buffers from the coded
 * picture size and the client crops.
 */

#include <linux/kernel.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <media/v4l2-ctrls.h>

#include "hevc.h"

#define H265_NAL_HDR_VPS	0x40	/* nal_unit_type 32, layer 0 */
#define H265_NAL_HDR_SPS	0x42	/* nal_unit_type 33 */
#define H265_NAL_HDR_PPS	0x44	/* nal_unit_type 34 */
#define H265_NAL_HDR_TID	0x01	/* nuh_temporal_id_plus1 = 1 */

#define H265_PROFILE_MAIN	1
#define H265_PROFILE_MAIN_10	2
#define H265_PROFILE_REXT	4
#define H265_LEVEL_5_1		153

#define H265_MAX_DELTA_POCS	16
#define H265_MAX_SUB_LAYERS_M1	6

/*
 * Bit writer straight into the NAL unit: every completed byte goes through
 * the emulation prevention check, so no separate RBSP copy is needed.
 */
struct h265_bw {
	u8 *buf;
	size_t size;
	size_t n;
	u32 acc;
	int nbits;
	int zeros;
	bool overflow;
};

static void bw_raw(struct h265_bw *bw, u8 b)
{
	if (bw->n >= bw->size) {
		bw->overflow = true;
		return;
	}
	bw->buf[bw->n++] = b;
}

static void bw_byte(struct h265_bw *bw, u8 b)
{
	if (bw->zeros >= 2 && b <= 3) {
		bw_raw(bw, 3);		/* emulation_prevention_three_byte */
		bw->zeros = 0;
	}
	bw_raw(bw, b);
	bw->zeros = b ? 0 : bw->zeros + 1;
}

static void bw_bit(struct h265_bw *bw, u32 v)
{
	bw->acc = (bw->acc << 1) | (v & 1);
	if (++bw->nbits == 8) {
		bw_byte(bw, bw->acc);
		bw->acc = 0;
		bw->nbits = 0;
	}
}

static void bw_bits(struct h265_bw *bw, u64 v, int n)
{
	while (n-- > 0)
		bw_bit(bw, v >> n);
}

static void bw_ue(struct h265_bw *bw, u32 v)
{
	u64 t = (u64)v + 1;
	int bits = fls64(t);

	bw_bits(bw, 0, bits - 1);
	bw_bits(bw, t, bits);
}

static void bw_se(struct h265_bw *bw, int v)
{
	s64 t = v;

	bw_ue(bw, t > 0 ? 2 * t - 1 : -2 * t);
}

static void bw_flag(struct h265_bw *bw, u64 flags, u64 flag)
{
	bw_bit(bw, !!(flags & flag));
}

/* Four byte start code and the two byte NAL unit header. */
static void bw_start(struct h265_bw *bw, u8 *out, size_t size, u8 hdr)
{
	*bw = (struct h265_bw){ .buf = out, .size = size };
	bw_raw(bw, 0);
	bw_raw(bw, 0);
	bw_raw(bw, 0);
	bw_raw(bw, 1);
	bw_byte(bw, hdr);
	bw_byte(bw, H265_NAL_HDR_TID);
}

/* rbsp_trailing_bits(); returns the length of the NAL unit. */
static int bw_finish(struct h265_bw *bw)
{
	bw_bit(bw, 1);
	while (bw->nbits)
		bw_bit(bw, 0);

	return bw->overflow ? -ENOSPC : bw->n;
}

static u8 h265_sub_layers_minus1(const struct v4l2_ctrl_hevc_sps *sps)
{
	return min_t(u8, sps->sps_max_sub_layers_minus1, H265_MAX_SUB_LAYERS_M1);
}

/*
 * profile_tier_level(1, max_sub_layers_minus1), 7.3.3.  The control carries
 * no profile or level, so they are made up from the format: Main or Main 10,
 * format range extensions for anything else, level 5.1 (enough for the
 * largest picture the core decodes).  The microcode does not act on them.
 */
static void bw_profile_tier_level(struct h265_bw *bw,
				  const struct v4l2_ctrl_hevc_sps *sps)
{
	u8 max_sub = h265_sub_layers_minus1(sps);
	u32 profile;
	int i;

	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 > 2 ||
	    sps->bit_depth_chroma_minus8 > 2)
		profile = H265_PROFILE_REXT;
	else if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
		profile = H265_PROFILE_MAIN_10;
	else
		profile = H265_PROFILE_MAIN;

	bw_bits(bw, 0, 2);			/* general_profile_space */
	bw_bit(bw, 0);				/* general_tier_flag */
	bw_bits(bw, profile, 5);		/* general_profile_idc */
	/* A Main stream is also a Main 10 one. */
	for (i = 0; i < 32; i++)
		bw_bit(bw, i == profile ||
		       (profile == H265_PROFILE_MAIN && i == H265_PROFILE_MAIN_10));
	bw_bit(bw, 1);				/* general_progressive_source_flag */
	bw_bit(bw, 0);				/* general_interlaced_source_flag */
	bw_bit(bw, 0);				/* general_non_packed_constraint_flag */
	bw_bit(bw, 1);				/* general_frame_only_constraint_flag */
	bw_bits(bw, 0, 32);			/* 43 reserved/constraint bits */
	bw_bits(bw, 0, 11);
	bw_bit(bw, 0);				/* general_inbld_flag */
	bw_bits(bw, H265_LEVEL_5_1, 8);		/* general_level_idc */
	for (i = 0; i < max_sub; i++) {
		bw_bit(bw, 0);			/* sub_layer_profile_present_flag */
		bw_bit(bw, 0);			/* sub_layer_level_present_flag */
	}
	if (max_sub)
		for (i = max_sub; i < 8; i++)
			bw_bits(bw, 0, 2);	/* reserved_zero_2bits */
}

/*
 * The DPB size, reorder and latency of every sub-layer.  The control carries
 * the values of the highest one only; writing them for each sub-layer
 * explicitly (rather than with sub_layer_ordering_info_present_flag = 0)
 * gives the microcode the sub-layer 0 values it sizes the DPB from.
 */
static void bw_sub_layer_ordering(struct h265_bw *bw,
				  const struct v4l2_ctrl_hevc_sps *sps)
{
	int i;

	bw_bit(bw, 1);			/* sub_layer_ordering_info_present_flag */
	for (i = 0; i <= h265_sub_layers_minus1(sps); i++) {
		bw_ue(bw, sps->sps_max_dec_pic_buffering_minus1);
		bw_ue(bw, sps->sps_max_num_reorder_pics);
		bw_ue(bw, sps->sps_max_latency_increase_plus1);
	}
}

int aml_h265_build_vps(u8 *out, size_t out_size,
		       const struct v4l2_ctrl_hevc_sps *sps)
{
	struct h265_bw bw;

	bw_start(&bw, out, out_size, H265_NAL_HDR_VPS);
	bw_bits(&bw, sps->video_parameter_set_id, 4);
	bw_bit(&bw, 1);			/* vps_base_layer_internal_flag */
	bw_bit(&bw, 1);			/* vps_base_layer_available_flag */
	bw_bits(&bw, 0, 6);		/* vps_max_layers_minus1 */
	bw_bits(&bw, h265_sub_layers_minus1(sps), 3);
	bw_bit(&bw, 1);			/* vps_temporal_id_nesting_flag */
	bw_bits(&bw, 0xffff, 16);	/* vps_reserved_0xffff_16bits */
	bw_profile_tier_level(&bw, sps);
	bw_sub_layer_ordering(&bw, sps);
	bw_bits(&bw, 0, 6);		/* vps_max_layer_id */
	bw_ue(&bw, 0);			/* vps_num_layer_sets_minus1 */
	bw_bit(&bw, 0);			/* vps_timing_info_present_flag */
	bw_bit(&bw, 0);			/* vps_extension_flag */

	return bw_finish(&bw);
}

/* Up-right diagonal scan, 6.5.3: raster position of the i-th coefficient. */
static void h265_diag_scan(u8 *pos, int blk)
{
	int i = 0, x = 0, y = 0;

	while (i < blk * blk) {
		while (y >= 0) {
			if (x < blk && y < blk)
				pos[i++] = y * blk + x;
			y--;
			x++;
		}
		y = x;
		x = 0;
	}
}

/*
 * scaling_list_data(), 7.3.4.  The control holds the lists in raster order,
 * already resolved by the client (default, SPS or PPS lists), so each one is
 * written out explicitly with scaling_list_pred_mode_flag = 1.  The coded
 * coefficients run in up-right diagonal order over a 4x4 or 8x8 grid.  For
 * 32x32 only matrixId 0 and 3 exist, which are scaling_list_32x32[0] and [1].
 */
static void bw_scaling_list_data(struct h265_bw *bw,
				 const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	u8 scan4[16], scan8[64];
	int size_id, matrix_id, i;

	h265_diag_scan(scan4, 4);
	h265_diag_scan(scan8, 8);

	for (size_id = 0; size_id < 4; size_id++) {
		for (matrix_id = 0; matrix_id < 6;
		     matrix_id += size_id == 3 ? 3 : 1) {
			int n = size_id ? 64 : 16, next = 8;
			const u8 *list, *scan = size_id ? scan8 : scan4;

			switch (size_id) {
			case 0:
				list = sm->scaling_list_4x4[matrix_id];
				break;
			case 1:
				list = sm->scaling_list_8x8[matrix_id];
				break;
			case 2:
				list = sm->scaling_list_16x16[matrix_id];
				next = sm->scaling_list_dc_coef_16x16[matrix_id];
				break;
			default:
				list = sm->scaling_list_32x32[matrix_id / 3];
				next = sm->scaling_list_dc_coef_32x32[matrix_id / 3];
				break;
			}

			bw_bit(bw, 1);	/* scaling_list_pred_mode_flag */
			if (size_id > 1)
				bw_se(bw, next - 8);	/* scaling_list_dc_coef_minus8 */
			for (i = 0; i < n; i++) {
				int v = list[scan[i]], delta = v - next;

				if (delta > 127)
					delta -= 256;
				else if (delta < -128)
					delta += 256;
				bw_se(bw, delta);	/* scaling_list_delta_coef */
				next = v;
			}
		}
	}
}

/* Real lists have no zero entry; the control's default is all zeroes. */
static bool h265_scaling_valid(const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	return sm && !memchr(sm, 0, sizeof(*sm));
}

/* An explicitly coded short-term RPS, as POC deltas. */
struct h265_rps {
	int n_neg, n_pos;
	int neg[H265_MAX_DELTA_POCS], pos[H265_MAX_DELTA_POCS];
	bool neg_used[H265_MAX_DELTA_POCS], pos_used[H265_MAX_DELTA_POCS];
};

struct h265_rps_ent {
	int delta;
	bool used;
};

static int h265_rps_ent_cmp(const void *a, const void *b)
{
	const struct h265_rps_ent *x = a, *y = b;
	int dx = abs(x->delta), dy = abs(y->delta);

	return dx < dy ? -1 : dx > dy;
}

static bool h265_idx_in(u8 idx, const u8 *list, u8 n)
{
	u8 i;

	for (i = 0; i < n && i < V4L2_HEVC_DPB_ENTRIES_NUM_MAX; i++)
		if (list[i] == idx)
			return true;
	return false;
}

/*
 * The short-term RPS of the current picture, from the decode parameters:
 * the pictures in PocStCurrBefore/After, used by the current picture, then
 * as many of the other short-term pictures in the DPB as the DPB size allows,
 * as "foll" entries, so the driver keeps them as references.
 */
static void h265_rps_from_decode(struct h265_rps *rps,
				 const struct v4l2_ctrl_hevc_sps *sps,
				 const struct v4l2_ctrl_hevc_decode_params *dec)
{
	struct h265_rps_ent neg[H265_MAX_DELTA_POCS], pos[H265_MAX_DELTA_POCS];
	int max = sps->sps_max_dec_pic_buffering_minus1;
	int n_neg = 0, n_pos = 0, pass, i;
	u8 n_dpb;

	memset(rps, 0, sizeof(*rps));
	if (!dec)
		return;
	n_dpb = min_t(u8, dec->num_active_dpb_entries, V4L2_HEVC_DPB_ENTRIES_NUM_MAX);

	/* pass 0: pictures the current one uses, pass 1: the others */
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < n_dpb; i++) {
			const struct v4l2_hevc_dpb_entry *e = &dec->dpb[i];
			int delta = e->pic_order_cnt_val - dec->pic_order_cnt_val;
			bool used;

			if (!delta || (e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE))
				continue;
			used = delta < 0 ?
			       h265_idx_in(i, dec->poc_st_curr_before,
					   dec->num_poc_st_curr_before) :
			       h265_idx_in(i, dec->poc_st_curr_after,
					   dec->num_poc_st_curr_after);
			if (pass ? used : !used)
				continue;
			if (pass && n_neg + n_pos >= max)
				break;
			if (n_neg + n_pos >= H265_MAX_DELTA_POCS)
				break;
			if (delta < 0)
				neg[n_neg++] = (struct h265_rps_ent){ delta, used };
			else
				pos[n_pos++] = (struct h265_rps_ent){ delta, used };
		}
	}

	/* closest first on either side */
	sort(neg, n_neg, sizeof(neg[0]), h265_rps_ent_cmp, NULL);
	sort(pos, n_pos, sizeof(pos[0]), h265_rps_ent_cmp, NULL);
	for (i = 0; i < n_neg; i++) {
		if (i && neg[i].delta == rps->neg[rps->n_neg - 1])
			continue;
		rps->neg[rps->n_neg] = neg[i].delta;
		rps->neg_used[rps->n_neg++] = neg[i].used;
	}
	for (i = 0; i < n_pos; i++) {
		if (i && pos[i].delta == rps->pos[rps->n_pos - 1])
			continue;
		rps->pos[rps->n_pos] = pos[i].delta;
		rps->pos_used[rps->n_pos++] = pos[i].used;
	}
}

/* st_ref_pic_set() coded explicitly (inter_ref_pic_set_prediction_flag 0). */
static void bw_st_rps_explicit(struct h265_bw *bw, const struct h265_rps *rps)
{
	int i, prev;

	bw_ue(bw, rps->n_neg);
	bw_ue(bw, rps->n_pos);
	for (i = 0, prev = 0; i < rps->n_neg; i++) {
		bw_ue(bw, prev - rps->neg[i] - 1);	/* delta_poc_s0_minus1 */
		bw_bit(bw, rps->neg_used[i]);
		prev = rps->neg[i];
	}
	for (i = 0, prev = 0; i < rps->n_pos; i++) {
		bw_ue(bw, rps->pos[i] - prev - 1);	/* delta_poc_s1_minus1 */
		bw_bit(bw, rps->pos_used[i]);
		prev = rps->pos[i];
	}
}

/*
 * st_ref_pic_set(idx) exactly as the client parsed it.  In the SPS,
 * idx < num_short_term_ref_pic_sets, so delta_idx_minus1 is never coded and
 * the reference set is always idx - 1.  @ndp holds NumDeltaPocs of the sets
 * written so far; an entry of a predicted set is in it when
 * use_delta_flag is 1, which is inferred when used_by_curr_pic_flag is 1.
 */
static void bw_st_rps_ext(struct h265_bw *bw,
			  const struct v4l2_ctrl_hevc_ext_sps_st_rps *s,
			  int idx, u8 *ndp)
{
	bool inter = idx && (s->flags &
			     V4L2_HEVC_EXT_SPS_ST_RPS_FLAG_INTER_REF_PIC_SET_PRED);
	int i, n, np;

	if (idx)
		bw_bit(bw, inter);
	if (inter) {
		n = 0;
		bw_bit(bw, s->delta_rps_sign);
		bw_ue(bw, s->abs_delta_rps_minus1);
		for (i = 0; i <= ndp[idx - 1]; i++) {
			bool used = s->used_by_curr_pic & BIT(i);
			bool use = used || (s->use_delta_flag & BIT(i));

			bw_bit(bw, used);
			if (!used)
				bw_bit(bw, use);
			n += use;
		}
		ndp[idx] = min(n, H265_MAX_DELTA_POCS);
		return;
	}

	/* The control core already bounds the sum by 16. */
	n = min_t(int, s->num_negative_pics, H265_MAX_DELTA_POCS);
	np = min_t(int, s->num_positive_pics, H265_MAX_DELTA_POCS - n);
	bw_ue(bw, n);
	bw_ue(bw, np);
	for (i = 0; i < n; i++) {
		bw_ue(bw, s->delta_poc_s0_minus1[i]);
		bw_bit(bw, !!(s->used_by_curr_pic & BIT(i)));
	}
	for (i = 0; i < np; i++) {
		bw_ue(bw, s->delta_poc_s1_minus1[i]);
		bw_bit(bw, !!(s->used_by_curr_pic & BIT(n + i)));
	}
	ndp[idx] = n + np;
}

/*
 * The short-term RPS candidates.  With V4L2_CID_STATELESS_HEVC_EXT_SPS_ST_RPS
 * they are written as the stream had them.
 *
 * Without it the classic controls do not carry them at all.  The number of
 * sets is still written as is, which keeps the width of
 * short_term_ref_pic_set_idx in the slice header right, and every set is made
 * the RPS of the current picture as the decode parameters describe it.  A
 * slice that picks one from the SPS then gets the right pictures and the
 * right NumPicTotalCurr (which sizes list_entry_lX); the "foll" pictures of
 * the real set are only approximated by the other short-term pictures in the
 * DPB.  Not covered: a slice header that codes its own RPS predicted from an
 * SPS set (inter_ref_pic_set_prediction_flag in the slice) parses against the
 * real set's NumDeltaPocs, which this cannot reproduce.
 */
static void bw_st_rps_sets(struct h265_bw *bw, const struct aml_h265_hdr_ctrls *c)
{
	const struct v4l2_ctrl_hevc_sps *sps = c->sps;
	int i, n = sps->num_short_term_ref_pic_sets;

	bw_ue(bw, n);
	if (c->st_rps && c->n_st >= n) {
		u8 ndp[AML_HEVC_MAX_ST_RPS];

		for (i = 0; i < n && i < ARRAY_SIZE(ndp); i++)
			bw_st_rps_ext(bw, &c->st_rps[i], i, ndp);
	} else if (n) {
		struct h265_rps rps;

		h265_rps_from_decode(&rps, sps, c->decode);
		for (i = 0; i < n; i++) {
			if (i)
				bw_bit(bw, 0);	/* inter_ref_pic_set_prediction_flag */
			bw_st_rps_explicit(bw, &rps);
		}
	}
}

/*
 * Long-term candidates.  With V4L2_CID_STATELESS_HEVC_EXT_SPS_LT_RPS as the
 * stream had them; without it only their number is known, and they are
 * written as POC lsb 0, not used.  That keeps lt_idx_sps in the slice header
 * the right width, but a slice that takes a long-term picture from the SPS
 * list then names the wrong one.
 */
static void bw_lt_rps(struct h265_bw *bw, const struct aml_h265_hdr_ctrls *c)
{
	const struct v4l2_ctrl_hevc_sps *sps = c->sps;
	int lsb_bits = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
	bool have = c->lt_rps && c->n_lt >= sps->num_long_term_ref_pics_sps;
	int i;

	bw_ue(bw, sps->num_long_term_ref_pics_sps);
	for (i = 0; i < sps->num_long_term_ref_pics_sps; i++) {
		bw_bits(bw, have ? c->lt_rps[i].lt_ref_pic_poc_lsb_sps : 0, lsb_bits);
		bw_bit(bw, have && (c->lt_rps[i].flags &
				    V4L2_HEVC_EXT_SPS_LT_RPS_FLAG_USED_LT));
	}
}

int aml_h265_build_sps(u8 *out, size_t out_size,
		       const struct aml_h265_hdr_ctrls *c)
{
	const struct v4l2_ctrl_hevc_sps *sps = c->sps;
	u64 f = sps->flags;
	struct h265_bw bw;

	bw_start(&bw, out, out_size, H265_NAL_HDR_SPS);
	bw_bits(&bw, sps->video_parameter_set_id, 4);
	bw_bits(&bw, h265_sub_layers_minus1(sps), 3);
	bw_bit(&bw, 1);			/* sps_temporal_id_nesting_flag */
	bw_profile_tier_level(&bw, sps);
	bw_ue(&bw, sps->seq_parameter_set_id);
	bw_ue(&bw, sps->chroma_format_idc);
	if (sps->chroma_format_idc == 3)
		bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE);
	bw_ue(&bw, sps->pic_width_in_luma_samples);
	bw_ue(&bw, sps->pic_height_in_luma_samples);
	/*
	 * No conformance window: the control does not carry it, the driver
	 * works on the coded size and cropping is the client's business.
	 */
	bw_bit(&bw, 0);			/* conformance_window_flag */
	bw_ue(&bw, sps->bit_depth_luma_minus8);
	bw_ue(&bw, sps->bit_depth_chroma_minus8);
	bw_ue(&bw, sps->log2_max_pic_order_cnt_lsb_minus4);
	bw_sub_layer_ordering(&bw, sps);
	bw_ue(&bw, sps->log2_min_luma_coding_block_size_minus3);
	bw_ue(&bw, sps->log2_diff_max_min_luma_coding_block_size);
	bw_ue(&bw, sps->log2_min_luma_transform_block_size_minus2);
	bw_ue(&bw, sps->log2_diff_max_min_luma_transform_block_size);
	bw_ue(&bw, sps->max_transform_hierarchy_depth_inter);
	bw_ue(&bw, sps->max_transform_hierarchy_depth_intra);

	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED);
	if (f & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED) {
		/*
		 * The control holds the lists in effect for the picture,
		 * wherever they came from, so they go here and the PPS sends
		 * none (PPS lists would override these).  Without valid lists
		 * in the control the default ones apply, as in a stream that
		 * sends no lists.
		 */
		bool lists = h265_scaling_valid(c->scaling);

		bw_bit(&bw, lists);	/* sps_scaling_list_data_present_flag */
		if (lists)
			bw_scaling_list_data(&bw, c->scaling);
	}

	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_AMP_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET);
	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_PCM_ENABLED);
	if (f & V4L2_HEVC_SPS_FLAG_PCM_ENABLED) {
		bw_bits(&bw, sps->pcm_sample_bit_depth_luma_minus1, 4);
		bw_bits(&bw, sps->pcm_sample_bit_depth_chroma_minus1, 4);
		bw_ue(&bw, sps->log2_min_pcm_luma_coding_block_size_minus3);
		bw_ue(&bw, sps->log2_diff_max_min_pcm_luma_coding_block_size);
		bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED);
	}

	bw_st_rps_sets(&bw, c);

	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT);
	if (f & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT)
		bw_lt_rps(&bw, c);

	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED);
	bw_bit(&bw, 0);			/* vui_parameters_present_flag */
	bw_bit(&bw, 0);			/* sps_extension_present_flag */

	return bw_finish(&bw);
}

int aml_h265_build_pps(u8 *out, size_t out_size,
		       const struct aml_h265_hdr_ctrls *c)
{
	const struct v4l2_ctrl_hevc_pps *pps = c->pps;
	u64 f = pps->flags;
	struct h265_bw bw;
	int i;

	bw_start(&bw, out, out_size, H265_NAL_HDR_PPS);
	bw_ue(&bw, pps->pic_parameter_set_id);
	bw_ue(&bw, c->sps->seq_parameter_set_id);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT);
	bw_bits(&bw, pps->num_extra_slice_header_bits, 3);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT);
	bw_ue(&bw, pps->num_ref_idx_l0_default_active_minus1);
	bw_ue(&bw, pps->num_ref_idx_l1_default_active_minus1);
	bw_se(&bw, pps->init_qp_minus26);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED);
	if (f & V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED)
		bw_ue(&bw, pps->diff_cu_qp_delta_depth);
	bw_se(&bw, pps->pps_cb_qp_offset);
	bw_se(&bw, pps->pps_cr_qp_offset);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED);
	if (f & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) {
		/* The control core already bounds both counts by the arrays. */
		u8 cols = min_t(u8, pps->num_tile_columns_minus1,
				ARRAY_SIZE(pps->column_width_minus1) - 1);
		u8 rows = min_t(u8, pps->num_tile_rows_minus1,
				ARRAY_SIZE(pps->row_height_minus1) - 1);

		bw_ue(&bw, cols);
		bw_ue(&bw, rows);
		bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING);
		if (!(f & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING)) {
			for (i = 0; i < cols; i++)
				bw_ue(&bw, pps->column_width_minus1[i]);
			for (i = 0; i < rows; i++)
				bw_ue(&bw, pps->row_height_minus1[i]);
		}
		bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED);
	}
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT);
	if (f & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) {
		bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED);
		bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER);
		if (!(f & V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER)) {
			bw_se(&bw, pps->pps_beta_offset_div2);
			bw_se(&bw, pps->pps_tc_offset_div2);
		}
	}
	bw_bit(&bw, 0);			/* pps_scaling_list_data_present_flag */
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT);
	bw_ue(&bw, pps->log2_parallel_merge_level_minus2);
	bw_flag(&bw, f, V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT);
	bw_bit(&bw, 0);			/* pps_extension_present_flag */

	return bw_finish(&bw);
}
