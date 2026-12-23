// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Rebuild H.264 SPS and PPS NAL units from the V4L2 stateless controls.
 *
 * The stateless API hands the decoder slice NALs and puts the parameter sets
 * in controls, so the microcode never sees an SPS or a PPS.  For most streams
 * that is fine - the driver writes the parameters into the microcode's own
 * tables - but for profile_idc >= 100 the microcode answers every buffer with
 * H264_CONFIG_REQUEST, asking for scaling lists it expects to have parsed
 * itself, and never gets as far as a slice header.  Handing it real headers is
 * the way out: it is the mode the microcode was written for.
 *
 * The same shape as av1_build_sequence_obu() in av1.c.
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <media/v4l2-ctrls.h>

#include "h264.h"

struct h264_bw {
	u8 *buf;
	size_t size;
	size_t bit;
	bool overflow;
};

static void bw_bit(struct h264_bw *bw, u32 v)
{
	size_t byte = bw->bit >> 3;
	int shift = 7 - (bw->bit & 7);

	if (byte >= bw->size) {
		bw->overflow = true;
		return;
	}
	if (shift == 7)
		bw->buf[byte] = 0;
	if (v & 1)
		bw->buf[byte] |= 1 << shift;
	bw->bit++;
}

static void bw_bits(struct h264_bw *bw, u32 v, int n)
{
	while (n--)
		bw_bit(bw, v >> n);
}

static void bw_ue(struct h264_bw *bw, u32 v)
{
	int bits = 0;
	u32 t = v + 1;

	while (t >> ++bits)
		;
	bw_bits(bw, 0, bits - 1);
	bw_bits(bw, v + 1, bits);
}

static void bw_se(struct h264_bw *bw, int v)
{
	bw_ue(bw, v > 0 ? (2 * v - 1) : (-2 * v));
}

static void bw_trailing(struct h264_bw *bw)
{
	bw_bit(bw, 1);
	while (bw->bit & 7)
		bw_bit(bw, 0);
}

/*
 * scaling_list(), 7.3.2.1.1.1.  The control carries the matrix already
 * resolved by the fall-back rules, so every list is written out in full as a
 * chain of delta_scale values that reproduces it exactly.
 */
static void bw_scaling_list(struct h264_bw *bw, const u8 *list, int n)
{
	int last = 8, j;

	for (j = 0; j < n; j++) {
		int delta = (int)list[j] - last;

		while (delta > 127)
			delta -= 256;
		while (delta < -128)
			delta += 256;
		bw_se(bw, delta);
		last = list[j];
	}
}

/* Annex B: start code, NAL header, then the RBSP with 0x03 escaping. */
static int emit_nal(u8 *out, size_t out_size, u8 nal_hdr,
		    const u8 *rbsp, size_t rbsp_len)
{
	size_t n = 0, i;
	int zeros = 0;

	if (out_size < rbsp_len + 8)
		return -ENOSPC;

	out[n++] = 0;
	out[n++] = 0;
	out[n++] = 0;
	out[n++] = 1;
	out[n++] = nal_hdr;

	for (i = 0; i < rbsp_len; i++) {
		if (zeros == 2 && rbsp[i] <= 3) {
			if (n + 2 > out_size)
				return -ENOSPC;
			out[n++] = 3;
			zeros = 0;
		}
		if (n + 1 > out_size)
			return -ENOSPC;
		out[n++] = rbsp[i];
		zeros = rbsp[i] ? 0 : zeros + 1;
	}
	return n;
}

int aml_h264_build_sps(u8 *out, size_t out_size,
		       const struct v4l2_ctrl_h264_sps *sps)
{
	u8 rbsp[64];
	struct h264_bw bw = { .buf = rbsp, .size = sizeof(rbsp) };
	int i;

	bw_bits(&bw, sps->profile_idc, 8);
	/* V4L2 keeps constraint_set0_flag in bit 0; the bitstream sends it first. */
	for (i = 0; i < 6; i++)
		bw_bit(&bw, !!(sps->constraint_set_flags & BIT(i)));
	bw_bits(&bw, 0, 2);			/* reserved_zero_2bits */
	bw_bits(&bw, sps->level_idc, 8);
	bw_ue(&bw, sps->seq_parameter_set_id);

	if (sps->profile_idc >= 100) {
		bw_ue(&bw, sps->chroma_format_idc);
		if (sps->chroma_format_idc == 3)
			bw_bit(&bw, !!(sps->flags &
				       V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE));
		bw_ue(&bw, sps->bit_depth_luma_minus8);
		bw_ue(&bw, sps->bit_depth_chroma_minus8);
		bw_bit(&bw, !!(sps->flags &
			       V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS));
		/*
		 * seq_scaling_matrix_present_flag = 0.  The resolved matrix
		 * goes in the PPS instead, which overrides the sequence one,
		 * so one place to write it is enough.
		 */
		bw_bit(&bw, 0);
	}

	bw_ue(&bw, sps->log2_max_frame_num_minus4);
	bw_ue(&bw, sps->pic_order_cnt_type);
	if (sps->pic_order_cnt_type == 0) {
		bw_ue(&bw, sps->log2_max_pic_order_cnt_lsb_minus4);
	} else if (sps->pic_order_cnt_type == 1) {
		bw_bit(&bw, !!(sps->flags &
			       V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO));
		bw_se(&bw, sps->offset_for_non_ref_pic);
		bw_se(&bw, sps->offset_for_top_to_bottom_field);
		bw_ue(&bw, sps->num_ref_frames_in_pic_order_cnt_cycle);
		for (i = 0; i < sps->num_ref_frames_in_pic_order_cnt_cycle; i++)
			bw_se(&bw, sps->offset_for_ref_frame[i]);
	}

	bw_ue(&bw, sps->max_num_ref_frames);
	bw_bit(&bw, !!(sps->flags &
		       V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED));
	bw_ue(&bw, sps->pic_width_in_mbs_minus1);
	bw_ue(&bw, sps->pic_height_in_map_units_minus1);
	bw_bit(&bw, !!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY));
	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
		bw_bit(&bw, !!(sps->flags &
			       V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD));
	bw_bit(&bw, !!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE));
	/*
	 * No cropping and no VUI.  The control carries neither, and both are
	 * the client's business: the driver sizes buffers from the picture
	 * size it was given, not from what the microcode parses here.
	 */
	bw_bit(&bw, 0);			/* frame_cropping_flag */
	bw_bit(&bw, 0);			/* vui_parameters_present_flag */
	bw_trailing(&bw);

	if (bw.overflow)
		return -ENOSPC;
	return emit_nal(out, out_size, 0x67, rbsp, bw.bit >> 3);
}

int aml_h264_build_pps(u8 *out, size_t out_size,
		       const struct v4l2_ctrl_h264_pps *pps,
		       const struct v4l2_ctrl_h264_scaling_matrix *sm,
		       u8 chroma_format_idc)
{
	u8 rbsp[512];
	struct h264_bw bw = { .buf = rbsp, .size = sizeof(rbsp) };
	bool t8x8 = !!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE);
	bool lists = sm && (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT);
	int n8x8, i;

	bw_ue(&bw, pps->pic_parameter_set_id);
	bw_ue(&bw, pps->seq_parameter_set_id);
	bw_bit(&bw, !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE));
	bw_bit(&bw, !!(pps->flags &
		       V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT));
	/*
	 * num_slice_groups_minus1 is forced to 0: slice groups need a slice
	 * group map the stateless API does not carry, and no encoder in use
	 * emits them.
	 */
	bw_ue(&bw, 0);
	bw_ue(&bw, pps->num_ref_idx_l0_default_active_minus1);
	bw_ue(&bw, pps->num_ref_idx_l1_default_active_minus1);
	bw_bit(&bw, !!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED));
	bw_bits(&bw, pps->weighted_bipred_idc, 2);
	bw_se(&bw, pps->pic_init_qp_minus26);
	bw_se(&bw, pps->pic_init_qs_minus26);
	bw_se(&bw, pps->chroma_qp_index_offset);
	bw_bit(&bw, !!(pps->flags &
		       V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT));
	bw_bit(&bw, !!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED));
	bw_bit(&bw, !!(pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT));

	/*
	 * The trailing part only when the stream needs it: an 8x8 transform,
	 * its own scaling matrix or a second chroma QP offset of its own.
	 * Writing it for every stream makes a Baseline or Main PPS carry High
	 * profile fields; the SC2 microcode then raises a config request for
	 * scaling lists and never decodes the picture.
	 */
	if (t8x8 || lists ||
	    pps->second_chroma_qp_index_offset != pps->chroma_qp_index_offset) {
		bw_bit(&bw, t8x8);
		bw_bit(&bw, lists);	/* pic_scaling_matrix_present_flag */
		if (lists) {
			n8x8 = t8x8 ? (chroma_format_idc == 3 ? 6 : 2) : 0;
			for (i = 0; i < 6; i++) {
				bw_bit(&bw, 1);	/* pic_scaling_list_present_flag */
				bw_scaling_list(&bw, sm->scaling_list_4x4[i], 16);
			}
			for (i = 0; i < n8x8; i++) {
				bw_bit(&bw, 1);
				bw_scaling_list(&bw, sm->scaling_list_8x8[i], 64);
			}
		}
		bw_se(&bw, pps->second_chroma_qp_index_offset);
	}
	bw_trailing(&bw);

	if (bw.overflow)
		return -ENOSPC;
	return emit_nal(out, out_size, 0x68, rbsp, bw.bit >> 3);
}
