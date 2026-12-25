// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */

#include <media/v4l2-h264.h>
#include <linux/vmalloc.h>
#include "aml_vdec.h"
#include "aml_vdec_hw.h"
#include "h264.h"

#define INVALID_POC 0xffffffff

/*
 * Every signed field in the SPS and PPS parameter tables is se(v)-coded in the
 * bitstream, and the microcode decodes what the host writes the same way: it
 * applies the se(v) mapping to the value it reads out of the table.  So a
 * signed value has to be written back as its *code number*, not as two's
 * complement.
 *
 * Measured, by writing known bytes and reading PIC_INIT_QP_MINUS26 back out of
 * the microcode's LMEM: 0x00 -> 0, 0x01 -> +1, 0x10 -> -8, 0xf0 -> -120.  That
 * is exactly k -> (k & 1) ? (k + 1) / 2 : -(k / 2).
 *
 * Writing two's complement instead - which is what this driver did, and what
 * mainline's h264 patch does - turned pic_init_qp_minus26 = -16 into -120, so
 * every slice decoded at a quantiser around 100 below the right one.  That is
 * the whole of the "residual scaling is wrong and it tracks QP" defect: a
 * QP-10 stream came out at 5.3 dB and now comes out at 25.9 dB.
 */
static u16 se_code(int v)
{
	return v > 0 ? (2 * v - 1) : (-2 * v);
}

static void write_scaling_lists(void *slot,
				const struct v4l2_ctrl_h264_scaling_matrix *sm,
				int num_8x8)
{
	u8 *b = slot;
	int i, j;

	if (!sm)
		return;
	for (i = 0; i < 6; i++)
		for (j = 0; j < 16; j++)
			*b++ = sm->scaling_list_4x4[i][j];
	for (i = 0; i < num_8x8; i++)
		for (j = 0; j < 64; j++)
			*b++ = sm->scaling_list_8x8[i][j];
}

#define H264_SLICE_HEADER_DONE		0x1
#define H264_SLICE_DATA_DONE		0x2
/*
 * The newer video_ucode packages (v0.3.31, from the 2025 vendor image) ask the
 * host to acknowledge a configuration step before they will decode, and end a
 * frame-based picture with BUFEMPTY rather than PIC_DATA_DONE.
 */
#define H264_CONFIG_REQUEST		0x11
#define H264_DECODE_BUFEMPTY		0x20

#define H264_MAX_COL_BUF			32
#define H264_MAX_CANVAS_POS			26

#define DECODER_TIMEOUT_MS			500

#define COL_BUFFER_MARGIN			2
#define COL_SIZE_FOR_ONE_MB			96

struct vdec_h264_stateless_ctrl_ref {
	const struct v4l2_ctrl_h264_decode_params *decode;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
};

enum aml_h264_slice_type {
	P_SLICE = 0,
	B_SLICE = 1,
	I_SLICE = 2,
	SP_SLICE = 3,
	SI_SLICE = 4,
	MAX_SLICE_TYPES = 5
};

#define I_Slice                               2
#define P_Slice                               5
#define B_Slice                               6
#define P_Slice_0                             0
#define B_Slice_1                             1
#define I_Slice_7                             7

/* Used by firmware */
union param {
	struct {
		unsigned short data[RPM_END - RPM_BEGIN];
	} l;
	struct {
		unsigned short dump[DPB_OFFSET];
		unsigned short dpb_base[FRAME_IN_DPB << 3];

		unsigned short dpb_max_buffer_frame;
		unsigned short actual_dpb_size;

		unsigned short colocated_buf_status;

		unsigned short num_forward_short_term_reference_pic;
		unsigned short num_short_term_reference_pic;
		unsigned short num_reference_pic;

		unsigned short current_dpb_index;
		unsigned short current_decoded_frame_num;
		unsigned short current_reference_frame_num;

		unsigned short l0_size;
		unsigned short l1_size;
		/**
		 * [6:5] : nal_ref_idc
		 * [4:0] : nal_unit_type
		 */
		unsigned short NAL_info_mmco;
		/**
		 * [1:0] : 00 - top field, 01 - bottom field,
		 *         10 - frame, 11 - mbaff frame
		 */
		unsigned short picture_structure_mmco;
		unsigned short frame_num;
		unsigned short pic_order_cnt_lsb;

		unsigned short num_ref_idx_l0_active_minus1;
		unsigned short num_ref_idx_l1_active_minus1;

		unsigned short prev_pic_order_cnt_lsb;
		unsigned short previous_frame_num;

		/* 32 bits variables */
		unsigned short delta_pic_order_cnt_bottom[2];
		unsigned short delta_pic_order_cnt_0[2];
		unsigned short delta_pic_order_cnt_1[2];

		unsigned short prev_pic_order_cnt_msb[2];
		unsigned short prev_frame_num_offset[2];

		unsigned short frame_pic_order_cnt[2];
		unsigned short top_field_pic_order_cnt[2];
		unsigned short bottom_field_pic_order_cnt[2];

		unsigned short colocated_mv_addr_start[2];
		unsigned short colocated_mv_addr_end[2];
		unsigned short colocated_mv_wr_addr[2];
	} dpb;
	struct {
		unsigned short dump[MMCO_OFFSET];

		/* array base address for offset_for_ref_frame */
		unsigned short offset_for_ref_frame_base[128];

		/**
		 * 0 - Index in DPB
		 * 1 - Picture Flag
		 *  [2] : 0 - short term reference,
		 *			1 - long term reference
		 *  [1] : bottom field
		 *  [0] : top field
		 * 2 - Picture Number (short term or long term) low 16 bits
		 * 3 - Picture Number (short term or long term) high 16 bits
		 */
		unsigned short reference_base[128];

		/* command and parameter, until command is 3 */
		unsigned short l0_reorder_cmd[REORDER_CMD_MAX];
		unsigned short l1_reorder_cmd[REORDER_CMD_MAX];

		/* command and parameter, until command is 0 */
		unsigned short mmco_cmd[44];

		unsigned short l0_base[40];
		unsigned short l1_base[40];
	} mmco;
	struct {
		/* from ucode lmem, do not change this struct */
	} p;
};

struct h264_canvas {
	u32 canvas_pos;
	int poc;
};

struct h264_decode_buf_spec {
	struct v4l2_h264_dpb_entry *dpb;
	u32 canvas_pos;
	u32 dpb_index;
	int poc;
	int col_buf_index;
	/* signed: -1 means "no canvas held"; a u8 made that sentinel 255 */
	s16 y_canvas_index;
	s16 u_canvas_index;
	s16 v_canvas_index;
	u8 used;
	u8 long_term_flag;
	dma_addr_t y_dma_addr;
	dma_addr_t c_dma_addr;
};

#define REORDERING_COMMAND_MAX_SIZE	33
struct slice {
	int frame_num;
	/*modification */
	int slice_type;
	int num_ref_idx_l0;
	int num_ref_idx_l1;
	int first_mb_in_slice;
	int ref_pic_list_reordering_flag[2];
	int modification_of_pic_nums_idc[2][REORDERING_COMMAND_MAX_SIZE];
	int abs_diff_pic_num_minus1[2][REORDERING_COMMAND_MAX_SIZE];
	int long_term_pic_idx[2][REORDERING_COMMAND_MAX_SIZE];
	unsigned char dec_ref_pic_marking_buffer_valid;
};

struct aml_h264_ctx {
	struct aml_vdec_ctx *v4l2_ctx;
	u8 init_flag;
	u8 new_pic_flag;
	u8 mc_cpu_loaded;
	u8 param_set;
	u8 colocated_buf_num;
	u8 reg_iqidct_control_init_flag;
	u32 reg_iqidct_control;
	u32 reg_vcop_ctrl_reg;
	u32 reg_rv_ai_mb_count;
	u32 vld_dec_control;
	u32 save_avscratch_f;
	u32 seq_info;
	u32 decode_pic_count;
	union param dpb_param;
	u32 dec_status;
	struct slice mslice;
	struct h264_decode_buf_spec curr_spec;
	struct h264_decode_buf_spec ref_list0[V4L2_H264_NUM_DPB_ENTRIES + 1];
	struct h264_decode_buf_spec ref_list1[V4L2_H264_NUM_DPB_ENTRIES + 1];
	struct h264_decode_buf_spec ref_list0_unreordered[V4L2_H264_NUM_DPB_ENTRIES + 1];
	struct h264_decode_buf_spec ref_list1_unreordered[V4L2_H264_NUM_DPB_ENTRIES + 1];
	u8 list_size[2];
	u32 canvas_pos_map;
	struct h264_canvas ref_canvas[V4L2_H264_NUM_DPB_ENTRIES + 1];
	dma_addr_t lmem_phy_addr;
	void *lmem_addr;
	dma_addr_t mc_cpu_paddr;
	void *mc_cpu_vaddr;
	dma_addr_t cma_alloc_addr;
	void *cma_alloc_vaddr;
	dma_addr_t collated_cma_addr;
	dma_addr_t collated_cma_addr_end;
	void *collated_cma_vaddr;
	dma_addr_t workspace_offset;
	void *workspace_vaddr;
	u32 col_buf_alloc_size;
	u32 one_col_buf_size;
	u32 colocated_buf_map;
	int colocated_buf_poc[H264_MAX_COL_BUF];

	u32 frame_width;
	u32 frame_height;
	u32 mb_width;
	u32 mb_height;
	u32 mb_total;
	u32 max_num_ref_frames;
	u32 av_scratch0;	/* DPB sizes, repeated on a config request */

	struct vdec_h264_stateless_ctrl_ref ctrl_ref;

	/*
	 * Staging buffer for the in-band SPS/PPS path: the OUTPUT buffer is
	 * normally handed to the stream FIFO directly, so prepending anything
	 * needs a buffer of our own.
	 */
	void *stage_vaddr;
	dma_addr_t stage_paddr;
	size_t stage_size;

	/*
	 * The rebuilt SPS and PPS go in band only when the microcode needs
	 * them: send_ps for the job being set up, and what the last job that
	 * completed had, to tell when they change.  Seeing them makes the
	 * microcode stop for a configuration request, so sending them with
	 * every picture costs an interrupt round trip and a copy of the
	 * whole bitstream into the staging buffer per picture.
	 */
	bool send_ps;
	bool ps_valid;
	bool job_ok;
	u32 ps_fw_loads;
	struct v4l2_ctrl_h264_sps last_sps;
	struct v4l2_ctrl_h264_pps last_pps;
	struct v4l2_ctrl_h264_scaling_matrix last_scaling;
};

static inline int get_flag(u32 flag, u32 mask)
{
	return (flag & mask) ? 1 : 0;
}

static inline void write_lmem(unsigned short *base, u32 offset, u32 value)
{
	base[offset] = value;
}

static inline uint32_t spec2canvas(struct h264_decode_buf_spec *buf_spec)
{
	return ((buf_spec->v_canvas_index & 0xff) << 16) |
		((buf_spec->u_canvas_index & 0xff) << 8) |
		((buf_spec->y_canvas_index & 0xff) << 0);
}

static struct h264_decode_buf_spec *find_spec_by_dpb_index(struct aml_h264_ctx
							   *h264_ctx, int index, int list)
{
	int i;
	int size;
	struct h264_decode_buf_spec *ref_list;

	size = h264_ctx->list_size[list];
	if (list == 0)
		ref_list = &h264_ctx->ref_list0[0];
	else
		ref_list = &h264_ctx->ref_list1[0];

	for (i = 0; i < size; i++) {
		if (index == ref_list[i].dpb_index)
			return &ref_list[i];
	}

	return NULL;
}

/*
 * Copy the buffer into the staging area, behind freshly built SPS and PPS
 * NALs when @headers is set.  Returns the new payload size, or a negative
 * error to fall back to feeding the OUTPUT buffer as it stands.
 */
static int h264_stage_with_headers(struct aml_h264_ctx *h264_ctx,
				   struct vb2_buffer *vb, u32 payload_size,
				   bool headers)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	size_t want = ALIGN(payload_size + SZ_4K + VLD_PADDING_SIZE, SZ_64K);
	void *src_v = vb2_plane_vaddr(vb, 0);
	int n = 0, r;

	if (!ctrls->sps || !ctrls->pps || !src_v)
		return -EINVAL;

	if (h264_ctx->stage_vaddr && h264_ctx->stage_size < want) {
		dma_free_coherent(hw->dev, h264_ctx->stage_size,
				  h264_ctx->stage_vaddr, h264_ctx->stage_paddr);
		h264_ctx->stage_vaddr = NULL;
	}
	if (!h264_ctx->stage_vaddr) {
		h264_ctx->stage_vaddr = dma_alloc_coherent(hw->dev, want,
							   &h264_ctx->stage_paddr,
							   GFP_KERNEL);
		if (!h264_ctx->stage_vaddr)
			return -ENOMEM;
		h264_ctx->stage_size = want;
	}

	if (headers) {
		r = aml_h264_build_sps(h264_ctx->stage_vaddr, SZ_2K, ctrls->sps);
		if (r < 0)
			return r;
		n = r;
		r = aml_h264_build_pps(h264_ctx->stage_vaddr + n, SZ_2K,
				       ctrls->pps, ctrls->scaling,
				       ctrls->sps->chroma_format_idc);
		if (r < 0)
			return r;
		n += r;
	}

	if (n + payload_size + VLD_PADDING_SIZE > h264_ctx->stage_size)
		return -ENOSPC;
	memcpy(h264_ctx->stage_vaddr + n, src_v, payload_size);
	memset(h264_ctx->stage_vaddr + n + payload_size, 0, VLD_PADDING_SIZE);

	dev_dbg(hw->dev, "h264: payload %u + %d bytes of SPS/PPS\n",
		payload_size, n);
	return n + payload_size;
}

/*
 * The stream FIFO is filled VLD_PADDING_SIZE past the payload, and that
 * padding has to read as zeros.  Write it into the OUTPUT buffer behind the
 * payload when the buffer has the room, so that the buffer can be handed to
 * the FIFO as it is.  Only for MMAP buffers: those are allocated coherent
 * (the OUTPUT queue offers no cache hints), so nothing needs flushing.
 */
static bool h264_pad_in_place(struct vb2_buffer *vb, u32 payload_size)
{
	void *v;

	if (vb->memory != VB2_MEMORY_MMAP ||
	    payload_size + VLD_PADDING_SIZE + VDEC_FIFO_ALIGN >
	    vb2_plane_size(vb, 0))
		return false;
	v = vb2_plane_vaddr(vb, 0);
	if (!v)
		return false;
	memset(v + payload_size, 0, VLD_PADDING_SIZE);
	return true;
}

static int h264_prepare_input(struct aml_vdec_ctx *ctx)
{
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);
	struct aml_h264_ctx *h264_ctx = ctx->codec_priv;
	struct vb2_v4l2_buffer *src;
	struct vb2_buffer *vb;
	dma_addr_t src_dma;
	u32 payload_size;
	int dummy, n;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	if (!src) {
		dev_info(hw->dev, "no input buffer available!\n");
		return -1;
	}
	vb = &src->vb2_buf;
	payload_size = vb2_get_plane_payload(vb, 0);
	src_dma = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (h264_ctx->send_ps || !h264_pad_in_place(vb, payload_size)) {
		n = h264_stage_with_headers(h264_ctx, vb, payload_size,
					    h264_ctx->send_ps);
		if (n > 0) {
			src_dma = h264_ctx->stage_paddr;
			payload_size = n;
		}
	}

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_CONTROL, 0);
	/* reset VLD fifo for all vdec */
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0,
		     (1 << 5) | (1 << 4) | (1 << 3));
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);
	regmap_write(hw->map[DOS_BUS], POWER_CTL_VLD, 1 << 4);

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_START_PTR, src_dma);
	/*
	 * The end pointer bounds the FIFO itself, not this frame: the write
	 * pointer below is payload_size + VLD_PADDING_SIZE past the start, so
	 * ending the FIFO at the payload leaves WP outside it and the ucode
	 * waits forever for data (decoder timeout, pc stuck around 0x796).
	 */
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_END_PTR,
		     src_dma == h264_ctx->stage_paddr ?
		     (src_dma + h264_ctx->stage_size - VDEC_FIFO_ALIGN) :
		     (src_dma + vb2_plane_size(vb, 0) - VDEC_FIFO_ALIGN));
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_CURR_PTR,
		     round_down(src_dma, VDEC_FIFO_ALIGN));

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_CONTROL, 1);
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_CONTROL, 0);
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_BUF_CNTL, 2);

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_RP,
		     round_down(src_dma, VDEC_FIFO_ALIGN));
	dummy = payload_size + VLD_PADDING_SIZE;
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_WP,
		     round_down((src_dma + dummy), VDEC_FIFO_ALIGN));

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_BUF_CNTL, 3);
	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_BUF_CNTL, 2);

	regmap_write(hw->map[DOS_BUS], VLD_MEM_VIFIFO_CONTROL,
		     (0x11 << 16) | (1 << 10) | (7 << 3));

	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_1, 0x0);
	regmap_write(hw->map[DOS_BUS], H264_DECODE_INFO, (1 << 13));
	regmap_write(hw->map[DOS_BUS], H264_DECODE_SIZE, payload_size);
	regmap_write(hw->map[DOS_BUS], VIFF_BIT_CNT, payload_size * 8);

	return 0;
}

static void config_sps_params(struct aml_h264_ctx *h264_ctx,
			      unsigned short *sps_base,
			      const struct v4l2_ctrl_h264_sps *sps)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);
	u32 cfg_tmp = 0;
	u32 frame_size;
	u32 offset = 0;
	unsigned short data_tmp[0x100];
	int i, ii;

	/*
	 * Both of these were wrong and the microcode read the difference.
	 *
	 * data_tmp is copied out in full - all 0x100 entries - but only the
	 * first dozen or so are ever assigned, so every parameter past the
	 * ones below was whatever the stack happened to hold.  And the
	 * memset() cleared 0x100 *bytes* of a buffer that is 0x100 *entries*
	 * wide, so it did not even cover the half of it that is written.
	 */
	memset(data_tmp, 0, sizeof(data_tmp));
	memset(sps_base, 0, 0x100 * sizeof(*sps_base));

	h264_ctx->frame_width = (sps->pic_width_in_mbs_minus1 + 1) << 4;
	h264_ctx->frame_height = (sps->pic_height_in_map_units_minus1 + 1) << 4;

	data_tmp[offset] = PARAM_BASE_VAL;
	offset += 2;

	data_tmp[offset++] = GET_SPS_PROFILE_IDC(sps->profile_idc);

	data_tmp[offset++] = GET_SPS_SEQ_PARAM_SET_ID(sps->seq_parameter_set_id) |
	    GET_SPS_LEVEL_IDC(sps->level_idc);

	if (sps->profile_idc >= 100) {
		data_tmp[offset++] = GET_SPS_CHROMA_FORMAT_IDC(sps->chroma_format_idc);

		data_tmp[offset++] = ((sps->chroma_format_idc ^ 1) << 1);
	}

	data_tmp[offset++] = GET_SPS_LOG2_MAX_FRAME_NUM(sps->log2_max_frame_num_minus4);
	data_tmp[offset++] = GET_SPS_PIC_ORDER_TYPE(sps->pic_order_cnt_type);

	if (sps->pic_order_cnt_type == 0) {
		data_tmp[offset++] =
			GET_SPS_PIC_ORDER_CNT_LSB(sps->log2_max_pic_order_cnt_lsb_minus4);
	} else if (sps->pic_order_cnt_type == 1) {
		data_tmp[offset++] =
			get_flag(sps->flags,
				 V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO);
		data_tmp[offset++] =
			GET_SPS_OFFSET_FOR_NONREF_PIC_LOW(sps->offset_for_non_ref_pic);
		data_tmp[offset++] =
			GET_SPS_OFFSET_FOR_NONREF_PIC_HIGH(sps->offset_for_non_ref_pic);
		data_tmp[offset++] =
			GET_SPS_OFFSET_FOR_TOP_BOT_FIELD_LOW(sps->offset_for_top_to_bottom_field);
		data_tmp[offset++] =
			GET_SPS_OFFSET_FOR_TOP_BOT_FIELD_HIGH(sps->offset_for_top_to_bottom_field);
		/*
		 * offset_for_non_ref_pic and offset_for_top_to_bottom_field
		 * are se(v) in the bitstream too, but they are written here as
		 * a 32-bit value split over two entries, so whether the
		 * microcode se(v)-decodes them is untested - pic_order_cnt_type
		 * 1 is rare and no stream to hand uses it.
		 */
		data_tmp[offset++] = sps->num_ref_frames_in_pic_order_cnt_cycle;
	}

	data_tmp[offset++] = GET_SPS_NUM_REF_FRAMES(sps->max_num_ref_frames) |
	    GET_SPS_GAPS_ALLOWED_FLAG(get_flag(sps->flags,
					       V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED));

	data_tmp[offset++] = GET_SPS_PIC_WIDTH_IN_MBS(sps->pic_width_in_mbs_minus1);

	data_tmp[offset++] = GET_SPS_PIC_HEIGHT_IN_MBS(sps->pic_height_in_map_units_minus1);
	data_tmp[offset++] =
		GET_SPS_DIRECT_8X8_FLAGS
				(get_flag(sps->flags,
					  V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)) |
	    GET_SPS_MB_ADAPTIVE_FRAME_FIELD_FLAGS
				(get_flag(sps->flags,
					  V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD)) |
	    GET_SPS_FRAME_MBS_ONLY_FLAGS(get_flag(sps->flags,
						  V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY));

	for (i = 0; i < 0x100; i += 4) {
		for (ii = 0; ii < 4; ii++)
			sps_base[i + 3 - ii] = data_tmp[i + ii];
	}
	write_scaling_lists((u8 *)sps_base + 0x100,
			    h264_ctx->ctrl_ref.scaling,
				    sps->chroma_format_idc == 3 ? 6 : 2);

	frame_size = (sps->pic_width_in_mbs_minus1 + 1) * (sps->pic_height_in_map_units_minus1 + 1);
	cfg_tmp = (get_flag(sps->flags, V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) << 31) |
				(sps->max_num_ref_frames << 24) | (frame_size << 8) |
				(sps->pic_width_in_mbs_minus1 + 1);
	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_1, cfg_tmp);
	h264_ctx->seq_info = cfg_tmp;

	cfg_tmp = 0;
	cfg_tmp = (get_flag(sps->flags, V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) << 15) |
				(sps->chroma_format_idc);
	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_2, cfg_tmp);

	cfg_tmp = 0;
	cfg_tmp = (sps->max_num_ref_frames << 8) | (sps->level_idc);
	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_B, cfg_tmp);

	cfg_tmp = ((sps->level_idc & 0xff) << 7) |
	    (get_flag(sps->flags, V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) << 2);
	regmap_write(hw->map[DOS_BUS], NAL_SEARCH_CTL,
		     read_dos_reg(hw, NAL_SEARCH_CTL) | cfg_tmp);

	h264_ctx->mb_width = (sps->pic_width_in_mbs_minus1 + 4) & 0xfffffffc;
	h264_ctx->mb_height = (sps->pic_height_in_map_units_minus1 + 4) & 0xfffffffc;
	h264_ctx->mb_total = h264_ctx->mb_width * h264_ctx->mb_height;
	h264_ctx->max_num_ref_frames = sps->max_num_ref_frames;
}

static void config_pps_params(struct aml_h264_ctx *h264_ctx,
			      unsigned short *pps_base,
			      const struct v4l2_ctrl_h264_pps *pps)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);
	u32 offset = 0;
	unsigned short data_tmp[0x100];
	u32 max_reference_size = V4L2_H264_NUM_DPB_ENTRIES;
	u32 max_list_size;
	int i, ii;

	/* Same two bugs as config_sps_params(); see the comment there. */
	memset(data_tmp, 0, sizeof(data_tmp));
	memset(pps_base, 0, 0x100 * sizeof(*pps_base));

	data_tmp[offset++] = PARAM_BASE_VAL;

	data_tmp[offset++] =
		GET_PPS_PIC_PARAM_SET_ID(pps->pic_parameter_set_id) |
	    GET_PPS_SEQ_PARAM_SET_ID(pps->seq_parameter_set_id) |
	    GET_PPS_ENTROPY_CODING_MODE_FLAG
			(get_flag(pps->flags,
				  V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)) |
	    GET_PPS_PIC_ORDER_PRESENT_FLAG
			(get_flag(pps->flags,
				  V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT));

	data_tmp[offset++] =
		GET_PPS_WEIGHTED_BIPRED_IDC(pps->weighted_bipred_idc) |
		GET_PPS_WEIGHTED_PRED_FLAG(get_flag(pps->flags,
						    V4L2_H264_PPS_FLAG_WEIGHTED_PRED)) |
		GET_PPS_NUM_IDX_REF_L1_MINUS1(pps->num_ref_idx_l1_default_active_minus1) |
		GET_PPS_NUM_IDX_REF_L0_MINUS1(pps->num_ref_idx_l0_default_active_minus1);

	data_tmp[offset++] =
		GET_PPS_INIT_QS_MINUS26(se_code(pps->pic_init_qs_minus26)) |
		GET_PPS_INIT_QP_MINUS26(se_code(pps->pic_init_qp_minus26));

	data_tmp[offset] =
	    GET_PPS_CHROMA_QP_INDEX_OFFSET(se_code(pps->chroma_qp_index_offset)) |
	    GET_PPS_DEBLOCK_FILTER_CTRL_PRESENT_FLAG
				(get_flag(pps->flags,
					  V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)) |
	    GET_PPS_CONSTRAIN_INTRA_PRED_FLAG
				(get_flag(pps->flags,
					  V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)) |
	    GET_PPS_REDUNDANT_PIC_CNT_PRESENT_FLAG
	    (get_flag(pps->flags,
		      V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT));
	/*
	 * Bit 11 is "the PPS carries its trailing part" - transform_8x8_mode,
	 * pic_scaling_matrix_present and second_chroma_qp_index_offset.  Only
	 * set it when the stream really has one, or the microcode reads
	 * entries this table has no business supplying.
	 */
	if (get_flag(pps->flags, V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE |
	     V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT))
		data_tmp[offset] |= (1 << 11);
	offset++;

	{
		bool t8x8 = get_flag(pps->flags,
				     V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE);
		bool lists = get_flag(pps->flags,
				      V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT);

		data_tmp[offset++] = GET_PPS_SCALING_MATRIX_PRESENT_FLAG(lists) |
				     GET_PPS_TRANSFORM_8X8_FLAG(t8x8);
	}

	data_tmp[offset++] =
		GET_PPS_GET_SECOND_CHROMA_QP_OFFSET(se_code(pps->second_chroma_qp_index_offset));

	max_list_size = (pps->num_ref_idx_l1_default_active_minus1 + 1) +
	    (pps->num_ref_idx_l0_default_active_minus1 + 1);

	h264_ctx->max_num_ref_frames = max_list_size > h264_ctx->max_num_ref_frames ?
						max_list_size : h264_ctx->max_num_ref_frames;

	h264_ctx->av_scratch0 = ((h264_ctx->max_num_ref_frames + 1) << 24) |
				(max_reference_size << 16) | (max_reference_size << 8);
	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_0, h264_ctx->av_scratch0);

	for (i = 0; i < 0x100; i += 4) {
		for (ii = 0; ii < 4; ii++)
			pps_base[i + 3 - ii] = data_tmp[i + ii];
	}
	write_scaling_lists((u8 *)pps_base + 0x100,
			    h264_ctx->ctrl_ref.scaling, 2);
}

static void h264_config_params(struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	unsigned short *p_sps_base, *p_pps_base;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	const struct v4l2_ctrl_h264_sps *sps = ctrls->sps;
	const struct v4l2_ctrl_h264_pps *pps = ctrls->pps;

	p_sps_base = (unsigned short *)(h264_ctx->workspace_vaddr +
		MEM_SPS_BASE + sps->seq_parameter_set_id * 0x400);
	p_pps_base = (unsigned short *)(h264_ctx->workspace_vaddr +
		MEM_PPS_BASE + pps->pic_parameter_set_id * 0x200);

	dev_dbg(&ctx->dev->plat_dev->dev, "%s sps id %d, pps id %d\n",
		__func__, sps->seq_parameter_set_id, pps->pic_parameter_set_id);

	config_sps_params(h264_ctx, p_sps_base, sps);
	config_pps_params(h264_ctx, p_pps_base, pps);
}

static void init_buf_spec_canvas(struct h264_decode_buf_spec *buf_spec)
{
	buf_spec->y_canvas_index = -1;
	buf_spec->u_canvas_index = -1;
	buf_spec->v_canvas_index = -1;
}

static void config_decode_canvas(struct aml_vdec_hw *hw,
				 struct h264_decode_buf_spec *buf_spec,
				 u32 mb_width, u32 mb_height)
{
	int canvas_alloc_result = 0;
	int blkmode = 0x0;
	u8 y_index, u_index;

	/* already configured for this frame - do not leak another pair */
	if (buf_spec->y_canvas_index >= 0 && buf_spec->u_canvas_index >= 0)
		return;

	canvas_alloc_result = meson_canvas_alloc(hw->canvas, &y_index);
	if (canvas_alloc_result) {
		dev_err(hw->dev, "no canvas for y plane\n");
		return;
	}
	canvas_alloc_result = meson_canvas_alloc(hw->canvas, &u_index);
	if (canvas_alloc_result) {
		dev_err(hw->dev, "no canvas for uv plane\n");
		meson_canvas_free(hw->canvas, y_index);
		return;
	}
	buf_spec->y_canvas_index = y_index;
	buf_spec->u_canvas_index = u_index;
	buf_spec->v_canvas_index = u_index;

	{
		/* config y canvas */
		meson_canvas_config(hw->canvas,
				    buf_spec->y_canvas_index, buf_spec->y_dma_addr,
				    mb_width << 4, mb_height << 4,
				    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);
		regmap_write(hw->map[DOS_BUS], VDEC_ASSIST_CANVAS_BLK32,
			     (1 << 11) | /* canvas_blk32_wr */
			     (blkmode << 10) |	/* canvas_blk32 */
			     (1 << 8) |	/* canvas_index_wr */
			     (buf_spec->y_canvas_index << 0)	/* canvas index */
		    );

		/* config uv canvas */
		meson_canvas_config(hw->canvas,
				    buf_spec->u_canvas_index, buf_spec->c_dma_addr,
				    mb_width << 4, mb_height << 3,
				    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);
		regmap_write(hw->map[DOS_BUS], VDEC_ASSIST_CANVAS_BLK32,
			     (1 << 11) | /* canvas_blk32_wr */
			     (blkmode << 10) |	/* canvas_blk32 */
			     (1 << 8) |	/* canvas_index_wr */
			     (buf_spec->u_canvas_index << 0)	/* canvas index */
		    );

		regmap_write(hw->map[DOS_BUS], ANC0_CANVAS_ADDR + (buf_spec->canvas_pos << 2),
			     spec2canvas(buf_spec));
	}
}

static int allocate_colocate_buf(struct aml_h264_ctx *h264_ctx, int poc)
{
	int i;
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;

	for (i = 0; i < h264_ctx->colocated_buf_num; i++) {
		if (((h264_ctx->colocated_buf_map >> i) & 0x1) == 0) {
			h264_ctx->colocated_buf_map |= (1 << i);
			break;
		}
	}

	if (i == h264_ctx->colocated_buf_num)
		return -1;

	h264_ctx->colocated_buf_poc[i] = poc;
	dev_dbg(&ctx->dev->plat_dev->dev, "%s colocated_buf_index %d poc %d\n",
		__func__, i, h264_ctx->colocated_buf_poc[i]);

	return i;
}

static void release_colocate_buf(struct aml_h264_ctx *h264_ctx, int index)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;

	if (index >= 0) {
		if (index >= h264_ctx->colocated_buf_num) {
			dev_dbg
			    (&ctx->dev->plat_dev->dev,
				 "%s error, index %d is bigger than buf count %d\n",
			     __func__, index, h264_ctx->max_num_ref_frames);
		} else {
			if (h264_ctx->colocated_buf_poc[index] != INVALID_POC &&
			    ((h264_ctx->colocated_buf_map >> index) & 0x1) == 0x1) {
				h264_ctx->colocated_buf_map &= (~(1 << index));
				dev_dbg
				    (&ctx->dev->plat_dev->dev,
				     "%s colocated_buf_index %d released poc %d\n",
				     __func__, index,
				     h264_ctx->colocated_buf_poc[index]);
			}
			h264_ctx->colocated_buf_poc[index] = INVALID_POC;
		}
	}
}

static int get_col_buf_index_by_poc(struct aml_h264_ctx *h264_ctx, int poc)
{
	int idx;

	for (idx = 0; idx < h264_ctx->colocated_buf_num; idx++) {
		if (h264_ctx->colocated_buf_poc[idx] == poc)
			break;
	}

	if (idx == h264_ctx->colocated_buf_num)
		idx = -1;

	return idx;
}

static int alloc_colocate_cma(struct aml_h264_ctx *h264_ctx,
			      struct aml_vdec_ctx *ctx)
{
	u32 one_col_buf_size = h264_ctx->mb_total * COL_SIZE_FOR_ONE_MB;
	int alloc_size = 0;
	int i;
	struct aml_vdec_hw *hw;

	hw = vdec_get_hw(ctx->dev);
	if (!hw)
		return -1;

	/*
	 * The buffers keep the size of the first picture they were made for.
	 * A larger picture - a new sequence, which starts with an IDR picture
	 * and so leaves no colocated data worth keeping - needs larger ones,
	 * or the hardware writes its motion vectors past their end.
	 */
	if (h264_ctx->collated_cma_vaddr) {
		if (one_col_buf_size <= h264_ctx->one_col_buf_size)
			return 0;
		dma_free_coherent(hw->dev, h264_ctx->col_buf_alloc_size,
				  h264_ctx->collated_cma_vaddr,
				  h264_ctx->collated_cma_addr);
		h264_ctx->collated_cma_vaddr = NULL;
		h264_ctx->col_buf_alloc_size = 0;
	}

	h264_ctx->one_col_buf_size = one_col_buf_size;
	alloc_size = PAGE_ALIGN(h264_ctx->one_col_buf_size *
			(h264_ctx->max_num_ref_frames + COL_BUFFER_MARGIN));
	h264_ctx->collated_cma_vaddr = dma_alloc_coherent(hw->dev, alloc_size,
							  &h264_ctx->collated_cma_addr, GFP_KERNEL);
	if (!h264_ctx->collated_cma_vaddr)
		return -ENOMEM;

	dev_dbg
	    (&ctx->dev->plat_dev->dev,
	    "collated_cma_addr = %pad, one_col_buf_size = %x alloc_size = %x\n",
	     &h264_ctx->collated_cma_addr, h264_ctx->one_col_buf_size,
	     alloc_size);
	h264_ctx->collated_cma_addr_end =
	    h264_ctx->collated_cma_addr + alloc_size;
	memset(h264_ctx->collated_cma_vaddr, 0, alloc_size);
	h264_ctx->col_buf_alloc_size = alloc_size;
	h264_ctx->colocated_buf_map = 0;
	h264_ctx->colocated_buf_num = h264_ctx->max_num_ref_frames + COL_BUFFER_MARGIN;

	for (i = 0; i < H264_MAX_COL_BUF; i++)
		h264_ctx->colocated_buf_poc[i] = INVALID_POC;

	return 0;
}

static void config_p_reflist(struct aml_h264_ctx *h264_ctx,
			     struct v4l2_h264_reference *v4l2_p0_reflist,
			     u32 list_size)
{
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	struct v4l2_ctrl_h264_decode_params *decode =
	    (struct v4l2_ctrl_h264_decode_params *)ctrls->decode;
	struct v4l2_h264_dpb_entry *dpb = decode->dpb;
	u8 index;
	int i;

	for (i = 0; i < list_size; i++) {
		index = v4l2_p0_reflist[i].index;
		h264_ctx->ref_list0[i].used = 1;
		h264_ctx->ref_list0[i].dpb = &dpb[index];
		h264_ctx->ref_list0[i].poc = dpb[index].top_field_order_cnt;
		h264_ctx->ref_list0[i].long_term_flag =
		    dpb[index].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM ? true : false;
		h264_ctx->ref_list0[i].dpb_index = index;
	}
	h264_ctx->list_size[0] = list_size;
}

static void config_b_reflist(struct aml_h264_ctx *h264_ctx,
			     struct v4l2_h264_reference *v4l2_b0_reflist,
			     struct v4l2_h264_reference *v4l2_b1_reflist,
			     u32 list_size)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	struct v4l2_ctrl_h264_decode_params *decode =
	    (struct v4l2_ctrl_h264_decode_params *)ctrls->decode;
	struct v4l2_h264_dpb_entry *dpb = decode->dpb;
	u8 index;
	int i, j;

	h264_ctx->list_size[0] = list_size;
	for (i = 0; i < list_size; i++) {
		index = v4l2_b0_reflist[i].index;
		h264_ctx->ref_list0[i].used = 1;
		h264_ctx->ref_list0[i].dpb = &dpb[index];
		h264_ctx->ref_list0[i].poc = dpb[index].top_field_order_cnt;
		h264_ctx->ref_list0[i].long_term_flag =
		    dpb[index].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM ? true : false;
		h264_ctx->ref_list0[i].col_buf_index =
		    get_col_buf_index_by_poc(h264_ctx, dpb[index].top_field_order_cnt);
		h264_ctx->ref_list0[i].dpb_index = index;
	}

	h264_ctx->list_size[1] = list_size;
	for (j = 0; j < list_size; j++) {
		index = v4l2_b1_reflist[j].index;
		h264_ctx->ref_list1[j].used = 1;
		h264_ctx->ref_list1[j].dpb = &dpb[index];
		h264_ctx->ref_list1[j].poc = dpb[index].top_field_order_cnt;
		h264_ctx->ref_list1[j].long_term_flag =
		    dpb[index].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM ? true : false;
		h264_ctx->ref_list1[j].col_buf_index =
			get_col_buf_index_by_poc(h264_ctx, dpb[index].top_field_order_cnt);
		h264_ctx->ref_list1[j].dpb_index = index;
	}

	if ((h264_ctx->list_size[1] + h264_ctx->list_size[0]) < list_size)
		dev_info(&ctx->dev->plat_dev->dev, "ref list incorrect list0 %d list0 %d list_size%d\n",
			 h264_ctx->list_size[0], h264_ctx->list_size[1], list_size);
}

static int poc_is_in_dpb(int poc, const struct v4l2_h264_dpb_entry *dpb)
{
	int i;
	int ret = 0;

	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		if (poc == dpb[i].top_field_order_cnt) {
			ret = 1;
			break;
		}
	}

	return ret;
}

static int get_ref_list_size(struct aml_h264_ctx *h264_ctx, int cur_list)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	unsigned short override_flag = h264_ctx->dpb_param.l.data[REF_IDC_OVERRIDE_FLAG];
	int num_ref_idx_lx_active_minus1;

	/*
	 * The microcode parses the slice header, so its count already accounts
	 * for num_ref_idx_active_override_flag and is the one to use.  Reading
	 * the PPS default unless REF_IDC_OVERRIDE_FLAG happened to be set left
	 * the list an entry short on every slice that overrides - x264's
	 * weightp=2 with more than one reference does exactly that, and the
	 * last reordering command was then dropped.
	 */
	if (cur_list == 0) {
		num_ref_idx_lx_active_minus1 =
			h264_ctx->dpb_param.dpb.num_ref_idx_l0_active_minus1;
		if (!override_flag && !num_ref_idx_lx_active_minus1)
			num_ref_idx_lx_active_minus1 =
				h264_ctx->ctrl_ref.pps->num_ref_idx_l0_default_active_minus1;
	} else {
		num_ref_idx_lx_active_minus1 =
			h264_ctx->dpb_param.dpb.num_ref_idx_l1_active_minus1;
		if (!override_flag && !num_ref_idx_lx_active_minus1)
			num_ref_idx_lx_active_minus1 =
				h264_ctx->ctrl_ref.pps->num_ref_idx_l1_default_active_minus1;
	}
	dev_dbg(&ctx->dev->plat_dev->dev, "%s get list %d size %d\n",
		__func__, cur_list, num_ref_idx_lx_active_minus1 + 1);

	return num_ref_idx_lx_active_minus1 + 1;
}

static int get_refidx_by_picnum(struct aml_h264_ctx *h264_ctx, int pic_num,
				int curr_list)
{
	int i;
	struct h264_decode_buf_spec *ref_list;

	if (curr_list == 0)
		ref_list = &h264_ctx->ref_list0[0];
	else
		ref_list = &h264_ctx->ref_list1[0];

	for (i = 0; ref_list[i].dpb; i++) {
		if (pic_num == ref_list[i].dpb->pic_num)
			return i;
	}

	return -1;
}

static struct h264_decode_buf_spec *get_st_refpic_by_num(struct aml_h264_ctx *h264_ctx,
							 int pic_num, int curr_list)
{
	int i;
	struct h264_decode_buf_spec *ref_list;

	if (curr_list == 0)
		ref_list = &h264_ctx->ref_list0_unreordered[0];
	else
		ref_list = &h264_ctx->ref_list1_unreordered[0];

	for (i = 0; ref_list[i].dpb; i++) {
		if (pic_num == ref_list[i].dpb->pic_num && ref_list[i].long_term_flag == 0)
			return &ref_list[i];
	}

	return NULL;
}

static struct h264_decode_buf_spec *get_lt_refpic_by_num(struct aml_h264_ctx *h264_ctx,
							 int pic_num, int curr_list)
{
	int i;
	struct h264_decode_buf_spec *ref_list;

	if (curr_list == 0)
		ref_list = &h264_ctx->ref_list0_unreordered[0];
	else
		ref_list = &h264_ctx->ref_list1_unreordered[0];

	for (i = 0; ref_list[i].dpb; i++) {
		if (pic_num == ref_list[i].dpb->pic_num && ref_list[i].long_term_flag == 1)
			return &ref_list[i];
	}

	return NULL;
}

static void reorder_short_term(struct slice *curr_slice, int cur_list,
			       int pic_num_lx, int *ref_idx_lx)
{
	struct aml_h264_ctx *h264_ctx =
	    container_of(curr_slice, struct aml_h264_ctx, mslice);
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	int c_idx, n_idx;
	int num_ref_idx_lx_active;
	struct h264_decode_buf_spec *pic_lx = NULL;
	struct h264_decode_buf_spec *ref_list_reordered;

	if (cur_list == 0)
		ref_list_reordered = &h264_ctx->ref_list0[0];
	else
		ref_list_reordered = &h264_ctx->ref_list1[0];

	num_ref_idx_lx_active = get_ref_list_size(h264_ctx, cur_list);

	/* find short-term ref frame with pic_num is pic_num_lx */
	pic_lx = get_st_refpic_by_num(h264_ctx, pic_num_lx, cur_list);
	if (!pic_lx) {
		dev_dbg(&ctx->dev->plat_dev->dev, "cannot find st pic_lx for %d\n", pic_num_lx);
		return;
	}

	/*
	 * There used to be a "the picture is already at this index, nothing to
	 * do" short cut here.  It is not equivalent: 8.2.4.3.1 always inserts
	 * and then drops the *later* copy, which is what lets one picture
	 * appear twice in a list - and that is exactly what x264's weightp=2
	 * does with more than one reference frame.  Taking the short cut left
	 * the list one entry short and every P frame after the third drifted.
	 */
	if (*ref_idx_lx == get_refidx_by_picnum(h264_ctx, pic_num_lx, cur_list)) {
		dev_dbg(&ctx->dev->plat_dev->dev, "no need to move pic lx %d\n", *ref_idx_lx);
		*ref_idx_lx = *ref_idx_lx + 1;
		return;
	}

	for (c_idx = num_ref_idx_lx_active; c_idx > *ref_idx_lx; c_idx--)
		memcpy(&ref_list_reordered[c_idx], &ref_list_reordered[c_idx - 1],
		       sizeof(struct h264_decode_buf_spec));

	memcpy(&ref_list_reordered[*ref_idx_lx], pic_lx, sizeof(struct h264_decode_buf_spec));
	dev_dbg(&ctx->dev->plat_dev->dev, "%s : RefPicListX[%d ] = pic %p pic_num(%d)\n", __func__,
		*ref_idx_lx, pic_lx, ref_list_reordered[*ref_idx_lx].dpb->pic_num);
	*ref_idx_lx = *ref_idx_lx + 1;

	n_idx = *ref_idx_lx;
	for (c_idx = *ref_idx_lx; c_idx <= num_ref_idx_lx_active; c_idx++) {
		if (ref_list_reordered[c_idx].long_term_flag || !ref_list_reordered[c_idx].dpb ||
		    ref_list_reordered[c_idx].dpb->pic_num != pic_num_lx)
			memcpy(&ref_list_reordered[n_idx++], &ref_list_reordered[c_idx],
			       sizeof(struct h264_decode_buf_spec));
	}

	h264_ctx->list_size[cur_list] = num_ref_idx_lx_active;
}

static void reorder_long_term(struct slice *curr_slice, int cur_list,
			      int lt_pic_num, int *ref_idx_lx)
{
	struct aml_h264_ctx *h264_ctx =
	    container_of(curr_slice, struct aml_h264_ctx, mslice);
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	int num_ref_idx_lx_active;
	int c_idx, n_idx;
	struct h264_decode_buf_spec *ref_list;
	struct h264_decode_buf_spec *pic_lt = NULL;

	if (cur_list == 0)
		ref_list = &h264_ctx->ref_list0[0];
	else
		ref_list = &h264_ctx->ref_list1[0];

	num_ref_idx_lx_active = get_ref_list_size(h264_ctx, cur_list);

	/* find long-term ref frame with pic_num is lt_pic_num */
	pic_lt = get_lt_refpic_by_num(h264_ctx, lt_pic_num, cur_list);
	if (!pic_lt) {
		dev_dbg(&ctx->dev->plat_dev->dev, "cannot find lt pic_lx for %d\n", lt_pic_num);
		return;
	}

	if (*ref_idx_lx == get_refidx_by_picnum(h264_ctx, lt_pic_num, cur_list)) {
		dev_dbg(&ctx->dev->plat_dev->dev, "no need to move pic lx %d\n", *ref_idx_lx);
		*ref_idx_lx = *ref_idx_lx + 1;
		return;
	}

	for (c_idx = num_ref_idx_lx_active; c_idx > *ref_idx_lx; c_idx--)
		memcpy(&ref_list[c_idx], &ref_list[c_idx - 1], sizeof(struct h264_decode_buf_spec));

	memcpy(&ref_list[*ref_idx_lx], pic_lt, sizeof(struct h264_decode_buf_spec));
	dev_dbg(&ctx->dev->plat_dev->dev, "%s : RefPicListX[%d ] = pic %p pic_num(%d)\n", __func__,
		*ref_idx_lx, pic_lt, ref_list[*ref_idx_lx].dpb->pic_num);
	*ref_idx_lx = *ref_idx_lx + 1;

	n_idx = *ref_idx_lx;
	/* Pointer dpb is NULL means this is a dummy frame store */
	for (c_idx = *ref_idx_lx; c_idx <= num_ref_idx_lx_active; c_idx++) {
		if (!ref_list[c_idx].long_term_flag || !ref_list[c_idx].dpb ||
		    ref_list[c_idx].dpb->pic_num != lt_pic_num)
			memcpy(&ref_list[n_idx++], &ref_list[c_idx],
			       sizeof(struct h264_decode_buf_spec));
	}

	h264_ctx->list_size[cur_list] = num_ref_idx_lx_active;
}

static void get_modification_cmd(unsigned short *reorder_cmd,
				 struct slice *curr_slice, int list)
{
	int i, j, val;

	val = curr_slice->ref_pic_list_reordering_flag[list];
	if (val) {
		i = 0;
		j = 0;
		do {
			curr_slice->modification_of_pic_nums_idc[list][i] =
			    reorder_cmd[j++];
			if (j >= REORDER_CMD_MAX) {
				curr_slice->modification_of_pic_nums_idc[list][i] = 0;
				break;
			}

			val = curr_slice->modification_of_pic_nums_idc[list][i];
			if (val == 0 || val == 1)
				curr_slice->abs_diff_pic_num_minus1[list][i] = reorder_cmd[j++];
			else if (val == 2)
				curr_slice->long_term_pic_idx[list][i] = reorder_cmd[j++];

			i++;

			if (i >= REORDERING_COMMAND_MAX_SIZE) {
				curr_slice->ref_pic_list_reordering_flag[list] = 0;
				break;
			};
			if (j > REORDER_CMD_MAX) {
				curr_slice->ref_pic_list_reordering_flag[list] = 0;
				break;
			};
		} while (val != 3);
	}
}

static void reorder_pics(struct aml_h264_ctx *h264_ctx,
			 struct slice *curr_slice, int cur_list)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	int *modification_of_pic_nums_idc =
		curr_slice->modification_of_pic_nums_idc[cur_list];
	int *abs_diff_pic_num_minus1 =
		curr_slice->abs_diff_pic_num_minus1[cur_list];
	int *long_term_pic_idx = curr_slice->long_term_pic_idx[cur_list];
	int pic_num_lx_nowarp, pic_num_lx_pred, pic_num_lx;
	int curr_pic_num = curr_slice->frame_num;
	int max_pic_num =
	    1 << (4 + h264_ctx->ctrl_ref.sps->log2_max_frame_num_minus4);
	int ref_idx_lx = 0;
	int nowarp_tmp = 0;
	int i;

	pic_num_lx_pred = curr_pic_num;
	for (i = 0; i < REORDERING_COMMAND_MAX_SIZE && modification_of_pic_nums_idc[i] != 3; i++) {
		/*
		 * The microcode's command buffer is not always terminated with
		 * a 3, and the zeros after the real commands parse as more
		 * "insert the picture one below the last" commands.  A stream
		 * can only reorder as many entries as the list has, so stop
		 * there rather than trusting the terminator.
		 */
		if (ref_idx_lx >= get_ref_list_size(h264_ctx, cur_list))
			break;

		if (modification_of_pic_nums_idc[i] > 3) {
			dev_info(&ctx->dev->plat_dev->dev, "error, Invalid modification_of_pic_nums_idc command\n");
			break;
		}

		if (modification_of_pic_nums_idc[i] < 2) {
			if (modification_of_pic_nums_idc[i] == 0) {
				nowarp_tmp = pic_num_lx_pred - (abs_diff_pic_num_minus1[i] + 1);
				pic_num_lx_nowarp = nowarp_tmp + (nowarp_tmp < 0 ? max_pic_num : 0);
			} else if (modification_of_pic_nums_idc[i] == 1) {
				nowarp_tmp = pic_num_lx_pred + (abs_diff_pic_num_minus1[i] + 1);
				pic_num_lx_nowarp = nowarp_tmp -
					(nowarp_tmp > max_pic_num ? max_pic_num : 0);
			}
			pic_num_lx_pred = pic_num_lx_nowarp;
			if (pic_num_lx_nowarp > curr_pic_num)
				pic_num_lx = pic_num_lx_nowarp - max_pic_num;
			else
				pic_num_lx = pic_num_lx_nowarp;

			reorder_short_term(curr_slice, cur_list, pic_num_lx, &ref_idx_lx);
		} else {
			reorder_long_term(curr_slice, cur_list, long_term_pic_idx[i], &ref_idx_lx);
		}
	}
}

static void dump_ref_list(struct aml_h264_ctx *h264_ctx, int list,
			  const char *when)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct h264_decode_buf_spec *l = list ? h264_ctx->ref_list1 :
					       h264_ctx->ref_list0;
	char buf[128];
	int i, n = 0;

	for (i = 0; i < 16 && l[i].dpb; i++)
		n += scnprintf(buf + n, sizeof(buf) - n, "%d(lt%d) ",
			       l[i].dpb->pic_num, l[i].long_term_flag);
	buf[n] = 0;
	dev_dbg(&ctx->dev->plat_dev->dev,
		"h264 reflist%d %s size %d frame_num %d: %s\n",
		 list, when, h264_ctx->list_size[list],
		 h264_ctx->mslice.frame_num, buf);
}

static void copy_ref_list(struct aml_h264_ctx *h264_ctx, int curr_list)
{
	if (curr_list == 0)
		memcpy(h264_ctx->ref_list0_unreordered, h264_ctx->ref_list0,
		       sizeof(h264_ctx->ref_list0));
	else
		/* This copied ref_list0, so list 1 reordering never had its
		 * own unreordered list to search.
		 */
		memcpy(h264_ctx->ref_list1_unreordered, h264_ctx->ref_list1,
		       sizeof(h264_ctx->ref_list1));
}

static void h264_reorder_reflists(struct aml_h264_ctx *h264_ctx)
{
	unsigned short *reorder_cmd;
	struct slice *curr_slice = &h264_ctx->mslice;

	if (curr_slice->slice_type != I_SLICE && curr_slice->slice_type != SI_SLICE) {
		reorder_cmd = &h264_ctx->dpb_param.mmco.l0_reorder_cmd[0];
		/* 3:parsed by ucode, means no reorder needed */
		if (reorder_cmd[0] != 3)
			curr_slice->ref_pic_list_reordering_flag[0] = 1;
		else
			curr_slice->ref_pic_list_reordering_flag[0] = 0;

		get_modification_cmd(reorder_cmd, curr_slice, 0);
	}

	if (curr_slice->slice_type == B_SLICE) {
		reorder_cmd = &h264_ctx->dpb_param.mmco.l1_reorder_cmd[0];
		/* 3:parsed by ucode, means no reorder needed */
		if (reorder_cmd[0] != 3)
			curr_slice->ref_pic_list_reordering_flag[1] = 1;
		else
			curr_slice->ref_pic_list_reordering_flag[1] = 0;

		get_modification_cmd(reorder_cmd, curr_slice, 1);
	}

	if (curr_slice->slice_type != I_SLICE &&
	    curr_slice->slice_type != SI_SLICE &&
	    curr_slice->ref_pic_list_reordering_flag[0] != 0) {
		dump_ref_list(h264_ctx, 0, "before");
		copy_ref_list(h264_ctx, 0);
		reorder_pics(h264_ctx, curr_slice, 0);
		dump_ref_list(h264_ctx, 0, "after ");
	}

	if (curr_slice->slice_type == B_SLICE &&
	    curr_slice->ref_pic_list_reordering_flag[1] != 0) {
		copy_ref_list(h264_ctx, 1);
		reorder_pics(h264_ctx, curr_slice, 1);
	}
}

static void h264_config_ref_lists(struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	struct v4l2_ctrl_h264_decode_params *decode =
	    (struct v4l2_ctrl_h264_decode_params *)ctrls->decode;
	struct v4l2_ctrl_h264_sps *sps =
	    (struct v4l2_ctrl_h264_sps *)ctrls->sps;
	const struct v4l2_h264_dpb_entry *dpb = decode->dpb;
	struct v4l2_h264_reflist_builder builder;
	struct v4l2_h264_reference v4l2_p0_reflist[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reference v4l2_b0_reflist[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reference v4l2_b1_reflist[V4L2_H264_REF_LIST_LEN];
	struct slice *curr_slice = &h264_ctx->mslice;

	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s raw_slice_type %d mapped %d decode->flags 0x%x nal_ref_idc %d\n",
		__func__, h264_ctx->dpb_param.l.data[SLICE_TYPE],
		curr_slice->slice_type, decode->flags, decode->nal_ref_idc);
	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s qp: ctrl pic_init_qp_minus26 %d packed 0x%04x ucode rpm 0x%04x chroma_off %d\n",
		__func__, ctrls->pps->pic_init_qp_minus26,
		GET_PPS_INIT_QP_MINUS26(ctrls->pps->pic_init_qp_minus26),
		h264_ctx->dpb_param.l.data[PIC_INIT_QP_MINUS26],
		ctrls->pps->chroma_qp_index_offset);

	if (decode->flags == V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC)
		return;

	v4l2_h264_init_reflist_builder(&builder, decode, sps, dpb);
	dev_dbg(&ctx->dev->plat_dev->dev, "%s num_valid = %d", __func__,
		builder.num_valid);

	if (curr_slice->slice_type == P_SLICE &&
	    (decode->flags & V4L2_H264_DECODE_PARAM_FLAG_PFRAME)) {
		v4l2_h264_build_p_ref_list(&builder, v4l2_p0_reflist);
		config_p_reflist(h264_ctx, v4l2_p0_reflist, builder.num_valid);
	} else if (curr_slice->slice_type == B_SLICE &&
		  (decode->flags & V4L2_H264_DECODE_PARAM_FLAG_BFRAME)) {
		v4l2_h264_build_b_ref_lists(&builder, v4l2_b0_reflist, v4l2_b1_reflist);
		config_b_reflist(h264_ctx, v4l2_b0_reflist, v4l2_b1_reflist,
				 builder.num_valid);
	}
}

static int allocate_canvas_pos(struct aml_h264_ctx *h264_ctx, int poc)
{
	int i;
	int ret = -1;
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;

	for (i = 0; i < (V4L2_H264_NUM_DPB_ENTRIES + 1); i++) {
		if (((h264_ctx->canvas_pos_map >> i) & 0x1) == 0) {
			h264_ctx->canvas_pos_map |= (1 << i);
			h264_ctx->ref_canvas[i].poc = poc;
			h264_ctx->ref_canvas[i].canvas_pos = i;
			ret = i;

			dev_dbg(&ctx->dev->plat_dev->dev,
				"%s i %d pos_poc %d\n", __func__, i,
				h264_ctx->ref_canvas[i].poc);
			break;
		}
	}

	return ret;
}

static void release_canvas_pos(struct aml_h264_ctx *h264_ctx, int index)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;

	if (index >= 0) {
		if (index > V4L2_H264_NUM_DPB_ENTRIES) {
			dev_dbg(&ctx->dev->plat_dev->dev,
				"%s error, index %d is bigger than buf count %d\n",
				__func__, index, h264_ctx->max_num_ref_frames);
		} else {
			if (h264_ctx->ref_canvas[index].poc != INVALID_POC &&
			    ((h264_ctx->canvas_pos_map >> index) & 0x1) ==
			    0x1) {
				h264_ctx->canvas_pos_map &= (~(1 << index));
				dev_dbg(&ctx->dev->plat_dev->dev,
					"%s canvas_pos index %d released poc %d, canvas_pos_map 0x%x\n",
					__func__, index, h264_ctx->ref_canvas[index].poc,
					h264_ctx->canvas_pos_map);
				h264_ctx->ref_canvas[index].poc = INVALID_POC;
				h264_ctx->ref_canvas[index].canvas_pos = -1;
			}
		}
	}
}

static int get_canvas_pos_by_poc(struct aml_h264_ctx *h264_ctx, int poc)
{
	int i;
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	int ret_pos = -1;

	for (i = 0; i < (V4L2_H264_NUM_DPB_ENTRIES + 1); i++) {
		if (h264_ctx->ref_canvas[i].poc == poc) {
			ret_pos = h264_ctx->ref_canvas[i].canvas_pos;
			dev_dbg(&ctx->dev->plat_dev->dev, "%s canvas_pos %d\n",
				__func__, ret_pos);
			return ret_pos;
		}
	}

	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s error, no find canvas pos %d, poc %d\n", __func__, ret_pos, poc);

	return ret_pos;
}

static void clear_unused_col_buf(struct aml_h264_ctx *h264_ctx,
				 struct v4l2_ctrl_h264_decode_params *decode)
{
	int i, col_poc;

	/* flush all col buffers when IDR */
	if (decode->flags == V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) {
		/*
		 * Only the buffers that exist.  Sweeping all 32 slots made
		 * release_colocate_buf() complain once per unused index on
		 * every IDR - 56 dev_err lines for a 44-frame clip.
		 */
		for (i = 0; i < h264_ctx->colocated_buf_num; i++)
			release_colocate_buf(h264_ctx, i);
		for (i = 0; i < (V4L2_H264_NUM_DPB_ENTRIES + 1); i++)
			release_canvas_pos(h264_ctx, i);
		return;
	}

	for (i = 0; i < h264_ctx->colocated_buf_num; i++) {
		col_poc = h264_ctx->colocated_buf_poc[i];
		if (col_poc != INVALID_POC &&
		    (poc_is_in_dpb(col_poc, decode->dpb) != 1))
			release_colocate_buf(h264_ctx, i);
	}

	for (i = 0; i < (V4L2_H264_NUM_DPB_ENTRIES + 1); i++) {
		col_poc = h264_ctx->ref_canvas[i].poc;
		if (col_poc != INVALID_POC &&
		    (poc_is_in_dpb(col_poc, decode->dpb) != 1))
			release_canvas_pos(h264_ctx, i);
	}
}

static void h264_config_decode_spec(struct aml_vdec_hw *hw, struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)hw->curr_ctx;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	struct v4l2_ctrl_h264_decode_params *decode =
	    (struct v4l2_ctrl_h264_decode_params *)ctrls->decode;
	struct h264_decode_buf_spec *buf_spec_l0, *buf_spec_l1;
	struct vb2_buffer *vb;
	struct vb2_v4l2_buffer *vb2_v4l2;
	struct vb2_queue *vq;
	int i;

	clear_unused_col_buf(h264_ctx, decode);

	vb2_v4l2 = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	vb = &vb2_v4l2->vb2_buf;

	h264_ctx->curr_spec.y_dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (ctx->pic_info.plane_num > 1)
		h264_ctx->curr_spec.c_dma_addr =
		    vb2_dma_contig_plane_dma_addr(vb, 1);
	else
		h264_ctx->curr_spec.c_dma_addr =
		    h264_ctx->curr_spec.y_dma_addr + ctx->pic_info.fb_size[0];
	h264_ctx->curr_spec.canvas_pos =
	    allocate_canvas_pos(h264_ctx, decode->top_field_order_cnt);
	if (h264_ctx->curr_spec.canvas_pos < 0)
		dev_err(&ctx->dev->plat_dev->dev, "curr_spec.canvas error\n");

	if (decode->nal_ref_idc)
		h264_ctx->curr_spec.col_buf_index =
		    allocate_colocate_buf(h264_ctx,
					  decode->top_field_order_cnt);
	else
		h264_ctx->curr_spec.col_buf_index = -1;
	h264_ctx->curr_spec.poc = decode->top_field_order_cnt;

	h264_config_ref_lists(ctx);

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		struct v4l2_h264_dpb_entry *dpb = &decode->dpb[i];

		/*
		 * Skip, do not stop.  The DPB is a flat array and nothing in
		 * the uAPI says the active entries come first - GStreamer
		 * happens to pack them that way, libva-v4l2 does not, and
		 * breaking on the first inactive slot then finds no references
		 * at all and decodes every P frame against nothing.
		 */
		if (!(dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		buf_spec_l0 = find_spec_by_dpb_index(h264_ctx, i, 0);
		if (buf_spec_l0) {
			buf_spec_l0->canvas_pos =
			    get_canvas_pos_by_poc(h264_ctx,
						  dpb->top_field_order_cnt);
			if (buf_spec_l0->canvas_pos < 0) {
				dev_err(&ctx->dev->plat_dev->dev,
					"l0 canvas_pos %d error\n",
					buf_spec_l0->canvas_pos);
				continue;
			}
			vb = vb2_find_buffer(vq, dpb->reference_ts);
			if (!vb) {
				dev_err(&ctx->dev->plat_dev->dev,
					"ref pic for ts %llu lost\n", dpb->reference_ts);
				continue;
			}

			buf_spec_l0->y_dma_addr =
				vb2_dma_contig_plane_dma_addr(vb, 0);
			if (ctx->pic_info.plane_num > 1)
				buf_spec_l0->c_dma_addr =
				    vb2_dma_contig_plane_dma_addr(vb, 1);
			else
				buf_spec_l0->c_dma_addr =
				    buf_spec_l0->y_dma_addr +
				    ctx->pic_info.fb_size[0];
			dev_dbg(&ctx->dev->plat_dev->dev,
				"config canvas for poc %d canvas %d y_dma_addr %pad c_dma_addr %pad\n",
				buf_spec_l0->dpb->top_field_order_cnt,
				buf_spec_l0->canvas_pos,
				&buf_spec_l0->y_dma_addr,
				&buf_spec_l0->c_dma_addr);
		}

		buf_spec_l1 = find_spec_by_dpb_index(h264_ctx, i, 1);
		if (!buf_spec_l0 && buf_spec_l1) {
			buf_spec_l1->canvas_pos =
			    get_canvas_pos_by_poc(h264_ctx,
						  dpb->top_field_order_cnt);
			if (buf_spec_l1->canvas_pos < 0) {
				dev_err(&ctx->dev->plat_dev->dev,
					"l1 canvas_pos %d error\n",
					buf_spec_l1->canvas_pos);
				continue;
			}
			vb = vb2_find_buffer(vq, dpb->reference_ts);
			if (!vb) {
				dev_err(&ctx->dev->plat_dev->dev,
					"ref pic for ts %llu lost\n", dpb->reference_ts);
				continue;
			}

			buf_spec_l1->y_dma_addr =
			    vb2_dma_contig_plane_dma_addr(vb, 0);
			if (ctx->pic_info.plane_num > 1)
				buf_spec_l1->c_dma_addr =
				    vb2_dma_contig_plane_dma_addr(vb, 1);
			else
				buf_spec_l1->c_dma_addr =
				    buf_spec_l1->y_dma_addr +
				    ctx->pic_info.fb_size[0];
			dev_dbg(&ctx->dev->plat_dev->dev,
				"config canvas for poc %d canvas %d y_dma_addr %pad c_dma_addr %pad\n",
				buf_spec_l1->dpb->top_field_order_cnt,
				buf_spec_l1->canvas_pos,
				&buf_spec_l1->y_dma_addr,
				&buf_spec_l1->c_dma_addr);
		} else if (buf_spec_l0 && buf_spec_l1) {
			memcpy(buf_spec_l1, buf_spec_l0,
			       sizeof(struct h264_decode_buf_spec));
			dev_dbg(&ctx->dev->plat_dev->dev,
				"config canvas for poc %d canvas %d y_dma_addr %pad c_dma_addr %pad\n",
				buf_spec_l1->dpb->top_field_order_cnt,
				buf_spec_l1->canvas_pos,
				&buf_spec_l1->y_dma_addr,
				&buf_spec_l1->c_dma_addr);
		}
	}
}

static int get_poc_by_canvas_pos(struct aml_h264_ctx *h264_ctx, int canvas_pos)
{
	int i;

	for (i = 0; i < (V4L2_H264_NUM_DPB_ENTRIES + 1); i++) {
		if (h264_ctx->ref_canvas[i].canvas_pos == canvas_pos)
			return h264_ctx->ref_canvas[i].poc;
	}
	return -1;
}

static struct v4l2_h264_dpb_entry *get_dpb_by_poc(struct v4l2_ctrl_h264_decode_params *decode,
						  int poc)
{
	int i;

	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		if (decode->dpb[i].top_field_order_cnt == poc)
			return &decode->dpb[i];
	}
	return NULL;
}

static int h264_config_decode_buf(struct aml_vdec_hw *hw,
				  struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)hw->curr_ctx;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;
	struct v4l2_ctrl_h264_decode_params *decode =
	    (struct v4l2_ctrl_h264_decode_params *)ctrls->decode;
	unsigned int canvas_adr;
	unsigned int ref_cfg;
	unsigned int ref_cfg_once = 0;
	struct slice *curr_slice = &h264_ctx->mslice;
	unsigned int type_cfg = 0x3;	/* 0x3: frame type */
	unsigned int colocate_adr_offset = 0;
	unsigned int colocate_wr_adr;
	unsigned int info0;
	unsigned int info1;
	unsigned int info2;
	int i, j;
	int h264_buffer_info_data_write_count = 0;
	u8 canvas_pos;
	u8 use_mode_8x8_flag;
	u32 reg_val;

	regmap_write(hw->map[DOS_BUS], H264_CURRENT_POC_IDX_RESET, 0);
	regmap_write(hw->map[DOS_BUS], H264_CURRENT_POC, decode->top_field_order_cnt);
	regmap_write(hw->map[DOS_BUS], H264_CURRENT_POC, decode->top_field_order_cnt);
	regmap_write(hw->map[DOS_BUS], H264_CURRENT_POC, decode->bottom_field_order_cnt);
	regmap_write(hw->map[DOS_BUS], CURR_CANVAS_CTRL, h264_ctx->curr_spec.canvas_pos << 24);
	regmap_read(hw->map[DOS_BUS], CURR_CANVAS_CTRL, &canvas_adr);
	canvas_adr &= 0xffffff;
	dev_dbg(hw->dev, "canvas_pos = %d canvas_adr 0x%x\n",
		h264_ctx->curr_spec.canvas_pos, canvas_adr);

	regmap_write(hw->map[DOS_BUS], REC_CANVAS_ADDR, canvas_adr);
	regmap_write(hw->map[DOS_BUS], DBKR_CANVAS_ADDR, canvas_adr);
	regmap_write(hw->map[DOS_BUS], DBKW_CANVAS_ADDR, canvas_adr);

	regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_INDEX, 16);

	for (j = 0; j < (V4L2_H264_NUM_DPB_ENTRIES + 1); j++) {
		int poc;
		struct v4l2_h264_dpb_entry *dpb = NULL;

		info0 = 0;
		info1 = 0;
		info2 = 0;

		poc = get_poc_by_canvas_pos(h264_ctx, j);
		if (poc == decode->top_field_order_cnt) {
			info0 = 0xf480 | 0xf;
			info1 = decode->top_field_order_cnt;
			info2 = decode->bottom_field_order_cnt;
			if (decode->bottom_field_order_cnt <
			    decode->top_field_order_cnt)
				info0 |= 0x100;
		} else {
			dpb = get_dpb_by_poc(decode, poc);
			if (dpb && (dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE)) {
				info0 = 0xf480;
				if (dpb->bottom_field_order_cnt <
				    dpb->top_field_order_cnt)
					info0 |= 0x100;
				info1 = dpb->top_field_order_cnt;
				info2 = dpb->bottom_field_order_cnt;
				if (dpb->flags &
				    V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
					info0 |= ((1 << 5) | (1 << 4));
			}
		}

		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, info0);
		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, info1);
		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, info2);
	}

	regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_INDEX, 0);
	/* when frame width <= 256, Disable DDR_BYTE64_CACHE */
	if (ctx->pic_info.coded_width <= 256) {
		regmap_update_bits(hw->map[DOS_BUS], IQIDCT_CONTROL, (1 << 16), (1 << 16));
		regmap_write(hw->map[DOS_BUS], DCAC_DDR_BYTE64_CTL,
			     (read_dos_reg(hw, DCAC_DDR_BYTE64_CTL) & (~0xf)) | 0xa);
	} else {
		regmap_update_bits(hw->map[DOS_BUS], IQIDCT_CONTROL, (1 << 16), 0);
		regmap_write(hw->map[DOS_BUS], DCAC_DDR_BYTE64_CTL,
			     (read_dos_reg(hw, DCAC_DDR_BYTE64_CTL) & (~0xf)));
	}

	ref_cfg = 0;
	j = 0;

	for (i = 0; i < h264_ctx->list_size[0]; i++) {
		canvas_pos = h264_ctx->ref_list0[i].canvas_pos;
		/* bit 0:3 canvas_pos bit 5:6 frame struct cfg */
		ref_cfg_once = (canvas_pos & 0x1f) | (type_cfg << 5);
		ref_cfg <<= 8;
		ref_cfg |= ref_cfg_once;
		j++;

		if (j == 4) {
			regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA,
				     ref_cfg);
			dev_dbg(hw->dev, "H264_BUFFER_INFO_DATA: %x\n",
				ref_cfg);
			h264_buffer_info_data_write_count++;
			j = 0;
		}
	}

	if (j != 0) {
		while (j != 4) {
			ref_cfg <<= 8;
			ref_cfg |= ref_cfg_once;
			j++;
		}
		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, ref_cfg);
		dev_dbg(hw->dev, "H264_BUFFER_INFO_DATA: %x\n", ref_cfg);
		h264_buffer_info_data_write_count++;
	}
	ref_cfg = (ref_cfg_once << 24) | (ref_cfg_once << 16) |
	    (ref_cfg_once << 8) | ref_cfg_once;
	for (j = h264_buffer_info_data_write_count; j < 8; j++) {
		dev_dbg(hw->dev, "H264_BUFFER_INFO_DATA: %x\n", ref_cfg);
		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, ref_cfg);
	}

	regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_INDEX, 8);
	j = 0;
	ref_cfg = 0;

	for (i = 0; i < h264_ctx->list_size[1]; i++) {
		canvas_pos = h264_ctx->ref_list1[i].canvas_pos;
		ref_cfg_once = (canvas_pos & 0x1f) | (type_cfg << 5);
		ref_cfg <<= 8;
		ref_cfg |= ref_cfg_once;
		j++;

		if (j == 4) {
			regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, ref_cfg);
			dev_dbg(hw->dev, "H264_BUFFER_INFO_DATA: %x\n", ref_cfg);
			j = 0;
		}
	}

	if (j != 0) {
		while (j != 4) {
			ref_cfg <<= 8;
			ref_cfg |= ref_cfg_once;
			j++;
		}
		dev_dbg(hw->dev, "H264_BUFFER_INFO_DATA: %x\n", ref_cfg);
		regmap_write(hw->map[DOS_BUS], H264_BUFFER_INFO_DATA, ref_cfg);
	}

	if (get_flag(ctrls->sps->flags, V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) &&
	    get_flag(ctrls->sps->flags, V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE))
		use_mode_8x8_flag = 1;
	else
		use_mode_8x8_flag = 0;

	/* the colocated write of the previous picture has to be finished */
	if (read_poll_timeout(read_dos_reg, reg_val, !(reg_val & 0x800),
			      10, 20000, true, hw, H264_CO_MB_RW_CTL))
		dev_warn_ratelimited(hw->dev,
				     "h264: colocated write still busy (%x)\n",
				     reg_val);

	/* col buf for curr frame */
	colocate_adr_offset = COL_SIZE_FOR_ONE_MB;
	if (use_mode_8x8_flag)
		colocate_adr_offset >>= 2;
	colocate_adr_offset *= curr_slice->first_mb_in_slice;

	if (h264_ctx->curr_spec.col_buf_index >= 0 &&
	    h264_ctx->curr_spec.col_buf_index < h264_ctx->colocated_buf_num) {
		colocate_wr_adr = h264_ctx->collated_cma_addr +
		    ((h264_ctx->one_col_buf_size *
		      h264_ctx->curr_spec.col_buf_index) >> (use_mode_8x8_flag ? 2 : 0));
		if (colocate_adr_offset > h264_ctx->one_col_buf_size ||
		    colocate_wr_adr + h264_ctx->one_col_buf_size >
		    h264_ctx->collated_cma_addr_end) {
			dev_err(hw->dev,
				"Error, colocate buf is not enough, index is %d\n",
				h264_ctx->curr_spec.col_buf_index);
			return -1;
		}
		regmap_write(hw->map[DOS_BUS], H264_CO_MB_WR_ADDR,
			     (colocate_wr_adr + colocate_adr_offset));
		dev_dbg(hw->dev, "col buffer addr = 0x%x col_buf_index %d\n",
			(colocate_wr_adr + colocate_adr_offset),
			h264_ctx->curr_spec.col_buf_index);
	} else {
		regmap_write(hw->map[DOS_BUS], H264_CO_MB_WR_ADDR, 0xffffffff);
		dev_dbg(hw->dev, "col buffer addr = 0xffffffff\n");
	}

	if (h264_ctx->list_size[1] > 0) {
		struct h264_decode_buf_spec *colocate_pic =
		    &h264_ctx->ref_list1[0];
		struct h264_decode_buf_spec *curr_pic = &h264_ctx->curr_spec;
		int l10_structure = 2;	/* for pic struct == FRAME, default to 2 */
		int cur_colocate_ref_type;
		unsigned int colocate_rd_adr;
		unsigned int colocate_rd_adr_offset = 0;
		unsigned int val;

		cur_colocate_ref_type =
		    (abs(curr_pic->poc - colocate_pic->dpb->top_field_order_cnt) <
		     abs(curr_pic->poc - colocate_pic->dpb->bottom_field_order_cnt)) ? 0 : 1;
		colocate_rd_adr_offset = COL_SIZE_FOR_ONE_MB;
		if (use_mode_8x8_flag)
			colocate_rd_adr_offset >>= 2;

		colocate_rd_adr_offset *= curr_slice->first_mb_in_slice;
		if (colocate_pic->col_buf_index >= 0 &&
		    colocate_pic->col_buf_index < h264_ctx->colocated_buf_num) {
			colocate_rd_adr = h264_ctx->collated_cma_addr +
			    ((h264_ctx->one_col_buf_size *
			      colocate_pic->col_buf_index) >> (use_mode_8x8_flag
							       ? 2 : 0));
			if (colocate_rd_adr + h264_ctx->one_col_buf_size >
			    h264_ctx->collated_cma_addr_end) {
				dev_err(hw->dev,
					"Error, colocate rd buf is not enough, index is %d\n",
					colocate_pic->col_buf_index);
				return -1;
			}
			val  = ((colocate_rd_adr_offset + colocate_rd_adr) >> 3) |
				(cur_colocate_ref_type << 29) |
				(l10_structure << 30);
			regmap_write(hw->map[DOS_BUS], H264_CO_MB_RD_ADDR, val);
		} else {
			dev_err
			    (hw->dev,
			     "Error, reference pic has no colocated buf poc %d\n",
			     curr_pic->poc);
			return -1;
		}
	}

	return 0;
}

static void get_canvas_index(struct aml_vdec_hw *hw, struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)hw->curr_ctx;
	int i;
	struct h264_decode_buf_spec *buf;

	config_decode_canvas(hw, &h264_ctx->curr_spec,
			     h264_ctx->mb_width, h264_ctx->mb_height);
	if (h264_ctx->list_size[0] > 0) {
		for (i = 0; i < h264_ctx->list_size[0]; i++) {
			buf = &h264_ctx->ref_list0[i];
			config_decode_canvas(hw, buf, h264_ctx->mb_width,
					     h264_ctx->mb_height);
		}
	}

	if (h264_ctx->list_size[1] > 0) {
		for (i = 0; i < h264_ctx->list_size[1]; i++) {
			buf = &h264_ctx->ref_list1[i];
			config_decode_canvas(hw, buf, h264_ctx->mb_width,
					     h264_ctx->mb_height);
		}
	}
}

static void release_canvas_index(struct aml_vdec_hw *hw,
				 struct h264_decode_buf_spec *buf)
{
	if (buf->y_canvas_index >= 0) {
		dev_dbg(hw->dev, "free y_canvas %d\n", buf->y_canvas_index);
		meson_canvas_free(hw->canvas, buf->y_canvas_index);
		buf->y_canvas_index = -1;
	}

	if (buf->u_canvas_index >= 0) {
		dev_dbg(hw->dev, "free uv_canvas_index %d\n",
			buf->u_canvas_index);
		meson_canvas_free(hw->canvas, buf->u_canvas_index);
		buf->u_canvas_index = -1;
		buf->v_canvas_index = -1;
	}
}

static void h264_release_decode_spec(struct aml_vdec_hw *hw, struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)hw->curr_ctx;
	int i;
	struct h264_decode_buf_spec *buf;

	release_canvas_index(hw, &h264_ctx->curr_spec);

	if (h264_ctx->list_size[0] > 0) {
		for (i = 0; i < h264_ctx->list_size[0]; i++) {
			buf = &h264_ctx->ref_list0[i];
			if (buf->used) {
				buf->dpb = NULL;
				release_canvas_index(hw, buf);
				buf->used = 0;
			}
		}
		h264_ctx->list_size[0] = 0;
	}

	if (h264_ctx->list_size[1] > 0) {
		for (i = 0; i < h264_ctx->list_size[1]; i++) {
			buf = &h264_ctx->ref_list1[i];
			if (buf->used) {
				buf->dpb = NULL;
				release_canvas_index(hw, buf);
				buf->used = 0;
			}
		}
		h264_ctx->list_size[1] = 0;
	}
}

static void save_reg_status(struct aml_h264_ctx *h264_ctx)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);

	regmap_read(hw->map[DOS_BUS], IQIDCT_CONTROL, &h264_ctx->reg_iqidct_control);
	h264_ctx->reg_iqidct_control_init_flag = 1;
	regmap_read(hw->map[DOS_BUS], VCOP_CTRL_REG, &h264_ctx->reg_vcop_ctrl_reg);
	regmap_read(hw->map[DOS_BUS], RV_AI_MB_COUNT, &h264_ctx->reg_rv_ai_mb_count);
	regmap_read(hw->map[DOS_BUS], VLD_DECODE_CONTROL, &h264_ctx->vld_dec_control);
}

static void h264_get_slice_params(struct aml_h264_ctx *h264_ctx)
{
	struct slice *curr_slice = &h264_ctx->mslice;

	memset(curr_slice, 0, sizeof(struct slice));
	/* parsed by ucode */
	switch (h264_ctx->dpb_param.l.data[SLICE_TYPE]) {
	case I_Slice:
		curr_slice->slice_type = I_SLICE;
		break;
	case P_Slice:
		curr_slice->slice_type = P_SLICE;
		break;
	case B_Slice:
		curr_slice->slice_type = B_SLICE;
		break;
	default:
		curr_slice->slice_type = MAX_SLICE_TYPES;
		break;
	}

	curr_slice->first_mb_in_slice =
	    h264_ctx->dpb_param.l.data[FIRST_MB_IN_SLICE];
	curr_slice->num_ref_idx_l0 =
	    h264_ctx->dpb_param.dpb.num_ref_idx_l0_active_minus1 + 1;
	curr_slice->num_ref_idx_l1 =
	    h264_ctx->dpb_param.dpb.num_ref_idx_l1_active_minus1 + 1;
	curr_slice->frame_num = h264_ctx->ctrl_ref.decode->frame_num;
}

/*
 * Take the parameters the microcode dumped from its local memory: 0x400
 * halfwords, in 64-bit groups with the halfwords in reverse order.  The dump
 * buffer is cacheable, so the reads are cached loads and not a thousand
 * uncached ones; it goes back to the device for the next dump afterwards.
 */
static void h264_read_lmem(struct aml_vdec_hw *hw, struct aml_h264_ctx *h264_ctx)
{
	const unsigned short *p = h264_ctx->lmem_addr;
	int i, ii;

	dma_sync_single_for_cpu(hw->dev, h264_ctx->lmem_phy_addr,
				LMEM_DUMP_SIZE, DMA_FROM_DEVICE);
	for (i = 0; i < 0x400; i += 4)
		for (ii = 0; ii < 4; ii++)
			h264_ctx->dpb_param.l.data[i + ii] = p[i + 3 - ii];
	dma_sync_single_for_device(hw->dev, h264_ctx->lmem_phy_addr,
				   LMEM_DUMP_SIZE, DMA_FROM_DEVICE);
}

static irqreturn_t h264_isr(int irq, void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;

	regmap_write(dev->dec_hw->map[DOS_BUS], VDEC_ASSIST_MBOX1_CLR_REG, 1);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t h264_threaded_isr_func(int irq, void *priv)
{
	u32 dec_status;
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;
	/*
	 * The context whose job is on the hardware, not whichever was opened
	 * last: dev->dec_ctx follows every open() of any codec, so with a
	 * second client around it points at a context with no job at all.
	 */
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)dev->dec_hw->curr_ctx;
	struct aml_vdec_ctx *ctx;
	struct aml_vdec_hw *hw = dev->dec_hw;

	if (!h264_ctx)
		return IRQ_HANDLED;
	ctx = h264_ctx->v4l2_ctx;

	regmap_read(hw->map[DOS_BUS], DPB_STATUS_REG, &dec_status);
	h264_ctx->dec_status = dec_status;
	dev_dbg
	    (&dev->plat_dev->dev,
	     "%s, dec_status 0x%x VIFF_BIT_CNT 0x%x MBY_MBX 0x%x VLD_SHIFT_STATUS 0x%x\n",
	     __func__, dec_status, read_dos_reg(hw, VIFF_BIT_CNT),
	     read_dos_reg(hw, MBY_MBX), read_dos_reg(hw, VLD_SHIFT_STATUS));

	regmap_read(hw->map[DOS_BUS], AV_SCRATCH_F, &h264_ctx->save_avscratch_f);

	switch (dec_status) {
	case H264_SLICE_HEADER_DONE:
		h264_read_lmem(hw, h264_ctx);
		save_reg_status(h264_ctx);
		h264_get_slice_params(h264_ctx);
		if (h264_ctx->mslice.first_mb_in_slice != 0)
			h264_release_decode_spec(hw, ctx);

		h264_config_decode_spec(hw, ctx);
		h264_reorder_reflists(h264_ctx);
		get_canvas_index(hw, ctx);

		if (h264_config_decode_buf(hw, ctx) < 0) {
			/*
			 * Drop this picture's state and let the microcode
			 * carry on - it usually does, and the slice-data
			 * interrupt behind this one finishes the job.
			 *
			 * Deliberately no int_cond/wake here.  Waking
			 * aml_h264_dec_run() makes it return success while the
			 * job is still running, so if the microcode does *not*
			 * come back the job is never finished at all: the next
			 * VIDIOC_STREAMOFF then blocks for ever in
			 * v4l2_m2m_cancel_job(), the RCU grace period stalls
			 * behind it, and within a minute every task that
			 * touches a V4L2 node or a cgroup is in D state and the
			 * machine is unusable.  Staying asleep lets the decode
			 * timeout fire and cancel the job properly.
			 */
			h264_release_decode_spec(hw, ctx);
			goto irq_handled;
		}
		if (h264_ctx->new_pic_flag == 1) {
			regmap_write(hw->map[DOS_BUS], DPB_STATUS_REG, H264_ACTION_DECODE_NEWPIC);
			dev_dbg(&dev->plat_dev->dev, "action decode new pic\n");
			h264_ctx->new_pic_flag = 0;
		} else {
			regmap_write(hw->map[DOS_BUS], DPB_STATUS_REG, H264_ACTION_DECODE_SLICE);
			dev_dbg(&dev->plat_dev->dev, "action decode new slice\n");
		}
		break;
	case H264_CONFIG_REQUEST:
		/*
		 * The ucode wants the picture configured before it will start:
		 * same work as the slice-header path, acknowledged with
		 * CONFIG_DONE instead of a decode action.
		 */
		h264_read_lmem(hw, h264_ctx);
		save_reg_status(h264_ctx);
		h264_get_slice_params(h264_ctx);
		h264_config_decode_spec(hw, ctx);
		h264_reorder_reflists(h264_ctx);
		get_canvas_index(hw, ctx);
		if (h264_config_decode_buf(hw, ctx) < 0) {
			/*
			 * Drop this picture's state and let the microcode
			 * carry on - it usually does, and the slice-data
			 * interrupt behind this one finishes the job.
			 *
			 * Deliberately no int_cond/wake here.  Waking
			 * aml_h264_dec_run() makes it return success while the
			 * job is still running, so if the microcode does *not*
			 * come back the job is never finished at all: the next
			 * VIDIOC_STREAMOFF then blocks for ever in
			 * v4l2_m2m_cancel_job(), the RCU grace period stalls
			 * behind it, and within a minute every task that
			 * touches a V4L2 node or a cgroup is in D state and the
			 * machine is unusable.  Staying asleep lets the decode
			 * timeout fire and cancel the job properly.
			 */
			h264_release_decode_spec(hw, ctx);
			goto irq_handled;
		}
		/*
		 * The microcode raises this for profile_idc >= 100 with
		 * TARGET_NUM_SCALING_LIST set, and will not go on to parse a
		 * slice header until it is satisfied - so High profile never
		 * decodes.  Acknowledging is all this driver knows how to do;
		 * see the note in config_pps_params().
		 */
		dev_dbg(&dev->plat_dev->dev,
			"config request, scaling lists %d\n",
			h264_ctx->dpb_param.l.data[TARGET_NUM_SCALING_LIST]);
		/*
		 * The microcode clears AV_SCRATCH_0 when it raises the request
		 * and waits for the DPB sizes to be written back, as the vendor
		 * driver does in its config-request path. On SC2 it raises the
		 * request for every SPS in the bitstream, and without the sizes
		 * it never starts decoding.
		 */
		regmap_write(hw->map[DOS_BUS], AV_SCRATCH_0, h264_ctx->av_scratch0);
		regmap_write(hw->map[DOS_BUS], DPB_STATUS_REG, H264_ACTION_CONFIG_DONE);
		dev_dbg(&dev->plat_dev->dev, "action config done, scratch0 0x%x\n",
			h264_ctx->av_scratch0);
		break;
	case H264_SLICE_DATA_DONE:
	case H264_DECODE_BUFEMPTY:
		h264_release_decode_spec(hw, ctx);
		h264_ctx->decode_pic_count++;
		h264_ctx->job_ok = true;
		ctx->int_cond = 1;
		ctx->job_finished = true;
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx,
						 VB2_BUF_STATE_DONE);
		wake_up(&ctx->queue);
		break;
	default:
		h264_release_decode_spec(hw, ctx);
		ctx->int_cond = 1;
		ctx->job_finished = true;
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		wake_up(&ctx->queue);
		break;
	}
irq_handled:
	return IRQ_HANDLED;
}

static int h264_restore_hw_ctx(struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);

	regmap_write(hw->map[DOS_BUS], POWER_CTL_VLD,
		     (read_dos_reg(hw, POWER_CTL_VLD) | (0 << 10) | (1 << 9) | (1 << 6)));

	regmap_write(hw->map[DOS_BUS], PSCALE_CTRL, 0);

	/* clear mailbox interrupt */
	regmap_write(hw->map[DOS_BUS], VDEC_ASSIST_MBOX1_CLR_REG, 1);

	/* enable mailbox interrupt */
	regmap_write(hw->map[DOS_BUS], VDEC_ASSIST_MBOX1_MASK, 1);

	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL, (1 << 17), (1 << 17));
	if (ctx->dec_fmt[AML_FMT_DST].fourcc == V4L2_PIX_FMT_NV21 ||
	    ctx->dec_fmt[AML_FMT_DST].fourcc == V4L2_PIX_FMT_NV21M)
		regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL,
				   (1 << 16), (1 << 16));
	else
		regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL, (1 << 16), 0);

	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL,
			   (0xbf << 24), (0xbf << 24));
	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL, (0xbf << 24), 0);
	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL, (1 << 31), 0);

	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_MUX_CTRL, (1 << 31), 0);
	regmap_write(hw->map[DOS_BUS], MDEC_EXTIF_CFG1, 0);
	regmap_write(hw->map[DOS_BUS], MDEC_PIC_DC_THRESH, 0x404038aa);

	regmap_write(hw->map[DOS_BUS], DPB_STATUS_REG, 0);

	regmap_write(hw->map[DOS_BUS], LMEM_DUMP_ADR, h264_ctx->lmem_phy_addr);
	regmap_write(hw->map[DOS_BUS], FRAME_COUNTER_REG, h264_ctx->decode_pic_count);
	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_8, h264_ctx->workspace_offset);

	regmap_write(hw->map[DOS_BUS], AV_SCRATCH_F,
		     ((h264_ctx->save_avscratch_f & 0xffffffc3) | (1 << 4)));
	regmap_update_bits(hw->map[DOS_BUS], AV_SCRATCH_F, (1 << 6), 0);

	regmap_write(hw->map[DOS_BUS], MDEC_PIC_DC_THRESH, 0x404038aa);

	if (h264_ctx->reg_iqidct_control_init_flag == 0)
		regmap_write(hw->map[DOS_BUS], IQIDCT_CONTROL, 0x200);

	if (h264_ctx->reg_iqidct_control)
		regmap_write(hw->map[DOS_BUS], IQIDCT_CONTROL, h264_ctx->reg_iqidct_control);

	if (h264_ctx->reg_vcop_ctrl_reg)
		regmap_write(hw->map[DOS_BUS], VCOP_CTRL_REG, h264_ctx->reg_vcop_ctrl_reg);

	if (h264_ctx->vld_dec_control)
		regmap_write(hw->map[DOS_BUS], VLD_DECODE_CONTROL, h264_ctx->vld_dec_control);

	dev_dbg
	    (hw->dev,
	     "IQIDCT_CONTROL = 0x%x, VCOP_CTRL_REG 0x%x VLD_DECODE_CONTROL 0x%x\n",
	     read_dos_reg(hw, IQIDCT_CONTROL), read_dos_reg(hw, VCOP_CTRL_REG),
	     read_dos_reg(hw, VLD_DECODE_CONTROL));

	return 0;
}

static void *aml_h264_get_ctrl(struct v4l2_ctrl_handler *hdl, u32 id)
{
	struct v4l2_ctrl *ctrl;

	ctrl = v4l2_ctrl_find(hdl, id);
	return ctrl ? ctrl->p_cur.p : NULL;
}

static int aml_h264_get_stateless_ctrl_ref(struct aml_h264_ctx *h264_ctx)
{
	struct aml_vdec_ctx *ctx = h264_ctx->v4l2_ctx;
	struct vdec_h264_stateless_ctrl_ref *ctrls = &h264_ctx->ctrl_ref;

	ctrls->sps =
		(struct v4l2_ctrl_h264_sps *)aml_h264_get_ctrl(&ctx->ctrl_handler,
			V4L2_CID_STATELESS_H264_SPS);
	if (WARN_ON(!ctrls->sps))
		return -EINVAL;

	ctrls->pps =
		(struct v4l2_ctrl_h264_pps *)aml_h264_get_ctrl(&ctx->ctrl_handler,
			V4L2_CID_STATELESS_H264_PPS);
	if (WARN_ON(!ctrls->pps))
		return -EINVAL;

	ctrls->decode =
		(struct v4l2_ctrl_h264_decode_params *)aml_h264_get_ctrl(&ctx->ctrl_handler,
			V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	if (WARN_ON(!ctrls->decode))
		return -EINVAL;

	ctrls->scaling =
		(struct v4l2_ctrl_h264_scaling_matrix *)aml_h264_get_ctrl(&ctx->ctrl_handler,
			V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	if (WARN_ON(!ctrls->scaling))
		return -EINVAL;

	return 0;
}

int aml_h264_init(void *priv)
{
	struct aml_vdec_ctx *ctx = (struct aml_vdec_ctx *)priv;
	struct aml_vdec_hw *dec_hw;
	struct aml_h264_ctx *h264_ctx;
	int ret = 0;

	h264_ctx = kzalloc_obj(*h264_ctx, GFP_KERNEL);
	if (!h264_ctx)
		return -ENOMEM;

	h264_ctx->v4l2_ctx = ctx;
	init_buf_spec_canvas(&h264_ctx->curr_spec);
	for (ret = 0; ret < V4L2_H264_NUM_DPB_ENTRIES + 1; ret++) {
		init_buf_spec_canvas(&h264_ctx->ref_list0[ret]);
		init_buf_spec_canvas(&h264_ctx->ref_list1[ret]);
		init_buf_spec_canvas(&h264_ctx->ref_list0_unreordered[ret]);
		init_buf_spec_canvas(&h264_ctx->ref_list1_unreordered[ret]);
	}
	ret = 0;
	dec_hw = vdec_get_hw(ctx->dev);
	if (!dec_hw)
		return -1;

	h264_ctx->mc_cpu_loaded = false;
	dec_hw->hw_ops.irq_handler = h264_isr;
	dec_hw->hw_ops.irq_threaded_func = h264_threaded_isr_func;

	/* Only ever read by the CPU, and read in full on every interrupt. */
	h264_ctx->lmem_addr = dma_alloc_noncoherent(dec_hw->dev, LMEM_DUMP_SIZE,
						    &h264_ctx->lmem_phy_addr,
						    DMA_FROM_DEVICE, GFP_KERNEL);
	if (!h264_ctx->lmem_addr) {
		ret = -ENOMEM;
		goto err_alloc_lmem;
	}
	dma_sync_single_for_device(dec_hw->dev, h264_ctx->lmem_phy_addr,
				   LMEM_DUMP_SIZE, DMA_FROM_DEVICE);

	h264_ctx->cma_alloc_vaddr =
	    dma_alloc_coherent(dec_hw->dev, V_BUF_ADDR_OFFSET,
			       &h264_ctx->cma_alloc_addr, GFP_KERNEL);
	if (!h264_ctx->cma_alloc_vaddr) {
		ret = -ENOMEM;
		goto err_alloc_workspace;
	}

	h264_ctx->workspace_offset = h264_ctx->cma_alloc_addr + DCAC_READ_MARGIN;
	h264_ctx->workspace_vaddr = h264_ctx->cma_alloc_vaddr + DCAC_READ_MARGIN;

	/* curr_ctx is bound per job in aml_h264_dec_run(), not here. */
	ctx->codec_priv = h264_ctx;
	h264_ctx->col_buf_alloc_size = 0;
	h264_ctx->init_flag = 0;
	h264_ctx->new_pic_flag = 0;
	h264_ctx->param_set = 0;
	h264_ctx->reg_iqidct_control_init_flag = 0;
	h264_ctx->decode_pic_count = 0;

	return 0;

err_alloc_workspace:
	dma_free_noncoherent(dec_hw->dev, LMEM_DUMP_SIZE, h264_ctx->lmem_addr,
			     h264_ctx->lmem_phy_addr, DMA_FROM_DEVICE);
err_alloc_lmem:
	kfree(h264_ctx);

	return ret;
}

void aml_h264_exit(void *priv)
{
	struct aml_vdec_ctx *ctx = (struct aml_vdec_ctx *)priv;
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	struct aml_vdec_hw *dec_hw;

	if (!h264_ctx) {
		dev_info(&ctx->dev->plat_dev->dev,
			 "h264 decoder is already destroyed or not created!\n");
		return;
	}
	dec_hw = vdec_get_hw(ctx->dev);
	h264_ctx->param_set = 0;

	if (ctx->dos_clk_en)
		aml_stop_vdec_hw(dec_hw);

	if (h264_ctx->stage_vaddr) {
		dma_free_coherent(dec_hw->dev, h264_ctx->stage_size,
				  h264_ctx->stage_vaddr, h264_ctx->stage_paddr);
		h264_ctx->stage_vaddr = NULL;
	}

	if (h264_ctx->collated_cma_vaddr) {
		dma_free_coherent(dec_hw->dev, h264_ctx->col_buf_alloc_size,
				  h264_ctx->collated_cma_vaddr,
				  h264_ctx->collated_cma_addr);
		h264_ctx->col_buf_alloc_size = 0;
	}

	if (h264_ctx->mc_cpu_vaddr) {
		dma_free_coherent(dec_hw->dev, MC_TOTAL_SIZE,
				  h264_ctx->mc_cpu_vaddr,
				  h264_ctx->mc_cpu_paddr);
		h264_ctx->mc_cpu_loaded = false;
	}

	if (h264_ctx->lmem_addr)
		dma_free_noncoherent(dec_hw->dev, LMEM_DUMP_SIZE,
				     h264_ctx->lmem_addr,
				     h264_ctx->lmem_phy_addr, DMA_FROM_DEVICE);

	if (h264_ctx->cma_alloc_vaddr)
		dma_free_coherent(dec_hw->dev, V_BUF_ADDR_OFFSET,
				  h264_ctx->cma_alloc_vaddr,
				  h264_ctx->cma_alloc_addr);

	if (dec_hw->curr_ctx == h264_ctx)
		dec_hw->curr_ctx = NULL;
	kfree(ctx->codec_priv);
	ctx->codec_priv = NULL;
}

static void config_decode_mode(struct aml_vdec_ctx *ctx)
{
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	struct aml_vdec_hw *hw = vdec_get_hw(ctx->dev);

	regmap_write(hw->map[DOS_BUS], H264_DECODE_MODE, 0x1);	/*decode mode framebase */
	regmap_write(hw->map[DOS_BUS], HEAD_PADDING_REG, 0);
	regmap_write(hw->map[DOS_BUS], H264_DECODE_SEQINFO, h264_ctx->seq_info);
	/*
	 * Always 1.  The vendor writes 0 for the first run of an instance,
	 * but that tells the microcode to initialise itself from SPS/PPS in
	 * the bitstream - which the stateless API never delivers - and every
	 * stream then decodes to nothing.
	 */
	regmap_write(hw->map[DOS_BUS], INIT_FLAG_REG, 1);
}

/*
 * Whether the microcode needs the parameter sets in band for this picture.
 * With INIT_FLAG_REG set it takes them from the tables in the workspace,
 * which h264_config_params() writes for every picture; the in-band copy is
 * for the first picture, for a change, at every IDR picture as in a stream
 * from a muxer, and whenever the microcode may have lost track: after a job
 * that did not complete, after the microcode was loaded again, and after
 * another context ran on the core.
 */
static bool h264_need_ps(struct aml_vdec_hw *hw, struct aml_h264_ctx *h264_ctx,
			 bool other_ctx)
{
	const struct vdec_h264_stateless_ctrl_ref *c = &h264_ctx->ctrl_ref;

	return other_ctx || !h264_ctx->ps_valid ||
	       h264_ctx->ps_fw_loads != hw->vdec_fw_loads ||
	       (c->decode->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) ||
	       memcmp(&h264_ctx->last_sps, c->sps, sizeof(*c->sps)) ||
	       memcmp(&h264_ctx->last_pps, c->pps, sizeof(*c->pps)) ||
	       memcmp(&h264_ctx->last_scaling, c->scaling, sizeof(*c->scaling));
}

/* Remember what the microcode has seen, once a job has completed. */
static void h264_ps_done(struct aml_vdec_hw *hw, struct aml_h264_ctx *h264_ctx,
			 bool ok)
{
	const struct vdec_h264_stateless_ctrl_ref *c = &h264_ctx->ctrl_ref;

	h264_ctx->ps_valid = ok;
	if (!ok)
		return;
	h264_ctx->ps_fw_loads = hw->vdec_fw_loads;
	h264_ctx->last_sps = *c->sps;
	h264_ctx->last_pps = *c->pps;
	h264_ctx->last_scaling = *c->scaling;
}

int aml_h264_dec_run(void *priv)
{
	struct aml_vdec_ctx *ctx = (struct aml_vdec_ctx *)priv;
	struct aml_h264_ctx *h264_ctx = (struct aml_h264_ctx *)ctx->codec_priv;
	struct aml_vdec_hw *dec_hw = vdec_get_hw(ctx->dev);
	bool other_ctx = dec_hw->curr_ctx != h264_ctx;
	int ret = -1;
	int i;

	dec_hw->curr_ctx = h264_ctx;
	/* The legacy core's interrupt is shared with MPEG-2: claim it per job. */
	dec_hw->hw_ops.irq_handler = h264_isr;
	dec_hw->hw_ops.irq_threaded_func = h264_threaded_isr_func;

	ret = aml_h264_get_stateless_ctrl_ref(h264_ctx);
	if (ret < 0) {
		dev_err(&ctx->dev->plat_dev->dev, "not ctrl ref for h264 decoder\n");
		return ret;
	}

	h264_ctx->new_pic_flag = 1;
	h264_ctx->job_ok = false;
	h264_ctx->send_ps = h264_need_ps(dec_hw, h264_ctx, other_ctx);
	h264_config_params(ctx);

	if (h264_prepare_input(ctx) < 0 || alloc_colocate_cma(h264_ctx, ctx) < 0) {
		h264_ps_done(dec_hw, h264_ctx, false);
		return ret;
	}

	h264_restore_hw_ctx(ctx);

	config_decode_mode(ctx);
	/* enable stream input hardware */
	regmap_update_bits(dec_hw->map[DOS_BUS], VLD_MEM_VIFIFO_CONTROL, 0x6, 0x6);
	/* enable hardware timer */
	regmap_write(dec_hw->map[DOS_BUS], NAL_SEARCH_CTL,
		     read_dos_reg(dec_hw, NAL_SEARCH_CTL) | (1 << 16));
	regmap_write(dec_hw->map[DOS_BUS], MDEC_EXTIF_CFG2,
		     read_dos_reg(dec_hw, MDEC_EXTIF_CFG2) | 0x20);
	regmap_write(dec_hw->map[DOS_BUS], NAL_SEARCH_CTL,
		     read_dos_reg(dec_hw, NAL_SEARCH_CTL) & (~0x2));
	regmap_update_bits(dec_hw->map[DOS_BUS], VDEC_ASSIST_MMC_CTRL1,
			   (1 << 3), 0);

	aml_start_vdec_hw(dec_hw);
	h264_ctx->init_flag = 1;

	regmap_write(dec_hw->map[DOS_BUS], DPB_STATUS_REG, H264_ACTION_SEARCH_HEAD);

	/*
	 * Uninterruptible on purpose: a signal must not abandon a decode the
	 * hardware is still running - see the note in vp9.c.
	 */
	ret = wait_event_timeout(ctx->queue, ctx->int_cond,
				 msecs_to_jiffies(DECODER_TIMEOUT_MS));
	ctx->int_cond = 0;
	if (!ret) {
		ret = -1;
		dev_err(&ctx->dev->plat_dev->dev, "dec timeout=%u\n", DECODER_TIMEOUT_MS);
		dev_err(&ctx->dev->plat_dev->dev,
			"vififo start %08x curr %08x end %08x wp %08x rp %08x level %08x avail %08x ctrl %08x\n",
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_START_PTR),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_CURR_PTR),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_END_PTR),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_WP),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_RP),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_LEVEL),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_BYTES_AVAIL),
			read_dos_reg(dec_hw, VLD_MEM_VIFIFO_CONTROL));
		dev_err(&ctx->dev->plat_dev->dev,
			"dpb_status %08x bitcnt %08x shift %08x mby_mbx %08x scratch0 %08x scratch1 %08x scratchF %08x scratchG %08x\n",
			read_dos_reg(dec_hw, DPB_STATUS_REG),
			read_dos_reg(dec_hw, VIFF_BIT_CNT),
			read_dos_reg(dec_hw, VLD_SHIFT_STATUS),
			read_dos_reg(dec_hw, MBY_MBX),
			read_dos_reg(dec_hw, AV_SCRATCH_0),
			read_dos_reg(dec_hw, AV_SCRATCH_1),
			read_dos_reg(dec_hw, AV_SCRATCH_F),
			read_dos_reg(dec_hw, AV_SCRATCH_G));
		for (i = 0; i < 4; i++) {	/* show ucode PC a few times when timeout */
			dev_info(&ctx->dev->plat_dev->dev, "decoder timeout, pc 0x%x\n",
				 read_dos_reg(dec_hw, MPC_E));
			usleep_range(10, 20);
		}
		h264_release_decode_spec(dec_hw, ctx);
	} else if (-ERESTARTSYS == ret) {
		ret = -1;
		h264_release_decode_spec(dec_hw, ctx);
		dev_err(&ctx->dev->plat_dev->dev, "dec inter fail\n");
	}
	h264_ps_done(dec_hw, h264_ctx, ret > 0 && h264_ctx->job_ok);

	aml_stop_vdec_hw(dec_hw);
	h264_ctx->init_flag = 0;

	return ret;
}
