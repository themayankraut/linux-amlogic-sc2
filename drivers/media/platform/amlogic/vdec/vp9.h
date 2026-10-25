/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * VP9 decoding on the S4 HEVC core.
 *
 * The VP9 microcode runs on the same core as AV1 and talks the same mailbox
 * protocol, so most of the register set comes from av1.h and reg_defines.h.
 * What differs is collected here: the scratch-register aliases the VP9
 * microcode uses, its status codes, and its workspace sizes.
 */

#ifndef _AML_VP9_H_
#define _AML_VP9_H_

#include "av1.h"

/*
 * Scratch aliases.  Same registers as AV1, different meanings - the alias
 * belongs to whichever microcode is loaded, so these deliberately shadow
 * nothing and are only used from vp9.c.
 */
#define HEVC_ASSIST_SCRATCH_3		REG_ALIGN(0x30c3)
#define HEVC_ASSIST_SCRATCH_F		REG_ALIGN(0x30cf)
#define HEVC_ASSIST_SCRATCH_4		REG_ALIGN(0x30c4)
#define HEVC_ASSIST_SCRATCH_A		REG_ALIGN(0x30ca)
#define HEVC_ASSIST_SCRATCH_B		REG_ALIGN(0x30cb)

#define HEVC_SHORT_TERM_RPS		HEVC_ASSIST_SCRATCH_2
#define VP9_ADAPT_PROB_REG		HEVC_ASSIST_SCRATCH_3
#define VP9_MMU_MAP_BUFFER		HEVC_ASSIST_SCRATCH_4
#define HEVC_PPS_BUFFER			HEVC_ASSIST_SCRATCH_5
#define HEVC_STREAM_SWAP_BUFFER		HEVC_ASSIST_SCRATCH_7
#define HEVC_STREAM_SWAP_BUFFER2	HEVC_ASSIST_SCRATCH_8
#define VP9_PROB_SWAP_BUFFER		HEVC_ASSIST_SCRATCH_9
#define VP9_COUNT_SWAP_BUFFER		HEVC_ASSIST_SCRATCH_A
#define VP9_SEG_MAP_BUFFER		HEVC_ASSIST_SCRATCH_B
#define HEVC_STREAM_SWAP_TEST		HEVC_ASSIST_SCRATCH_L

/*
 * The VP9 microcode dumps its local memory to SCRATCH_F, not to the register
 * av1.h aliases as LMEM_DUMP_ADR - av1.h points that at SCRATCH_I, which for
 * this microcode is NAL_SEARCH_CTL.  Writing the AV1 alias here therefore both
 * left the real dump address unset and overwrote the parser's search control
 * with a physical address.
 */
#define VP9_LMEM_DUMP_ADR		HEVC_ASSIST_SCRATCH_F

#define HEVC_DBLK_CFGE			REG_ALIGN(0x350e)

/* Not needed by the AV1 path, so they are not in av1.h. */
#define HEVC_PARSER_PICTURE_SIZE	REG_ALIGN(0x3123)
#define HEVC_MPRED_MV_RD_END_ADDR	REG_ALIGN(0x3262)
#define VP9D_MPP_REF_SCALE_ENBL		REG_ALIGN(0x3441)
#define VP9D_MPP_REFINFO_TBL_ACCCONFIG	REG_ALIGN(0x3442)
#define VP9D_MPP_REFINFO_DATA		REG_ALIGN(0x3443)
#define HEVC_SAO_MMU_RESET_CTRL		REG_ALIGN(0x3641)
#define HEVC_WRRSP_LMEM			REG_ALIGN(0x3353)

/*
 * RPM layout, union param_u in the reference.  The microcode DMAs this out
 * after it has parsed a frame header; the entries arrive reversed within
 * groups of four u16s, which aml_vp9_read_rpm() undoes.
 */
#define VP9_RPM_PROFILE			0
#define VP9_RPM_SHOW_EXISTING_FRAME	1
#define VP9_RPM_FRAME_TO_SHOW_IDX	2
#define VP9_RPM_FRAME_TYPE		3
#define VP9_RPM_SHOW_FRAME		4
#define VP9_RPM_ERROR_RESILIENT		5
#define VP9_RPM_INTRA_ONLY		6
#define VP9_RPM_DISPLAY_SIZE_PRESENT	7
#define VP9_RPM_RESET_FRAME_CONTEXT	8
#define VP9_RPM_REFRESH_FRAME_FLAGS	9
#define VP9_RPM_WIDTH			10
#define VP9_RPM_HEIGHT			11
#define VP9_RPM_DISPLAY_WIDTH		12
#define VP9_RPM_DISPLAY_HEIGHT		13
#define VP9_RPM_REF_INFO		14
#define VP9_RPM_SAME_FRAME_SIZE		15
#define VP9_RPM_MODE_REF_DELTA_ENABLED	16
#define VP9_RPM_REF_DELTAS		17	/* 4 entries */
#define VP9_RPM_MODE_DELTAS		21	/* 2 entries */
#define VP9_RPM_FILTER_LEVEL		23
#define VP9_RPM_SHARPNESS_LEVEL		24
#define VP9_RPM_BIT_DEPTH		25
#define VP9_RPM_SEG_QUANT_INFO		26	/* 8 entries */
#define VP9_RPM_SEG_ENABLED		34
#define VP9_RPM_SEG_ABS_DELTA		35
#define VP9_RPM_SEG_LF_INFO		36	/* 8 entries */
#define VP9_RPM_COUNT			0x80

#define VP9_KEY_FRAME			0
#define VP9_MIN_DIM			16
#define VP9_MAX_DIM			4096

/*
 * A bare VP9 frame carries no start code, so the microcode must not be asked
 * to search for one: "no head" frame-based mode decodes HEVC_DECODE_SIZE bytes
 * from the read pointer as they stand.
 */
#define DECODE_MODE_MULTI_FRAMEBASE_NOHEAD	((0x80 << 24) | 4)

/* Microcode status codes, HEVC_DEC_STATUS_REG. */
#define VP9_10B_DEC_IDLE		0x00
#define VP9_10B_DEC_FRAME_HEADER	0x01
#define VP9_10B_DEC_SLICE_SEGMENT	0x02
#define VP9_10B_DECODE_SLICE		0x05
#define VP9_10B_DISCARD_NAL		0x06
#define VP9_DUMP_LMEM			0x07
#define VP9_DECPIC_DATA_DONE		0x0a
#define VP9_DECPIC_DATA_ERROR		0x0b
#define VP9_NAL_DECODE_DONE		0x0e
#define VP9_DECODE_BUFEMPTY		0x20
#define VP9_DECODE_TIMEOUT		0x21
#define VP9_SEARCH_BUFEMPTY		0x22
#define VP9_DECODE_OVER_SIZE		0x23
#define VP9_HEAD_PARSER_DONE		0xf0
#define VP9_HEAD_SEARCH_DONE		0xf1
#define VP9_EOS				0xf2

/* Firmware id, VIDEO_DEC_VP9_MMU, on the HEVC core. */
#define VP9_FW_FORMAT_MMU		19
#define VP9_FW_CORE_HEVC		2

int aml_vp9_bringup(struct aml_vdec_hw *hw, u32 width, u32 height);
int aml_vp9_feed(struct aml_vdec_hw *hw, const void *data, size_t size);
void aml_vp9_teardown(struct aml_vdec_hw *hw);
int aml_vp9_config_picture(struct aml_vdec_hw *hw);
int aml_vp9_feed_file(struct aml_vdec_hw *hw, const char *name);
void aml_vp9_dump_state(struct aml_vdec_hw *hw);
void aml_vp9_dump_params(struct aml_vdec_hw *hw);
void aml_vp9_frame_done(struct aml_vdec_hw *hw);
int aml_vp9_save_nv12(struct aml_vdec_hw *hw, const char *path, bool append);
void aml_vp9_dump_output(struct aml_vdec_hw *hw);
void aml_vp9_restart(struct aml_vdec_hw *hw);
void aml_vp9_prot_reinit(struct aml_vdec_hw *hw);
void aml_vp9_reset_core(struct aml_vdec_hw *hw);
int aml_vp9_ivf_load(struct aml_vdec_hw *hw, const char *name);
int aml_vp9_ivf_feed_next(struct aml_vdec_hw *hw);
void aml_vp9_ivf_release(void);
bool aml_vp9_check_adapt(struct aml_vdec_hw *hw);

/* Milliseconds to wait for a frame before giving up on the microcode. */
#define VP9_TIMEOUT_MS			500

int aml_vp9_init(void *priv);
void aml_vp9_exit(void *priv);
int aml_vp9_dec_run(void *priv);

#endif
