/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * AV1 bring-up for the S4 HEVC/AV1 core.
 *
 * Register addresses are taken from Amlogic's own headers - khadas/linux
 * branch khadas-vim1s-r, include/linux/amlogic/media/registers/regs/hevc_regs.h
 * (VIM1S is S905Y4, the same S4 family) - and cross-checked against mainline
 * drivers/staging/media/meson/vdec/hevc_regs.h, which byte-addresses the same
 * block (HEVC_ASSIST_SCRATCH_0 0xc300 there == word 0x30c0 here).
 *
 * The sequence this file implements is Amlogic's vav1_prot_init(), from
 * media_modules branch khadas-vim1s-r,
 * drivers/frame_provider/decoder_v4l/vav1/vav1.c.
 */

#ifndef AML_VDEC_AV1_H_
#define AML_VDEC_AV1_H_

#include "aml_vdec_hw.h"

/* Assist block */
#define HEVC_ASSIST_MMU_MAP_ADDR     REG_ALIGN(0x3009)
#define HEVC_ASSIST_SCRATCH_2        REG_ALIGN(0x30c2)
#define HEVC_ASSIST_SCRATCH_5        REG_ALIGN(0x30c5)
#define HEVC_ASSIST_SCRATCH_8        REG_ALIGN(0x30c8)
#define HEVC_ASSIST_SCRATCH_9        REG_ALIGN(0x30c9)
#define HEVC_ASSIST_SCRATCH_7        REG_ALIGN(0x30c7)
#define HEVC_ASSIST_SCRATCH_L        REG_ALIGN(0x30d5)
#define HEVC_ASSIST_SCRATCH_E        REG_ALIGN(0x30ce)
#define HEVC_ASSIST_SCRATCH_G        REG_ALIGN(0x30d0)
#define HEVC_ASSIST_SCRATCH_H        REG_ALIGN(0x30d1)
#define HEVC_ASSIST_SCRATCH_I        REG_ALIGN(0x30d2)
#define HEVC_ASSIST_SCRATCH_J        REG_ALIGN(0x30d3)
#define HEVC_ASSIST_SCRATCH_K        REG_ALIGN(0x30d4)
#define HEVC_ASSIST_SCRATCH_M        REG_ALIGN(0x30d6)
#define HEVC_ASSIST_SCRATCH_N        REG_ALIGN(0x30d7)

/*
 * Amlogic overloads the scratch file rather than giving these registers real
 * names, and the aliases collide: LMEM_DUMP_ADR and NAL_SEARCH_CTL are both
 * scratch I.  vav1_prot_init() writes the constant 8 there and run() then
 * overwrites it with the lmem address, so the address is what the microcode
 * actually sees.
 *
 * For the AV1 microcode scratch I is LMEM_DUMP_ADR and nothing else: it DMAs
 * its local-memory dump to whatever address the register holds.  Leaving a
 * small control value there aims that DMA at low physical memory and oopses the
 * board - measured.  NAL_SEARCH_CTL is a leftover name from the HEVC microcode.
 */
#define HEVC_DEC_STATUS_REG          HEVC_ASSIST_SCRATCH_0
/* PIC_END_LCU_COUNT aliases scratch 2 in the reference. */
#define PIC_END_LCU_COUNT            HEVC_ASSIST_SCRATCH_2
#define HEVC_RPM_BUFFER              HEVC_ASSIST_SCRATCH_1
#define AOM_AV1_DAALA_TOP_BUFFER     HEVC_ASSIST_SCRATCH_5
#define HEVC_WAIT_FLAG               HEVC_ASSIST_SCRATCH_E
#ifndef DEBUG_REG1
#define DEBUG_REG1                   HEVC_ASSIST_SCRATCH_G
#endif
#ifndef LMEM_DUMP_ADR
#define LMEM_DUMP_ADR                HEVC_ASSIST_SCRATCH_I
#endif
#ifndef NAL_SEARCH_CTL
#define NAL_SEARCH_CTL               HEVC_ASSIST_SCRATCH_I
#endif
#define DECODE_MODE                  HEVC_ASSIST_SCRATCH_J
#define DECODE_STOP_POS              HEVC_ASSIST_SCRATCH_K
#define HEVC_DECODE_COUNT            HEVC_ASSIST_SCRATCH_M
#define HEVC_DECODE_SIZE             HEVC_ASSIST_SCRATCH_N
#define HEVC_AUX_ADR                 HEVC_ASSIST_SCRATCH_L
#define HEVC_AUX_DATA_SIZE           HEVC_ASSIST_SCRATCH_7

/*
 * Commands the host leaves in HEVC_DEC_STATUS_REG, and the status values the
 * microcode writes back into the same register.
 */
#define AOM_AV1_DEC_IDLE             0
#define AOM_AV1_DECODE_SLICE         5
#define AOM_AV1_SEARCH_HEAD          6
#define AOM_AV1_HEAD_PARSER_DONE     0xf0
#define AOM_AV1_SEQ_HEAD_PARSER_DONE 0xf2
#define AOM_AV1_FRAME_HEAD_PARSER_DONE 0xf3
#define AOM_AV1_FRAME_PARSER_DONE    0xf4
#define AOM_AV1_DEC_PIC_END          0xe0

/* Microcode status values written into HEVC_DEC_STATUS_REG. */
#define HEVC_ACTION_DONE             0xff
#define AOM_DECODE_BUFEMPTY          0x20
#define AOM_DECODE_TIMEOUT           0x21
#define AOM_SEARCH_BUFEMPTY          0x22
#define AOM_DECODE_OVER_SIZE         0x23
#define AOM_EOS                      0x24
#define AOM_NAL_DECODE_DONE          0x25

#define DECODE_MODE_MULTI_FRAMEBASE  ((0x80 << 24) | 2)

/* Parser / stream front end */
#define HEVC_STREAM_CONTROL          REG_ALIGN(0x3101)
#define HEVC_STREAM_FIFO_CTL         REG_ALIGN(0x3107)
#define HEVC_SHIFT_CONTROL           REG_ALIGN(0x3108)
#define HEVC_SHIFT_STARTCODE         REG_ALIGN(0x3109)
#define HEVC_SHIFT_EMULATECODE       REG_ALIGN(0x310a)
#define HEVC_SHIFT_STATUS            REG_ALIGN(0x310b)
#define HEVC_CABAC_CONTROL           REG_ALIGN(0x3110)
#define HEVC_PARSER_CMD_WRITE        REG_ALIGN(0x3112)
#define HEVC_PARSER_CORE_CONTROL     REG_ALIGN(0x3113)
#define HEVC_PARSER_INT_CONTROL      REG_ALIGN(0x3120)
#define HEVC_PARSER_IF_CONTROL       REG_ALIGN(0x3122)
#define HEVC_PARSER_MEM_WR_ADDR      REG_ALIGN(0x312d)
#define HEVC_PARSER_MEM_RW_DATA      REG_ALIGN(0x312e)
#define HEVC_PARSER_CMD_SKIP_0       REG_ALIGN(0x3128)
#define HEVC_PARSER_CMD_SKIP_1       REG_ALIGN(0x3129)
#define HEVC_PARSER_CMD_SKIP_2       REG_ALIGN(0x312a)

/* MPRED, IPP, deblock, SAO, compression */
#define HEVC_MPRED_CTRL0             REG_ALIGN(0x3201)
#define HEVC_MPRED_ABV_START_ADDR    REG_ALIGN(0x3212)
#define HEVC_MPRED_MV_WR_START_ADDR  REG_ALIGN(0x3213)
#define HEVC_MPRED_MV_WPTR           REG_ALIGN(0x3215)
#define HEVC_MPRED_MV_WR_ROW_JUMP    REG_ALIGN(0x3217)
#define HEVC_MPRED_MV_RD_ROW_JUMP    REG_ALIGN(0x3218)
#define HEVC_MPRED_MV_RD_START_ADDR  REG_ALIGN(0x3214)
#define HEVC_MPRED_MV_RPTR           REG_ALIGN(0x3216)
#define HEVC_MPRED_CURR_LCU          REG_ALIGN(0x3219)
#define HEVC_MPRED_CTRL3             REG_ALIGN(0x321d)
/*
 * L0_REF00..0F occupy 0x3220..0x322f: mainline's hevc_regs.h has
 * HEVC_MPRED_L0_REF00_POC at byte 0xc880 and L1_REF00_POC at 0xc8c0, so the
 * L0 bank is 16 registers long.  config_mpred_hw() uses REF00 for the current
 * order hint and REF03..05 for the reference slot indices and their hints.
 */
#define HEVC_MPRED_L0_REF00_POC      REG_ALIGN(0x3220)
#define HEVC_MPRED_L0_REF01_POC      REG_ALIGN(0x3221)
#define HEVC_MPRED_L0_REF02_POC      REG_ALIGN(0x3222)
#define HEVC_MPRED_L0_REF03_POC      REG_ALIGN(0x3223)
#define HEVC_MPRED_L0_REF04_POC      REG_ALIGN(0x3224)
#define HEVC_MPRED_L0_REF05_POC      REG_ALIGN(0x3225)
#define HEVC_MPRED_L0_REF06_POC      REG_ALIGN(0x3226)
#define HEVC_MPRED_L0_REF07_POC      REG_ALIGN(0x3227)
#define HEVC_MPRED_L0_REF08_POC      REG_ALIGN(0x3228)
#define HEVC_MPRED_L0_REF09_POC      REG_ALIGN(0x3229)
#define HEVC_MPRED_L0_REF10_POC      REG_ALIGN(0x322a)
#define HEVC_MPRED_L0_REF11_POC      REG_ALIGN(0x322b)
#define HEVC_MPRED_MV_RPTR_1         REG_ALIGN(0x3263)
#define HEVC_MPRED_MV_RPTR_2         REG_ALIGN(0x3264)

#define MPRED_CTRL0_MV_WR_EN         BIT(10)
#define MPRED_CTRL0_MV_RD_EN         BIT(11)
#define HEVC_MPRED_CTRL4             REG_ALIGN(0x324c)
#define HEVCD_IPP_TOP_CNTL           REG_ALIGN(0x3400)
#define HEVCD_IPP_LINEBUFF_BASE      REG_ALIGN(0x3409)
/*
 * Frame-buffer address table.  TBL_DATA is not in the vendor header shipped
 * with this branch; mainline's hevc_regs.h names it 0xd190, i.e. word 0x3464,
 * one past the RDATA port.
 */
#define HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR   REG_ALIGN(0x3460)
#define HEVCD_MPP_ANC2AXI_TBL_DATA        REG_ALIGN(0x3464)
#define HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR REG_ALIGN(0x34c0)
#define HEVCD_MPP_ANC_CANVAS_DATA_ADDR    REG_ALIGN(0x34c1)
#define AV1_SKIP_MODE_INFO           REG_ALIGN(0x316c)
#define PARSER_REF_SCALE_ENBL        REG_ALIGN(0x316b)
#define AV1D_MPP_REF_SCALE_ENBL      REG_ALIGN(0x3441)
/* Motion-compensation reference cache: mainline hevc_regs.h 0xd3c0..0xd3c8. */
#define HEVCD_MCRCC_CTL1             REG_ALIGN(0x34f0)
#define HEVCD_MCRCC_CTL2             REG_ALIGN(0x34f1)
#define HEVCD_MCRCC_CTL3             REG_ALIGN(0x34f2)
#define HEVCD_MPP_DECOMP_CTL1        REG_ALIGN(0x34c2)
#define HEVCD_MPP_DECOMP_CTL2        REG_ALIGN(0x34c3)
#define HEVC_DBLK_CFG3               REG_ALIGN(0x3503)
#define HEVC_DBLK_CFG4               REG_ALIGN(0x3504)
#define HEVC_DBLK_CFG5               REG_ALIGN(0x3505)
#define HEVC_SAO_CTRL5               REG_ALIGN(0x3623)
#define HEVC_CM_BODY_LENGTH          REG_ALIGN(0x3627)
#define HEVC_CM_HEADER_LENGTH        REG_ALIGN(0x3629)
#define HEVC_CM_HEADER_OFFSET        REG_ALIGN(0x362b)
#define HEVC_SAO_MMU_VH0_ADDR        REG_ALIGN(0x363a)
#define HEVC_SAO_MMU_VH1_ADDR        REG_ALIGN(0x363b)
#define HEVC_SAO_MMU_DMA_CTRL        REG_ALIGN(0x363e)
#define HEVC_IQIT_SCALELUT_WR_ADDR   REG_ALIGN(0x3702)
#define HEVC_IQIT_SCALELUT_DATA      REG_ALIGN(0x3704)
#define HEVC_PSCALE_CTRL             REG_ALIGN(0x3911)

/* Stream FIFO the microcode fetches from */
#define HEVC_STREAM_START_ADDR       REG_ALIGN(0x3102)
#define HEVC_STREAM_END_ADDR         REG_ALIGN(0x3103)
#define HEVC_STREAM_WR_PTR           REG_ALIGN(0x3104)
#define HEVC_STREAM_RD_PTR           REG_ALIGN(0x3105)
#define HEVC_STREAM_LEVEL            REG_ALIGN(0x3106)
#define HEVC_SHIFT_BYTE_COUNT        REG_ALIGN(0x310d)

/* SAO / output */
#define HEVC_SAO_CTRL0               REG_ALIGN(0x3601)
#define HEVC_SAO_CTRL1               REG_ALIGN(0x3602)
#define HEVC_SAO_CTRL9               REG_ALIGN(0x362d)
#define HEVC_SAO_Y_START_ADDR        REG_ALIGN(0x360b)
#define HEVC_SAO_Y_LENGTH            REG_ALIGN(0x360c)
#define HEVC_SAO_C_START_ADDR        REG_ALIGN(0x360d)
#define HEVC_SAO_C_LENGTH            REG_ALIGN(0x360e)
#define HEVC_SAO_Y_WPTR              REG_ALIGN(0x360f)
#define HEVC_SAO_C_WPTR              REG_ALIGN(0x3610)
#define HEVC_CM_BODY_START_ADDR      REG_ALIGN(0x3626)
#define HEVC_CM_HEADER_START_ADDR    REG_ALIGN(0x3628)
#define HEVCD_IPP_AXIIF_CONFIG       REG_ALIGN(0x340b)
#define HEVC_FGS_TABLE_START         REG_ALIGN(0x3666)
#define HEVC_FGS_TABLE_LENGTH        REG_ALIGN(0x3667)

/* Deblock / CDEF */
#define HEVC_DBLK_CFG9               REG_ALIGN(0x3509)
#define HEVC_DBLK_CFGA               REG_ALIGN(0x350a)
#define HEVC_DBLK_CFGB               REG_ALIGN(0x350b)
#define HEVC_DBLK_CDEF0              REG_ALIGN(0x3515)
#define HEVC_DBLK_CDEF1              REG_ALIGN(0x3516)
#define HEVC_DBLK_UPS1               REG_ALIGN(0x351c)
#define HEVC_DBLK_UPS2               REG_ALIGN(0x351d)
#define HEVC_DBLK_UPS3               REG_ALIGN(0x351e)
#define HEVC_DBLK_UPS4               REG_ALIGN(0x351f)
#define HEVC_DBLK_UPS5               REG_ALIGN(0x3520)
#define AV1_UPSCALE_X0_QN            REG_ALIGN(0x316e)
#define AV1_UPSCALE_STEP_QN          REG_ALIGN(0x316f)
#define HEVC_DBLK_DBLK0              REG_ALIGN(0x3523)
#define HEVC_DBLK_DBLK1              REG_ALIGN(0x3524)
#define HEVC_DBLK_DBLK2              REG_ALIGN(0x3525)

/* AV1-specific */
#define AV1_GMC_PARAM_BUFF_ADDR      REG_ALIGN(0x316d)
#define AV1_QUANT_WR                 REG_ALIGN(0x3146)
#define AV1_SEG_W_ADDR               REG_ALIGN(0x3165)
#define AV1_SEG_R_ADDR               REG_ALIGN(0x3166)
#define AOM_AV1_CDF_BUFFER_W         HEVC_ASSIST_SCRATCH_8
#define AOM_AV1_CDF_BUFFER_R         HEVC_ASSIST_SCRATCH_9
#define AOM_AV1_SEGMENT_FEATURE      AV1_QUANT_WR
#define AV1D_MPP_REFINFO_TBL_ACCCONFIG REG_ALIGN(0x3442)
#define AV1D_MPP_REFINFO_DATA          REG_ALIGN(0x3443)
#define AV1_REF_NO_SCALE             BIT(14)

/* Amlogic's endian presets, from vav1.c */
#define HEVC_CONFIG_LITTLE_ENDIAN    ((0xff0 << 8) | 0xf)

int aml_av1_bringup(struct aml_vdec_hw *hw, u32 width, u32 height);
int aml_av1_feed(struct aml_vdec_hw *hw, const char *fw_name, u32 kick);
int aml_av1_feed_buf(struct aml_vdec_hw *hw, const void *data, size_t size,
		     u32 kick);
int aml_av1_config_picture(struct aml_vdec_hw *hw);
void aml_av1_dump_stream_state(struct aml_vdec_hw *hw);
void aml_av1_dump_ucode_output(struct aml_vdec_hw *hw);
void aml_av1_dump_params(struct aml_vdec_hw *hw);
u32 aml_av1_frame_type(struct aml_vdec_hw *hw);
void aml_av1_frame_done(struct aml_vdec_hw *hw);
void aml_av1_restore_refs(struct aml_vdec_hw *hw);
void aml_av1_dump_output(struct aml_vdec_hw *hw);
int aml_av1_save_nv12(struct aml_vdec_hw *hw, const char *path, bool append);

/*
 * Indices into the unscrambled RPM block, counted from union param_u in
 * av1_global.h (INTER_REFS_PER_FRAME 7, REF_FRAMES 8).
 */
#define AV1_RPM_PROFILE              0
#define AV1_RPM_ORDER_HINT_BITS_M1   9
#define AV1_RPM_ENABLE_ORDER_HINT   10
#define AV1_RPM_ALLOW_REF_FRAME_MVS 29
#define AV1_RPM_REF_ORDER_HINT0     48
#define AV1_RPM_MAX_FRAME_WIDTH      4
#define AV1_RPM_MAX_FRAME_HEIGHT     5
#define AV1_RPM_FRAME_TYPE          14
#define AV1_RPM_REFRESH_FRAME_FLAGS 17
#define AV1_RPM_ORDER_HINT          21
#define AV1_RPM_PRIMARY_REF_FRAME   22
#define AV1_PRIMARY_REF_NONE         7
#define AV1_RPM_REMAPPED_REF_IDX0   34
#define AV1_RPM_SHOW_FRAME          15
#define AV1_RPM_REFERENCE_MODE      28
#define AV1_RPM_SHOW_EXISTING_FRAME 13
#define AV1_RPM_EXISTING_FRAME_IDX  33
#define AV1_RPM_FRAME_WIDTH         24
#define AV1_RPM_FRAME_HEIGHT        27
#define AV1_RPM_BIT_DEPTH           56
#define AV1_RPM_SEQ_FLAGS           57
#define AV1_RPM_LF_SHARPNESS        60
#define AV1_RPM_LF_MODE_REF_DELTA   61
#define AV1_RPM_LF_REF_DELTAS_0     62
#define AV1_RPM_LF_MODE_DELTAS_0    70
#define AV1_RPM_LF_LEVEL_0          72
#define AV1_RPM_LF_LEVEL_1          73
#define AV1_RPM_LF_LEVEL_U          74
#define AV1_RPM_LF_LEVEL_V          75
#define AV1_RPM_SEGMENTATION_EN     76
#define AV1_RPM_COUNT              128
void aml_av1_teardown(struct aml_vdec_hw *hw);

#define AV1_TIMEOUT_MS 1000

/* Sanity bounds on a parsed picture size, see aml_av1_config_picture(). */
#define AV1_MIN_DIM 16
#define AV1_MAX_DIM 4096

/* Secure microcode load: AV1 in MMU mode, on the HEVC core. */
#define AV1_FW_FORMAT_MMU  0x4156314d	/* 'M1VA' */
#define AV1_FW_CORE_HEVC   2

int aml_av1_init(void *priv);
void aml_av1_exit(void *priv);
int aml_av1_dec_run(void *priv);
bool aml_av1_have_sequence(void);
int aml_av1_feed_frame(struct aml_vdec_hw *hw, const void *data, size_t size);
bool aml_av1_set_sequence(const void *ctrl);
bool av1_buf_has_sequence(const void *data, size_t size);

#endif
