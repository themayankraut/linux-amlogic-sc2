/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * MPEG-4 Part 2 decoding on the Amlogic legacy VDEC core.
 */

#ifndef _AML_MPEG4_H_
#define _AML_MPEG4_H_

/* Scratch register meanings for the mpeg4 microcode (vmpeg4_multi.c). */
#define MP4_REF0		AV_SCRATCH_1
#define MP4_REF1		AV_SCRATCH_2
#define MP4_RATE		AV_SCRATCH_3
#define MP4_PIC_RATIO		AV_SCRATCH_5
#define MP4_ERR_COUNT		AV_SCRATCH_6
#define MP4_PIC_WH		AV_SCRATCH_7
#define MP4_INPUT		AV_SCRATCH_8
#define MP4_BUFFEROUT		AV_SCRATCH_9
#define MP4_NOT_CODED_CNT	AV_SCRATCH_A
#define MP4_VOP_TIME_INC	AV_SCRATCH_B
#define MP4_OFFSET_REG		AV_SCRATCH_C
#define MP4_VOS_INFO		AV_SCRATCH_D
#define MP4_SYS_RATE		AV_SCRATCH_E
#define MP4_MEM_OFFSET		AV_SCRATCH_F
#define MP4_PIC_INFO		AV_SCRATCH_H	/* 1: size report */
#define MP4_STOP_POS		AV_SCRATCH_K
#define MP4_DEBUG		AV_SCRATCH_M

#define MP4_BUFFEROUT_IDLE	0x10000
#define MP4_BUFFEROUT_NEED_DATA	2

#define MPEG1_2_REG		REG_ALIGN(0x0c01)
#define PIC_HEAD_INFO		REG_ALIGN(0x0c03)
/* from the vendor kernel's dos_regs.h */
#define SLICE_QP		REG_ALIGN(0x0c0a)
#define RESYNC_MARKER_LENGTH	REG_ALIGN(0x0c0e)
#define DC_AC_CTRL		REG_ALIGN(0x0e05)
#define RV_AI_MB_COUNT		REG_ALIGN(0x0e0c)
#define IQIDCT_CONTROL		REG_ALIGN(0x0e0e)

#define MPEG4_WORKSPACE_SIZE	(12 * SZ_64K)

/*
 * Driver control: the capture timestamps of the forward and backward
 * reference (s64[2], 0 = none).  There is no MPEG-4 Part 2 stateless uAPI.
 */
#define V4L2_CID_AML_MPEG4_REFS	(V4L2_CID_USER_BASE + 0x1f00)

int aml_mpeg4_init(void *priv);
void aml_mpeg4_exit(void *priv);
int aml_mpeg4_dec_run(void *priv);

#endif
