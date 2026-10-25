// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */

#include "aml_vdec_platform.h"
#include "aml_vdec_hw.h"
#include "h264.h"
#include "av1.h"
#include "vp9.h"
#include "hevc.h"
#include "mpeg12.h"
#include "mjpeg.h"
#include "mpeg4.h"

static struct aml_video_fmt aml_s4_video_formats[] = {
	{
		.name = "H.264",
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_H264,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_1080P_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_1080P_MAX_H, 2},
	},
	{
		.name = "AV1",
		.fourcc = V4L2_PIX_FMT_AV1_FRAME,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_AV1,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "VP9",
		.fourcc = V4L2_PIX_FMT_VP9_FRAME,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_VP9,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "HEVC",
		.fourcc = V4L2_PIX_FMT_HEVC_SLICE,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_HEVC,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "MPEG-2",
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_MPEG2,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_1080P_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_1080P_MAX_H, 2},
	},
	{
		.name = "MPEG-4",
		.fourcc = V4L2_PIX_FMT_MPEG4,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_MPEG4,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_1080P_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_1080P_MAX_H, 2},
	},
	{
		.name = "JPEG",
		.fourcc = V4L2_PIX_FMT_JPEG,
		.type = AML_FMT_DEC,
		.align = 64,
		.is_10_bit_support = 0,
		.codec_type = CODEC_TYPE_MJPEG,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_1080P_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_1080P_MAX_H, 2},
	},
	{
		.name = "NV21M",
		.fourcc = V4L2_PIX_FMT_NV21M,
		.type = AML_FMT_FRAME,
		.align = 64,
		.codec_type = CODEC_TYPE_FRAME,
		.num_planes = 2,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "NV21",
		.fourcc = V4L2_PIX_FMT_NV21,
		.type = AML_FMT_FRAME,
		.align = 64,
		.codec_type = CODEC_TYPE_FRAME,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "NV12M",
		.fourcc = V4L2_PIX_FMT_NV12M,
		.type = AML_FMT_FRAME,
		.align = 64,
		.codec_type = CODEC_TYPE_FRAME,
		.num_planes = 2,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},

	},
	{
		/* planar 4:2:0, only what the MJPEG microcode writes */
		.name = "YUV420",
		.fourcc = V4L2_PIX_FMT_YUV420,
		.type = AML_FMT_FRAME,
		.align = 64,
		.codec_type = CODEC_TYPE_FRAME,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
	{
		.name = "NV12",
		.fourcc = V4L2_PIX_FMT_NV12,
		.type = AML_FMT_FRAME,
		.align = 64,
		.codec_type = CODEC_TYPE_FRAME,
		.num_planes = 1,
		.stepwise = {AML_VDEC_MIN_W, AML_VDEC_4K_MAX_W, 2,
			AML_VDEC_MIN_H, AML_VDEC_4K_MAX_H, 2},
	},
};

const struct aml_codec_ops aml_S4_dec_ops[] = {
	[CODEC_TYPE_H264] = {
		.init = aml_h264_init,
		.exit = aml_h264_exit,
		.run = aml_h264_dec_run,
	},
	[CODEC_TYPE_AV1] = {
		.init = aml_av1_init,
		.exit = aml_av1_exit,
		.run = aml_av1_dec_run,
	},
	[CODEC_TYPE_VP9] = {
		.init = aml_vp9_init,
		.exit = aml_vp9_exit,
		.run = aml_vp9_dec_run,
	},
	[CODEC_TYPE_HEVC] = {
		.init = aml_hevc_init,
		.exit = aml_hevc_exit,
		.run = aml_hevc_dec_run,
	},
	[CODEC_TYPE_MPEG2] = {
		.init = aml_mpeg12_init,
		.exit = aml_mpeg12_exit,
		.run = aml_mpeg12_dec_run,
	},
	[CODEC_TYPE_MJPEG] = {
		.init = aml_mjpeg_init,
		.exit = aml_mjpeg_exit,
		.run = aml_mjpeg_dec_run,
	},
	[CODEC_TYPE_MPEG4] = {
		.init = aml_mpeg4_init,
		.exit = aml_mpeg4_exit,
		.run = aml_mpeg4_dec_run,
	},
};

const struct aml_dev_platform_data aml_vdec_s4_pdata = {
	.codec_ops = aml_S4_dec_ops,
	.dec_fmt = aml_s4_video_formats,
	.num_fmts = ARRAY_SIZE(aml_s4_video_formats),
	.power_type = AML_PM_PD,
	.req_hw_resource = dev_request_hw_resources,
	.destroy_hw_resource = dev_destroy_hw_resources,
};

