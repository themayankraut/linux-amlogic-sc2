// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */

#include <media/v4l2-mem2mem.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "aml_vdec.h"
#include "aml_vdec_hw.h"
#include "aml_vdec_platform.h"
#include "aml_vdec_tee_fw.h"
#include "mpeg4.h"
#include "hevc.h"

#define VCODEC_DRV_NAME "aml-vdec-drv"

/*
 * The optional HEVC SPS RPS arrays count as given once the client has set
 * them: their default (one zeroed set) looks like real data, so presence
 * cannot be told from the value.  Handler setup at open time calls this with
 * has_changed false.
 */
static int aml_vdec_hevc_ext_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct aml_vdec_ctx *ctx = ctrl_to_dec_ctx(ctrl->handler);

	if (ctrl->id == V4L2_CID_STATELESS_HEVC_EXT_SPS_ST_RPS)
		ctx->hevc_ext_st_rps |= ctrl->has_changed;
	else if (ctrl->id == V4L2_CID_STATELESS_HEVC_EXT_SPS_LT_RPS)
		ctx->hevc_ext_lt_rps |= ctrl->has_changed;
	return 0;
}

static const struct v4l2_ctrl_ops aml_vdec_hevc_ext_ops = {
	.s_ctrl = aml_vdec_hevc_ext_s_ctrl,
};

static const struct aml_vdec_v4l2_ctrl controls[] = {
	{
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_SPS,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_PPS,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_SCALING_MATRIX,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
			.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
			.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
			.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_START_CODE,
			.min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
			.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
			.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		},
	}, {
		.codec_type = CODEC_TYPE_H264,
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
			.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
		},
	}, {
		.codec_type = CODEC_TYPE_AV1,
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
		},
	}, {
		.codec_type = CODEC_TYPE_AV1,
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_FRAME,
		},
	}, {
		.codec_type = CODEC_TYPE_AV1,
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
			.dims = { V4L2_AV1_MAX_TILE_COUNT },
		},
	}, {
		.codec_type = CODEC_TYPE_AV1,
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
		},
	}, {
		.codec_type = CODEC_TYPE_VP9,
		.cfg = {
			.id = V4L2_CID_STATELESS_VP9_FRAME,
		},
	}, {
		.codec_type = CODEC_TYPE_VP9,
		.cfg = {
			.id = V4L2_CID_STATELESS_VP9_COMPRESSED_HDR,
		},
	}, {
		.codec_type = CODEC_TYPE_MPEG2,
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_SEQUENCE,
		},
	}, {
		.codec_type = CODEC_TYPE_MPEG2,
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_PICTURE,
		},
	}, {
		.codec_type = CODEC_TYPE_MPEG2,
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_QUANTISATION,
		},
	}, {
		.codec_type = CODEC_TYPE_MPEG4,
		.cfg = {
			.id = V4L2_CID_AML_MPEG4_REFS,
			.name = "MPEG-4 Reference Timestamps",
			.type = V4L2_CTRL_TYPE_INTEGER64,
			.min = 0,
			.max = S64_MAX,
			.step = 1,
			.dims = { 2 },
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SPS,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_PPS,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
			.dims = { 600 },
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
			.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
			.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
			.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_START_CODE,
			.min = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
			.def = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
			.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_EXT_SPS_ST_RPS,
			.ops = &aml_vdec_hevc_ext_ops,
			.dims = { AML_HEVC_MAX_ST_RPS },
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_EXT_SPS_LT_RPS,
			.ops = &aml_vdec_hevc_ext_ops,
			.dims = { AML_HEVC_MAX_LT_RPS },
		},
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.cfg = {
			.id = V4L2_CID_AML_HEVC_REFS,
			.name = "HEVC Reference Lists",
			.type = V4L2_CTRL_TYPE_INTEGER,
			.min = S32_MIN,
			.max = S32_MAX,
			.step = 1,
			.dims = { AML_HEVC_REFS_LEN },
		},
	}
};

static const struct aml_dec_type dec_type_name[] = {
	{
		.codec_type = CODEC_TYPE_H264,
		.name = "H264",
	}, {
		.codec_type = CODEC_TYPE_AV1,
		.name = "AV1",
	}, {
		.codec_type = CODEC_TYPE_VP9,
		.name = "VP9",
	}, {
		.codec_type = CODEC_TYPE_HEVC,
		.name = "HEVC",
	}, {
		.codec_type = CODEC_TYPE_MPEG2,
		.name = "MPEG2",
	}, {
		.codec_type = CODEC_TYPE_MJPEG,
		.name = "MJPEG",
	}, {
		.codec_type = CODEC_TYPE_MPEG4,
		.name = "MPEG4",
	},
};

static const char *dec_type_to_name(unsigned int type)
{
	int i;
	int size = ARRAY_SIZE(dec_type_name);

	for (i = 0; i < size; i++) {
		if (dec_type_name[i].codec_type == type)
			return dec_type_name[i].name;
	}

	return "ERR";
}

int aml_vdec_ctrls_setup(struct aml_vdec_ctx *ctx)
{
	int i;
	int ctrls_size = ARRAY_SIZE(controls);

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, ctrls_size);
	for (i = 0; i < ctrls_size; i++) {
		v4l2_ctrl_new_custom(&ctx->ctrl_handler, &controls[i].cfg, NULL);
		if (ctx->ctrl_handler.error) {
			dev_info(&ctx->dev->plat_dev->dev, "add ctrl for (%d) failed%d\n",
				 controls[i].cfg.id, ctx->ctrl_handler.error);
			v4l2_ctrl_handler_free(&ctx->ctrl_handler);
			return ctx->ctrl_handler.error;
		}
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	return v4l2_ctrl_handler_setup(&ctx->ctrl_handler);
}

static bool aml_vdec_is_jpeg(struct aml_vdec_ctx *ctx);
static int vdec_try_fmt_mp(struct aml_vdec_ctx *ctx, enum v4l2_buf_type type,
			   struct v4l2_pix_format_mplane *pix_mp);

static void aml_vdec_queue_event(struct aml_vdec_ctx *ctx, u32 type)
{
	struct v4l2_event ev = { .type = type };

	if (type == V4L2_EVENT_SOURCE_CHANGE)
		ev.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
	v4l2_event_queue_fh(&ctx->fh, &ev);
}

/*
 * The end of a JPEG job, with jpeg_lock held: the OUTPUT buffer that a
 * V4L2_DEC_CMD_STOP found last ends the drain.  Its CAPTURE buffer goes
 * back with V4L2_BUF_FLAG_LAST, and V4L2_EVENT_EOS follows.
 */
void aml_vdec_jpeg_job_end(struct aml_vdec_ctx *ctx,
			   struct vb2_v4l2_buffer *src,
			   struct vb2_v4l2_buffer *dst)
{
	lockdep_assert_held(&ctx->jpeg_lock);

	if (!src || !dst ||
	    !v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src))
		return;
	dst->flags |= V4L2_BUF_FLAG_LAST;
	v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
	aml_vdec_queue_event(ctx, V4L2_EVENT_EOS);
}

/*
 * A JPEG stream says how large its pictures are in each frame header, and a
 * stateful client learns it from the driver.  Look at @vb: when its size
 * differs from the visible area, make the CAPTURE format describe the new
 * picture, queue V4L2_EVENT_SOURCE_CHANGE and hold the jobs back until the
 * client has restarted the CAPTURE queue.  With @running, @vb heads a job:
 * that job's CAPTURE buffer goes back empty with V4L2_BUF_FLAG_LAST, which
 * tells the client the buffers of the old size are drained.  A picture the
 * microcode cannot decode changes nothing here; decoding it fails.
 */
static bool aml_vdec_jpeg_src_change(struct aml_vdec_ctx *ctx,
				     struct vb2_buffer *vb, bool running)
{
	struct v4l2_pix_format_mplane cap;
	const u8 *data = vb2_plane_vaddr(vb, 0);
	u32 w, h;

	if (!data || aml_mjpeg_parse(data, vb2_get_plane_payload(vb, 0), &w, &h))
		return false;
	if (w == ctx->visible_width && h == ctx->visible_height)
		return false;

	dev_dbg(&ctx->dev->plat_dev->dev, "mjpeg: picture size %ux%u -> %ux%u\n",
		ctx->visible_width, ctx->visible_height, w, h);
	cap = ctx->pix_fmt[AML_FMT_DST];
	cap.width = w;
	cap.height = h;
	vdec_try_fmt_mp(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, &cap);
	ctx->pix_fmt[AML_FMT_DST] = cap;
	ctx->visible_width = min(w, cap.width);
	ctx->visible_height = min(h, cap.height);
	WRITE_ONCE(ctx->jpeg_src_change, true);

	if (running) {
		struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (dst)
			v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, dst);
	}
	aml_vdec_queue_event(ctx, V4L2_EVENT_SOURCE_CHANGE);
	return true;
}

static int m2mops_vdec_job_ready(void *m2m_priv)
{
	struct aml_vdec_ctx *ctx = m2m_priv;

	return !READ_ONCE(ctx->jpeg_src_change);
}

static void aml_vdec_run_job(struct aml_vdec_ctx *ctx)
{
	struct aml_vdec_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct media_request *src_req;
	int ret = 0;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	dev_dbg(&dev->plat_dev->dev, "device run : src buf : %d dst buf %d\n",
		src_buf->vb2_buf.index, dst_buf->vb2_buf.index);
	if (WARN_ON_ONCE(!ctx->codec_ops->run))
		goto err_cancel_job;

	if (aml_vdec_is_jpeg(ctx)) {
		bool changed;

		mutex_lock(&ctx->jpeg_lock);
		changed = aml_vdec_jpeg_src_change(ctx, &src_buf->vb2_buf, true);
		mutex_unlock(&ctx->jpeg_lock);
		if (changed) {
			v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
			return;
		}
	}

	src_req = src_buf->vb2_buf.req_obj.req;
	if (src_req)
		v4l2_ctrl_request_setup(src_req, &ctx->ctrl_handler);
	dos_enable(dev->dec_hw);
	/* incase of bus hang in stop_streaming */
	ctx->dos_clk_en = 1;

	if (ctx->curr_dec_type == CODEC_TYPE_H264 ||
	    ctx->curr_dec_type == CODEC_TYPE_MPEG2 ||
	    ctx->curr_dec_type == CODEC_TYPE_MJPEG ||
	    ctx->curr_dec_type == CODEC_TYPE_MPEG4)
		aml_vdec_reset_core(dev->dec_hw);

	if (load_firmware(dev->dec_hw, ctx->curr_dec_type) < 0)
		goto err_cancel_job;

	/*
	 * Before the job starts: the codecs finish it from their interrupt
	 * handlers, and once the buffers are done the client may dequeue
	 * the CAPTURE buffer, and requeue and refill the OUTPUT one, before
	 * run() has returned here.  MJPEG copies it itself.
	 */
	if (ctx->curr_dec_type != CODEC_TYPE_MJPEG)
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf);

	ctx->job_finished = false;
	ret = ctx->codec_ops->run(ctx);

	/*
	 * AV1 completes the request itself, in its interrupt handler, before
	 * the buffer is done - by the time run() returns here the job has
	 * already finished and the request with it.
	 */
	if (src_req && ctx->curr_dec_type != CODEC_TYPE_AV1 &&
	    ctx->curr_dec_type != CODEC_TYPE_VP9 &&
	    ctx->curr_dec_type != CODEC_TYPE_HEVC &&
	    ctx->curr_dec_type != CODEC_TYPE_MJPEG)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);
	/*
	 * Only cancel a job that is still running: a codec that finished it in
	 * its own interrupt handler must not finish it twice.
	 */
	if (ret < 0 && !ctx->job_finished)
		goto err_cancel_job;

	return;

err_cancel_job:
	/* a failed job may have left the core unusable: reload its microcode */
	dev->dec_hw->vdec_fw = 0;
	/*
	 * Whatever went wrong, the request must not be left incomplete or the
	 * client waits for it forever.  AV1 completes it in its own done path
	 * on success, so this only covers the paths that never got there.
	 */
	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);
	if (aml_vdec_is_jpeg(ctx)) {
		mutex_lock(&ctx->jpeg_lock);
		aml_vdec_jpeg_job_end(ctx, src_buf, dst_buf);
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		mutex_unlock(&ctx->jpeg_lock);
		return;
	}
	v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx,
					 VB2_BUF_STATE_ERROR);
}

void aml_vdec_run_work(struct work_struct *work)
{
	struct aml_vdec_dev *dev = container_of(work, struct aml_vdec_dev,
						run_work);

	aml_vdec_run_job(READ_ONCE(dev->run_ctx));
}

/*
 * v4l2-mem2mem calls this from the ioctl that made a job ready - the
 * client's MEDIA_REQUEST_IOC_QUEUE or QBUF - whenever the device is idle,
 * and a job waits for the hardware to finish the picture.  Run there, it
 * held the client in that ioctl for the whole decode, so the client could
 * not parse, queue or hand on pictures meanwhile and every picture cost the
 * decode time plus all of the client's own work.  Hand the job to the
 * driver's ordered workqueue instead: jobs still run one at a time and in
 * order, and the next one starts as soon as the previous has finished.
 */
static void m2mops_vdec_device_run(void *m2m_priv)
{
	struct aml_vdec_ctx *ctx = m2m_priv;
	struct aml_vdec_dev *dev = ctx->dev;

	WRITE_ONCE(dev->run_ctx, ctx);
	queue_work(dev->run_wq, &dev->run_work);
}

const struct v4l2_m2m_ops aml_vdec_m2m_ops = {
	.device_run = m2mops_vdec_device_run,
	.job_ready = m2mops_vdec_job_ready,
};

static int vidioc_vdec_querycap(struct file *file, void *priv,
				struct v4l2_capability *cap)
{
	strscpy(cap->driver, VCODEC_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "platform:" VCODEC_DRV_NAME, sizeof(cap->card));

	return 0;
}

static bool aml_vdec_is_jpeg(struct aml_vdec_ctx *ctx)
{
	return ctx->dec_fmt[AML_FMT_SRC].fourcc == V4L2_PIX_FMT_JPEG;
}

static int vidioc_vdec_enum_fmt(struct aml_vdec_ctx *ctx,
				struct v4l2_fmtdesc *f, bool is_output)
{
	struct aml_vdec_dev *dev = ctx->dev;
	const struct aml_video_fmt *fmt;
	int i = 0, j = 0;

	for (; i < dev->pvdec_data->num_fmts; i++) {
		fmt = &dev->pvdec_data->dec_fmt[i];
		if (is_output && fmt->type != AML_FMT_DEC)
			continue;
		if (!is_output && fmt->type != AML_FMT_FRAME)
			continue;
		/* The JPEG microcode writes planar 4:2:0 only. */
		if (!is_output && aml_vdec_is_jpeg(ctx) &&
		    fmt->fourcc != V4L2_PIX_FMT_YUV420)
			continue;

		if (j == f->index) {
			f->pixelformat = fmt->fourcc;
			strscpy(f->description, fmt->name,
				sizeof(f->description));
			return 0;
		}
		++j;
	}
	return -EINVAL;
}

static const struct aml_video_fmt *aml_vdec_get_video_fmt(struct aml_vdec_dev
							  *dev, u32 format)
{
	const struct aml_video_fmt *fmt;
	unsigned int k;

	for (k = 0; k < dev->pvdec_data->num_fmts; k++) {
		fmt = &dev->pvdec_data->dec_fmt[k];
		if (fmt->fourcc == format)
			return fmt;
	}

	return NULL;
}

static int aml_vdec_init_dec_inst(struct aml_vdec_ctx *ctx)
{
	struct aml_vdec_dev *dev = ctx->dev;
	struct aml_video_fmt *fmt_out = &ctx->dec_fmt[AML_FMT_SRC];
	int ret = -1;

	ctx->codec_ops = &dev->pvdec_data->codec_ops[fmt_out->codec_type];
	if (ctx->codec_ops->init) {
		ret = ctx->codec_ops->init(ctx);
		if (ret < 0)
			return ret;
	}
	ctx->curr_dec_type = fmt_out->codec_type;
	dev_dbg(&dev->plat_dev->dev, "%s set curr_dec_type %s\n",
		__func__, dec_type_to_name(ctx->curr_dec_type));

	return ret;
}

static void set_pic_info(struct aml_vdec_ctx *ctx,
			 struct v4l2_pix_format_mplane *pix_mp,
			 enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		ctx->pic_info.output_pix_fmt = pix_mp->pixelformat;
		ctx->pic_info.coded_width = ALIGN(pix_mp->width, 64);
		ctx->pic_info.coded_height = ALIGN(pix_mp->height, 64);
		ctx->pic_info.fb_size[0] =
		    ctx->pic_info.coded_width * ctx->pic_info.coded_height;
		ctx->pic_info.fb_size[1] = ctx->pic_info.fb_size[0] / 2;
		ctx->pic_info.plane_num = 1;
	}
}

static int vidioc_vdec_enum_framesizes(struct file *file, void *priv,
				       struct v4l2_frmsizeenum *fsize)
{
	const struct aml_video_fmt *fmt;
	struct aml_vdec_dev *dev = video_drvdata(file);

	if (fsize->index != 0)
		return -EINVAL;

	fmt = aml_vdec_get_video_fmt(dev, fsize->pixel_format);
	if (!fmt)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = fmt->stepwise;

	return 0;
}

/*
 * Height alignment of the decoded picture in a CAPTURE buffer.  The
 * double-write unit of the HEVC core writes the picture at its own height,
 * with the chroma plane wherever it is pointed, so the buffer can be as
 * tall as the picture.  A client then finds the chroma plane where a
 * buffer of the picture's height has it, and need not copy the picture
 * out.  The canvas-based VDEC_1 paths write in macroblock rows and keep
 * the full alignment.
 */
static u32 vdec_cap_height_align(struct aml_vdec_ctx *ctx)
{
	switch (ctx->dec_fmt[AML_FMT_SRC].codec_type) {
	case CODEC_TYPE_HEVC:
	case CODEC_TYPE_VP9:
	case CODEC_TYPE_AV1:
		return 2;
	case CODEC_TYPE_MJPEG:
		/*
		 * The JPEG microcode writes whole 4:2:0 MCU rows, 16 lines,
		 * into Y, U and V canvases that start where an I420 buffer of
		 * the format's height has its planes (mjpeg_canvas_setup()).
		 */
		return 16;
	default:
		return ctx->dev->pvdec_data->dec_fmt->align;
	}
}

/*
 * A JPEG picture is full-range BT.601 YCbCr, but the microcode scales it to
 * limited range as it decodes, so the CAPTURE side reports BT.601 YCbCr in
 * limited range, with the sRGB primaries and transfer function of JFIF.
 * The compressed OUTPUT side keeps the defaults instead of
 * taking whatever the client sets: GStreamer's v4l2jpegdec asks for every
 * colour space in turn, and lists each one the driver accepts as a
 * colorimetry its sink pad takes - which then misses the "1:0:0:0" that
 * jpegparse puts in its caps, and nothing links.  A format that keeps the
 * defaults puts no colorimetry restriction in the sink caps at all.
 */
static void vdec_jpeg_colorimetry(enum v4l2_buf_type type,
				  struct v4l2_pix_format_mplane *pix_mp)
{
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		pix_mp->colorspace = V4L2_COLORSPACE_DEFAULT;
		pix_mp->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix_mp->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix_mp->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	} else {
		pix_mp->colorspace = V4L2_COLORSPACE_SRGB;
		pix_mp->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix_mp->quantization = V4L2_QUANTIZATION_LIM_RANGE;
		pix_mp->xfer_func = V4L2_XFER_FUNC_SRGB;
	}
}

static int vdec_try_fmt_mp(struct aml_vdec_ctx *ctx, enum v4l2_buf_type type,
			   struct v4l2_pix_format_mplane *pix_mp)
{
	const struct aml_video_fmt *dec_fmt;
	int i, align;
	bool jpeg;

	/*
	 * An OUTPUT format is tried as asked for when the decoder has it, not
	 * replaced by the one that is set: TRY_FMT must not change the state,
	 * and a client that probes a format with one v4l2_format, as
	 * GStreamer does, would otherwise try the set format from the second
	 * call on.
	 */
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		dec_fmt = aml_vdec_get_video_fmt(ctx->dev, pix_mp->pixelformat);
		if (!dec_fmt || dec_fmt->type != AML_FMT_DEC)
			dec_fmt = &ctx->dec_fmt[AML_FMT_SRC];
		jpeg = dec_fmt->fourcc == V4L2_PIX_FMT_JPEG;
	} else {
		dec_fmt = &ctx->dec_fmt[AML_FMT_DST];
		jpeg = aml_vdec_is_jpeg(ctx);
	}

	pix_mp->field = V4L2_FIELD_NONE;

	if (V4L2_TYPE_IS_OUTPUT(type)) {
		pix_mp->num_planes = dec_fmt->num_planes;
		pix_mp->pixelformat = dec_fmt->fourcc;
	}

	align = ctx->dev->pvdec_data->dec_fmt->align;
	if (V4L2_TYPE_IS_OUTPUT(type))
		pix_mp->height = ALIGN(pix_mp->height, align);
	else
		pix_mp->height = ALIGN(pix_mp->height, vdec_cap_height_align(ctx));
	pix_mp->width = ALIGN(pix_mp->width, align);

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
				       &dec_fmt->stepwise);

	/*
	 * The bitstream buffer has to be sized from the dimensions the driver
	 * settled on, not the ones userspace asked for: a client that
	 * negotiates before it knows the picture size passes zeroes, and
	 * sizing from those gives a zero-length buffer that no pool can
	 * allocate.  AV1 also gets a floor, because a single temporal unit -
	 * a key frame in particular - can be larger than a raw frame of the
	 * same nominal size once the picture is small.
	 */
	if (V4L2_TYPE_IS_OUTPUT(type) && !pix_mp->plane_fmt[0].sizeimage) {
		/*
		 * The size of a raw picture is no bound on a compressed one,
		 * only a generous guess, and at 4K it costs 12 MiB of CMA
		 * per buffer.  Cap the default; a client that expects
		 * larger pictures sets the size itself.
		 */
		u32 size = min_t(u32, (pix_mp->height * pix_mp->width * 3) / 2,
			       AML_VDEC_MAX_BITSTREAM_SIZE);

		if ((dec_fmt->fourcc == V4L2_PIX_FMT_AV1_FRAME ||
		     dec_fmt->fourcc == V4L2_PIX_FMT_VP9_FRAME ||
		     dec_fmt->fourcc == V4L2_PIX_FMT_HEVC_SLICE) &&
		    size < SZ_1M)
			size = SZ_1M;
		pix_mp->plane_fmt[0].sizeimage = size;
	}
	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s type %d four_cc %d pix_mp->width %d pix_mp->height %d\n",
		__func__, type, dec_fmt->fourcc, pix_mp->width, pix_mp->height);

	v4l2_fill_pixfmt_mp(pix_mp, dec_fmt->fourcc, pix_mp->width,
			    pix_mp->height);

	for (i = 0; i < pix_mp->num_planes; i++)
		memset(&pix_mp->plane_fmt[i].reserved[0], 0x0,
		       sizeof(pix_mp->plane_fmt[0].reserved));

	memset(pix_mp->reserved, 0x0, sizeof(pix_mp->reserved));
	pix_mp->flags = 0;
	if (jpeg)
		vdec_jpeg_colorimetry(type, pix_mp);

	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s type %d fmt %d num_plane %d sizeimage0 %d sizeimage1 %d\n",
		__func__, type, pix_mp->pixelformat, pix_mp->num_planes,
		pix_mp->plane_fmt[0].sizeimage, pix_mp->plane_fmt[1].sizeimage);

	return 0;
}

static int vdec_s_fmt_output(struct aml_vdec_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct v4l2_pix_format_mplane cap;
	const struct aml_video_fmt *out_fmt;
	u32 width = pix_mp->width, height = pix_mp->height;
	struct vb2_queue *vq;
	int ret;

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (vb2_is_busy(vq) &&
	    pix_mp->pixelformat != ctx->pix_fmt[AML_FMT_SRC].pixelformat)
		return -EBUSY;

	out_fmt = aml_vdec_get_video_fmt(ctx->dev, pix_mp->pixelformat);
	if (out_fmt)
		ctx->dec_fmt[AML_FMT_SRC] = *out_fmt;
	else
		dev_dbg(&ctx->dev->plat_dev->dev,
			"%s fmt %d not supported, use default\n", __func__,
			pix_mp->pixelformat);

	ret = vdec_try_fmt_mp(ctx, f->type, pix_mp);
	set_pic_info(ctx, pix_mp, f->type);

	ctx->pix_fmt[AML_FMT_SRC] = *pix_mp;

	if (aml_vdec_is_jpeg(ctx)) {
		out_fmt = aml_vdec_get_video_fmt(ctx->dev, V4L2_PIX_FMT_YUV420);
		if (out_fmt)
			ctx->dec_fmt[AML_FMT_DST] = *out_fmt;
	}

	/*
	 * The CAPTURE format follows: the picture size the client gave,
	 * aligned as the codec's output path needs it, in the current
	 * CAPTURE pixel format.  It used to be a copy of the OUTPUT format,
	 * coded pixel format and all, until the client set its own.
	 */
	cap = ctx->pix_fmt[AML_FMT_DST];
	cap.width = width;
	cap.height = height;
	vdec_try_fmt_mp(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, &cap);
	ctx->pix_fmt[AML_FMT_DST] = cap;
	ctx->visible_width = min(width, cap.width);
	ctx->visible_height = min(height, cap.height);

	return ret;
}

static int vdec_s_fmt_capture(struct aml_vdec_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	const struct aml_video_fmt *cap_fmt;
	struct vb2_queue *vq;
	int ret;

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(vq))
		return -EBUSY;

	/* JPEG decodes to I420 only, whatever the client asks for */
	cap_fmt = aml_vdec_get_video_fmt(ctx->dev, aml_vdec_is_jpeg(ctx) ?
					 V4L2_PIX_FMT_YUV420 :
					 pix_mp->pixelformat);
	if (cap_fmt)
		ctx->dec_fmt[AML_FMT_DST] = *cap_fmt;
	else
		dev_dbg(&ctx->dev->plat_dev->dev,
			"%s fmt %d not supported, use default\n", __func__,
			pix_mp->pixelformat);

	ret = vdec_try_fmt_mp(ctx, f->type, pix_mp);

	ctx->pix_fmt[AML_FMT_DST] = *pix_mp;

	return ret;
}

static void reset_output_fmts(struct aml_vdec_ctx *ctx)
{
	struct aml_vdec_dev *dev = ctx->dev;
	const struct aml_video_fmt *out_fmt;
	struct v4l2_pix_format_mplane fmt;

	/* reset default output fmt to V4L2_PIX_FMT_H264_SLICE */
	out_fmt = aml_vdec_get_video_fmt(dev, V4L2_PIX_FMT_H264_SLICE);
	if (!out_fmt)
		return;

	ctx->dec_fmt[AML_FMT_SRC] = *out_fmt;

	memset(&fmt, 0, sizeof(struct v4l2_pix_format_mplane));

	fmt.height = out_fmt->stepwise.min_height;
	fmt.width = out_fmt->stepwise.min_width;
	/* reset bytesperline to 0 for output fmts */
	fmt.plane_fmt[0].bytesperline = 0;
	fmt.colorspace = V4L2_COLORSPACE_DEFAULT;
	fmt.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt.quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	vdec_try_fmt_mp(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, &fmt);

	ctx->pix_fmt[AML_FMT_SRC] = fmt;
}

static void reset_capture_fmts(struct aml_vdec_ctx *ctx)
{
	struct aml_vdec_dev *dev = ctx->dev;
	const struct aml_video_fmt *cap_fmt;
	struct v4l2_pix_format_mplane fmt;

	/* reset default output fmt to V4L2_PIX_FMT_NV12 */
	cap_fmt = aml_vdec_get_video_fmt(dev, V4L2_PIX_FMT_NV12);
	if (!cap_fmt)
		return;

	ctx->dec_fmt[AML_FMT_DST] = *cap_fmt;

	memset(&fmt, 0, sizeof(struct v4l2_pix_format_mplane));

	fmt.height = cap_fmt->stepwise.min_height;
	fmt.width = cap_fmt->stepwise.min_width;
	fmt.colorspace = V4L2_COLORSPACE_DEFAULT;
	fmt.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt.quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	vdec_try_fmt_mp(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, &fmt);

	ctx->pix_fmt[AML_FMT_DST] = fmt;
}

void aml_vdec_reset_fmts(struct aml_vdec_ctx *ctx)
{
	ctx->m2m_ctx->q_lock = &ctx->v4l2_intf_lock;
	reset_output_fmts(ctx);
	reset_capture_fmts(ctx);
}

static int vdec_g_fmt(struct aml_vdec_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		*pix_mp = ctx->pix_fmt[AML_FMT_SRC];
	else
		*pix_mp = ctx->pix_fmt[AML_FMT_DST];

	dev_dbg(&ctx->dev->plat_dev->dev,
		"%s fmt %d num planes %d\n", __func__, pix_mp->pixelformat,
		pix_mp->num_planes);

	return 0;
}

static int vidioc_try_fmt_cap_mplane(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	return vdec_try_fmt_mp(fh_to_dec_ctx(file), f->type, &f->fmt.pix_mp);
}

static int vidioc_try_fmt_out_mplane(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	return vdec_try_fmt_mp(fh_to_dec_ctx(file), f->type, &f->fmt.pix_mp);
}

static int vidioc_vdec_s_fmt_out_mplane(struct file *file, void *priv,
					struct v4l2_format *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vdec_s_fmt_output(ctx, f);
}

static int vidioc_vdec_s_fmt_cap_mplane(struct file *file, void *priv,
					struct v4l2_format *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vdec_s_fmt_capture(ctx, f);
}

static int vidioc_vdec_g_fmt_out_mplane(struct file *file, void *priv,
					struct v4l2_format *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vdec_g_fmt(ctx, f);
}

static int vidioc_vdec_g_fmt_cap_mplane(struct file *file, void *priv,
					struct v4l2_format *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vdec_g_fmt(ctx, f);
}

/*
 * The visible area of a decoded picture: the size the client set on the
 * OUTPUT queue.  The CAPTURE format can be larger, aligned up for the
 * hardware.
 */
static int vidioc_vdec_g_selection(struct file *file, void *priv,
				   struct v4l2_selection *s)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);
	struct v4l2_pix_format_mplane *cap = &ctx->pix_fmt[AML_FMT_DST];

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	s->r.left = 0;
	s->r.top = 0;
	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		s->r.width = ctx->visible_width ? : cap->width;
		s->r.height = ctx->visible_height ? : cap->height;
		break;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.width = cap->width;
		s->r.height = cap->height;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/*
 * Allocate cacheable CAPTURE buffers whether or not the client asks for
 * them with V4L2_MEMORY_FLAG_NON_COHERENT.  Coherent memory is mapped
 * uncached, and a client that reads decoded pictures with the CPU -
 * GStreamer writing them to a file, or copying them out to crop them -
 * reads them at a fraction of the speed.  The decoder writes these buffers
 * by DMA: vb2 cleans them when they are queued and invalidates them when
 * they are done, before the client sees them, and the paths that write
 * them with the CPU clean them first.  An exported DMABUF syncs through
 * the CPU access ioctls.  Setting the flag in the request, rather than
 * behind vb2's back, keeps REQBUFS and CREATE_BUFS consistent and shows
 * the client what it got.
 */
static void vdec_default_cacheable(u32 type, u32 memory, u32 *flags)
{
	if (V4L2_TYPE_IS_CAPTURE(type) && memory == V4L2_MEMORY_MMAP)
		*flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
}

static int vidioc_vdec_reqbufs(struct file *file, void *priv,
			       struct v4l2_requestbuffers *rb)
{
	u32 flags = rb->flags;

	vdec_default_cacheable(rb->type, rb->memory, &flags);
	rb->flags = flags;
	return v4l2_m2m_ioctl_reqbufs(file, priv, rb);
}

static int vidioc_vdec_create_bufs(struct file *file, void *priv,
				   struct v4l2_create_buffers *create)
{
	vdec_default_cacheable(create->format.type, create->memory,
			       &create->flags);
	return v4l2_m2m_ioctl_create_bufs(file, priv, create);
}

static int vidioc_vdec_subscribe_event(struct v4l2_fh *fh,
				       const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

/*
 * The stateless codecs take V4L2_DEC_CMD_FLUSH; JPEG, decoded the stateful
 * way, takes V4L2_DEC_CMD_STOP and START to drain.
 */
static int vidioc_vdec_try_decoder_cmd(struct file *file, void *priv,
				       struct v4l2_decoder_cmd *dc)
{
	if (aml_vdec_is_jpeg(fh_to_dec_ctx(file)))
		return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	return v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, dc);
}

static int vidioc_vdec_decoder_cmd(struct file *file, void *priv,
				   struct v4l2_decoder_cmd *dc)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	bool stopped;
	int ret;

	if (!aml_vdec_is_jpeg(ctx))
		return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)))
		return 0;

	mutex_lock(&ctx->jpeg_lock);
	stopped = v4l2_m2m_has_stopped(m2m);
	ret = v4l2_m2m_decoder_cmd(file, m2m, dc);
	if (!ret && dc->cmd == V4L2_DEC_CMD_STOP && v4l2_m2m_has_stopped(m2m))
		aml_vdec_queue_event(ctx, V4L2_EVENT_EOS);
	mutex_unlock(&ctx->jpeg_lock);

	if (!ret && dc->cmd == V4L2_DEC_CMD_START && stopped)
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
	return ret;
}

static int vidioc_vdec_enum_fmt_out_mplane(struct file *file,
					   void *priv, struct v4l2_fmtdesc *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vidioc_vdec_enum_fmt(ctx, f, 1);
}

static int vidioc_vdec_enum_fmt_cap_mplane(struct file *file,
					   void *priv, struct v4l2_fmtdesc *f)
{
	struct aml_vdec_ctx *ctx = fh_to_dec_ctx(file);

	return vidioc_vdec_enum_fmt(ctx, f, 0);
}

const struct v4l2_ioctl_ops aml_vdec_ioctl_ops = {
	.vidioc_querycap = vidioc_vdec_querycap,
	.vidioc_enum_framesizes = vidioc_vdec_enum_framesizes,

	.vidioc_enum_fmt_vid_cap = vidioc_vdec_enum_fmt_cap_mplane,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_cap_mplane,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_vdec_s_fmt_cap_mplane,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_vdec_g_fmt_cap_mplane,
	.vidioc_g_selection = vidioc_vdec_g_selection,

	.vidioc_enum_fmt_vid_out = vidioc_vdec_enum_fmt_out_mplane,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_out_mplane,
	.vidioc_s_fmt_vid_out_mplane = vidioc_vdec_s_fmt_out_mplane,
	.vidioc_g_fmt_vid_out_mplane = vidioc_vdec_g_fmt_out_mplane,

	.vidioc_reqbufs = vidioc_vdec_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = vidioc_vdec_create_bufs,

	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_decoder_cmd = vidioc_vdec_decoder_cmd,
	.vidioc_try_decoder_cmd = vidioc_vdec_try_decoder_cmd,

	.vidioc_subscribe_event = vidioc_vdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static void aml_vdec_release_instance(struct aml_vdec_ctx *ctx)
{
	if (ctx->codec_ops && ctx->codec_ops->exit)
		ctx->codec_ops->exit(ctx);
}

static int vb2ops_vdec_queue_setup(struct vb2_queue *vq,
				   unsigned int *nbuffers,
				   unsigned int *nplanes,
				   unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix_fmt;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->pix_fmt[AML_FMT_SRC];
	else
		pix_fmt = &ctx->pix_fmt[AML_FMT_DST];

	if (*nplanes) {
		if (*nplanes != pix_fmt->num_planes)
			return -EINVAL;

		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < pix_fmt->plane_fmt[i].sizeimage) {
				dev_err(&ctx->dev->plat_dev->dev,
					"not supported sizeimage\n");
				return -EINVAL;
			}
			alloc_devs[i] = &ctx->dev->plat_dev->dev;
		}
	} else {
		if (vq->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			*nplanes = pix_fmt->num_planes;
		else if (vq->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			*nplanes = 1;

		for (i = 0; i < *nplanes; i++) {
			alloc_devs[i] = &ctx->dev->plat_dev->dev;
			sizes[i] = pix_fmt->plane_fmt[i].sizeimage;
		}
	}

	if (*nplanes) {
		dev_dbg(&ctx->dev->plat_dev->dev,
			"type: %d, plane: %d, buf cnt: %d, size: [Y: %u, C: %u]\n",
			vq->type, *nplanes, *nbuffers, sizes[0], sizes[1]);
		return 0;
	}

	return -EINVAL;
}

static int vb2ops_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix_fmt;
	unsigned int sizeimage = 0;
	int i;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		pix_fmt = &ctx->pix_fmt[AML_FMT_SRC];
	else
		pix_fmt = &ctx->pix_fmt[AML_FMT_DST];

	for (i = 0; i < pix_fmt->num_planes; i++) {
		sizeimage = pix_fmt->plane_fmt[i].sizeimage;
		if (vb2_plane_size(vb, i) < sizeimage) {
			dev_err_ratelimited(&ctx->dev->plat_dev->dev,
					    "buf_prepare: type %d plane %d is %lu bytes, format wants %u (%ux%u)\n",
				vb->vb2_queue->type, i,
				vb2_plane_size(vb, i), sizeimage,
				pix_fmt->width, pix_fmt->height);
			return -EINVAL;
		}

		if (V4L2_TYPE_IS_CAPTURE(vb->type)) {
			vb2_set_plane_payload(vb, i,
					      pix_fmt->plane_fmt[i].sizeimage);
			dev_dbg(&ctx->dev->plat_dev->dev,
				"%s type: %d set plane: %d, sizeimage: %d\n",
				__func__, vb->vb2_queue->type, i,
				pix_fmt->plane_fmt[i].sizeimage);
		}
	}

	return 0;
}

static int vb2_ops_vdec_buf_init(struct vb2_buffer *vb)
{
	return 0;
}

static void vb2_ops_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (aml_vdec_is_jpeg(ctx)) {
		if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type)) {
			/* a drain that found no CAPTURE buffer ends with this one */
			mutex_lock(&ctx->jpeg_lock);
			if (v4l2_m2m_dst_buf_is_last(m2m)) {
				v4l2_m2m_last_buffer_done(m2m, vb2_v4l2);
				aml_vdec_queue_event(ctx, V4L2_EVENT_EOS);
				mutex_unlock(&ctx->jpeg_lock);
				return;
			}
			mutex_unlock(&ctx->jpeg_lock);
		} else if (!vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)) &&
			   !v4l2_m2m_num_src_bufs_ready(m2m)) {
			/*
			 * The first picture of a stream that has no CAPTURE
			 * queue yet: its size is what the client is to set
			 * that queue up for.
			 */
			mutex_lock(&ctx->jpeg_lock);
			aml_vdec_jpeg_src_change(ctx, vb, false);
			mutex_unlock(&ctx->jpeg_lock);
		}
	}

	v4l2_m2m_buf_queue(m2m, vb2_v4l2);
}

static void vb2_ops_vdec_buf_finish(struct vb2_buffer *vb)
{
}

static int vb2ops_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(q);

	if (aml_vdec_is_jpeg(ctx)) {
		v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
		/* a restarted CAPTURE queue ends a source change */
		if (V4L2_TYPE_IS_CAPTURE(q->type))
			WRITE_ONCE(ctx->jpeg_src_change, false);
	}

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->is_output_streamon = 1;
		if (aml_vdec_init_dec_inst(ctx) < 0)
			return -EINVAL;
	} else {
		ctx->is_cap_streamon = 1;
	}

	return 0;
}

static void vb2ops_vdec_stop_streaming(struct vb2_queue *q)
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *src_buf = NULL, *dst_buf = NULL;
	bool jpeg = aml_vdec_is_jpeg(ctx);

	/*
	 * v4l2-mem2mem waited for the job to finish, but the job may still be
	 * stopping the core and completing its request on the workqueue.
	 */
	flush_work(&ctx->dev->run_work);

	/*
	 * A JPEG client restarts the CAPTURE queue on a source change while
	 * OUTPUT streams on: the decoder instance has to stay.
	 */
	if (!jpeg || V4L2_TYPE_IS_OUTPUT(q->type))
		aml_vdec_release_instance(ctx);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		while ((src_buf = v4l2_m2m_src_buf_remove(ctx->m2m_ctx)))
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		ctx->is_output_streamon = 0;
	} else {
		while ((dst_buf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
		ctx->is_cap_streamon = 0;
	}

	if (jpeg) {
		mutex_lock(&ctx->jpeg_lock);
		v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
		mutex_unlock(&ctx->jpeg_lock);
	}
}

static int vb2ops_vdec_out_buf_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static void vb2ops_vdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct aml_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

static const struct vb2_ops aml_vdec_vb2_ops = {
	.queue_setup = vb2ops_vdec_queue_setup,
	.start_streaming = vb2ops_vdec_start_streaming,
	.stop_streaming = vb2ops_vdec_stop_streaming,

	.buf_init = vb2_ops_vdec_buf_init,
	.buf_prepare = vb2ops_vdec_buf_prepare,
	.buf_out_validate = vb2ops_vdec_out_buf_validate,
	.buf_queue = vb2_ops_vdec_buf_queue,
	.buf_finish = vb2_ops_vdec_buf_finish,
	.buf_request_complete = vb2ops_vdec_buf_request_complete,
};

int aml_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			struct vb2_queue *dst_vq)
{
	struct aml_vdec_ctx *ctx = (struct aml_vdec_ctx *)priv;
	struct aml_vdec_dev *dev = ctx->dev;
	int ret = 0;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->drv_priv = ctx;
	src_vq->ops = &aml_vdec_vb2_ops;
	src_vq->lock = &ctx->v4l2_intf_lock;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->supports_requests = true;
	/* MPEG-2 field pairs decode into one held capture buffer */
	src_vq->subsystem_flags |= VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	ret = vb2_queue_init(src_vq);
	if (ret) {
		v4l2_info(&dev->v4l2_dev,
			  "Failed to initialize videobuf2 queue(output)");
		return ret;
	}

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->ops = &aml_vdec_vb2_ops;
	dst_vq->lock = &ctx->v4l2_intf_lock;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	/*
	 * Cacheable capture buffers: a coherent allocation is mapped uncached
	 * into userspace, and reading a decoded frame back (vaGetImage, ffmpeg
	 * hwdownload) then crawls.  REQBUFS and CREATE_BUFS ask for them by
	 * default (vdec_default_cacheable()); vb2 cleans/invalidates around
	 * each job.
	 */
	dst_vq->allow_cache_hints = 1;
	ret = vb2_queue_init(dst_vq);
	if (ret) {
		v4l2_info(&dev->v4l2_dev,
			  "Failed to initialize videobuf2 queue(capture)");
		vb2_queue_release(src_vq);
	}

	return ret;
}
