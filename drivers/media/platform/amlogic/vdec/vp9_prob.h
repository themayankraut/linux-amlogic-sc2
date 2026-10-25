/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * VP9 backward probability adaptation - see vp9_prob.c.
 */

#ifndef _AML_VP9_PROB_H_
#define _AML_VP9_PROB_H_

#include <media/v4l2-vp9.h>

/* Bytes of probability state the microcode keeps per frame context. */
#define VP9_PROB_CONTEXT_SIZE	(496 * 2 * 4)

/*
 * Fold the symbol counts the microcode collected for the frame just decoded
 * into the entropy context it will use for the next one.
 *
 * @pic_count: pictures decoded so far, for tracing only
 * @prev_kf:   the previous frame was a key frame
 * @cur_kf:    the frame just decoded was a key frame
 * @pre_fc:    the frame-context slot the microcode used, 0..3
 * @prev_prob: that slot's context, the input probabilities
 * @cur_prob:  where the adapted context is written
 * @count:     the count buffer the microcode DMA'd out
 */
/*
 * Write the VP9 default probabilities, or any frame context, into the packed
 * layout the microcode reads.  See vp9_prob.c for why the host has to.
 */
void aml_vp9_pack_probs(u8 *dst, const struct v4l2_vp9_frame_context *p);

#endif
