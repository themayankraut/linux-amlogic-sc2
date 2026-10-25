// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * VP9 frame contexts in the packed layout the HEVC core's microcode reads.
 */

#include <linux/kernel.h>

#include <media/v4l2-vp9.h>
#include "vp9_prob.h"

/*====================================================
 *========================================================================
 *vp9_prob define
 *========================================================================
 */
#define VP9_PARTITION_START      0
#define VP9_PARTITION_SIZE_STEP  (3 * 4)
#define VP9_PARTITION_ONE_SIZE   (4 * VP9_PARTITION_SIZE_STEP)
#define VP9_PARTITION_KEY_START  0
#define VP9_PARTITION_P_START    VP9_PARTITION_ONE_SIZE
#define VP9_PARTITION_SIZE       (2 * VP9_PARTITION_ONE_SIZE)
#define VP9_SKIP_START           (VP9_PARTITION_START + VP9_PARTITION_SIZE)
#define VP9_SKIP_SIZE            4 /* only use 3*/
#define VP9_TX_MODE_START        (VP9_SKIP_START + VP9_SKIP_SIZE)
#define VP9_TX_MODE_8_0_OFFSET   0
#define VP9_TX_MODE_8_1_OFFSET   1
#define VP9_TX_MODE_16_0_OFFSET  2
#define VP9_TX_MODE_16_1_OFFSET  4
#define VP9_TX_MODE_32_0_OFFSET  6
#define VP9_TX_MODE_32_1_OFFSET  9
#define VP9_TX_MODE_SIZE         12
#define VP9_COEF_START           (VP9_TX_MODE_START + VP9_TX_MODE_SIZE)
#define VP9_COEF_BAND_0_OFFSET   0
#define VP9_COEF_BAND_1_OFFSET   (VP9_COEF_BAND_0_OFFSET + 3 * 3 + 1)
#define VP9_COEF_BAND_2_OFFSET   (VP9_COEF_BAND_1_OFFSET + 6 * 3)
#define VP9_COEF_BAND_3_OFFSET   (VP9_COEF_BAND_2_OFFSET + 6 * 3)
#define VP9_COEF_BAND_4_OFFSET   (VP9_COEF_BAND_3_OFFSET + 6 * 3)
#define VP9_COEF_BAND_5_OFFSET   (VP9_COEF_BAND_4_OFFSET + 6 * 3)
#define VP9_COEF_SIZE_ONE_SET    100 /* ((3 +5*6)*3 + 1 padding)*/
#define VP9_COEF_4X4_START       (VP9_COEF_START + 0 * VP9_COEF_SIZE_ONE_SET)
#define VP9_COEF_8X8_START       (VP9_COEF_START + 4 * VP9_COEF_SIZE_ONE_SET)
#define VP9_COEF_16X16_START     (VP9_COEF_START + 8 * VP9_COEF_SIZE_ONE_SET)
#define VP9_COEF_32X32_START     (VP9_COEF_START + 12 * VP9_COEF_SIZE_ONE_SET)
#define VP9_COEF_SIZE_PLANE      (2 * VP9_COEF_SIZE_ONE_SET)
#define VP9_COEF_SIZE            (4 * 2 * 2 * VP9_COEF_SIZE_ONE_SET)
#define VP9_INTER_MODE_START     (VP9_COEF_START + VP9_COEF_SIZE)
#define VP9_INTER_MODE_SIZE      24 /* only use 21 ( #*7)*/
#define VP9_INTERP_START         (VP9_INTER_MODE_START + VP9_INTER_MODE_SIZE)
#define VP9_INTERP_SIZE          8
#define VP9_INTRA_INTER_START    (VP9_INTERP_START + VP9_INTERP_SIZE)
#define VP9_INTRA_INTER_SIZE     4
#define VP9_INTERP_INTRA_INTER_START  VP9_INTERP_START
#define VP9_INTERP_INTRA_INTER_SIZE   (VP9_INTERP_SIZE + VP9_INTRA_INTER_SIZE)
#define VP9_COMP_INTER_START     \
		(VP9_INTERP_INTRA_INTER_START + VP9_INTERP_INTRA_INTER_SIZE)
#define VP9_COMP_INTER_SIZE      5
#define VP9_COMP_REF_START       (VP9_COMP_INTER_START + VP9_COMP_INTER_SIZE)
#define VP9_COMP_REF_SIZE        5
#define VP9_SINGLE_REF_START     (VP9_COMP_REF_START + VP9_COMP_REF_SIZE)
#define VP9_SINGLE_REF_SIZE      10
#define VP9_REF_MODE_START       VP9_COMP_INTER_START
#define VP9_REF_MODE_SIZE        \
		(VP9_COMP_INTER_SIZE + VP9_COMP_REF_SIZE + VP9_SINGLE_REF_SIZE)
#define VP9_IF_Y_MODE_START      (VP9_REF_MODE_START + VP9_REF_MODE_SIZE)
#define VP9_IF_Y_MODE_SIZE       36
#define VP9_IF_UV_MODE_START     (VP9_IF_Y_MODE_START + VP9_IF_Y_MODE_SIZE)
#define VP9_IF_UV_MODE_SIZE      92 /* only use 90*/
#define VP9_MV_JOINTS_START      (VP9_IF_UV_MODE_START + VP9_IF_UV_MODE_SIZE)
#define VP9_MV_JOINTS_SIZE       3
#define VP9_MV_SIGN_0_START      (VP9_MV_JOINTS_START + VP9_MV_JOINTS_SIZE)
#define VP9_MV_SIGN_0_SIZE       1
#define VP9_MV_CLASSES_0_START   (VP9_MV_SIGN_0_START + VP9_MV_SIGN_0_SIZE)
#define VP9_MV_CLASSES_0_SIZE    10
#define VP9_MV_CLASS0_0_START    (VP9_MV_CLASSES_0_START + VP9_MV_CLASSES_0_SIZE)
#define VP9_MV_CLASS0_0_SIZE     1
#define VP9_MV_BITS_0_START      (VP9_MV_CLASS0_0_START + VP9_MV_CLASS0_0_SIZE)
#define VP9_MV_BITS_0_SIZE       10
#define VP9_MV_SIGN_1_START      (VP9_MV_BITS_0_START + VP9_MV_BITS_0_SIZE)
#define VP9_MV_SIGN_1_SIZE       1
#define VP9_MV_CLASSES_1_START   \
			(VP9_MV_SIGN_1_START + VP9_MV_SIGN_1_SIZE)
#define VP9_MV_CLASSES_1_SIZE    10
#define VP9_MV_CLASS0_1_START    \
			(VP9_MV_CLASSES_1_START + VP9_MV_CLASSES_1_SIZE)
#define VP9_MV_CLASS0_1_SIZE     1
#define VP9_MV_BITS_1_START      \
			(VP9_MV_CLASS0_1_START + VP9_MV_CLASS0_1_SIZE)
#define VP9_MV_BITS_1_SIZE       10
#define VP9_MV_CLASS0_FP_0_START \
			(VP9_MV_BITS_1_START + VP9_MV_BITS_1_SIZE)
#define VP9_MV_CLASS0_FP_0_SIZE  9
#define VP9_MV_CLASS0_FP_1_START \
			(VP9_MV_CLASS0_FP_0_START + VP9_MV_CLASS0_FP_0_SIZE)
#define VP9_MV_CLASS0_FP_1_SIZE  9
#define VP9_MV_CLASS0_HP_0_START \
			(VP9_MV_CLASS0_FP_1_START + VP9_MV_CLASS0_FP_1_SIZE)
#define VP9_MV_CLASS0_HP_0_SIZE  2
#define VP9_MV_CLASS0_HP_1_START \
			(VP9_MV_CLASS0_HP_0_START + VP9_MV_CLASS0_HP_0_SIZE)
#define VP9_MV_CLASS0_HP_1_SIZE  2
#define VP9_MV_START             VP9_MV_JOINTS_START
#define VP9_MV_SIZE              72 /*only use 69*/

#define VP9_TOTAL_SIZE           (VP9_MV_START + VP9_MV_SIZE)

/*
 * Pack a frame context into the layout the microcode reads.
 *
 * Two things make this necessary.  The microcode **only ever reads** the
 * probability buffer - measured: not one byte of it, of the two stream swap
 * buffers or of the segment map is ever written back, while changing its
 * contents demonstrably changes the picture.  And it reloads its contexts from
 * there every time it is started, which is once per frame, because it halts
 * itself when a frame is done.  So the host owns that buffer, and a stream
 * whose contexts are the defaults - anything encoded frame-parallel or
 * error-resilient, which is most of what players meet - needs the defaults
 * written into it or every frame after the first decodes against zeroes.
 *
 * The physical layout is not dense: adapt_coef_probs() addresses it as
 * `prob[offset / 4 * 2]` over u32s, so each group of four bytes sits at an
 * eight-byte stride.  Everything below indexes logically and pack() applies
 * that.
 */

static void pack(u8 *dst, int off, u8 v)
{
	dst[(off / 4) * 8 + (off & 3)] = v;
}

static void pack_n(u8 *dst, int off, const u8 *src, int n)
{
	int i;

	for (i = 0; i < n; i++)
		pack(dst, off + i, src[i]);
}

void aml_vp9_pack_probs(u8 *dst, const struct v4l2_vp9_frame_context *p)
{
	int off, tx, plane, type, band, cxt, cxt_num, i;

	memset(dst, 0, VP9_PROB_CONTEXT_SIZE);

	/* Inter partition probabilities; the key-frame set is the microcode's. */
	pack_n(dst, VP9_PARTITION_P_START, &p->partition[0][0], 16 * 3);

	pack_n(dst, VP9_SKIP_START, p->skip, 3);

	pack(dst, VP9_TX_MODE_START + VP9_TX_MODE_8_0_OFFSET, p->tx8[0][0]);
	pack(dst, VP9_TX_MODE_START + VP9_TX_MODE_8_1_OFFSET, p->tx8[1][0]);
	pack_n(dst, VP9_TX_MODE_START + VP9_TX_MODE_16_0_OFFSET, p->tx16[0], 2);
	pack_n(dst, VP9_TX_MODE_START + VP9_TX_MODE_16_1_OFFSET, p->tx16[1], 2);
	pack_n(dst, VP9_TX_MODE_START + VP9_TX_MODE_32_0_OFFSET, p->tx32[0], 3);
	pack_n(dst, VP9_TX_MODE_START + VP9_TX_MODE_32_1_OFFSET, p->tx32[1], 3);

	/*
	 * Coefficients.  Band 0 has three contexts and a byte of padding after
	 * them, the other five have six; three nodes each.
	 */
	for (tx = 0; tx < 4; tx++) {
		int tx_start = VP9_COEF_START + tx * 4 * VP9_COEF_SIZE_ONE_SET;

		for (plane = 0; plane < 2; plane++) {
			int plane_start = tx_start +
					  plane * 2 * VP9_COEF_SIZE_ONE_SET;

			for (type = 0; type < 2; type++) {
				int band_start = plane_start +
						 type * VP9_COEF_SIZE_ONE_SET;

				for (band = 0; band < 6; band++) {
					cxt_num = band ? 6 : 3;
					for (cxt = 0; cxt < cxt_num; cxt++)
						pack_n(dst,
						       band_start + cxt * 3,
						       p->coef[tx][plane][type][band][cxt],
						       3);
					band_start += band ? 18 : 10;
				}
			}
		}
	}

	pack_n(dst, VP9_INTER_MODE_START, &p->inter_mode[0][0], 7 * 3);
	pack_n(dst, VP9_INTERP_START, &p->interp_filter[0][0], 4 * 2);
	pack_n(dst, VP9_INTRA_INTER_START, p->is_inter, 4);
	pack_n(dst, VP9_COMP_INTER_START, p->comp_mode, 5);
	pack_n(dst, VP9_COMP_REF_START, p->comp_ref, 5);
	pack_n(dst, VP9_SINGLE_REF_START, &p->single_ref[0][0], 5 * 2);
	pack_n(dst, VP9_IF_Y_MODE_START, &p->y_mode[0][0], 4 * 9);
	pack_n(dst, VP9_IF_UV_MODE_START, &p->uv_mode[0][0], 10 * 9);

	pack_n(dst, VP9_MV_JOINTS_START, p->mv.joint, 3);
	pack(dst, VP9_MV_SIGN_0_START, p->mv.sign[0]);
	pack_n(dst, VP9_MV_CLASSES_0_START, p->mv.classes[0], 10);
	pack(dst, VP9_MV_CLASS0_0_START, p->mv.class0_bit[0]);
	pack_n(dst, VP9_MV_BITS_0_START, p->mv.bits[0], 10);
	pack(dst, VP9_MV_SIGN_1_START, p->mv.sign[1]);
	pack_n(dst, VP9_MV_CLASSES_1_START, p->mv.classes[1], 10);
	pack(dst, VP9_MV_CLASS0_1_START, p->mv.class0_bit[1]);
	pack_n(dst, VP9_MV_BITS_1_START, p->mv.bits[1], 10);

	for (i = 0; i < 2; i++) {
		off = i ? VP9_MV_CLASS0_FP_1_START : VP9_MV_CLASS0_FP_0_START;
		pack_n(dst, off, p->mv.class0_fr[i][0], 3);
		pack_n(dst, off + 3, p->mv.class0_fr[i][1], 3);
		pack_n(dst, off + 6, p->mv.fr[i], 3);

		off = i ? VP9_MV_CLASS0_HP_1_START : VP9_MV_CLASS0_HP_0_START;
		pack(dst, off, p->mv.class0_hp[i]);
		pack(dst, off + 1, p->mv.hp[i]);
	}
}
