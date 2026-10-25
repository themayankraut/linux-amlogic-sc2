// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */
#include <linux/arm-smccc.h>
#include <linux/tee_drv.h>
#include <linux/firmware.h>

#include "aml_vdec_tee_fw.h"
#include "aml_vdec_drv.h"

#define VIDEO_DEC_H264_MULTI	15
#define VIDEO_DEC_MPEG12_MULTI	0x4d31324d	/* "M12M" */
#define VIDEO_DEC_MJPEG_MULTI	6
#define VIDEO_DEC_MPEG4_5_MULTI	0x4d34354d	/* "M45M" */

/*
 * Newer formats are not small enum values at all - Amlogic switched to
 * four-character constants somewhere around G12.  The numbers below were read
 * out of the vendor's own binaries rather than guessed:
 *
 *   - firmware.ko carries format_name[], an array of { u32 format;
 *     const char *name; } at .rodata+0xb38.  It gives h264_multi = 15 (which
 *     matches what this driver already uses, so the table is trustworthy) and
 *     av1_mmu = 0x4156314d.
 *   - decoder_common.ko's optee_load_fw() maps a microcode name onto the pair
 *     that goes to secure world.  Its AV1 case is literally
 *     tee_load_video_fw(0x4156314d, 2), so the AV1 microcode belongs to core 2,
 *     not to the legacy core this driver drives today.
 *
 * Both modules come from this box's own stock image (fw_extract/vmods/).
 */
#define VIDEO_DEC_AV1_MMU	0x4156314d	/* 'M1VA' */

#define CORE_VDEC_LEGENCY	0
#define CORE_VDEC_HEVC		2

#define FIRMWARE_PATH		"video_ucode.bin"
#define ONCE_SENT_SIZE		(1024 * 128)

/*
 * Size of the RSA signature the ucode container carries in front of its "KCAP"
 * payload.  The TA is told about it at session open; the blob itself is sent
 * whole, signature included.
 */
#define UCODE_SIGNATURE_SIZE	256

#define TEEC_SUCCESS		0x0
#define TEEC_ERROR_BUSY	0xffff000d
#define FIRMWARE_CMD_PROCESS	0

#define TEE_SMC_FUNCID_LOAD_VIDEO_FW	15
#define TEE_SMC_LOAD_VIDEO_FW \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32, \
			ARM_SMCCC_OWNER_TRUSTED_OS, TEE_SMC_FUNCID_LOAD_VIDEO_FW)

/*
 * Amlogic's secure OS refuses to load any TA from the REE filesystem until the
 * normal world says it has finished booting - it answers every open with
 * TEE_ERROR_ITEM_NOT_FOUND and prints
 *
 *   ta_open:202 ree system is not ready, ta can not be loaded.
 *
 * on the secure console.  The vendor kernel signals this from
 * drivers/amlogic/tee/tee.c through the write-only sysfs attribute
 * /sys/class/tee/sys_boot_complete; the SMC behind it is all it does.
 */
#define TEE_SMC_FUNCID_SYS_BOOT_COMPLETE	0xE060
#define TEE_SMC_SYS_BOOT_COMPLETE \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32, \
			ARM_SMCCC_OWNER_TRUSTED_OS, \
			TEE_SMC_FUNCID_SYS_BOOT_COMPLETE)

#define PTA_LOAD_FW UUID_INIT(0x526fc4fc, 0x7ee6, 0x4a12, \
			0x96, 0xe3, 0x83, 0xda, 0x95, 0x65, 0xbc, 0xe8)

#define TEE_PARAM_NUM	4

static struct aml_tee_fw firmware[] = {
	[CODEC_TYPE_H264] = {
		.fw_format = VIDEO_DEC_H264_MULTI,
		.core = CORE_VDEC_LEGENCY,
		.is_swap = 1,
	},
	[CODEC_TYPE_MPEG2] = {
		.fw_format = VIDEO_DEC_MPEG12_MULTI,
		.core = CORE_VDEC_LEGENCY,
		.is_swap = 0,
	},
	[CODEC_TYPE_MJPEG] = {
		.fw_format = VIDEO_DEC_MJPEG_MULTI,
		.core = CORE_VDEC_LEGENCY,
		.is_swap = 0,
	},
	[CODEC_TYPE_MPEG4] = {
		.fw_format = VIDEO_DEC_MPEG4_5_MULTI,
		.core = CORE_VDEC_LEGENCY,
		.is_swap = 0,
	},
};

static int optee_ctx_match(struct tee_ioctl_version_data *ver, const void *data)
{
	return (ver->impl_id == TEE_IMPL_ID_OPTEE);
}

static void prepare_tee_grgs(size_t firmware_size, struct tee_param *param0,
			     struct tee_param *param1)
{
	memset(param0, 0, TEE_PARAM_NUM * sizeof(*param0));
	memset(param1, 0, TEE_PARAM_NUM * sizeof(*param1));

	param0[0].attr = TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT;
	param0[0].u.value.a = firmware_size;
	param0[0].u.value.b = 0;

	param0[1].attr = TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT;
	param0[1].u.value.a = 0;
	param0[1].u.value.b = UCODE_SIGNATURE_SIZE;

	param0[2].attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;
	param0[3].attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;

	param1[0].attr = TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT;
	param1[0].u.memref.size = firmware_size;

	param1[1].attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;
	param1[2].attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;
	param1[3].attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;
}

static int tee_pta_invoke_cmd(struct aml_vdec_hw *hw, struct tee_context *ctx,
			      uuid_t uuid, u32 cmd, void *firmware_data,
			      struct tee_param *param_init,
			      struct tee_param *param_invoke)
{
	int ret = 0;
	struct tee_ioctl_open_session_arg sess_arg = { 0 };
	struct tee_ioctl_invoke_arg inv_arg = { 0 };
	u32 sent_size = 0;
	u32 fw_size = 0;
	struct tee_shm *shm = NULL;
	void *shm_va = NULL;

	fw_size = param_invoke[0].u.memref.size;

	shm = tee_shm_alloc_kernel_buf(ctx, ONCE_SENT_SIZE);
	if (IS_ERR(shm)) {
		dev_info(hw->dev, "Failed to allocate shared memory size %d\n",
			 ONCE_SENT_SIZE);
		ret = PTR_ERR(shm);
		goto out;
	}

	shm_va = tee_shm_get_va(shm, 0);
	if (IS_ERR(shm_va)) {
		dev_info(hw->dev, "Failed to get VA for shared memory\n");
		ret = PTR_ERR(shm_va);
		goto free_shm;
	}

	/* Open session */
	memcpy(sess_arg.uuid, uuid.b, TEE_IOCTL_UUID_LEN);
	sess_arg.clnt_login = TEE_IOCTL_LOGIN_PUBLIC;
	sess_arg.num_params = TEE_PARAM_NUM;
	ret = tee_client_open_session(ctx, &sess_arg, param_init);
	if (ret < 0 || sess_arg.ret != TEEC_SUCCESS) {
		dev_info(hw->dev,
			 "%s open session failed, cmd = %u, ret = %d, res = 0x%x, origin = 0x%x\n",
			 __func__, cmd, ret, sess_arg.ret, sess_arg.ret_origin);
		ret = sess_arg.ret;
		goto free_shm;
	}

	inv_arg.func = cmd;
	inv_arg.session = sess_arg.session;
	inv_arg.num_params = TEE_PARAM_NUM;

	while (sent_size < fw_size) {
		memset(shm_va, 0, ONCE_SENT_SIZE);
		if (fw_size - sent_size > ONCE_SENT_SIZE) {
			memcpy(shm_va, (firmware_data + sent_size),
			       ONCE_SENT_SIZE);
			param_invoke[0].u.memref.size = ONCE_SENT_SIZE;
		} else {
			memcpy(shm_va, (firmware_data + sent_size),
			       fw_size - sent_size);
			param_invoke[0].u.memref.size = (fw_size - sent_size);
		}
		param_invoke[0].u.memref.shm = shm;
		ret = tee_client_invoke_func(ctx, &inv_arg, param_invoke);
		if (ret < 0 || (inv_arg.ret != TEEC_SUCCESS && inv_arg.ret != TEEC_ERROR_BUSY)) {
			dev_info(hw->dev,
				 "%s invoke func failed, cmd = %u, ret= %d, res = 0x%x, origin = 0x%x\n",
				 __func__, cmd, ret, inv_arg.ret,
				 inv_arg.ret_origin);
			ret = inv_arg.ret;
			goto close_session;
		}
		sent_size += param_invoke[0].u.memref.size;
	}
close_session:
	tee_client_close_session(ctx, sess_arg.session);
free_shm:
	tee_shm_free(shm);
out:
	return ret;
}

int load_firmware(struct aml_vdec_hw *hw, u32 type)
{
	int ret = -1;
	struct aml_tee_fw *video_fw;

	if (type >= CODEC_TYPE_FRAME) {
		dev_info(hw->dev, "codec type %d invalid\n", type);
		return ret;
	}
	/*
	 * AV1 loads its own microcode from aml_av1_dec_run(), because the load
	 * must happen after the HEVC core is powered and clocked - issuing
	 * SM_LOAD_VIDEO_FW at an unpowered core hangs the board hard enough
	 * that SysRq cannot recover it, and device_run() gets here first.
	 */
	if (type == CODEC_TYPE_AV1 || type == CODEC_TYPE_VP9 ||
	    type == CODEC_TYPE_HEVC)
		return 0;
	video_fw = &firmware[type];

	meson_sm_call(hw->sec_fw, SM_LOAD_VIDEO_FW, &ret,
		      video_fw->fw_format, video_fw->core,
		      video_fw->is_swap, 0, 0);
	if (ret < 0)
		dev_err(hw->dev, "loading fw type %d core %d, ret %x\n",
			video_fw->fw_format, video_fw->core, ret);

	return ret;
}

static int get_firmware(const char *path, void **data, size_t *size)
{
	const struct firmware *fw = NULL;
	int ret;
	void *buf;

	ret = request_firmware(&fw, FIRMWARE_PATH, NULL);
	if (ret)
		return ret;

	/*
	 * The whole container goes to the TA, signature first - that is what
	 * the vendor's own loader (libtee_load_video_fw.so, load_sec_firmware)
	 * does.  Stripping a header here makes the TA reject the blob.
	 */
	buf = kmemdup(fw->data, fw->size, GFP_KERNEL);
	if (!buf) {
		release_firmware(fw);
		return -ENOMEM;
	}

	*size = fw->size;
	release_firmware(fw);

	*data = buf;

	return 0;
}

static int pass_firmware_to_tee(struct aml_vdec_hw *hw)
{
	int ret;
	struct tee_context *ctx = NULL;
	uuid_t uuid = PTA_LOAD_FW;
	struct tee_param param_init[TEE_PARAM_NUM];
	struct tee_param param_invoke[TEE_PARAM_NUM];
	void *firmware_data;
	size_t firmware_size;

	ret = get_firmware(FIRMWARE_PATH, &firmware_data, &firmware_size);
	if (ret) {
		dev_info(hw->dev, "Failed get firmware %s from FS\n",
			 FIRMWARE_PATH);
		return ret;
	}

	ctx = tee_client_open_context(NULL, optee_ctx_match, NULL, NULL);
	if (IS_ERR(ctx)) {
		dev_info(hw->dev, "Failed to open TEE context\n");
		ret = PTR_ERR(ctx);
		goto free_firmware;
	}

	prepare_tee_grgs(firmware_size, param_init, param_invoke);

	ret = tee_pta_invoke_cmd(hw, ctx, uuid, FIRMWARE_CMD_PROCESS,
				 firmware_data, param_init, param_invoke);
	if (ret)
		dev_info(hw->dev, "TEE firmware processing failed, ret = %d\n",
			 ret);

	tee_client_close_context(ctx);
free_firmware:
	kfree(firmware_data);
	return ret;
}

/*
 * Open the gate described at TEE_SMC_SYS_BOOT_COMPLETE.  Harmless to repeat -
 * secure world latches the flag on the first call.
 */
static void tee_sys_boot_complete(struct aml_vdec_hw *hw)
{
	struct arm_smccc_res res;

	arm_smccc_smc(TEE_SMC_SYS_BOOT_COMPLETE, 0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		dev_info(hw->dev, "TEE sys_boot_complete returned 0x%lx\n",
			 res.a0);
}

int aml_tee_fw_preload(struct aml_vdec_hw *hw)
{
	int ret;

	tee_sys_boot_complete(hw);

	ret = pass_firmware_to_tee(hw);
	if (ret)
		dev_err(hw->dev, "Failed to preload firmware via TEE\n");

	return ret;
}
