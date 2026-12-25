/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */

#ifndef _AML_VDEC_HW_H_
#define _AML_VDEC_HW_H_

#include <linux/module.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/clk.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/interrupt.h>
#include <linux/soc/amlogic/meson-canvas.h>
#include <linux/firmware/meson/meson_sm.h>
#include "reg_defines.h"

#define VDEC_FIFO_ALIGN     8
#define VLD_PADDING_SIZE    1024

/**
 * struct aml_vdec_hw_ops - codec mode specific operations for hw
 * @irq_handler: mandatory call when the ISR triggers
 * @irq_threaded_func: mandatory call for the threaded ISR
 * @canvas_alloc: Alloc canvas for curr frame
 * @canvas_free: Release canvas.
 * @config_canvas: Config for curr frame, such as w/h, Y/UV start addr etc.
 */
struct aml_vdec_hw_ops {
	irqreturn_t (*irq_handler)(int irq, void *priv);
	irqreturn_t (*irq_threaded_func)(int irq, void *priv);
	int (*canvas_alloc)(u8 *canvas_index);
	void (*canvas_free)(u8 canvas_index);
	void (*config_canvas)(u8 canvas_index,
			      ulong addr, u32 width, u32 height,
			      u32 wrap, u32 blkmode, u32 endian);
};

/**
 * enum vdec_type_e - Type of decoder hardware.
 */
enum vdec_type_e {
	VDEC = 0,
	HVDEC,
	VDEC_MAX,
};

/**
 * enum vdec_irq_num - Definition of the irq.
 */
enum vdec_irq_num {
	IRQ_HVDEC = 0,
	IRQ_VDEC,
	IRQ_2,
	IRQ_MAX,
};

/**
 * enum vdec_type_e - Type of decoder clock.
 */
enum clk_type_e {
	CLK_DOS = 0,
	CLK_VDEC,
	CLK_HVDEC,
	CLK_MAX,
};

/**
 * enum aml_power_type_e - Type of decoder power.
 */
enum aml_power_type_e {
	AML_PM_PD = 0,
};

/**
 * enum mm_bus_e - Type of decoder hardware bus.
 */
enum mm_bus_e {
	DOS_BUS = 0,
	DMC_BUS,
	MAX_REG_BUS
};

/**
 * struct pm_pd_s - power domain definition
 * @name: Power domain name.
 * @dev: Pointer to device structure.
 * @mutex: Pointer to device_link structure.
 * @ref_count: Curr power domain instance ref count.
 */
struct pm_pd_s {
	u8 *name;
	struct device *dev;
	struct device_link *link;
	int ref_count;
};

/**
 * struct aml_vdec_hw - decoder hardware resources definition
 * @pdev: Pointer to struct platform_device.
 * @dev: Pointer to struct device.
 * @regs: Reg base for dos/dmc hardware.
 * @pm_mutex: Mutex for pm->pd_data.
 * @pm: Pointer to struct power_manager_s.
 * @hw_ops: Hardware resource operation functions. See struct aml_vdec_hw_ops.
 * @gates: Clk instance used by curr decoder context.
 * @dec_irq: Irq registered.
 * @curr_ctx: Pointer to curr decoder context.
 */
struct aml_vdec_hw {
	struct platform_device *pdev;
	struct device *dev;
	struct regmap *map[MAX_REG_BUS];
	/* protects power-domain and clock state */
	struct mutex pm_mutex;
	struct meson_canvas *canvas;
	struct meson_sm_firmware *sec_fw;
	const struct power_manager_s *pm;
	struct aml_vdec_hw_ops hw_ops;
	struct clk_bulk_data gates[CLK_MAX];
	struct clk *hevcb;	/* HEVC back end, optional */
	int dec_irq;
	int hevc_irq;
	atomic_t hevc_irq_count;
	u32 hevc_irq_status;
	/*
	 * Optional threaded handler for the HEVC/AV1 core.  The AV1 state
	 * machine allocates DMA memory while configuring a picture, so it
	 * cannot run in hard interrupt context.  When this is NULL the hard
	 * handler just counts interrupts, which is what the probe harness
	 * polls for.
	 */
	irqreturn_t (*hevc_irq_thread_fn)(int irq, void *priv);
	void *hevc_priv;
	void *curr_ctx;
	/* Codec whose microcode the HEVC core last ran; 0 when none yet. */
	int hevc_codec;
	/*
	 * Codec whose microcode is loaded into the HEVC core right now; 0 when
	 * none or when the core memories were cycled since.
	 */
	int hevc_fw;
	/*
	 * Codec whose microcode is loaded into VDEC_1, plus one; 0 when none,
	 * when the core was powered off since or when a job on it failed.
	 */
	int vdec_fw;
	/* Count of the microcode loads into VDEC_1, to tell that one happened. */
	u32 vdec_fw_loads;
	/*
	 * The HEVC core runs a swap build of the microcode, and the address
	 * of its swap area that secure world wrote to HEVC_STREAM_SWAP_BUFFER2
	 * while loading it; 0 when secure world left the register clear.
	 */
	bool hevc_swap;
	u32 hevc_swap_addr;
	/*
	 * The core is in a state the next session cannot start from: a decode
	 * timed out, or a 10-bit stream ran.  The next start cycles the core
	 * memories, as a codec switch does.
	 */
	bool hevc_dirty;
	void *ucode_vaddr;
	dma_addr_t ucode_paddr;
	u32 ucode_type;
};

/**
 * struct power_manager_s - Power manager & opertion function
 * @pd_data: Pointer to struct pm_pd_s
 * @init: Power manager init.
 * @release: Power manager release.
 * @power_on: Power on for decoder hw.
 * @power_off: Power off for decoder hw.
 * @power_state: Query the power state.
 */
struct power_manager_s {
	struct pm_pd_s *pd_data;
	int (*init)(struct aml_vdec_hw *hw);
	void (*release)(struct aml_vdec_hw *hw);
	void (*power_on)(struct aml_vdec_hw *hw, int id);
	void (*power_off)(struct aml_vdec_hw *hw, int id);
	bool (*power_state)(struct aml_vdec_hw *hw, int id);
};

int dev_request_hw_resources(void *priv);
void dev_destroy_hw_resources(void *priv);
struct aml_vdec_hw *vdec_get_hw(void *priv);
u32 read_dos_reg(struct aml_vdec_hw *hw, u32 reg_addr);
int vdec_enable(struct aml_vdec_hw *hw);
int vdec_disable(struct aml_vdec_hw *hw);
struct clk_bulk_data *vdec_get_clk_by_name(struct aml_vdec_hw *hw,
					   const char *name);
int hvdec_enable(struct aml_vdec_hw *hw);
int hvdec_disable(struct aml_vdec_hw *hw);
int hvdec_switch_codec(struct aml_vdec_hw *hw, int codec);
int hevc_load_fw(struct aml_vdec_hw *hw, int codec, u32 format, u32 core,
		 bool swap, const char *name);
int hevc_restore_swap(struct aml_vdec_hw *hw);
void dos_enable(struct aml_vdec_hw *hw);
void dos_enable_hevc(struct aml_vdec_hw *hw);
void aml_start_vdec_hw(struct aml_vdec_hw *hw);
void aml_stop_vdec_hw(struct aml_vdec_hw *hw);
void aml_vdec_reset_core(struct aml_vdec_hw *hw);

/*
 * The CPU is about to write a decoded picture into a capture buffer.  One
 * imported as a DMABUF belongs to its exporter, a DMA heap or a display,
 * whose memory may be cacheable: hand it to the CPU through the exporter.
 * vb2 itself leaves the cache maintenance of imported buffers to it.
 */
static inline void aml_vdec_dst_cpu_begin(struct vb2_buffer *vb)
{
	unsigned int i;

	if (vb->vb2_queue->memory != VB2_MEMORY_DMABUF)
		return;
	for (i = 0; i < vb->num_planes; i++)
		if (vb->planes[i].dbuf)
			dma_buf_begin_cpu_access(vb->planes[i].dbuf,
						 DMA_TO_DEVICE);
}

/*
 * The CPU wrote a decoded picture into a capture buffer.  A cacheable MMAP
 * buffer still has it in dirty cache lines, which vb2 would invalidate on
 * dequeue: write them back first.  An imported DMABUF goes back to its
 * exporter, which writes them back for the devices that read it next - a
 * display scanning it out, say.
 */
static inline void aml_vdec_dst_cpu_written(struct device *dev,
					    struct vb2_buffer *vb)
{
	unsigned int i;

	if (vb->vb2_queue->memory == VB2_MEMORY_DMABUF) {
		for (i = 0; i < vb->num_planes; i++)
			if (vb->planes[i].dbuf)
				dma_buf_end_cpu_access(vb->planes[i].dbuf,
						       DMA_TO_DEVICE);
		return;
	}
	if (!vb->vb2_queue->non_coherent_mem)
		return;
	for (i = 0; i < vb->num_planes; i++)
		dma_sync_single_for_device(dev,
					   vb2_dma_contig_plane_dma_addr(vb, i),
					   vb2_plane_size(vb, i), DMA_TO_DEVICE);
}

/*
 * DOS_SW_RESET3 bits pulsed before a new microcode is handed to the HEVC
 * core.  The two AMRISC CPU resets alone are not enough when the core was
 * running a different codec's microcode.
 */
#define HEVC_LOAD_RESET_MASK	(BIT(12) | BIT(11))

#endif
