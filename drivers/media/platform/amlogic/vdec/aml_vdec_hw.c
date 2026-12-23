// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Copyright (C) 2025 Amlogic, Inc. All rights reserved
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>

#include "aml_vdec_drv.h"
#include "aml_vdec_hw.h"
#include "aml_vdec_platform.h"
#include "aml_vdec_tee_fw.h"
#include "vp9.h"

#define MHz     (1000000)
#define MC_SIZE (4096 * 16)

static struct pm_pd_s vdec_domain_data[] = {
	[VDEC] = {.name = "vdec", },
	[HVDEC] = {.name = "hvdec", },
};

u32 read_dos_reg(struct aml_vdec_hw *hw, u32 addr)
{
	u32 ret_val;

	regmap_read(hw->map[DOS_BUS], addr, &ret_val);

	return ret_val;
}

static void dos_reg_write_bits(struct aml_vdec_hw *hw, u32 reg, u32 val, int start, int len)
{
	u32 mask = (((1L << (len)) - 1) << (start));

	regmap_update_bits(hw->map[DOS_BUS], reg, mask, val);
}

void dos_enable(struct aml_vdec_hw *hw)
{
	dos_reg_write_bits(hw, DOS_GCLK_EN0, 0x3ff, 0, 10);

	regmap_write(hw->map[DOS_BUS], GCLK_EN, 0x3ff);

	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_CTRL, (1 << 31), 0);
}

/*
 * dos_enable() opens DOS_GCLK_EN0 and GCLK_EN, which are the legacy VDEC-1
 * gates; the HEVC/AV1 core has its own gate in DOS_GCLK_EN3 and nothing had
 * ever opened it.  Measured on a live board: with the HEVC power domain up and
 * hevcf running at 800 MHz, DOS_GCLK_EN3 still read 0, and asking secure world
 * to write microcode into that core hung the board with no oops and no console
 * output at all.  The register itself is plain read/write once the domain is
 * powered, and so is HEVC_ASSIST_SCRATCH_0.
 */
void dos_enable_hevc(struct aml_vdec_hw *hw)
{
	regmap_write(hw->map[DOS_BUS], DOS_GCLK_EN3, 0xffffffff);
}

void aml_vdec_reset_core(struct aml_vdec_hw *hw)
{
	unsigned int mask = 0;

	mask = (1 << 21);

	regmap_update_bits(hw->map[DMC_BUS], 0x0, mask, 0);
	usleep_range(60, 70);
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0,
		     (1 << 3) | (1 << 4) | (1 << 5) | (1 << 7) |
		     (1 << 8) | (1 << 9));
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);
	regmap_update_bits(hw->map[DOS_BUS], VDEC_ASSIST_MMC_CTRL1, 1 << 3, 0);
	regmap_update_bits(hw->map[DOS_BUS], MDEC_PIC_DC_MUX_CTRL, 1 << 31, 0);
	regmap_write(hw->map[DOS_BUS], MDEC_EXTIF_CFG1, 0);

	regmap_update_bits(hw->map[DMC_BUS], 0x0, mask, mask);
}

void aml_start_vdec_hw(struct aml_vdec_hw *hw)
{
	u32 reg_read_val;

	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);

	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, (1 << 12) | (1 << 11));
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);

	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_read_val);

	regmap_write(hw->map[DOS_BUS], MPSR, 0x0001);
}

void aml_stop_vdec_hw(struct aml_vdec_hw *hw)
{
	u32 reg_val = 0;
	int ret;

	regmap_write(hw->map[DOS_BUS], MPSR, 0);
	regmap_write(hw->map[DOS_BUS], CPSR, 0);

	ret = read_poll_timeout_atomic(read_dos_reg, reg_val,
				       !(reg_val & 0x8000),
				       10, 100000, true,
				       hw, IMEM_DMA_CTRL);

	ret = read_poll_timeout_atomic(read_dos_reg, reg_val,
				       !(reg_val & 0x8000),
				       10, 100000, true,
				       hw, LMEM_DMA_CTRL);

	ret = read_poll_timeout_atomic(read_dos_reg, reg_val,
				       !(reg_val & 0xfff),
				       10, 800000, true,
				       hw, WRRSP_LMEM);
	if (ret)
		dev_err(hw->dev, "%s, ctrl %x, rsp %x, pc %x status %x,%x\n",
			__func__, read_dos_reg(hw, LMEM_DMA_CTRL),
			read_dos_reg(hw, WRRSP_LMEM), read_dos_reg(hw, MPC_E),
			read_dos_reg(hw, AV_SCRATCH_J), read_dos_reg(hw, AV_SCRATCH_9));

	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);

	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, (1 << 12) | (1 << 11));
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);

	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);
	regmap_read(hw->map[DOS_BUS], DOS_SW_RESET0, &reg_val);
}

static int vdec_clock_gate_init(struct aml_vdec_hw *hw)
{
	hw->gates[CLK_DOS].id = "dos";
	hw->gates[CLK_VDEC].id = "vdec";
	hw->gates[CLK_HVDEC].id = "hevcf";

	/*
	 * The HEVC core has a second clock for its back end (deblocking, SAO).
	 * Where the boot firmware leaves it off, the first back-end register
	 * write hangs the SoC, so turn it on with hevcf when it is described.
	 */
	hw->hevcb = devm_clk_get_optional(hw->dev, "hevcb");
	if (IS_ERR(hw->hevcb))
		return PTR_ERR(hw->hevcb);

	return devm_clk_bulk_get(hw->dev, CLK_MAX, hw->gates);
}

struct clk_bulk_data *vdec_get_clk_by_name(struct aml_vdec_hw *hw,
					   const char *name)
{
	int i;

	for (i = 0; i < CLK_MAX; i++) {
		if (!strcmp(name, hw->gates[i].id)) {
			if (hw->gates[i].clk)
				return &hw->gates[i];
		}
	}
	return NULL;
}

static int pm_vdec_power_domain_init(struct aml_vdec_hw *hw)
{
	int i, err;
	const struct power_manager_s *pm = hw->pm;
	struct pm_pd_s *pd = pm->pd_data;

	mutex_init(&hw->pm_mutex);

	for (i = 0; i < VDEC_MAX; i++) {
		pd[i].dev = dev_pm_domain_attach_by_name(hw->dev, pd[i].name);
		if (IS_ERR_OR_NULL(pd[i].dev)) {
			err = PTR_ERR(pd[i].dev);
			dev_dbg(hw->dev, "Get %s failed, pm-domain: %d\n",
				pd[i].name, err);
			continue;
		}

		pd[i].link = device_link_add(hw->dev, pd[i].dev,
					     DL_FLAG_PM_RUNTIME |
					     DL_FLAG_STATELESS);
		if (IS_ERR_OR_NULL(pd[i].link)) {
			dev_err(hw->dev, "Adding %s device link failed!\n", pd[i].name);
			return -ENODEV;
		}

		dev_dbg(hw->dev, "power domain: name: %s, dev: %p, link: %p\n",
			pd[i].name, pd[i].dev, pd[i].link);
	}

	return 0;
}

static void pm_vdec_power_domain_release(struct aml_vdec_hw *hw)
{
	int i;
	const struct power_manager_s *pm = hw->pm;
	struct pm_pd_s *pd = pm->pd_data;

	for (i = 0; i < VDEC_MAX; i++) {
		if (!IS_ERR_OR_NULL(pd[i].link))
			device_link_del(pd[i].link);

		if (!IS_ERR_OR_NULL(pd[i].dev))
			dev_pm_domain_detach(pd[i].dev, true);
	}
}

static void dos_local_config(struct aml_vdec_hw *hw, bool is_on, int id)
{
	if (is_on) {
		usleep_range(20, 100);

		switch (id) {
		case VDEC:
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_VDEC, 0);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0xfffffffc);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_VDEC, 0);
			break;
		case HVDEC:
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_HEVC, 0);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, 0xffffffff);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, 0);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_HEVC, 0);
			break;
		default:
			dev_info(hw->dev, "%s on, not found id %d\n", __func__, id);
			break;
		}
	} else {
		switch (id) {
		case VDEC:
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0xfffffffc);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET0, 0);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_VDEC, 0xffffffffUL);
			break;
		case HVDEC:
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, 0xffffffff);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, 0);
			usleep_range(20, 100);
			regmap_write(hw->map[DOS_BUS], DOS_MEM_PD_HEVC, 0xffffffffUL);
			break;
		default:
			dev_info(hw->dev, "%s off, not found id %d\n", __func__, id);
			break;
		}
	}

	dev_dbg(hw->dev, "%s end, id %d, is_on %d\n", __func__, id, is_on);
}

/*
 * The core clock rates come from assigned-clock-rates in the device tree.
 * hevcf_rate overrides the HEVC core's for testing.
 */
static ulong hevcf_rate;
module_param(hevcf_rate, ulong, 0444);
MODULE_PARM_DESC(hevcf_rate, "Override the HEVC core clock in Hz (0 = device tree)");

static void pm_vdec_power_domain_power_on(struct aml_vdec_hw *hw, int id)
{
	const struct power_manager_s *pm = hw->pm;
	struct device *dev = pm->pd_data[id].dev;
	struct clk_bulk_data *gate_node = NULL;

	if (id == VDEC)
		gate_node = vdec_get_clk_by_name(hw, "vdec");
	else if (id == HVDEC)
		gate_node = vdec_get_clk_by_name(hw, "hevcf");

	if (gate_node) {
		clk_prepare_enable(gate_node->clk);
		if (id == HVDEC) {
			if (hevcf_rate)
				clk_set_rate(hw->hevcb, hevcf_rate);
			clk_prepare_enable(hw->hevcb);
			if (hw->hevcb)
				dev_dbg(hw->dev, "hevcb %lu Hz\n",
					clk_get_rate(hw->hevcb));
		}
		if (id == HVDEC && hevcf_rate) {
			clk_set_rate(gate_node->clk, hevcf_rate);
			dev_info(hw->dev, "hevcf %lu Hz\n",
				 clk_get_rate(gate_node->clk));
		}
		dev_dbg(hw->dev, "the %-15s clock on\n", gate_node->id);
	} else {
		dev_info(hw->dev, "clk %d, unreachable\n", id);
	}

	if (dev) {
		pm_runtime_get_sync(dev);
		dev_dbg(dev, "dev: %p link %p the %-15s power on\n",
			dev, pm->pd_data[id].link, pm->pd_data[id].name);
	}

	dos_local_config(hw, 1, id);
}

static void pm_vdec_power_domain_power_off(struct aml_vdec_hw *hw, int id)
{
	const struct power_manager_s *pm = hw->pm;
	struct device *dev = pm->pd_data[id].dev;
	struct clk_bulk_data *gate_node = NULL;

	dos_local_config(hw, 0, id);

	if (dev) {
		pm_runtime_put_sync(dev);
		dev_dbg(dev, "dev: %p link %p the %-15s power off\n",
			dev, pm->pd_data[id].link, pm->pd_data[id].name);
	}

	if (id == VDEC)
		gate_node = vdec_get_clk_by_name(hw, "vdec");
	else if (id == HVDEC)
		gate_node = vdec_get_clk_by_name(hw, "hevcf");

	if (gate_node) {
		if (id == HVDEC)
			clk_disable_unprepare(hw->hevcb);
		clk_disable_unprepare(gate_node->clk);
		dev_dbg(hw->dev, "the %-15s clock off\n", gate_node->id);
	} else {
		dev_info(hw->dev, "clk %d, unreachable\n", id);
	}
}

static bool pm_vdec_power_domain_power_state(struct aml_vdec_hw *hw, int id)
{
	if (hw->pm->pd_data[id].dev)
		return pm_runtime_active(hw->pm->pd_data[id].dev);
	else
		return false;
}

static void vdec_poweron(struct aml_vdec_hw *hw, enum vdec_type_e core)
{
	if (core >= VDEC_MAX)
		return;

	mutex_lock(&hw->pm_mutex);
	if (!hw->pm->pd_data[core].dev)
		goto out;

	hw->pm->pd_data[core].ref_count++;
	if (hw->pm->pd_data[core].ref_count > 1)
		goto out;

	if (hw->pm->power_state(hw, core))
		goto out;

	hw->pm->power_on(hw, core);

out:
	mutex_unlock(&hw->pm_mutex);
}

static void vdec_poweroff(struct aml_vdec_hw *hw, enum vdec_type_e core)
{
	if (core >= VDEC_MAX)
		return;

	mutex_lock(&hw->pm_mutex);
	if (hw->pm->pd_data[core].ref_count == 0)
		goto out;

	hw->pm->pd_data[core].ref_count--;
	if (hw->pm->pd_data[core].ref_count > 0)
		goto out;

	hw->pm->power_off(hw, core);

out:
	mutex_unlock(&hw->pm_mutex);
}

int vdec_enable(struct aml_vdec_hw *hw)
{
	vdec_poweron(hw, VDEC);

	return 0;
}

/*
 * The HEVC core is a second, independent power domain with its own clock
 * ("hevcf") and its own reset in DOS_SW_RESET3.  Nothing in this driver decodes
 * on it yet; it is powered only so secure world has somewhere to put the
 * microcode when the AV1/HEVC load is probed.
 */
int hvdec_enable(struct aml_vdec_hw *hw)
{
	vdec_poweron(hw, HVDEC);

	return 0;
}

int hvdec_disable(struct aml_vdec_hw *hw)
{
	vdec_poweroff(hw, HVDEC);

	return 0;
}

/*
 * VP9 and AV1 share the HEVC core, and once one of them has run the other
 * cannot: it loads, parses a header and never completes a picture.  Putting
 * back every register the other codec changed does not help, reloading the
 * module does - and what a reload does that nothing else here does is power
 * the core's internal memories down and up.  hvdec_disable() cannot be used
 * for that: hvdec_enable() runs for every frame and only counts, so the core
 * never actually goes off.  Cycle the memories and reset the core directly,
 * on a switch only, leaving the power domain, the clock and secure world
 * alone.
 */
int hvdec_switch_codec(struct aml_vdec_hw *hw, int codec)
{
	if (hw->hevc_dirty || (hw->hevc_codec && hw->hevc_codec != codec)) {
		dev_info(hw->dev, "HEVC core: %s, cycling core memories\n",
			 hw->hevc_dirty ? "left dirty" : "codec switch");
		mutex_lock(&hw->pm_mutex);
		dos_local_config(hw, 0, HVDEC);
		dos_local_config(hw, 1, HVDEC);
		mutex_unlock(&hw->pm_mutex);
		hw->hevc_fw = 0;
	}
	hw->hevc_codec = codec;
	hw->hevc_dirty = false;
	return 0;
}

/*
 * Load a microcode into the HEVC core through secure world, unless it is
 * already there. Every decoder context used to load it again, and a browser
 * opens a new context for every seek, quality switch or advert: after a few
 * hundred loads the secure loader answers with TEEC_ERROR_BAD_STATE and
 * stays there until the next power cycle. The image survives in the core
 * until hvdec_switch_codec() cycles the memories.
 */
int hevc_load_fw(struct aml_vdec_hw *hw, int codec, u32 format, u32 core,
		 bool swap, const char *name)
{
	int ret, sm_ret = 0;

	/*
	 * Halt the AMRISC in any case: the previous context may have left it
	 * running, and the decoder start below expects it stopped.
	 */
	regmap_write(hw->map[DOS_BUS], HEVC_MPSR, 0);
	regmap_write(hw->map[DOS_BUS], HEVC_CPSR, 0);

	if (hw->hevc_fw == codec)
		return 0;

	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, HEVC_LOAD_RESET_MASK);
	regmap_write(hw->map[DOS_BUS], DOS_SW_RESET3, 0);

	hw->hevc_swap = false;
	hw->hevc_swap_addr = 0;

	/*
	 * A swap build keeps part of its code in a swap area that secure world
	 * allocates and owns, and secure world tells the microcode where it is
	 * through HEVC_STREAM_SWAP_BUFFER2 while loading.  Clear the register
	 * first, so that what is read back below can only have come from the
	 * load, and not from a VP9 workspace programmed earlier.
	 */
	if (swap)
		regmap_write(hw->map[DOS_BUS], HEVC_STREAM_SWAP_BUFFER2, 0);

	ret = meson_sm_call(hw->sec_fw, SM_LOAD_VIDEO_FW, &sm_ret, format, core,
			    swap, 0, 0);
	if (ret < 0 || sm_ret) {
		dev_err(hw->dev, "%s: microcode load failed %d/%d\n", name, ret,
			sm_ret);
		hw->hevc_fw = 0;
		return -EIO;
	}
	hw->hevc_fw = codec;

	if (swap) {
		hw->hevc_swap = true;
		hw->hevc_swap_addr = read_dos_reg(hw, HEVC_STREAM_SWAP_BUFFER2);
		dev_dbg(hw->dev, "%s: swap area %08x (HEVC_STREAM_SWAP_BUFFER %08x)\n",
			name, hw->hevc_swap_addr,
			read_dos_reg(hw, HEVC_STREAM_SWAP_BUFFER));
		if (!hw->hevc_swap_addr)
			dev_err(hw->dev, "%s: secure world set no swap area\n",
				name);
	}
	return 0;
}

/*
 * Put the swap area address secure world handed over at load time back
 * before the microcode is started, as the vendor driver does for its swap
 * builds: nothing else may own HEVC_STREAM_SWAP_BUFFER2 while a swap build
 * runs, and a microcode that pages code in from a wrong address runs off
 * into whatever it finds there.  Without an address the core must not be
 * started at all.
 */
int hevc_restore_swap(struct aml_vdec_hw *hw)
{
	if (!hw->hevc_swap)
		return 0;
	if (!hw->hevc_swap_addr)
		return -EIO;
	regmap_write(hw->map[DOS_BUS], HEVC_STREAM_SWAP_BUFFER2,
		     hw->hevc_swap_addr);
	return 0;
}

int vdec_disable(struct aml_vdec_hw *hw)
{
	vdec_poweroff(hw, VDEC);

	return 0;
}

static const struct power_manager_s pm[] = {
	[AML_PM_PD] = {
		.pd_data    = vdec_domain_data,
		.init        = pm_vdec_power_domain_init,
		.release    = pm_vdec_power_domain_release,
		.power_on    = pm_vdec_power_domain_power_on,
		.power_off    = pm_vdec_power_domain_power_off,
		.power_state = pm_vdec_power_domain_power_state,
	},
};

static irqreturn_t hevc_irq_handler(int irq, void *priv)
{
	struct aml_vdec_hw *hw = priv;
	int n;

	hw->hevc_irq_status = read_dos_reg(hw, HEVC_ASSIST_SCRATCH_0);
	regmap_write(hw->map[DOS_BUS], HEVC_ASSIST_MBOX0_CLR_REG, 1);

	n = atomic_inc_return(&hw->hevc_irq_count);
	if (hw->hevc_irq_thread_fn)
		return IRQ_WAKE_THREAD;

	/*
	 * Runaway guard for the probe path, which has no state machine to end
	 * a decode.  It must not apply once a real handler is driving the
	 * core: a stream produces a few interrupts per picture, so masking the
	 * mailbox at a fixed count silently stops decoding part way through.
	 */
	if (n > 64)
		regmap_write(hw->map[DOS_BUS], HEVC_ASSIST_MBOX0_MASK, 0);

	return IRQ_HANDLED;
}

static irqreturn_t hevc_irq_thread(int irq, void *priv)
{
	struct aml_vdec_hw *hw = priv;

	if (hw->hevc_irq_thread_fn)
		return hw->hevc_irq_thread_fn(irq, hw->hevc_priv);

	return IRQ_HANDLED;
}

static irqreturn_t vdec_irq_handler(int irq, void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;
	struct aml_vdec_hw *hw = dev->dec_hw;
	irqreturn_t ret = IRQ_HANDLED;

	if (hw->hw_ops.irq_handler)
		ret = hw->hw_ops.irq_handler(irq, priv);

	return ret;
}

static irqreturn_t vdec_threaded_isr_handler(int irq, void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;
	struct aml_vdec_hw *hw = dev->dec_hw;
	irqreturn_t ret = IRQ_HANDLED;

	if (hw->hw_ops.irq_threaded_func)
		ret = hw->hw_ops.irq_threaded_func(irq, priv);

	return ret;
}

struct aml_vdec_hw *vdec_get_hw(void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;

	return dev->dec_hw;
}

static const struct regmap_config dos_regmap_conf = {
	.name = "dos",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x10000,
};

static const struct regmap_config dmc_regmap_conf = {
	.name = "dmc",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x20,
};

int dev_request_hw_resources(void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;
	struct aml_vdec_hw *hw;
	struct platform_device *pdev;
	struct device_node *sm_np;
	void __iomem *reg_base[MAX_REG_BUS];
	struct resource res;
	int i;
	int ret = -1;

	if (!dev || !dev->dec_hw)
		return -1;

	pdev = dev->plat_dev;
	hw = dev->dec_hw;
	hw->dev = &pdev->dev;

	/*
	 * The HEVC/AV1 core signals on its own interrupt (IRQ_HVDEC, the first
	 * entry in the DT, GIC SPI 91) through mailbox 0.  Nothing decodes on
	 * that core yet, so this handler only acknowledges and counts - it is
	 * how the microcode's replies are observed at all.  If it ever storms,
	 * the mask is dropped rather than letting it wedge the board.
	 */
	hw->hevc_irq = platform_get_irq(pdev, IRQ_HVDEC);
	if (hw->hevc_irq >= 0) {
		atomic_set(&hw->hevc_irq_count, 0);
		ret = devm_request_threaded_irq(&pdev->dev, hw->hevc_irq,
						hevc_irq_handler,
						hevc_irq_thread,
						IRQF_ONESHOT, "aml-hevc", hw);
		if (ret)
			dev_warn(&pdev->dev, "hevc irq %d request failed (%d)\n",
				 hw->hevc_irq, ret);
	}

	hw->dec_irq = platform_get_irq(pdev, IRQ_VDEC);
	if (hw->dec_irq < 0) {
		dev_err(&pdev->dev, "get irq failed\n");
		return hw->dec_irq;
	}
	ret = devm_request_threaded_irq(&pdev->dev, hw->dec_irq, vdec_irq_handler,
					vdec_threaded_isr_handler, IRQF_ONESHOT,
					"vdec", dev);
	if (ret) {
		dev_err(&pdev->dev, "failed to install irq %d (%d)",
			hw->dec_irq, ret);
		return -1;
	}

	for (i = 0; i < MAX_REG_BUS; i++) {
		if (of_address_to_resource(pdev->dev.of_node, i, &res)) {
			dev_err(&pdev->dev, "of_address_to_resource %d failed\n", i);
			return -EINVAL;
		}
		reg_base[i] = devm_ioremap_resource(&pdev->dev, &res);

		if (IS_ERR(reg_base[i]))
			return PTR_ERR(reg_base[i]);

		if (i == DOS_BUS) {
			hw->map[i] = devm_regmap_init_mmio(&pdev->dev, reg_base[i],
							   &dos_regmap_conf);
		} else if (i == DMC_BUS) {
			hw->map[i] = devm_regmap_init_mmio(&pdev->dev, reg_base[i],
							   &dmc_regmap_conf);
		}

		if (IS_ERR(hw->map[i]))
			return PTR_ERR(hw->map[i]);

		dev_dbg(&pdev->dev, "%s, res start %llx, end %llx, iomap: %p\n",
			__func__, (unsigned long long)res.start,
			(unsigned long long)res.end, reg_base[i]);
	}
	hw->canvas = meson_canvas_get(&pdev->dev);
	if (IS_ERR(hw->canvas))
		return PTR_ERR(hw->canvas);

	sm_np = of_parse_phandle(pdev->dev.of_node, "secure-monitor", 0);
	if (IS_ERR(sm_np))
		return PTR_ERR(hw->canvas);

	hw->sec_fw = meson_sm_get(sm_np);
	of_node_put(sm_np);
	if (IS_ERR(hw->sec_fw))
		return PTR_ERR(hw->sec_fw);

	hw->pm = &pm[dev->pvdec_data->power_type];
	if (hw->pm->init) {
		ret = hw->pm->init(hw);
		if (ret < 0) {
			dev_err(&pdev->dev, "power mgr init failed!\n");
			return ret;
		}
	}

	ret = vdec_clock_gate_init(hw);
	if (ret) {
		dev_err(&pdev->dev, "clk bulk init failed!\n");
		return ret;
	}

	ret = aml_tee_fw_preload(hw);
	if (ret)
		dev_warn(&pdev->dev,
			 "TEE firmware preload failed (%d), continuing in case secure world already holds the ucode\n",
			 ret);

	dev_dbg(&pdev->dev, "##Amlogic hw resource init OK##\n");

	return 0;
}

void dev_destroy_hw_resources(void *priv)
{
	struct aml_vdec_dev *dev = (struct aml_vdec_dev *)priv;
	struct aml_vdec_hw *hw;

	if (!dev || !dev->dec_hw)
		return;

	hw = dev->dec_hw;

	if (hw->pm->release)
		hw->pm->release(hw);

	dev_dbg(hw->dev, "##Amlogic hw resource release OK##\n");
}
