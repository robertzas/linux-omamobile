// SPDX-License-Identifier: GPL-2.0
/*
 * Janeiro platform device driver for the Google Edge TPU ML accelerator.
 *
 * Copyright (C) 2020 Google, Inc.
 */

#include <linux/acpm_dvfs.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

#include "edgetpu-config.h"
#include "edgetpu-internal.h"
#include "edgetpu-mobile-platform.h"
#include "janeiro-platform.h"

#include "edgetpu-mobile-platform.c"

static const struct of_device_id edgetpu_of_match[] = {
	/* TODO(b/190677977): remove  */
	{ .compatible = "google,darwinn", },
	{ .compatible = "google,edgetpu-gs201", },
	{ /* end of list */ },
};

MODULE_DEVICE_TABLE(of, edgetpu_of_match);

/*
 * BLK_TPU loses its register state when pd_tpu turns off. Google's gs201 PMU
 * driver (the CAL sequence "blkpwr_tpu") reads these registers before the
 * domain goes off and writes them back once it is on again and the DTZPC is
 * restored; the upstream power-domain driver only switches the domain, so
 * janeiro does the same from the domain's notifier. The list and its order
 * follow that sequence: CMU_TPU (PLL_TPU, its dividers and muxes, the
 * Q-channels), then two SYSREG_TPU bus settings.
 *
 * The TPU's S2MPU is in the domain too. Google's pKVM S2MPU driver programs it
 * after every power-on; without one, the configuration the bootloader left (S2MPU
 * off, page-table-walk checks off) is what the TPU has run with since boot, so
 * it is kept the same way. Its reset state is on with every permission clear,
 * which stops the SysMMU's page-table walks for the TPU's contexts.
 */
enum janeiro_blk { JANEIRO_CMU, JANEIRO_SYSREG, JANEIRO_S2MPU };

struct janeiro_blk_reg {
	u8 blk;
	u16 offset;
};

#define JANEIRO_CMU_PLL_CON3		0x010c
#define JANEIRO_CMU_PLL_ENABLE		BIT(31)
#define JANEIRO_CMU_PLL_LOCKED		BIT(29)
#define JANEIRO_CMU_CONTROLLER_OPTION	0x0800
#define JANEIRO_CMU_OPTION_PWR_DOWN	BIT(24)
#define JANEIRO_S2MPU_ALL_INVALIDATION	0x1000

static const struct janeiro_blk_reg janeiro_blk_regs[] = {
	{ JANEIRO_CMU, 0x0000 },	/* PLL_LOCKTIME_PLL_TPU */
	{ JANEIRO_CMU, 0x0108 },	/* PLL_CON2_PLL_TPU */
	{ JANEIRO_CMU, 0x0110 },	/* PLL_CON4_PLL_TPU */
	{ JANEIRO_CMU, 0x1800 },	/* DIV_CLK_TPU_NOCP */
	{ JANEIRO_CMU, 0x1804 },	/* DIV_CLK_TPU_NOCP_LH */
	{ JANEIRO_CMU, 0x1808 },	/* DIV_CLK_TPU_TPU */
	{ JANEIRO_CMU, 0x180c },	/* DIV_CLK_TPU_TPUCTL */
	{ JANEIRO_CMU, 0x1810 },	/* DIV_CLK_TPU_TPUCTL_DBG */
	{ JANEIRO_CMU, 0x1000 },	/* MUX_CLK_TPU_TPU */
	{ JANEIRO_CMU, 0x1004 },	/* MUX_CLK_TPU_TPUCTL */
	{ JANEIRO_CMU, 0x0600 },	/* MUX_CLKCMU_TPU_NOC_USER */
	{ JANEIRO_CMU, 0x0610 },	/* MUX_CLKCMU_TPU_TPUCTL_USER */
	{ JANEIRO_CMU, 0x0620 },	/* MUX_CLKCMU_TPU_TPU_USER */
	{ JANEIRO_CMU, 0x0630 },	/* MUX_CLKCMU_TPU_UART_USER */
	{ JANEIRO_CMU, JANEIRO_CMU_PLL_CON3 },	/* then wait for the lock */
	{ JANEIRO_CMU, 0x0100 },	/* PLL_CON0_PLL_TPU */
	{ JANEIRO_CMU, 0x0104 },	/* PLL_CON1_PLL_TPU */
	{ JANEIRO_CMU, 0x302c },	/* QCH_CON_BUSIF_HPMTPU */
	{ JANEIRO_CMU, 0x3030 },	/* QCH_CON_D_TZPC_TPU */
	{ JANEIRO_CMU, 0x3034 },	/* QCH_CON_GPC_TPU */
	{ JANEIRO_CMU, 0x3038 },	/* QCH_CON_LH_ACEL_SI_D_TPU */
	{ JANEIRO_CMU, 0x303c },	/* QCH_CON_LH_ATB_MI_LT0_TPU_CPUCL0_CD */
	{ JANEIRO_CMU, 0x3040 },	/* QCH_CON_LH_ATB_MI_LT1_TPU_CPUCL0_CD */
	{ JANEIRO_CMU, 0x3044 },	/* QCH_CON_LH_ATB_SI_LT0_TPU_CPUCL0_CD */
	{ JANEIRO_CMU, 0x3048 },	/* QCH_CON_LH_ATB_SI_LT0_TPU_CPUCL0 */
	{ JANEIRO_CMU, 0x304c },	/* QCH_CON_LH_ATB_SI_LT1_TPU_CPUCL0_CD */
	{ JANEIRO_CMU, 0x3050 },	/* QCH_CON_LH_ATB_SI_LT1_TPU_CPUCL0 */
	{ JANEIRO_CMU, 0x3054 },	/* QCH_CON_LH_AXI_MI_P_TPU_CU */
	{ JANEIRO_CMU, 0x3058 },	/* QCH_CON_LH_AXI_SI_P_TPU_CU */
	{ JANEIRO_CMU, 0x305c },	/* QCH_CON_PPMU_TPU */
	{ JANEIRO_CMU, 0x3068 },	/* QCH_CON_SLH_AXI_MI_P_TPU */
	{ JANEIRO_CMU, 0x306c },	/* QCH_CON_SSMT_TPU */
	{ JANEIRO_CMU, 0x3070 },	/* QCH_CON_SYSMMU_TPU_S1 */
	{ JANEIRO_CMU, 0x3074 },	/* QCH_CON_SYSMMU_TPU_S2 */
	{ JANEIRO_CMU, 0x3078 },	/* QCH_CON_SYSREG_TPU */
	{ JANEIRO_CMU, 0x307c },	/* QCH_CON_TPU_CMU_TPU */
	{ JANEIRO_CMU, JANEIRO_CMU_CONTROLLER_OPTION },
	{ JANEIRO_SYSREG, 0x0104 },	/* BUS_COMPONENT_DRCG_EN */
	{ JANEIRO_SYSREG, 0x0108 },	/* MEMCLK */
	{ JANEIRO_S2MPU, 0x0010 },	/* CFG */
	{ JANEIRO_S2MPU, 0x0004 },	/* CTRL1 */
	{ JANEIRO_S2MPU, 0x0000 },	/* CTRL0, last: it turns the S2MPU on */
};

static void __iomem *janeiro_blk_base(struct janeiro_platform_dev *jpdev, u8 blk)
{
	switch (blk) {
	case JANEIRO_CMU:
		return jpdev->cmu;
	case JANEIRO_SYSREG:
		return jpdev->sysreg;
	default:
		return jpdev->s2mpu;
	}
}

/* Set shareability for enabling IO coherency in Janeiro. */
static void janeiro_set_shareability(struct janeiro_platform_dev *jpdev)
{
	writel_relaxed(SHAREABLE_WRITE | SHAREABLE_READ | INNER_SHAREABLE,
		       jpdev->sysreg + EDGETPU_SYSREG_TPU_SHAREABILITY);
}

static void janeiro_blk_save(struct janeiro_platform_dev *jpdev)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(janeiro_blk_regs); i++) {
		const struct janeiro_blk_reg *reg = &janeiro_blk_regs[i];

		jpdev->blk_saved[i] = readl(janeiro_blk_base(jpdev, reg->blk) + reg->offset);
	}
	jpdev->blk_valid = true;
	/* The CAL off sequence: CMU_TPU's controller option, then the PMU. */
	writel(readl(jpdev->cmu + JANEIRO_CMU_CONTROLLER_OPTION) & ~JANEIRO_CMU_OPTION_PWR_DOWN,
	       jpdev->cmu + JANEIRO_CMU_CONTROLLER_OPTION);
}

static void janeiro_blk_restore(struct janeiro_platform_dev *jpdev)
{
	struct device *dev = jpdev->mobile_dev.edgetpu_dev.dev;
	int i;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(janeiro_blk_regs); i++) {
		const struct janeiro_blk_reg *reg = &janeiro_blk_regs[i];
		void __iomem *addr = janeiro_blk_base(jpdev, reg->blk) + reg->offset;

		writel(jpdev->blk_saved[i], addr);
		if (reg->blk == JANEIRO_CMU && reg->offset == JANEIRO_CMU_PLL_CON3 &&
		    (jpdev->blk_saved[i] & JANEIRO_CMU_PLL_ENABLE) &&
		    readl_poll_timeout_atomic(addr, val, val & JANEIRO_CMU_PLL_LOCKED, 1, 10000))
			dev_err(dev, "PLL_TPU did not lock after the power-on\n");
	}
	writel(1, jpdev->s2mpu + JANEIRO_S2MPU_ALL_INVALIDATION);
}

static void janeiro_pd_notifier_remove(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static int janeiro_pd_notifier(struct notifier_block *nb, unsigned long action, void *data)
{
	struct janeiro_platform_dev *jpdev = container_of(nb, struct janeiro_platform_dev, pd_nb);

	switch (action) {
	case GENPD_NOTIFY_PRE_OFF:
		janeiro_blk_save(jpdev);
		break;
	case GENPD_NOTIFY_ON:
		if (jpdev->blk_valid)
			janeiro_blk_restore(jpdev);
		else
			dev_warn(jpdev->mobile_dev.edgetpu_dev.dev,
				 "pd_tpu came on with no saved BLK_TPU state\n");
		janeiro_set_shareability(jpdev);
		break;
	}
	return NOTIFY_OK;
}

static int janeiro_parse_set_dt_property(struct edgetpu_mobile_platform_dev *etmdev)
{
	int ret;
	u32 reg;
	struct edgetpu_dev *etdev = &etmdev->edgetpu_dev;
	struct janeiro_platform_dev *jpdev = to_janeiro_dev(etdev);
	struct device *dev = etdev->dev;
	struct platform_device *pdev = to_platform_device(dev);

	ret = edgetpu_mobile_platform_set_fw_ctx_memory(etmdev);
	if (ret) {
		etdev_err(etdev, "Failed to initialize fw context memory: %d", ret);
		return ret;
	}

	ret = of_property_read_u32(dev->of_node, "edgetpu,shareability", &reg);
	if (ret)
		return dev_err_probe(dev, ret, "no edgetpu,shareability\n");
	jpdev->sysreg = devm_ioremap(dev, reg, PAGE_SIZE);
	if (!jpdev->sysreg)
		return -ENOMEM;
	janeiro_set_shareability(jpdev);

	if (!dev->pm_domain)
		return 0;
	/* The domain turns off when idle: keep what it would lose. */
	jpdev->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(jpdev->cmu))
		return dev_err_probe(dev, PTR_ERR(jpdev->cmu), "no CMU_TPU registers\n");
	jpdev->s2mpu = devm_platform_ioremap_resource_byname(pdev, "s2mpu");
	if (IS_ERR(jpdev->s2mpu))
		return dev_err_probe(dev, PTR_ERR(jpdev->s2mpu), "no S2MPU registers\n");
	jpdev->blk_saved = devm_kcalloc(dev, ARRAY_SIZE(janeiro_blk_regs),
					sizeof(*jpdev->blk_saved), GFP_KERNEL);
	if (!jpdev->blk_saved)
		return -ENOMEM;
	jpdev->pd_nb.notifier_call = janeiro_pd_notifier;
	ret = dev_pm_genpd_add_notifier(dev, &jpdev->pd_nb);
	if (ret)
		return dev_err_probe(dev, ret, "cannot watch pd_tpu\n");
	/* genpd keeps the notifier past unbind unless it is removed. */
	return devm_add_action_or_reset(dev, janeiro_pd_notifier_remove, dev);
}

static int janeiro_platform_after_probe(struct edgetpu_mobile_platform_dev *etmdev)
{
	return janeiro_parse_set_dt_property(etmdev);
}

static int edgetpu_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct janeiro_platform_dev *jpdev;
	struct edgetpu_mobile_platform_dev *etmdev;
	int ret;

	jpdev = devm_kzalloc(dev, sizeof(*jpdev), GFP_KERNEL);
	if (!jpdev)
		return -ENOMEM;

	etmdev = &jpdev->mobile_dev;
	etmdev->after_probe = janeiro_platform_after_probe;

	/*
	 * The PM create below asks ACPM for the TPU's initial power state, so
	 * the handle must exist before the common probe runs.
	 */
	ret = edgetpu_acpm_init(dev);
	if (ret) {
		dev_err(dev, "failed to get the ACPM handle: %d\n", ret);
		return ret;
	}

	return edgetpu_mobile_platform_probe(pdev, etmdev);
}

static void edgetpu_platform_remove(struct platform_device *pdev)
{
	(void)edgetpu_mobile_platform_remove(pdev);
}

#if IS_ENABLED(CONFIG_PM_SLEEP)

static int edgetpu_platform_suspend(struct device *dev)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	return edgetpu_pm_suspend(etdev);
}

static int edgetpu_platform_resume(struct device *dev)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	return edgetpu_pm_resume(etdev);
}

#endif /* IS_ENABLED(CONFIG_PM_SLEEP) */

static const struct dev_pm_ops edgetpu_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(edgetpu_platform_suspend,
				edgetpu_platform_resume)
};

/*
 * BLK_TPU's clock state exists only while the driver is bound (see
 * janeiro_blk_regs): once it is unbound, pd_tpu turns off with nothing
 * saved, and a TPU powered on again by a new probe runs unclocked and hangs
 * the SoC at its first register access. So the driver cannot be unbound and
 * the module has no exit.
 */
static struct platform_driver edgetpu_platform_driver = {
	.probe = edgetpu_platform_probe,
	.remove = edgetpu_platform_remove,
	.driver = {
		.name = "edgetpu_platform",
		.of_match_table = edgetpu_of_match,
		.pm = &edgetpu_pm_ops,
		.suppress_bind_attrs = true,
	},
};

static int __init edgetpu_platform_init(void)
{
	int ret;

	ret = edgetpu_init();
	if (ret)
		return ret;
	return platform_driver_register(&edgetpu_platform_driver);
}

MODULE_DESCRIPTION("Google Edge TPU platform driver");
MODULE_LICENSE("GPL v2");
module_init(edgetpu_platform_init);
MODULE_FIRMWARE(EDGETPU_DEFAULT_FIRMWARE_NAME);
