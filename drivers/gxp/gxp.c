// SPDX-License-Identifier: GPL-2.0
/*
 * Google GXP DSP on gs201 ("google,gxp").
 *
 * Probe maps the AUR and CMU windows, records the firmware carveouts from the
 * device tree and registers /dev/gxp; it touches no register. The first
 * bring-up step is gated behind the "bringup" sysfs attribute: it asks ACPM
 * for the Aurora power state, starts the TOP PSM, reads the Aurora revision
 * and the four processor IDs, then powers the block back off. That read is
 * the owner-gated step in device/cheetah/TPU-PLAN.md, because the block's
 * power state at Linux boot is not known yet.
 *
 * Firmware loading, the AUR IOMMU, the mailboxes, SSMT and CMU DVFS beyond
 * the initial mux are deliberately left for the next steps.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

/* Decoded from libgxp.so at 0x12c1f8, 0x12e28c and 0x12e3d4 (U85). */
#define GXP_IOCTL_CREATE_DEVICE	0x40086200u	/* _IOW('b', 0, u64) */
#define GXP_IOCTL_FREE_DEVICE	0x40086201u	/* _IOW('b', 1, u64) */
#define GXP_IOCTL_DEVICE_INFO	0xc0184800u	/* _IOWR('H', 0, 24) */

/* Amalthea CSR layout (Google's GPL-2.0 gxp gs201 source). */
#define GXP_NUM_CORES			4
#define GXP_REG_AURORA_REVISION		0x80000
#define GXP_REG_CORE_0			0x200000
#define GXP_REG_CORE_CSR(core, off)	(GXP_REG_CORE_0 + 0x10000 * (core) + (off))
#define GXP_REG_CORE_PROCESSOR_ID(core)	GXP_REG_CORE_CSR(core, 0x4004)

/* LPM PSM registers, absolute AUR offsets. TOP is PSM 4 on Amalthea. */
#define GXP_LPM_PSM_0			0x41000
#define GXP_LPM_PSM_SIZE		0x1000
#define GXP_LPM_PSM_TOP			4
#define GXP_LPM_PSM_CFG			0x680
#define GXP_LPM_PSM_START		0x684
#define GXP_LPM_PSM_STATUS		0x688
#define GXP_LPM_PSM_START_BIT		0x1
#define GXP_LPM_PSM_INIT_DONE		0x80
#define GXP_LPM_PSM_STATE_VALID		0x10
#define GXP_LPM_PSM_HW_MODE		0x0
#define GXP_LPM_REG_ENABLE_STATE_1	0x180
#define GXP_LPM_REG_ENABLE_STATE_2	0x280
#define GXP_LPM_TIMEOUT_US		100000

#define GXP_CMU_PLL_CON0_PLL_AUR	0x100
#define GXP_CMU_PLL_CON0_NOC_USER	0x610
#define GXP_CMU_MUX_NORMAL		1
#define GXP_CMU_MUX_SHIFT		4

/*
 * ACPM DVFS: the AUR domain, on the DVFS channel used by the other gs201
 * domains. The rate is in kHz; the protocol takes Hz.
 */
#define GXP_AUR_DVFS_DOMAIN		17
#define GXP_AUR_DVFS_CHAN		0
#define GXP_AUR_INIT_RATE_KHZ		178000

struct gxp {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *aur;
	resource_size_t aur_size;
	void __iomem *cmu;
	resource_size_t cmu_size;
	struct acpm_handle *acpm;
	struct device *gsa_dev;
	phys_addr_t fw_paddr;
	resource_size_t fw_size;
	phys_addr_t scratchpad_paddr;
	resource_size_t scratchpad_size;
	struct mutex lock;		/* serializes the bring-up */
	bool powered;
	bool brought_up;
	struct xarray devices;
};

static long gxp_create_device(struct gxp *gxp, unsigned long arg)
{
	u64 request, reply;
	u32 handle;
	void *token;
	int ret;

	if (copy_from_user(&request, (void __user *)arg, sizeof(request)))
		return -EFAULT;

	token = kzalloc(sizeof(handle), GFP_KERNEL);
	if (!token)
		return -ENOMEM;

	ret = xa_alloc(&gxp->devices, &handle, token, XA_LIMIT(1, U32_MAX),
		       GFP_KERNEL);
	if (ret) {
		kfree(token);
		return ret;
	}

	/* The 8-byte argument is an input (libgxp passes 7); echo the handle. */
	dev_dbg(gxp->dev, "create device: request %llu, handle %u\n",
		request, handle);

	reply = handle;
	if (copy_to_user((void __user *)arg, &reply, sizeof(reply))) {
		xa_erase(&gxp->devices, handle);
		kfree(token);
		return -EFAULT;
	}
	return 0;
}

static long gxp_free_device(struct gxp *gxp, unsigned long arg)
{
	u64 handle;
	void *token;

	if (copy_from_user(&handle, (void __user *)arg, sizeof(handle)))
		return -EFAULT;
	if (handle > U32_MAX)
		return -ENOENT;

	token = xa_erase(&gxp->devices, handle);
	if (!token)
		return -ENOENT;
	kfree(token);
	dev_dbg(gxp->dev, "free device: handle %llu\n", handle);
	return 0;
}

/*
 * The 24-byte info command. libgxp.so's caller (0x12e27c) passes
 * { u64 object, u32 0, u32 0x00080002, u64 0 } and checks only the return
 * value, so the first step is to answer it and log what it sends; the echoed
 * buffer is unchanged until the reply layout is confirmed on the service.
 */
static long gxp_device_info(struct gxp *gxp, unsigned long arg)
{
	u32 buf[6];

	if (copy_from_user(buf, (void __user *)arg, sizeof(buf)))
		return -EFAULT;

	dev_info(gxp->dev, "device info: in %08x %08x %08x %08x %08x %08x\n",
		 buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);

	if (copy_to_user((void __user *)arg, buf, sizeof(buf)))
		return -EFAULT;
	return 0;
}

static long gxp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct miscdevice *misc = file->private_data;
	struct gxp *gxp = container_of(misc, struct gxp, misc);

	switch (cmd) {
	case GXP_IOCTL_CREATE_DEVICE:
		return gxp_create_device(gxp, arg);
	case GXP_IOCTL_FREE_DEVICE:
		return gxp_free_device(gxp, arg);
	case GXP_IOCTL_DEVICE_INFO:
		return gxp_device_info(gxp, arg);
	default:
		return -ENOTTY;
	}
}

static int gxp_open(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations gxp_fops = {
	.owner		= THIS_MODULE,
	.open		= gxp_open,
	.unlocked_ioctl	= gxp_ioctl,
};

static int gxp_acpm_init(struct gxp *gxp)
{
	struct acpm_handle *handle;
	struct device_node *np;

	handle = devm_acpm_get_by_phandle(gxp->dev);
	if (IS_ERR(handle)) {
		np = of_find_compatible_node(NULL, NULL,
					     "google,gs201-acpm-ipc");
		if (!np)
			return PTR_ERR(handle);
		handle = devm_acpm_get_by_node(gxp->dev, np);
		of_node_put(np);
	}
	if (IS_ERR(handle))
		return PTR_ERR(handle);
	if (!handle->ops || !handle->ops->dvfs.set_rate)
		return -ENODEV;

	gxp->acpm = handle;
	return 0;
}

static int gxp_acpm_set_rate(struct gxp *gxp, unsigned long khz)
{
	return gxp->acpm->ops->dvfs.set_rate(gxp->acpm, GXP_AUR_DVFS_CHAN,
					    GXP_AUR_DVFS_DOMAIN, khz * 1000);
}

static void gxp_cmu_set_mux(struct gxp *gxp, unsigned int state)
{
	if (!gxp->cmu)
		return;

	writel(state << GXP_CMU_MUX_SHIFT,
	       gxp->cmu + GXP_CMU_PLL_CON0_PLL_AUR);
	writel(state << GXP_CMU_MUX_SHIFT,
	       gxp->cmu + GXP_CMU_PLL_CON0_NOC_USER);
}

static void __iomem *gxp_lpm_psm_reg(struct gxp *gxp, unsigned int psm,
				     unsigned int offset)
{
	return gxp->aur + GXP_LPM_PSM_0 + GXP_LPM_PSM_SIZE * psm + offset;
}

static int gxp_lpm_top_init(struct gxp *gxp)
{
	unsigned int i;
	u32 status;

	status = readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP,
				       GXP_LPM_PSM_STATUS));
	if (status & GXP_LPM_PSM_STATE_VALID)
		return 0;

	writel(GXP_LPM_PSM_START_BIT,
	       gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP, GXP_LPM_PSM_START));

	for (i = 0; i < GXP_LPM_TIMEOUT_US; i++) {
		status = readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP,
					       GXP_LPM_PSM_STATUS));
		if (status & GXP_LPM_PSM_INIT_DONE)
			break;
		udelay(1);
	}
	if (i == GXP_LPM_TIMEOUT_US)
		return -ETIMEDOUT;

	writel(GXP_LPM_PSM_HW_MODE,
	       gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP, GXP_LPM_PSM_CFG));
	return 0;
}

static void gxp_lpm_top_destroy(struct gxp *gxp)
{
	writel(0, gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP,
				  GXP_LPM_REG_ENABLE_STATE_1));
	writel(0, gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_TOP,
				  GXP_LPM_REG_ENABLE_STATE_2));
}

static void gxp_power_off(struct gxp *gxp);

static int gxp_power_on(struct gxp *gxp)
{
	int ret;

	if (gxp->powered)
		return 0;
	if (!gxp->acpm)
		return -ENODEV;

	ret = pm_runtime_resume_and_get(gxp->dev);
	if (ret) {
		dev_err(gxp->dev, "pm_runtime_resume_and_get failed: %d\n", ret);
		return ret;
	}

	ret = gxp_acpm_set_rate(gxp, GXP_AUR_INIT_RATE_KHZ);
	if (ret) {
		dev_err(gxp->dev, "ACPM AUR domain %u rate %u failed: %d\n",
			GXP_AUR_DVFS_DOMAIN, GXP_AUR_INIT_RATE_KHZ, ret);
		pm_runtime_put_sync(gxp->dev);
		return ret;
	}
	gxp->powered = true;
	gxp_cmu_set_mux(gxp, GXP_CMU_MUX_NORMAL);

	ret = gxp_lpm_top_init(gxp);
	if (ret) {
		dev_err(gxp->dev, "TOP PSM init failed: %d\n", ret);
		gxp_power_off(gxp);
		return ret;
	}
	return 0;
}

static void gxp_power_off(struct gxp *gxp)
{
	if (!gxp->powered)
		return;

	gxp_lpm_top_destroy(gxp);
	gxp_cmu_set_mux(gxp, GXP_CMU_MUX_NORMAL);
	if (gxp->acpm)
		gxp_acpm_set_rate(gxp, 0);
	pm_runtime_put_sync(gxp->dev);
	gxp->powered = false;
}

/*
 * The first bring-up step: power BLK_AUR, read what the block reports, and
 * power it off. Nothing here is called at probe; the sysfs attribute is the
 * gate. A read of an unpowered AUR block aborts the SoC, so this step needs
 * the owner's go in the TPU plan.
 */
static int gxp_hw_bringup(struct gxp *gxp)
{
	unsigned int core;
	u32 revision;
	int ret;

	mutex_lock(&gxp->lock);
	if (gxp->brought_up) {
		ret = 0;
		goto out;
	}

	ret = gxp_power_on(gxp);
	if (ret)
		goto out;

	revision = readl(gxp->aur + GXP_REG_AURORA_REVISION);
	dev_info(gxp->dev, "Aurora revision: 0x%08x\n", revision);

	for (core = 0; core < GXP_NUM_CORES; core++) {
		u32 proc_id;

		proc_id = readl(gxp->aur +
				GXP_REG_CORE_PROCESSOR_ID(core));
		dev_info(gxp->dev,
			 "Aurora core %u processor ID: 0x%08x\n",
			 core, proc_id);
	}

	gxp_power_off(gxp);
	gxp->brought_up = true;
out:
	mutex_unlock(&gxp->lock);
	return ret;
}

static ssize_t bringup_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct gxp *gxp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", gxp->brought_up);
}

static ssize_t bringup_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct gxp *gxp = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!enable)
		return count;

	ret = gxp_hw_bringup(gxp);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(bringup);

static struct attribute *gxp_attrs[] = {
	&dev_attr_bringup.attr,
	NULL,
};

static const struct attribute_group gxp_attr_group = {
	.attrs = gxp_attrs,
};

static int gxp_get_rmem(struct gxp *gxp, const char *name,
			phys_addr_t *paddr, resource_size_t *size)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(gxp->dev->of_node, name, 0);
	if (!np) {
		dev_warn(gxp->dev, "no %s reserved memory\n", name);
		return -ENODEV;
	}

	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret) {
		dev_err(gxp->dev, "%s is not a memory region: %d\n", name, ret);
		return ret;
	}

	*paddr = res.start;
	*size = resource_size(&res);
	return 0;
}

static void gxp_get_gsa(struct gxp *gxp)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_parse_phandle(gxp->dev->of_node, "gsa-device", 0);
	if (!np)
		return;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return;

	gxp->gsa_dev = get_device(&pdev->dev);
	put_device(&pdev->dev);
}

static int gxp_probe(struct platform_device *pdev)
{
	struct gxp *gxp;
	struct resource *res;
	int ret;

	gxp = devm_kzalloc(&pdev->dev, sizeof(*gxp), GFP_KERNEL);
	if (!gxp)
		return -ENOMEM;

	gxp->dev = &pdev->dev;
	platform_set_drvdata(pdev, gxp);
	mutex_init(&gxp->lock);
	xa_init_flags(&gxp->devices, XA_FLAGS_ALLOC1);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aur");
	if (!res)
		return dev_err_probe(&pdev->dev, -ENODEV, "no aur resource\n");

	gxp->aur_size = resource_size(res);
	gxp->aur = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(gxp->aur))
		return PTR_ERR(gxp->aur);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cmu");
	if (res) {
		gxp->cmu_size = resource_size(res);
		gxp->cmu = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(gxp->cmu)) {
			ret = PTR_ERR(gxp->cmu);
			gxp->cmu = NULL;
			dev_warn(&pdev->dev, "CMU not mapped: %d\n", ret);
		}
	}

	ret = gxp_get_rmem(gxp, "gxp-fw-region", &gxp->fw_paddr,
			   &gxp->fw_size);
	if (!ret)
		dev_info(&pdev->dev, "firmware carveout %pap+%#llx\n",
			 &gxp->fw_paddr,
			 (unsigned long long)gxp->fw_size);

	ret = gxp_get_rmem(gxp, "gxp-scratchpad-region",
			   &gxp->scratchpad_paddr, &gxp->scratchpad_size);
	if (!ret)
		dev_info(&pdev->dev, "scratchpad %pap+%#llx\n",
			 &gxp->scratchpad_paddr,
			 (unsigned long long)gxp->scratchpad_size);

	ret = gxp_acpm_init(gxp);
	if (ret)
		dev_warn(&pdev->dev,
			 "ACPM AUR domain unavailable: %d; bringup will fail\n",
			 ret);

	gxp_get_gsa(gxp);

	pm_runtime_enable(&pdev->dev);

	gxp->misc.minor = MISC_DYNAMIC_MINOR;
	gxp->misc.name = "gxp";
	gxp->misc.fops = &gxp_fops;
	gxp->misc.parent = &pdev->dev;
	ret = misc_register(&gxp->misc);
	if (ret) {
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	ret = device_add_group(&pdev->dev, &gxp_attr_group);
	if (ret) {
		misc_deregister(&gxp->misc);
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	dev_info(&pdev->dev, "AUR mapped (%#llx), /dev/gxp registered\n",
		 (unsigned long long)gxp->aur_size);
	dev_info(&pdev->dev,
		 "no register read at probe; write 1 to bringup to read AUR\n");
	return 0;
}

static void gxp_remove(struct platform_device *pdev)
{
	struct gxp *gxp = platform_get_drvdata(pdev);

	device_remove_group(&pdev->dev, &gxp_attr_group);
	misc_deregister(&gxp->misc);
	gxp_power_off(gxp);
	pm_runtime_disable(&pdev->dev);
	put_device(gxp->gsa_dev);
	xa_destroy(&gxp->devices);
	mutex_destroy(&gxp->lock);
}

static const struct of_device_id gxp_of_match[] = {
	{ .compatible = "google,gxp" },
	{ }
};
MODULE_DEVICE_TABLE(of, gxp_of_match);

static struct platform_driver gxp_driver = {
	.probe	= gxp_probe,
	.remove	= gxp_remove,
	.driver	= {
		.name		= "gxp",
		.of_match_table	= gxp_of_match,
	},
};
module_platform_driver(gxp_driver);

MODULE_DESCRIPTION("Google GXP DSP (gs201)");
MODULE_LICENSE("GPL");
