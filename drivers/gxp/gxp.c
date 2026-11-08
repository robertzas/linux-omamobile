// SPDX-License-Identifier: GPL-2.0
/*
 * Skeleton for the Google GXP DSP on gs201 ("google,gxp").
 *
 * Nothing here touches a register. Probe maps the AUR window, records the
 * resource layout from the device tree and registers /dev/gxp; create and
 * release keep a token per virtual device so libgxp's two commands have a real
 * lifetime, and the 24-byte info command answers -EOPNOTSUPP until its layout
 * is known. The firmware, the mailboxes, the SSMT windows and the CMU are left
 * alone on purpose.
 */
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

/* Decoded from libgxp.so at 0x12c1f8, 0x12e28c and 0x12e3d4 (U85). */
#define GXP_IOCTL_CREATE_DEVICE	0x40086200u	/* _IOW('b', 0, u64) */
#define GXP_IOCTL_FREE_DEVICE	0x40086201u	/* _IOW('b', 1, u64) */
#define GXP_IOCTL_DEVICE_INFO	0xc0184800u	/* _IOWR('H', 0, 24) */

struct gxp {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *aur;
	resource_size_t aur_size;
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
		dev_dbg(gxp->dev, "device info ioctl: layout unknown\n");
		return -EOPNOTSUPP;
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
	xa_init_flags(&gxp->devices, XA_FLAGS_ALLOC1);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aur");
	if (!res)
		return dev_err_probe(&pdev->dev, -ENODEV, "no aur resource\n");

	gxp->aur_size = resource_size(res);
	gxp->aur = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(gxp->aur))
		return PTR_ERR(gxp->aur);

	gxp->misc.minor = MISC_DYNAMIC_MINOR;
	gxp->misc.name = "gxp";
	gxp->misc.fops = &gxp_fops;
	gxp->misc.parent = &pdev->dev;
	ret = misc_register(&gxp->misc);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "AUR at %pR (%#llx), /dev/gxp registered\n",
		 res, (unsigned long long)res->start);
	dev_info(&pdev->dev,
		 "skeleton only: no register read, no firmware, no mailbox\n");
	return 0;
}

static void gxp_remove(struct platform_device *pdev)
{
	struct gxp *gxp = platform_get_drvdata(pdev);

	misc_deregister(&gxp->misc);
	xa_destroy(&gxp->devices);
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

MODULE_DESCRIPTION("Google GXP DSP skeleton (gs201)");
MODULE_LICENSE("GPL");
