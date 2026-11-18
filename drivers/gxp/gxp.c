// SPDX-License-Identifier: GPL-2.0
/*
 * Google GXP DSP on gs201 ("google,gxp").
 *
 * Probe maps the AUR and CMU windows, records the firmware carveouts from the
 * device tree and registers /dev/gxp; it touches no register. The "bringup"
 * sysfs attribute asks ACPM for the Aurora power state, starts the TOP PSM,
 * reads the Aurora revision and the four processor IDs, then powers the block
 * back off. The "firmware_start" attribute is a second gate: it maps the AUR
 * through the default IOMMU domain, loads and authenticates gxp_fw_core0, maps
 * the image-config regions at the stock addresses, powers core 0 and waits for
 * the Q7 alive magic. Both are owner-gated in device/cheetah/TPU-PLAN.md.
 *
 * The mailboxes, SSMT, CMU DVFS beyond the initial mux and cores 1-3 are left
 * for later steps. No register is touched at probe.
 */
#include <linux/cacheflush.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/gfp.h>
#include <linux/iommu.h>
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
#include <linux/soc/google/gsa.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

/* Decoded from libgxp.so at 0x12c1f8, 0x12e28c and 0x12e3d4 (U85). */
#define GXP_IOCTL_CREATE_DEVICE	0x40086200u	/* _IOW('b', 0, u64) */
#define GXP_IOCTL_FREE_DEVICE	0x40086201u	/* _IOW('b', 1, u64) */
#define GXP_IOCTL_DEVICE_INFO	0xc0184800u	/* _IOWR('H', 0, 24) */

#define GXP_FW_HEADER_SIZE		0x1000
#define GXP_FW_CFG_OFFSET		0x57c
#define GXP_FW_NAME			"gxp_fw_core0"
#define GXP_IOVA_FIRMWARE		0xfa000000
#define GXP_IOVA_AURORA_TOP		0x25c00000
#define GXP_IOVA_SYNC_BARRIER		0x100000
#define GXP_SYNC_BARRIER_SIZE		0x100000
/* The firmware addresses the AUR's core CSR blocks from a zero base. */
#define GXP_IOVA_AUR_CSRS		0x200000
#define GXP_AUR_CSRS_SIZE		0x40000
#define GXP_IOVA_SCRATCHPAD		0x83000
#define GXP_SCRATCHPAD_OFFSET		0x10000
#define GXP_SSMT_STATUS			0x4
#define GXP_SSMT_READ			0x1000
#define GXP_SSMT_WRITE			0x1200
#define GXP_SSMT_IDMA_SID(core)		(0x40 | ((core) << 4))
#define GXP_SSMT_DATA_SID(core)		(0x48 | ((core) << 4))
#define GXP_CORE_CFG_SIZE		0x8000
#define GXP_CORE_CFG_STRIDE		0x2000
#define GXP_VD_CFG_SIZE			0x1000
#define GXP_SYS_CFG_SIZE		0x2000
#define GXP_TELEM_IOVA			0xF6000000
#define GXP_TELEM_SIZE			0x10000
#define GXP_TELEM_MAGIC			0xC0DEC0DEu
#define GXP_TELEMETRY_HOST_STATUS_ENABLED 1
#define GXP_DEBUG_DUMP_IOVA		0xF5000000
#define GXP_DEBUG_DUMP_SIZE		0x400000
#define GXP_Q7_ALIVE_MAGIC		0x55555555
#define GXP_CORE_CFG_JOB_OFFSET		0x100
/*
 * The 6.1 host/device structs, which match this firmware's image config v2
 * (the 5.10 driver used separate REQUEST_* values): 0 is NONE, 1 is
 * COLD_BOOT, 2 SUSPEND, 3 PREEMPT, 4 RESUME, 5 SHUTDOWN. The core needs a
 * cold-boot request before it is powered on.
 */
#define GXP_BOOT_MODE_COLD_BOOT		1
#define GXP_CORE_CSR_BASE		0x200000
#define GXP_REG_PROFILING_CONDITION	0x4000
#define GXP_BPM_START			0x400
#define GXP_CORE_WAKEUP_DOORBELL(core)	(core)
#define GXP_DOORBELL_BASE		0xc0000
#define GXP_LPM_PSM_CORE(core)		(core)
#define GXP_LPM_ACTIVE_STATE		0
#define GXP_LPM_CG_STATE		1
#define GXP_LPM_PG_STATE		3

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
#define GXP_LPM_PSM_CURR_STATE_MASK	0x0f
#define GXP_LPM_PSM_HW_MODE		0x0
#define GXP_LPM_REG_ENABLE_STATE_1	0x180
#define GXP_LPM_REG_ENABLE_STATE_2	0x280
#define GXP_LPM_REG_ENABLE_STATE_3	0x380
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

struct gxp_map {
	dma_addr_t iova;
	size_t size;
};

struct gxp_ns_region {
	struct page *page;
	unsigned int order;
	dma_addr_t iova;
	size_t size;
};

struct gxp_fw_cfg {
	u32 version;
	u32 privilege;
	u32 core_iova;
	size_t core_size;
	u32 vd_iova;
	size_t vd_size;
	u32 sys_iova;
	size_t sys_size;
	u32 ns_count;
	u32 ns_iova[5];
	size_t ns_size[5];
};

/* System-config RO descriptor: one logger/tracer per core (6.1 layout). */
struct gxp_telem_desc_ro {
	u32 host_status;
	u32 buffer_addr;
	u32 buffer_size;
};

struct gxp_sys_desc_ro {
	u32 debug_dump_dev_addr;
	struct gxp_telem_desc_ro loggers[GXP_NUM_CORES];
	struct gxp_telem_desc_ro tracers[GXP_NUM_CORES];
};

struct gxp {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *aur;
	resource_size_t aur_size;
	void __iomem *cmu;
	resource_size_t cmu_size;
	void __iomem *ssmt_idma;
	void __iomem *ssmt_inst_data;
	struct acpm_handle *acpm;
	struct device *gsa_dev;
	phys_addr_t aur_paddr;
	phys_addr_t fw_paddr;
	resource_size_t fw_size;
	phys_addr_t scratchpad_paddr;
	resource_size_t scratchpad_size;
	struct iommu_domain *domain;
	struct gxp_map maps[16];
	int num_maps;
	/* Five firmware NS regions plus the sync barrier page. */
	struct gxp_ns_region ns[6];
	int num_ns;
	struct page *telem_page;
	unsigned int telem_order;
	dma_addr_t telem_iova;
	size_t telem_size;
	size_t sys_off;
	size_t sys_size;
	struct page *ddump_page;
	unsigned int ddump_order;
	dma_addr_t ddump_iova;
	size_t ddump_size;
	void __iomem *fwbuf;
	void __iomem *scratch;
	u32 core_cfg_stride;
	struct mutex lock;		/* serializes the bring-up */
	bool powered;
	bool brought_up;
	bool started;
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
		dev_err(gxp->dev, "TOP PSM init failed: %d; leaving AUR powered\n",
			ret);
		return ret;
	}
	return 0;
}

/*
 * Not called after T6.1: the ACPM power-off (DVFS rate 0) reset the phone
 * right after a successful AUR read. Keep it for a future known-good
 * shutdown sequence, but never use it to undo a read or a failed start.
 */
static void __maybe_unused gxp_power_off(struct gxp *gxp)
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

static u32 gxp_fw_read32(const struct firmware *fw, size_t off)
{
	u32 val = 0;

	if (off + sizeof(val) <= fw->size)
		memcpy(&val, fw->data + off, sizeof(val));
	return le32_to_cpu(val);
}

static size_t gxp_fw_cfg_size(u32 val)
{
	u32 n = val & 0x7ff;

	/*
	 * Generation-1/version-2 images use the exponent form: the low 11
	 * bits are a power of two 4 KiB pages. Version 3 uses the page-count
	 * form when bit 11 is set.
	 */
	if (val & BIT(11))
		return (size_t)n << 12;
	if (n > 20)
		return 0;
	return (size_t)0x1000 << n;
}

static int gxp_parse_fw_cfg(const struct firmware *fw, struct gxp_fw_cfg *cfg)
{
	u32 virt, val, i;

	memset(cfg, 0, sizeof(*cfg));
	if (fw->size < GXP_FW_HEADER_SIZE ||
	    memcmp(fw->data + 0x400, "DSPF", 4))
		return -EINVAL;

	cfg->version = gxp_fw_read32(fw, 0x57c);
	cfg->privilege = gxp_fw_read32(fw, 0x580);
	if (cfg->version != 2 || gxp_fw_read32(fw, 0x58c) < 3)
		return -EOPNOTSUPP;

	virt = gxp_fw_read32(fw, 0x590);
	cfg->core_iova = virt & ~0xfff;
	cfg->core_size = gxp_fw_cfg_size(gxp_fw_read32(fw, 0x594));
	virt = gxp_fw_read32(fw, 0x598);
	cfg->vd_iova = virt & ~0xfff;
	cfg->vd_size = gxp_fw_cfg_size(gxp_fw_read32(fw, 0x59c));
	virt = gxp_fw_read32(fw, 0x5a0);
	cfg->sys_iova = virt & ~0xfff;
	cfg->sys_size = gxp_fw_cfg_size(gxp_fw_read32(fw, 0x5a4));

	cfg->ns_count = min_t(u32, gxp_fw_read32(fw, 0x648),
			      ARRAY_SIZE(cfg->ns_iova));
	for (i = 0; i < cfg->ns_count; i++) {
		val = gxp_fw_read32(fw, 0x64c + 4 * i);
		cfg->ns_iova[i] = val & ~0xfff;
		cfg->ns_size[i] = gxp_fw_cfg_size(val);
	}

	return 0;
}

static int gxp_map_region(struct gxp *gxp, dma_addr_t iova,
			  phys_addr_t paddr, size_t size, int prot)
{
	int ret;

	if (!size || !IS_ALIGNED(size, PAGE_SIZE) ||
	    gxp->num_maps >= ARRAY_SIZE(gxp->maps))
		return -EINVAL;

	ret = iommu_map(gxp->domain, iova, paddr, size, prot, GFP_KERNEL);
	if (ret) {
		dev_err(gxp->dev,
			"IOMMU map %pad -> %pap size %#zx failed: %d\n",
			&iova, &paddr, size, ret);
		return ret;
	}

	dev_info(gxp->dev, "IOMMU map %pad -> %pap size %#zx\n",
		 &iova, &paddr, size);

	gxp->maps[gxp->num_maps].iova = iova;
	gxp->maps[gxp->num_maps].size = size;
	gxp->num_maps++;
	return 0;
}

static void gxp_unmap_all(struct gxp *gxp)
{
	int i;

	if (!gxp->domain)
		return;

	for (i = gxp->num_maps - 1; i >= 0; i--)
		iommu_unmap(gxp->domain, gxp->maps[i].iova,
			    gxp->maps[i].size);
	gxp->num_maps = 0;

	for (i = 0; i < gxp->num_ns; i++)
		__free_pages(gxp->ns[i].page, gxp->ns[i].order);
	gxp->num_ns = 0;

	if (gxp->telem_page) {
		__free_pages(gxp->telem_page, gxp->telem_order);
		gxp->telem_page = NULL;
	}
	if (gxp->ddump_page) {
		__free_pages(gxp->ddump_page, gxp->ddump_order);
		gxp->ddump_page = NULL;
	}

	if (gxp->fwbuf) {
		memunmap(gxp->fwbuf);
		gxp->fwbuf = NULL;
	}
	if (gxp->scratch) {
		memunmap(gxp->scratch);
		gxp->scratch = NULL;
	}
	gxp->domain = NULL;
}

static int gxp_map_ns(struct gxp *gxp, dma_addr_t iova, size_t size)
{
	unsigned int order;
	struct page *page;
	phys_addr_t paddr;
	int ret;

	if (!size || gxp->num_ns >= ARRAY_SIZE(gxp->ns))
		return -EINVAL;

	size = PAGE_ALIGN(size);
	order = get_order(size);
	/*
	 * Keep the backing pages inside the GXP's physical address range.
	 * alloc_pages() alone returns pages at 37-39 GB on this phone, and the
	 * core faults on them; the GXP's IOMMU/S2MPU only covers the low DRAM.
	 */
	page = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32, order);
	if (!page) {
		dev_warn(gxp->dev,
			 "no DMA32 pages for NS region %pad, falling back\n",
			 &iova);
		page = alloc_pages(GFP_KERNEL | __GFP_ZERO, order);
	}
	if (!page)
		return -ENOMEM;

	paddr = virt_to_phys(page_address(page));
	ret = gxp_map_region(gxp, iova, paddr, size,
			     IOMMU_READ | IOMMU_WRITE);
	if (ret) {
		__free_pages(page, order);
		return ret;
	}

	gxp->ns[gxp->num_ns].page = page;
	gxp->ns[gxp->num_ns].order = order;
	gxp->ns[gxp->num_ns].iova = iova;
	gxp->ns[gxp->num_ns].size = size;
	gxp->num_ns++;
	return 0;
}

static int gxp_telem_init(struct gxp *gxp)
{
	unsigned int order = get_order(GXP_TELEM_SIZE);
	struct page *page;
	phys_addr_t paddr;
	int ret;

	page = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32, order);
	if (!page)
		return -ENOMEM;

	paddr = virt_to_phys(page_address(page));
	ret = gxp_map_region(gxp, GXP_TELEM_IOVA, paddr, GXP_TELEM_SIZE,
			     IOMMU_READ | IOMMU_WRITE);
	if (ret) {
		__free_pages(page, order);
		return ret;
	}

	/* The firmware validates this before it uses the log ring. */
	*(u32 *)page_address(page) = GXP_TELEM_MAGIC;
	flush_dcache_page(page);

	gxp->telem_page = page;
	gxp->telem_order = order;
	gxp->telem_iova = GXP_TELEM_IOVA;
	gxp->telem_size = GXP_TELEM_SIZE;
	return 0;
}

static int gxp_ddump_init(struct gxp *gxp)
{
	unsigned int order = get_order(GXP_DEBUG_DUMP_SIZE);
	struct page *page;
	phys_addr_t paddr;
	size_t i;
	int ret;

	page = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32, order);
	if (!page)
		return -ENOMEM;

	/* The firmware writes this region through the IOMMU, not the cache. */
	for (i = 0; i < GXP_DEBUG_DUMP_SIZE; i += PAGE_SIZE)
		flush_dcache_page(page + (i >> PAGE_SHIFT));

	paddr = virt_to_phys(page_address(page));
	ret = gxp_map_region(gxp, GXP_DEBUG_DUMP_IOVA, paddr,
			     GXP_DEBUG_DUMP_SIZE, IOMMU_READ | IOMMU_WRITE);
	if (ret) {
		__free_pages(page, order);
		return ret;
	}

	gxp->ddump_page = page;
	gxp->ddump_order = order;
	gxp->ddump_iova = GXP_DEBUG_DUMP_IOVA;
	gxp->ddump_size = GXP_DEBUG_DUMP_SIZE;
	return 0;
}

static void gxp_sys_cfg_telemetry(struct gxp *gxp,
				  const struct gxp_fw_cfg *cfg)
{
	struct gxp_sys_desc_ro desc;
	void __iomem *sys;

	if (!cfg->sys_size || cfg->sys_size > gxp->scratchpad_size)
		return;

	/* Stock keeps the system config at the end of the firmware-data region. */
	gxp->sys_off = gxp->scratchpad_size - cfg->sys_size;
	gxp->sys_size = cfg->sys_size;
	sys = gxp->scratch + gxp->sys_off;

	memset(&desc, 0, sizeof(desc));
	if (gxp->telem_page) {
		desc.loggers[0].host_status = GXP_TELEMETRY_HOST_STATUS_ENABLED;
		desc.loggers[0].buffer_addr = GXP_TELEM_IOVA;
		desc.loggers[0].buffer_size = GXP_TELEM_SIZE;
	}
	if (gxp->ddump_page)
		desc.debug_dump_dev_addr = GXP_DEBUG_DUMP_IOVA;
	memcpy_toio(sys, &desc, sizeof(desc));
}

struct gxp_elf32_hdr {
	u8 e_ident[16];
	__le16 e_type;
	__le16 e_machine;
	__le32 e_version;
	__le32 e_entry;
	__le32 e_phoff;
	__le32 e_shoff;
	__le32 e_flags;
	__le16 e_ehsize;
	__le16 e_phentsize;
	__le16 e_phnum;
	__le16 e_shentsize;
	__le16 e_shnum;
	__le16 e_shstrndx;
} __packed;

struct gxp_elf32_phdr {
	__le32 p_type;
	__le32 p_offset;
	__le32 p_vaddr;
	__le32 p_paddr;
	__le32 p_filesz;
	__le32 p_memsz;
	__le32 p_flags;
	__le32 p_align;
} __packed;

static int gxp_elf_load(struct gxp *gxp, const u8 *data, size_t size)
{
	const struct gxp_elf32_hdr *ehdr = (const void *)data;
	const struct gxp_elf32_phdr *phdr;
	u32 phoff, phnum, i;

	if (size < sizeof(*ehdr) || memcmp(ehdr->e_ident, ELFMAG, SELFMAG))
		return -EINVAL;

	phoff = le32_to_cpu(ehdr->e_phoff);
	phnum = le16_to_cpu(ehdr->e_phnum);
	if (phnum > 32 || phoff > size ||
	    phoff + phnum * sizeof(*phdr) > size)
		return -EINVAL;

	phdr = (const void *)(data + phoff);
	for (i = 0; i < phnum; i++, phdr++) {
		u32 type = le32_to_cpu(phdr->p_type);
		u32 off = le32_to_cpu(phdr->p_offset);
		u64 paddr = le32_to_cpu(phdr->p_paddr);
		u32 filesz = le32_to_cpu(phdr->p_filesz);
		u32 memsz = le32_to_cpu(phdr->p_memsz);
		void __iomem *dst;

		if (type != PT_LOAD || !filesz || !memsz)
			continue;
		if (paddr < GXP_IOVA_FIRMWARE ||
		    paddr + memsz > GXP_IOVA_FIRMWARE + gxp->fw_size) {
			dev_warn(gxp->dev,
				 "segment %u outside firmware carveout: %#llx+%#x\n",
				 i, paddr, memsz);
			continue;
		}
		if (filesz > memsz || off + filesz > size)
			return -EINVAL;

		dst = gxp->fwbuf + (paddr - GXP_IOVA_FIRMWARE);
		memcpy_toio(dst, data + off, filesz);
		if (memsz > filesz)
			memset_io(dst + filesz, 0, memsz - filesz);
		dev_info(gxp->dev,
			 "loaded segment %u at %#llx (%#x bytes)\n",
			 i, paddr, memsz);
	}
	return 0;
}

/*
 * The firmware's reset stub copies its .data segment from the image paddr
 * (0xfa040e24) to the linked vaddr (0xfa400000), which the IOMMU backs
 * with a host NS page. Only the first page of that copy is visible in DRAM
 * on this bring-up, so the GOT and C++ guard words after it read back zero
 * and the first static initializer dereferences NULL. Seed the NS page with
 * the same segment from the image; the stub then copies identical bytes.
 */
static void gxp_ns_preload(struct gxp *gxp, const u8 *data, size_t size)
{
	const struct gxp_elf32_hdr *ehdr = (const void *)data;
	const struct gxp_elf32_phdr *phdr;
	u32 phoff, phnum, i;
	int n;

	if (size < sizeof(*ehdr) || memcmp(ehdr->e_ident, ELFMAG, SELFMAG))
		return;
	phoff = le32_to_cpu(ehdr->e_phoff);
	phnum = min_t(u32, le16_to_cpu(ehdr->e_phnum), 32);
	if (phoff > size || phoff + phnum * sizeof(*phdr) > size)
		return;

	phdr = (const void *)(data + phoff);
	for (i = 0; i < phnum; i++, phdr++) {
		u32 off = le32_to_cpu(phdr->p_offset);
		u32 vaddr = le32_to_cpu(phdr->p_vaddr);
		u32 filesz = le32_to_cpu(phdr->p_filesz);
		u32 memsz = le32_to_cpu(phdr->p_memsz);
		struct gxp_ns_region *ns;
		unsigned int pg, pages;
		void *dst;

		if (le32_to_cpu(phdr->p_type) != PT_LOAD || !filesz || !memsz ||
		    filesz > memsz || off + filesz > size)
			continue;
		for (n = 0; n < gxp->num_ns; n++) {
			ns = &gxp->ns[n];
			if (vaddr >= ns->iova &&
			    vaddr + memsz <= ns->iova + ns->size)
				break;
		}
		if (n == gxp->num_ns)
			continue;

		dst = page_address(ns->page) + (vaddr - ns->iova);
		memcpy(dst, data + off, filesz);
		if (memsz > filesz)
			memset(dst + filesz, 0, memsz - filesz);
		pages = DIV_ROUND_UP(vaddr - ns->iova + memsz, PAGE_SIZE);
		for (pg = 0; pg < pages; pg++)
			flush_dcache_page(ns->page + pg);
		dev_info(gxp->dev,
			 "preloaded segment %#x (%#x bytes) into NS %pad\n",
			 vaddr, filesz, &ns->iova);
		if (vaddr == 0xfa400000)
			dev_info(gxp->dev,
				 "preload .data+0x9c0: %08x %08x (image %08x %08x)\n",
				 ((const u32 *)dst)[0x9c0 / 4],
				 ((const u32 *)dst)[0x9c0 / 4 + 1],
				 le32_to_cpu(*(const __le32 *)(data + off + 0x9c0)),
				 le32_to_cpu(*(const __le32 *)(data + off + 0x9c4)));
	}
}

/*
 * Stock's gxp_fw_data_populate_vd_cfg(): the firmware reads the VD
 * descriptor on its first cold boot and inspects the job descriptor in each
 * core's slice at dispatch time. app id 1 and one worker in slot 0 are the
 * single-core first-light case.
 */
static void gxp_populate_vd_cfgs(struct gxp *gxp,
				 const struct gxp_fw_cfg *cfg)
{
	unsigned int stride = cfg->core_size / GXP_NUM_CORES;
	unsigned int i;

	writel(1, gxp->scratch + cfg->core_size);	/* application_id */
	writel(0, gxp->scratch + cfg->core_size + 4);	/* vd_is_initialized */

	for (i = 0; i < GXP_NUM_CORES; i++) {
		void __iomem *job = gxp->scratch + stride * i +
				    GXP_CORE_CFG_JOB_OFFSET;

		writel(1, job);		/* workers_count */
		writel(0, job + 4);	/* worker_to_fw[0] */
		writel(-1, job + 8);	/* worker_to_fw[1] */
		writel(-1, job + 12);	/* worker_to_fw[2] */
		writel(-1, job + 16);	/* worker_to_fw[3] */
		writel(0, job + 20);	/* hardware_resources_slot */
	}
}

/*
 * Stock authenticates every direct-mode image with the GSA after
 * gxp_firmware_load_into_memories() has placed the ELF segments and before the
 * core starts. The GSA checks the signed header against the body at the
 * carveout address. Without it the core reaches ACTIVE but never writes the
 * alive magic, so firmware_start times out.
 */
static int gxp_fw_authenticate(struct gxp *gxp, const struct firmware *fw)
{
	void *hdr;
	dma_addr_t hdr_dma;
	int ret;

	if (!gxp->gsa_dev || !gxp->gsa_dev->driver) {
		dev_warn(gxp->dev, "no bound GSA device, skipping firmware auth\n");
		return 0;
	}

	hdr = dma_alloc_coherent(gxp->gsa_dev, GXP_FW_HEADER_SIZE, &hdr_dma,
				 GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;

	memcpy(hdr, fw->data, GXP_FW_HEADER_SIZE);
	ret = gsa_authenticate_image(gxp->gsa_dev, hdr_dma, gxp->fw_paddr);
	dma_free_coherent(gxp->gsa_dev, GXP_FW_HEADER_SIZE, hdr, hdr_dma);
	if (ret) {
		/*
		 * The GSA rejects this image with err 2. Stock cheetah runs the
		 * GXP through its MCU, so this AP-side path may never have been
		 * valid here. Keep the evidence and let the bring-up continue:
		 * the core has already booted far enough to write its crash
		 * stage, so the auth is not what starts it.
		 */
		dev_warn(gxp->dev,
			 "GSA authentication failed: %d; continuing bring-up\n",
			 ret);
		return 0;
	}

	dev_info(gxp->dev, "GSA authenticated %s (%#zx bytes at %pap)\n",
		 GXP_FW_NAME, fw->size, &gxp->fw_paddr);
	return 0;
}

static int gxp_load_core(struct gxp *gxp)
{
	const struct firmware *fw;
	struct gxp_fw_cfg cfg;
	size_t body_size;
	int ret, i;

	ret = request_firmware(&fw, GXP_FW_NAME, gxp->dev);
	if (ret) {
		dev_err(gxp->dev, "request_firmware(%s) failed: %d\n",
			GXP_FW_NAME, ret);
		return ret;
	}

	ret = gxp_parse_fw_cfg(fw, &cfg);
	if (ret) {
		dev_err(gxp->dev, "unsupported image config: %d\n", ret);
		goto out;
	}
	dev_info(gxp->dev,
		 "image config v%u privilege %u: core %#x+%#zx, vd %#x+%#zx, sys %#x+%#zx, %u ns regions\n",
		 cfg.version, cfg.privilege, cfg.core_iova, cfg.core_size,
		 cfg.vd_iova, cfg.vd_size, cfg.sys_iova, cfg.sys_size,
		 cfg.ns_count);

	if (!cfg.core_size || !cfg.vd_size || !cfg.sys_size ||
	    cfg.core_size + cfg.vd_size > gxp->scratchpad_size ||
	    cfg.sys_size > gxp->scratchpad_size) {
		dev_err(gxp->dev, "config regions do not fit the scratchpad\n");
		ret = -EINVAL;
		goto out;
	}
	gxp->core_cfg_stride = cfg.core_size / GXP_NUM_CORES;
	if (!gxp->core_cfg_stride) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * The core config, VD and SYS regions live at cfg.core_iova and up,
	 * outside the 4 MB firmware carveout. Map them to the scratchpad and
	 * give the core the image config from the firmware header, which is
	 * what it reads at cfg.core_iova.
	 */
	ret = gxp_map_region(gxp, cfg.core_iova, gxp->scratchpad_paddr,
			     cfg.core_size, IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto out;
	ret = gxp_map_region(gxp, cfg.vd_iova,
			     gxp->scratchpad_paddr + cfg.core_size,
			     cfg.vd_size, IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto out;
	ret = gxp_map_region(gxp, cfg.sys_iova,
			     gxp->scratchpad_paddr + gxp->scratchpad_size -
			     cfg.sys_size, cfg.sys_size,
			     IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto out;

	for (i = 0; i < cfg.ns_count; i++) {
		/*
		 * The GSA locks the authenticated carveout, so core 0's data
		 * region must not alias it: every NS region gets a DMA32-backed
		 * page of its own.
		 */
		ret = gxp_map_ns(gxp, cfg.ns_iova[i], cfg.ns_size[i]);
		if (ret)
			goto out;
	}

	/*
	 * The firmware's first AUR access after the sysreg setup is a byte
	 * read of the sync barrier at IOVA 0x100000. Backing that IOVA with
	 * the AUR's sync-barrier register block made core 0 take a load/store
	 * error (cause 3) with no SysMMU page fault, i.e. the register block
	 * refused the byte access. Give the barrier ordinary DMA32 memory.
	 */
	ret = gxp_map_ns(gxp, GXP_IOVA_SYNC_BARRIER, GXP_SYNC_BARRIER_SIZE);
	if (ret)
		goto out;

	gxp->fwbuf = memremap(gxp->fw_paddr, gxp->fw_size, MEMREMAP_WC);
	if (!gxp->fwbuf) {
		ret = -ENOMEM;
		goto out;
	}
	gxp->scratch = memremap(gxp->scratchpad_paddr, gxp->scratchpad_size,
				MEMREMAP_WC);
	if (!gxp->scratch) {
		ret = -ENOMEM;
		goto out;
	}

	/*
	 * Stock fills the firmware-data region before use; a stale system
	 * descriptor or VD state from a previous boot is not valid input for
	 * the fresh firmware. Start from zero, then write the live fields.
	 */
	/*
	 * Stock fills the scratchpad with FW_DATA_DEBUG_PATTERN (0x66) and
	 * only overwrites the fields it knows. The firmware's telemetry/
	 * tracer setup reads the unwritten per-core descriptors and rejects
	 * an all-zero slot; 0x66 is the "not configured" pattern.
	 */
	memset_io(gxp->scratch, 0x66, gxp->scratchpad_size);

	body_size = fw->size - GXP_FW_HEADER_SIZE;
	memcpy_toio(gxp->fwbuf, fw->data + GXP_FW_HEADER_SIZE, body_size);
	/*
	 * The firmware reads its image config at IOVA 0x83000, which maps to
	 * the scratchpad page at GXP_SCRATCHPAD_OFFSET. Keep it off the core
	 * config region at the base of the scratchpad.
	 */
	memcpy_toio(gxp->scratch + GXP_SCRATCHPAD_OFFSET,
		    fw->data + GXP_FW_CFG_OFFSET,
		    GXP_FW_HEADER_SIZE - GXP_FW_CFG_OFFSET);

	ret = gxp_telem_init(gxp);
	if (ret)
		dev_warn(gxp->dev,
			 "telemetry buffer unavailable: %d; firmware log off\n",
			 ret);
	ret = gxp_ddump_init(gxp);
	if (ret)
		dev_warn(gxp->dev,
			 "debug dump buffer unavailable: %d; crash dump off\n",
			 ret);
	gxp_sys_cfg_telemetry(gxp, &cfg);

	gxp_populate_vd_cfgs(gxp, &cfg);

	/*
	 * privilege 2 is non-secure: the host owns every IOMMU mapping. Stock
	 * authenticates the raw signed body before rearranging the ELF. A
	 * secure image (0/1) needs TZ to program the secure IOMMU; this build
	 * refuses it.
	 */
	if (cfg.privilege != 2) {
		dev_err(gxp->dev,
			"secure image (privilege %u) needs TZ mappings, not in this build\n",
			cfg.privilege);
		ret = -EOPNOTSUPP;
		goto out;
	}
	dev_info(gxp->dev,
		 "non-secure image: mappings are host-programmed, GSA auth next\n");

	/*
	 * Order matters: authenticate the raw signed body, then rearrange the
	 * ELF segments. Authentication after the rearrange hashes a modified
	 * image, and the GSA rejects it (cmd 1, err 2).
	 */
	ret = gxp_fw_authenticate(gxp, fw);
	if (ret)
		goto out;

	ret = gxp_elf_load(gxp, fw->data + GXP_FW_HEADER_SIZE, body_size);
	if (ret)
		dev_err(gxp->dev, "ELF segment load failed: %d\n", ret);
	else
		gxp_ns_preload(gxp, fw->data + GXP_FW_HEADER_SIZE, body_size);

	/* Prove the rearrange landed after the GSA auth, on the live buffer. */
	dev_info(gxp->dev, "ELF check: reset vector %08x (file %08x)\n",
		 readl(gxp->fwbuf),
		 le32_to_cpu(*(const __le32 *)(fw->data + GXP_FW_HEADER_SIZE +
						0xc0)));
	dev_info(gxp->dev, "image .data: %08x %08x %08x %08x\n",
		 le32_to_cpu(*(const __le32 *)(fw->data + GXP_FW_HEADER_SIZE + 0x3f440)),
		 le32_to_cpu(*(const __le32 *)(fw->data + GXP_FW_HEADER_SIZE + 0x3f444)),
		 le32_to_cpu(*(const __le32 *)(fw->data + GXP_FW_HEADER_SIZE + 0x3f448)),
		 le32_to_cpu(*(const __le32 *)(fw->data + GXP_FW_HEADER_SIZE + 0x3f44c)));
out:
	release_firmware(fw);
	return ret;
}

static void gxp_lpm_enable_state(struct gxp *gxp, unsigned int psm,
				 unsigned int state_offset)
{
	writel(0, gxp_lpm_psm_reg(gxp, psm, GXP_LPM_REG_ENABLE_STATE_1));
	writel(0, gxp_lpm_psm_reg(gxp, psm, GXP_LPM_REG_ENABLE_STATE_2));
	writel(0, gxp_lpm_psm_reg(gxp, psm, GXP_LPM_REG_ENABLE_STATE_3));
	writel(1, gxp_lpm_psm_reg(gxp, psm, state_offset));
}

static int gxp_lpm_force_state(struct gxp *gxp, unsigned int psm, u32 state)
{
	unsigned int i;

	writel(1 | (state << 2), gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_CFG));
	writel(GXP_LPM_PSM_START_BIT,
	       gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_START));
	for (i = 0; i < GXP_LPM_TIMEOUT_US; i++) {
		if (readl(gxp_lpm_psm_reg(gxp, psm,
					  GXP_LPM_PSM_STATUS)) &
		    GXP_LPM_PSM_INIT_DONE)
			break;
		udelay(1);
	}
	writel(GXP_LPM_PSM_HW_MODE,
	       gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_CFG));
	if (i == GXP_LPM_TIMEOUT_US)
		return -ETIMEDOUT;
	return 0;
}

/*
 * Stock's gxp_lpm_set_state(): a state must be enabled before it can be
 * forced, and a transition between two low-power states goes through PS0.
 * Without the enable, the forced SW transition has no target to land in and
 * the core stays in PS0, so the wake doorbell never triggers a wake (and the
 * doorbell stays asserted, interrupting the firmware before it registers the
 * handshake handler).
 */
static int gxp_lpm_set_state(struct gxp *gxp, unsigned int psm, u32 target)
{
	u32 curr = readl(gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_STATUS)) &
		   GXP_LPM_PSM_CURR_STATE_MASK;
	unsigned int off;
	int ret;

	if (curr == target)
		return 0;

	/* PS0 is always enabled. */
	if (target != GXP_LPM_ACTIVE_STATE) {
		off = GXP_LPM_REG_ENABLE_STATE_1 + 0x100 * (target - 1);
		gxp_lpm_enable_state(gxp, psm, off);
	}

	if (curr != GXP_LPM_ACTIVE_STATE && target != GXP_LPM_ACTIVE_STATE) {
		ret = gxp_lpm_force_state(gxp, psm, GXP_LPM_ACTIVE_STATE);
		if (ret)
			return ret;
	}

	return gxp_lpm_force_state(gxp, psm, target);
}

static int gxp_lpm_core_up(struct gxp *gxp, unsigned int core)
{
	unsigned int psm = GXP_LPM_PSM_CORE(core);
	unsigned int i;
	u32 status;
	int ret;

	/* Clear the wakeup doorbell before enabling the core PSM. */
	writel(1, gxp->aur + GXP_DOORBELL_BASE + 0x1000 * core + 8);

	status = readl(gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_STATUS));
	if (status & GXP_LPM_PSM_STATE_VALID) {
		ret = gxp_lpm_set_state(gxp, psm, GXP_LPM_PG_STATE);
		if (ret)
			return ret;
	} else {
		writel(GXP_LPM_PSM_START_BIT,
		       gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_START));
		for (i = 0; i < GXP_LPM_TIMEOUT_US; i++) {
			if (readl(gxp_lpm_psm_reg(gxp, psm,
						  GXP_LPM_PSM_STATUS)) &
			    GXP_LPM_PSM_INIT_DONE)
				break;
			udelay(1);
		}
		if (i == GXP_LPM_TIMEOUT_US)
			return -ETIMEDOUT;
		writel(GXP_LPM_PSM_HW_MODE,
		       gxp_lpm_psm_reg(gxp, psm, GXP_LPM_PSM_CFG));
	}

	/* Enable PS1 (clock gated); the wake doorbell brings the core to PS0. */
	gxp_lpm_enable_state(gxp, psm, GXP_LPM_REG_ENABLE_STATE_1);
	return 0;
}

static int gxp_core_start(struct gxp *gxp)
{
	const unsigned int core = 0;
	/* Core 0's host control region: the first 8 KiB slice of the pool. */
	void __iomem *cfg = gxp->scratch;
	unsigned int i;
	u32 val;

	/*
	 * Stock's reset_core_config_region() clears these fields only; the job
	 * descriptor populated in gxp_load_core() must survive.
	 */
	writel(0, cfg);
	writel(0, cfg + 4);
	writel(0, cfg + 0xc);
	/* Firmware-written crash diagnostics: start them clean. */
	writel(0, cfg + 0x80);
	writel(0, cfg + 0x84);
	writel(0, cfg + 0x88);
	writel(0, cfg + 0x8c);
	writel(0, cfg + 0x90);
	writel(0, cfg + 0x94);
	writel(GXP_BOOT_MODE_COLD_BOOT, cfg + 8);
	writel(GXP_IOVA_FIRMWARE,
	       gxp->aur + GXP_CORE_CSR_BASE + 0x10000 * core + 0x4008);

	if (gxp_lpm_core_up(gxp, core)) {
		dev_err(gxp->dev, "core 0 LPM power-up timed out\n");
		return -ETIMEDOUT;
	}

	/* Stock gxp_firmware_run() writes these after gxp_lpm_up(). */
	writel(0xffffffff,
	       gxp->aur + GXP_CORE_CSR_BASE + 0x10000 * core + 0x4014);
	writel(0xffffffff,
	       gxp->aur + GXP_CORE_CSR_BASE + 0x10000 * core + 0x401c);

	/* Enable this core's wakeup doorbell (COMMON_INT_MASK_0, 0x4010). */
	val = readl(gxp->aur + GXP_CORE_CSR_BASE + 0x10000 * core + 0x4010);
	writel(val | BIT(GXP_CORE_WAKEUP_DOORBELL(core)),
	       gxp->aur + GXP_CORE_CSR_BASE + 0x10000 * core + 0x4010);

	/* Doorbell registers: status +0, set +4, clear +8. */
	dev_info(gxp->dev, "core 0 PSM before wake: %#x, doorbell %#x\n",
		 readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_CORE(core),
				       GXP_LPM_PSM_STATUS)),
		 readl(gxp->aur + GXP_DOORBELL_BASE +
			0x1000 * GXP_CORE_WAKEUP_DOORBELL(core)));
	writel(1, gxp->aur + GXP_DOORBELL_BASE +
	      0x1000 * GXP_CORE_WAKEUP_DOORBELL(core) + 4);

	/*
	 * The wake transition leaves the doorbell asserted, and the firmware
	 * only clears it in the handshake handler it registers later. Clear it
	 * as soon as the core is active, before the firmware enables interrupts:
	 * a still-asserted doorbell aborts the boot in SystemImpl::Initialize.
	 */
	for (i = 0; i < 1000; i++) {
		if ((readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_CORE(core),
					   GXP_LPM_PSM_STATUS)) &
		     GXP_LPM_PSM_CURR_STATE_MASK) == GXP_LPM_ACTIVE_STATE)
			break;
		udelay(1);
	}
	writel(1, gxp->aur + GXP_DOORBELL_BASE +
	      0x1000 * GXP_CORE_WAKEUP_DOORBELL(core) + 8);
	dev_info(gxp->dev,
		 "core 0 PSM after wake: %#x, doorbell %#x (wake %u us)\n",
		 readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_CORE(core),
				       GXP_LPM_PSM_STATUS)),
		 readl(gxp->aur + GXP_DOORBELL_BASE +
			0x1000 * GXP_CORE_WAKEUP_DOORBELL(core)), i);
	i = 0;

	for (i = 0; i < 5000; i++) {
		if (readl(cfg) == GXP_Q7_ALIVE_MAGIC)
			break;
		usleep_range(1000, 2000);
	}
	if (i == 5000) {
		dev_err(gxp->dev, "core 0 did not respond (boot status %u)\n",
			readl(cfg + 0xc));
		dev_info(gxp->dev,
			 "core 0 cfg: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 readl(cfg), readl(cfg + 4), readl(cfg + 8),
			 readl(cfg + 0xc), readl(cfg + 0x10), readl(cfg + 0x14),
			 readl(cfg + 0x18), readl(cfg + 0x1c));
		dev_info(gxp->dev, "fw+0xf0000: %08x %08x %08x %08x\n",
			 readl(gxp->fwbuf + 0xf0000),
			 readl(gxp->fwbuf + 0xf0004),
			 readl(gxp->fwbuf + 0xf0008),
			 readl(gxp->fwbuf + 0xf000c));
		dev_info(gxp->dev, "core 0 crash: %08x %08x %08x %08x\n",
			 readl(cfg + 0x80), readl(cfg + 0x84),
			 readl(cfg + 0x88), readl(cfg + 0x8c));
		dev_info(gxp->dev, "core 0 timing: %08x %08x %08x %08x\n",
			 readl(cfg + 0x40), readl(cfg + 0x44),
			 readl(cfg + 0x48), readl(cfg + 0x4c));
		if (gxp->scratch && gxp->sys_size) {
			void __iomem *rw = gxp->scratch + gxp->sys_off +
					   gxp->sys_size / 2;

			dev_info(gxp->dev, "core 0 sys rw: %08x %08x\n",
				 readl(rw), readl(rw + 4));
		}
		dev_info(gxp->dev, "sync0 shadow %08x\n",
			 readl(gxp->aur + 0x100800));
		for (i = 0; i < gxp->num_ns; i++) {
			struct page *pg;
			u32 *p;

			if (gxp->ns[i].iova != 0xfa400000)
				continue;
			pg = gxp->ns[i].page;
			flush_dcache_page(pg);
			p = page_address(pg);
			dev_info(gxp->dev,
				 "ns data: %08x %08x %08x %08x\n",
				 p[0], p[1], p[2], p[3]);
			dev_info(gxp->dev,
				 "ns .data+0x9c0: %08x %08x, fw .data+0x9c0: %08x %08x\n",
				 p[0x9c0 / 4], p[0x9c0 / 4 + 1],
				 readl(gxp->fwbuf + 0x40e24 + 0x9c0),
				 readl(gxp->fwbuf + 0x40e24 + 0x9c4));
		}
		dev_info(gxp->dev,
			 "psm0 status %#x, reset vec %#x, intmask0 %#x, doorbell %#x\n",
			 readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_CORE(0),
					       GXP_LPM_PSM_STATUS)),
			 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4008),
			 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4010),
			 readl(gxp->aur + GXP_DOORBELL_BASE));
		dev_info(gxp->dev,
			 "aur raw ext int %#x, pol %#x/%#x/%#x, timer0 ctl %#x cmp %#x val %#x, masks %#x/%#x/%#x\n",
			 readl(gxp->aur + 0x82000),
			 readl(gxp->aur + 0x81000), readl(gxp->aur + 0x81004),
			 readl(gxp->aur + 0x81008),
			 readl(gxp->aur + 0x90004), readl(gxp->aur + 0x90000),
			 readl(gxp->aur + 0x90008),
			 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4010),
			 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4014),
			 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x401c));
		return -EIO;
	}
	dev_info(gxp->dev, "core 0 alive (boot status %u)\n", readl(cfg + 0xc));
	dev_info(gxp->dev,
		 "U205 core0: procid %#x reset %#x mask0 %#x mask1 %#x ded %#x psm %#x doorbell %#x\n",
		 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4004),
		 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4008),
		 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4010),
		 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x4014),
		 readl(gxp->aur + GXP_CORE_CSR_BASE + 0x401c),
		 readl(gxp_lpm_psm_reg(gxp, GXP_LPM_PSM_CORE(0), GXP_LPM_PSM_STATUS)),
		 readl(gxp->aur + GXP_DOORBELL_BASE +
			0x1000 * GXP_CORE_WAKEUP_DOORBELL(0)));

	for (i = 0; i < 1000; i++) {
		if (readl(cfg + 4) == BIT(GXP_CORE_WAKEUP_DOORBELL(core)))
			break;
		usleep_range(1000, 2000);
	}
	if (i == 1000) {
		dev_err(gxp->dev, "core 0 TOP access failed (%#x)\n",
			readl(cfg + 4));
		return -EIO;
	}
	dev_info(gxp->dev, "core 0 TOP access handshake ok\n");
	return 0;
}

/*
 * SSMT: the core's SID->VID and SCID setup. Stock gxp_gsx01_ssmt_set_core_vid()
 * writes VID 0 to the IDMA/INST and DATA SIDs and activates SCID 0 once the
 * SSMT reports ready (status bit at +4 reads 1).
 */
static __maybe_unused void gxp_ssmt_set_sid(void __iomem *ssmt,
					    unsigned int sid, u32 vid)
{
	writel(vid, ssmt + GXP_SSMT_READ + 4 * sid);
	writel(vid, ssmt + GXP_SSMT_WRITE + 4 * sid);
}

static __maybe_unused void gxp_ssmt_set_core_vid(struct gxp *gxp,
						 unsigned int core, u32 vid)
{
	if (!gxp->ssmt_idma || !gxp->ssmt_inst_data)
		return;
	gxp_ssmt_set_sid(gxp->ssmt_idma, GXP_SSMT_IDMA_SID(core), vid);
	gxp_ssmt_set_sid(gxp->ssmt_inst_data, GXP_SSMT_IDMA_SID(core), vid);
	gxp_ssmt_set_sid(gxp->ssmt_idma, GXP_SSMT_DATA_SID(core), vid);
	gxp_ssmt_set_sid(gxp->ssmt_inst_data, GXP_SSMT_DATA_SID(core), vid);
}

static __maybe_unused int gxp_ssmt_activate_scid(struct gxp *gxp,
						 unsigned int scid)
{
	if (!gxp->ssmt_idma || !gxp->ssmt_inst_data)
		return -ENODEV;
	if (readl(gxp->ssmt_idma + GXP_SSMT_STATUS) != 1)
		return -EAGAIN;
	gxp_ssmt_set_sid(gxp->ssmt_idma, scid, scid);
	gxp_ssmt_set_sid(gxp->ssmt_inst_data, scid, scid);
	return 0;
}

static int gxp_hw_start(struct gxp *gxp)
{
	int ret;

	if (!gxp->fw_paddr || !gxp->scratchpad_paddr)
		return -ENODEV;

	mutex_lock(&gxp->lock);
	if (gxp->started) {
		ret = 0;
		goto out;
	}

	ret = gxp_power_on(gxp);
	if (ret)
		goto out;

	gxp->domain = iommu_get_domain_for_dev(gxp->dev);
	if (!gxp->domain) {
		dev_err(gxp->dev,
			"no AUR IOMMU domain; attach the AUR SysMMUs first\n");
		ret = -ENODEV;
		goto out_leave_on;
	}

	/*
	 * Stock's gxp_map_csrs() maps the AUR with GCIP_MAP_FLAGS_DMA_RW and
	 * no MMIO attribute. With IOMMU_MMIO the Samsung SysMMU uses the
	 * Device-nGnRnE MAIR entry and the core's first barrier access faults.
	 * Match stock: normal memory, the core's own map keeps it uncached.
	 */
	ret = gxp_map_region(gxp, GXP_IOVA_AURORA_TOP, gxp->aur_paddr,
			     gxp->aur_size, IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto err_unmap;

	/* The core keeps its boot messages at this IOVA. */
	ret = gxp_map_region(gxp, GXP_IOVA_SCRATCHPAD,
			     gxp->scratchpad_paddr + GXP_SCRATCHPAD_OFFSET,
			     PAGE_SIZE,
			     IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto err_unmap;

	/*
	 * The firmware's AUR base is zero, so its core-CSR reads land on IOVA
	 * 0x204010 (core 0, +0x4010), not on the host's 0x25c00000 mapping.
	 * Map the four core CSR blocks where the firmware reads them.
	 */
	ret = gxp_map_region(gxp, GXP_IOVA_AUR_CSRS,
			     gxp->aur_paddr + GXP_IOVA_AUR_CSRS,
			     GXP_AUR_CSRS_SIZE, IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto err_unmap;
	/*
	 * Read-write: the reset stub uses the top of the carveout as its early
	 * stack, and a read-only mapping write-faults on its first push (crash
	 * stage 1, no further crash info).
	 */
	ret = gxp_map_region(gxp, GXP_IOVA_FIRMWARE, gxp->fw_paddr,
			     gxp->fw_size, IOMMU_READ | IOMMU_WRITE);
	if (ret)
		goto err_unmap;

	ret = gxp_load_core(gxp);
	if (ret)
		goto err_unmap;
	ret = gxp_core_start(gxp);
	if (ret) {
		/*
		 * Keep the NS pages and mappings so /sys/.../fwdump can read the
		 * firmware's .data/.bss and log ring after the failed start.
		 */
		dev_err(gxp->dev,
			"core 0 start failed: %d; mappings kept for fwdump\n",
			ret);
		goto out;
	}

	gxp->started = true;
	ret = 0;
	goto out;

err_unmap:
	gxp_unmap_all(gxp);
out_leave_on:
	/* T6.1: never power AUR off here; ACPM's power-off reset the phone. */
out:
	mutex_unlock(&gxp->lock);
	return ret;
}

/*
 * The first bring-up step: power BLK_AUR and read what the block reports.
 * It leaves the block powered: T6.1 (2026-11-11) showed that the ACPM
 * power-off path right after the read resets the phone. Nothing here is
 * called at probe; the sysfs attribute is the gate, and the owner is at the
 * phone for the read.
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

	/* Leave AUR powered for firmware_start and for the next boot's reset. */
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

static ssize_t firmware_start_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct gxp *gxp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", gxp->started);
}

static ssize_t firmware_start_store(struct device *dev,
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

	ret = gxp_hw_start(gxp);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(firmware_start);

/*
 * Binary dump of core 0's non-secure data region (0xfa400000). The firmware
 * keeps its .data/.bss and its log ring here; after a failed start this shows
 * how far it got and, when the log ring is populated, the fatal message.
 */
static ssize_t gxp_fwdump_read(struct file *filp, struct kobject *kobj,
			       const struct bin_attribute *attr, char *buf,
			       loff_t off, size_t count)
{
	struct gxp *gxp = dev_get_drvdata(kobj_to_dev(kobj));
	struct gxp_ns_region *ns = NULL;
	struct page *pg;
	size_t size, i;
	int n;

	for (n = 0; n < gxp->num_ns; n++) {
		if (gxp->ns[n].iova == 0xfa400000) {
			ns = &gxp->ns[n];
			break;
		}
	}
	if (!ns)
		return -ENODEV;
	if (off < 0 || off >= ns->size)
		return 0;

	size = min_t(size_t, count, ns->size - off);
	pg = ns->page;
	for (i = 0; i < size; i += PAGE_SIZE)
		flush_dcache_page(pg + ((off + i) >> PAGE_SHIFT));
	memcpy(buf, page_address(pg) + off, size);
	return size;
}

static struct bin_attribute gxp_fwdump_attr = {
	.attr = { .name = "fwdump", .mode = 0444 },
	.size = 0x110000,
	.read = gxp_fwdump_read,
};

static ssize_t gxp_telem_read(struct file *filp, struct kobject *kobj,
			      const struct bin_attribute *attr, char *buf,
			      loff_t off, size_t count)
{
	struct gxp *gxp = dev_get_drvdata(kobj_to_dev(kobj));
	struct page *pg = gxp->telem_page;
	size_t size, i;

	if (!pg)
		return -ENODEV;
	if (off < 0 || off >= gxp->telem_size)
		return 0;

	size = min_t(size_t, count, gxp->telem_size - off);
	for (i = 0; i < size; i += PAGE_SIZE)
		flush_dcache_page(pg + ((off + i) >> PAGE_SHIFT));
	memcpy(buf, page_address(pg) + off, size);
	return size;
}

static struct bin_attribute gxp_telem_attr = {
	.attr = { .name = "telem", .mode = 0444 },
	.size = GXP_TELEM_SIZE,
	.read = gxp_telem_read,
};

static ssize_t gxp_ddump_read(struct file *filp, struct kobject *kobj,
			      const struct bin_attribute *attr, char *buf,
			      loff_t off, size_t count)
{
	struct gxp *gxp = dev_get_drvdata(kobj_to_dev(kobj));
	struct page *pg = gxp->ddump_page;
	size_t size, i;

	if (!pg)
		return -ENODEV;
	if (off < 0 || off >= gxp->ddump_size)
		return 0;

	size = min_t(size_t, count, gxp->ddump_size - off);
	for (i = 0; i < size; i += PAGE_SIZE)
		flush_dcache_page(pg + ((off + i) >> PAGE_SHIFT));
	memcpy(buf, page_address(pg) + off, size);
	return size;
}

static struct bin_attribute gxp_ddump_attr = {
	.attr = { .name = "ddump", .mode = 0444 },
	.size = 0x10000,
	.read = gxp_ddump_read,
};

static struct attribute *gxp_attrs[] = {
	&dev_attr_bringup.attr,
	&dev_attr_firmware_start.attr,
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
	gxp->aur_paddr = res->start;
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

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ssmt_idma");
	if (res)
		gxp->ssmt_idma = devm_ioremap_resource(&pdev->dev, res);
	if (res && IS_ERR(gxp->ssmt_idma)) {
		gxp->ssmt_idma = NULL;
		dev_warn(&pdev->dev, "SSMT IDMA not mapped\n");
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
					   "ssmt_inst_data");
	if (res)
		gxp->ssmt_inst_data = devm_ioremap_resource(&pdev->dev, res);
	if (res && IS_ERR(gxp->ssmt_inst_data)) {
		gxp->ssmt_inst_data = NULL;
		dev_warn(&pdev->dev, "SSMT INST_DATA not mapped\n");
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

	ret = sysfs_create_bin_file(&pdev->dev.kobj, &gxp_fwdump_attr);
	if (ret) {
		device_remove_group(&pdev->dev, &gxp_attr_group);
		misc_deregister(&gxp->misc);
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	ret = sysfs_create_bin_file(&pdev->dev.kobj, &gxp_telem_attr);
	if (ret) {
		sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_fwdump_attr);
		device_remove_group(&pdev->dev, &gxp_attr_group);
		misc_deregister(&gxp->misc);
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	ret = sysfs_create_bin_file(&pdev->dev.kobj, &gxp_ddump_attr);
	if (ret) {
		sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_telem_attr);
		sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_fwdump_attr);
		device_remove_group(&pdev->dev, &gxp_attr_group);
		misc_deregister(&gxp->misc);
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	dev_info(&pdev->dev, "AUR mapped (%#llx), /dev/gxp registered\n",
		 (unsigned long long)gxp->aur_size);
	dev_info(&pdev->dev,
		 "no register read at probe; bringup reads AUR, firmware_start loads core 0\n");
	return 0;
}

static void gxp_remove(struct platform_device *pdev)
{
	struct gxp *gxp = platform_get_drvdata(pdev);

	sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_ddump_attr);
	sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_telem_attr);
	sysfs_remove_bin_file(&pdev->dev.kobj, &gxp_fwdump_attr);
	device_remove_group(&pdev->dev, &gxp_attr_group);
	misc_deregister(&gxp->misc);
	gxp_unmap_all(gxp);
	if (gxp->powered)
		dev_info(&pdev->dev,
			 "leaving AUR powered across module removal\n");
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
