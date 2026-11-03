#include <linux/acpi.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#define TCM_NAME		"tcm"

#define IOC_MAGIC		'c'
#define TCM_INFO_GET		_IOR(IOC_MAGIC, 7, int)
#define TCM_BLOCK_INFO_GET	_IOWR(IOC_MAGIC, 9, int)

typedef struct {
	void *base;
	size_t block_size;
	size_t block_num;
} tcm_info_t;

typedef struct {
	u32 block_id;
	u32 reserved;
	u64 phys;
	u64 size;
	u64 cpu_affinity_mask;
} tcm_block_info_t;

struct tcm_block {
	phys_addr_t phys;
	size_t size;
	u64 cpu_affinity_mask;
};

struct tcm_direct_dev {
	struct miscdevice miscdev;
	struct device *dev;
	phys_addr_t phys;
	size_t size;
	size_t block_size;
	size_t block_num;
	struct tcm_block *blocks;
};

static int tcm_parse_cpu_mask(struct device_node *tcm_node, u64 *mask)
{
	struct device_node *cpu_node;
	u64 cpu_mask = 0;
	int i;

	if (!mask)
		return -EINVAL;

	for (i = 0;; i++) {
		u32 cpu_reg;

		cpu_node = of_parse_phandle(tcm_node, "cpus", i);
		if (!cpu_node)
			break;

		if (!of_property_read_u32(cpu_node, "reg", &cpu_reg) &&
		    cpu_reg < 64)
			cpu_mask |= BIT_ULL(cpu_reg);

		of_node_put(cpu_node);
	}

	*mask = cpu_mask;
	return i == 0 ? -ENOENT : 0;
}

static int tcm_finalize_blocks(struct platform_device *pdev,
			       struct tcm_direct_dev *tcm, size_t block_num)
{
	struct resource *parent_res;
	size_t i;

	parent_res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!parent_res)
		return -EINVAL;

	if (!block_num)
		return -EINVAL;

	tcm->phys = tcm->blocks[0].phys;
	tcm->block_size = tcm->blocks[0].size;

	for (i = 0; i < block_num; i++) {
		if (tcm->blocks[i].phys < parent_res->start ||
		    tcm->blocks[i].phys + tcm->blocks[i].size >
		    parent_res->end + 1)
			return -EINVAL;

		if (tcm->blocks[i].size != tcm->block_size) {
			dev_err(&pdev->dev,
				"direct mmap layout requires equal-sized blocks, block%zu size=0x%zx expected=0x%zx\n",
				i, tcm->blocks[i].size, tcm->block_size);
			return -EINVAL;
		}
	}

	tcm->block_num = block_num;
	tcm->size = tcm->block_size * tcm->block_num;
	return 0;
}

static int tcm_collect_of_blocks(struct platform_device *pdev,
				 struct tcm_direct_dev *tcm, size_t child_count)
{
	struct device_node *np = pdev->dev.of_node;
	size_t block_idx = 0;

	for_each_available_child_of_node_scoped(np, child) {
		struct resource child_res;
		u64 cpu_affinity_mask = 0;
		int ret;

		if (block_idx >= child_count)
			break;

		ret = of_address_to_resource(child, 0, &child_res);
		if (ret < 0)
			return ret;

		tcm->blocks[block_idx].phys = child_res.start;
		tcm->blocks[block_idx].size = resource_size(&child_res);
		if (tcm_parse_cpu_mask(child, &cpu_affinity_mask) == 0)
			tcm->blocks[block_idx].cpu_affinity_mask =
				cpu_affinity_mask;
		block_idx++;
	}

	return block_idx;
}

#ifdef CONFIG_ACPI
struct tcm_acpi_crs_ctx {
	struct resource res;
	unsigned int count;
};

static acpi_status tcm_acpi_crs_cb(struct acpi_resource *ares, void *context)
{
	struct tcm_acpi_crs_ctx *ctx = context;
	struct resource_win win;

	memset(&win, 0, sizeof(win));

	if (!acpi_dev_resource_memory(ares, &win.res) &&
	    !acpi_dev_resource_address_space(ares, &win) &&
	    !acpi_dev_resource_ext_address_space(ares, &win))
		return AE_OK;

	if (!(win.res.flags & IORESOURCE_MEM))
		return AE_OK;

	ctx->res = win.res;
	ctx->count++;

	return AE_OK;
}

static int tcm_acpi_read_prop_u64(acpi_handle handle, const char *name,
				  u64 *val)
{
	struct acpi_buffer buf = { ACPI_ALLOCATE_BUFFER, NULL };
	union acpi_object *dsd, *prop, *key, *value;
	acpi_status status;
	unsigned int i;

	status = acpi_evaluate_object(handle, "_DSD", NULL, &buf);
	if (ACPI_FAILURE(status) || !buf.pointer)
		return -ENODEV;

	dsd = buf.pointer;
	if (dsd->type != ACPI_TYPE_PACKAGE || dsd->package.count < 2 ||
	    dsd->package.elements[1].type != ACPI_TYPE_PACKAGE)
		goto bad;

	for (i = 0; i < dsd->package.elements[1].package.count; i++) {
		prop = &dsd->package.elements[1].package.elements[i];
		if (prop->type != ACPI_TYPE_PACKAGE || prop->package.count != 2)
			continue;
		key = &prop->package.elements[0];
		value = &prop->package.elements[1];
		if (key->type != ACPI_TYPE_STRING ||
		    strcmp(key->string.pointer, name))
			continue;
		if (value->type != ACPI_TYPE_INTEGER)
			goto bad;
		*val = value->integer.value;
		kfree(buf.pointer);
		return 0;
	}

bad:
	kfree(buf.pointer);
	return -EINVAL;
}

/*
 * Check whether @handle describes a block of this layout and optionally fill
 * @block from it. Return 0 if it is a block, -ENOENT if it is not part of the
 * layout, or another negative error code if it is a malformed block.
 *
 * The same predicate is used for counting and filling so that both walks skip
 * the same children and agree on the block order.
 */
static int tcm_acpi_get_block(acpi_handle handle, struct resource *parent,
			      struct tcm_block *block)
{
	struct tcm_acpi_crs_ctx ctx = { 0 };
	unsigned long long sta;
	acpi_status status;
	u64 mask = 0;

	status = acpi_bus_get_status_handle(handle, &sta);
	if (ACPI_FAILURE(status))
		return -ENOENT;
	/* Same test as acpi_device_is_present()/acpi_device_is_enabled(). */
	if (!(sta & (ACPI_STA_DEVICE_PRESENT | ACPI_STA_DEVICE_FUNCTIONING)) ||
	    !(sta & ACPI_STA_DEVICE_ENABLED))
		return -ENOENT;

	if (!acpi_has_method(handle, METHOD_NAME__CRS))
		return -ENOENT;

	status = acpi_walk_resources(handle, METHOD_NAME__CRS,
				     tcm_acpi_crs_cb, &ctx);
	if (ACPI_FAILURE(status))
		return -EINVAL;

	if (!ctx.count)
		return -ENOENT;
	if (ctx.count > 1) {
		acpi_handle_err(handle, "expected exactly one memory resource in _CRS\n");
		return -EINVAL;
	}

	/* Ranges outside the parent window are not blocks of this layout. */
	if (ctx.res.start < parent->start || ctx.res.end > parent->end)
		return -ENOENT;

	if (block) {
		block->phys = ctx.res.start;
		block->size = resource_size(&ctx.res);
		tcm_acpi_read_prop_u64(handle, "cpu-affinity-mask", &mask);
		block->cpu_affinity_mask = mask;
	}

	return 0;
}

struct tcm_acpi_ctx {
	struct resource parent;
	struct tcm_block *blocks;
	size_t count;
	size_t idx;
	int err;
};

static acpi_status tcm_acpi_count_cb(acpi_handle handle, u32 level,
				     void *context, void **ret_val)
{
	struct tcm_acpi_ctx *ac = context;
	int ret;

	ret = tcm_acpi_get_block(handle, &ac->parent, NULL);
	if (!ret) {
		ac->count++;
	} else if (ret != -ENOENT) {
		ac->err = ret;
		return AE_CTRL_TERMINATE;
	}

	return AE_OK;
}

static acpi_status tcm_acpi_fill_cb(acpi_handle handle, u32 level,
				    void *context, void **ret_val)
{
	struct tcm_acpi_ctx *ac = context;
	int ret;

	/* The count walk has already validated every child. */
	if (ac->err)
		return AE_CTRL_TERMINATE;

	if (ac->idx >= ac->count) {
		ac->err = -EINVAL;
		return AE_CTRL_TERMINATE;
	}

	ret = tcm_acpi_get_block(handle, &ac->parent, &ac->blocks[ac->idx]);
	if (ret == -ENOENT)
		return AE_OK;
	if (ret) {
		ac->err = ret;
		return AE_CTRL_TERMINATE;
	}

	ac->idx++;

	return AE_OK;
}

static int tcm_acpi_count_blocks(struct platform_device *pdev,
				 struct resource *parent)
{
	acpi_handle handle = ACPI_HANDLE(&pdev->dev);
	struct tcm_acpi_ctx ac = { .parent = *parent };
	acpi_status status;

	if (!handle)
		return 0;

	status = acpi_walk_namespace(ACPI_TYPE_DEVICE, handle, 1,
				     tcm_acpi_count_cb, NULL, &ac, NULL);
	if (ACPI_FAILURE(status))
		return -ENODEV;
	if (ac.err)
		return ac.err;

	return ac.count;
}

static int tcm_collect_acpi_blocks(struct platform_device *pdev,
				   struct tcm_direct_dev *tcm,
				   struct resource *parent, size_t child_count)
{
	struct tcm_acpi_ctx ac = { .parent = *parent };
	acpi_handle handle = ACPI_HANDLE(&pdev->dev);
	acpi_status status;

	if (!handle)
		return 0;

	ac.blocks = tcm->blocks;
	ac.count = child_count;

	status = acpi_walk_namespace(ACPI_TYPE_DEVICE, handle, 1,
				     tcm_acpi_fill_cb, NULL, &ac, NULL);
	if (ACPI_FAILURE(status))
		return -ENODEV;
	if (ac.err)
		return ac.err;

	return ac.idx;
}
#else
static int tcm_acpi_count_blocks(struct platform_device *pdev,
				 struct resource *parent)
{
	return 0;
}

static int tcm_collect_acpi_blocks(struct platform_device *pdev,
				   struct tcm_direct_dev *tcm,
				   struct resource *parent, size_t child_count)
{
	return -ENODEV;
}
#endif

static int tcm_parse_layout(struct platform_device *pdev,
			    struct tcm_direct_dev *tcm)
{
	struct resource *parent_res;
	int child_count;
	int ret;

	parent_res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!parent_res)
		return -EINVAL;

	tcm->phys = parent_res->start;
	tcm->size = resource_size(parent_res);
	tcm->block_size = tcm->size;
	tcm->block_num = 1;
	tcm->blocks = NULL;

	if (pdev->dev.of_node)
		child_count = of_get_available_child_count(pdev->dev.of_node);
	else
		child_count = tcm_acpi_count_blocks(pdev, parent_res);
	if (child_count < 0)
		return child_count;

	if (!child_count) {
		tcm->blocks = devm_kcalloc(&pdev->dev, 1,
					   sizeof(*tcm->blocks),
					   GFP_KERNEL);
		if (!tcm->blocks)
			return -ENOMEM;

		tcm->blocks[0].phys = tcm->phys;
		tcm->blocks[0].size = tcm->size;
		return 0;
	}

	tcm->blocks = devm_kcalloc(&pdev->dev, child_count,
				   sizeof(*tcm->blocks), GFP_KERNEL);
	if (!tcm->blocks)
		return -ENOMEM;

	if (pdev->dev.of_node)
		ret = tcm_collect_of_blocks(pdev, tcm, child_count);
	else
		ret = tcm_collect_acpi_blocks(pdev, tcm, parent_res,
					      child_count);
	if (ret < 0)
		return ret;

	return tcm_finalize_blocks(pdev, tcm, ret);
}

static int tcm_open(struct inode *inode, struct file *file)
{
	struct miscdevice *miscdev = file->private_data;
	struct tcm_direct_dev *tcm;

	tcm = container_of(miscdev, struct tcm_direct_dev, miscdev);
	file->private_data = tcm;
	return 0;
}

static int tcm_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct tcm_direct_dev *tcm = file->private_data;
	unsigned long vma_size = vma->vm_end - vma->vm_start;
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long mapped = 0;

	if (!tcm)
		return -ENODEV;

	if (offset >= tcm->size)
		return -EINVAL;
	if (vma_size > tcm->size - offset)
		return -EINVAL;

	if (!tcm->block_size || !tcm->blocks)
		return -ENODEV;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 3, 0)
	vm_flags_set(vma, VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
#else
	vma->vm_flags |= VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP;
#endif

	while (mapped < vma_size) {
		unsigned long cur = offset + mapped;
		size_t block_idx = cur / tcm->block_size;
		unsigned long block_off = cur % tcm->block_size;
		unsigned long chunk;
		unsigned long long phys;

		if (block_idx >= tcm->block_num)
			return -EINVAL;
		if (block_off >= tcm->blocks[block_idx].size)
			return -EINVAL;

		chunk = tcm->blocks[block_idx].size - block_off;
		if (chunk > vma_size - mapped)
			chunk = vma_size - mapped;

		phys = tcm->blocks[block_idx].phys + block_off;
		if (remap_pfn_range(vma, vma->vm_start + mapped,
				    phys >> PAGE_SHIFT, chunk,
				    vma->vm_page_prot))
			return -EAGAIN;

		mapped += chunk;
	}

	return 0;
}

static long tcm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct tcm_direct_dev *tcm = file->private_data;

	if (!tcm)
		return -ENODEV;

	if (cmd == TCM_INFO_GET) {
		tcm_info_t info;

		info.base = (void *)(uintptr_t)tcm->phys;
		info.block_size = tcm->block_size;
		info.block_num = tcm->block_num;

		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;

		return 0;
	}

	if (cmd == TCM_BLOCK_INFO_GET) {
		tcm_block_info_t block_info;

		if (copy_from_user(&block_info, (void __user *)arg,
				   sizeof(block_info)))
			return -EFAULT;

		if (block_info.block_id >= tcm->block_num)
			return -EINVAL;

		block_info.phys = tcm->blocks[block_info.block_id].phys;
		block_info.size = tcm->blocks[block_info.block_id].size;
		block_info.cpu_affinity_mask =
			tcm->blocks[block_info.block_id].cpu_affinity_mask;

		if (copy_to_user((void __user *)arg, &block_info,
				 sizeof(block_info)))
			return -EFAULT;

		return 0;
	}

	return -ENOTTY;
}

static const struct file_operations tcm_fops = {
	.owner = THIS_MODULE,
	.open = tcm_open,
	.mmap = tcm_mmap,
	.unlocked_ioctl = tcm_ioctl,
};

static const struct of_device_id tcm_dt_ids[] = {
	{ .compatible = "spacemit,k1-pro-tcm" },
	{ .compatible = "spacemit,k1-x-tcm" },
	{ .compatible = "spacemit,k1-tcm" },
	{}
};
MODULE_DEVICE_TABLE(of, tcm_dt_ids);

static const struct acpi_device_id tcm_acpi_ids[] = {
	{ "SPMT001C", 0 },
	{}
};
MODULE_DEVICE_TABLE(acpi, tcm_acpi_ids);

static int tcm_probe(struct platform_device *pdev)
{
	struct tcm_direct_dev *tcm;
	int ret;

	tcm = devm_kzalloc(&pdev->dev, sizeof(*tcm), GFP_KERNEL);
	if (!tcm)
		return -ENOMEM;

	tcm->dev = &pdev->dev;
	ret = tcm_parse_layout(pdev, tcm);
	if (ret < 0)
		return ret;

	tcm->miscdev.minor = MISC_DYNAMIC_MINOR;
	tcm->miscdev.name = TCM_NAME;
	tcm->miscdev.fops = &tcm_fops;
	tcm->miscdev.mode = 0666;

	ret = misc_register(&tcm->miscdev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, tcm);

	dev_info(&pdev->dev,
		 "direct mmap phys 0x%llx size 0x%zx block_size 0x%zx block_num %zu via /dev/%s\n",
		 (unsigned long long)tcm->phys, tcm->size,
		 tcm->block_size, tcm->block_num, TCM_NAME);

	return 0;
}

static void tcm_remove(struct platform_device *pdev)
{
	struct tcm_direct_dev *tcm = platform_get_drvdata(pdev);

	if (!tcm)
		return;

	misc_deregister(&tcm->miscdev);
}

static struct platform_driver tcm_driver = {
	.driver = {
		.name = TCM_NAME,
		.of_match_table = tcm_dt_ids,
		.acpi_match_table = ACPI_PTR(tcm_acpi_ids),
	},
	.probe = tcm_probe,
	.remove = tcm_remove,
};

module_platform_driver(tcm_driver);
