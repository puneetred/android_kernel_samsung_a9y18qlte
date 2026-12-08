// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/ashmem_c.c
 *
 * C implementation of Anonymous Shared Memory Subsystem (ashmem) for Linux 6.12.
 */

#define pr_fmt(fmt) "ashmem: " fmt

#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/export.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/mutex.h>
#include <linux/personality.h>
#include <linux/sched/mm.h>
#include <linux/seq_file.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/uio.h>

#include "uapi/ashmem.h"

#define ASHMEM_NAME_PREFIX "dev/ashmem/"
#define ASHMEM_NAME_PREFIX_LEN (sizeof(ASHMEM_NAME_PREFIX) - 1)
#define ASHMEM_FULL_NAME_LEN (ASHMEM_NAME_LEN + ASHMEM_NAME_PREFIX_LEN)
#define ASHMEM_MAX_SIZE (SIZE_MAX >> 1)

#ifdef CONFIG_COMPAT
enum {
	COMPAT_ASHMEM_SET_SIZE		= _IOW(__ASHMEMIOC, 3, compat_size_t),
	COMPAT_ASHMEM_SET_PROT_MASK	= _IOW(__ASHMEMIOC, 5, unsigned int),
	COMPAT_ASHMEM_GET_FILE_ID	= _IOR(__ASHMEMIOC, 11, compat_uptr_t),
};
#endif

struct ashmem_area {
	char name[ASHMEM_NAME_LEN];
	bool has_name;
	struct mutex lock;
	struct file *file;
	size_t size;
	unsigned long prot_mask;
};

static DEFINE_MUTEX(vmfile_fops_lock);
static bool vmfile_fops_init;
static struct file_operations vmfile_fops;
static const struct file_operations ashmem_fops;

static void ashmem_build_full_name(const struct ashmem_area *asma,
				   char out[ASHMEM_FULL_NAME_LEN])
{
	memcpy(out, ASHMEM_NAME_PREFIX, ASHMEM_NAME_PREFIX_LEN);
	if (asma->has_name) {
		strscpy(out + ASHMEM_NAME_PREFIX_LEN, asma->name,
			ASHMEM_NAME_LEN);
	} else {
		out[ASHMEM_NAME_PREFIX_LEN - 1] = '\0';
	}
	out[ASHMEM_FULL_NAME_LEN - 1] = '\0';
}

static int ashmem_open(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma;

	asma = kzalloc(sizeof(*asma), GFP_KERNEL);
	if (!asma)
		return -ENOMEM;

	mutex_init(&asma->lock);
	asma->prot_mask = PROT_READ | PROT_WRITE | PROT_EXEC;
	file->private_data = asma;
	return 0;
}

static int ashmem_release(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	if (asma) {
		if (asma->file)
			fput(asma->file);
		mutex_destroy(&asma->lock);
		kfree(asma);
	}
	return 0;
}

static int ashmem_vmfile_mmap(struct file *file, struct vm_area_struct *vma)
{
	return -EPERM;
}

static unsigned long
ashmem_vmfile_get_unmapped_area(struct file *file, unsigned long addr,
				unsigned long len, unsigned long pgoff,
				unsigned long flags)
{
	return mm_get_unmapped_area(current->mm, file, addr, len, pgoff, flags);
}

static int ashmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ashmem_area *asma = file->private_data;
	int ret = 0;

	mutex_lock(&asma->lock);

	if (asma->size == 0 || asma->size >= ASHMEM_MAX_SIZE) {
		ret = -EINVAL;
		goto out_unlock;
	}

	if ((vma->vm_end - vma->vm_start) > PAGE_ALIGN(asma->size)) {
		ret = -EINVAL;
		goto out_unlock;
	}

	if (!(asma->prot_mask & PROT_WRITE)) {
		if (vma->vm_flags & VM_WRITE) {
			ret = -EPERM;
			goto out_unlock;
		}
		vm_flags_clear(vma, VM_MAYWRITE);
	}
	if (!(asma->prot_mask & PROT_EXEC)) {
		if (vma->vm_flags & VM_EXEC) {
			ret = -EPERM;
			goto out_unlock;
		}
		vm_flags_clear(vma, VM_MAYEXEC);
	}
	if (!(asma->prot_mask & PROT_READ)) {
		if (vma->vm_flags & VM_READ) {
			ret = -EPERM;
			goto out_unlock;
		}
		vm_flags_clear(vma, VM_MAYREAD);
	}

	if (!asma->file) {
		char full_name[ASHMEM_FULL_NAME_LEN];
		struct file *vmfile;

		ashmem_build_full_name(asma, full_name);
		vmfile = shmem_file_setup(full_name, asma->size, vma->vm_flags);
		if (IS_ERR(vmfile)) {
			ret = PTR_ERR(vmfile);
			goto out_unlock;
		}

		mutex_lock(&vmfile_fops_lock);
		if (!vmfile_fops_init) {
			vmfile_fops = *vmfile->f_op;
			vmfile_fops.mmap = ashmem_vmfile_mmap;
			vmfile_fops.get_unmapped_area =
				ashmem_vmfile_get_unmapped_area;
			vmfile_fops_init = true;
		}
		mutex_unlock(&vmfile_fops_lock);

		vmfile->f_op = &vmfile_fops;
		asma->file = vmfile;
	}

	if (vma->vm_flags & VM_SHARED)
		ret = shmem_zero_setup(vma);
	else
		vma_set_anonymous(vma);

	if (ret)
		goto out_unlock;

	vma_set_file(vma, asma->file);

out_unlock:
	mutex_unlock(&asma->lock);
	return ret;
}

static loff_t ashmem_llseek(struct file *file, loff_t offset, int whence)
{
	struct ashmem_area *asma = file->private_data;
	struct file *vmfile = NULL;
	loff_t ret;

	mutex_lock(&asma->lock);
	if (asma->size == 0) {
		mutex_unlock(&asma->lock);
		return -EINVAL;
	}
	if (!asma->file) {
		mutex_unlock(&asma->lock);
		return -EBADF;
	}
	vmfile = get_file(asma->file);
	mutex_unlock(&asma->lock);

	ret = vfs_llseek(vmfile, offset, whence);
	if (ret >= 0)
		file->f_pos = vmfile->f_pos;
	fput(vmfile);
	return ret;
}

static ssize_t ashmem_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct ashmem_area *asma = iocb->ki_filp->private_data;
	struct file *vmfile = NULL;
	ssize_t ret;

	mutex_lock(&asma->lock);
	if (asma->size == 0) {
		mutex_unlock(&asma->lock);
		return 0;
	}
	if (!asma->file) {
		mutex_unlock(&asma->lock);
		return -EBADF;
	}
	vmfile = get_file(asma->file);
	mutex_unlock(&asma->lock);

	ret = vfs_iter_read(vmfile, iter, &iocb->ki_pos, 0);
	if (ret >= 0)
		vmfile->f_pos = iocb->ki_pos;
	fput(vmfile);
	return ret;
}

static int set_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	long len;
	int ret = 0;

	len = strncpy_from_user(local_name, name, ASHMEM_NAME_LEN);
	if (len < 0)
		return len;
	if (len >= ASHMEM_NAME_LEN)
		local_name[ASHMEM_NAME_LEN - 1] = '\0';

	mutex_lock(&asma->lock);
	if (asma->file) {
		ret = -EINVAL;
	} else {
		strscpy(asma->name, local_name, ASHMEM_NAME_LEN);
		asma->has_name = true;
	}
	mutex_unlock(&asma->lock);
	return ret;
}

static int get_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	size_t len;

	mutex_lock(&asma->lock);
	if (asma->has_name)
		strscpy(local_name, asma->name, ASHMEM_NAME_LEN);
	else
		strscpy(local_name, ASHMEM_NAME_DEF, ASHMEM_NAME_LEN);
	mutex_unlock(&asma->lock);

	len = strlen(local_name) + 1;
	if (copy_to_user(name, local_name, len))
		return -EFAULT;
	return 0;
}

static int set_prot_mask(struct ashmem_area *asma, unsigned long prot)
{
	int ret = 0;

	if ((prot & PROT_READ) && (current->personality & READ_IMPLIES_EXEC))
		prot |= PROT_EXEC;

	mutex_lock(&asma->lock);
	if ((asma->prot_mask & prot) != prot)
		ret = -EINVAL;
	else
		asma->prot_mask = prot;
	mutex_unlock(&asma->lock);
	return ret;
}

static int ashmem_pin_unpin(struct ashmem_area *asma, unsigned int cmd,
			    void __user *p)
{
	struct ashmem_pin pin;
	size_t max_size, len;
	int ret = 0;

	if (copy_from_user(&pin, p, sizeof(pin)))
		return -EFAULT;

	mutex_lock(&asma->lock);
	if (!asma->file) {
		ret = -EINVAL;
		goto out_unlock;
	}

	max_size = PAGE_ALIGN(asma->size);
	if (pin.offset > max_size) {
		ret = -EINVAL;
		goto out_unlock;
	}

	len = pin.len ? pin.len : (max_size - pin.offset);
	if (((pin.offset | len) & ~PAGE_MASK) ||
	    len > max_size - pin.offset) {
		ret = -EINVAL;
		goto out_unlock;
	}

	switch (cmd) {
	case ASHMEM_PIN:
		ret = ASHMEM_NOT_PURGED;
		break;
	case ASHMEM_UNPIN:
		ret = 0;
		break;
	case ASHMEM_GET_PIN_STATUS:
		ret = ASHMEM_IS_PINNED;
		break;
	default:
		ret = -EINVAL;
		break;
	}

out_unlock:
	mutex_unlock(&asma->lock);
	return ret;
}

static long ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	long ret = 0;

	switch (cmd) {
	case ASHMEM_SET_NAME:
		ret = set_name(asma, (void __user *)arg);
		break;
	case ASHMEM_GET_NAME:
		ret = get_name(asma, (void __user *)arg);
		break;
	case ASHMEM_SET_SIZE:
		mutex_lock(&asma->lock);
		if (asma->file)
			ret = -EINVAL;
		else
			asma->size = (size_t)arg;
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_GET_SIZE:
		mutex_lock(&asma->lock);
		ret = (long)asma->size;
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_SET_PROT_MASK:
		ret = set_prot_mask(asma, arg);
		break;
	case ASHMEM_GET_PROT_MASK:
		mutex_lock(&asma->lock);
		ret = (long)asma->prot_mask;
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_GET_FILE_ID: {
		unsigned long ino;

		mutex_lock(&asma->lock);
		if (!asma->file) {
			mutex_unlock(&asma->lock);
			ret = -EINVAL;
			break;
		}
		ino = file_inode(asma->file)->i_ino;
		mutex_unlock(&asma->lock);
		if (copy_to_user((void __user *)arg, &ino, sizeof(ino)))
			ret = -EFAULT;
		break;
	}
	case ASHMEM_PIN:
	case ASHMEM_UNPIN:
	case ASHMEM_GET_PIN_STATUS:
		ret = ashmem_pin_unpin(asma, cmd, (void __user *)arg);
		break;
	case ASHMEM_PURGE_ALL_CACHES:
		if (!capable(CAP_SYS_ADMIN))
			ret = -EPERM;
		else
			ret = 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long compat_ashmem_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;

	switch (cmd) {
	case COMPAT_ASHMEM_SET_SIZE:
		return ashmem_ioctl(file, ASHMEM_SET_SIZE, arg);
	case COMPAT_ASHMEM_SET_PROT_MASK:
		return ashmem_ioctl(file, ASHMEM_SET_PROT_MASK, arg);
	case COMPAT_ASHMEM_GET_FILE_ID: {
		compat_uptr_t ino32;

		mutex_lock(&asma->lock);
		if (!asma->file) {
			mutex_unlock(&asma->lock);
			return -EINVAL;
		}
		ino32 = (compat_uptr_t)file_inode(asma->file)->i_ino;
		mutex_unlock(&asma->lock);
		if (copy_to_user(compat_ptr(arg), &ino32, sizeof(ino32)))
			return -EFAULT;
		return 0;
	}
	default:
		return ashmem_ioctl(file, cmd, arg);
	}
}
#endif

static void ashmem_show_fdinfo(struct seq_file *m, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	mutex_lock(&asma->lock);
	if (asma->file)
		seq_printf(m, "inode:\t%lu\n", file_inode(asma->file)->i_ino);
	if (asma->has_name)
		seq_printf(m, "name:\t%s\n", asma->name);
	seq_printf(m, "size\t%zu\n", asma->size);
	mutex_unlock(&asma->lock);
}

static const struct file_operations ashmem_fops = {
	.owner = THIS_MODULE,
	.open = ashmem_open,
	.release = ashmem_release,
	.read_iter = ashmem_read_iter,
	.llseek = ashmem_llseek,
	.mmap = ashmem_mmap,
	.unlocked_ioctl = ashmem_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ashmem_ioctl,
#endif
	.show_fdinfo = ashmem_show_fdinfo,
};

static struct miscdevice ashmem_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ashmem",
	.fops = &ashmem_fops,
};

bool is_ashmem_file(struct file *file);
int ashmem_area_name(struct file *file, char *name);
long ashmem_area_size(struct file *file);
struct file *ashmem_area_vmfile(struct file *file);

bool is_ashmem_file(struct file *file)
{
	return file && file->f_op == &ashmem_fops;
}
EXPORT_SYMBOL_GPL(is_ashmem_file);

int ashmem_area_name(struct file *file, char *name)
{
	struct ashmem_area *asma;

	if (!name || !is_ashmem_file(file))
		return -EINVAL;

	asma = file->private_data;
	mutex_lock(&asma->lock);
	ashmem_build_full_name(asma, name);
	mutex_unlock(&asma->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(ashmem_area_name);

long ashmem_area_size(struct file *file)
{
	struct ashmem_area *asma;
	long size;

	if (!is_ashmem_file(file))
		return 0;

	asma = file->private_data;
	mutex_lock(&asma->lock);
	size = (long)asma->size;
	mutex_unlock(&asma->lock);
	return size;
}
EXPORT_SYMBOL_GPL(ashmem_area_size);

struct file *ashmem_area_vmfile(struct file *file)
{
	struct ashmem_area *asma;
	struct file *vmfile = NULL;

	if (!is_ashmem_file(file))
		return NULL;

	asma = file->private_data;
	mutex_lock(&asma->lock);
	if (asma->file)
		vmfile = get_file(asma->file);
	mutex_unlock(&asma->lock);
	return vmfile;
}
EXPORT_SYMBOL_GPL(ashmem_area_vmfile);

static int __init ashmem_init(void)
{
	int ret;

	ret = misc_register(&ashmem_misc);
	if (ret) {
		pr_err("failed to register misc device (%d)\n", ret);
		return ret;
	}

	pr_info("initialized (C driver)\n");
	return 0;
}
device_initcall(ashmem_init);
