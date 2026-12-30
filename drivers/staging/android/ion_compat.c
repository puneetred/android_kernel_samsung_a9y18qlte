// SPDX-License-Identifier: GPL-2.0
/*
 * Legacy Android /dev/ion compatibility character device backed by DMA-BUF heaps.
 * Translates legacy ION allocation, sharing, importing, and cache-sync IOCTLs
 * onto modern Linux dma-heap ("system" / "system-uncached") and dma_buf APIs.
 */

#include <linux/compat.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define ION_FLAG_CACHED			BIT(0)

#define ION_IOC_MAGIC			'I'
#define ION_IOC_MSM_MAGIC		'M'

struct ion_allocation_data {
	__u64 len;
	__u64 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
	__u32 pad;
};

struct ion_fd_data {
	__s32 handle;
	__s32 fd;
};

struct ion_handle_data {
	__s32 handle;
};

struct ion_custom_data {
	__u32 cmd;
	__u32 pad;
	__u64 arg;
};

struct ion_flush_data {
	__s32 handle;
	__s32 fd;
	__u64 vaddr;
	__u32 offset;
	__u32 length;
};

#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_FREE		_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define ION_IOC_MAP		_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE		_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT		_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_CUSTOM		_IOWR(ION_IOC_MAGIC, 6, struct ion_custom_data)
#define ION_IOC_SYNC		_IOWR(ION_IOC_MAGIC, 7, struct ion_fd_data)

#define ION_IOC_CLEAN_CACHES		_IOWR(ION_IOC_MSM_MAGIC, 0, struct ion_flush_data)
#define ION_IOC_INV_CACHES		_IOWR(ION_IOC_MSM_MAGIC, 1, struct ion_flush_data)
#define ION_IOC_CLEAN_INV_CACHES	_IOWR(ION_IOC_MSM_MAGIC, 2, struct ion_flush_data)

#ifdef CONFIG_COMPAT
struct compat_ion_allocation_data {
	__u32 len;
	__u32 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
};

struct compat_ion_custom_data {
	__u32 cmd;
	__u32 arg;
};

struct compat_ion_flush_data {
	__s32 handle;
	__s32 fd;
	__u32 vaddr;
	__u32 offset;
	__u32 length;
};

#define COMPAT_ION_IOC_ALLOC	_IOWR(ION_IOC_MAGIC, 0, struct compat_ion_allocation_data)
#define COMPAT_ION_IOC_CUSTOM	_IOWR(ION_IOC_MAGIC, 6, struct compat_ion_custom_data)

#define COMPAT_ION_IOC_CLEAN_CACHES	_IOWR(ION_IOC_MSM_MAGIC, 0, struct compat_ion_flush_data)
#define COMPAT_ION_IOC_INV_CACHES	_IOWR(ION_IOC_MSM_MAGIC, 1, struct compat_ion_flush_data)
#define COMPAT_ION_IOC_CLEAN_INV_CACHES	_IOWR(ION_IOC_MSM_MAGIC, 2, struct compat_ion_flush_data)
#endif

struct ion_compat_handle {
	int id;
	unsigned int refcnt;
	struct dma_buf *dmabuf;
};

struct ion_compat_client {
	struct mutex lock;
	struct idr handles;
};

static struct ion_compat_handle *
ion_compat_find_by_dmabuf_locked(struct ion_compat_client *client,
				 struct dma_buf *dmabuf)
{
	struct ion_compat_handle *h;
	int id;

	idr_for_each_entry(&client->handles, h, id) {
		if (h->dmabuf == dmabuf)
			return h;
	}
	return NULL;
}

static int ion_compat_insert_dmabuf(struct ion_compat_client *client,
				    struct dma_buf *dmabuf,
				    bool take_ref_on_reuse)
{
	struct ion_compat_handle *h;
	int id;

	mutex_lock(&client->lock);
	h = ion_compat_find_by_dmabuf_locked(client, dmabuf);
	if (h) {
		h->refcnt++;
		id = h->id;
		mutex_unlock(&client->lock);
		if (!take_ref_on_reuse)
			dma_buf_put(dmabuf);
		return id;
	}

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) {
		mutex_unlock(&client->lock);
		return -ENOMEM;
	}

	id = idr_alloc(&client->handles, h, 1, INT_MAX, GFP_KERNEL);
	if (id < 0) {
		mutex_unlock(&client->lock);
		kfree(h);
		return id;
	}

	h->id = id;
	h->refcnt = 1;
	h->dmabuf = dmabuf;
	mutex_unlock(&client->lock);
	return id;
}

static int ion_compat_alloc(struct ion_compat_client *client,
			    size_t len, unsigned int flags, s32 *out_handle)
{
	const char *heap_name;
	struct dma_heap *heap;
	struct dma_buf *dmabuf;
	int id;

	if (!len)
		return -EINVAL;

	heap_name = (flags & ION_FLAG_CACHED) ? "system" : "system-uncached";
	heap = dma_heap_find(heap_name);
	if (!heap && !(flags & ION_FLAG_CACHED))
		heap = dma_heap_find("system");
	if (!heap)
		return -ENODEV;

	dmabuf = dma_heap_buffer_alloc(heap, len, O_RDWR | O_CLOEXEC, 0);
	dma_heap_put(heap);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	id = ion_compat_insert_dmabuf(client, dmabuf, true);
	if (id < 0) {
		dma_buf_put(dmabuf);
		return id;
	}

	*out_handle = id;
	return 0;
}

static int ion_compat_free(struct ion_compat_client *client, s32 handle_id)
{
	struct ion_compat_handle *h;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle_id);
	if (!h) {
		mutex_unlock(&client->lock);
		return -EINVAL;
	}

	if (--h->refcnt > 0) {
		mutex_unlock(&client->lock);
		return 0;
	}

	idr_remove(&client->handles, handle_id);
	mutex_unlock(&client->lock);

	dma_buf_put(h->dmabuf);
	kfree(h);
	return 0;
}

static struct dma_buf *ion_compat_get_dmabuf(struct ion_compat_client *client,
					     s32 handle_id)
{
	struct ion_compat_handle *h;
	struct dma_buf *dmabuf = NULL;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle_id);
	if (h) {
		get_dma_buf(h->dmabuf);
		dmabuf = h->dmabuf;
	}
	mutex_unlock(&client->lock);
	return dmabuf;
}

static int ion_compat_share(struct ion_compat_client *client,
			    struct ion_fd_data *data)
{
	struct dma_buf *dmabuf;
	int fd;

	dmabuf = ion_compat_get_dmabuf(client, data->handle);
	if (!dmabuf)
		return -EINVAL;

	fd = dma_buf_fd(dmabuf, O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		return fd;
	}

	data->fd = fd;
	return 0;
}

static int ion_compat_import(struct ion_compat_client *client,
			     struct ion_fd_data *data)
{
	struct dma_buf *dmabuf;
	int id;

	dmabuf = dma_buf_get(data->fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	id = ion_compat_insert_dmabuf(client, dmabuf, false);
	if (id < 0) {
		dma_buf_put(dmabuf);
		return id;
	}

	data->handle = id;
	return 0;
}

static int ion_compat_flush_cache(struct ion_compat_client *client,
				  s32 handle_id, s32 fd, u32 offset, u32 length,
				  unsigned int op)
{
	struct dma_buf *dmabuf = NULL;
	bool use_partial;
	int ret = 0;

	if (fd >= 0) {
		dmabuf = dma_buf_get(fd);
		if (IS_ERR(dmabuf))
			dmabuf = NULL;
	}
	if (!dmabuf && handle_id > 0)
		dmabuf = ion_compat_get_dmabuf(client, handle_id);
	if (!dmabuf)
		return -EINVAL;

	use_partial = length > 0 && (u64)offset + length <= dmabuf->size;

	switch (op) {
	case 0: /* CLEAN */
		ret = use_partial ?
			dma_buf_end_cpu_access_partial(dmabuf, DMA_TO_DEVICE, offset, length) :
			dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
		break;
	case 1: /* INV */
		ret = use_partial ?
			dma_buf_begin_cpu_access_partial(dmabuf, DMA_FROM_DEVICE, offset, length) :
			dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		break;
	case 2: /* CLEAN_INV */
		if (use_partial) {
			ret = dma_buf_end_cpu_access_partial(dmabuf, DMA_BIDIRECTIONAL, offset, length);
			if (!ret)
				ret = dma_buf_begin_cpu_access_partial(dmabuf, DMA_BIDIRECTIONAL, offset, length);
		} else {
			ret = dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
			if (!ret)
				ret = dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	dma_buf_put(dmabuf);
	return ret;
}

static int ion_compat_sync_fd(int fd)
{
	struct dma_buf *dmabuf;
	int ret;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	ret = dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	if (!ret)
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	dma_buf_put(dmabuf);
	return ret;
}

static int ion_compat_custom(struct ion_compat_client *client,
			     u32 custom_cmd, void __user *uarg, bool is_compat)
{
	u32 op;

	switch (custom_cmd) {
	case ION_IOC_CLEAN_CACHES:
		op = 0;
		break;
	case ION_IOC_INV_CACHES:
		op = 1;
		break;
	case ION_IOC_CLEAN_INV_CACHES:
		op = 2;
		break;
#ifdef CONFIG_COMPAT
	case COMPAT_ION_IOC_CLEAN_CACHES:
		op = 0;
		break;
	case COMPAT_ION_IOC_INV_CACHES:
		op = 1;
		break;
	case COMPAT_ION_IOC_CLEAN_INV_CACHES:
		op = 2;
		break;
#endif
	default:
		return -ENOTTY;
	}

#ifdef CONFIG_COMPAT
	if (is_compat) {
		struct compat_ion_flush_data d;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		return ion_compat_flush_cache(client, d.handle, d.fd, d.offset, d.length, op);
	}
#endif
	{
		struct ion_flush_data d;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		return ion_compat_flush_cache(client, d.handle, d.fd, d.offset, d.length, op);
	}
}

static long ion_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct ion_compat_client *client = filp->private_data;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case ION_IOC_ALLOC: {
		struct ion_allocation_data data;
		int ret;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		ret = ion_compat_alloc(client, data.len, data.flags, &data.handle);
		if (ret)
			return ret;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			ion_compat_free(client, data.handle);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_FREE: {
		struct ion_handle_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return ion_compat_free(client, data.handle);
	}
	case ION_IOC_MAP:
	case ION_IOC_SHARE: {
		struct ion_fd_data data;
		int ret;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		ret = ion_compat_share(client, &data);
		if (ret)
			return ret;
		if (copy_to_user(uarg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case ION_IOC_IMPORT: {
		struct ion_fd_data data;
		int ret;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		ret = ion_compat_import(client, &data);
		if (ret)
			return ret;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			ion_compat_free(client, data.handle);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_SYNC: {
		struct ion_fd_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return ion_compat_sync_fd(data.fd);
	}
	case ION_IOC_CUSTOM: {
		struct ion_custom_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return ion_compat_custom(client, data.cmd,
					 (void __user *)(unsigned long)data.arg, false);
	}
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long ion_compat_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct ion_compat_client *client = filp->private_data;
	void __user *uarg = compat_ptr(arg);

	switch (cmd) {
	case COMPAT_ION_IOC_ALLOC: {
		struct compat_ion_allocation_data data;
		int ret;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		ret = ion_compat_alloc(client, data.len, data.flags, &data.handle);
		if (ret)
			return ret;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			ion_compat_free(client, data.handle);
			return -EFAULT;
		}
		return 0;
	}
	case COMPAT_ION_IOC_CUSTOM: {
		struct compat_ion_custom_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return ion_compat_custom(client, data.cmd, compat_ptr(data.arg), true);
	}
	default:
		return ion_compat_ioctl(filp, cmd, (unsigned long)uarg);
	}
}
#endif

static int ion_compat_open(struct inode *inode, struct file *filp)
{
	struct ion_compat_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	mutex_init(&client->lock);
	idr_init(&client->handles);
	filp->private_data = client;
	return 0;
}

static int ion_compat_release(struct inode *inode, struct file *filp)
{
	struct ion_compat_client *client = filp->private_data;
	struct ion_compat_handle *h;
	int id;

	idr_for_each_entry(&client->handles, h, id) {
		dma_buf_put(h->dmabuf);
		kfree(h);
	}
	idr_destroy(&client->handles);
	kfree(client);
	return 0;
}

static const struct file_operations ion_compat_fops = {
	.owner = THIS_MODULE,
	.open = ion_compat_open,
	.release = ion_compat_release,
	.unlocked_ioctl = ion_compat_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ion_compat_compat_ioctl,
#endif
};

static struct miscdevice ion_compat_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &ion_compat_fops,
	.mode = 0666,
};

static int __init ion_compat_init(void)
{
	return misc_register(&ion_compat_dev);
}
device_initcall(ion_compat_init);

MODULE_LICENSE("GPL");
MODULE_IMPORT_NS(DMA_BUF);
