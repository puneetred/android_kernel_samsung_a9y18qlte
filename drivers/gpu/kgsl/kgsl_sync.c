// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2012-2016, The Linux Foundation. All rights reserved. */

#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/dma-fence.h>
#include <linux/sync_file.h>

#include "kgsl.h"
#include "kgsl_device.h"
#include "kgsl_sync.h"

struct kgsl_syncsource {
	struct kref refcount;
	int id;
	struct kgsl_process_private *private;
	u64 fence_context;
	atomic_t seqno;
	spinlock_t lock;
	char name[32];
};

struct kgsl_syncsource_fence {
	struct dma_fence fence;
	struct kgsl_syncsource *syncsource;
};

static inline struct kgsl_sync_fence *to_kgsl_fence(struct dma_fence *fence)
{
	return container_of(fence, struct kgsl_sync_fence, fence);
}

static void kgsl_sync_timeline_free(struct kref *kref)
{
	struct kgsl_sync_timeline *ktimeline =
		container_of(kref, struct kgsl_sync_timeline, kref);

	kfree(ktimeline);
}

static inline void kgsl_sync_timeline_put(struct kgsl_sync_timeline *ktimeline)
{
	if (ktimeline)
		kref_put(&ktimeline->kref, kgsl_sync_timeline_free);
}

static inline void kgsl_sync_timeline_get(struct kgsl_sync_timeline *ktimeline)
{
	kref_get(&ktimeline->kref);
}

static const char *kgsl_fence_get_driver_name(struct dma_fence *fence)
{
	return "kgsl-timeline";
}

static const char *kgsl_fence_get_timeline_name(struct dma_fence *fence)
{
	struct kgsl_sync_fence *kfence = to_kgsl_fence(fence);

	return kfence->ktimeline->name;
}

static void kgsl_fence_release(struct dma_fence *fence)
{
	struct kgsl_sync_fence *kfence = to_kgsl_fence(fence);

	kgsl_sync_timeline_put(kfence->ktimeline);
	dma_fence_free(fence);
}

static void kgsl_fence_timeline_value_str(struct dma_fence *fence,
					  char *str, int size)
{
	struct kgsl_sync_fence *kfence = to_kgsl_fence(fence);
	struct kgsl_sync_timeline *ktimeline = kfence->ktimeline;
	unsigned int retired = 0, queued = 0;

	if (ktimeline->device) {
		struct kgsl_context *ctx =
			kgsl_context_get(ktimeline->device, ktimeline->context_id);
		if (ctx) {
			kgsl_readtimestamp(ktimeline->device, ctx,
					   KGSL_TIMESTAMP_RETIRED, &retired);
			kgsl_readtimestamp(ktimeline->device, ctx,
					   KGSL_TIMESTAMP_QUEUED, &queued);
			kgsl_context_put(ctx);
		}
	}

	snprintf(str, size, "%u queued:%u retired:%u",
		 ktimeline->last_timestamp, queued, retired);
}

static void kgsl_fence_value_str(struct dma_fence *fence, char *str, int size)
{
	struct kgsl_sync_fence *kfence = to_kgsl_fence(fence);

	snprintf(str, size, "%u", kfence->timestamp);
}

static const struct dma_fence_ops kgsl_dma_fence_ops = {
	.get_driver_name = kgsl_fence_get_driver_name,
	.get_timeline_name = kgsl_fence_get_timeline_name,
	.release = kgsl_fence_release,
	.timeline_value_str = kgsl_fence_timeline_value_str,
	.fence_value_str = kgsl_fence_value_str,
};

static void kgsl_sync_timeline_signal(struct kgsl_sync_timeline *ktimeline,
				      unsigned int timestamp)
{
	struct kgsl_sync_fence *kfence, *next;
	unsigned long flags;
	LIST_HEAD(signaled);

	spin_lock_irqsave(&ktimeline->lock, flags);
	if (timestamp_cmp(timestamp, ktimeline->last_timestamp) > 0)
		ktimeline->last_timestamp = timestamp;

	list_for_each_entry_safe(kfence, next, &ktimeline->active_list,
				 child_list) {
		if (timestamp_cmp(ktimeline->last_timestamp,
				  kfence->timestamp) >= 0) {
			list_move_tail(&kfence->child_list, &signaled);
			dma_fence_signal_locked(&kfence->fence);
		}
	}
	spin_unlock_irqrestore(&ktimeline->lock, flags);

	list_for_each_entry_safe(kfence, next, &signaled, child_list) {
		list_del_init(&kfence->child_list);
		dma_fence_put(&kfence->fence);
	}
}

static void kgsl_sync_timeline_signal_cb(struct kgsl_device *device,
					 struct kgsl_event_group *group,
					 void *priv, int result)
{
	struct kgsl_sync_timeline *ktimeline = priv;
	unsigned int retired = 0;

	kgsl_readtimestamp(device, group->context, KGSL_TIMESTAMP_RETIRED,
			   &retired);
	kgsl_sync_timeline_signal(ktimeline, retired);
	kgsl_sync_timeline_put(ktimeline);
}

int kgsl_add_fence_event(struct kgsl_device *device,
	u32 context_id, u32 timestamp, void __user *data, int len,
	struct kgsl_device_private *owner)
{
	struct kgsl_timestamp_event_fence priv = { .fence_fd = -1 };
	struct kgsl_sync_timeline *ktimeline;
	struct kgsl_sync_fence *kfence;
	struct kgsl_context *context;
	struct sync_file *sync_file;
	unsigned int cur = 0;
	unsigned long flags;
	bool already_retired;
	int ret;

	if (len != sizeof(priv))
		return -EINVAL;

	context = kgsl_context_get_owner(owner, context_id);
	if (!context)
		return -EINVAL;

	ktimeline = context->timeline;
	if (!ktimeline || test_bit(KGSL_CONTEXT_PRIV_INVALID, &context->priv)) {
		ret = -EINVAL;
		goto out_put_ctx;
	}

	kfence = kzalloc(sizeof(*kfence), GFP_KERNEL);
	if (!kfence) {
		ret = -ENOMEM;
		goto out_put_ctx;
	}

	kgsl_sync_timeline_get(ktimeline);
	kfence->ktimeline = ktimeline;
	kfence->timestamp = timestamp;
	INIT_LIST_HEAD(&kfence->child_list);
	dma_fence_init(&kfence->fence, &kgsl_dma_fence_ops,
		       &ktimeline->lock, ktimeline->fence_context, timestamp);

	sync_file = sync_file_create(&kfence->fence);
	if (!sync_file) {
		ret = -ENOMEM;
		goto out_put_fence;
	}

	priv.fence_fd = get_unused_fd_flags(O_CLOEXEC);
	if (priv.fence_fd < 0) {
		ret = priv.fence_fd;
		goto out_put_syncfile;
	}

	kgsl_readtimestamp(device, context, KGSL_TIMESTAMP_RETIRED, &cur);
	already_retired = timestamp_cmp(cur, timestamp) >= 0;

	if (!already_retired) {
		spin_lock_irqsave(&ktimeline->lock, flags);
		if (ktimeline->destroyed ||
		    timestamp_cmp(ktimeline->last_timestamp, timestamp) >= 0) {
			dma_fence_signal_locked(&kfence->fence);
			spin_unlock_irqrestore(&ktimeline->lock, flags);
			already_retired = true;
		} else {
			dma_fence_get(&kfence->fence);
			list_add_tail(&kfence->child_list, &ktimeline->active_list);
			spin_unlock_irqrestore(&ktimeline->lock, flags);

			kgsl_sync_timeline_get(ktimeline);
			ret = kgsl_add_event(device, &context->events, timestamp,
					     kgsl_sync_timeline_signal_cb, ktimeline);
			if (ret) {
				spin_lock_irqsave(&ktimeline->lock, flags);
				if (!list_empty(&kfence->child_list)) {
					list_del_init(&kfence->child_list);
					spin_unlock_irqrestore(&ktimeline->lock, flags);
					dma_fence_put(&kfence->fence);
				} else {
					spin_unlock_irqrestore(&ktimeline->lock, flags);
				}
				kgsl_sync_timeline_put(ktimeline);
				goto out_put_fd;
			}
		}
	} else {
		kgsl_sync_timeline_signal(ktimeline, cur);
		dma_fence_signal(&kfence->fence);
	}

	if (copy_to_user(data, &priv, sizeof(priv))) {
		ret = -EFAULT;
		goto out_put_fd;
	}

	fd_install(priv.fence_fd, sync_file->file);
	dma_fence_put(&kfence->fence);
	kgsl_context_put(context);
	return 0;

out_put_fd:
	put_unused_fd(priv.fence_fd);
out_put_syncfile:
	fput(sync_file->file);
out_put_fence:
	dma_fence_put(&kfence->fence);
out_put_ctx:
	kgsl_context_put(context);
	return ret;
}

int kgsl_sync_timeline_create(struct kgsl_context *context)
{
	struct kgsl_sync_timeline *ktimeline;

	ktimeline = kzalloc(sizeof(*ktimeline), GFP_KERNEL);
	if (!ktimeline)
		return -ENOMEM;

	kref_init(&ktimeline->kref);
	ktimeline->fence_context = dma_fence_context_alloc(1);
	ktimeline->last_timestamp = 0;
	ktimeline->device = context->device;
	ktimeline->context_id = context->id;
	spin_lock_init(&ktimeline->lock);
	INIT_LIST_HEAD(&ktimeline->active_list);
	snprintf(ktimeline->name, sizeof(ktimeline->name),
		 "%s_%.10s(%d)-%u",
		 context->device->name,
		 current->group_leader->comm,
		 current->group_leader->pid,
		 context->id);

	context->timeline = ktimeline;
	return 0;
}

void kgsl_sync_timeline_destroy(struct kgsl_context *context)
{
	struct kgsl_sync_timeline *ktimeline = context->timeline;
	struct kgsl_sync_fence *kfence, *next;
	unsigned long flags;
	LIST_HEAD(pending);

	if (!ktimeline)
		return;

	spin_lock_irqsave(&ktimeline->lock, flags);
	ktimeline->destroyed = true;
	ktimeline->device = NULL;
	list_for_each_entry_safe(kfence, next, &ktimeline->active_list,
				 child_list) {
		list_move_tail(&kfence->child_list, &pending);
		dma_fence_set_error(&kfence->fence, -ECANCELED);
		dma_fence_signal_locked(&kfence->fence);
	}
	spin_unlock_irqrestore(&ktimeline->lock, flags);

	list_for_each_entry_safe(kfence, next, &pending, child_list) {
		list_del_init(&kfence->child_list);
		dma_fence_put(&kfence->fence);
	}

	context->timeline = NULL;
	kgsl_sync_timeline_put(ktimeline);
}

static void kgsl_sync_callback(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct kgsl_sync_fence_waiter *kwaiter =
		container_of(cb, struct kgsl_sync_fence_waiter, cb);

	kwaiter->func(kwaiter->priv);
	dma_fence_put(kwaiter->fence);
	kfree(kwaiter);
}

struct kgsl_sync_fence_waiter *kgsl_sync_fence_async_wait(int fd,
	void (*func)(void *priv), void *priv)
{
	struct kgsl_sync_fence_waiter *kwaiter;
	struct dma_fence *fence;
	int status;

	fence = sync_file_get_fence(fd);
	if (!fence)
		return ERR_PTR(-EINVAL);

	kwaiter = kzalloc(sizeof(*kwaiter), GFP_ATOMIC);
	if (!kwaiter) {
		dma_fence_put(fence);
		return ERR_PTR(-ENOMEM);
	}

	kwaiter->fence = fence;
	kwaiter->priv = priv;
	kwaiter->func = func;
	snprintf(kwaiter->name, sizeof(kwaiter->name), "%s:%s",
		 fence->ops->get_driver_name ?
			fence->ops->get_driver_name(fence) : "fence",
		 fence->ops->get_timeline_name ?
			fence->ops->get_timeline_name(fence) : "");

	status = dma_fence_add_callback(fence, &kwaiter->cb, kgsl_sync_callback);
	if (status) {
		kfree(kwaiter);
		dma_fence_put(fence);
		if (status == -ENOENT)
			return NULL;
		return ERR_PTR(status);
	}

	return kwaiter;
}

int kgsl_sync_fence_async_cancel(struct kgsl_sync_fence_waiter *kwaiter)
{
	if (!kwaiter)
		return 0;

	if (dma_fence_remove_callback(kwaiter->fence, &kwaiter->cb)) {
		dma_fence_put(kwaiter->fence);
		kfree(kwaiter);
		return 1;
	}
	return 0;
}

static const char *kgsl_syncsource_get_driver_name(struct dma_fence *fence)
{
	return "kgsl-syncsource";
}

static const char *kgsl_syncsource_get_timeline_name(struct dma_fence *fence)
{
	struct kgsl_syncsource_fence *sf =
		container_of(fence, struct kgsl_syncsource_fence, fence);

	return sf->syncsource->name;
}

static void kgsl_syncsource_fence_release(struct dma_fence *fence)
{
	struct kgsl_syncsource_fence *sf =
		container_of(fence, struct kgsl_syncsource_fence, fence);

	kgsl_syncsource_put(sf->syncsource);
	dma_fence_free(fence);
}

static const struct dma_fence_ops kgsl_syncsource_fence_ops = {
	.get_driver_name = kgsl_syncsource_get_driver_name,
	.get_timeline_name = kgsl_syncsource_get_timeline_name,
	.release = kgsl_syncsource_fence_release,
};

long kgsl_ioctl_syncsource_create(struct kgsl_device_private *dev_priv,
					unsigned int cmd, void *data)
{
	struct kgsl_syncsource_create *param = data;
	struct kgsl_process_private *private = dev_priv->process_priv;
	struct kgsl_syncsource *syncsource;
	int ret, id;

	syncsource = kzalloc(sizeof(*syncsource), GFP_KERNEL);
	if (!syncsource)
		return -ENOMEM;

	kref_init(&syncsource->refcount);
	syncsource->private = private;
	syncsource->fence_context = dma_fence_context_alloc(1);
	atomic_set(&syncsource->seqno, 0);
	spin_lock_init(&syncsource->lock);
	snprintf(syncsource->name, sizeof(syncsource->name),
		 "kgsl-syncsrc-%d", current->group_leader->pid);

	idr_preload(GFP_KERNEL);
	spin_lock(&private->syncsource_lock);
	id = idr_alloc(&private->syncsource_idr, syncsource, 1, 0, GFP_NOWAIT);
	if (id > 0) {
		syncsource->id = id;
		param->id = id;
		ret = 0;
	} else {
		ret = id;
	}
	spin_unlock(&private->syncsource_lock);
	idr_preload_end();

	if (ret)
		kfree(syncsource);

	return ret;
}

static struct kgsl_syncsource *
kgsl_syncsource_get(struct kgsl_process_private *private, int id)
{
	int result = 0;
	struct kgsl_syncsource *syncsource;

	spin_lock(&private->syncsource_lock);
	syncsource = idr_find(&private->syncsource_idr, id);
	if (syncsource)
		result = kref_get_unless_zero(&syncsource->refcount);
	spin_unlock(&private->syncsource_lock);

	return result ? syncsource : NULL;
}

static void kgsl_syncsource_destroy(struct kref *kref)
{
	struct kgsl_syncsource *syncsource =
		container_of(kref, struct kgsl_syncsource, refcount);
	struct kgsl_process_private *private = syncsource->private;

	spin_lock(&private->syncsource_lock);
	if (syncsource->id != 0) {
		idr_remove(&private->syncsource_idr, syncsource->id);
		syncsource->id = 0;
	}
	spin_unlock(&private->syncsource_lock);

	kfree(syncsource);
}

void kgsl_syncsource_put(struct kgsl_syncsource *syncsource)
{
	if (syncsource)
		kref_put(&syncsource->refcount, kgsl_syncsource_destroy);
}

long kgsl_ioctl_syncsource_destroy(struct kgsl_device_private *dev_priv,
					unsigned int cmd, void *data)
{
	struct kgsl_syncsource_destroy *param = data;
	struct kgsl_process_private *private = dev_priv->process_priv;
	struct kgsl_syncsource *syncsource;

	spin_lock(&private->syncsource_lock);
	syncsource = idr_find(&private->syncsource_idr, param->id);
	if (syncsource) {
		idr_remove(&private->syncsource_idr, param->id);
		syncsource->id = 0;
	}
	spin_unlock(&private->syncsource_lock);

	if (!syncsource)
		return -EINVAL;

	kgsl_syncsource_put(syncsource);
	return 0;
}

long kgsl_ioctl_syncsource_create_fence(struct kgsl_device_private *dev_priv,
					unsigned int cmd, void *data)
{
	struct kgsl_syncsource_create_fence *param = data;
	struct kgsl_syncsource *syncsource;
	struct kgsl_syncsource_fence *sf;
	struct sync_file *sync_file;
	int fd, ret = -EINVAL;

	syncsource = kgsl_syncsource_get(dev_priv->process_priv, param->id);
	if (!syncsource)
		return -EINVAL;

	sf = kzalloc(sizeof(*sf), GFP_KERNEL);
	if (!sf) {
		ret = -ENOMEM;
		goto out_put_src;
	}

	kref_get(&syncsource->refcount);
	sf->syncsource = syncsource;
	dma_fence_init(&sf->fence, &kgsl_syncsource_fence_ops,
		       &syncsource->lock, syncsource->fence_context,
		       atomic_inc_return(&syncsource->seqno));

	sync_file = sync_file_create(&sf->fence);
	if (!sync_file) {
		ret = -ENOMEM;
		goto out_put_fence;
	}

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		fput(sync_file->file);
		goto out_put_fence;
	}

	fd_install(fd, sync_file->file);
	dma_fence_put(&sf->fence);
	param->fence_fd = fd;
	kgsl_syncsource_put(syncsource);
	return 0;

out_put_fence:
	dma_fence_put(&sf->fence);
out_put_src:
	kgsl_syncsource_put(syncsource);
	return ret;
}

long kgsl_ioctl_syncsource_signal_fence(struct kgsl_device_private *dev_priv,
					unsigned int cmd, void *data)
{
	struct kgsl_syncsource_signal_fence *param = data;
	struct kgsl_syncsource *syncsource;
	struct dma_fence *fence;
	int ret = 0;

	syncsource = kgsl_syncsource_get(dev_priv->process_priv, param->id);
	if (!syncsource)
		return -EINVAL;

	fence = sync_file_get_fence(param->fence_fd);
	if (!fence) {
		ret = -EBADF;
		goto out_put_src;
	}

	if (fence->ops == &kgsl_syncsource_fence_ops) {
		struct kgsl_syncsource_fence *sf =
			container_of(fence, struct kgsl_syncsource_fence, fence);
		if (sf->syncsource == syncsource)
			dma_fence_signal(fence);
		else
			ret = -EINVAL;
	} else {
		dma_fence_signal(fence);
	}

	dma_fence_put(fence);
out_put_src:
	kgsl_syncsource_put(syncsource);
	return ret;
}
