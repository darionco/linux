/*
 * Copyright (c) 2015-2018 TrustKernel Incorporated
 * All Rights Reserved.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/dma-buf.h>
#include <linux/hugetlb.h>
#include <linux/anon_inodes.h>

#include <linux/sched.h>
#include <linux/mm.h>

#include "tee_core_priv.h"
#include "tee_shm.h"

MODULE_IMPORT_NS("DMA_BUF");

static struct tee_shm *tee_shm_alloc_static(struct tee *tee, size_t size,
		uint32_t flags)
{
	struct tee_shm *shm;

	shm = tee->ops->alloc(tee, size, flags);
	if (IS_ERR_OR_NULL(shm))
		return NULL;

	return shm;
}

struct tee_shm *tkcore_alloc_shm(struct tee *tee, size_t size, uint32_t flags)
{
	struct tee_shm *shm;

	shm = tee_shm_alloc_static(tee, size, flags);
	if (IS_ERR_OR_NULL(shm))
		goto exit;

	shm->tee = tee;

exit:
	return shm;
}

void tkcore_shm_free(struct tee_shm *shm)
{
	if (IS_ERR_OR_NULL(shm))
		return;

	if (WARN_ON(!shm->tee))
		return;

	shm->tee->ops->free(shm);
}

/*
 * The buffers lie in memory that is reserved for the TEE. Processes pass them
 * around and back to this driver by descriptor; no device uses them.
 */
static int __tee_shm_attach_dma_buf(struct dma_buf *dmabuf,
				    struct dma_buf_attachment *attach)
{
	return -EOPNOTSUPP;
}

static struct sg_table *
__tee_shm_dma_buf_map_dma_buf(struct dma_buf_attachment *attach,
			      enum dma_data_direction dir)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static void __tee_shm_dma_buf_unmap_dma_buf(struct dma_buf_attachment *attach,
					    struct sg_table *table,
					    enum dma_data_direction dir)
{
}

static void __tee_shm_dma_buf_release(struct dma_buf *dmabuf)
{
	struct tee_shm *shm = dmabuf->priv;

	tee_shm_free_io(shm);
}

/* Marks the mappings of our buffers */
static const struct vm_operations_struct tee_shm_vm_ops = { };

/*
 * The buffer behind an address in a mapping, and the offset into it, or NULL
 * when the mapping is something else. The caller holds the mmap lock.
 */
struct tee_shm *tee_shm_from_vma(struct vm_area_struct *vma,
				 unsigned long addr, size_t *offset)
{
	/* a private mapping may have been copied */
	if (vma->vm_ops != &tee_shm_vm_ops || !(vma->vm_flags & VM_SHARED))
		return NULL;

	*offset = addr - vma->vm_start + (vma->vm_pgoff << PAGE_SHIFT);

	return vma->vm_private_data;
}

static int __tee_shm_dma_buf_mmap(struct dma_buf *dmabuf,
				  struct vm_area_struct *vma)
{
	struct tee_shm *shm = dmabuf->priv;
	size_t size = vma->vm_end - vma->vm_start;
	int ret;
	pgprot_t prot;
	unsigned long pfn;

	pfn = (shm->static_shm.paddr >> PAGE_SHIFT) + vma->vm_pgoff;

	if (shm->flags & TEE_SHM_CACHED)
		prot = vma->vm_page_prot;
	else
		prot = pgprot_noncached(vma->vm_page_prot);

	ret =
		remap_pfn_range(vma, vma->vm_start, pfn, size, prot);
	if (!ret) {
		vma->vm_private_data = (void *)shm;
		vma->vm_ops = &tee_shm_vm_ops;
	}

	return ret;
}

static const struct dma_buf_ops tee_static_shm_dma_buf_ops = {
	.attach = __tee_shm_attach_dma_buf,
	.map_dma_buf = __tee_shm_dma_buf_map_dma_buf,
	.unmap_dma_buf = __tee_shm_dma_buf_unmap_dma_buf,
	.release = __tee_shm_dma_buf_release,
	.mmap = __tee_shm_dma_buf_mmap,
};

static struct dma_buf *tee_static_shm_export(struct tee_shm *shm)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);

	exp_info.priv = shm;
	exp_info.ops = &tee_static_shm_dma_buf_ops;
	exp_info.size = shm->size_alloc;
	exp_info.flags = O_RDWR;

	return dma_buf_export(&exp_info);
}

/*
 * Make a descriptor for a dma-buf that already owns its references. When that
 * fails, the release of the dma-buf drops them.
 */
static int tee_static_shm_install_fd(struct dma_buf *dmabuf, int *ptr_fd)
{
	int fd;

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		return fd;
	}

	*ptr_fd = fd;

	return 0;
}

struct tee_shm *tee_shm_alloc_from_rpc(struct tee *tee, size_t size,
				uint16_t name, uint32_t extra_flags)
{
	struct tee_shm *shm = NULL;

	mutex_lock(&tee->lock);

	if (name) {
		struct tee_shm *p;
		list_for_each_entry(p, &tee->list_rpc_shm, entry) {
			/* check for conflict of shm name */
			if (p->shm_name == name)
				goto out;
		}

		extra_flags |= TEEC_MEM_NAMEDSHM;
	}

	shm = tkcore_alloc_shm(tee, size,
			TEE_SHM_TEMP | TEE_SHM_FROM_RPC | extra_flags);
	if (IS_ERR_OR_NULL(shm)) {
		pr_err("buffer allocation failed (%ld)\n",
			PTR_ERR(shm));
		goto out;
	}

	tee_inc_stats(&tee->stats[TEE_STATS_SHM_IDX]);
	list_add_tail(&shm->entry, &tee->list_rpc_shm);

	shm->shm_name = name;
	shm->ctx = NULL;

out:
	mutex_unlock(&tee->lock);
	return shm;
}

void tee_shm_free_from_rpc(struct tee_shm *shm)
{
	struct tee *tee;

	if (shm == NULL)
		return;

	tee = shm->tee;
	mutex_lock(&tee->lock);

	if (shm->ctx == NULL) {
		tee_dec_stats(&shm->tee->stats[TEE_STATS_SHM_IDX]);
		/*
		 * REE commands would not be able to reference
		 * this piece of shared memory after list_del()
		 */
		list_del(&shm->entry);
	}

	tkcore_shm_free(shm);
	mutex_unlock(&tee->lock);
}

static struct tee_shm *shm_from_paddr(struct tee *tee, void *paddr)
{
	struct list_head *pshm;

	if (list_empty(&tee->list_rpc_shm))
		return NULL;

	list_for_each(pshm, &tee->list_rpc_shm) {
		void *this_addr;
		struct tee_shm *shm;

		shm = list_entry(pshm, struct tee_shm, entry);
		this_addr = (void *) (unsigned long) shm->static_shm.paddr;

		if (this_addr == paddr) {
			if (shm->shm_name != 0)
				return NULL;

			return shm;
		}
	}

	return NULL;
}

static struct tee_shm *shm_from_name(struct tee *tee, unsigned long shm_name)
{
	struct tee_shm *shm;

	if (shm_name == 0 || shm_name >= 1024)
		return NULL;

	if (list_empty(&tee->list_rpc_shm))
		return NULL;

	list_for_each_entry(shm, &tee->list_rpc_shm, entry) {
		if ((uint16_t) shm_name == shm->shm_name)
			return shm;
	}

	return NULL;
}

static int shm_get_fd(struct tee *tee, struct tee_context *ctx,
				struct tee_shm *shm, int *ptr_fd)
{
	struct dma_buf *dmabuf;
	int ret;

	shm->dev = get_device(_DEV(tee));
	if (!shm->dev)
		return -EINVAL;

	ret = tee_get(tee);
	if (WARN_ON(ret)) {
		put_device(shm->dev);
		shm->dev = NULL;
		return -EINVAL;
	}

	if (ctx)
		tee_context_get(ctx);

	if (WARN_ON(!tee->ops->shm_inc_ref(shm))) {
		if (ctx)
			tee_context_put(ctx);
		tee_put(tee);
		put_device(shm->dev);
		shm->dev = NULL;
		return -EINVAL;
	}

	dmabuf = tee_static_shm_export(shm);
	if (IS_ERR(dmabuf)) {
		// decrease reference counter of shm
		tee->ops->free(shm);
		if (ctx)
			tee_context_put(ctx);
		tee_put(tee);
		put_device(shm->dev);
		shm->dev = NULL;

		return -ENOMEM;
	}

	// a named shm is never moved to ctx
	if (ctx) {
		list_move(&shm->entry, &ctx->list_shm);
		shm->ctx = ctx;
	}

	return tee_static_shm_install_fd(dmabuf, ptr_fd);
}

/* Buffer allocated by rpc from fw and to be accessed by the user
 * Not need to be registered as it is not allocated by the user
 */
int tee_shm_fd_for_rpc(struct tee_context *ctx, struct tee_shm_io *shm_io)
{
	int ret;

	struct tee_shm *shm;
	struct tee *tee = ctx->tee;
	bool is_named_shm = shm_io->flags & TEEC_MEM_NAMEDSHM;

	shm_io->fd_shm = 0;

	mutex_lock(&tee->lock);

	shm = is_named_shm ? shm_from_name(tee,
			(unsigned long) shm_io->buffer) :
		shm_from_paddr(tee, shm_io->buffer);
	if (shm == NULL) {
		ret = -ENOMEM;
		goto out;
	}

	if (shm_io->size != 0) {
		if (shm_io->size > shm->size_req) {
			ret = -E2BIG;
			goto out;
		}
	} else {
		shm_io->size = shm->size_req;
	}

	/*
	 * do not increase refctr of context for a named shm,
	 * because life cycle of shm of this type is managed by TEE
	 */
	ret = shm_get_fd(tee, is_named_shm ? NULL: ctx,
			shm, &shm_io->fd_shm);

out:
	mutex_unlock(&tee->lock);
	return ret;
}

int tee_shm_alloc_io(struct tee_context *ctx, struct tee_shm_io *shm_io)
{
	struct dma_buf *dmabuf;
	struct tee_shm *shm;
	struct tee *tee = ctx->tee;
	int ret;

	shm_io->fd_shm = 0;

	mutex_lock(&tee->lock);
	shm = tkcore_alloc_shm(tee, shm_io->size, shm_io->flags);
	if (IS_ERR_OR_NULL(shm)) {
		ret = -ENOMEM;
		goto out;
	}

	dmabuf = tee_static_shm_export(shm);
	if (IS_ERR(dmabuf)) {
		tkcore_shm_free(shm);
		ret = PTR_ERR(dmabuf);
		goto out;
	}

	shm->ctx = ctx;
	shm->dev = get_device(_DEV(tee));
	ret = tee_get(tee);
	WARN_ON(ret);		/* tee_core_get must not issue */
	tee_context_get(ctx);

	tee_inc_stats(&tee->stats[TEE_STATS_SHM_IDX]);
	list_add_tail(&shm->entry, &ctx->list_shm);

	ret = tee_static_shm_install_fd(dmabuf, &shm_io->fd_shm);
out:
	mutex_unlock(&tee->lock);
	return ret;
}

void tee_shm_free_io(struct tee_shm *shm)
{
	struct tee *tee = shm->tee;

	struct tee_context *ctx = shm->ctx;
	struct device *dev = shm->dev;

	mutex_lock(&tee->lock);

	tee_dec_stats(&tee->stats[TEE_STATS_SHM_IDX]);
	if (shm->ctx) {
		/*
		 * if shm->ctx is NULL, this is a named shm,
		 * and could only be freed with tee_shm_free_from_rpc()
		 */
		list_del(&shm->entry);
	}

	tkcore_shm_free(shm);

	if (ctx)
		tee_context_put(ctx);
	if (dev)
		put_device(dev);
	tee_put(tee);
	mutex_unlock(&tee->lock);
}

static int tee_shm_db_get(struct tee *tee, struct tee_shm *shm, int fd,
			  size_t size, size_t offset)
{
	struct dma_buf *dma_buf;
	struct tee_shm *src;

	dma_buf = dma_buf_get(fd);
	if (IS_ERR(dma_buf))
		return PTR_ERR(dma_buf);

	/* The TEE can only reach the memory that this driver allocates from */
	if (dma_buf->ops != &tee_static_shm_dma_buf_ops)
		goto err;

	src = dma_buf->priv;
	if (src->tee != tee)
		goto err;

	if (offset > dma_buf->size || size > dma_buf->size - offset) {
		pr_err("dma_buf too small %zu < %zu + %zu\n",
			dma_buf->size, size, offset);
		goto err;
	}

	shm->static_shm.paddr = src->static_shm.paddr + offset;
	/* keeps the memory allocated until tkcore_shm_put() */
	shm->static_shm.dma_buf = dma_buf;

	return 0;

err:
	dma_buf_put(dma_buf);
	return -EINVAL;
}

struct tee_shm *tkcore_shm_get(struct tee_context *ctx,
				struct TEEC_SharedMemory *c_shm,
				size_t size, size_t offset)
{
	struct tee_shm *shm;
	struct tee *tee = ctx->tee;
	int ret;

	mutex_lock(&tee->lock);
	shm = kzalloc(sizeof(*shm), GFP_KERNEL);
	if (IS_ERR_OR_NULL(shm)) {
		pr_err("can't alloc tee_shm\n");
		ret = -ENOMEM;
		goto err;
	}

	shm->ctx = ctx;
	shm->tee = tee;
	shm->dev = _DEV(tee);
	/* the flags of the client say nothing about this object */
	shm->flags = TEE_SHM_MEMREF;
	shm->size_req = size;
	shm->size_alloc = 0;

	if (c_shm->d.fd) {
		ret = tee_shm_db_get(tee, shm, c_shm->d.fd, size, offset);
		if (ret)
			goto err;
	} else if (!c_shm->buffer) {
		pr_debug("null buffer, pass 'as is'\n");
	} else {
		ret = -EINVAL;
		goto err;
	}

	mutex_unlock(&tee->lock);
	return shm;

err:
	kfree(shm);
	mutex_unlock(&tee->lock);
	return ERR_PTR(ret);
}

void tkcore_shm_put(struct tee_context *ctx, struct tee_shm *shm)
{
	if (WARN_ON(!ctx))
		return;

	if (WARN_ON(!ctx->tee))
		return;

	if (WARN_ON(!shm))
		return;

	WARN_ON(!(shm->flags & TEE_SHM_MEMREF));

	mutex_lock(&ctx->tee->lock);

	if (shm->static_shm.dma_buf)
		dma_buf_put(shm->static_shm.dma_buf);

	/*
	 * it's safe we free shm here, because the shm
	 * is not the one that's exported via
	 * tee_static_shm_export()
	 */
	kfree(shm);
	mutex_unlock(&ctx->tee->lock);
}
