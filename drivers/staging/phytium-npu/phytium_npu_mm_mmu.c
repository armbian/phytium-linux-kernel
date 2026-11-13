// SPDX-License-Identifier: GPL-2.0
/* Platform NPU driver for Phytium NPU controller
 *
 * Copyright (C) 2023 Phytium Technology Co., Ltd.
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/list.h>
#include <asm/page.h>
#include <uapi/linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-heap.h>
#include <linux/kernel.h>
#include "phytium_npu.h"
#include "phytium_npu_mmu.h"
#include "phytium_npu_uapi.h"

#define PC_ENTRY_NUM  1024
#define PD_ENTRY_NUM  512
#define PT_ENTRY_NUM  512
#define MMU_DEFAULT_ID 0
struct npu_mmu_config gconfig;//global variable
//#define DEBUG_MMU
#ifdef DEBUG_MMU
#define PRDEBUG(format, ...)	pr_debug(format, ##__VA_ARGS__)
#else
#define PRDEBUG(format, ...)
#endif

static int phytium_npu_release_mmu_source(struct phytium_npu_dev *npudev,
					  struct phytium_npu_session *sess);

int phytium_npu_create_new_mmu_context(struct phytium_npu_dev *npu,
				       struct phytium_npu_session *session)
{
	struct npu_mmu_ctx *ctx;
	struct npu_mmu_catalogue *pc;
	struct phytium_npu_mmu_context *pnmctx;
	size_t i;

	WARN_ON(!session);
	if (!session)
		return -EINVAL;

	ctx = devm_kzalloc(npu->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->mmu_pc = devm_kzalloc(npu->dev, sizeof(*pc), GFP_KERNEL);
	if (!ctx->mmu_pc)
		return -ENOMEM;
	session->share_mctx = ctx;
	INIT_LIST_HEAD(&ctx->mmu_pc->pd_list);
	INIT_LIST_HEAD(&ctx->mmu_pc->pt_list);
	for (i = 0; i < ARRAY_SIZE(session->mmu_ctx); i++) {
		pnmctx = &session->mmu_ctx[i];
		ctx->mmu_pc->mctx = session->share_mctx;
		ctx->pnmctx = pnmctx;
		INIT_LIST_HEAD(&ctx->maplist);
		pnmctx->mctx = ctx;
		pnmctx->context_id = MMU_DEFAULT_ID;
		pnmctx->npu_id = 0;
		pnmctx->virt_base = PHYT_MMU_DDR_VIRT_BASE;
		pnmctx->curr_virt_base = PHYT_MMU_DDR_VIRT_BASE;
		pnmctx->dev = npu->dev;
	}
	return 0;
}

static void phytium_npu_free_mmu_catalogue(struct phytium_npu_dev *npu,
					   struct npu_mmu_catalogue *mmu_pc)
{
	struct npu_mmu_pt *pt, *pt_tmp;
	struct npu_mmu_pd *pd, *pd_tmp;

	if (!mmu_pc)
		return;

	list_for_each_entry_safe(pt, pt_tmp, &mmu_pc->pt_list, pt_link) {
		list_del_init(&pt->pt_link);
		if (pt->desc.cpu_addr)
			dma_free_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
					  (void *)pt->desc.cpu_addr, pt->desc.phys);
		kfree(pt);
	}

	list_for_each_entry_safe(pd, pd_tmp, &mmu_pc->pd_list, pd_link) {
		list_del_init(&pd->pd_link);
		if (pd->desc.cpu_addr)
			dma_free_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
					  (void *)pd->desc.cpu_addr, pd->desc.phys);
		kfree(pd->pt);
		pd->pt = NULL;
		kfree(pd);
	}

	kfree(mmu_pc->pd);
	mmu_pc->pd = NULL;

	if (mmu_pc->desc.cpu_addr) {
		dma_free_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
				  (void *)mmu_pc->desc.cpu_addr, mmu_pc->desc.phys);
		mmu_pc->desc.cpu_addr = 0;
		mmu_pc->desc.phys = 0;
	}
}

int phytium_npu_release_mmu_context(struct phytium_npu_dev *npu, struct phytium_npu_session *sess)
{
	struct npu_mmu_ctx *ctx;
	struct phytium_npu_mmu_context *pnmctx;
	size_t i;

	WARN_ON(!sess);
	if (!sess)
		return -EINVAL;

	phytium_npu_release_mmu_source(npu, sess);//release mmu source first

	ctx = sess->share_mctx;
	if (!ctx) {
		dev_err(npu->dev, "ERR:Mmu context is lost.");
	} else {
		pr_debug("%s,free  mmu ctx:%p\n", __func__, ctx);
		phytium_npu_free_mmu_catalogue(npu, ctx->mmu_pc);
		devm_kfree(npu->dev, ctx->mmu_pc);
		devm_kfree(npu->dev, ctx);
		sess->share_mctx = NULL;
	}

	for (i = 0; i < ARRAY_SIZE(sess->mmu_ctx); i++) {
		pnmctx = &sess->mmu_ctx[i];
		pnmctx->mctx = NULL;
		pr_debug("%s[%d]:release point mmu context %lu", __func__, __LINE__, i);
	}
	return 0;
}

static int phytium_npu_mmu_get_dma_buf(struct npu_mctx_map *nmap)
{
	if (!nmap)
		return -EINVAL;

	nmap->dma_buf = dma_buf_get(nmap->dma_buf_fd);
	if (IS_ERR(nmap->dma_buf))
		return PTR_ERR(nmap->dma_buf);
	pr_debug("Get dma_buf(%d) ok.", nmap->dma_buf_fd);

	return 0;
}

#define CONTEXT_ID_SHIFT	4
#define GET_CONTEXT_ID(X, D)	((X)->id % 4 + (D) * CONTEXT_ID_SHIFT)

struct npu_mctx_map *phytium_npu_mmu_map_init(struct phytium_npu_dev *npu,
			     struct phytium_npu_session *sess,
							struct npu_memory_map *usr_mmap)
{
	struct npu_mctx_map *ncmap;
	int ctxid, ret;

	ncmap = kzalloc(sizeof(*ncmap), GFP_KERNEL);
	if (!ncmap)
		return ERR_PTR(-ENOMEM);

	PRDEBUG("alloc ncmap :%p for fd %d", ncmap, usr_mmap->fd);
	ncmap->dma_buf_fd = usr_mmap->fd;
	ncmap->map_type = usr_mmap->map_type;
	ncmap->virt_addr = usr_mmap->vaddr;
	INIT_LIST_HEAD(&ncmap->mctx_map_entry);
	if (usr_mmap->map_type & NPU_MAP_TYPE_INFERENCE)
		ctxid = NPU_MMU_CONTEXT_MODULE_ID;
	else if (usr_mmap->map_type & NPU_MAP_TYPE_BUF)
		ctxid = NPU_MMU_CONTEXT_IO_ID;
	else
		ctxid = NPU_MMU_CONTEXT_IO_ID;

	sess->mmu_ctx[ctxid].map_type = usr_mmap->map_type;

	sess->mmu_ctx[ctxid].context_id = GET_CONTEXT_ID(sess, ctxid);

	ncmap->mctx = sess->mmu_ctx[ctxid].mctx;
	list_add(&ncmap->mctx_map_entry, &sess->mmu_ctx[ctxid].mctx->maplist);
	ret = phytium_npu_mmu_get_dma_buf(ncmap);
	if (ret) {
		list_del(&ncmap->mctx_map_entry);
		kfree(ncmap);
		dev_err(npu->dev, "mmu context is not ready");
		return ERR_PTR(ret);
	}
	PRDEBUG("%s type ctxid %d mmu hw contex id %u", __func__,
		ctxid, sess->mmu_ctx[ctxid].context_id);
	return ncmap;
}

int phytium_npu_mmu_map_destroy(struct phytium_npu_dev *npu,
					      struct npu_mctx_map *ncmap)
{
	dma_buf_put(ncmap->dma_buf);
	list_del(&ncmap->mctx_map_entry);
	kfree(ncmap);
	PRDEBUG("free ncmap :%p", ncmap);
	return 0;
}

struct npu_mctx_map *phytium_npu_find_mmu_ctx_map(struct phytium_npu_session *sess, int dma_buf_fd)
{
	struct npu_mctx_map *ncmap = NULL, *tmp = NULL;
	struct phytium_npu_mmu_context *pnmctx;
	size_t i;

	WARN_ON(!sess);
	for (i = 0; i < ARRAY_SIZE(sess->mmu_ctx); i++) {
		pnmctx = &sess->mmu_ctx[i];
		if (!pnmctx->mctx) {
			pr_err("pnmctx->mctx is NULL in mmu_ctx[%lu],%s", i, __func__);
			continue;
		}

		list_for_each_entry_safe(ncmap, tmp, &pnmctx->mctx->maplist, mctx_map_entry) {
			if (ncmap->dma_buf_fd == dma_buf_fd)
				return ncmap;
		}
	}

	return NULL;
}

struct dma_buf *phytium_npu_check_and_get_dma_buf(struct phytium_npu_session *sess, int dma_buf_fd)
{
	struct npu_mctx_map *ncmap = NULL, *tmp = NULL;
	struct phytium_npu_mmu_context *pnmctx;
	size_t i;

	WARN_ON(!sess);
	for (i = 0; i < ARRAY_SIZE(sess->mmu_ctx); i++) {
		pnmctx = &sess->mmu_ctx[i];
		if (!pnmctx->mctx) {
			pr_err("pnmctx->mctx is NULL in mmu_ctx[%ld],%s", i, __func__);
			continue;
		}

		list_for_each_entry_safe(ncmap, tmp, &pnmctx->mctx->maplist, mctx_map_entry) {
			if (ncmap->dma_buf_fd == dma_buf_fd)
				goto find_ctx_map;
		}
		ncmap = NULL;
	}

find_ctx_map:
	if (ncmap)
		return ncmap->dma_buf;
	return NULL;
}

static int phytium_npu_get_mmu_base_addr(struct phytium_npu_session *sess)
{
	struct phytium_npu_mmu_context *nmctx = &sess->mmu_ctx[NPU_MMU_CONTEXT_MODULE_ID];

	if (nmctx->virt_base == nmctx->curr_virt_base)
		return nmctx->virt_base;

	return nmctx->curr_virt_base;
}

static u32 phytium_npu_get_mmu_pc_entry(u64 virt)
{
	return (virt & PHYT_MMU_PC_MASK) >> PHYT_MMU_PC_SHIFT;
}

static u32 phytium_npu_get_mmu_pd_entry(u64 virt)
{
	return (virt & PHYT_MMU_PD_MASK) >> PHYT_MMU_PD_SHIFT;
}

/* TODO :support other pagesize */
static u32 phytium_npu_get_mmu_entry(u64 virt)
{
	return (virt & PHYT_MMU_PT_MASK) >> PHYT_MMU_PT_SHIFT;
}

static int phytium_npu_ensure_mmu_pc(struct phytium_npu_dev *npu,
				     struct phytium_npu_mmu_context *nmctx,
				     struct npu_mmu_catalogue *mmu_pc,
				     u64 virt)
{
	dma_addr_t dma_addr;
	void *cpu_addr;

	if (!mmu_pc->desc.phys) {
		cpu_addr = dma_alloc_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
					      &dma_addr, GFP_KERNEL);
		if (!cpu_addr)
			return -ENOMEM;

		mmu_pc->desc.cpu_addr = (u64)cpu_addr;
		mmu_pc->desc.phys = dma_addr;
		mmu_pc->desc.npu_addr_base = virt;
		nmctx->pc_base_phys_addr = dma_addr >> PHYT_MMU_PC_ADDR_SHIFT;
		PRDEBUG("create page catalogue phys address %#llx, Write context:%#x",
			dma_addr, nmctx->pc_base_phys_addr);
	}

	if (!mmu_pc->pd) {
		mmu_pc->pd = kcalloc(PC_ENTRY_NUM, sizeof(*mmu_pc->pd), GFP_KERNEL);
		if (!mmu_pc->pd)
			return -ENOMEM;
		PRDEBUG("create page directory virt address %p", mmu_pc->pd);
	}

	return 0;
}

static struct npu_mmu_pd *
phytium_npu_ensure_mmu_pd(struct phytium_npu_dev *npu,
			  struct npu_mmu_catalogue *mmu_pc,
			  u64 virt)
{
	u32 pc_entry = phytium_npu_get_mmu_pc_entry(virt);
	struct npu_mmu_pd *pd = mmu_pc->pd[pc_entry];
	dma_addr_t dma_addr;
	void *cpu_addr;

	if (pd)
		return pd;

	pd = kzalloc(sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return ERR_PTR(-ENOMEM);

	pd->pt = kcalloc(PD_ENTRY_NUM, sizeof(*pd->pt), GFP_KERNEL);
	if (!pd->pt) {
		kfree(pd);
		return ERR_PTR(-ENOMEM);
	}

	cpu_addr = dma_alloc_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
				      &dma_addr, GFP_KERNEL);
	if (!cpu_addr) {
		kfree(pd->pt);
		pd->pt = NULL;
		kfree(pd);
		return ERR_PTR(-ENOMEM);
	}
	memset(cpu_addr, 0, PHYT_MMU_ALLOC_PAGE_SIZE);

	pd->desc.cpu_addr = (u64)cpu_addr;
	pd->desc.phys = dma_addr;
	pd->mpc = mmu_pc;
	pd->desc.npu_addr_base = virt;

	mmu_pc->pd[pc_entry] = pd;

	list_add_tail(&pd->pd_link, &mmu_pc->pd_list);
	PRDEBUG("create page directory entry desc virt address %llx", pd->desc.cpu_addr);
	return pd;
}

static int phytium_npu_ensure_mmu_pt(struct phytium_npu_dev *npu,
					 struct npu_mmu_catalogue *mmu_pc,
				     struct npu_mmu_pd *pd,
				     u64 virt)
{
	u32 pd_entry = phytium_npu_get_mmu_pd_entry(virt);
	struct npu_mmu_pt *pt = pd->pt[pd_entry];
	dma_addr_t dma_addr;
	void *cpu_addr;

	if (pt)
		return 0;

	pt = kzalloc(sizeof(*pt), GFP_KERNEL);
	if (!pt)
		return -ENOMEM;

	PRDEBUG("create page table address %p", pt);

	cpu_addr = dma_alloc_coherent(npu->dev, PHYT_MMU_ALLOC_PAGE_SIZE,
					      &dma_addr, GFP_KERNEL);
	if (!cpu_addr) {
		kfree(pt);
		return -ENOMEM;
	}
	memset(cpu_addr, 0, PHYT_MMU_ALLOC_PAGE_SIZE);

	pt->mpd = pd;
	pt->desc.cpu_addr = (u64)cpu_addr;
	pt->desc.phys = dma_addr;
	PRDEBUG("create page table entry desc virt address %#llx",
				pt->desc.cpu_addr);
	pt->desc.npu_addr_base = virt;
	pd->pt[pd_entry] = pt;

	list_add_tail(&pt->pt_link, &mmu_pc->pt_list);
	return 0;
}

static struct npu_mmu_pd *
phytium_npu_prepare_mmu_source(struct phytium_npu_mmu_context *nmctx,
			       struct npu_mmu_catalogue *mmu_pc, u64 virt)
{
	struct phytium_npu_dev *npu = phytium_npu_get_npudev();
	struct npu_mmu_pd *pd;
	int ret;

	ret = phytium_npu_ensure_mmu_pc(npu, nmctx, mmu_pc, virt);
	if (ret)
		return ERR_PTR(ret);

	pd = phytium_npu_ensure_mmu_pd(npu, mmu_pc, virt);
	if (IS_ERR(pd))
		return pd;

	ret = phytium_npu_ensure_mmu_pt(npu, mmu_pc, pd, virt);
	if (ret)
		return ERR_PTR(ret);

	return pd;
}

static int phytium_npu_write_mmu_pt(struct npu_mmu_pt *mmu_pt, int entry,
				    u64 phys, int flags)
{
	u64 *ptr = (u64 *)mmu_pt->desc.cpu_addr;

	ptr[entry] = phys | flags;
	PRDEBUG("pt entry %d value %llx", entry, ptr[entry]);
	return 0;
}

static int phytium_npu_write_mmu_pd(struct npu_mmu_pd *mmu_pd, int entry,
				    struct npu_mmu_pt *mmu_pt, int flags)
{
	u64 *ptr = (u64 *)mmu_pd->desc.cpu_addr;

	ptr[entry] = mmu_pt->desc.phys | flags;
	PRDEBUG("pd entry %d value %llx", entry, ptr[entry]);
	return 0;
}

static int phytium_npu_write_mmu_pc(struct npu_mmu_catalogue *mmu_pc, int entry,
				    struct npu_mmu_pd *mmu_pd, int flags)
{
	u32 *ptr = (u32 *)mmu_pc->desc.cpu_addr;

	ptr[entry] = (mmu_pd->desc.phys >> PC_SHIFT) | flags;
	PRDEBUG("pc entry %d value %llx", entry, ptr[entry]);
	return 0;
}

static void phytium_npu_debug_mmu_tlb_info(struct phytium_npu_mmu_context *nmctx, u64 virt)
{
	struct npu_mmu_catalogue *mmu_pc = nmctx->mctx->mmu_pc;
	u32 *pc_ptr;
	u64 *ptr2, *ptr3;

	pc_ptr = (u32 *)mmu_pc->desc.cpu_addr;
	/* debug info */
	PRDEBUG("------mmu pc info-------");
	PRDEBUG("pc_base_phys_addr:%#x, virt_base:%#llx", nmctx->pc_base_phys_addr,
		nmctx->virt_base);
	PRDEBUG("map to virt addr %#llx", virt);
	PRDEBUG("pc phys:%#llx, cpu_addr:%#llx, nvaddr base:%#llx, store pd phy addr:%#x",
		mmu_pc->desc.phys, mmu_pc->desc.cpu_addr, mmu_pc->desc.npu_addr_base,
		pc_ptr[phytium_npu_get_mmu_pc_entry(virt)]);

	struct npu_mmu_pd *mmu_pd = mmu_pc->pd[phytium_npu_get_mmu_pc_entry(virt)];

	ptr2 = (u64 *)mmu_pd->desc.cpu_addr;
	PRDEBUG("pd phys:%#llx, cpu_addr:%#llx, nvaddr base:%#llx, store pt phy addr:%#llx",
		mmu_pd->desc.phys, mmu_pd->desc.cpu_addr, mmu_pd->desc.npu_addr_base,
		ptr2[phytium_npu_get_mmu_pd_entry(virt)]);
	struct npu_mmu_pt *mmu_pt = mmu_pd->pt[phytium_npu_get_mmu_pd_entry(virt)];

	ptr3 = (u64 *)mmu_pt->desc.cpu_addr;
	PRDEBUG("pt phys:%#llx, cpu_addr:%#llx, nvaddr base:%#llx,"
		mmu_pt->desc.phys, mmu_pt->desc.cpu_addr, mmu_pt->desc.npu_addr_base);
	PRDEBUG("store user  addr:%#llx, entry:%d",
		ptr3[phytium_npu_get_mmu_entry(virt)], phytium_npu_get_mmu_entry(virt));
}


static void phytium_npu_mmu_unmap_addr(struct phytium_npu_mmu_context *pnmctx,
				       u64 virt_start, u64 total_len)
{
	struct npu_mmu_catalogue *mmu_pc;
	u64 virt = virt_start;
	u64 virt_end;

	if (!pnmctx || !pnmctx->mctx ||
	    !pnmctx->mctx->mmu_pc || !total_len)
		return;

	if (check_add_overflow(virt_start, total_len, &virt_end))
		return;

	mmu_pc = pnmctx->mctx->mmu_pc;
	if (!mmu_pc->pd)
		return;

	while (virt < virt_end) {
		u32 pc_entry = phytium_npu_get_mmu_pc_entry(virt);
		u32 pd_entry = phytium_npu_get_mmu_pd_entry(virt);
		u32 pt_start = phytium_npu_get_mmu_entry(virt);
		u32 pt_capacity, pt_count;
		struct npu_mmu_pd *pd;
		struct npu_mmu_pt *pt;
		u64 remaining_pages;

		remaining_pages = (virt_end - virt) / PHYT_MMU_ALLOC_PAGE_SIZE;

		pt_capacity = PT_ENTRY_NUM - pt_start;

		pt_count = min_t(u64, remaining_pages, pt_capacity);

		pd = mmu_pc->pd[pc_entry];
		if (pd && pd->pt) {
			pt = pd->pt[pd_entry];

			if (pt && pt->desc.cpu_addr) {
				u64 *pt_table = (u64 *)pt->desc.cpu_addr;

				memset(&pt_table[pt_start], 0,
				       pt_count * sizeof(*pt_table));
			}
		}

		virt += (u64)pt_count * PHYT_MMU_ALLOC_PAGE_SIZE;
	}
}

static int phytium_npu_mmu_map_addr(struct phytium_npu_mmu_context *pnmctx,
				    struct npu_mctx_map *ncmap,
					u64 virt, u64 phys,
					int pagenum, int ptflags)
{
	struct npu_mmu_catalogue *mmu_pc = pnmctx->mctx->mmu_pc;
	struct npu_mmu_pd *pd;
	struct npu_mmu_pt *pt;
	int entry, pd_entry;
	u64 map_virt;

	map_virt = pagenum * PHYT_MMU_ALLOC_PAGE_SIZE + virt;
	pd = phytium_npu_prepare_mmu_source(pnmctx, mmu_pc, map_virt);
	if (IS_ERR(pd)) {
		pr_err("Err for preparing mmu source: %ld\n", PTR_ERR(pd));
		return PTR_ERR(pd);
	}
	entry = phytium_npu_get_mmu_pc_entry(map_virt);
	pd_entry = phytium_npu_get_mmu_pd_entry(map_virt);
	phytium_npu_write_mmu_pc(mmu_pc, entry, pd, PHYT_MMU_ENTRY_VALID);

	entry = phytium_npu_get_mmu_entry(map_virt);
	pt = pd->pt[pd_entry];

	phytium_npu_write_mmu_pd(pd, pd_entry, pt, PHYT_MMU_ENTRY_VALID);
	phytium_npu_write_mmu_pt(pt, entry, phys, ptflags);
	phytium_npu_debug_mmu_tlb_info(pnmctx, map_virt);
	return 0;
}

static void phytium_npu_mmu_get_ctx_pc_base_address(struct phytium_npu_mmu_context *pnmctx)
{
	struct npu_mmu_ctx *mctx = pnmctx->mctx;

	pnmctx->pc_base_phys_addr = mctx->mmu_pc->desc.phys >> PHYT_MMU_PC_ADDR_SHIFT;
}

static int phytium_npu_mmu_map_sg(struct phytium_npu_session *sess, struct npu_mctx_map *ncmap,
				  struct sg_table *sgt)
{
	struct scatterlist *sg;
	struct phytium_npu_mmu_context *pnmctx;
	u64 phys_addr;
	int len, i, flags = 0;
	int npu_page_idx = 0;
	int ret = 0;

	/* the driver will use self virtual address when
	 * the user's config was not included virt_addr
	 */
	if (!ncmap->virt_addr)
		ncmap->virt_addr = phytium_npu_get_mmu_base_addr(sess);
	PRDEBUG("%s: current virt base  %llx\n", __func__, ncmap->virt_addr);
	if (ncmap->map_type & NPU_MAP_TYPE_INFERENCE)
		pnmctx = &sess->mmu_ctx[NPU_MMU_CONTEXT_MODULE_ID];
	else
		pnmctx = &sess->mmu_ctx[NPU_MMU_CONTEXT_IO_ID];
	flags = ncmap->map_type & NPU_MAP_TYPE_RO ? 0x2 : 0;
	flags |= PHYT_MMU_ENTRY_VALID;

	if (unlikely(!pnmctx->pc_base_phys_addr))
		phytium_npu_mmu_get_ctx_pc_base_address(pnmctx);

	for_each_sgtable_dma_sg(sgt, sg, i) {
		int j, num_pages = 0;
		phys_addr = sg_dma_address(sg);
		len = sg_dma_len(sg);

		if (!PAGE_ALIGNED(phys_addr) || !PAGE_ALIGNED(len))
			PRDEBUG("%s:ERROR addr %llx or len %x is not page aligned!\n",
				__func__, phys_addr, len);

		num_pages = len / PHYT_MMU_ALLOC_PAGE_SIZE;
		for (j = 0; j < num_pages; j++) {
			dma_addr_t offset_addr = phys_addr + (j * PHYT_MMU_ALLOC_PAGE_SIZE);
			ret = phytium_npu_mmu_map_addr(pnmctx, ncmap, ncmap->virt_addr,
						offset_addr, npu_page_idx, flags);
			if (ret) {
				goto err_unmap;
			}
			npu_page_idx++;
		}
	}

	return 0;

err_unmap:
	if (npu_page_idx > 0) {
		phytium_npu_mmu_unmap_addr(pnmctx, ncmap->virt_addr, (u64)npu_page_idx * PHYT_MMU_ALLOC_PAGE_SIZE);
	}
	return ret;
}

static int phytium_npu_mmu_unmap_sg(struct npu_mctx_map *ncmap, struct sg_table *sgt)
{
	struct scatterlist *sg;
	struct phytium_npu_mmu_context *pnmctx = ncmap->mctx->pnmctx;
	u64 total_len = 0;
	int i;

	if (!ncmap->mctx || !ncmap->dma_buf) {
		pr_err("ncmap->mctx or ncmap->dma_buf is NULL");
		return 0;
	}
	if (!pnmctx) {
		PRDEBUG("----------------------------------------------------.");
		return 0;
	}
	pr_debug("unmap mmu base virt:%#llx.pnmctx:%p,ncmap:%p", ncmap->virt_addr, pnmctx, ncmap);
	for_each_sgtable_dma_sg(sgt, sg, i) {
		int len = sg_dma_len(sg);
		int num_pages = 0;
		num_pages = len / PHYT_MMU_ALLOC_PAGE_SIZE;
		total_len += (u64)num_pages * PHYT_MMU_ALLOC_PAGE_SIZE;
	}
	phytium_npu_mmu_unmap_addr(pnmctx, ncmap->virt_addr, total_len);
	if (ncmap->attach && ncmap->sgt && ncmap->dma_buf) {
		dma_buf_unmap_attachment_unlocked(ncmap->attach, ncmap->sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(ncmap->dma_buf, ncmap->attach);
		pr_debug("-----detach dma buf fd:%d", ncmap->dma_buf_fd);
	} else {
		pr_err("who is null ? attach:%s, sgt:%s, dam_buf:%s", ncmap->attach ? "OK" : NULL,
		       ncmap->sgt ? "OK" : NULL, ncmap->dma_buf ? "OK" : NULL);
	}
	return 0;
}

int phytium_npu_mmu_unmap(struct phytium_npu_dev *npu, struct phytium_npu_session *sess,
			  struct npu_memory_unmap *usr_unmmap)
{
	struct npu_mctx_map *ncmap;

	if ((npu->activated_stream && npu->activated_stream->session == sess) ||
	    (npu->queued_stream && npu->queued_stream->session == sess)) {
		dev_err(npu->dev, "Cannot unmap memory while stream is active or queued\n");
		return -EBUSY;
	}

	pr_debug("%s, unmap buf fd:%d", __func__, usr_unmmap->fd);
	ncmap = phytium_npu_find_mmu_ctx_map(sess, usr_unmmap->fd);
	if (!ncmap)	{
		dev_err(npu->dev, "Not find npu mmu ctx form sess(%d).", sess->id);
		return -EINVAL;
	}

	phytium_npu_mmu_unmap_sg(ncmap, ncmap->sgt);
	phytium_npu_mmu_map_destroy(npu, ncmap);
	ncmap = NULL;

	return 0;
}

int phytium_npu_import_dmabuf(struct phytium_npu_dev *npu,
			      struct phytium_npu_session *sess,
								struct npu_mctx_map *ncmap)
{
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct dma_buf *buf;
	int err;

	buf = ncmap->dma_buf;
	attach = dma_buf_attach(buf, npu->dev);
	if (IS_ERR(attach)) {
		err = PTR_ERR(attach);
		goto free;
	}

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		err = PTR_ERR(sgt);
		goto detach;
	}
	/* map to mmu tlb */
	if (!npu->nmmu_config.mode_bypass) {
		err = phytium_npu_mmu_map_sg(sess, ncmap, sgt);
		if (err < 0)
			goto umap;
	}
	ncmap->dma_buf = buf;
	ncmap->attach = attach;
	ncmap->sgt = sgt;

	return 0;

umap:
	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
detach:
	dma_buf_detach(buf, attach);
	pr_debug("put dma buf fd:%d", ncmap->dma_buf_fd);
free:
	return err;
}

static int phytium_npu_release_mmu_source(struct phytium_npu_dev *npudev,
					  struct phytium_npu_session *sess)
{
	struct phytium_npu_mmu_context *pnmctx;
	struct npu_mctx_map *ncmap = NULL, *tmp;
	size_t i;

	WARN_ON(!sess);

	for (i = 0; i < ARRAY_SIZE(sess->mmu_ctx); i++) {
		pnmctx = &sess->mmu_ctx[i];
		if (!pnmctx->mctx) {
			pr_err("pnmctx->mctx is NULL in mmu_ctx[%ld],%s", i, __func__);
			continue;
		}
		list_for_each_entry_safe(ncmap, tmp, &pnmctx->mctx->maplist, mctx_map_entry) {
			if (ncmap->attach && ncmap->sgt && ncmap->dma_buf) {
				dma_buf_unmap_attachment_unlocked(ncmap->attach, ncmap->sgt, DMA_BIDIRECTIONAL);
				dma_buf_detach(ncmap->dma_buf, ncmap->attach);
				ncmap->attach = NULL;
				ncmap->sgt = NULL;
			}
			phytium_npu_mmu_map_destroy(npudev, ncmap);
			ncmap = NULL;
		}
	}

	return 0;
}
