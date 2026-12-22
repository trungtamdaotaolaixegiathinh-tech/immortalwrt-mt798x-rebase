/*
 * Copyright (c) 2017 MediaTek Inc.
 * Author: Xiangsheng Hou <xiangsheng.hou@mediatek.com>
 * Copyright (c) 2020-2022 Felix Fietkau <nbd@nbd.name>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/gfp.h>
#include <linux/slab.h>
#include <linux/bits.h>
#include <linux/bitmap.h>
#include <linux/crc32.h>
#include <linux/string.h>
#include <linux/sched.h>
#include "mtk_bmt.h"

struct bmt_desc bmtd = {};

/*
 * HYC V8 FC: initial NMBM attach remains read-only. Only the diagnostic
 * block or the separately verified ImmortalWrt region can be written.
 * The bootloader, OEM data and NMBM management area remain inaccessible
 * to the write callbacks. No table repair/remap or raw/OOB writes.
 */
#define HYC_V8_TEST_START 0x0e000000ULL
#define HYC_V8_TEST_SIZE  0x00020000ULL
#define HYC_V8_INSTALL_START 0x08000000ULL
#define HYC_V8_INSTALL_SIZE  0x06000000ULL
#define HYC_V8_DATA_BLOCKS 1920U

enum hyc_v8_boot_mode {
	HYC_V8_TEST,
	HYC_V8_INSTALL,
	HYC_V8_RUN,
	HYC_V8_CLEAR_TEST,
	HYC_V8_RO,
};

static enum hyc_v8_boot_mode hyc_v8_mode = HYC_V8_RO;
static bool hyc_v8_guard;
static bool hyc_v8_test_allowed;
static bool hyc_v8_install_allowed;
/* Physical block allowlist derived from the validated, immutable NMBM map. */
static DECLARE_BITMAP(hyc_v8_phys_allowed, HYC_V8_DATA_BLOCKS);
static int (*hyc_v8_original_write)(struct mtd_info *, loff_t,
				    struct mtd_oob_ops *);
static int (*hyc_v8_original_erase)(struct mtd_info *, struct erase_info *);

/* Built-in BMT (CONFIG_MTD_NAND_MTK_BMT=y); explicit per-boot mode. */
static int __init hyc_v8_mode_setup(char *val)
{
	if (!strcmp(val, "test"))
		hyc_v8_mode = HYC_V8_TEST;
	else if (!strcmp(val, "install"))
		hyc_v8_mode = HYC_V8_INSTALL;
	else if (!strcmp(val, "run"))
		hyc_v8_mode = HYC_V8_RUN;
	else if (!strcmp(val, "clear-test"))
		hyc_v8_mode = HYC_V8_CLEAR_TEST;
	else
		hyc_v8_mode = HYC_V8_RO;
	return 1;
}
__setup("hyc_v8=", hyc_v8_mode_setup);

static bool hyc_v8_in_range(u64 start, u64 len, u64 base, u64 size)
{
	return len && start >= base && start < base + size &&
	       len <= base + size - start;
}

static bool hyc_v8_range_allowed(u64 start, u64 len)
{
	return (hyc_v8_test_allowed &&
		hyc_v8_in_range(start, len, HYC_V8_TEST_START, HYC_V8_TEST_SIZE)) ||
	       (hyc_v8_install_allowed &&
		hyc_v8_in_range(start, len, HYC_V8_INSTALL_START, HYC_V8_INSTALL_SIZE));
}

/* Common constraints for both logical and physical write callbacks. */
static bool hyc_v8_data_write_allowed(loff_t to, const struct mtd_oob_ops *ops)
{
	return hyc_v8_mode != HYC_V8_CLEAR_TEST && to >= 0 && ops->datbuf &&
	       ops->len && !ops->ooblen && !ops->oobbuf && !ops->ooboffs &&
	       ops->mode != MTD_OPS_RAW && !(to & (bmtd.pg_size - 1)) &&
	       !(ops->len & (bmtd.pg_size - 1));
}

static bool hyc_v8_write_allowed(loff_t to, const struct mtd_oob_ops *ops)
{
	return hyc_v8_data_write_allowed(to, ops) &&
	       hyc_v8_range_allowed((u64)to, ops->len);
}

static bool hyc_v8_erase_allowed(const struct erase_info *instr)
{
	return hyc_v8_range_allowed(instr->addr, instr->len) &&
	       !(instr->addr & (bmtd.blk_size - 1)) &&
	       !(instr->len & (bmtd.blk_size - 1));
}

/* Lower NAND callbacks receive PHYSICAL addresses. Check the allowlist,
 * not the logical partition offsets. Never permit crossing a block here.
 */
static bool hyc_v8_phys_range_allowed(u64 start, u64 len)
{
	u64 block;

	if (!len || start >= (u64)HYC_V8_DATA_BLOCKS * bmtd.blk_size ||
	    len > bmtd.blk_size - (start & (bmtd.blk_size - 1)))
		return false;
	block = start >> bmtd.blk_shift;
	return test_bit((unsigned long)block, hyc_v8_phys_allowed);
}

static int hyc_v8_raw_write(struct mtd_info *mtd, loff_t to,
			    struct mtd_oob_ops *ops)
{
	if (!hyc_v8_guard || !hyc_v8_original_write ||
	    !hyc_v8_data_write_allowed(to, ops) ||
	    !hyc_v8_phys_range_allowed((u64)to, ops->len)) {
		ops->retlen = 0;
		ops->oobretlen = 0;
		return -EROFS;
	}
	return hyc_v8_original_write(mtd, to, ops);
}

static int hyc_v8_raw_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	if (!hyc_v8_guard || !hyc_v8_original_erase ||
	    (instr->addr & (bmtd.blk_size - 1)) ||
	    instr->len != bmtd.blk_size ||
	    !hyc_v8_phys_range_allowed(instr->addr, instr->len))
		return -EROFS;
	return hyc_v8_original_erase(mtd, instr);
}

/* -------- Nand operations wrapper -------- */
int bbt_nand_copy(u16 dest_blk, u16 src_blk, loff_t max_offset)
{
	int pages = bmtd.blk_size >> bmtd.pg_shift;
	loff_t src = (loff_t)src_blk << bmtd.blk_shift;
	loff_t dest = (loff_t)dest_blk << bmtd.blk_shift;
	loff_t offset = 0;
	uint8_t oob[64];
	int i, ret;

	for (i = 0; i < pages; i++) {
		struct mtd_oob_ops rd_ops = {
			.mode = MTD_OPS_PLACE_OOB,
			.oobbuf = oob,
			.ooblen = min_t(int, bmtd.mtd->oobsize / pages, sizeof(oob)),
			.datbuf = bmtd.data_buf,
			.len = bmtd.pg_size,
		};
		struct mtd_oob_ops wr_ops = {
			.mode = MTD_OPS_PLACE_OOB,
			.oobbuf = oob,
			.datbuf = bmtd.data_buf,
			.len = bmtd.pg_size,
		};

		if (offset >= max_offset)
			break;

		ret = bmtd._read_oob(bmtd.mtd, src + offset, &rd_ops);
		if (ret < 0 && !mtd_is_bitflip(ret))
			return ret;

		if (!rd_ops.retlen)
			break;

		ret = bmtd._write_oob(bmtd.mtd, dest + offset, &wr_ops);
		if (ret < 0)
			return ret;

		wr_ops.ooblen = rd_ops.oobretlen;
		offset += rd_ops.retlen;
	}

	return 0;
}

/* -------- Bad Blocks Management -------- */
bool mapping_block_in_range(int block, int *start, int *end)
{
	const __be32 *cur = bmtd.remap_range;
	u32 addr = block << bmtd.blk_shift;
	int i;

	if (!cur || !bmtd.remap_range_len) {
		*start = 0;
		*end = bmtd.total_blks;
		return true;
	}

	for (i = 0; i < bmtd.remap_range_len; i++, cur += 2) {
		if (addr < be32_to_cpu(cur[0]) || addr >= be32_to_cpu(cur[1]))
			continue;

		*start = be32_to_cpu(cur[0]);
		*end = be32_to_cpu(cur[1]);
		return true;
	}

	return false;
}

static bool
mtk_bmt_remap_block(u32 block, u32 mapped_block, int copy_len)
{
	int start, end;

	if (hyc_v8_guard || !(bmtd.mtd->flags & MTD_WRITEABLE))
		return false;

	if (!mapping_block_in_range(block, &start, &end))
		return false;

	return bmtd.ops->remap_block(block, mapped_block, copy_len);
}

static int
mtk_bmt_read(struct mtd_info *mtd, loff_t from,
	     struct mtd_oob_ops *ops)
{
	struct mtd_oob_ops cur_ops = *ops;
	int retry_count = 0;
	loff_t cur_from;
	int ret = 0;
	int max_bitflips = 0;

	ops->retlen = 0;
	ops->oobretlen = 0;

	while (ops->retlen < ops->len || ops->oobretlen < ops->ooblen) {
		int cur_ret;

		u32 offset = from & (bmtd.blk_size - 1);
		u32 block = from >> bmtd.blk_shift;
		int cur_block;

		cur_block = bmtd.ops->get_mapping_block(block);
		if (cur_block < 0)
			return -EIO;

		cur_from = ((loff_t)cur_block << bmtd.blk_shift) + offset;

		cur_ops.oobretlen = 0;
		cur_ops.retlen = 0;
		cur_ops.len = min_t(u32, mtd->erasesize - offset,
					 ops->len - ops->retlen);
		cur_ret = bmtd._read_oob(mtd, cur_from, &cur_ops);
		if (cur_ret < 0)
			ret = cur_ret;
		else
			max_bitflips = max_t(int, max_bitflips, cur_ret);
		if (cur_ret < 0 && !mtd_is_bitflip(cur_ret)) {
			if (mtk_bmt_remap_block(block, cur_block, mtd->erasesize) &&
				retry_count++ < 10)
				continue;

			goto out;
		}

		if (mtd->bitflip_threshold && cur_ret >= mtd->bitflip_threshold)
			mtk_bmt_remap_block(block, cur_block, mtd->erasesize);

		ops->retlen += cur_ops.retlen;
		ops->oobretlen += cur_ops.oobretlen;

		cur_ops.ooboffs = 0;
		cur_ops.datbuf += cur_ops.retlen;
		cur_ops.oobbuf += cur_ops.oobretlen;
		cur_ops.ooblen -= cur_ops.oobretlen;

		if (!cur_ops.len)
			cur_ops.len = mtd->erasesize - offset;

		from += cur_ops.len;
		retry_count = 0;
	}

out:
	if (ret < 0)
		return ret;

	return max_bitflips;
}

static int
mtk_bmt_write(struct mtd_info *mtd, loff_t to,
	      struct mtd_oob_ops *ops)
{
	struct mtd_oob_ops cur_ops = *ops;
	int retry_count = 0;
	loff_t cur_to;
	int ret;

	ops->retlen = 0;
	ops->oobretlen = 0;

	if (!(mtd->flags & MTD_WRITEABLE))
		return -EROFS;
	if (hyc_v8_guard && !hyc_v8_write_allowed(to, ops))
		return -EROFS;

	while (ops->retlen < ops->len || ops->oobretlen < ops->ooblen) {
		u32 offset = to & (bmtd.blk_size - 1);
		u32 block = to >> bmtd.blk_shift;
		int cur_block;

		cur_block = bmtd.ops->get_mapping_block(block);
		if (cur_block < 0)
			return -EIO;

		cur_to = ((loff_t)cur_block << bmtd.blk_shift) + offset;

		cur_ops.oobretlen = 0;
		cur_ops.retlen = 0;
		cur_ops.len = min_t(u32, bmtd.blk_size - offset,
					 ops->len - ops->retlen);
		ret = bmtd._write_oob(mtd, cur_to, &cur_ops);
		if (ret < 0) {
			if (mtk_bmt_remap_block(block, cur_block, offset) &&
			    retry_count++ < 10)
				continue;

			return ret;
		}

		ops->retlen += cur_ops.retlen;
		ops->oobretlen += cur_ops.oobretlen;

		cur_ops.ooboffs = 0;
		cur_ops.datbuf += cur_ops.retlen;
		cur_ops.oobbuf += cur_ops.oobretlen;
		cur_ops.ooblen -= cur_ops.oobretlen;

		if (!cur_ops.len)
			cur_ops.len = mtd->erasesize - offset;

		to += cur_ops.len;
		retry_count = 0;
	}

	return 0;
}

static int
mtk_bmt_mtd_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct erase_info mapped_instr = {
		.len = bmtd.blk_size,
	};
	int retry_count = 0;
	u64 start_addr, end_addr;
	int ret;
	u16 orig_block;
	int block;

	if (!(mtd->flags & MTD_WRITEABLE))
		return -EROFS;
	if (hyc_v8_guard && !hyc_v8_erase_allowed(instr))
		return -EROFS;

	start_addr = instr->addr & (~mtd->erasesize_mask);
	end_addr = instr->addr + instr->len;

	while (start_addr < end_addr) {
		orig_block = start_addr >> bmtd.blk_shift;
		block = bmtd.ops->get_mapping_block(orig_block);
		if (block < 0)
			return -EIO;
		mapped_instr.addr = (loff_t)block << bmtd.blk_shift;
		ret = bmtd._erase(mtd, &mapped_instr);
		if (ret) {
			if (mtk_bmt_remap_block(orig_block, block, 0) &&
			    retry_count++ < 10)
				continue;
			instr->fail_addr = start_addr;
			break;
		}
		start_addr += mtd->erasesize;
		retry_count = 0;
	}

	return ret;
}
static int
mtk_bmt_block_isbad(struct mtd_info *mtd, loff_t ofs)
{
	int retry_count = 0;
	u16 orig_block = ofs >> bmtd.blk_shift;
	u16 block;
	int ret;

retry:
	block = bmtd.ops->get_mapping_block(orig_block);
	ret = bmtd._block_isbad(mtd, (loff_t)block << bmtd.blk_shift);
	if (ret) {
		if (mtk_bmt_remap_block(orig_block, block, bmtd.blk_size) &&
		    retry_count++ < 10)
			goto retry;
	}
	return ret;
}

static int
mtk_bmt_block_markbad(struct mtd_info *mtd, loff_t ofs)
{
	u16 orig_block = ofs >> bmtd.blk_shift;
	int block;

	if (hyc_v8_guard || !(mtd->flags & MTD_WRITEABLE))
		return -EROFS;

	block = bmtd.ops->get_mapping_block(orig_block);
	if (block < 0)
		return -EIO;

	mtk_bmt_remap_block(orig_block, block, bmtd.blk_size);

	return bmtd._block_markbad(mtd, (loff_t)block << bmtd.blk_shift);
}

/* Diagnostic MTDs must not expose writable lower callbacks to NMBM. */
static int mtk_bmt_ro_write_oob(struct mtd_info *mtd, loff_t to,
			       struct mtd_oob_ops *ops)
{
	ops->retlen = 0;
	ops->oobretlen = 0;
	return -EROFS;
}

static int mtk_bmt_ro_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	return -EROFS;
}

static int mtk_bmt_ro_markbad(struct mtd_info *mtd, loff_t ofs)
{
	return -EROFS;
}

static void
mtk_bmt_replace_ops(struct mtd_info *mtd)
{
	bmtd._read_oob = mtd->_read_oob;
	bmtd._write_oob = mtd->_write_oob;
	bmtd._erase = mtd->_erase;
	bmtd._block_isbad = mtd->_block_isbad;
	bmtd._block_markbad = mtd->_block_markbad;

	if (!(mtd->flags & MTD_WRITEABLE)) {
		if (of_property_read_bool(mtd_get_of_node(mtd),
					  "viettel,hyc-v8-write-test")) {
			hyc_v8_original_write = bmtd._write_oob;
			hyc_v8_original_erase = bmtd._erase;
		}
		bmtd._write_oob = mtk_bmt_ro_write_oob;
		bmtd._erase = mtk_bmt_ro_erase;
		bmtd._block_markbad = mtk_bmt_ro_markbad;
	}

	mtd->_read_oob = mtk_bmt_read;
	mtd->_write_oob = mtk_bmt_write;
	mtd->_erase = mtk_bmt_mtd_erase;
	mtd->_block_isbad = mtk_bmt_block_isbad;
	mtd->_block_markbad = mtk_bmt_block_markbad;
}

/* Validate the selected logical blocks against the live NMBM mapping.
 * Only good, uniquely mapped physical blocks below the management region
 * may be programmed. Check aliases from EVERY other logical block too.
 */
static bool hyc_v8_validate_range(struct mtd_info *mtd, u64 base, u64 size)
{
	DECLARE_BITMAP(selected, HYC_V8_DATA_BLOCKS);
	u32 first = base >> bmtd.blk_shift;
	u32 last = (base + size) >> bmtd.blk_shift;
	u32 i, shifted = 0;
	int mapped, bad;

	bitmap_zero(selected, HYC_V8_DATA_BLOCKS);
	if (first >= last || last > HYC_V8_DATA_BLOCKS ||
	    (base & (bmtd.blk_size - 1)) || (size & (bmtd.blk_size - 1)))
		return false;

	for (i = first; i < last; i++) {
		mapped = bmtd.ops->get_mapping_block(i);
		if (mapped < 0 || mapped >= HYC_V8_DATA_BLOCKS ||
		    test_and_set_bit(mapped, selected)) {
			pr_warn("[HYC-V8-FC] map rejected: logical=%u physical=%d (invalid or duplicate)\n",
				i, mapped);
			return false;
		}
		bad = bmtd._block_isbad(mtd, (loff_t)mapped << bmtd.blk_shift);
		if (bad) {
			pr_warn("[HYC-V8-FC] map rejected: logical=%u physical=%d isbad=%d\n",
				i, mapped, bad);
			return false;
		}
		if (mapped != i)
			shifted++;
		cond_resched();
	}
	for (i = 0; i < HYC_V8_DATA_BLOCKS; i++) {
		if (i >= first && i < last)
			continue;
		mapped = bmtd.ops->get_mapping_block(i);
		if (mapped >= 0 && mapped < HYC_V8_DATA_BLOCKS &&
		    test_bit(mapped, selected)) {
			pr_warn("[HYC-V8-FC] map rejected: outside logical=%u aliases physical=%d\n",
				i, mapped);
			return false;
		}
	}
	if (bitmap_intersects(hyc_v8_phys_allowed, selected, HYC_V8_DATA_BLOCKS)) {
		pr_warn("[HYC-V8-FC] map rejected: target regions overlap\n");
		return false;
	}
	bitmap_or(hyc_v8_phys_allowed, hyc_v8_phys_allowed, selected,
		  HYC_V8_DATA_BLOCKS);
	pr_info("[HYC-V8-FC] map validated: logical=%u..%u blocks=%u shifted=%u; physical allowlist unique\n",
		first, last - 1, last - first, shifted);
	return true;
}

/* Translate a logical address using the same immutable, approved map. */
static loff_t hyc_v8_phys_addr(u64 off)
{
	int mapped;

	if (off >= (u64)HYC_V8_DATA_BLOCKS * bmtd.blk_size)
		return -EINVAL;
	mapped = bmtd.ops->get_mapping_block(off >> bmtd.blk_shift);
	if (mapped < 0 || mapped >= HYC_V8_DATA_BLOCKS ||
	    !test_bit(mapped, hyc_v8_phys_allowed))
		return -EINVAL;
	return ((loff_t)mapped << bmtd.blk_shift) +
	       (off & (bmtd.blk_size - 1));
}

/* Raw data AND spare area must be erased. A short/error read fails closed. */
static bool hyc_v8_blank_range(struct mtd_info *mtd, u64 base, u64 size)
{
	u64 off;
	int ret;

	for (off = 0; off < size; off += bmtd.pg_size) {
		struct mtd_oob_ops ops = {
			.mode = MTD_OPS_RAW,
			.datbuf = bmtd.data_buf,
			.len = bmtd.pg_size,
			.oobbuf = bmtd.data_buf + bmtd.pg_size,
			.ooblen = mtd->oobsize,
		};

		loff_t phys = hyc_v8_phys_addr(base + off);

		if (phys < 0)
			return false;
		ret = bmtd._read_oob(mtd, phys, &ops);
		if (ret < 0 || ops.retlen != bmtd.pg_size ||
		    ops.oobretlen != mtd->oobsize ||
		    memchr_inv(bmtd.data_buf, 0xff, bmtd.pg_size + mtd->oobsize)) {
			pr_warn("[HYC-V8-FC] blank check rejected: logical=0x%llx physical=0x%llx ret=%d data=%zu oob=%zu\n",
				(unsigned long long)(base + off),
				(unsigned long long)phys, ret, ops.retlen, ops.oobretlen);
			return false;
		}
		cond_resched();
	}
	return true;
}

/* Require two valid UBI EC headers, allowing the first PEB to be erased. */
static bool hyc_v8_existing_ubi(struct mtd_info *mtd)
{
	u64 addr;
	unsigned int found = 0;
	int ret;
	u32 expected;
	u8 *buf = bmtd.data_buf;

	for (addr = HYC_V8_INSTALL_START;
	     addr < HYC_V8_INSTALL_START + HYC_V8_INSTALL_SIZE;
	     addr += bmtd.blk_size) {
		struct mtd_oob_ops ops = {
			.mode = MTD_OPS_PLACE_OOB,
			.datbuf = buf,
			.len = bmtd.pg_size,
		};

		loff_t phys = hyc_v8_phys_addr(addr);

		if (phys < 0)
			return false;
		ret = bmtd._read_oob(mtd, phys, &ops);
		if (ret < 0 || ops.retlen != bmtd.pg_size ||
		    memcmp(buf, "UBI#", 4) || buf[4] != 1 ||
		    memcmp(buf + 16, "\x00\x00\x08\x00", 4) ||
		    memcmp(buf + 20, "\x00\x00\x10\x00", 4))
			continue;
		expected = ((u32)buf[60] << 24) | ((u32)buf[61] << 16) |
			   ((u32)buf[62] << 8) | buf[63];
		if (crc32_le(~0U, buf, 60) == expected && ++found == 2)
			return true;
		cond_resched();
	}
	return false;
}

/*
 * Recovery DT may enable only test/install. Runtime DT may enable run only.
 * A failed test/blank/mapping check leaves the entire MTD master read-only.
 * Neither this function nor probe erases or programs anything.
 */
static void hyc_v8_enable_test(struct mtd_info *mtd)
{
	bool runtime = of_property_read_bool(mtd_get_of_node(mtd),
					     "viettel,hyc-v8-runtime");

	bitmap_zero(hyc_v8_phys_allowed, HYC_V8_DATA_BLOCKS);
	pr_info("[HYC-V8-FC] mapped guard v8.1; mode=%d runtime=%d\n",
		hyc_v8_mode, runtime);
	if ((mtd->flags & MTD_WRITEABLE) ||
	    bmtd.ops != &mtk_bmt_nmbm_ops ||
	    mtd->size != 0x0f000000ULL ||
	    bmtd.blk_size != HYC_V8_TEST_SIZE || bmtd.pg_size != 2048 ||
	    mtd->oobsize != 128 ||
	    !hyc_v8_original_write || !hyc_v8_original_erase ||
	    !bmtd._read_oob || !bmtd._block_isbad || !bmtd.ops->get_mapping_block ||
	    mtd->_write || mtd->_panic_write) {
		pr_warn("[HYC-V8-FC] guard rejected geometry or callbacks\n");
		goto refuse;
	}

	if (runtime) {
		if (hyc_v8_mode != HYC_V8_RUN ||
		    !hyc_v8_validate_range(mtd, HYC_V8_INSTALL_START,
					    HYC_V8_INSTALL_SIZE) ||
		    !hyc_v8_existing_ubi(mtd))
			goto refuse;
		hyc_v8_install_allowed = true;
	} else {
		if ((hyc_v8_mode != HYC_V8_TEST && hyc_v8_mode != HYC_V8_INSTALL &&
		     hyc_v8_mode != HYC_V8_CLEAR_TEST) ||
		    !hyc_v8_validate_range(mtd, HYC_V8_TEST_START, HYC_V8_TEST_SIZE))
			goto refuse;
		if (hyc_v8_mode != HYC_V8_CLEAR_TEST &&
		    !hyc_v8_blank_range(mtd, HYC_V8_TEST_START, HYC_V8_TEST_SIZE))
			goto refuse;
		if (hyc_v8_mode == HYC_V8_INSTALL) {
			pr_info("[HYC-V8-FC] checking entire 96 MiB install region; no writes\n");
			if (!hyc_v8_validate_range(mtd, HYC_V8_INSTALL_START,
						    HYC_V8_INSTALL_SIZE) ||
			    !hyc_v8_blank_range(mtd, HYC_V8_INSTALL_START,
						 HYC_V8_INSTALL_SIZE))
				goto refuse;
			hyc_v8_install_allowed = true;
		}
		hyc_v8_test_allowed = true;
	}

	hyc_v8_guard = true;
	bmtd._write_oob = hyc_v8_raw_write;
	bmtd._erase = hyc_v8_raw_erase;
	/* _block_markbad remains read-only. NMBM tables stay protected. */
	mtd->flags |= MTD_WRITEABLE;
	pr_info("[HYC-V8-FC] mode=%s, scratch=%s, immortal-ubi=%s; no repair/remap\n",
		hyc_v8_mode == HYC_V8_RUN ? "run" :
		hyc_v8_mode == HYC_V8_INSTALL ? "install" :
		hyc_v8_mode == HYC_V8_CLEAR_TEST ? "clear-test" : "test",
		hyc_v8_test_allowed ? "rw" : "ro",
		hyc_v8_install_allowed ? "rw" : "ro");
	return;

refuse:
	bitmap_zero(hyc_v8_phys_allowed, HYC_V8_DATA_BLOCKS);
	hyc_v8_test_allowed = false;
	hyc_v8_install_allowed = false;
	pr_warn("[HYC-V8-FC] permissions refused; all MTD read-only\n");
}

static int mtk_bmt_debug_repair(void *data, u64 val)
{
	int block = val >> bmtd.blk_shift;
	int prev_block, new_block;

	prev_block = bmtd.ops->get_mapping_block(block);
	if (prev_block < 0)
		return -EIO;

	bmtd.ops->unmap_block(block);
	new_block = bmtd.ops->get_mapping_block(block);
	if (new_block < 0)
		return -EIO;

	if (prev_block == new_block)
		return 0;

	bbt_nand_erase(new_block);
	bbt_nand_copy(new_block, prev_block, bmtd.blk_size);

	return 0;
}

static int mtk_bmt_debug_mark_good(void *data, u64 val)
{
	bmtd.ops->unmap_block(val >> bmtd.blk_shift);

	return 0;
}

static int mtk_bmt_debug_mark_bad(void *data, u64 val)
{
	u32 block = val >> bmtd.blk_shift;
	int cur_block;

	cur_block = bmtd.ops->get_mapping_block(block);
	if (cur_block < 0)
		return -EIO;

	mtk_bmt_remap_block(block, cur_block, bmtd.blk_size);

	return 0;
}

static int mtk_bmt_debug(void *data, u64 val)
{
	return bmtd.ops->debug(data, val);
}


DEFINE_DEBUGFS_ATTRIBUTE(fops_repair, NULL, mtk_bmt_debug_repair, "%llu\n");
DEFINE_DEBUGFS_ATTRIBUTE(fops_mark_good, NULL, mtk_bmt_debug_mark_good, "%llu\n");
DEFINE_DEBUGFS_ATTRIBUTE(fops_mark_bad, NULL, mtk_bmt_debug_mark_bad, "%llu\n");
DEFINE_DEBUGFS_ATTRIBUTE(fops_debug, NULL, mtk_bmt_debug, "%llu\n");

static void
mtk_bmt_add_debugfs(void)
{
	struct dentry *dir;

	dir = bmtd.debugfs_dir = debugfs_create_dir("mtk-bmt", NULL);
	if (!dir)
		return;

	debugfs_create_file_unsafe("repair", S_IWUSR, dir, NULL, &fops_repair);
	debugfs_create_file_unsafe("mark_good", S_IWUSR, dir, NULL, &fops_mark_good);
	debugfs_create_file_unsafe("mark_bad", S_IWUSR, dir, NULL, &fops_mark_bad);
	debugfs_create_file_unsafe("debug", S_IWUSR, dir, NULL, &fops_debug);
}

void mtk_bmt_detach(struct mtd_info *mtd)
{
	if (bmtd.mtd != mtd)
		return;

	debugfs_remove_recursive(bmtd.debugfs_dir);
	bmtd.debugfs_dir = NULL;

	kfree(bmtd.bbt_buf);
	kfree(bmtd.data_buf);

	mtd->_read_oob = bmtd._read_oob;
	mtd->_write_oob = bmtd._write_oob;
	mtd->_erase = bmtd._erase;
	mtd->_block_isbad = bmtd._block_isbad;
	mtd->_block_markbad = bmtd._block_markbad;
	mtd->size = bmtd.total_blks << bmtd.blk_shift;

	if (hyc_v8_original_write || hyc_v8_original_erase) {
		mtd->flags &= ~MTD_WRITEABLE;
		mtd->_write_oob = hyc_v8_original_write;
		mtd->_erase = hyc_v8_original_erase;
	}
	hyc_v8_guard = false;
	bitmap_zero(hyc_v8_phys_allowed, HYC_V8_DATA_BLOCKS);
	hyc_v8_test_allowed = false;
	hyc_v8_install_allowed = false;
	hyc_v8_original_write = NULL;
	hyc_v8_original_erase = NULL;

	memset(&bmtd, 0, sizeof(bmtd));
}


int mtk_bmt_attach(struct mtd_info *mtd)
{
	struct device_node *np;
	int ret = 0;
	u32 overridden_oobsize = 0;

	if (bmtd.mtd)
		return -ENOSPC;

	np = mtd_get_of_node(mtd);
	if (!np)
		return 0;

	if (of_property_read_bool(np, "mediatek,bmt-v2"))
		bmtd.ops = &mtk_bmt_v2_ops;
	else if (of_property_read_bool(np, "mediatek,nmbm"))
		bmtd.ops = &mtk_bmt_nmbm_ops;
	else if (of_property_read_bool(np, "mediatek,bbt"))
		bmtd.ops = &mtk_bmt_bbt_ops;
	else
		return 0;

	bmtd.remap_range = of_get_property(np, "mediatek,bmt-remap-range",
					   &bmtd.remap_range_len);
	bmtd.remap_range_len /= 8;

	bmtd.mtd = mtd;
	mtk_bmt_replace_ops(mtd);

	if (!of_property_read_u32(np, "mediatek,bmt-mtd-overridden-oobsize",
				  &overridden_oobsize))
		if (overridden_oobsize < bmtd.mtd->oobsize) {
			bmtd.mtd->oobsize = overridden_oobsize;
			pr_info("NMBM: mtd OOB size has been overridden to %luB\n",
				(long unsigned int)bmtd.mtd->oobsize);
		}

	bmtd.blk_size = mtd->erasesize;
	bmtd.blk_shift = ffs(bmtd.blk_size) - 1;
	bmtd.pg_size = mtd->writesize;
	bmtd.pg_shift = ffs(bmtd.pg_size) - 1;
	bmtd.total_blks = mtd->size >> bmtd.blk_shift;

	bmtd.data_buf = kzalloc(bmtd.pg_size + bmtd.mtd->oobsize, GFP_KERNEL);
	if (!bmtd.data_buf) {
		pr_info("nand: FATAL ERR: allocate buffer failed!\n");
		ret = -1;
		goto error;
	}

	memset(bmtd.data_buf, 0xff, bmtd.pg_size + bmtd.mtd->oobsize);

	ret = bmtd.ops->init(np);
	if (ret)
		goto error;

	if (of_property_read_bool(np, "viettel,hyc-v8-write-test") &&
	    of_property_read_bool(np, "viettel,hyc-ram-test"))
		hyc_v8_enable_test(mtd);
	else if (mtd->flags & MTD_WRITEABLE)
		mtk_bmt_add_debugfs();
	return 0;

error:
	mtk_bmt_detach(mtd);
	return ret;
}


MODULE_LICENSE("GPL");
MODULE_AUTHOR("Xiangsheng Hou <xiangsheng.hou@mediatek.com>, Felix Fietkau <nbd@nbd.name>");
MODULE_DESCRIPTION("Bad Block mapping management v2 for MediaTek NAND Flash Driver");

