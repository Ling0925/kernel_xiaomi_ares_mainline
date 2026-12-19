/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_ARES_BREADCRUMB_H
#define __ASM_ARES_BREADCRUMB_H

/*
 * Temporary Ares r16 UFS legacy-doorbell diagnostic. These records use independently
 * verified-erased 16-byte ranges in the downstream persistent-RAM dump
 * slot. The UFS node is deliberately supplied without Linux clock and supply
 * properties: this diagnostic relies on bootloader-retained UFS power/clocks
 * and clk_ignore_unused, and makes no production or bootability claim.
 *
 * The mapped physical page is 0x480dd000; it corresponds to raw pstore page
 * 0x4d000, with the first record at raw offset 0x4d040.
 */
#ifdef __ASSEMBLY__
#define ARES_BC_PAGE_PA	0x480dd000
#define ARES_BC_RAW_PAGE_OFF	0x4d000
#define ARES_BC_DATA_OFF	0x40
#define ARES_BC_STRIDE	0x40
#define ARES_BC_MAGIC	0x53455241
#else
#define ARES_BC_PAGE_PA	0x480dd000ULL
#define ARES_BC_RAW_PAGE_OFF	0x4d000U
#define ARES_BC_DATA_OFF	0x40U
#define ARES_BC_STRIDE	0x40U
#define ARES_BC_MAGIC	0x53455241U
#endif

#define ARES_BC_HISTORICAL_SLOT_COUNT	63
#define ARES_BC_CANDIDATE_SLOT_FIRST	0
#define ARES_BC_CANDIDATE_SLOT_LAST	62

#define ARES_BC_STAGE_UFS_MTK_CAPS_DISABLE_MCQ	0xd00
#define ARES_BC_STAGE_UFS_MTK_QUIRK_BROKEN_LSDBS	0xd10
#define ARES_BC_STAGE_UFS_LEGACY_ADD_SCSI_ENTRY	0xd20
#define ARES_BC_STAGE_UFS_LEGACY_MCQ_SETUP_COMPLETE	0xd30
#define ARES_BC_STAGE_UFS_LEGACY_CAPABILITY_PASSED	0xd40
#define ARES_BC_STAGE_UFS_LEGACY_SCSI_HOST_ADDED	0xd50
#define ARES_BC_STAGE_UFS_LEGACY_TAG_SET_ALLOCATED	0xd60
#define ARES_BC_STAGE_UFS_LEGACY_QUEUE_ALLOCATED	0xd70
#define ARES_BC_STAGE_UFS_LEGACY_TMF_RQS_ALLOCATED	0xd80
#define ARES_BC_STAGE_UFS_LEGACY_ASYNC_SCHEDULE_PRE	0xd90
#define ARES_BC_STAGE_UFS_LEGACY_PROBE_HBA_SUCCESS	0xda0
#define ARES_BC_STAGE_UFS_LEGACY_ADD_LUS_SUCCESS	0xdb0

#ifndef __ASSEMBLY__
#include <asm/ares_breadcrumb_stage_slots.h>

void ares_breadcrumb_write_late(unsigned int slot, u32 stage);

static __always_inline bool
ares_breadcrumb_slot_stage_allowed(unsigned int slot, u32 stage)
{
	switch (slot) {
#define ARES_BC_SLOT_CASE(stage_value, slot_value) \
	case slot_value: \
		return stage == stage_value;
		ARES_BC_CANONICAL_STAGE_SLOT_MAP(ARES_BC_SLOT_CASE)
#undef ARES_BC_SLOT_CASE
	default:
		return false;
	}
}

static __always_inline bool
ares_breadcrumb_slot_for_stage(u32 stage, unsigned int *slot)
{
	switch (stage) {
#define ARES_BC_STAGE_CASE(stage_value, slot_value) \
	case stage_value: \
		*slot = slot_value; \
		return true;
		ARES_BC_CANONICAL_STAGE_SLOT_MAP(ARES_BC_STAGE_CASE)
#undef ARES_BC_STAGE_CASE
	default:
		return false;
	}
}

static __always_inline void ares_breadcrumb_write_late_stage(u32 stage)
{
	unsigned int slot;

	if (ares_breadcrumb_slot_for_stage(stage, &slot))
		ares_breadcrumb_write_late(slot, stage);
}
#endif

#endif /* __ASM_ARES_BREADCRUMB_H */
