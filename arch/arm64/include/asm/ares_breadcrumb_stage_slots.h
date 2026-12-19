/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_ARES_BREADCRUMB_STAGE_SLOTS_H
#define __ASM_ARES_BREADCRUMB_STAGE_SLOTS_H

/*
 * Canonical r16 UFS legacy-doorbell diagnostic map. Keep this X-macro as the
 * only stage-to-physical-slot representation; consumers expand it for their
 * own type or audit format instead of carrying a second slot list.
 *
 * The twelve windows are independently erased in the authoritative r15 POST
 * baseline. All r13/r14/r15 marker and r12 lease records remain historical.
 */
#define ARES_BC_CANONICAL_STAGE_SLOT_MAP(_) \
	_(0xd00, 24) \
	_(0xd10, 25) \
	_(0xd20, 26) \
	_(0xd30, 27) \
	_(0xd40, 28) \
	_(0xd50, 29) \
	_(0xd60, 30) \
	_(0xd70, 31) \
	_(0xd80, 32) \
	_(0xd90, 33) \
	_(0xda0, 34) \
	_(0xdb0, 35)

#define ARES_BC_CANONICAL_STAGE_SLOT_COUNT 12

#endif /* __ASM_ARES_BREADCRUMB_STAGE_SLOTS_H */
