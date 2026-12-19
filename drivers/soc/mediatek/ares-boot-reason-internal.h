/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ARES_BOOT_REASON_INTERNAL_H
#define ARES_BOOT_REASON_INTERNAL_H

#define ARES_REASON_SIZE 0x800U
#define ARES_REASON_WORDS (ARES_REASON_SIZE / 4U)
#define ARES_REASON_HEADER_WORDS 16U
#define ARES_REASON_LINUX_INDEX 11U
#define ARES_REASON_SIG 0x43474244U
#define ARES_REASON_PANIC 0xaeedead2U
#define ARES_REASON_PANIC_STEP 33U

/* Small access boundary shared with the host SRAM lifecycle tests. */
struct ares_reason_io {
	void *context;
	unsigned int (*read)(void *context, unsigned int offset);
	void (*write)(void *context, unsigned int offset, unsigned int value);
};

static inline int ares_reason_header_valid(const unsigned int *h)
{
	unsigned int pl_span, lk_span, i;

	if (h[0] != ARES_REASON_SIG || h[10] != ARES_REASON_SIZE)
		return 0;
	for (i = 1; i <= 6; i++)
		if (h[i] > ARES_REASON_SIZE)
			return 0;
	if (!h[3] || !h[6] || h[1] < 64U || h[4] < 64U)
		return 0;
	pl_span = (h[3] + 63U) & ~63U;
	lk_span = (h[6] + 63U) & ~63U;
	if (h[1] + pl_span != h[2] || h[4] + lk_span != h[5] ||
	    h[2] + pl_span > h[4] || h[5] + lk_span != h[11])
		return 0;
	if ((h[11] & 3U) || h[11] < 64U ||
	    h[11] > ARES_REASON_SIZE - 8U || h[12] < h[11] + 8U ||
	    h[12] > ARES_REASON_SIZE || h[15] != ARES_REASON_SIZE - h[12] ||
	    h[13] > h[15] || h[14] > h[15])
		return 0;
	return 1;
}

static inline void ares_reason_snapshot(const struct ares_reason_io *io,
					unsigned int *previous)
{
	unsigned int i;

	for (i = 0; i < ARES_REASON_WORDS; i++)
		previous[i] = io->read(io->context, i * 4U);
}

static inline int ares_reason_start(const struct ares_reason_io *io,
				    const unsigned int *previous)
{
	unsigned int i;

	if (!ares_reason_header_valid(previous))
		return 0;
	/* Refuse a moving header rather than clearing an unrelated layout. */
	for (i = 0; i < ARES_REASON_HEADER_WORDS; i++)
		if (io->read(io->context, i * 4U) != previous[i])
			return 0;
	/* Match vendor new-boot initialization, preserving PL/LK records. */
	io->write(io->context, 13U * 4U, 0);
	io->write(io->context, 14U * 4U, 0);
	for (i = previous[ARES_REASON_LINUX_INDEX]; i < ARES_REASON_SIZE; i += 4U)
		io->write(io->context, i, 0);
	return 1;
}

static inline int ares_reason_clear_verified(const struct ares_reason_io *io,
					     unsigned int linux_offset)
{
	unsigned int offset;

	if (io->read(io->context, 13U * 4U) || io->read(io->context, 14U * 4U))
		return 0;
	for (offset = linux_offset; offset < ARES_REASON_SIZE; offset += 4U)
		if (io->read(io->context, offset))
			return 0;
	return 1;
}

static inline void ares_reason_panic(const struct ares_reason_io *io,
				     unsigned int linux_offset)
{
	/* Preserve an already recorded exception; do not misclassify its cause. */
	if (io->read(io->context, linux_offset + 4U))
		return;
	io->write(io->context, linux_offset + 4U, ARES_REASON_PANIC);
	if (!io->read(io->context, linux_offset))
		io->write(io->context, linux_offset, ARES_REASON_PANIC_STEP);
}
#endif
