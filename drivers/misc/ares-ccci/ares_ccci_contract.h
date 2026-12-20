/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ARES_CCCI_CONTRACT_H
#define ARES_CCCI_CONTRACT_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#endif

#define ARES_MDPM_OFFSET ((86 + 20) * sizeof(u32))
#define ARES_MDPM_WORDS 20
#define ARES_MDPM_BYTES (ARES_MDPM_WORDS * sizeof(u32))

static inline u32 ares_lk_le32(const unsigned char *p)
{
	return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static inline int ares_lk_find(const unsigned char *data, size_t size,
	unsigned int count, unsigned int version, const char *name,
	u32 *payload, u32 *length)
{
	u32 off = 0, start, len, next, found_start = 0, found_len = 0;
	unsigned int i, name_bytes = version == 1 ? 16 : 64;
	bool found = false;
	size_t header = name_bytes + 12;

	if (!data || !name || !payload || !length || version < 1 || version > 3 ||
	    !size || size > 65536 || !count || count > size / header)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (off > size || header > size - off ||
		    !memchr(data + off, 0, name_bytes))
			return -EBADMSG;
		start = ares_lk_le32(data + off + name_bytes);
		len = ares_lk_le32(data + off + name_bytes + 4);
		next = ares_lk_le32(data + off + name_bytes + 8);
		if (start > size || len > size - start ||
		    (i + 1 < count ? !next : (next != 0 && next != size)))
			return -EBADMSG;
		if (!strcmp((const char *)data + off, name)) {
			if (found)
				return -EBADMSG;
			found = true;
			found_start = start;
			found_len = len;
		}
		off = next;
	}
	if (!found)
		return -ENOENT;
	*payload = found_start;
	*length = found_len;
	return 0;
}

static inline bool ares_range_contains(u64 base, u64 size, u64 start, u64 len)
{
	return size && len && base <= ~(u64)0 - (size - 1) &&
		start >= base && start - base < size && len <= size - (start - base);
}

static inline int ares_mdpm_build(u32 *out, size_t bytes, size_t region_bytes)
{
	static const unsigned char section[8][12] = {
		{31, 29, 27, 25, 23, 21, 19, 17, 15, 13, 9, 0},
		{20, 19, 18, 17, 16, 14, 12, 11, 8, 4, 1, 0},
		{20, 19, 18, 17, 16, 14, 12, 11, 8, 4, 1, 0},
		{20, 19, 18, 17, 16, 14, 12, 11, 8, 4, 1, 0},
		{20, 19, 18, 17, 16, 14, 12, 11, 8, 4, 1, 0},
		{24, 23, 22, 21, 19, 18, 16, 14, 11, 7, 3, 0},
		{20, 19, 18, 17, 15, 13, 12, 11, 9, 6, 4, 0},
		{20, 19, 18, 17, 15, 13, 12, 11, 9, 6, 4, 0},
	};
	static const unsigned char slot[8][2] = {
		{0, 11}, {1, 12}, {15, 19}, {2, 13},
		{2, 13}, {16, 18}, {3, 4}, {5, 6},
	};
	unsigned int i, j;

	if (!out)
		return -EINVAL;
	if (bytes < ARES_MDPM_BYTES ||
	    region_bytes < ARES_MDPM_OFFSET + ARES_MDPM_BYTES)
		return -ENOSPC;
	memset(out, 0, ARES_MDPM_BYTES);
	for (i = 0; i < 8; i++)
		for (j = 0; j < 12; j++)
			out[slot[i][j / 6]] |= (u32)section[i][j] << ((j % 6) * 5);
	out[14] = 0x1001;
	return 0;
}

#endif
