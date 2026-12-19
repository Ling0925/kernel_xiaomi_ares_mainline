/* SPDX-License-Identifier: GPL-2.0-only */
/* The retained top layer accepts one full-screen linear DMA32 image. */
static int ares_dma_layout(u64 base, u64 size, u32 offset, u32 width,
			   u32 height, u32 stride, u32 *address, u32 *pitch)
{
	u64 extent, start;

	if (width != 1080 || height != 2400 || stride < 1080 * 4 ||
	    stride > 0xffff || (stride & 63) || (offset & 63))
		return -EINVAL;
	extent = (u64)(height - 1) * stride + width * 4;
	if (offset > size || extent > size - offset || base > 0xffffffffULL)
		return -EINVAL;
	start = base + offset;
	if ((start & 63) || start > 0xffffffffULL ||
	    extent - 1 > 0xffffffffULL - start)
		return -EINVAL;
	*address = start;
	*pitch = stride;
	return 0;
}
