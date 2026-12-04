/**
 * Copyright (C) 2025 Niklas Haas
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#ifndef SWSCALE_OPS_INTERNAL_H
#define SWSCALE_OPS_INTERNAL_H

#include "libavutil/mem_internal.h"

#include "ops.h"
#include "ops_dispatch.h"

#define Q(N) ((AVRational64) { N, 1 })

static inline void ff_sws_pack_decode(const uint8_t pattern[4],
                                      uint64_t mask[4], int shift[4])
{
    int size = 0;
    for (int i = 0; i < 4; i++)
        size += pattern[i];
    for (int i = 0; i < 4; i++) {
        const int bits = pattern[i];
        mask[i] = (UINT64_C(1) << bits) - 1;
        shift[i] = (i ? shift[i - 1] : size) - bits;
    }
}

/**
 * Split an op list into two at the given index. The split will be mediated
 * by a set of planar read/write operations, plus a swizzle (if necessary)
 * to re-order only used components. If a split is performed, both output
 * lists will be optimized before returning.
 *
 * @param ops1 The first part of the split op list. Will be modified in-place.
 * @param ops2 The second part of the split op list will be returned here, or
 *             NULL if no split was necessary.
 * @param index The index of the operation to split before. The operation
 *              itself will be absent from `ops1` and instead moved to the
 *              start of `ops2`.
 *
 * Returnse 0 or a negative error code.
 */
int ff_sws_op_list_split_at(SwsOpList *ops1, SwsOpList **ops2, int index);

/**
 * Reduce an op list into a reduced subset that operates only on a given
 * subset of planes. No effect if the output is not planar, or if the plane
 * mask is empty or equal to all planes.
 *
 * @param ops1 Updated in-place to contain only the selected planes.
 * @param ops2 The removed remainder is returned here, or NULL if no-op.
 * @param planes A mask of the plane indices to keep.
 *
 * Returns 0 or a negative error code.
 */
int ff_sws_op_list_split_planes(SwsOpList *ops1, SwsOpList **ops2, SwsCompMask planes);

/**
 * Merge rows into one if total padding does not exceed this number of bytes.
 * Chosen to align with the typical L1 cache size of modern CPUs, as this
 * avoids the risk of the implementation loading one extra unnecessary cache
 * line.
 */
#define SWS_MAX_PADDING 64

/**
 * Merge the `*lines` rows of `*bytes` bytes each, starting at `*out` (and
 * `*in`, if not NULL), into a single run of bytes, if the padding between
 * rows is small enough. Negative strides are handled by moving the pointers
 * to the last row. The padding bytes between rows are processed as well.
 *
 * @param elem_size Size in bytes of the elements processed. Rows are only
 *                  merged if the stride is a multiple of it.
 */
static inline void ff_sws_merge_rows(uint8_t **out, const uint8_t **in,
                                     ptrdiff_t out_stride, ptrdiff_t in_stride,
                                     size_t *bytes, int *lines, int elem_size)
{
    const size_t abs_stride = FFABS(out_stride);
    if ((in && out_stride != in_stride) ||
        abs_stride > *bytes + SWS_MAX_PADDING ||
        abs_stride % elem_size)
        return;

    if (out_stride < 0) {
        const ptrdiff_t offset = (*lines - 1) * out_stride;
        *out += offset;
        if (in)
            *in += offset;
    }
    *bytes += (*lines - 1) * abs_stride;
    *lines = 1;
}

#endif /* SWSCALE_OPS_INTERNAL_H */
