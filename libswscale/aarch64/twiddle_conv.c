/*
 * Copyright (C) 2026 Ramiro Polla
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

/**
 * NOTE: This file is #include'd directly by both the twiddle backend and
 *       the sws_uops_aarch64 tool, after twiddle_plan.c. It maps the
 *       generic plans of twiddle_plan.c to the aarch64 kernels.
 */

#include <string.h>

#include "libavutil/macros.h"

#include "twiddle_impl.h"

/**
 * Lane mode for SWS_UOP_RW_SHUFFLE: if the read and write sizes are equal
 * and the shuffle mask (including the clear values) repeats every `period`
 * bytes, with `period` dividing both 16 and the read size, then each
 * 16-byte vector register can be shuffled independently with the same
 * single-register tbl. This is the case for byte swapping of formats with
 * pixel sizes that do not divide 16 (e.g. rgb48be <-> rgb48le).
 *
 * Returns the number of bytes per iteration (a multiple of both 16 and the
 * read size), or 0 if the lane mode does not apply.
 */
static int shuffle_lane_bytes(const SwsUOp *uop, int *period)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;
    const int8_t *mask = uop->data.shuffle.mask;
    const uint8_t *clear = uop->data.shuffle.clear;
    const int size = par->read_size;
    if (par->read_size != par->write_size || size >= 16)
        return 0; /* only for R == W, and R == 16 already is a single lane */

    int p;
    for (p = 1; p < 16; p <<= 1) {
        if (size % p)
            continue;
        bool ok = true;
        for (int i = 0; i < size && ok; i++) {
            const int m  = mask[i];
            const int m0 = mask[i % p];
            if ((m < 0) != (m0 < 0))
                ok = false;
            else if (m < 0 && clear[i] != clear[i % p])
                ok = false;
            else if (m >= 0 && (m0 >= p || m != m0 + i - i % p))
                ok = false;
        }
        if (ok)
            break;
    }
    if (p == 16)
        return 0;

    /**
     * Least common multiple of 16 and the read size, repeated up to
     * SHUFFLE_MAX_BYTES, as in the other shuffle functions.
     */
    const int max_bytes = SHUFFLE_MAX_BYTES;
    int lcm = 16;
    while (lcm % size)
        lcm += 16;
    if (lcm > max_bytes)
        return 0;
    if (period)
        *period = p;
    return max_bytes / lcm * lcm;
}

/**
 * Clear value of the cleared elements of a structured load/store shuffle
 * (see shuffle_ldst()), as an element of `size` bytes, or -1 if there are
 * no cleared elements. Returns -2 if the cleared elements do not all have
 * the same value.
 */
static int64_t shuffle_ldst_clear(const SwsShuffleMask *data, int out_size, int size)
{
    int64_t value = -1;
    for (int pos = 0; pos < data->pixels * out_size; pos += size) {
        if (data->mask[pos] >= 0)
            continue;
        uint32_t v = 0;
        for (int i = 0; i < size; i++)
            v |= (uint32_t) data->clear[pos + i] << (8 * i);
        if (value >= 0 && value != v)
            return -2;
        value = v;
    }
    return value;
}

/**
 * Structured load/store variant for SWS_UOP_RW_SHUFFLE: if every output
 * pixel consists of whole elements (of 1, 2, or 4 bytes) of its input pixel
 * or of cleared elements, with at most 4 elements per input and output
 * pixel, then the shuffle can be performed with ldN and stN. This is only
 * accepted if the register lists of ldN and stN can line up without any
 * moves in between (see shuffle_ldst_offset()), and if all cleared
 * elements have the same value (see shuffle_ldst_clear()), so that the
 * cleared elements can be set once outside of the loop.
 *
 * Returns the element type, or SWS_PIXEL_NONE if the variant does not
 * apply.
 */
static SwsPixelType shuffle_ldst(const SwsUOp *uop, SwsAArch64ShuffleLdSt *ldst)
{
    static const SwsPixelType types[] = { SWS_PIXEL_U32, SWS_PIXEL_U16, SWS_PIXEL_U8 };
    const SwsShuffleUOp *par = &uop->par.shuffle;
    const SwsShuffleMask *data = &uop->data.shuffle;
    if (!data->pixels || par->read_size % data->pixels || par->write_size % data->pixels)
        return SWS_PIXEL_NONE;
    const int in_size  = par->read_size  / data->pixels;
    const int out_size = par->write_size / data->pixels;

    for (int t = 0; t < FF_ARRAY_ELEMS(types); t++) {
        const int size = ff_sws_pixel_type_size(types[t]);
        if (in_size % size || out_size % size ||
            in_size > 4 * size || out_size > 4 * size)
            continue;

        *ldst = (SwsAArch64ShuffleLdSt) {
            .num_in  = in_size  / size,
            .num_out = out_size / size,
        };
        bool ok = true;
        for (int k = 0; k < ldst->num_out && ok; k++) {
            const int first = data->mask[k * size];
            ldst->src[k] = first < 0 ? -1 : first / size;
            if (first >= 0 && first % size)
                ok = false;
            for (int p = 0; p < data->pixels && ok; p++) {
                for (int i = 0; i < size && ok; i++) {
                    const int m = data->mask[p * out_size + k * size + i];
                    if (first < 0)
                        ok = m < 0;
                    else
                        ok = m == p * in_size + first + i;
                }
            }
        }
        if (!ok || shuffle_ldst_clear(data, out_size, size) == -2)
            continue;

        const int offset = shuffle_ldst_offset(ldst);
        for (int k = 0; k < ldst->num_out && ok; k++) {
            const int j = k - offset;
            if (ldst->src[k] >= 0)
                ok = ldst->src[k] == j;
            else
                ok = j < 0 || j >= ldst->num_in;
        }
        if (ok)
            return types[t];
    }

    return SWS_PIXEL_NONE;
}

/**
 * Parameters of the tbl kernel for the packed shuffle `uop`, written to
 * `num_out` outputs. The clear values and the tbl indices are loaded from
 * the private data, so the code only depends on whether any clear value is
 * nonzero. In lane mode (see shuffle_lane_bytes()), each 16-byte vector
 * register is its own group.
 */
static void twiddle_params_tbl(const SwsUOp *uop, int num_out, int planes,
                               SwsAArch64TwiddleParams *p)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;
    memset(p, 0, sizeof(*p));
    p->kind       = SWS_TWIDDLE_TBL;
    p->num_out    = num_out;
    p->planes     = planes > 1 ? planes : 0;
    p->clear      = par->clear;
    p->read_size  = par->read_size;
    p->write_size = par->write_size;
    p->lane_bytes = shuffle_lane_bytes(uop, NULL);
    if (p->lane_bytes) {
        p->read_size  = 16;
        p->write_size = 16;
    }
}

/**
 * Parameters of the structured load/store kernel for the packed shuffle
 * `uop`, if it applies (see shuffle_ldst()). The clear value is always
 * loaded from the private data (zero if there are no cleared elements), so
 * the code does not depend on it.
 */
static bool twiddle_params_ldst(const SwsUOp *uop, int num_out,
                                SwsAArch64TwiddleParams *p)
{
    SwsAArch64ShuffleLdSt ldst;
    const SwsPixelType type = shuffle_ldst(uop, &ldst);
    if (type == SWS_PIXEL_NONE)
        return false;

    memset(p, 0, sizeof(*p));
    p->kind    = SWS_TWIDDLE_LDST;
    p->num_out = num_out;
    p->type    = type;
    p->ldst    = ldst;
    return true;
}

/**
 * Parameters of the kernel of a copy or shift plan (see twiddle_plan.c).
 * Returns false if the plan needs no kernel (memset, and copies to a
 * single output, which use libc).
 */
static bool twiddle_params_row(const PlanePlan *plan, SwsAArch64TwiddleParams *p)
{
    memset(p, 0, sizeof(*p));
    p->num_out = plan->num_out;
    switch (plan->kind) {
    case PLANE_COPY:
        if (plan->num_out == 1)
            return false;
        p->kind = SWS_TWIDDLE_COPY;
        return true;
    case PLANE_SHIFT:
        p->kind  = SWS_TWIDDLE_SHIFT;
        if (plan->num_planes > 1)
            p->planes = plan->num_planes;
        p->flags = (plan->u8_in    ? SWS_TWIDDLE_SHIFT_U8IN  : 0) |
                   (plan->swap_in  ? SWS_TWIDDLE_SHIFT_SWAP  : 0) |
                   (plan->rshift   ? SWS_TWIDDLE_SHIFT_RIGHT : 0) |
                   (plan->lshift   ? SWS_TWIDDLE_SHIFT_LEFT  : 0) |
                   (plan->swap_out ? SWS_TWIDDLE_SHIFT_SWAPO : 0);
        return true;
    default:
        return false;
    }
}
