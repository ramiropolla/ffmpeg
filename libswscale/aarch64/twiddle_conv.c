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
 * Parameters of the tbl kernel for the packed shuffle `uop`, written to
 * `num_out` outputs. The clear values and the tbl indices are loaded from
 * the private data, so the code only depends on whether any clear value is
 * nonzero. In lane mode (see shuffle_lane_bytes()), each 16-byte vector
 * register is its own group.
 */
static void twiddle_params_tbl(const SwsUOp *uop, int num_out,
                               SwsAArch64TwiddleParams *p)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;
    memset(p, 0, sizeof(*p));
    p->kind       = SWS_TWIDDLE_TBL;
    p->num_out    = num_out;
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
 * Parameters of the kernel of a copy plan (see twiddle_plan.c). Returns false
 * if the plan needs no kernel (memset, and copies to a single output,
 * which use libc).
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
    default:
        return false;
    }
}
