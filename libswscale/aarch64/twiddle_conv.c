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

#include "twiddle_impl.h"

/**
 * Parameters of the kernel of a plan (see twiddle_plan.c). Returns false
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
