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
 * Plane loop planning, shared by the aarch64 backend (ops.c) and the
 * generator of uops_entries.c (tests/sws_uops_aarch64.c), so that the
 * table contains the whole-row kernels that the backend looks up.
 *
 * The plane loop is used when each output plane depends on at most one
 * input plane, and the operation on every plane is a simple one: copy,
 * memset, packed shuffle (byte rearrangements, including byte-aligned
 * shifts), or 16-bit shifts with optional byte swaps. Output planes that
 * are computed by the same operation from the same input plane are
 * grouped, so that the input is read only once.
 *
 * Requires uops_impl_conv.c (and the libswscale internal headers).
 */

enum PlaneKind {
    PLANE_MEMCPY,   /* memcpy, or SWS_AARCH64_ROW_COPY for several outputs */
    PLANE_MEMSET,
    PLANE_SHUFFLE,  /* SWS_UOP_RW_SHUFFLE */
    PLANE_SHIFT,    /* SWS_AARCH64_ROW_SHIFT */
};

typedef struct PlanePlan {
    enum PlaneKind kind;
    int in;                 /* index in SwsOpExec.in, or -1 */
    int out[4];             /* indices in SwsOpExec.out */
    int num_out;
    int in_size, out_size;  /* bytes per pixel */
    SwsPixelType type;      /* output pixel type */
    uint32_t value;         /* PLANE_MEMSET: value, expanded to 32 bits */
    SwsUOp shuffle;         /* PLANE_SHUFFLE */
    int shift_flags;        /* PLANE_SHIFT: SWS_AARCH64_SHIFT_* */
    int rshift, lshift;
} PlanePlan;

/* Index of frame plane `plane` among the first `n` entries of `planes` */
static int plan_find_plane(const uint8_t planes[4], int n, int plane)
{
    for (int i = 0; i < n; i++) {
        if (planes[i] == plane)
            return i;
    }
    return -1;
}

/**
 * Match uop lists of the form: read u16 (or read u8 + to_u16), [swap],
 * [rshift], [lshift], [swap], write u16, all on the first component.
 * Shifts by whole bytes are turned into packed shuffles by the uop
 * optimizer, which are faster, so they are never matched here.
 */
static int plan_match_shift(const SwsUOpList *uops, PlanePlan *plan)
{
    const SwsUOp *u = uops->ops;
    const SwsUOp *end = u + uops->num_ops;
    const SwsCompMask x = SWS_COMP_ELEMS(1);
    int flags = 0;

    if (u == end || u->uop != SWS_UOP_READ_PLANAR || u->mask != x)
        return AVERROR(ENOTSUP);
    if (u->type == SWS_PIXEL_U8) {
        u++;
        if (u == end || u->uop != SWS_UOP_TO_U16 || u->type != SWS_PIXEL_U8 ||
            u->mask != x)
            return AVERROR(ENOTSUP);
        flags |= SWS_AARCH64_SHIFT_U8IN;
    } else if (u->type != SWS_PIXEL_U16) {
        return AVERROR(ENOTSUP);
    }
    u++;

#define NEXT_IS(UOP) (u < end && u->uop == (UOP) && u->type == SWS_PIXEL_U16 && \
                      u->mask == x)
    if (!(flags & SWS_AARCH64_SHIFT_U8IN) && NEXT_IS(SWS_UOP_SWAP_BYTES)) {
        flags |= SWS_AARCH64_SHIFT_SWAP;
        u++;
    }
    if (NEXT_IS(SWS_UOP_RSHIFT)) {
        flags |= SWS_AARCH64_SHIFT_RIGHT;
        plan->rshift = u->par.shift.amount;
        u++;
    }
    if (NEXT_IS(SWS_UOP_LSHIFT)) {
        flags |= SWS_AARCH64_SHIFT_LEFT;
        plan->lshift = u->par.shift.amount;
        u++;
    }
    if (NEXT_IS(SWS_UOP_SWAP_BYTES)) {
        flags |= SWS_AARCH64_SHIFT_SWAPO;
        u++;
    }
    if (!NEXT_IS(SWS_UOP_WRITE_PLANAR) || u + 1 != end)
        return AVERROR(ENOTSUP);
#undef NEXT_IS

    if (!(flags & (SWS_AARCH64_SHIFT_RIGHT | SWS_AARCH64_SHIFT_LEFT)) ||
        (!(plan->rshift & 7) && !(plan->lshift & 7)))
        return AVERROR(ENOTSUP); /* packed shuffle */
    plan->shift_flags = flags;
    return 0;
}

/* Classify the single-plane operation list `ops` */
static int plan_plane(SwsContext *ctx, const SwsOpList *ops, SwsUOpFlags flags,
                      PlanePlan *plan)
{
    const SwsOp *read  = ff_sws_op_list_input(ops);
    const SwsOp *write = ff_sws_op_list_output(ops);
    plan->type     = write->rw.type;
    plan->out_size = ff_sws_pixel_type_size(write->rw.type);
    plan->in_size  = read ? ff_sws_pixel_type_size(read->rw.type) : plan->out_size;

    if (ops->num_ops == 2 && read && read->rw.type == write->rw.type) {
        plan->kind = PLANE_MEMCPY;
        return 0;
    }

    SwsUOpList *uops = ff_sws_uop_list_alloc();
    if (!uops)
        return AVERROR(ENOMEM);
    int ret = ff_sws_ops_translate(ctx, ops, flags, uops);
    if (ret < 0) {
        if (ret != AVERROR(ENOMEM))
            ret = AVERROR(ENOTSUP); /* use the regular chain instead */
        goto end;
    }

    const SwsUOp *uop = &uops->ops[0];
    if (uops->num_ops == 1 && uop->uop == SWS_UOP_MEMSET) {
        plan->kind  = PLANE_MEMSET;
        plan->value = uop->data.vec4[0].u32;
    } else if (uops->num_ops == 1 && uop->uop == SWS_UOP_RW_SHUFFLE) {
        plan->kind    = PLANE_SHUFFLE;
        plan->shuffle = *uop;
    } else if (plan_match_shift(uops, plan) >= 0) {
        plan->kind = PLANE_SHIFT;
    } else {
        av_log(ctx, AV_LOG_VERBOSE, "No aarch64 plane function for uops:\n");
        ff_sws_uop_list_print(ctx, AV_LOG_VERBOSE, uops);
        ret = AVERROR(ENOTSUP);
    }

end:
    ff_sws_uop_list_free(&uops);
    return ret;
}

/* Whether a and b compute the same data from the same input plane */
static bool plan_same(const PlanePlan *a, const PlanePlan *b)
{
    if (a->kind != b->kind || a->in < 0 || a->in != b->in || a->type != b->type)
        return false;
    switch (a->kind) {
    case PLANE_MEMCPY:
        return true;
    case PLANE_SHUFFLE:
        return !ff_sws_uop_cmp(&a->shuffle, &b->shuffle) &&
               !memcmp(&a->shuffle.data.shuffle, &b->shuffle.data.shuffle,
                       sizeof(a->shuffle.data.shuffle));
    case PLANE_SHIFT:
        return a->shift_flags == b->shift_flags &&
               a->rshift == b->rshift && a->lshift == b->lshift;
    default:
        return false;
    }
}

/**
 * Plan the plane loop for `ops`. On success, `plans[0..*num_plans-1]`
 * describe the operations, each on one input and one or more outputs.
 * Returns AVERROR(ENOTSUP) if the plane loop cannot be used.
 */
static int plan_plane_loop(SwsContext *ctx, const SwsOpList *ops, SwsUOpFlags flags,
                           PlanePlan plans[4], int *num_plans)
{
    const SwsOp *read  = ff_sws_op_list_input(ops);
    const SwsOp *write = ff_sws_op_list_output(ops);
    if (!write || write->rw.mode != SWS_RW_PLANAR || write->rw.frac ||
        (read && (read->rw.mode != SWS_RW_PLANAR || read->rw.frac ||
                  read->rw.filter.op)))
        return AVERROR(ENOTSUP);

    for (int i = 0; i < ops->num_ops; i++) {
        const SwsOpType type = ops->ops[i].op;
        if (type == SWS_OP_FILTER_H || type == SWS_OP_FILTER_V ||
            type == SWS_OP_LUT_3D)
            return AVERROR(ENOTSUP);
    }

    /* Each output plane must depend on at most one input plane */
    const SwsOp *prev = ff_sws_op_prev(write);
    for (int i = 0; i < write->rw.elems; i++) {
        if (av_popcount(prev->outputs[i].dep_in) > 1)
            return AVERROR(ENOTSUP);
    }

    SwsOpList *rest = ff_sws_op_list_duplicate(ops);
    if (!rest)
        return AVERROR(ENOMEM);

    /* Split off one plane at a time */
    int ret = 0;
    *num_plans = 0;
    for (int i = 0; i < write->rw.elems; i++) {
        SwsOpList *cur = rest;
        rest = NULL;
        if (i < write->rw.elems - 1) {
            ret = ff_sws_op_list_split_planes(cur, &rest, SWS_COMP(0));
            if (ret >= 0 && !rest)
                ret = AVERROR_BUG;
            if (ret < 0) {
                ff_sws_op_list_free(&cur);
                goto fail;
            }
        }

        PlanePlan plan = { 0 };
        const SwsOp *cur_read = ff_sws_op_list_input(cur);
        const int out = plan_find_plane(ops->plane_dst, write->rw.elems, cur->plane_dst[0]);
        plan.in = cur_read ? plan_find_plane(ops->plane_src, read->rw.elems,
                                             cur->plane_src[0]) : -1;
        av_assert0(out >= 0 && (!cur_read || plan.in >= 0));
        ret = plan_plane(ctx, cur, flags, &plan);
        ff_sws_op_list_free(&cur);
        if (ret < 0)
            goto fail;

        /* Add the output to an operation with the same input and result */
        int n;
        for (n = 0; n < *num_plans; n++) {
            if (plan_same(&plans[n], &plan))
                break;
        }
        if (n == *num_plans) {
            plans[n] = plan;
            (*num_plans)++;
        }
        plans[n].out[plans[n].num_out++] = out;
    }

fail:
    ff_sws_op_list_free(&rest);
    return ret;
}

/**
 * Parameters of the table entry for a whole-row kernel of `plan` (for
 * PLANE_SHUFFLE, of the tbl variant; see convert_to_aarch64_ldst() for the
 * structured one). Returns false if the plan uses no table entry.
 */
static bool plan_entry_params(const PlanePlan *plan, SwsAArch64UOpImplParams *p)
{
    memset(p, 0, sizeof(*p));
    p->row.num_out = plan->num_out > 1 ? plan->num_out : 0;
    switch (plan->kind) {
    case PLANE_MEMCPY:
        if (plan->num_out == 1)
            return false; /* memcpy() */
        p->row.kind = SWS_AARCH64_ROW_COPY;
        return true;
    case PLANE_SHUFFLE:
        convert_to_aarch64_impl(&plan->shuffle, 0, p);
        return true;
    case PLANE_SHIFT:
        p->row.kind  = SWS_AARCH64_ROW_SHIFT;
        p->row.flags = plan->shift_flags;
        p->type      = SWS_PIXEL_U16;
        return true;
    default:
        return false;
    }
}
