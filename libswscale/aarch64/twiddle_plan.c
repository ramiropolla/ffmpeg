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
 * Planning of the twiddle backend (see twiddle.c), shared with the
 * generator of twiddle_entries.c (tests/sws_uops_aarch64.c). This file
 * does not depend on the architecture: it only splits the operation list
 * into planes and classifies the operation on each plane.
 *
 * The twiddle backend handles operation lists in which every output bit is
 * a copy of an input bit or a constant (no arithmetic), and in which each
 * output plane depends on at most one input plane. The operation on each
 * plane is one of: copy, memset, packed shuffle (byte rearrangements,
 * including byte swaps and byte-aligned shifts), or 16-bit shifts with
 * optional byte swaps. Output planes that are computed by the same
 * operation from the same input plane are grouped, so that the input is
 * read only once.
 *
 * Requires the libswscale internal headers (ops_internal.h, uops.h).
 */

enum PlaneKind {
    PLANE_COPY,     /* copy the input plane */
    PLANE_MEMSET,   /* set all elements to a constant */
    PLANE_SHUFFLE,  /* packed shuffle (SWS_UOP_RW_SHUFFLE) */
    PLANE_SHIFT,    /* u16 shifts and byte swaps */
};

typedef struct PlanePlan {
    enum PlaneKind kind;
    int in;                 /* index in SwsOpExec.in, or -1 */
    int out[4];             /* indices in SwsOpExec.out */
    int num_out;
    int in_size, out_size;  /* bytes per pixel */
    SwsPixelType type;      /* output pixel type */

    /**
     * Number of independent planes with the same operation, processed
     * together (ins[i] -> out[i], num_out 1), or 0 for a single plane.
     */
    int num_planes;
    int ins[4];             /* indices in SwsOpExec.in, if num_planes */

    /* PLANE_MEMSET: value of each element, in the low out_size bytes */
    uint32_t value;

    /* PLANE_SHUFFLE */
    SwsUOp shuffle;

    /**
     * PLANE_SHIFT: read u16 (or u8, zero-extended), optionally swap the
     * bytes, shift right (logical), shift left, optionally swap the bytes,
     * write u16. A shift amount of 0 means no shift.
     */
    bool u8_in, swap_in, swap_out;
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

/* Match a constant written to a single plane: clear, write. */
static int plan_match_memset(const SwsUOpList *uops, PlanePlan *plan)
{
    if (uops->num_ops != 2)
        return AVERROR(ENOTSUP);
    const SwsUOp *clear = &uops->ops[0];
    const SwsUOp *write = &uops->ops[1];
    if (clear->uop != SWS_UOP_CLEAR ||
        write->uop != SWS_UOP_WRITE_PLANAR ||
        write->mask != SWS_COMP_ELEMS(1) ||
        clear->mask != write->mask ||
        ff_sws_pixel_type_size(clear->type) != ff_sws_pixel_type_size(write->type))
        return AVERROR(ENOTSUP);

    plan->kind  = PLANE_MEMSET;
    plan->value = clear->data.vec4[0].u32;
    return 0;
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
    PlanePlan p = *plan;

    if (u == end || u->uop != SWS_UOP_READ_PLANAR || u->mask != x)
        return AVERROR(ENOTSUP);
    if (u->type == SWS_PIXEL_U8) {
        u++;
        if (u == end || u->uop != SWS_UOP_TO_U16 || u->type != SWS_PIXEL_U8 ||
            u->mask != x)
            return AVERROR(ENOTSUP);
        p.u8_in = true;
    } else if (u->type != SWS_PIXEL_U16) {
        return AVERROR(ENOTSUP);
    }
    u++;

#define NEXT_IS(UOP) (u < end && u->uop == (UOP) && u->type == SWS_PIXEL_U16 && \
                      u->mask == x)
    if (!p.u8_in && NEXT_IS(SWS_UOP_SWAP_BYTES)) {
        p.swap_in = true;
        u++;
    }
    if (NEXT_IS(SWS_UOP_RSHIFT)) {
        p.rshift = u->par.shift.amount;
        u++;
    }
    if (NEXT_IS(SWS_UOP_LSHIFT)) {
        p.lshift = u->par.shift.amount;
        u++;
    }
    if (NEXT_IS(SWS_UOP_SWAP_BYTES)) {
        p.swap_out = true;
        u++;
    }
    if (!NEXT_IS(SWS_UOP_WRITE_PLANAR) || u + 1 != end)
        return AVERROR(ENOTSUP);
#undef NEXT_IS

    if ((!p.rshift && !p.lshift) || (!(p.rshift & 7) && !(p.lshift & 7)))
        return AVERROR(ENOTSUP); /* packed shuffle */
    p.kind = PLANE_SHIFT;
    *plan = p;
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
    if (write->rw.mode == SWS_RW_PACKED)
        plan->out_size *= write->rw.elems;
    plan->in_size = plan->out_size;
    if (read) {
        plan->in_size = ff_sws_pixel_type_size(read->rw.type);
        if (read->rw.mode == SWS_RW_PACKED)
            plan->in_size *= read->rw.elems;
    }

    if (ops->num_ops == 2 && read && read->rw.type == write->rw.type &&
        read->rw.elems == write->rw.elems) {
        plan->kind = PLANE_COPY;
        return 0;
    }

    SwsUOpList *uops = ff_sws_uop_list_alloc();
    if (!uops)
        return AVERROR(ENOMEM);
    int ret = ff_sws_ops_translate(ctx, ops, flags, uops);
    if (ret < 0) {
        if (ret != AVERROR(ENOMEM))
            ret = AVERROR(ENOTSUP);
        goto end;
    }

    const SwsUOp *uop = &uops->ops[0];
    if (uops->num_ops == 1 && uop->uop == SWS_UOP_RW_SHUFFLE) {
        plan->kind    = PLANE_SHUFFLE;
        plan->shuffle = *uop;
    } else if (plan_match_memset(uops, plan) < 0 &&
               plan_match_shift(uops, plan) < 0) {
        av_log(ctx, AV_LOG_VERBOSE, "No twiddle plan for uops:\n");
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
    case PLANE_COPY:
        return true;
    case PLANE_SHUFFLE:
        return !ff_sws_uop_cmp(&a->shuffle, &b->shuffle) &&
               !memcmp(&a->shuffle.data.shuffle, &b->shuffle.data.shuffle,
                       sizeof(a->shuffle.data.shuffle));
    case PLANE_SHIFT:
        return a->u8_in == b->u8_in && a->swap_in == b->swap_in &&
               a->swap_out == b->swap_out &&
               a->rshift == b->rshift && a->lshift == b->lshift;
    default:
        return false;
    }
}

/**
 * Whether a and b apply the same operation to different input planes,
 * with one output each, so that they can be processed together.
 */
static bool plan_same_op(const PlanePlan *a, const PlanePlan *b)
{
    if (a->kind != b->kind || a->num_out != 1 || b->num_out != 1 ||
        a->in < 0 || b->in < 0 || a->in == b->in || a->type != b->type ||
        a->in_size != b->in_size || a->out_size != b->out_size)
        return false;
    switch (a->kind) {
    case PLANE_SHUFFLE:
        return !ff_sws_uop_cmp(&a->shuffle, &b->shuffle) &&
               !memcmp(&a->shuffle.data.shuffle, &b->shuffle.data.shuffle,
                       sizeof(a->shuffle.data.shuffle));
    case PLANE_SHIFT:
        return a->u8_in == b->u8_in && a->swap_in == b->swap_in &&
               a->swap_out == b->swap_out &&
               a->rshift == b->rshift && a->lshift == b->lshift;
    default:
        return false;
    }
}

/**
 * Merge plans that apply the same operation to different planes into one
 * plan with num_planes planes, so that all planes are written in one loop.
 * Writing all planes in one stream of stores keeps the write streaming
 * mode of Cortex-A78 from allocating the first part of each plane in L2.
 */
static void plan_merge_planes(PlanePlan plans[4], int *num_plans)
{
    /* bench only: SWS_TW_PLANES=<n> limits the planes per plan (1 disables) */
    int max_planes = 4;
    const char *e = getenv("SWS_TW_PLANES");
    if (e)
        max_planes = atoi(e);

    for (int i = 0; i < *num_plans; i++) {
        PlanePlan *a = &plans[i];
        for (int j = i + 1; j < *num_plans; j++) {
            const int n = a->num_planes ? a->num_planes : 1;
            if (n >= max_planes || !plan_same_op(a, &plans[j]))
                continue;
            if (!a->num_planes) {
                a->num_planes = 1;
                a->ins[0] = a->in;
            }
            a->ins[n] = plans[j].in;
            a->out[n] = plans[j].out[0];
            a->num_planes++;
            memmove(&plans[j], &plans[j + 1], (*num_plans - j - 1) * sizeof(*plans));
            (*num_plans)--;
            j--;
        }
    }
}

/**
 * Plan the operations of `ops`, one output plane at a time. On success,
 * `plans[0..*num_plans-1]` describe the operations, each on one input and
 * one or more outputs. Returns AVERROR(ENOTSUP) if the twiddle backend
 * cannot handle `ops`.
 */
static int plan_planes(SwsContext *ctx, const SwsOpList *ops, SwsUOpFlags flags,
                       PlanePlan plans[4], int *num_plans)
{
    const SwsOp *read  = ff_sws_op_list_input(ops);
    const SwsOp *write = ff_sws_op_list_output(ops);
    if (!write || write->rw.mode == SWS_RW_PALETTE || write->rw.frac ||
        (read && (read->rw.mode == SWS_RW_PALETTE || read->rw.frac ||
                  read->rw.filter.op)))
        return AVERROR(ENOTSUP);

    for (int i = 0; i < ops->num_ops; i++) {
        const SwsOpType type = ops->ops[i].op;
        if (type == SWS_OP_FILTER_H || type == SWS_OP_FILTER_V ||
            type == SWS_OP_LUT_3D)
            return AVERROR(ENOTSUP);
    }

    const int planes_in  = read ? ff_sws_rw_op_planes(read) : 0;
    const int planes_out = ff_sws_rw_op_planes(write);

    /**
     * Each output plane must depend on at most one input plane. Packed
     * inputs are only handled for a single output plane: several output
     * planes would each read the whole packed input.
     */
    const SwsOp *prev = ff_sws_op_prev(write);
    if (read && read->rw.mode == SWS_RW_PACKED) {
        if (planes_out > 1)
            return AVERROR(ENOTSUP);
    } else if (write->rw.mode == SWS_RW_PACKED) {
        SwsCompMask dep = 0;
        for (int i = 0; i < write->rw.elems; i++)
            dep |= prev->outputs[i].dep_in;
        if (av_popcount(dep) > 1)
            return AVERROR(ENOTSUP);
    } else {
        for (int i = 0; i < write->rw.elems; i++) {
            if (av_popcount(prev->outputs[i].dep_in) > 1)
                return AVERROR(ENOTSUP);
        }
    }

    SwsOpList *rest = ff_sws_op_list_duplicate(ops);
    if (!rest)
        return AVERROR(ENOMEM);

    /* Split off one plane at a time */
    int ret = 0;
    *num_plans = 0;
    for (int i = 0; i < planes_out; i++) {
        SwsOpList *cur = rest;
        rest = NULL;
        if (i < planes_out - 1) {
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
        const int out = plan_find_plane(ops->plane_dst, planes_out, cur->plane_dst[0]);
        plan.in = cur_read ? plan_find_plane(ops->plane_src, planes_in,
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
    plan_merge_planes(plans, num_plans);

fail:
    ff_sws_op_list_free(&rest);
    return ret;
}
