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
 * AArch64 twiddle backend: conversions in which every output bit is a copy
 * of an input bit or a constant, with each output plane depending on at
 * most one input plane. Conversions with arithmetic are left to the CPS
 * backend (ops.c).
 *
 * The operation list is split into one operation per output plane (see
 * twiddle_plan.c), and the operations are run one at a time, each for all
 * rows of the slice at once (merged into one run of pixels where the
 * strides allow it), by a function that processes whole rows: memcpy(),
 * memset(), or a twiddle kernel (see twiddle_impl.h). Everything is
 * compiled with a block size of 1 and no over-read or over-write, so that
 * the dispatcher calls it once per slice for whole rows.
 */

#include <string.h>

#include "libavutil/avassert.h"
#include "libavutil/cpu.h"
#include "libavutil/mem.h"

#include "../ops_internal.h"
#include "../uops.h"

#include "twiddle_plan.c"
#include "twiddle_conv.c"

/*********************************************************************/
/* Forward-declare exported functions. */
#define ENTRY(fname, ...) extern void fname(void);
#include "twiddle_entries.c"
#undef ENTRY

/* Exported functions */
typedef struct SwsAArch64TwiddleFuncs {
    void (*func)(void);
    SwsAArch64TwiddleParams params;
} SwsAArch64TwiddleFuncs;

static const SwsAArch64TwiddleFuncs twiddle_entries[] = {
#define ENTRY(fname, ...) { .func = fname, .params = __VA_ARGS__ },
#include "twiddle_entries.c"
#undef ENTRY
};

/* Look up the exported functions for the given parameters. */
static const SwsAArch64TwiddleFuncs *twiddle_lookup(const SwsAArch64TwiddleParams *p)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(twiddle_entries); i++)
        if (!memcmp(p, &twiddle_entries[i].params, sizeof(*p)))
            return &twiddle_entries[i];
    return NULL;
}

/*********************************************************************/
/**
 * Fill in the header of the private data of a twiddle kernel (see
 * SwsAArch64RowHeader).
 */
static void row_header(uint8_t *priv, int block, int in_size, int out_size)
{
    const SwsAArch64RowHeader hdr = {
        .block    = block,
        .in_size  = in_size,
        .out_size = out_size,
    };
    static_assert(sizeof(hdr) == ROW_HEADER_SIZE, "SwsAArch64RowHeader size");
    memcpy(priv, &hdr, sizeof(hdr));
}

/* A compiled twiddle kernel, called for whole rows */
static SwsCompiledOp row_kernel(SwsOpFunc func, void *priv)
{
    return (SwsCompiledOp) {
        .func        = func,
        .priv        = priv,
        .free        = av_free,
        .slice_align = 1,
        .block_size  = 1, /* whole rows */
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };
}

/*********************************************************************/
/* Copies to several outputs */

static int compile_row(const PlanePlan *plan, SwsCompiledOp *out)
{
    SwsAArch64TwiddleParams params;
    if (!twiddle_params_row(plan, &params))
        return 0; /* no kernel */
    const SwsAArch64TwiddleFuncs *funcs = twiddle_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);

    uint8_t *priv = av_mallocz(ROW_HEADER_SIZE);
    if (!priv)
        return AVERROR(ENOMEM);
    row_header(priv, 64 / plan->out_size, plan->in_size, plan->out_size);

    *out = row_kernel((SwsOpFunc) funcs->func, priv);
    return 0;
}

/*********************************************************************/
void ff_sws_memset16_neon(uint16_t *dst, uint16_t val, size_t count);
void ff_sws_memset32_neon(uint32_t *dst, uint32_t val, size_t count);

typedef struct PlaneOp {
    enum PlaneKind kind;
    int in;                 /* index in SwsOpExec.in, or -1 */
    int out[4];             /* indices in SwsOpExec.out */
    int num_out;
    int in_size, out_size;  /* bytes per pixel */
    int memset_size;        /* PLANE_MEMSET: 1 (libc memset()), 2 or 4 */
    uint32_t value;         /* PLANE_MEMSET: value of each memset_size element */
    SwsCompiledOp comp;     /* twiddle kernel, if any */
} PlaneOp;

typedef struct TwiddlePriv {
    int num_ops;
    PlaneOp ops[4];
} TwiddlePriv;

static void twiddle_free(void *priv)
{
    TwiddlePriv *p = priv;
    for (int i = 0; i < p->num_ops; i++)
        ff_sws_compiled_op_unref(&p->ops[i].comp);
    av_free(p);
}

/**
 * Like ff_sws_merge_rows(), but for planes with different pixel sizes and
 * several outputs: the rows are merged into one run of pixels if all
 * planes have the same number of pixels per line.
 */
static void merge_plane_rows(const PlaneOp *op, uint8_t *out[4], const uint8_t **in,
                             const ptrdiff_t out_stride[4], ptrdiff_t in_stride,
                             size_t *pixels, int *lines)
{
    if (*lines <= 1 || out_stride[0] % op->out_size)
        return;
    const ptrdiff_t stride_px = out_stride[0] / op->out_size;
    const size_t abs_px = FFABS(stride_px);
    if (abs_px * op->out_size > *pixels * op->out_size + SWS_MAX_PADDING)
        return;
    for (int i = 1; i < op->num_out; i++) {
        if (out_stride[i] != out_stride[0])
            return;
    }
    if (*in && (in_stride % op->in_size || in_stride / op->in_size != stride_px))
        return;

    if (stride_px < 0) {
        for (int i = 0; i < op->num_out; i++)
            out[i] += (*lines - 1) * out_stride[i];
        if (*in)
            *in += (*lines - 1) * in_stride;
    }
    *pixels += (*lines - 1) * abs_px;
    *lines = 1;
}

static void run_plane_op(const PlaneOp *op, const SwsOpExec *exec,
                         size_t pixels, int lines)
{
    uint8_t *out[4];
    ptrdiff_t out_stride[4];
    for (int i = 0; i < op->num_out; i++) {
        av_assert1(!exec->out_sub_x[op->out[i]] && !exec->out_sub_y[op->out[i]]);
        out[i]        = exec->out[op->out[i]];
        out_stride[i] = exec->out_stride[op->out[i]];
    }
    const uint8_t *in = op->in >= 0 ? exec->in[op->in] : NULL;
    const ptrdiff_t in_stride = op->in >= 0 ? exec->in_stride[op->in] : 0;
    if (op->kind == PLANE_COPY && op->num_out == 1 && out[0] == in)
        return; /* plane was already ref'd */

    merge_plane_rows(op, out, &in, out_stride, in_stride, &pixels, &lines);

    if (op->comp.func) {
        DECLARE_ALIGNED_32(SwsOpExec, row) = {
            .in      = { in },
            .in_bump = { in_stride - (ptrdiff_t) pixels * op->in_size },
        };
        for (int i = 0; i < op->num_out; i++) {
            row.out[i]      = out[i];
            row.out_bump[i] = out_stride[i] - (ptrdiff_t) pixels * op->out_size;
        }
        op->comp.func(&row, op->comp.priv, 0, 0, pixels, lines);
        return;
    }

    const size_t bytes = pixels * op->out_size;
    for (int y = 0; y < lines; y++) {
        uint8_t *dst = out[0] + y * out_stride[0];
        switch (op->kind) {
        case PLANE_COPY:
            memcpy(dst, in + y * in_stride, bytes);
            break;
        case PLANE_MEMSET:
            switch (op->memset_size) {
            case 1: memset(dst, op->value, bytes); break;
            case 2: ff_sws_memset16_neon((uint16_t *) dst, op->value, bytes >> 1); break;
            case 4: ff_sws_memset32_neon((uint32_t *) dst, op->value, bytes >> 2); break;
            }
            break;
        default:
            av_unreachable("kernels are handled above");
        }
    }
}

static void process_twiddle(const SwsOpExec *exec, const void *priv,
                            int bx_start, int y_start, int bx_end, int y_end)
{
    const TwiddlePriv *p = priv;
    av_assert1(bx_start == 0 && bx_end == exec->width);
    for (int i = 0; i < p->num_ops; i++)
        run_plane_op(&p->ops[i], exec, bx_end, y_end - y_start);
}

/**
 * Element size for the memset of `value` (of `size` bytes): 1 for 8-bit
 * values and for zero, which use libc memset() (which zeroes whole cache
 * lines with dc zva), otherwise `size`. Non-zero values with equal bytes
 * (e.g. 0xffff) are faster with the NEON loop than with libc memset() on
 * Cortex-A55.
 */
static int memset_size(uint32_t *value, int size)
{
    const uint32_t mask = size == 4 ? UINT32_MAX : (1u << (8 * size)) - 1;
    *value &= mask;
    return *value ? size : 1;
}

static int compile_twiddle(SwsContext *ctx, const SwsOpList *ops, SwsCompiledOp *out)
{
    if (!(av_get_cpu_flags() & AV_CPU_FLAG_NEON))
        return AVERROR(ENOTSUP);

    /* Only bit rearrangements: no FMA or other arithmetic is involved. */
    const SwsUOpFlags flags = SWS_UOP_FLAG_PUNNING;
    PlanePlan plans[4];
    int num_plans;
    int ret = plan_planes(ctx, ops, flags, plans, &num_plans);
    if (ret < 0)
        return ret;

    TwiddlePriv *p = av_mallocz(sizeof(*p));
    if (!p)
        return AVERROR(ENOMEM);

    for (int i = 0; i < num_plans; i++) {
        const PlanePlan *plan = &plans[i];
        PlaneOp *op = &p->ops[p->num_ops++];
        *op = (PlaneOp) {
            .kind     = plan->kind,
            .in       = plan->in,
            .num_out  = plan->num_out,
            .in_size  = plan->in_size,
            .out_size = plan->out_size,
        };
        memcpy(op->out, plan->out, sizeof(op->out));

        switch (plan->kind) {
        case PLANE_MEMSET:
            av_assert0(plan->num_out == 1);
            op->value = plan->value;
            op->memset_size = memset_size(&op->value, plan->out_size);
            break;
        default:
            ret = compile_row(plan, &op->comp);
            break;
        }
        if (ret < 0)
            goto fail;
        if (op->comp.func) {
            av_assert0(op->comp.block_size == 1 && op->comp.slice_align == 1);
            for (int j = 0; j < 4; j++)
                av_assert0(!op->comp.over_read[j] && !op->comp.over_write[j]);
        }

        static const char *const names[] = { "copy", "memset" };
        av_log(ctx, AV_LOG_VERBOSE, "twiddle: in %d -> %d output(s): %s\n",
               op->in, op->num_out, names[op->kind]);
    }

    *out = (SwsCompiledOp) {
        .func        = process_twiddle,
        .priv        = p,
        .free        = twiddle_free,
        .slice_align = 1,
        .block_size  = 1,
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };
    return 0;

fail:
    twiddle_free(p);
    return ret;
}

/*********************************************************************/
const SwsOpBackend backend_twiddle = {
    .name      = "aarch64_twiddle",
    .flags     = SWS_BACKEND_AARCH64_TWIDDLE,
    .compile   = compile_twiddle,
    .hw_format = AV_PIX_FMT_NONE,
};
