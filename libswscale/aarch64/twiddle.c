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
 * of an input bit or a constant (copies, memsets, packed shuffles, byte
 * swaps and shifts), with each output plane depending on at most one input
 * plane. Conversions with arithmetic are left to the CPS backend (ops.c).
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

#include "cores.h"
#include "twiddle_plan.c"
#include "twiddle_conv.c"

/*********************************************************************/
/* Forward-declare exported functions. */
#define ENTRY(fname, ...) extern void fname(void);
#define ENTRY_PER_CORE(fname, fname_inorder, ...) \
    extern void fname(void);                      \
    extern void fname_inorder(void);
#include "twiddle_entries.c"
#undef ENTRY
#undef ENTRY_PER_CORE

/**
 * Exported functions, indexed by the kind of core they are scheduled for
 * (0 for out-of-order, 1 for in-order, see cores.h). ENTRY() functions are
 * the same on both kinds of cores, while ENTRY_PER_CORE() entries have a
 * separate variant for each kind.
 */
typedef struct SwsAArch64TwiddleFuncs {
    void (*func[2])(void);
    SwsAArch64TwiddleParams params;
} SwsAArch64TwiddleFuncs;

static const SwsAArch64TwiddleFuncs twiddle_entries[] = {
#define ENTRY(fname, ...) { .func = { fname, fname }, .params = __VA_ARGS__ },
#define ENTRY_PER_CORE(fname, fname_inorder, ...) \
    { .func = { fname, fname_inorder }, .params = __VA_ARGS__ },
#include "twiddle_entries.c"
#undef ENTRY
#undef ENTRY_PER_CORE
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
/* Packed shuffles */

/* Pixel sizes of a packed shuffle, in bytes */
static void shuffle_pixel_sizes(const SwsUOp *uop, int *in_size, int *out_size)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;
    const int pixels = uop->data.shuffle.pixels;
    av_assert0(par->read_size % pixels == 0 && par->write_size % pixels == 0);
    *in_size  = par->read_size  / pixels;
    *out_size = par->write_size / pixels;
}

/* Structured load/store kernel (in-order cores only, see shuffle_ldst()) */
static int compile_shuffle_ldst(SwsContext *ctx, const SwsUOp *uop,
                                int num_out, SwsCompiledOp *out)
{
    SwsAArch64TwiddleParams params;
    if (!twiddle_params_ldst(uop, num_out, &params))
        return AVERROR(ENOTSUP);
    const SwsAArch64TwiddleFuncs *funcs = twiddle_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);

    /* The clear value is broadcast to all elements of two vector registers. */
    const SwsShuffleMask *data = &uop->data.shuffle;
    const int size = ff_sws_pixel_type_size(params.type);
    const int64_t clear = shuffle_ldst_clear(data, uop->par.shuffle.write_size / data->pixels, size);
    uint8_t *priv = av_malloc(ROW_HEADER_SIZE + 32);
    if (!priv)
        return AVERROR(ENOMEM);
    const int elems = 16 / size;
    row_header(priv, shuffle_ldst_count(&params.ldst) * elems,
               params.ldst.num_in * size, params.ldst.num_out * size);
    for (int i = 0; i < 32; i++)
        priv[ROW_HEADER_SIZE + i] = clear > 0 ? clear >> (8 * (i % size)) : 0;

    *out = row_kernel((SwsOpFunc) funcs->func[1], priv);
    av_log(ctx, AV_LOG_VERBOSE, "Using ld%d/st%d for the packed shuffle\n",
           params.ldst.num_in, params.ldst.num_out);
    return 0;
}

/**
 * Byte map of one pixel for the scalar tail of the tbl kernel (see
 * SwsAArch64ShuffleTail). Fails if the pixels of the shuffle mask don't
 * all follow the same pattern.
 */
static int shuffle_tail(const SwsUOp *uop, int in_size, int out_size,
                        SwsAArch64ShuffleTail *tail)
{
    const SwsShuffleMask *data = &uop->data.shuffle;
    if (in_size > 16 || out_size > 16)
        return AVERROR(ENOTSUP);
    memset(tail, 0, sizeof(*tail));
    for (int j = 0; j < out_size; j++) {
        const int m = data->mask[j];
        if (m >= in_size)
            return AVERROR(ENOTSUP);
        tail->map[j]   = m < 0 ? 16 + j : m;
        tail->clear[j] = m < 0 ? data->clear[j] : 0;
        for (int p = 1; p < data->pixels; p++) {
            const int pos = p * out_size + j;
            if (data->mask[pos] != (m < 0 ? m : m + p * in_size) ||
                (m < 0 && data->clear[pos] != data->clear[j]))
                return AVERROR(ENOTSUP);
        }
    }
    return 0;
}

/**
 * tbl kernel. The tbl indices (and the clear values) are kept in vector
 * registers for the whole call. See shuffle_layout() in twiddle_impl.h for
 * more details. The kernel is scheduled for in-order or out-of-order cores
 * depending on `inorder`.
 */
static int compile_shuffle_tbl(SwsContext *ctx, const SwsUOp *uop,
                               int num_out, bool inorder, SwsCompiledOp *out)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;

    SwsAArch64TwiddleParams params;
    twiddle_params_tbl(uop, num_out, &params);
    const SwsAArch64TwiddleFuncs *funcs = twiddle_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);

    SwsAArch64ShuffleLayout l;
    if (shuffle_layout(params.read_size, params.write_size, params.lane_bytes,
                       params.clear, &l) < 0)
        return AVERROR(ENOTSUP);

    /**
     * Input byte index for each output byte (or -1 to clear), and the
     * clear value of each output byte. The pattern, including the clear
     * values, repeats every `stride` output bytes.
     */
    int8_t shuffle[SHUFFLE_MAX_BYTES];
    uint8_t clear_vals[SHUFFLE_MAX_BYTES];
    int pixels;
    int stride;
    if (params.lane_bytes) {
        /* Lane mode: repeat the pattern of a single period in every lane. */
        const SwsShuffleMask *data = &uop->data.shuffle;
        int period;
        shuffle_lane_bytes(uop, &period);
        stride = period;
        for (int pos = 0; pos < l.out_bytes; pos++) {
            const int m = data->mask[pos % period];
            shuffle[pos] = m < 0 ? -1 : m + pos - pos % period;
            clear_vals[pos] = data->clear[pos % period];
        }
        av_assert0(par->read_size % data->pixels == 0);
        const int pixel_size = par->read_size / data->pixels;
        av_assert0(l.in_bytes % pixel_size == 0);
        pixels = l.in_bytes / pixel_size;
    } else {
        const int max_size = FFMAX(par->read_size, par->write_size);
        stride = par->write_size;
        const int groups = ff_sws_shuffle_mask(uop, shuffle, clear_vals,
                                               l.groups * max_size);
        if (groups < 0)
            return groups;
        av_assert0(groups == l.groups);
        pixels = l.groups * uop->data.shuffle.pixels;
    }

    /**
     * There is one tbl index vector per distinct set of indices (relative
     * to the first table slot they reference), followed by a vector with
     * the clear values of one repetition of the pattern (if needed). See
     * shuffle_layout() for which output vector registers share them. Bytes
     * that are to be cleared get the index of their clear value in the
     * clear value register of the table, or an out of range index if their
     * clear value is 0, so that tbl sets them to zero.
     */
    const bool clear = par->clear;
    av_assert0(stride <= 16);
    int in_size, out_size;
    shuffle_pixel_sizes(uop, &in_size, &out_size);
    SwsAArch64ShuffleTail tail;
    if (shuffle_tail(uop, in_size, out_size, &tail) < 0)
        return AVERROR(ENOTSUP);
    const size_t tail_offset = ROW_HEADER_SIZE + 16 * (l.num_idx + clear);
    uint8_t *priv = av_mallocz(tail_offset + sizeof(tail));
    if (!priv)
        return AVERROR(ENOMEM);
    memcpy(priv + tail_offset, &tail, sizeof(tail));
    row_header(priv, pixels, in_size, out_size);
    uint8_t *data = priv + ROW_HEADER_SIZE;
    if (clear) {
        for (int j = 0; j < stride; j++)
            data[16 * l.num_idx + j] = shuffle[j] < 0 ? clear_vals[j] : 0;
    }
    for (int k = 0; k < l.num_out; k++) {
        uint8_t *idx = data + 16 * l.idx[k];
        const int clr_idx = clear ? 16 * (shuffle_clr_slot(&l, k) - l.tlo[k]) : 0;
        for (int j = 0; j < 16; j++) {
            const int pos = 16 * k + j;
            const int val = pos < l.out_bytes ? shuffle[pos] : -1;
            av_assert0(val < 0 || (val >= 16 * l.lo[k] && val < 16 * (l.hi[k] + 1)));
            const int slot = val >= 0 ? shuffle_slot(l.clr_tbl, val >> 4) - l.tlo[k] : 0;
            av_assert0(slot >= 0 && slot < l.tnum[k]);
            if (val >= 0)
                idx[j] = 16 * slot + (val & 15);
            else if (pos < l.out_bytes && clear_vals[pos])
                idx[j] = clr_idx + pos % stride;
            else
                idx[j] = 0xff;
        }
    }

    *out = row_kernel((SwsOpFunc) funcs->func[inorder], priv);
    return 0;
}

/**
 * Packed shuffle for in-order or out-of-order cores. For in-order cores,
 * the structured load/store kernel is used where it applies.
 */
static int compile_shuffle_kind(SwsContext *ctx, const SwsUOp *uop, int num_out,
                                bool inorder, SwsCompiledOp *out)
{
    if (inorder) {
        int ret = compile_shuffle_ldst(ctx, uop, num_out, out);
        if (ret != AVERROR(ENOTSUP))
            return ret;
    }
    return compile_shuffle_tbl(ctx, uop, num_out, inorder, out);
}

/**
 * Packed shuffle, for the kinds of cores that the thread may run on (see
 * cores.h); on systems with both kinds, chosen on each call.
 */
static int compile_shuffle(SwsContext *ctx, const SwsUOp *uop, int num_out,
                           SwsCompiledOp *out)
{
    switch (ff_sws_aarch64_compile_mode()) {
    case SWS_AARCH64_CORES_INORDER:
        return compile_shuffle_kind(ctx, uop, num_out, true, out);
    case SWS_AARCH64_CORES_DYNAMIC:
        break;
    default:
        return compile_shuffle_kind(ctx, uop, num_out, false, out);
    }

    SwsCompiledOp inorder;
    int ret = compile_shuffle_kind(ctx, uop, num_out, true, &inorder);
    if (ret < 0)
        return ret;

    SwsCompiledOp ooo;
    ret = compile_shuffle_kind(ctx, uop, num_out, false, &ooo);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&inorder);
        return ret;
    }

    ret = ff_sws_aarch64_compile_dyn(&ooo, &inorder, out);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&inorder);
        ff_sws_compiled_op_unref(&ooo);
    }
    return ret;
}

/*********************************************************************/
/* Copies to several outputs, and shifts */

static int compile_row(const PlanePlan *plan, SwsCompiledOp *out)
{
    SwsAArch64TwiddleParams params;
    if (!twiddle_params_row(plan, &params))
        return 0; /* no kernel */
    const SwsAArch64TwiddleFuncs *funcs = twiddle_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);

    uint8_t *priv = av_mallocz(ROW_HEADER_SIZE + 8);
    if (!priv)
        return AVERROR(ENOMEM);
    if (plan->kind == PLANE_SHIFT) {
        row_header(priv, 32, plan->in_size, plan->out_size);
        const int32_t amounts[2] = { -plan->rshift, plan->lshift }; /* for ushl */
        memcpy(priv + ROW_HEADER_SIZE, amounts, sizeof(amounts));
    } else {
        row_header(priv, 64 / plan->out_size, plan->in_size, plan->out_size);
    }

    *out = row_kernel((SwsOpFunc) funcs->func[0], priv);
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
    const SwsUOpFlags flags = SWS_UOP_FLAG_PUNNING | SWS_UOP_FLAG_PSHUFB;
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
        case PLANE_SHUFFLE:
            ret = compile_shuffle(ctx, &plan->shuffle, plan->num_out, &op->comp);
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

        static const char *const names[] = { "copy", "memset", "shuffle", "shift" };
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
