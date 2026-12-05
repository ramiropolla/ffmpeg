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

#include <stdio.h>

#include "libavutil/avassert.h"
#include "libavutil/bprint.h"
#include "libavutil/mem.h"
#include "libavutil/thread.h"
#include "libavutil/tree.h"
#include "libswscale/graph.h"
#include "libswscale/ops.h"
#include "libswscale/ops_chain.h"
#include "libswscale/op_list_gen_template.c"
#include "libswscale/ops_dispatch.h"

#include "libswscale/aarch64/uops_impl_conv.c"
#include "libswscale/aarch64/plane_loop.c"

#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif

/*********************************************************************/
static uint16_t vec4_to_mask(const SwsAArch64UOpImplParams *p, const SwsVec4UOp *vec4)
{
    uint16_t mask = 0;
    for (int i = 0; i < 4; i++) {
        if (!(p->mask & SWS_COMP(i))) {
            NIBBLE_SET(mask, i, 0xf);
        } else if (vec4->zero & SWS_COMP(i)) {
            /* no-op */
        } else {
            NIBBLE_SET(mask, i, 0xa + vec4->indices[i]);
        }
    }
    return mask;
}

static uint16_t clear_to_mask(const SwsClearUOp *clear)
{
    uint16_t mask = 0;
    for (int i = 0; i < 4; i++) {
        if (clear->zero & SWS_COMP(i)) {
            /* no-op */
        } else if (clear->one & SWS_COMP(i)) {
            NIBBLE_SET(mask, i, 1);
        } else {
            NIBBLE_SET(mask, i, 0xf);
        }
    }
    return mask;
}

static uint64_t move_to_mask(const SwsMoveUOp *move)
{
    uint64_t mask = 0;
    for (int i = 0; i < move->num_moves; i++) {
        uint8_t dst = move->dst[i] < 0 ? 0xf : move->dst[i];
        uint8_t src = move->src[i] < 0 ? 0xf : move->src[i];
        uint64_t pair = src | (dst << 4);
        mask |= pair << (i * 8);
    }
    return mask;
}

static uint16_t pack_to_mask(const SwsPackUOp *pack)
{
    uint16_t mask = 0;
    for (int i = 0; i < 4; i++)
        NIBBLE_SET(mask, i, pack->pattern[i]);
    return mask;
}

static uint64_t linear_to_mask(const SwsLinearUOp *linear)
{
    uint64_t mask = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 5; j++) {
            int jj = (j == 0) ? 4 : (j - 1);
            if (linear->one & SWS_MASK(i, jj))
                mask |= 1ULL << (2 * ((5 * i + j)));
            else if (!(linear->zero & SWS_MASK(i, jj)))
                mask |= 3ULL << (2 * ((5 * i + j)));
        }
    }
    return mask;
}

static uint16_t dither_to_mask(const SwsAArch64UOpImplParams *p, const SwsDitherUOp *dither)
{
    uint16_t mask = 0;
    for (int i = 0; i < 4; i++) {
        if (p->mask & SWS_COMP(i)) {
            NIBBLE_SET(mask, i, dither->y_offset[i]);
        } else {
            NIBBLE_SET(mask, i, 0xf);
        }
    }
    return mask;
}

static int aarch64_uop_impl_cmp(const void *a, const void *b)
{
    const SwsAArch64UOpImplParams *pa = (const SwsAArch64UOpImplParams *) a;
    const SwsAArch64UOpImplParams *pb = (const SwsAArch64UOpImplParams *) b;
    const SwsUOpParams *para = &pa->par;
    const SwsUOpParams *parb = &pb->par;

    if (pa->uop != pb->uop)
        return (int) pa->uop - pb->uop;
    if (pa->row.kind != pb->row.kind)
        return (int) pa->row.kind - pb->row.kind;
    if (pa->row.num_out != pb->row.num_out)
        return (int) pa->row.num_out - pb->row.num_out;
    if (pa->row.flags != pb->row.flags)
        return (int) pa->row.flags - pb->row.flags;

    switch (pa->uop) {
    case SWS_UOP_PERMUTE:
    case SWS_UOP_COPY: {
        uint64_t ia = move_to_mask(&para->move);
        uint64_t ib = move_to_mask(&parb->move);
        if (ia != ib)
            return (int64_t) (ia - ib) < 0 ? -1 : 1;
        break;
    }
    case SWS_UOP_UNPACK:
    case SWS_UOP_PACK: {
        uint16_t ia = pack_to_mask(&para->pack);
        uint16_t ib = pack_to_mask(&parb->pack);
        if (ia != ib)
            return (int) ia - ib;
        break;
    }
    case SWS_UOP_LSHIFT:
    case SWS_UOP_RSHIFT:
        if (para->shift.amount != parb->shift.amount)
            return (int) para->shift.amount - parb->shift.amount;
        break;
    case SWS_UOP_ADD:
    case SWS_UOP_MIN:
    case SWS_UOP_MAX:
    case SWS_UOP_MUL: {
        uint16_t ia = vec4_to_mask(pa, &para->vec4);
        uint16_t ib = vec4_to_mask(pb, &parb->vec4);
        if (ia != ib)
            return (int) ia - ib;
        break;
    }
    case SWS_UOP_CLEAR: {
        uint16_t ia = clear_to_mask(&para->clear);
        uint16_t ib = clear_to_mask(&parb->clear);
        if (ia != ib)
            return (int) ia - ib;
        break;
    }
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA: {
        uint64_t ia = linear_to_mask(&para->lin);
        uint64_t ib = linear_to_mask(&parb->lin);
        if (ia != ib)
            return (int64_t) (ia - ib) < 0 ? -1 : 1;
        break;
    }
    case SWS_UOP_DITHER: {
        uint16_t ia = dither_to_mask(pa, &para->dither);
        uint16_t ib = dither_to_mask(pb, &parb->dither);
        if (ia != ib)
            return (int) ia - ib;
        if (para->dither.size_log2 != parb->dither.size_log2)
            return (int) para->dither.size_log2 - parb->dither.size_log2;
        break;
    }
    case SWS_UOP_RW_SHUFFLE: {
        const int cmp = memcmp(&pa->ldst, &pb->ldst, sizeof(pa->ldst));
        if (cmp)
            return cmp;
        if (para->shuffle.clear != parb->shuffle.clear)
            return (int) para->shuffle.clear - parb->shuffle.clear;
        if (para->shuffle.read_size != parb->shuffle.read_size)
            return (int) para->shuffle.read_size - parb->shuffle.read_size;
        if (para->shuffle.write_size != parb->shuffle.write_size)
            return (int) para->shuffle.write_size - parb->shuffle.write_size;
        break;
    }
    }

    if (pa->block_size != pb->block_size)
        return (int) pa->block_size - pb->block_size;
    if (pa->type != pb->type)
        return (int) pa->type - pb->type;
    if (pa->mask != pb->mask)
        return (int) pa->mask - pb->mask;

    return 0;
}

/*********************************************************************/
struct EnumPriv {
    struct AVTreeNode *root;
    AVMutex lock;
};

/* Insert the SwsAArch64UOpImplParams structure into the AVTreeNode. */
static int aarch64_collect_uop(const SwsAArch64UOpImplParams *params, struct EnumPriv *s)
{
    int ret = 0;

    struct AVTreeNode *node = av_tree_node_alloc();
    SwsAArch64UOpImplParams *copy = av_memdup(params, sizeof(*params));
    if (!node || !copy) {
        ret = AVERROR(ENOMEM);
        goto error;
    }
    ff_mutex_lock(&s->lock);
    av_tree_insert(&s->root, copy, aarch64_uop_impl_cmp, &node);
    ff_mutex_unlock(&s->lock);
    if (!node)
        copy = NULL;

error:
    av_free(node);
    av_free(copy);
    return ret;
}

static int collect_ops_compile(SwsContext *ctx, const SwsOpList *ops,
                               SwsCompiledOp *out)
{
    struct EnumPriv *s = ctx->opaque;
    int ret;

    SwsUOpFlags flags = SWS_UOP_FLAG_PUNNING | SWS_UOP_FLAG_PSHUFB |
                        SWS_UOP_FLAG_MEMSET;
    if (!(ctx->flags & SWS_BITEXACT))
        flags |= SWS_UOP_FLAG_FMA;

    /* Whole-row kernels of the plane loop (see aarch64/plane_loop.c) */
    PlanePlan plans[4];
    int num_plans;
    ret = plan_plane_loop(ctx, ops, flags, plans, &num_plans);
    if (ret < 0 && ret != AVERROR(ENOTSUP))
        return ret;
    for (int i = 0; ret >= 0 && i < num_plans; i++) {
        SwsAArch64UOpImplParams params;
        if (!plan_entry_params(&plans[i], &params))
            continue;
        ret = aarch64_collect_uop(&params, s);
        if (ret >= 0 && plans[i].kind == PLANE_SHUFFLE &&
            convert_to_aarch64_ldst(&plans[i].shuffle, &params)) {
            /* Structured variant (used on in-order cores) */
            params.row.num_out = plans[i].num_out > 1 ? plans[i].num_out : 0;
            ret = aarch64_collect_uop(&params, s);
        }
        if (ret < 0)
            return ret;
    }

    SwsUOpList *uops = ff_sws_uop_list_alloc();
    if (!uops)
        return AVERROR(ENOMEM);

    ret = ff_sws_ops_translate(ctx, ops, flags, uops);
    if (ret == AVERROR(ENOTSUP)) {
        ret = 0;
        goto end;
    }
    if (ret < 0)
        goto end;

    /* SWS_UOP_MEMSET is not a table entry (see ops.c) */
    if (uops->num_ops == 1 && uops->ops[0].uop == SWS_UOP_MEMSET) {
        *out = (SwsCompiledOp) { 0 };
        goto end;
    }

    /* Use at most two full vregs during the widest precision section */
    int block_size = (uops->pixel_size_max == 4) ? 8 : 16;

    for (int i = 0; i < uops->num_ops; i++) {
        SwsAArch64UOpImplParams params = { 0 };
        convert_to_aarch64_impl(&uops->ops[i], block_size, &params);
        ret = aarch64_collect_uop(&params, s);
        if (ret < 0)
            goto end;
        if (params.uop == SWS_UOP_LINEAR_FMA && params.type == SWS_PIXEL_F32) {
            /**
             * Generate both sets of linear uop functions that do use
             * and do not use fmla (selected by SWS_BITEXACT).
             */
            params.uop = SWS_UOP_LINEAR;
            ret = aarch64_collect_uop(&params, s);
            if (ret < 0)
                goto end;
        }
        if (params.uop == SWS_UOP_RW_SHUFFLE &&
            convert_to_aarch64_ldst(&uops->ops[i], &params)) {
            /* Generate the structured variant (used on in-order cores). */
            ret = aarch64_collect_uop(&params, s);
            if (ret < 0)
                goto end;
        }
    }

    *out = (SwsCompiledOp) { 0 };
    ret = 0;

end:
    ff_sws_uop_list_free(&uops);
    return ret;
}

static const SwsOpBackend backend_collect = {
    .name    = "collect_ops",
    .compile = collect_ops_compile,
};

/*********************************************************************/
static int register_op(SwsContext *ctx, void *opaque, SwsOpList *ops)
{
    /* Skip ops lists which include filtering, since this is still not
     * supported. */
    for (int i = 0; i < ops->num_ops; i++) {
        const SwsOp *op = &ops->ops[i];
        switch (op->op) {
        case SWS_OP_READ:
        case SWS_OP_WRITE:
            if (op->rw.filter.op)
                return 0;
            break;
        case SWS_OP_FILTER_H:
        case SWS_OP_FILTER_V:
            return 0;
        }
    }

    /* ff_sws_compile_pass() takes over ownership of `ops` */
    SwsOpList *copy = ff_sws_op_list_duplicate(ops);
    if (!copy)
        return AVERROR(ENOMEM);

    const int flags = SWS_OP_FLAG_DRY_RUN | SWS_OP_FLAG_SPLIT_MEMCPY;
    return ff_sws_compile_pass(opaque, &backend_collect, &copy, flags, NULL, NULL);
}

/*********************************************************************/
static const char uop_type_names[SWS_UOP_TYPE_NB][16] = {
    [SWS_UOP_READ_BIT      ] = "read_bit",
    [SWS_UOP_READ_NIBBLE   ] = "read_nibble",
    [SWS_UOP_READ_PACKED   ] = "read_packed",
    [SWS_UOP_READ_PLANAR   ] = "read_planar",
    [SWS_UOP_WRITE_BIT     ] = "write_bit",
    [SWS_UOP_WRITE_NIBBLE  ] = "write_nibble",
    [SWS_UOP_WRITE_PACKED  ] = "write_packed",
    [SWS_UOP_WRITE_PLANAR  ] = "write_planar",
    [SWS_UOP_SWAP_BYTES    ] = "swap_bytes",
    [SWS_UOP_PERMUTE       ] = "permute",
    [SWS_UOP_COPY          ] = "copy",
    [SWS_UOP_UNPACK        ] = "unpack",
    [SWS_UOP_PACK          ] = "pack",
    [SWS_UOP_LSHIFT        ] = "lshift",
    [SWS_UOP_RSHIFT        ] = "rshift",
    [SWS_UOP_CLEAR         ] = "clear",
    [SWS_UOP_TO_U8         ] = "to_u8",
    [SWS_UOP_TO_U16        ] = "to_u16",
    [SWS_UOP_TO_U32        ] = "to_u32",
    [SWS_UOP_TO_F32        ] = "to_f32",
    [SWS_UOP_EXPAND_PAIR   ] = "expand_pair",
    [SWS_UOP_EXPAND_QUAD   ] = "expand_quad",
    [SWS_UOP_ADD           ] = "add",
    [SWS_UOP_MIN           ] = "min",
    [SWS_UOP_MAX           ] = "max",
    [SWS_UOP_MUL           ] = "mul",
    [SWS_UOP_LINEAR        ] = "linear",
    [SWS_UOP_LINEAR_FMA    ] = "linear_fma",
    [SWS_UOP_DITHER        ] = "dither",
    [SWS_UOP_RW_SHUFFLE    ] = "rw_shuffle",
};

static const char pixel_type_names[SWS_PIXEL_TYPE_NB][4] = {
    [SWS_PIXEL_U8 ] = "u8",
    [SWS_PIXEL_U16] = "u16",
    [SWS_PIXEL_U32] = "u32",
    [SWS_PIXEL_F32] = "f32",
};

static const char uop_types[SWS_UOP_TYPE_NB][32] = {
    [SWS_UOP_INVALID       ] = "SWS_UOP_INVALID",
    [SWS_UOP_READ_BIT      ] = "SWS_UOP_READ_BIT",
    [SWS_UOP_READ_NIBBLE   ] = "SWS_UOP_READ_NIBBLE",
    [SWS_UOP_READ_PACKED   ] = "SWS_UOP_READ_PACKED",
    [SWS_UOP_READ_PLANAR   ] = "SWS_UOP_READ_PLANAR",
    [SWS_UOP_WRITE_BIT     ] = "SWS_UOP_WRITE_BIT",
    [SWS_UOP_WRITE_NIBBLE  ] = "SWS_UOP_WRITE_NIBBLE",
    [SWS_UOP_WRITE_PACKED  ] = "SWS_UOP_WRITE_PACKED",
    [SWS_UOP_WRITE_PLANAR  ] = "SWS_UOP_WRITE_PLANAR",
    [SWS_UOP_SWAP_BYTES    ] = "SWS_UOP_SWAP_BYTES",
    [SWS_UOP_PERMUTE       ] = "SWS_UOP_PERMUTE",
    [SWS_UOP_COPY          ] = "SWS_UOP_COPY",
    [SWS_UOP_UNPACK        ] = "SWS_UOP_UNPACK",
    [SWS_UOP_PACK          ] = "SWS_UOP_PACK",
    [SWS_UOP_LSHIFT        ] = "SWS_UOP_LSHIFT",
    [SWS_UOP_RSHIFT        ] = "SWS_UOP_RSHIFT",
    [SWS_UOP_CLEAR         ] = "SWS_UOP_CLEAR",
    [SWS_UOP_TO_U8         ] = "SWS_UOP_TO_U8",
    [SWS_UOP_TO_U16        ] = "SWS_UOP_TO_U16",
    [SWS_UOP_TO_U32        ] = "SWS_UOP_TO_U32",
    [SWS_UOP_TO_F32        ] = "SWS_UOP_TO_F32",
    [SWS_UOP_EXPAND_PAIR   ] = "SWS_UOP_EXPAND_PAIR",
    [SWS_UOP_EXPAND_QUAD   ] = "SWS_UOP_EXPAND_QUAD",
    [SWS_UOP_ADD           ] = "SWS_UOP_ADD",
    [SWS_UOP_MIN           ] = "SWS_UOP_MIN",
    [SWS_UOP_MAX           ] = "SWS_UOP_MAX",
    [SWS_UOP_MUL           ] = "SWS_UOP_MUL",
    [SWS_UOP_LINEAR        ] = "SWS_UOP_LINEAR",
    [SWS_UOP_LINEAR_FMA    ] = "SWS_UOP_LINEAR_FMA",
    [SWS_UOP_DITHER        ] = "SWS_UOP_DITHER",
    [SWS_UOP_RW_SHUFFLE    ] = "SWS_UOP_RW_SHUFFLE",
};

static const char pixel_types[SWS_PIXEL_TYPE_NB][32] = {
    [SWS_PIXEL_NONE] = "SWS_PIXEL_NONE",
    [SWS_PIXEL_U8 ] = "SWS_PIXEL_U8",
    [SWS_PIXEL_U16] = "SWS_PIXEL_U16",
    [SWS_PIXEL_U32] = "SWS_PIXEL_U32",
    [SWS_PIXEL_F32] = "SWS_PIXEL_F32",
};

static void serialize_uop(AVBPrint *bp, const SwsAArch64UOpImplParams *params)
{
#define FUNC_NAME_WIDTH 45
#define UOP_NAME_WIDTH  21
#define TYPE_NAME_WIDTH 14

    const SwsUOpParams *par = &params->par;

    char func_name[64];
    snprintf(func_name, sizeof(func_name), "ff_sws_%s", uop_type_names[params->uop]);
    if (params->row.kind == SWS_AARCH64_ROW_COPY) {
        snprintf(func_name, sizeof(func_name), "ff_sws_row_copy");
    } else if (params->row.kind == SWS_AARCH64_ROW_SHIFT) {
        const int f = params->row.flags;
        snprintf(func_name, sizeof(func_name), "ff_sws_row_shift_%s%s%s%s%s",
                 f & SWS_AARCH64_SHIFT_U8IN  ? "u8_" : "u16_",
                 f & SWS_AARCH64_SHIFT_SWAP  ? "s" : "",
                 f & SWS_AARCH64_SHIFT_RIGHT ? "r" : "",
                 f & SWS_AARCH64_SHIFT_LEFT  ? "l" : "",
                 f & SWS_AARCH64_SHIFT_SWAPO ? "o" : "");
    } else switch (params->uop) {
    case SWS_UOP_PERMUTE:
    case SWS_UOP_COPY:
        av_strlcatf(func_name, sizeof(func_name), "_%012" PRIx64, move_to_mask(&par->move));
        break;
    case SWS_UOP_UNPACK:
    case SWS_UOP_PACK:
        av_strlcatf(func_name, sizeof(func_name), "_%04x", pack_to_mask(&par->pack));
        break;
    case SWS_UOP_LSHIFT:
    case SWS_UOP_RSHIFT:
        av_strlcatf(func_name, sizeof(func_name), "_%u", par->shift.amount);
        break;
    case SWS_UOP_ADD:
    case SWS_UOP_MIN:
    case SWS_UOP_MAX:
    case SWS_UOP_MUL:
        av_strlcatf(func_name, sizeof(func_name), "_%04x", vec4_to_mask(params, &par->vec4));
        break;
    case SWS_UOP_CLEAR:
        av_strlcatf(func_name, sizeof(func_name), "_%04x", clear_to_mask(&par->clear));
        break;
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA:
        av_strlcatf(func_name, sizeof(func_name), "_%010" PRIx64, linear_to_mask(&par->lin));
        break;
    case SWS_UOP_DITHER:
        av_strlcatf(func_name, sizeof(func_name), "_%04x_%u", dither_to_mask(params, &par->dither), par->dither.size_log2);
        break;
    case SWS_UOP_RW_SHUFFLE:
        if (params->ldst.num_in) {
            const SwsAArch64ShuffleLdSt *ldst = &params->ldst;
            av_strlcatf(func_name, sizeof(func_name), "_ld%u_st%u_%s_",
                        ldst->num_in, ldst->num_out,
                        pixel_type_names[params->type]);
            for (int k = 0; k < ldst->num_out; k++)
                av_strlcatf(func_name, sizeof(func_name), "%x", ldst->src[k] & 0xf);
            break;
        }
        av_strlcatf(func_name, sizeof(func_name), "_%u_%u_%u", par->shuffle.clear,
                    par->shuffle.read_size, par->shuffle.write_size);
        if (params->block_size) /* lane mode */
            av_strlcatf(func_name, sizeof(func_name), "_lane%u", params->block_size);
        break;
    }
    if (params->row.num_out)
        av_strlcatf(func_name, sizeof(func_name), "_x%u", params->row.num_out);
    if (params->uop != SWS_UOP_RW_SHUFFLE && !params->row.kind) {
        /* For the shuffle, the mask is always the same, and the type is in the name if it varies. */
        av_strlcatf(func_name, sizeof(func_name), "_%u_%s_%04x",
                    params->block_size, pixel_type_names[params->type], nibble_mask(params->mask));
    }

    char uop_name[UOP_NAME_WIDTH + 2];
    snprintf(uop_name, sizeof(uop_name), "%s,", uop_types[params->uop]);

    char type_name[TYPE_NAME_WIDTH + 2];
    snprintf(type_name, sizeof(type_name), "%s,", pixel_types[params->type]);

    /**
     * Kernels with a separate variant for in-order cores are listed with
     * the names of both variants (see aarch64/ops.c).
     */
    char name[sizeof(func_name) + 8], name_inorder[sizeof(func_name) + 16];
    snprintf(name, sizeof(name), "%s_neon,", func_name);
    if (has_inorder_variant(params)) {
        snprintf(name_inorder, sizeof(name_inorder), "%s_inorder_neon,", func_name);
        av_bprintf(bp, "ENTRY_PER_CORE(%-*s %-*s",
                   FUNC_NAME_WIDTH, name, FUNC_NAME_WIDTH + 8, name_inorder);
    } else {
        av_bprintf(bp, "ENTRY(%-*s", FUNC_NAME_WIDTH, name);
    }
    av_bprintf(bp, " { .uop = %-*s .block_size = %2u, .type = %-*s .mask = 0x%x",
               UOP_NAME_WIDTH, uop_name,
               params->block_size, TYPE_NAME_WIDTH, type_name, params->mask);
    switch (params->uop) {
    case SWS_UOP_PERMUTE:
    case SWS_UOP_COPY:
        av_bprintf(bp, ", .par.move = { .num_moves = %d, .dst = {%d, %d, %d, %d, %d, %d}, .src = {%d, %d, %d, %d, %d, %d} }",
                   par->move.num_moves,
                   par->move.dst[0], par->move.dst[1], par->move.dst[2],
                   par->move.dst[3], par->move.dst[4], par->move.dst[5],
                   par->move.src[0], par->move.src[1], par->move.src[2],
                   par->move.src[3], par->move.src[4], par->move.src[5]);
        break;
    case SWS_UOP_ADD:
    case SWS_UOP_MIN:
    case SWS_UOP_MAX:
    case SWS_UOP_MUL:
        av_bprintf(bp, ", .par.vec4 = { .indices = {%d, %d, %d, %d}, .zero = 0x%0x }",
                   par->vec4.indices[0], par->vec4.indices[1],
                   par->vec4.indices[2], par->vec4.indices[3],
                   par->vec4.zero);
        break;
    case SWS_UOP_UNPACK:
    case SWS_UOP_PACK:
        av_bprintf(bp, ", .par.pack = { .pattern = {%d, %d, %d, %d} }",
                   par->pack.pattern[0], par->pack.pattern[1],
                   par->pack.pattern[2], par->pack.pattern[3]);
        break;
    case SWS_UOP_LSHIFT:
    case SWS_UOP_RSHIFT:
        av_bprintf(bp, ", .par.shift = { .amount = %u }", par->shift.amount);
        break;
    case SWS_UOP_CLEAR:
        av_bprintf(bp, ", .par.clear = { .one = 0x%0x, .zero = 0x%0x }", par->clear.one, par->clear.zero);
        break;
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA:
        av_bprintf(bp, ", .par.lin = { .one = 0x%x, .zero = 0x%x }", par->lin.one, par->lin.zero);
        break;
    case SWS_UOP_DITHER:
        av_bprintf(bp, ", .par.dither = { .y_offset = {%u, %u, %u, %u}, .size_log2 = %u }",
                   par->dither.y_offset[0], par->dither.y_offset[1],
                   par->dither.y_offset[2], par->dither.y_offset[3],
                   par->dither.size_log2);
        break;
    case SWS_UOP_RW_SHUFFLE:
        av_bprintf(bp, ", .par.shuffle = { .clear = %u, .read_size = %u, .write_size = %u }",
                   par->shuffle.clear, par->shuffle.read_size, par->shuffle.write_size);
        if (params->ldst.num_in) {
            const SwsAArch64ShuffleLdSt *ldst = &params->ldst;
            av_bprintf(bp, ", .ldst = { .num_in = %u, .num_out = %u, .src = {%d, %d, %d, %d} }",
                       ldst->num_in, ldst->num_out,
                       ldst->src[0], ldst->src[1], ldst->src[2], ldst->src[3]);
        }
        break;
    }
    if (params->row.kind || params->row.num_out) {
        static const char *const kinds[] = {
            [SWS_AARCH64_ROW_NONE ] = "SWS_AARCH64_ROW_NONE",
            [SWS_AARCH64_ROW_COPY ] = "SWS_AARCH64_ROW_COPY",
            [SWS_AARCH64_ROW_SHIFT] = "SWS_AARCH64_ROW_SHIFT",
        };
        av_bprintf(bp, ", .row = { .kind = %s, .num_out = %u, .flags = 0x%x }",
                   kinds[params->row.kind], params->row.num_out, params->row.flags);
    }
    av_bprintf(bp, " })");
}

/* Serialize SwsAArch64UOpImplParams for one function. */
static int print_uop(void *opaque, void *elem)
{
    SwsAArch64UOpImplParams *params = (SwsAArch64UOpImplParams *) elem;
    FILE *fp = (FILE *) opaque;

    AVBPrint bp;
    av_bprint_init(&bp, 0, AV_BPRINT_SIZE_UNLIMITED);
    serialize_uop(&bp, params);
    fprintf(fp, "%s\n", bp.str);
    av_bprint_finalize(&bp, NULL);

    av_free(params);

    return 0;
}

/*********************************************************************/
int main(int argc, char *argv[])
{
    struct EnumPriv s = { 0 };
    int ret = 1;

#ifdef _WIN32
    _setmode(_fileno(stdout), _O_BINARY);
#endif

    if (ff_mutex_init(&s.lock, NULL))
        return 1;

    SwsContext *ctx = sws_alloc_context();
    if (!ctx)
        goto fail;

    SwsGraph *graph = ff_sws_graph_alloc();
    if (!graph)
        goto fail;

    graph->ctx = ctx;
    ctx->opaque = &s;
    ctx->threads = 0; /* use slice threading to speed up tree building */

    static const SwsFlags flags_list[] = {
        0,
        SWS_ACCURATE_RND,   /* may insert extra 1x1 dither ops (for accurate rounding) */
        SWS_BITEXACT,       /* prevents some FMA optimizations */
        SWS_ACCURATE_RND | SWS_BITEXACT,
    };
    for (int i = 0; i < FF_ARRAY_ELEMS(flags_list); i++) {
        ctx->flags = flags_list[i];
        ret = ff_sws_enum_op_lists(ctx, graph, NULL, AV_PIX_FMT_NONE,
                                   AV_PIX_FMT_NONE, register_op);
        if (ret < 0)
            break;
    }

    /**
     * Generate a C file with all the unique function parameter entries
     * collected by aarch64_collect_uop().
     */
    printf("/*\n");
    printf(" * This file is automatically generated. Do not edit manually.\n");
    printf(" * To regenerate, run: make fate-sws-uops-entries-aarch64 GEN=1\n");
    printf(" */\n");
    printf("\n");
    av_tree_enumerate(s.root, stdout, NULL, print_uop);

    ff_sws_graph_free(&graph);

fail:
    av_tree_destroy(s.root);
    sws_free_context(&ctx);
    ff_mutex_destroy(&s.lock);
    return ret;
}
