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

#include "../ops_chain.h"

#include "libavutil/avassert.h"

#include "cores.h"
#include "uops_impl_conv.c"

/**
 * Check that there is no mismatch for the SwsOpExec/SwsOpImpl offset
 * values used by uops_static.
 * NOTE: The check is performed here since this file only ever targets
 *       aarch64, differently from uops_static which may be built on any
 *       host.
 */
static_assert(offsetof_exec_in       == offsetof(SwsOpExec, in),       "SwsOpExec layout mismatch");
static_assert(offsetof_exec_out      == offsetof(SwsOpExec, out),      "SwsOpExec layout mismatch");
static_assert(offsetof_exec_in_bump  == offsetof(SwsOpExec, in_bump),  "SwsOpExec layout mismatch");
static_assert(offsetof_exec_out_bump == offsetof(SwsOpExec, out_bump), "SwsOpExec layout mismatch");
static_assert(offsetof_impl_func     == offsetof(SwsOpImpl, func),     "SwsOpImpl layout mismatch");
static_assert(offsetof_impl_priv     == offsetof(SwsOpImpl, priv),     "SwsOpImpl layout mismatch");
static_assert(alignof_impl           == alignof(SwsOpImpl),            "SwsOpImpl layout mismatch");

/*********************************************************************/
/* Forward-declare exported functions. */
#define ENTRY(fname, ...) extern void fname(void);
#define ENTRY_PER_CORE(fname, fname_inorder, ...) \
    extern void fname(void);                      \
    extern void fname_inorder(void);
#include "uops_entries.c"
#undef ENTRY
#undef ENTRY_PER_CORE

/**
 * Exported functions, indexed by the kind of core they are scheduled for
 * (0 for out-of-order, 1 for in-order, see cores.h). ENTRY() functions are
 * the same on both kinds of cores, while ENTRY_PER_CORE() entries have a
 * separate variant for each kind.
 */
typedef struct SwsAArch64UOpFuncs {
    void (*func[2])(void);
    SwsAArch64UOpImplParams params;
} SwsAArch64UOpFuncs;

static const SwsAArch64UOpFuncs uops_entries[] = {
#define ENTRY(fname, ...) { .func = { fname, fname }, .params = __VA_ARGS__ },
#define ENTRY_PER_CORE(fname, fname_inorder, ...) \
    { .func = { fname, fname_inorder }, .params = __VA_ARGS__ },
#include "uops_entries.c"
#undef ENTRY
#undef ENTRY_PER_CORE
};

/* Look up the exported functions for the given parameters. */
static const SwsAArch64UOpFuncs *aarch64_lookup(const SwsAArch64UOpImplParams *p)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(uops_entries); i++)
        if (!memcmp(p, &uops_entries[i].params, sizeof(SwsAArch64UOpImplParams)))
            return &uops_entries[i];
    return NULL;
}

/*********************************************************************/
static int aarch64_setup_linear(const SwsAArch64UOpImplParams *p,
                                const SwsUOp *uop, SwsImplResult *res)
{
    const int num_vregs = linear_num_vregs(p);
    av_assert0(num_vregs <= 4);
    uint8_t coeffs[4 * 16] = { 0 };

    /* Broadcast the coefficients used as multiplication operands. */
    const uint32_t coeff_mask = linear_coeff_mask(p);
    const int nelems = linear_vreg_nelems(p->type);
    int i_coeff = 0;
    const int size = ff_sws_pixel_type_size(p->type);
    LOOP_MASK(p, i) {
        for (int j = 0; j < 4; j++) {
            if (!(coeff_mask & SWS_MASK(i, j)))
                continue;
            uint8_t *dst = &coeffs[i_coeff++ * 16 / nelems];
            for (int k = 0; k < 16 / nelems; k += size)
                memcpy(&dst[k], &uop->data.mat4x5[i][j], size);
        }
    }
    ff_sws_op_priv_pack(res, coeffs, num_vregs * 16);

    /* Broadcast each offset to a full vector register. */
    LOOP_MASK(p, i) {
        if (p->par.lin.zero & SWS_MASK_OFF(i))
            continue;
        uint8_t offset[16];
        for (int j = 0; j < 16; j += size)
            memcpy(&offset[j], &uop->data.mat4x5[i][4], size);
        SWS_OP_PRIV_PACK(res, offset);
    }

    return 0;
}

/*********************************************************************/
static int aarch64_setup_vec4_by_element(const SwsAArch64UOpImplParams *p,
                                         const SwsUOp *uop, SwsImplResult *res)
{
    const int count = ff_sws_vec4_count(&p->par.vec4, p->mask);
    const int size = ff_sws_pixel_type_size(p->type);
    uint8_t vals[16] = { 0 };

    /* Pack values into each lane. */
    for (int i = 0; i < count; i++)
        memcpy(&vals[i * size], &uop->data.vec4[i], size);

    ff_sws_op_priv_pack(res, vals, 16);
    return 0;
}

/*********************************************************************/
static int aarch64_setup_vec4(const SwsAArch64UOpImplParams *p,
                              const SwsUOp *uop, SwsImplResult *res)
{
    const int count = ff_sws_vec4_count(&p->par.vec4, p->mask);
    const int size = ff_sws_pixel_type_size(p->type);
    const int el_count = 16 / size;
    uint8_t vals[4 * 16] = { 0 };

    /* Broadcast each value to a full vector register. */
    for (int i = 0; i < count; i++) {
        for (int j = 0; j < el_count; j++) {
            memcpy(&vals[(i * el_count + j) * size],
                   &uop->data.vec4[i], size);
        }
    }

    ff_sws_op_priv_pack(res, vals, count * 16);
    return 0;
}

/*********************************************************************/
static int aarch64_setup_dither(const SwsUOp *uop, SwsImplResult *res)
{
    ff_sws_op_priv_pack_refptr(res, av_refstruct_ref(uop->data.ptr));
    return 0;
}

/*********************************************************************/
static int aarch64_setup(const SwsUOp *uop, const SwsAArch64UOpImplParams *p,
                         SwsImplResult *out)
{
    switch (uop->uop) {
    case SWS_UOP_READ_BIT: {
        /* Negative shift values to perform right shift using ushl. */
        static const int8_t shift[16] = {
            -7, -6, -5, -4, -3, -2, -1, 0,
            -7, -6, -5, -4, -3, -2, -1, 0,
        };
        SWS_OP_PRIV_PACK(out, shift);
        break;
    }
    case SWS_UOP_WRITE_BIT: {
        /* Shift values for ushl. */
        static const uint8_t shift[16] = {
            7, 6, 5, 4, 3, 2, 1, 0,
            7, 6, 5, 4, 3, 2, 1, 0,
        };
        SWS_OP_PRIV_PACK(out, shift);
        break;
    }
    case SWS_UOP_CLEAR:
        return ff_sws_setup_vec4(&(const SwsImplParams) { .uop = uop }, out);
    case SWS_UOP_MUL:
        if (mul_by_element(p->type))
            return aarch64_setup_vec4_by_element(p, uop, out);
        av_fallthrough;
    case SWS_UOP_ADD:
    case SWS_UOP_MIN:
    case SWS_UOP_MAX:
        return aarch64_setup_vec4(p, uop, out);
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA:
        return aarch64_setup_linear(p, uop, out);
    case SWS_UOP_DITHER:
        return aarch64_setup_dither(uop, out);
    }
    return 0;
}

/*********************************************************************/
/**
 * Compile the chain of kernels for in-order or out-of-order cores,
 * depending on `inorder`. If `has_variant` is not NULL, it is set to
 * whether any of the kernels has a separate in-order variant.
 */
static int compile_chain(SwsContext *ctx, const SwsUOpList *uops, bool inorder,
                         SwsCompiledOp *out, bool *has_variant)
{
    int ret;

    if (has_variant)
        *has_variant = false;

    /* Use at most two full vregs during the widest precision section */
    int block_size = (uops->pixel_size_max == 4) ? 8 : 16;

    SwsOpChain *chain = ff_sws_op_chain_alloc();
    if (!chain)
        return AVERROR(ENOMEM);
    chain->cpu_flags = AV_CPU_FLAG_NEON;
    chain->impl_align = AARCH64_IMPL_DATA_ALIGN;

    *out = (SwsCompiledOp) {
        .block_size  = block_size,
        .slice_align = 1,
    };

    /* Look up kernel functions. */
    for (int i = 0; i < uops->num_ops; i++) {
        SwsAArch64UOpImplParams params = { 0 };
        convert_to_aarch64_impl(&uops->ops[i], block_size, &params);
        const SwsAArch64UOpFuncs *funcs = aarch64_lookup(&params);
        if (!funcs) {
            ret = AVERROR(ENOTSUP);
            goto error;
        }
        if (has_variant && funcs->func[0] != funcs->func[1])
            *has_variant = true;
        SwsFuncPtr func = funcs->func[inorder];
        SwsImplResult res = { 0 };
        ret = aarch64_setup(&uops->ops[i], &params, &res);
        if (ret < 0)
            goto error;
        av_assert1(res.priv_size == aarch64_priv_size(&params));
        ret = ff_sws_op_chain_append(chain, func, res.ref, res.priv, res.priv_size);
        av_refstruct_unref(&res.ref);
        if (ret < 0)
            goto error;
    }

    /* Look up process function. */
    void ff_sws_process_0001_neon(void);
    void ff_sws_process_0011_neon(void);
    void ff_sws_process_0111_neon(void);
    void ff_sws_process_1111_neon(void);

    SwsOpFunc process_func = NULL;
    switch (av_popcount(uops->planes_in | uops->planes_out)) {
    case 1: process_func = (SwsOpFunc) ff_sws_process_0001_neon; break;
    case 2: process_func = (SwsOpFunc) ff_sws_process_0011_neon; break;
    case 3: process_func = (SwsOpFunc) ff_sws_process_0111_neon; break;
    case 4: process_func = (SwsOpFunc) ff_sws_process_1111_neon; break;
    }

    out->func = process_func;
    ff_sws_op_chain_attach(chain, out);

    return 0;

error:
    ff_sws_op_chain_free(chain);
    return ret;
}

/* Compile the chain for both kinds of cores and choose on each call. */
static int compile_chain_per_core(SwsContext *ctx, const SwsUOpList *uops,
                                  SwsCompiledOp *out)
{
    SwsCompiledOp ooo;
    bool has_variant;
    int ret = compile_chain(ctx, uops, false, &ooo, &has_variant);
    if (ret < 0 || !has_variant) {
        /* All kernels are the same on both kinds of cores. */
        *out = ooo;
        return ret;
    }

    SwsCompiledOp inorder;
    ret = compile_chain(ctx, uops, true, &inorder, NULL);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&ooo);
        return ret;
    }

    ret = ff_sws_aarch64_compile_dyn(&ooo, &inorder, out);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&inorder);
        ff_sws_compiled_op_unref(&ooo);
        return ret;
    }
    av_log(ctx, AV_LOG_VERBOSE, "Choosing the kernel variants per core\n");
    return 0;
}

/*********************************************************************/
static int compile_uops_aarch64(SwsContext *ctx, const SwsUOpList *uops,
                                SwsCompiledOp *out)
{
    const int cpu_flags = av_get_cpu_flags();
    if (!(cpu_flags & AV_CPU_FLAG_NEON))
        return AVERROR(ENOTSUP);

    /**
     * The kernels are chosen by the kinds of cores that the thread may run
     * on (see cores.h); on systems with both kinds, on each call.
     */
    switch (ff_sws_aarch64_compile_mode()) {
    case SWS_AARCH64_CORES_DYNAMIC:
        return compile_chain_per_core(ctx, uops, out);
    case SWS_AARCH64_CORES_INORDER:
        return compile_chain(ctx, uops, true, out, NULL);
    default:
        return compile_chain(ctx, uops, false, out, NULL);
    }
}

/*********************************************************************/
static int compile_ops_aarch64(SwsContext *ctx, const SwsOpList *ops,
                               SwsCompiledOp *out)
{
    /**
     * Packed shuffles and other bit rearrangements are handled by the
     * twiddle backend (twiddle.c), so they are not requested here.
     */
    SwsUOpFlags flags = SWS_UOP_FLAG_PUNNING;
    if (!(ctx->flags & SWS_BITEXACT))
        flags |= SWS_UOP_FLAG_FMA;

    SwsUOpList *uops = ff_sws_uop_list_alloc();
    if (!uops)
        return AVERROR(ENOMEM);

    int ret = ff_sws_ops_translate(ctx, ops, flags, uops);
    if (ret < 0)
        goto error;

    ret = compile_uops_aarch64(ctx, uops, out);

error:
    ff_sws_uop_list_free(&uops);
    return ret;
}

/*********************************************************************/
const SwsOpBackend backend_aarch64 = {
    .name         = "aarch64",
    .flags        = SWS_BACKEND_AARCH64,
    .compile      = compile_ops_aarch64,
    .compile_uops = compile_uops_aarch64,
    .hw_format    = AV_PIX_FMT_NONE,
};
