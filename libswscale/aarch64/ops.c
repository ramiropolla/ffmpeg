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
#include "../ops_internal.h"

#include "libavutil/avassert.h"
#include "libavutil/avstring.h"
#include "libavutil/tree.h"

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
typedef struct DynPriv {
    SwsAArch64Cores cores;
    SwsCompiledOp   comp[2]; /* for out-of-order and in-order cores */
} DynPriv;

/**
 * Run the variant for the kind of the current core. A thread that is
 * migrated during the call keeps running the variant it started with,
 * which only affects the speed.
 */
static void compiled_dyn(const SwsOpExec *exec, const void *priv,
                         int bx_start, int y_start, int bx_end, int y_end)
{
    const DynPriv *p = priv;
    const SwsCompiledOp *comp = &p->comp[ff_sws_aarch64_on_inorder_core(&p->cores)];
    comp->func(exec, comp->priv, bx_start, y_start, bx_end, y_end);
}

static void compiled_dyn_free(void *priv)
{
    DynPriv *p = priv;
    for (int i = 0; i < 2; i++)
        ff_sws_compiled_op_unref(&p->comp[i]);
    av_free(p);
}

/**
 * Combine the compiled ops for out-of-order and in-order cores into one,
 * which runs the variant for the kind of the current core on each call.
 * On success, the references to `ooo` and `inorder` are taken over.
 */
static int compile_dyn(const SwsCompiledOp *ooo, const SwsCompiledOp *inorder,
                       SwsCompiledOp *out)
{
    if (ooo->block_size != inorder->block_size)
        return AVERROR(ENOTSUP);

    DynPriv *p = av_mallocz(sizeof(*p));
    if (!p)
        return AVERROR(ENOMEM);
    p->cores   = *ff_sws_aarch64_get_cores();
    p->comp[0] = *ooo;
    p->comp[1] = *inorder;

    *out = (SwsCompiledOp) {
        .func        = compiled_dyn,
        .priv        = p,
        .free        = compiled_dyn_free,
        .slice_align = FFMAX(ooo->slice_align, inorder->slice_align),
        .block_size  = ooo->block_size,
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };
    for (int i = 0; i < 4; i++) {
        out->over_read[i]  = FFMAX(ooo->over_read[i],  inorder->over_read[i]);
        out->over_write[i] = FFMAX(ooo->over_write[i], inorder->over_write[i]);
    }
    return 0;
}

/**
 * Fill in the header of the private data of a whole-row kernel, which is
 * compiled with a block size of 1 (see SwsAArch64RowHeader).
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

/* Pixel sizes of a packed shuffle, in bytes */
static void shuffle_pixel_sizes(const SwsUOp *uop, int *in_size, int *out_size)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;
    const int pixels = uop->data.shuffle.pixels;
    av_assert0(par->read_size % pixels == 0 && par->write_size % pixels == 0);
    *in_size  = par->read_size  / pixels;
    *out_size = par->write_size / pixels;
}

static int compile_shuffle_ldst_aarch64(SwsContext *ctx, const SwsUOp *uop,
                                        int num_out, SwsCompiledOp *out)
{
    SwsAArch64UOpImplParams params;
    if (!convert_to_aarch64_ldst(uop, &params))
        return AVERROR(ENOTSUP);
    params.row.num_out = num_out > 1 ? num_out : 0;
    const SwsAArch64UOpFuncs *funcs = aarch64_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);
    SwsOpFunc func = (SwsOpFunc) funcs->func[1]; /* used on in-order cores */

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

    *out = (SwsCompiledOp) {
        .func        = func,
        .priv        = priv,
        .free        = av_free,
        .slice_align = 1,
        .block_size  = 1, /* whole rows */
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };

    av_log(ctx, AV_LOG_VERBOSE, "Using ld%d/st%d for the packed shuffle\n",
           params.ldst.num_in, params.ldst.num_out);
    return 0;
}

/**
 * tbl variant of the packed shuffle functions. The tbl indices (and the
 * clear values) are kept in vector registers for the whole call. See
 * shuffle_layout() in uops_impl.h for more details. The function is
 * scheduled for in-order or out-of-order cores depending on `inorder`.
 */
static int compile_shuffle_tbl_aarch64(SwsContext *ctx, const SwsUOp *uop,
                                       int num_out, bool inorder, SwsCompiledOp *out)
{
    const SwsShuffleUOp *par = &uop->par.shuffle;

    SwsAArch64UOpImplParams params = { 0 };
    convert_to_aarch64_impl(uop, 0, &params);
    params.row.num_out = num_out > 1 ? num_out : 0;
    const SwsAArch64UOpFuncs *funcs = aarch64_lookup(&params);
    if (!funcs)
        return AVERROR(ENOTSUP);
    SwsOpFunc func = (SwsOpFunc) funcs->func[inorder];

    const SwsShuffleUOp *ipar = &params.par.shuffle;
    SwsAArch64ShuffleLayout l;
    if (shuffle_layout(ipar->read_size, ipar->write_size, params.block_size,
                       ipar->clear, &l) < 0)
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
    if (params.block_size) {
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
    uint8_t *priv = av_mallocz(ROW_HEADER_SIZE + 16 * (l.num_idx + clear));
    if (!priv)
        return AVERROR(ENOMEM);
    int in_size, out_size;
    shuffle_pixel_sizes(uop, &in_size, &out_size);
    row_header(priv, pixels, in_size, out_size);
    priv += ROW_HEADER_SIZE;
    if (clear) {
        for (int j = 0; j < stride; j++)
            priv[16 * l.num_idx + j] = shuffle[j] < 0 ? clear_vals[j] : 0;
    }
    for (int k = 0; k < l.num_out; k++) {
        uint8_t *idx = priv + 16 * l.idx[k];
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

    *out = (SwsCompiledOp) {
        .func        = func,
        .priv        = priv - ROW_HEADER_SIZE,
        .free        = av_free,
        .slice_align = 1,
        .block_size  = 1, /* whole rows */
        .over_read   = { 0 }, /* partial input vectors are loaded exactly */
        .over_write  = { 0 }, /* partial output vectors are stored exactly */
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };

    return 0;
}

/**
 * Packed shuffle for in-order or out-of-order cores. For in-order cores,
 * the structured load/store variant is used where it applies.
 */
static int compile_shuffle_kind(SwsContext *ctx, const SwsUOp *uop, int num_out,
                                bool inorder, SwsCompiledOp *out)
{
    if (inorder) {
        int ret = compile_shuffle_ldst_aarch64(ctx, uop, num_out, out);
        if (ret != AVERROR(ENOTSUP))
            return ret;
    }
    return compile_shuffle_tbl_aarch64(ctx, uop, num_out, inorder, out);
}

/* Compile for both kinds of cores and choose on each call. */
static int compile_shuffle_per_core(SwsContext *ctx, const SwsUOp *uop,
                                    int num_out, SwsCompiledOp *out)
{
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

    /* Both variants process whole rows (block size 1) */
    ret = compile_dyn(&ooo, &inorder, out);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&inorder);
        ff_sws_compiled_op_unref(&ooo);
        return ret;
    }
    av_log(ctx, AV_LOG_VERBOSE, "Choosing the packed shuffle variant per core\n");
    return 0;
}

/**
 * Packed shuffle fast path. The entire conversion is performed by a single
 * standalone function, chosen by the kinds of cores that the thread may
 * run on (see cores.h); on systems with both kinds, on each call (see
 * compiled_dyn()).
 */
static int compile_shuffle_aarch64(SwsContext *ctx, const SwsUOp *uop,
                                   int num_out, SwsCompiledOp *out)
{
    switch (ff_sws_aarch64_compile_mode()) {
    case SWS_AARCH64_CORES_DYNAMIC:
        return compile_shuffle_per_core(ctx, uop, num_out, out);
    case SWS_AARCH64_CORES_INORDER:
        return compile_shuffle_kind(ctx, uop, num_out, true, out);
    default:
        return compile_shuffle_kind(ctx, uop, num_out, false, out);
    }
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

    ret = compile_dyn(&ooo, &inorder, out);
    if (ret < 0) {
        ff_sws_compiled_op_unref(&inorder);
        ff_sws_compiled_op_unref(&ooo);
        return ret;
    }
    av_log(ctx, AV_LOG_VERBOSE, "Choosing the kernel variants per core\n");
    return 0;
}

/*********************************************************************/
void ff_sws_memset16_neon(uint16_t *dst, uint16_t val, size_t count);
void ff_sws_memset32_neon(uint32_t *dst, uint32_t val, size_t count);

typedef struct MemsetPriv {
    int size;       /* element size in bytes */
    uint32_t value; /* expanded to 32 bits */
} MemsetPriv;

/**
 * SWS_UOP_MEMSET works on entire rows of a single plane, over any number
 * of bytes, so it is compiled with a block size of 1 and without
 * over-write. The dispatcher then always calls it for whole rows (never
 * for a separate tail), and the rows of each slice can be merged into one
 * run of bytes, like in the memcpy backend.
 */
static void process_memset(const SwsOpExec *exec, const void *priv,
                           int bx_start, int y_start, int bx_end, int y_end)
{
    const MemsetPriv *p = priv;
    av_assert1(bx_start == 0 && bx_end == exec->width);

    uint8_t *out = exec->out[0];
    const ptrdiff_t out_stride = exec->out_stride[0];
    size_t bytes = (size_t) bx_end * exec->block_size_out[0];
    int lines = y_end - y_start;
    ff_sws_merge_rows(&out, NULL, out_stride, 0, &bytes, &lines, p->size);

    for (int y = 0; y < lines; y++) {
        switch (p->size) {
        case 1: memset(out, p->value, bytes); break;
        case 2: ff_sws_memset16_neon((uint16_t *) out, p->value, bytes >> 1); break;
        case 4: ff_sws_memset32_neon((uint32_t *) out, p->value, bytes >> 2); break;
        }
        out += out_stride;
    }
}

static int compile_memset_aarch64(SwsContext *ctx, const SwsUOp *uop,
                                  SwsCompiledOp *out)
{
    MemsetPriv *p = av_mallocz(sizeof(*p));
    if (!p)
        return AVERROR(ENOMEM);
    p->size  = ff_sws_pixel_type_size(uop->type);
    p->value = uop->data.vec4[0].u32;

    *out = (SwsCompiledOp) {
        .func        = process_memset,
        .priv        = p,
        .free        = av_free,
        .slice_align = 1,
        .block_size  = 1,
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };

    char name[SWS_UOP_NAME_MAX];
    ff_sws_uop_name(uop, name);
    av_log(ctx, AV_LOG_VERBOSE, "Using aarch64 memset fast path: %s\n", name);
    return 0;
}

/*********************************************************************/
static int compile_uops_aarch64(SwsContext *ctx, const SwsUOpList *uops,
                                SwsCompiledOp *out)
{
    const int cpu_flags = av_get_cpu_flags();
    if (!(cpu_flags & AV_CPU_FLAG_NEON))
        return AVERROR(ENOTSUP);

    if (uops->num_ops == 1 && uops->ops[0].uop == SWS_UOP_MEMSET)
        return compile_memset_aarch64(ctx, &uops->ops[0], out);

    if (uops->num_ops == 1 && uops->ops[0].uop == SWS_UOP_RW_SHUFFLE) {
        const SwsUOp *uop = &uops->ops[0];
        int ret = compile_shuffle_aarch64(ctx, uop, 1, out);
        if (ret >= 0) {
            char name[SWS_UOP_NAME_MAX];
            ff_sws_uop_name(uop, name);
            av_log(ctx, AV_LOG_VERBOSE, "Using aarch64 packed shuffle fast path: %s\n", name);
        }
        return ret;
    }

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
#include "plane_loop.c"

/**
 * Plane loop (see plane_loop.c): one pass, compiled with a block size of 1
 * and no over-write, so that it is called once per slice for whole rows.
 * Each operation is run for all rows of the slice at once (merged into one
 * run of pixels where the strides allow it), one at a time, by a function
 * that processes whole rows (memcpy(), memset() or a whole-row kernel), so
 * that there is no per-block overhead.
 */
typedef struct PlaneOp {
    enum PlaneKind kind;
    int in;                 /* index in SwsOpExec.in, or -1 */
    int out[4];             /* indices in SwsOpExec.out */
    int num_out;
    int in_size, out_size;  /* bytes per pixel */
    uint32_t value;         /* PLANE_MEMSET: value, expanded to 32 bits */
    SwsCompiledOp comp;     /* whole-row kernel, if any */
} PlaneOp;

typedef struct PlanesPriv {
    int num_ops;
    PlaneOp ops[4];
} PlanesPriv;

static void planes_free(void *priv)
{
    PlanesPriv *p = priv;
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
    if (op->kind == PLANE_MEMCPY && op->num_out == 1 && out[0] == in)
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

    for (int y = 0; y < lines; y++) {
        uint8_t *dst = out[0] + y * out_stride[0];
        switch (op->kind) {
        case PLANE_MEMCPY:
            memcpy(dst, in + y * in_stride, pixels * op->out_size);
            break;
        case PLANE_MEMSET:
            switch (op->out_size) {
            case 1: memset(dst, op->value, pixels); break;
            case 2: ff_sws_memset16_neon((uint16_t *) dst, op->value, pixels); break;
            case 4: ff_sws_memset32_neon((uint32_t *) dst, op->value, pixels); break;
            }
            break;
        default:
            av_unreachable("kernels are handled above");
        }
    }
}

static void process_planes(const SwsOpExec *exec, const void *priv,
                           int bx_start, int y_start, int bx_end, int y_end)
{
    const PlanesPriv *p = priv;
    av_assert1(bx_start == 0 && bx_end == exec->width);
    for (int i = 0; i < p->num_ops; i++)
        run_plane_op(&p->ops[i], exec, bx_end, y_end - y_start);
}

/* Compile the whole-row kernel of a copy or shift (see plan_entry_params()) */
static int compile_row_kernel(const PlanePlan *plan, SwsCompiledOp *out)
{
    SwsAArch64UOpImplParams params;
    if (!plan_entry_params(plan, &params))
        return 0;
    const SwsAArch64UOpFuncs *funcs = aarch64_lookup(&params);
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

    *out = (SwsCompiledOp) {
        .func        = (SwsOpFunc) funcs->func[0],
        .priv        = priv,
        .free        = av_free,
        .slice_align = 1,
        .block_size  = 1, /* whole rows */
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };
    return 0;
}

static int compile_planes_aarch64(SwsContext *ctx, const SwsOpList *ops,
                                  SwsUOpFlags flags, SwsCompiledOp *out)
{
    PlanePlan plans[4];
    int num_plans;
    int ret = plan_plane_loop(ctx, ops, flags, plans, &num_plans);
    if (ret < 0)
        return ret;

    PlanesPriv *p = av_mallocz(sizeof(*p));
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
            .value    = plan->value,
        };
        memcpy(op->out, plan->out, sizeof(op->out));

        if (plan->kind == PLANE_SHUFFLE)
            ret = compile_shuffle_aarch64(ctx, &plan->shuffle, plan->num_out, &op->comp);
        else
            ret = compile_row_kernel(plan, &op->comp);
        if (ret < 0)
            goto fail;
        if (op->comp.func) {
            av_assert0(op->comp.block_size == 1 && op->comp.slice_align == 1);
            for (int j = 0; j < 4; j++)
                av_assert0(!op->comp.over_read[j] && !op->comp.over_write[j]);
        }

        static const char *const names[] = { "memcpy", "memset", "shuffle", "shift" };
        av_log(ctx, AV_LOG_VERBOSE, "aarch64 plane loop: in %d -> %d output(s): %s\n",
               op->in, op->num_out, names[op->kind]);
    }

    *out = (SwsCompiledOp) {
        .func        = process_planes,
        .priv        = p,
        .free        = planes_free,
        .slice_align = 1,
        .block_size  = 1,
        .cpu_flags   = AV_CPU_FLAG_NEON,
    };
    return 0;

fail:
    planes_free(p);
    return ret;
}

/*********************************************************************/
static int compile_ops_aarch64(SwsContext *ctx, const SwsOpList *ops,
                               SwsCompiledOp *out)
{
    SwsUOpFlags flags = SWS_UOP_FLAG_PUNNING | SWS_UOP_FLAG_PSHUFB |
                        SWS_UOP_FLAG_MEMSET;
    if (!(ctx->flags & SWS_BITEXACT))
        flags |= SWS_UOP_FLAG_FMA;

    if (av_get_cpu_flags() & AV_CPU_FLAG_NEON) {
        int ret = compile_planes_aarch64(ctx, ops, flags, out);
        if (ret != AVERROR(ENOTSUP))
            return ret;
    }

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
