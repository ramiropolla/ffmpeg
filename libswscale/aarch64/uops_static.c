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

#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif

/**
 * This file is compiled as a standalone build-time tool and must not depend
 * on internal FFmpeg libraries. The necessary utils are redefined below using
 * standard C equivalents.
 */

#define AVUTIL_AVASSERT_H
#define AVUTIL_LOG_H
#define AVUTIL_MACROS_H
#define AVUTIL_MEM_H
#define AV_STRINGIFY(s)         AV_TOSTRING(s)
#define AV_TOSTRING(s) #s
#define av_assert0(cond) do {                                           \
    if (!(cond)) {                                                      \
        fprintf(stderr, "Assertion %s failed at %s:%d\n",               \
               AV_STRINGIFY(cond), __FILE__, __LINE__);                 \
        abort();                                                        \
    }                                                                   \
} while (0)
#define av_malloc(s)     malloc(s)
#define av_mallocz(s)    calloc(1, s)
#define av_realloc(p, s) realloc(p, s)
#define av_strdup(s)     strdup(s)
#define av_free(p)       free(p)
#define FFMAX(a,b) ((a) > (b) ? (a) : (b))
#define FFMIN(a,b) ((a) > (b) ? (b) : (a))
#define FF_ARRAY_ELEMS(a) (sizeof(a) / sizeof((a)[0]))
#define MKTAG(a,b,c,d) ((a) | ((b) << 8) | ((c) << 16) | ((unsigned)(d) << 24))
#define FFALIGN(x, a) (((x)+(a)-1)&~((a)-1))

static void av_freep(void *ptr)
{
    void **pptr = (void **) ptr;
    if (pptr) {
        ptr = *pptr;
        if (ptr)
            free(ptr);
        *pptr = NULL;
    }
}

static void *av_memdup(const void *p, size_t size)
{
    void *ptr = NULL;
    if (p) {
        ptr = av_malloc(size);
        if (ptr)
            memcpy(ptr, p, size);
    }
    return ptr;
}

static int av_popcount(uint32_t x)
{
    x -= (x >> 1) & 0x55555555;
    x = (x & 0x33333333) + ((x >> 2) & 0x33333333);
    x = (x + (x >> 4)) & 0x0F0F0F0F;
    x += x >> 8;
    return (x + (x >> 16)) & 0x3F;
}

#include "libavutil/dynarray.h"

static void *av_dynarray2_add(void **tab_ptr, int *nb_ptr, size_t elem_size,
                              const uint8_t *elem_data)
{
    uint8_t *tab_elem_data = NULL;

    FF_DYNARRAY_ADD(INT_MAX, elem_size, *tab_ptr, *nb_ptr, {
        tab_elem_data = (uint8_t *)*tab_ptr + (*nb_ptr) * elem_size;
        if (elem_data)
            memcpy(tab_elem_data, elem_data, elem_size);
    }, {
        av_freep(tab_ptr);
        *nb_ptr = 0;
    });
    return tab_elem_data;
}

#include "libavutil/bprint.c"

/*********************************************************************/
#include "rasm.c"
#include "rasm_print.c"
#include "uops_impl.h"

/**
 * Implementation parameters for all exported functions. This list is
 * compiled by performing a dummy run of all conversions in sws_ops and
 * collecting all functions that need to be generated. This is achieved
 * by running:
 *   make fate-sws-uops-entries-aarch64 GEN=1
 */
typedef struct SwsAArch64UOpEntry {
    const char *name;
    const char *name_inorder; /* ENTRY_PER_CORE() only (see aarch64/ops.c) */
    SwsAArch64UOpImplParams params;
} SwsAArch64UOpEntry;

static const SwsAArch64UOpEntry uops_entries[] = {
#define ENTRY(fname, ...) { .name = #fname, .params = __VA_ARGS__ },
#define ENTRY_PER_CORE(fname, fname_inorder, ...) \
    { .name = #fname, .name_inorder = #fname_inorder, .params = __VA_ARGS__ },
#include "uops_entries.c"
#undef ENTRY
#undef ENTRY_PER_CORE
    { NULL }
};

#include "uops_asmgen.c"

/* Name of the variant of the function being generated (see s->inorder). */
static const char *entry_name(const SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    return s->inorder ? entry->name_inorder : entry->name;
}

/*********************************************************************/
#define IMPL_PRIV(s) a64op_off(s->impl, AARCH64_IMPL_DATA_OFFSET)

/**
 * Set node where the continuation address will be loaded and impl will
 * be incremented. This should be done right after impl->priv has been
 * used.
 */
static void asmgen_set_load_cont_node(SwsAArch64Context *s)
{
    RasmContext *r = s->rctx;
    s->load_cont_node = rasm_get_current_node(r);
}

/*********************************************************************/
/* SWS_UOP_READ_BIT:    fractional read (1 bit) from single plane */
/* SWS_UOP_READ_NIBBLE: fractional read (4 bits) from single plane */
/* SWS_UOP_READ_PACKED: simple packed byte-aligned read */
/* SWS_UOP_READ_PLANAR: simple planar byte-aligned read */

static void asmgen_setup_read_bit(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                  SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    AArch64VecViews shift_vec   = a64op_vec_views(regs->vk[0]);
    AArch64VecViews bitmask_vec = a64op_vec_views(regs->vk[1]);

    rasm_annotate_next(r, "v128 shift_vec = impl->priv.v128;");
    i_ldr(r, shift_vec.q, IMPL_PRIV(s));
    asmgen_set_load_cont_node(s);
    if (p->block_size == 16) {
        i_movi(r, bitmask_vec.b16, IMM(1));                 CMT("v128 bitmask_vec = {1 <repeats 16 times>};");
    } else {
        i_movi(r, bitmask_vec.b8,  IMM(1));                 CMT("v128 bitmask_vec = {1 <repeats 8 times>, 0 <repeats 8 times>};");
    }
}

static void asmgen_setup_read_nibble(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                     SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    AArch64VecViews nibble_mask = a64op_vec_views(regs->vk[0]);

    rasm_annotate_next(r, "v128 nibble_mask = {0xf <repeats 8 times>, 0x0 <repeats 8 times>};");
    i_movi(r, nibble_mask.b8, IMM(0x0f));
}

static void asmgen_setup_write_bit(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                   SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    AArch64VecViews shift_vec = a64op_vec_views(regs->vk[0]);

    rasm_annotate_next(r, "v128 shift_vec = impl->priv.v128;");
    i_ldr(r, shift_vec.q, IMPL_PRIV(s));
    asmgen_set_load_cont_node(s);
}

static void asmgen_setup_unpack(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    RasmOp *vmask = regs->vk;
    uint32_t mask_val[4] = { 0 };

    /* Generate masks. */
    LOOP_MASK(p, i) {
        uint32_t val = (1u << p->par.pack.pattern[i]) - 1;
        for (int j = 0; j < 4; j++) {
            if (mask_val[j] == val) {
                mask_val[i] = mask_val[j];
                vmask[i] = vmask[j];
                break;
            }
        }
        if (!mask_val[i]) {
            /**
             * All-one values greater than 0xff can be generated using the
             * shifting ones variant of movi.
             */
            const int shift = (val > 0xffff) ? 16 : (val > 0xff) ? 8 : 0;
            RasmOp imm = shift ? IMM_MSL(val >> shift, shift) : IMM(val);
            i_movi(r, vmask[i], imm);               CMTF("vmask%u = 0x%x;", p->par.pack.pattern[i], val);
            mask_val[i] = val;
            vmask[i] = v_16b(vmask[i]);
        }
    }
}

static void asmgen_setup_clear(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                               SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    RasmOp *vk = regs->vk;

    /**
     * TODO
     * - pack elements in impl->priv and perform smaller loads
     * - if only 1 element and not vh, load directly with ld1r
     */

    bool load_priv = false;
    LOOP_MASK(p, i) {
        if (!((p->par.clear.zero | p->par.clear.one) & SWS_COMP(i)))
            load_priv = true;
    }
    if (load_priv) {
        i_ldr(r, v_q(vk[0]), IMPL_PRIV(s));         CMT("v128 clear_vec = impl->priv.v128;");
        asmgen_set_load_cont_node(s);
    }
}

/**
 * The second source register in the 16-bit by-element variants of multiplication
 * instructions is restricted to v0-v15, so we update vk to that range.
 */
static void setup_by_element_vk(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                SwsAArch64UOpRegs *regs, int num_vregs)
{
    if (p->type != SWS_PIXEL_U16)
        return;
    av_assert0(num_vregs <= 1);
    regs->vk[0] = a64op_make_vec(8, s->el_count, s->el_size);
}

static void asmgen_setup_vec4_by_element(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                         SwsAArch64UOpRegs *regs, const char *name)
{
    RasmContext *r = s->rctx;
    RasmOp *vk = regs->vk;

    /* Load priv data. */
    setup_by_element_vk(s, p, regs, 1);
    RasmOp vec = vk[0];
    int count = ff_sws_vec4_count(&p->par.vec4, p->mask);
    av_assert0(count && !p->par.vec4.zero);

    size_t size = count * ff_sws_pixel_type_size(p->type);
    size = size <= 2 ? 2 :
           size <= 4 ? 4 :
           size <= 8 ? 8 : 16;
    i_ldr(r, a64op_scalar(vec, size), IMPL_PRIV(s));                CMTF("v%s = impl->priv[0];", name);
    asmgen_set_load_cont_node(s);

    /* Update vk for asmgen. */
    LOOP_MASK(p, i) {
        vk[i] = a64op_elem(vec, p->par.vec4.indices[i]);
    }
}

static void asmgen_setup_vec4(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                              SwsAArch64UOpRegs *regs, const char *name)
{
    RasmContext *r = s->rctx;
    RasmOp *vk = regs->vk;

    /* Load priv data. */
    int count = ff_sws_vec4_count(&p->par.vec4, p->mask);
    if (count) {
        char vname[16];
        snprintf(vname, sizeof(vname), "v%s", name);
        load_regs(s, count, 16,
                  vname, vk,
                  "impl->priv", s->impl, AARCH64_IMPL_DATA_OFFSET);
        asmgen_set_load_cont_node(s);
    }

    /* Load zero vector. */
    if (p->par.vec4.zero) {
        i_movi(r, vk[count], IMM(0));                               CMTF("%s = 0;", VEC4_NAME(p, name, 0));
    }

    /* Update vk for asmgen. */
    RasmOp orig_vk[4];
    memcpy(orig_vk, vk, sizeof(orig_vk));
    LOOP_MASK(p, i) {
        if (p->par.vec4.zero & SWS_COMP(i)) {
            vk[i] = vk[count];
        } else {
            vk[i] = orig_vk[p->par.vec4.indices[i]];
        }
    }
}

static void asmgen_setup_add(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                             SwsAArch64UOpRegs *regs)
{
    asmgen_setup_vec4(s, p, regs, "add");
}

static void asmgen_setup_min(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                             SwsAArch64UOpRegs *regs)
{
    asmgen_setup_vec4(s, p, regs, "min");
}

static void asmgen_setup_max(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                             SwsAArch64UOpRegs *regs)
{
    asmgen_setup_vec4(s, p, regs, "max");
}

static void asmgen_setup_mul(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                             SwsAArch64UOpRegs *regs)
{
    if (mul_by_element(p->type)) {
        asmgen_setup_vec4_by_element(s, p, regs, "mul");
    } else {
        asmgen_setup_vec4(s, p, regs, "mul");
    }
}

static void asmgen_setup_linear(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    RasmOp *sl = regs->sl;
    RasmOp *sh = regs->sh;
    RasmOp *vc = regs->vk;
    RasmOp *vt = regs->vt;

    /**
     * Integer mul/mla by element does not exist for 8-bit elements.
     * For this type, the coefficients used as multiplication operands
     * are broadcast into full temp vectors instead. Temp vectors 8-11
     * are otherwise only used by the floating-point fmul+fadd path, so
     * they are free for integer types.
     */
    if (p->type == SWS_PIXEL_U8)
        vc = &vt[8];

    /* Preload coefficients from impl->priv. */
    const int num_vregs = linear_num_vregs(p);
    setup_by_element_vk(s, p, regs, num_vregs);
    av_assert0(num_vregs <= 4);
    load_regs(s, num_vregs, s->vec_size,
              "vcoeff", vc,
              "impl->priv", s->impl, AARCH64_IMPL_DATA_OFFSET);
    asmgen_set_load_cont_node(s);

    const uint32_t coeff_mask = linear_coeff_mask(p);
    const int nelems = linear_vreg_nelems(p->type);

    /* Populate operands matrix from packed data into linear_vcoeff matrix. */
    int i_coeff = 0;
    LOOP_MASK(p, i) {
        for (int j = 0; j < 5; j++) {
            bool is_offset = (j == 0);
            int src_j = is_offset ? 4 : (j - 1);
            if (p->par.lin.zero & SWS_MASK(i, src_j))
                continue;
            RasmOp vcoeff = rasm_op_none();
            if (!is_offset && (coeff_mask & SWS_MASK(i, src_j))) {
                uint8_t vc_i = i_coeff / nelems;
                if (nelems == 1) {
                    vcoeff = vc[vc_i];
                } else {
                    uint8_t vc_j = i_coeff & (nelems - 1);
                    vcoeff = a64op_elem(vc[vc_i], vc_j);
                }
                i_coeff++;
            }
            regs->linear_vcoeff[i][j] = vcoeff;
        }
    }

    /**
     * Compute mask for rows that must be saved before being overwritten,
     * following the order in which asmgen_uop_linear() emits the terms:
     * row by row, or round-robin by term index across rows if interleaved.
     * Each row writes its output register with its first term.
     */
    SwsCompMask save_mask = 0;
    bool overwritten[4] = {
        !(p->par.lin.zero & SWS_MASK_OFF(0)),
        !(p->par.lin.zero & SWS_MASK_OFF(1)),
        !(p->par.lin.zero & SWS_MASK_OFF(2)),
        !(p->par.lin.zero & SWS_MASK_OFF(3)),
    };
    const bool interleaved = linear_interleaved(p, s->inorder);
    for (int t = 0; t < (interleaved ? 5 : 1); t++) {
        LOOP_MASK(p, i) {
            int n = 0;
            for (int j = 0; j < 5; j++) {
                bool is_offset = (j == 0);
                int src_j = is_offset ? 4 : (j - 1);
                if (p->par.lin.zero & SWS_MASK(i, src_j))
                    continue;
                if (interleaved && n++ != t)
                    continue;
                if (!is_offset && overwritten[src_j])
                    save_mask |= SWS_COMP(src_j);
                overwritten[i] = true;
            }
        }
    }

    /**
     * Save rows that need to be used as input after they have been already
     * written to.
     */
    RasmOp *tl = &vt[0];
    RasmOp *th = &vt[4];
    LOOP      (save_mask, i) { i_mov16b(r, tl[i], sl[i]);  CMTF("vsrcl[%u] = vl[%u];", i, i); }
    LOOP_VH(s, save_mask, i) { i_mov16b(r, th[i], sh[i]);  CMTF("vsrch[%u] = vh[%u];", i, i); }
    LOOP      (save_mask, i) { sl[i] = tl[i]; }
    LOOP_VH(s, save_mask, i) { sh[i] = th[i]; }

    /* Load offsets directly into destination vectors. */
    int count = linear_num_offsets(p);
    if (count) {
        RasmOp dl[4];
        RasmOp dh[4];
        int offset_i = 0;
        LOOP_MASK(p, i) {
            if (p->par.lin.zero & SWS_MASK_OFF(i))
                continue;
            dl[offset_i] = regs->dl[i];
            dh[offset_i] = regs->dh[i];
            offset_i++;
        }
        const int offset = AARCH64_IMPL_DATA_OFFSET + 16 * linear_num_vregs(p);
        load_regs(s, count, 16, "vl", dl, "offset", s->impl, offset);
        if (s->use_vh)
            load_regs(s, count, 16, "vh", dh, "offset", s->impl, offset);
        asmgen_set_load_cont_node(s);
    }
}

static void asmgen_setup_dither(SwsAArch64Context *s, const SwsAArch64UOpImplParams *p,
                                SwsAArch64UOpRegs *regs)
{
    RasmContext *r = s->rctx;
    RasmOp src_ptr = s->tmp0;

    regs->dither_ptr = src_ptr;
    i_ldr(r, src_ptr, IMPL_PRIV(s));                        CMT("void *ptr = impl->priv.ptr;");
    asmgen_set_load_cont_node(s);
}

/*********************************************************************/
/**
 * Register assignment for CPS functions.
 *
 * The entry point of the SwsOpFunc is the `process` function. The
 * first kernel function is called from `process`, and subsequent
 * kernel functions are chained by directly branching to the next uop,
 * using a continuation-passing style design. The last uop must be a
 * write uop, which returns from the call to the `process` function.
 *
 * The GPRs used by the entire call-chain are listed below.
 *
 * Function arguments are passed in r0-r5. After the parameters from
 * `exec` have been read, r0 is reused to branch to the continuation
 * functions. After the original parameters from `impl` have been
 * computed, r1 is reused as the `impl` pointer for each uop.
 *
 * Loop iterators are r6 for `bx` and r3 for `y`, reused from
 * `y_start`, which doesn't need to be preserved.
 *
 * The intra-procedure-call temporary registers (r16 and r17) are used
 * as scratch registers. They may be used by call veneers and PLT code
 * inserted by the linker, so we cannot expect them to persist across
 * branches between functions.
 *
 * The Platform Register (r18) is not used.
 *
 * The read/write data pointers and padding values first use up the
 * remaining free caller-saved registers, and only then are the
 * callee-saved registers (r19-r29) used.
 *
 * The Link Register (r30) is used when calling the first kernel, so it
 * must be saved.
 */

static const int rw_gprs[] = {
     9, 10, 11, 12,
    13, 14, 15, 19,
    20, 21, 22, 23,
    24, 25, 26, 27,
};

static void asmgen_common_frame(SwsAArch64Context *s, SwsCompMask imask, SwsCompMask omask)
{
    /* Loop iterator variables. */
    s->bx        = a64op_gpw(6);
    s->y         = a64op_gpw(3);    /* Reused from SwsOpFunc.y_start argument. */

    /* Scratch registers. */
    s->tmp0      = a64op_gpx(16);   /* IP0 */
    s->tmp1      = a64op_gpx(17);   /* IP1 */

    /* Read/Write data pointers. */
    LOOP(imask, i) { s->in [i] = a64op_gpx(rw_gprs[(i * 4) + 0]); }
    LOOP(omask, i) { s->out[i] = a64op_gpx(rw_gprs[(i * 4) + 1]); }
}

static void asmgen_process_frame(SwsAArch64Context *s, SwsCompMask imask, SwsCompMask omask)
{
    asmgen_common_frame(s, imask, omask);

    /* SwsOpFunc arguments. */
    s->exec      = a64op_gpx(0);    // const SwsOpExec *exec
    s->impl      = a64op_gpx(1);    // const void *priv
    s->bx_start  = a64op_gpw(2);    // int bx_start
    s->y_start   = a64op_gpw(3);    // int y_start
    s->bx_end    = a64op_gpw(4);    // int bx_end
    s->y_end     = a64op_gpw(5);    // int y_end

    /* CPS-related variables. */
    s->op0_func  = a64op_gpx(7);
    s->op0_impl  = a64op_gpx(8);

    /* Read/Write data pointer padding. */
    LOOP(imask, i) { s->in_bump [i] = a64op_gpx(rw_gprs[(i * 4) + 2]); }
    LOOP(omask, i) { s->out_bump[i] = a64op_gpx(rw_gprs[(i * 4) + 3]); }
}

static void asmgen_uop_frame(SwsAArch64Context *s, SwsCompMask imask, SwsCompMask omask)
{
    asmgen_common_frame(s, imask, omask);

    /* CPS-related variables. */
    s->cont      = a64op_gpx(0);    /* Reused from SwsOpFunc.exec argument. */
    s->impl      = a64op_gpx(1);    /* Same as SwsOpFunc.impl argument. */
}

/*********************************************************************/
/* Vector register assignment. */
static void init_vectors_cps(SwsAArch64Context *s, SwsAArch64UOpRegs *regs)
{
    regs->sl[ 0] = a64op_vec( 0);
    regs->sl[ 1] = a64op_vec( 1);
    regs->sl[ 2] = a64op_vec( 2);
    regs->sl[ 3] = a64op_vec( 3);
    regs->sh[ 0] = a64op_vec( 4);
    regs->sh[ 1] = a64op_vec( 5);
    regs->sh[ 2] = a64op_vec( 6);
    regs->sh[ 3] = a64op_vec( 7);
    regs->dl[ 0] = a64op_vec( 0);
    regs->dl[ 1] = a64op_vec( 1);
    regs->dl[ 2] = a64op_vec( 2);
    regs->dl[ 3] = a64op_vec( 3);
    regs->dh[ 0] = a64op_vec( 4);
    regs->dh[ 1] = a64op_vec( 5);
    regs->dh[ 2] = a64op_vec( 6);
    regs->dh[ 3] = a64op_vec( 7);
    regs->vt[ 0] = a64op_vec(16);
    regs->vt[ 1] = a64op_vec(17);
    regs->vt[ 2] = a64op_vec(18);
    regs->vt[ 3] = a64op_vec(19);
    regs->vt[ 4] = a64op_vec(20);
    regs->vt[ 5] = a64op_vec(21);
    regs->vt[ 6] = a64op_vec(22);
    regs->vt[ 7] = a64op_vec(23);
    regs->vt[ 8] = a64op_vec(24);
    regs->vt[ 9] = a64op_vec(25);
    regs->vt[10] = a64op_vec(26);
    regs->vt[11] = a64op_vec(27);
    regs->vk[ 0] = a64op_vec(28);
    regs->vk[ 1] = a64op_vec(29);
    regs->vk[ 2] = a64op_vec(30);
    regs->vk[ 3] = a64op_vec(31);
}

/*********************************************************************/
static void asmgen_process_cps(SwsAArch64Context *s, SwsCompMask mask)
{
    RasmContext *r = s->rctx;
    char func_name[128];

    snprintf(func_name, sizeof(func_name), "ff_sws_process_%04x_neon", nibble_mask(mask));
    rasm_func_begin(r, func_name, true, false);
    asmgen_process_frame(s, mask, mask);

    s->extra_regs_count = 0;
    s->extra_regs[s->extra_regs_count++] = a64op_lr();
    s->extra_regs[s->extra_regs_count++] = a64op_vecd(8);

    asmgen_process(s, mask, mask);

    /* Load values from impl. */
    rasm_set_current_node(r, s->setup);
    RasmOp impl_func = a64op_off(s->impl, offsetof_impl_func);
    i_ldr(r, s->op0_func, impl_func);                   CMT("SwsFuncPtr op0_func = impl->func;");
    i_mov(r, s->op0_impl, s->impl);                     CMT("SwsOpImpl *op0_impl = impl;");

    /* Reset impl and call first kernel. */
    rasm_set_current_node(r, s->loop);
    i_mov(r, s->impl, s->op0_impl);                     CMT("impl = op0_impl;");
    i_blr(r, s->op0_func);                              CMT("op0_func();");
}

/*********************************************************************/
/* Whole-row kernels (see SwsAArch64RowHeader) */

/**
 * Generate the frame of a whole-row kernel with one input and `nout`
 * outputs. The caller inserts the code that processes one block (and
 * increments the data pointers by one block) at s->loop and at
 * s->loop_small, and the setup code at s->setup.
 *
 * Each row of bx_end - bx_start pixels is processed in blocks of
 * `block` pixels. The pixels after the last whole block are processed by
 * stepping the pointers back and running one more block, which ends at the
 * end of the row and rewrites some output pixels with the same values. A
 * row narrower than one block is copied into a buffer on the stack, one
 * byte at a time, processed there, and copied back.
 */
static void asmgen_row_process(SwsAArch64Context *s, int nout,
                               int in_bytes, int out_bytes)
{
    RasmContext *r = s->rctx;
    const SwsCompMask omask = SWS_COMP_ELEMS(nout);

    RasmOp width    = a64op_gpx(6);
    RasmOp left     = a64op_gpx(7);
    RasmOp block    = a64op_gpx(8);
    RasmOp in_size  = a64op_gpx(2);  /* reused from bx_start */
    RasmOp out_size = a64op_gpx(4);  /* reused from bx_end */
    RasmOp tmp0     = s->tmp0;
    RasmOp tmp1     = s->tmp1;
    RasmOp wbyte    = a64op_gpw(13);
    RasmOp sp       = a64op_sp();

    /* Stack buffer for rows narrower than one block */
    const int in_buf  = 0;
    const int out_buf = FFALIGN(in_bytes, 16);
    const int saved   = out_buf + FFALIGN(out_bytes, 16);
    const int frame   = saved + FFALIGN(8 * (nout + 1), 16);

    RasmOp saved_regs[MAX_SAVED_REGS];
    unsigned nsaved = clobbered_regs(s, SWS_COMP_ELEMS(1), omask, saved_regs);
    if (nsaved)
        asmgen_prologue(s, saved_regs, nsaved);

    load_regs_mask(s, SWS_COMP_ELEMS(1), sizeof(uint8_t *), "in", s->in, "exec->in", s->exec, offsetof_exec_in);
    load_regs_mask(s, omask, sizeof(uint8_t *), "out", s->out, "exec->out", s->exec, offsetof_exec_out);
    load_regs_mask(s, SWS_COMP_ELEMS(1), sizeof(uint8_t *), "in_bump", s->in_bump, "exec->in_bump", s->exec, offsetof_exec_in_bump);
    load_regs_mask(s, omask, sizeof(uint8_t *), "out_bump", s->out_bump, "exec->out_bump", s->exec, offsetof_exec_out_bump);

    i_sub(r, a64op_w(width), a64op_w(s->bx_end), a64op_w(s->bx_start));
    CMT("width = bx_end - bx_start;");
    i_ldp(r, a64op_w(block), a64op_w(in_size), a64op_base(s->impl));
    CMT("block = priv->block; in_size = priv->in_size;");
    i_ldr(r, a64op_w(out_size), a64op_off(s->impl, 8));
    CMT("out_size = priv->out_size;");
    s->setup = rasm_get_current_node(r);

    const int row      = rasm_new_label(r, NULL);
    const int next     = rasm_new_label(r, NULL);
    const int row_end  = rasm_new_label(r, NULL);
    const int small    = rasm_new_label(r, NULL);
    const int copy_in  = rasm_new_label(r, NULL);

    rasm_add_label(r, row);                             CMT("row:");
    i_subs(r, left, width, block);                      CMT("left = width - block;");
    i_blo (r, small);                                   CMT("if (width < block) goto small;");

    rasm_add_label(r, next);                            CMT("next:");
    s->loop = rasm_get_current_node(r);
    i_subs(r, left, left, block);                       CMT("left -= block;");
    i_bhs (r, next);                                    CMT("if (left >= 0) goto next;");
    i_add (r, left, left, block);                       CMT("left += block; /* remaining pixels */");
    i_cmp (r, left, IMM(0));
    i_beq (r, row_end);                                 CMT("if (!left) goto row_end;");
    i_sub (r, tmp0, block, left);                       CMT("back = block - left;");
    i_mul (r, tmp1, tmp0, in_size);
    i_sub (r, s->in[0], s->in[0], tmp1);                CMT("in[0] -= back * in_size;");
    i_mul (r, tmp1, tmp0, out_size);
    LOOP(omask, i) { i_sub(r, s->out[i], s->out[i], tmp1); CMTF("out[%d] -= back * out_size;", i); }
    i_mov (r, left, IMM(0));                            CMT("left = 0; /* one more block */");
    i_b   (r, rasm_op_label(next));                     CMT("goto next;");

    rasm_add_label(r, row_end);                         CMT("row_end:");
    i_add(r, s->in[0], s->in[0], s->in_bump[0]);        CMT("in[0] += in_bump[0];");
    LOOP(omask, i) { i_add(r, s->out[i], s->out[i], s->out_bump[i]); CMTF("out[%d] += out_bump[%d];", i, i); }
    i_add(r, s->y, s->y, IMM(1));                       CMT("y += 1;");
    i_cmp(r, s->y, s->y_end);                           CMT("if (y != y_end)");
    i_bne(r, row);                                      CMT("    goto row;");
    if (nsaved)
        asmgen_epilogue(s, saved_regs, nsaved);
    i_ret(r);

    /* Row narrower than one block */
    rasm_add_label(r, small);                           CMT("small:");
    i_sub(r, sp, sp, IMM(frame));
    i_mul(r, tmp0, width, in_size);                     CMT("bytes = width * in_size;");
    i_add(r, tmp1, sp, IMM(in_buf));
    rasm_add_label(r, copy_in);                         CMT("copy_in:");
    i_ldrb(r, wbyte, a64op_post(s->in[0], 1));
    i_strb(r, wbyte, a64op_post(tmp1, 1));
    i_subs(r, tmp0, tmp0, IMM(1));
    i_bne (r, copy_in);
    i_str(r, s->in[0], a64op_off(sp, saved));           CMT("save end of input row");
    LOOP(omask, i) { i_str(r, s->out[i], a64op_off(sp, saved + 8 * (i + 1))); CMTF("save out[%d]", i); }
    i_add(r, s->in[0], sp, IMM(in_buf));
    LOOP(omask, i) { i_add(r, s->out[i], sp, IMM(out_buf)); }
    s->loop_small = rasm_get_current_node(r);
    i_ldr(r, s->in[0], a64op_off(sp, saved));           CMT("restore in[0]");
    LOOP(omask, i) {
        const int copy_out = rasm_new_label(r, NULL);
        i_ldr(r, s->out[i], a64op_off(sp, saved + 8 * (i + 1))); CMTF("restore out[%d]", i);
        i_mul(r, tmp0, width, out_size);                CMT("bytes = width * out_size;");
        i_add(r, tmp1, sp, IMM(out_buf));
        rasm_add_label(r, copy_out);
        i_ldrb(r, wbyte, a64op_post(tmp1, 1));
        i_strb(r, wbyte, a64op_post(s->out[i], 1));
        i_subs(r, tmp0, tmp0, IMM(1));
        i_bne (r, copy_out);
    }
    i_add(r, sp, sp, IMM(frame));
    i_b  (r, rasm_op_label(row_end));                   CMT("goto row_end;");
}

/*********************************************************************/
/* SWS_UOP_RW_SHUFFLE: packed shuffle (standalone function) */

static RasmOp veclist_n(const RasmOp *v, int n)
{
    switch (n) {
    case 1: return vv_1(v[0]);
    case 2: return vv_2(v[0], v[1]);
    case 3: return vv_3(v[0], v[1], v[2]);
    case 4: return vv_4(v[0], v[1], v[2], v[3]);
    }
    av_assert0(0);
    return OPN;
}

/**
 * Store the first `rem` (1-15) bytes of vector register v exactly, in
 * pieces of 8, 4, 2, and 1 bytes. Pieces that are not at the start of the
 * register are first moved to vtmp with dup.
 */
static void shuffle_store_partial(SwsAArch64Context *s, RasmOp ptr, RasmOp v,
                                  RasmOp vtmp, int rem)
{
    RasmContext *r = s->rctx;
    int offset = 0;
    for (int size = 8; size > 0; size >>= 1) {
        if (!(rem & size))
            continue;
        RasmOp src = v;
        if (offset) {
            RasmOp el = a64op_elem(a64op_make_vec(a64op_vec_n(v), 0, size), offset / size);
            i_dup(r, a64op_make_vec(a64op_vec_n(vtmp), 16 / size, size), el);
            src = vtmp;
        }
        i_str(r, a64op_make_vec(a64op_vec_n(src), 0, size), a64op_post(ptr, size));
        offset += size;
    }
}

/**
 * The input and output vector registers are loaded and stored with ldp/ldr
 * (stp/str), and the pointers are incremented either with post-increment
 * on each load/store (`inorder`, best on Cortex-A55), or with offsets from
 * the same base followed by a single add (best on Cortex-A76).
 */
static void shuffle_load(SwsAArch64Context *s, bool inorder, RasmOp ptr,
                         const RasmOp *v, int n, int bytes)
{
    RasmContext *r = s->rctx;
    const int rem = bytes & 15;
    av_assert0(!(rem & (rem - 1))); /* see shuffle_layout() */
    const int last_size = rem ? rem : 16;
    const RasmOp vlast = a64op_make_vec(a64op_vec_n(v[n - 1]), 0, last_size);

    if (inorder) {
        for (int i = 0; i < n; i += 2) {
            const int left = bytes - 16 * i; /* remaining pointer increment */
            if (i + 1 < n && (i + 2 < n || last_size == 16)) {
                /* ldp post-index immediates must be multiples of 16 */
                i_ldp(r, v_q(v[i]), v_q(v[i + 1]), a64op_post(ptr, 32));
            } else if (i + 1 < n) {
                i_ldr(r, v_q(v[i]), a64op_post(ptr, 16));
                i_ldr(r, vlast, a64op_post(ptr, left - 16));
            } else {
                i_ldr(r, vlast, a64op_post(ptr, left));
            }
        }
    } else {
        for (int i = 0; i < n; i += 2) {
            if (i + 1 < n && (i + 2 < n || last_size == 16)) {
                i_ldp(r, v_q(v[i]), v_q(v[i + 1]), a64op_off(ptr, 16 * i));
            } else if (i + 1 < n) {
                i_ldr(r, v_q(v[i]), a64op_off(ptr, 16 * i));
                i_ldr(r, vlast, a64op_off(ptr, 16 * (i + 1)));
            } else {
                i_ldr(r, vlast, a64op_off(ptr, 16 * i));
            }
        }
        i_add(r, ptr, ptr, IMM(bytes));
    }
}

/**
 * Store one or two whole vector registers at `offset` from the block start
 * (see shuffle_load()).
 */
static void shuffle_store(SwsAArch64Context *s, bool inorder, RasmOp ptr,
                          const RasmOp *v, int n, int offset)
{
    RasmContext *r = s->rctx;

    if (inorder) {
        if (n == 2)
            i_stp(r, v_q(v[0]), v_q(v[1]), a64op_post(ptr, 32));
        else
            i_str(r, v_q(v[0]), a64op_post(ptr, 16));
    } else {
        if (n == 2)
            i_stp(r, v_q(v[0]), v_q(v[1]), a64op_off(ptr, offset));
        else
            i_str(r, v_q(v[0]), a64op_off(ptr, offset));
    }
}

static void asmgen_shuffle(SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    const SwsAArch64UOpImplParams *p = &entry->params;
    const SwsShuffleUOp *par = &p->par.shuffle;
    const int nout = row_num_out(p);
    RasmContext *r = s->rctx;

    SwsAArch64ShuffleLayout l;
    const bool clear = par->clear;
    av_assert0(shuffle_layout(par->read_size, par->write_size, p->block_size,
                              clear, &l) == 0);

    /**
     * Register assignment: without clear values, inputs from v0 (tbl
     * needs consecutive table registers), tbl indices from v16 (in the
     * same order as in priv), and outputs in the remaining registers of
     * v0-v7 and v16-v31. With clear values, the table slots (inputs and
     * clear value copies) from v16, followed by the tbl indices (in the
     * same order as in priv) and the outputs in the remaining registers of
     * v16-v31 and v0-v7. The clear values are loaded from priv into the
     * first clear value slot. Either way, d8-d15 never need to be saved.
     */
    av_assert0(l.num_in <= 8 && l.num_out <= 8);
    av_assert0(l.num_slots + l.num_idx + l.num_out <= 24);

    int free_regs[24];
    int num_free = 0;
    if (!clear) {
        for (int i = l.num_in; i < 8; i++)
            free_regs[num_free++] = i;
        for (int i = 16 + l.num_idx; i < 32; i++)
            free_regs[num_free++] = i;
    } else {
        for (int i = 16 + l.num_slots; i < 32; i++)
            free_regs[num_free++] = i;
        for (int i = 0; i < 8; i++)
            free_regs[num_free++] = i;
    }

    RasmOp vslot[16];
    RasmOp vin[8];
    RasmOp vout[8];
    RasmOp vconst[9];
    const int slot_base = clear ? 16 : 0;
    for (int i = 0; i < l.num_slots; i++)
        vslot[i] = a64op_vec16b(slot_base + i);
    for (int i = 0; i < l.num_in; i++)
        vin[i] = vslot[shuffle_slot(l.clr_tbl, i)];
    int next = 0;
    for (int i = 0; i < l.num_idx; i++)
        vconst[i] = clear ? a64op_vec16b(free_regs[next++]) : a64op_vec16b(16 + i);
    for (int i = 0; i < l.num_out; i++)
        vout[i] = a64op_vec16b(free_regs[next++]);
    const RasmOp *vidx = vconst;

    int first_clr = -1;
    for (int n = 0; clear && n < l.num_slots; n++) {
        if (shuffle_slot_is_clr(l.clr_tbl, n)) {
            first_clr = n;
            break;
        }
    }
    if (clear)
        vconst[l.num_idx] = vslot[first_clr];
    const int num_load = l.num_idx + clear;

    rasm_func_begin(r, entry_name(s, entry), true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));

    s->extra_regs_count = 0;
    asmgen_row_process(s, nout, l.in_bytes, l.out_bytes);

    /* Load tbl indices and the clear values from priv. */
    rasm_set_current_node(r, s->setup);
    load_regs(s, num_load, 16,
              "vconst", vconst,
              "priv", s->impl, ROW_HEADER_SIZE);
    for (int n = first_clr + 1; clear && n < l.num_slots; n++) {
        if (shuffle_slot_is_clr(l.clr_tbl, n)) {
            i_mov(r, vslot[n], vslot[first_clr]);
            CMTF("vslot[%d] = vslot[%d];", n, first_clr);
        }
    }

    /* Shuffle one block (in the main loop, and for narrow rows). */
    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);

        /**
         * On out-of-order cores, prefetch the input when each iteration reads at
         * least a whole cache line. When the output streams to DRAM, the loop is
         * fast enough to issue its loads ahead of the hardware prefetcher
         * (measured on Cortex-A76). Kernels that read less would prefetch each
         * line more than once, which costs more than it gains in cache.
         */
        if (!b && !s->inorder && l.in_bytes >= 64) {
            for (int i = 0; i < l.in_bytes; i += 64) {
                i_prfm(r, a64prf_pldl1strm(), a64op_off(s->in[0], SHUFFLE_PRFM_DIST + i));
                CMTF("prefetch input + %d", SHUFFLE_PRFM_DIST + i);
            }
        }
        shuffle_load(s, s->inorder, s->in[0], vin, l.num_in, l.in_bytes);
        CMTF("read %d bytes", l.in_bytes);

        /* Compute vout[j] */
#define SHUFFLE_TBL(j) do {                                                                   \
            if (!clear) {                                                                     \
                i_tbl(r, vout[j], veclist_n(&vin[l.lo[j]], l.tnum[j]), vidx[l.idx[j]]);       \
                CMTF("vout[%d] = tbl(vin[%d..%d], vidx[%d]);", j, l.lo[j], l.hi[j], l.idx[j]); \
            } else {                                                                          \
                i_tbl(r, vout[j], veclist_n(&vslot[l.tlo[j]], l.tnum[j]), vidx[l.idx[j]]);     \
                CMTF("vout[%d] = tbl(vslot[%d..%d], vidx[%d]);", j, l.tlo[j],                  \
                     l.tlo[j] + l.tnum[j] - 1, l.idx[j]);                                     \
            }                                                                                 \
        } while (0)

        /**
         * Store vout[k..k+n-1] (n <= 2) to ptr, never past the end of the
         * output of this iteration. All tbl instructions of these vectors
         * have been emitted, so an input vector register can be used as a
         * temporary.
         */
        const int full = l.out_bytes >> 4;
#define SHUFFLE_STORE(ptr, k, n) do {                                                         \
            const int num_full = FFMIN(n, full - (k));                                        \
            if (num_full)                                                                     \
                shuffle_store(s, s->inorder, ptr, &vout[k], num_full, 16 * (k));              \
            if (num_full < (n)) {                                                             \
                if (!s->inorder)                                                              \
                    i_add(r, ptr, ptr, IMM(16 * full));                                       \
                shuffle_store_partial(s, ptr, vout[full], vin[0], l.out_bytes & 15);          \
            }                                                                                 \
        } while (0)

        if (nout == 1) {
            /**
             * Store each pair of output vector registers right after
             * computing it. Storing all of them at the end of the iteration
             * can drop Cortex-A55 out of write streaming mode, depending on
             * the output alignment.
             */
            for (int k = 0; k < l.num_out; k += 2) {
                const int n = FFMIN(2, l.num_out - k);
                for (int j = k; j < k + n; j++)
                    SHUFFLE_TBL(j);
                SHUFFLE_STORE(s->out[0], k, n);
            }
        } else {
            /**
             * With several outputs, store the whole block of each output
             * at once: alternating 32-byte pieces between the outputs is
             * several times slower (Cortex-A55 and Cortex-A76).
             */
            for (int j = 0; j < l.num_out; j++)
                SHUFFLE_TBL(j);
            for (int o = 0; o < nout; o++) {
                for (int k = 0; k < l.num_out; k += 2)
                    SHUFFLE_STORE(s->out[o], k, FFMIN(2, l.num_out - k));
            }
        }
#undef SHUFFLE_TBL
#undef SHUFFLE_STORE
        for (int o = 0; o < nout; o++) {
            if (!s->inorder && !(l.out_bytes & 15))
                i_add(r, s->out[o], s->out[o], IMM(l.out_bytes));
        }
        CMTF("write %d bytes", l.out_bytes);
    }
}

/*********************************************************************/
/* SWS_UOP_RW_SHUFFLE: structured load/store variant (see shuffle_ldst()) */

static void shuffle_ldst_insn(SwsAArch64Context *s, bool load, const RasmOp *v,
                              int n, RasmOp ptr)
{
    static const int ld[4] = { AARCH64_INSN_LD1, AARCH64_INSN_LD2, AARCH64_INSN_LD3, AARCH64_INSN_LD4 };
    static const int st[4] = { AARCH64_INSN_ST1, AARCH64_INSN_ST2, AARCH64_INSN_ST3, AARCH64_INSN_ST4 };
    RasmContext *r = s->rctx;
    av_assert0(n >= 1 && n <= 4);
    rasm_add_insn(r, load ? ld[n - 1] : st[n - 1], veclist_n(v, n),
                  a64op_post(ptr, 16 * n), OPN, OPN);
}

static void asmgen_shuffle_ldst(SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    const SwsAArch64UOpImplParams *p = &entry->params;
    const SwsAArch64ShuffleLdSt *ldst = &p->ldst;
    RasmContext *r = s->rctx;

    const int size   = ff_sws_pixel_type_size(p->type);
    const int ni     = ldst->num_in;
    const int no     = ldst->num_out;
    const int offset = shuffle_ldst_offset(ldst);
    const int count  = shuffle_ldst_count(ldst);
    const int nout   = row_num_out(p);

    /**
     * Each ldN/stN pair uses a range of consecutive vector registers, with
     * output element k at register base + k, and input element j at
     * register base + j + offset. The ranges are placed in v0-v7 and
     * v16-v31, so that d8-d15 never need to be saved.
     */
    const int lo   = FFMIN(0, offset);
    const int hi   = FFMAX(no, ni + offset);
    const int span = hi - lo;
    RasmOp vin[8][4];
    RasmOp vout[8][4];
    int next = 0;
    av_assert0(count <= 8);
    for (int c = 0; c < count; c++) {
        if (next < 16 && next + span > 8)
            next = 16;
        av_assert0(next + span <= 32);
        const int base = next - lo;
        for (int j = 0; j < ni; j++)
            vin[c][j] = a64op_make_vec(base + j + offset, 16 / size, size);
        for (int k = 0; k < no; k++)
            vout[c][k] = a64op_make_vec(base + k, 16 / size, size);
        next += span;
    }

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));

    s->extra_regs_count = 0;
    asmgen_row_process(s, nout, 16 * ni * count, 16 * no * count);

    /**
     * Set the cleared output elements, which are never loaded into, once
     * per call. Both 16-byte halves of the clear values in priv (after the
     * row header) hold the clear value (or zero)
     * in every element, so that two registers can be loaded at once with
     * ldp.
     */
    rasm_set_current_node(r, s->setup);
    RasmOp vclr[32];
    int num_clr = 0;
    for (int c = 0; c < count; c++) {
        for (int k = 0; k < no; k++) {
            if (ldst->src[k] < 0)
                vclr[num_clr++] = vout[c][k];
        }
    }
    for (int i = 0; i < num_clr; i++) {
        if (i + 1 < num_clr) {
            i_ldp(r, a64op_scalar(vclr[i], 16), a64op_scalar(vclr[i + 1], 16),
                  a64op_off(s->impl, ROW_HEADER_SIZE));     CMTF("vclr[%d..%d] = priv[0..1];", i, i + 1);
            i++;
        } else {
            i_ldr(r, a64op_scalar(vclr[i], 16), a64op_off(s->impl, ROW_HEADER_SIZE));
            CMTF("vclr[%d] = priv[0];", i);
        }
    }

    /**
     * Shuffle one block. Pixels with a single element are loaded and
     * stored with ldp/stp instead of ld1/st1, scheduled for in-order cores,
     * which are the only ones that use this variant.
     */
    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);
        if (ni == 1) {
            RasmOp v[8];
            for (int c = 0; c < count; c++)
                v[c] = vin[c][0];
            shuffle_load(s, true, s->in[0], v, count, 16 * count);
        } else {
            for (int c = 0; c < count; c++)
                shuffle_ldst_insn(s, true, vin[c], ni, s->in[0]);
        }
        CMTF("read %d bytes", 16 * ni * count);
        for (int o = 0; o < nout; o++) {
            if (no == 1) {
                RasmOp v[8];
                for (int c = 0; c < count; c++)
                    v[c] = vout[c][0];
                for (int c = 0; c < count; c += 2)
                    shuffle_store(s, true, s->out[o], &v[c], FFMIN(2, count - c), 16 * c);
            } else {
                for (int c = 0; c < count; c++)
                    shuffle_ldst_insn(s, false, vout[c], no, s->out[o]);
            }
        }
        CMTF("write %d bytes", 16 * no * count);
    }
}

/*********************************************************************/
/* Whole-row kernels of the plane loop: copy and 16-bit shifts */

/* Store v[0..3] to every output, with post-indexed str q (best on Cortex-A55) */
static void row_store4(SwsAArch64Context *s, int nout, const RasmOp *v)
{
    RasmContext *r = s->rctx;
    for (int o = 0; o < nout; o++) {
        for (int i = 0; i < 4; i++)
            i_str(r, v_q(v[i]), a64op_post(s->out[o], 16));
        CMTF("out[%d]: write 64 bytes", o);
    }
}

/**
 * SWS_AARCH64_ROW_COPY: copy one plane to row.num_out planes, 64 bytes per
 * block, reading the input only once.
 */
static void asmgen_row_copy(SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    const int nout = row_num_out(&entry->params);
    RasmContext *r = s->rctx;
    RasmOp v[4];
    for (int i = 0; i < 4; i++)
        v[i] = a64op_vec16b(i);

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));
    s->extra_regs_count = 0;
    asmgen_row_process(s, nout, 64, 64);

    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);
        i_ldp(r, v_q(v[0]), v_q(v[1]), a64op_post(s->in[0], 32));
        i_ldp(r, v_q(v[2]), v_q(v[3]), a64op_post(s->in[0], 32));
        CMT("read 64 bytes");
        row_store4(s, nout, v);
    }
}

/**
 * SWS_AARCH64_ROW_SHIFT: 32 pixels per block of (u8 or u16 input): optional
 * byte swap, logical right shift, left shift, optional byte swap, written
 * as u16 to row.num_out planes. The shift amounts are loaded from priv
 * (after the row header), the right shift amount negated, for ushl.
 */
static void asmgen_row_shift(SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    const SwsAArch64UOpImplParams *p = &entry->params;
    const int nout  = row_num_out(p);
    const int flags = p->row.flags;
    const bool u8in = flags & SWS_AARCH64_SHIFT_U8IN;
    RasmContext *r = s->rctx;

    RasmOp v[4], vb[2];
    for (int i = 0; i < 4; i++)
        v[i] = a64op_make_vec(i, 8, 2);
    for (int i = 0; i < 2; i++)
        vb[i] = a64op_vec16b(4 + i);
    const RasmOp vr = a64op_make_vec(30, 8, 2);
    const RasmOp vl = a64op_make_vec(31, 8, 2);

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));
    s->extra_regs_count = 0;
    asmgen_row_process(s, nout, u8in ? 32 : 64, 64);

    rasm_set_current_node(r, s->setup);
    i_ldp(r, a64op_w(s->tmp0), a64op_w(s->tmp1), a64op_off(s->impl, ROW_HEADER_SIZE));
    CMT("-rshift, lshift");
    if (flags & SWS_AARCH64_SHIFT_RIGHT)
        i_dup(r, vr, a64op_w(s->tmp0));
    if (flags & SWS_AARCH64_SHIFT_LEFT)
        i_dup(r, vl, a64op_w(s->tmp1));

    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);
        if (u8in) {
            i_ldp(r, v_q(vb[0]), v_q(vb[1]), a64op_post(s->in[0], 32));
            CMT("read 32 bytes");
            for (int i = 0; i < 4; i++) {
                const RasmOp src = a64op_make_vec(a64op_vec_n(vb[i >> 1]), i & 1 ? 16 : 8, 1);
                if (i & 1)
                    i_uxtl2(r, v[i], src);
                else
                    i_uxtl(r, v[i], src);
            }
        } else {
            i_ldp(r, v_q(v[0]), v_q(v[1]), a64op_post(s->in[0], 32));
            i_ldp(r, v_q(v[2]), v_q(v[3]), a64op_post(s->in[0], 32));
            CMT("read 64 bytes");
        }
        for (int i = 0; flags & SWS_AARCH64_SHIFT_SWAP && i < 4; i++)
            i_rev16(r, a64op_make_vec(i, 16, 1), a64op_make_vec(i, 16, 1));
        for (int i = 0; flags & SWS_AARCH64_SHIFT_RIGHT && i < 4; i++)
            i_ushl(r, v[i], v[i], vr);
        for (int i = 0; flags & SWS_AARCH64_SHIFT_LEFT && i < 4; i++)
            i_ushl(r, v[i], v[i], vl);
        for (int i = 0; flags & SWS_AARCH64_SHIFT_SWAPO && i < 4; i++)
            i_rev16(r, a64op_make_vec(i, 16, 1), a64op_make_vec(i, 16, 1));
        row_store4(s, nout, v);
    }
}

/*********************************************************************/
static void asmgen_uop_cps(SwsAArch64Context *s, const SwsAArch64UOpEntry *entry)
{
    const SwsAArch64UOpImplParams *p = &entry->params;
    RasmContext *r = s->rctx;

    bool is_read = false;
    bool is_write = false;
    switch (p->uop) {
    case SWS_UOP_READ_BIT:
    case SWS_UOP_READ_NIBBLE:
    case SWS_UOP_READ_PACKED:
    case SWS_UOP_READ_PLANAR:
        is_read = true;
        break;
    case SWS_UOP_WRITE_BIT:
    case SWS_UOP_WRITE_NIBBLE:
    case SWS_UOP_WRITE_PACKED:
    case SWS_UOP_WRITE_PLANAR:
        is_write = true;
        break;
    default:
        break;
    }

    rasm_func_begin(r, entry_name(s, entry), true, !is_read);
    asmgen_uop_frame(s, is_read ? p->mask : 0, is_write ? p->mask : 0);

    /**
     * Set up vector register dimensions and reshape all vectors
     * accordingly.
     */
    size_t el_size = ff_sws_pixel_type_size(p->type);
    size_t total_size = p->block_size * el_size;

    s->vec_size = FFMIN(total_size, 16);
    s->use_vh = (s->vec_size != total_size);

    s->el_size = el_size;
    s->el_count = s->vec_size / el_size;
    init_vectors_cps(s, &s->regs);
    reshape_io_vectors(&s->regs, s->el_count, el_size);
    reshape_temp_vectors(&s->regs, s->el_count, el_size);
    reshape_const_vectors(&s->regs, s->el_count, el_size);

    /* Common start for continuation-passing style (CPS) functions. */
    asmgen_set_load_cont_node(s);

    /* Set up constants. */
    switch (p->uop) {
    case SWS_UOP_READ_BIT:     asmgen_setup_read_bit(s, p, &s->regs);     break;
    case SWS_UOP_READ_NIBBLE:  asmgen_setup_read_nibble(s, p, &s->regs);  break;
    case SWS_UOP_WRITE_BIT:    asmgen_setup_write_bit(s, p, &s->regs);    break;
    case SWS_UOP_UNPACK:       asmgen_setup_unpack(s, p, &s->regs);       break;
    case SWS_UOP_CLEAR:        asmgen_setup_clear(s, p, &s->regs);        break;
    case SWS_UOP_ADD:          asmgen_setup_add(s, p, &s->regs);          break;
    case SWS_UOP_MIN:          asmgen_setup_min(s, p, &s->regs);          break;
    case SWS_UOP_MAX:          asmgen_setup_max(s, p, &s->regs);          break;
    case SWS_UOP_MUL:          asmgen_setup_mul(s, p, &s->regs);          break;
    case SWS_UOP_LINEAR:       asmgen_setup_linear(s, p, &s->regs);       break;
    case SWS_UOP_LINEAR_FMA:   asmgen_setup_linear(s, p, &s->regs);       break;
    case SWS_UOP_DITHER:       asmgen_setup_dither(s, p, &s->regs);       break;
    default:
        break;
    }

    /* Emit uop kernel. */
    switch (p->uop) {
    case SWS_UOP_READ_BIT:     asmgen_uop_read_bit(s, p, &s->regs);     break;
    case SWS_UOP_READ_NIBBLE:  asmgen_uop_read_nibble(s, p, &s->regs);  break;
    case SWS_UOP_READ_PACKED:  asmgen_uop_read_packed(s, p, &s->regs);  break;
    case SWS_UOP_READ_PLANAR:  asmgen_uop_read_planar(s, p, &s->regs);  break;
    case SWS_UOP_WRITE_BIT:    asmgen_uop_write_bit(s, p, &s->regs);    break;
    case SWS_UOP_WRITE_NIBBLE: asmgen_uop_write_nibble(s, p, &s->regs); break;
    case SWS_UOP_WRITE_PACKED: asmgen_uop_write_packed(s, p, &s->regs); break;
    case SWS_UOP_WRITE_PLANAR: asmgen_uop_write_planar(s, p, &s->regs); break;
    case SWS_UOP_SWAP_BYTES:   asmgen_uop_swap_bytes(s, p, &s->regs);   break;
    case SWS_UOP_PERMUTE:      asmgen_uop_move(s, p, &s->regs);         break;
    case SWS_UOP_COPY:         asmgen_uop_move(s, p, &s->regs);         break;
    case SWS_UOP_UNPACK:       asmgen_uop_unpack(s, p, &s->regs);       break;
    case SWS_UOP_PACK:         asmgen_uop_pack(s, p, &s->regs);         break;
    case SWS_UOP_LSHIFT:       asmgen_uop_lshift(s, p, &s->regs);       break;
    case SWS_UOP_RSHIFT:       asmgen_uop_rshift(s, p, &s->regs);       break;
    case SWS_UOP_CLEAR:        asmgen_uop_clear(s, p, &s->regs);        break;
    case SWS_UOP_TO_U8:        asmgen_uop_convert(s, p, &s->regs);      break;
    case SWS_UOP_TO_U16:       asmgen_uop_convert(s, p, &s->regs);      break;
    case SWS_UOP_TO_U32:       asmgen_uop_convert(s, p, &s->regs);      break;
    case SWS_UOP_TO_F32:       asmgen_uop_convert(s, p, &s->regs);      break;
    case SWS_UOP_EXPAND_PAIR:  asmgen_uop_expand(s, p, &s->regs);       break;
    case SWS_UOP_EXPAND_QUAD:  asmgen_uop_expand(s, p, &s->regs);       break;
    case SWS_UOP_ADD:          asmgen_uop_add(s, p, &s->regs);          break;
    case SWS_UOP_MIN:          asmgen_uop_min(s, p, &s->regs);          break;
    case SWS_UOP_MAX:          asmgen_uop_max(s, p, &s->regs);          break;
    case SWS_UOP_MUL:          asmgen_uop_mul(s, p, &s->regs);          break;
    case SWS_UOP_LINEAR:       asmgen_uop_linear(s, p, &s->regs);       break;
    case SWS_UOP_LINEAR_FMA:   asmgen_uop_linear(s, p, &s->regs);       break;
    case SWS_UOP_DITHER:       asmgen_uop_dither(s, p, &s->regs);       break;
    default:
        break;
    }

    if (is_write) {
        /* Write functions return directly. */
        i_ret(r);
    } else {
        /* Load continuation address and increment impl pointer. */
        const size_t priv_size = FFALIGN(aarch64_priv_size(p), AARCH64_IMPL_DATA_ALIGN);
        RasmNode *saved = rasm_inject_begin(r, s->load_cont_node);
        RasmOp impl_pre = a64op_pre(s->impl, AARCH64_IMPL_DATA_OFFSET + priv_size);
        i_ldr(r, s->cont, impl_pre);                    CMT("SwsFuncPtr cont = (++impl)->func;");
        rasm_inject_end(r, saved);
        /* Common end for remaining CPS functions. */
        i_br (r, s->cont);                              CMT("jump to cont");
    }
}

/*********************************************************************/

/* Generate all functions described by uops_entries.c */
static int asmgen(void)
{
    RasmContext *rctx = rasm_alloc();
    if (!rctx)
        return AVERROR(ENOMEM);

    SwsAArch64Context s = { .rctx = rctx };
    AVBPrint bp;
    int ret;

    av_bprint_init(&bp, 0, AV_BPRINT_SIZE_UNLIMITED);

    /* Generate all process functions using rasm. */
    asmgen_process_cps(&s, SWS_COMP_ELEMS(1));
    asmgen_process_cps(&s, SWS_COMP_ELEMS(2));
    asmgen_process_cps(&s, SWS_COMP_ELEMS(3));
    asmgen_process_cps(&s, SWS_COMP_ELEMS(4));

    /* Generate all functions from uops_entries.c using rasm. */
    for (const SwsAArch64UOpEntry *entry = uops_entries; entry->name; entry++) {
        /* Generate the variants for both kinds of cores of ENTRY_PER_CORE(). */
        for (int inorder = 0; inorder <= !!entry->name_inorder; inorder++) {
            s.inorder = inorder;
            if (entry->params.row.kind == SWS_AARCH64_ROW_COPY)
                asmgen_row_copy(&s, entry);
            else if (entry->params.row.kind == SWS_AARCH64_ROW_SHIFT)
                asmgen_row_shift(&s, entry);
            else if (entry->params.uop == SWS_UOP_RW_SHUFFLE && entry->params.ldst.num_in)
                asmgen_shuffle_ldst(&s, entry);
            else if (entry->params.uop == SWS_UOP_RW_SHUFFLE)
                asmgen_shuffle(&s, entry);
            else
                asmgen_uop_cps(&s, entry);
            if (rctx->error) {
                ret = rctx->error;
                goto error;
            }
        }
    }

    /* Print all rasm functions to stdout. */
    printf("#include \"libavutil/aarch64/asm.S\"\n");
    printf("\n");
    ret = rasm_print(s.rctx, &bp);
    if (ret < 0)
        goto error;
    fputs(bp.str, stdout);

error:
    av_bprint_finalize(&bp, NULL);
    rasm_free(&s.rctx);
    return ret;
}

/*********************************************************************/
int main(int argc, char *argv[])
{
#ifdef _WIN32
    _setmode(_fileno(stdout), _O_BINARY);
#endif

    return asmgen();
}
