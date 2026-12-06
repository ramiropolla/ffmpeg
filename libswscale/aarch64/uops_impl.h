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

#ifndef SWSCALE_AARCH64_UOPS_IMPL_H
#define SWSCALE_AARCH64_UOPS_IMPL_H

#include <assert.h>
#include <stddef.h>
#include <stdint.h>

#include "libswscale/uops.h"

/* Each nibble in the mask corresponds to one component. */
#define NIBBLE_GET(mask, idx) (((mask) >> ((idx) << 2)) & 0xf)
#define NIBBLE_SET(mask, idx, val) do { (mask) |= (((val) & 0xf) << ((idx) << 2)); } while (0)

static inline uint16_t nibble_mask(SwsCompMask mask)
{
    uint16_t ret = 0;
    for (int i = 0; i < 4; i++)
        NIBBLE_SET(ret, i, !!(mask & SWS_COMP(i)));
    return ret;
}

/**
 * SwsAArch64UOpImplParams describes the parameters for an SwsUOpType
 * uop. It consists of simplified parameters from the SwsUOp structure,
 * with the purpose of being straight-forward to implement and execute.
 */
typedef struct SwsAArch64UOpImplParams {
    SwsUOpType          uop;
    SwsCompMask         mask;
    SwsPixelType        type;
    uint8_t block_size;
    SwsUOpParams par;
} SwsAArch64UOpImplParams;

/* SwsCompMask-related helpers. */
#define LOOP(mask, idx)                 \
    for (int idx = 0; idx < 4; idx++)   \
        if (mask & SWS_COMP(idx))
#define LOOP_BWD(mask, idx)             \
    for (int idx = 3; idx >= 0; idx--)  \
        if (mask & SWS_COMP(idx))

#define LOOP_MASK(p, idx) LOOP(p->mask, idx)
#define LOOP_MASK_BWD(p, idx) LOOP_BWD(p->mask, idx)

/* Number of elements in each linear coefficient vector register. */
static inline int linear_vreg_nelems(SwsPixelType type)
{
    if (type == SWS_PIXEL_U8)
        return 1;
    return 16 / ff_sws_pixel_type_size(type);
}

/* Number of rows with an offset. */
static inline int linear_num_offsets(const SwsAArch64UOpImplParams *params)
{
    int count = 0;
    LOOP_MASK(params, i) {
        if (!(params->par.lin.zero & SWS_MASK_OFF(i)))
            count++;
    }
    return count;
}

/* Mask of the linear coefficients used as multiplication operands. */
static inline uint32_t linear_coeff_mask(const SwsAArch64UOpImplParams *params)
{
    const bool fadd = (params->uop == SWS_UOP_LINEAR) && (params->type == SWS_PIXEL_F32);
    uint32_t mask = 0;
    LOOP_MASK(params, i) {
        bool first = !!(params->par.lin.zero & SWS_MASK_OFF(i));
        for (int j = 0; j < 4; j++) {
            if (params->par.lin.zero & SWS_MASK(i, j))
                continue;
            if (!((params->par.lin.one & SWS_MASK(i, j)) && (first || fadd)))
                mask |= SWS_MASK(i, j);
            first = false;
        }
    }
    return mask;
}

/**
 * Compute number of vector registers needed to store the coefficients
 * used as multiplication operands.
 */
static inline int linear_num_vregs(const SwsAArch64UOpImplParams *params)
{
    const int count = av_popcount(linear_coeff_mask(params));
    const int nelems = linear_vreg_nelems(params->type);
    return (count + nelems - 1) / nelems;
}

/**
 * Whether the terms of SWS_UOP_LINEAR are emitted interleaved across rows
 * and vector banks (round-robin by term index), instead of row by row.
 * Consecutive instructions are then independent, which avoids stalls on
 * the multiply-accumulate latency on in-order cores. This is done in the
 * in-order variants (`inorder`) for all types except for the f32
 * fmul+fadd path.
 */
static inline bool linear_interleaved(const SwsAArch64UOpImplParams *params,
                                      bool inorder)
{
    return inorder &&
           (params->type != SWS_PIXEL_F32 || params->uop == SWS_UOP_LINEAR_FMA);
}

/**
 * Whether the kernel for these parameters has a separate variant scheduled
 * for in-order cores (listed with ENTRY_PER_CORE() in uops_entries.c). All
 * other kernels have a single version that is used on every core.
 */
static inline bool has_inorder_variant(const SwsAArch64UOpImplParams *params)
{
    switch (params->uop) {
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA:
        /* The terms are interleaved across rows (see linear_interleaved()). */
        return params->type != SWS_PIXEL_F32 || params->uop == SWS_UOP_LINEAR_FMA;
    default:
        return false;
    }
}

/* Multiplication instructions have by-element variants for some types. */
static inline bool mul_by_element(SwsPixelType type)
{
    switch (type) {
    case SWS_PIXEL_U16:
    case SWS_PIXEL_U32:
    case SWS_PIXEL_F32:
        return true;
    default:
        return false;
    }
}

/**
 * Number of bytes of private data consumed by each kernel; must match what
 * aarch64_setup() packs.
 */
static inline int aarch64_priv_size(const SwsAArch64UOpImplParams *params)
{
    switch (params->uop) {
    case SWS_UOP_READ_BIT:
    case SWS_UOP_WRITE_BIT:
    case SWS_UOP_CLEAR:
        return 16; /* one full vector register */
    case SWS_UOP_MUL:
        if (mul_by_element(params->type))
            return 16;
        av_fallthrough;
    case SWS_UOP_ADD:
    case SWS_UOP_MIN:
    case SWS_UOP_MAX:
        return 16 * ff_sws_vec4_count(&params->par.vec4, params->mask);
    case SWS_UOP_LINEAR:
    case SWS_UOP_LINEAR_FMA:
        /* packed coefficients and offsets broadcast into full vectors */
        return 16 * (linear_num_vregs(params) + linear_num_offsets(params));
    case SWS_UOP_DITHER:
        return 8; /* pointer */
    default:
        return 0;
    }
}

/**
 * These values will be used by uops_asmgen to access fields inside of
 * SwsOpExec and SwsOpImpl. The sizes are checked in aarch64/ops.c when
 * compiling for AArch64 to make sure there is no mismatch.
 */
#define offsetof_exec_in         0
#define offsetof_exec_out       32
#define offsetof_exec_in_bump  128
#define offsetof_exec_out_bump 160
#define offsetof_impl_func       0
#define offsetof_impl_priv       8
#define alignof_impl             8

/**
 * Align the data inside SwsOpImpl.impl to 16 bytes, to allow aligned
 * load of vector data using ldr/ldp.
 */
#define AARCH64_IMPL_DATA_ALIGN     16
#define AARCH64_IMPL_DATA_OFFSET    FFALIGN(offsetof_impl_priv, AARCH64_IMPL_DATA_ALIGN)

#endif /* SWSCALE_AARCH64_UOPS_IMPL_H */
