/*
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

#include <stdbool.h>

#include "libswscale/format.h"
#include "libswscale/lut3d.h"
#include "libswscale/ops.h"
#include "libswscale/swscale.h"
#include "libswscale/swscale_internal.h"

#include "libavutil/error.h"
#include "libavutil/macros.h"
#include "libavutil/pixdesc.h"
#include "libavutil/pixfmt.h"
#include "libavutil/refstruct.h"

#define DUMMY_SIZE 16

typedef enum SwsEnumFlags {
    /* Extra sizes to check */
    ENUM_SCALE_NONE     = 1 << 0, /* normal resolution */
    ENUM_SCALE_VERT     = 1 << 1, /* vertically upscaled */
    ENUM_SCALE_HORZ     = 1 << 2, /* horizontally upscaled */
    ENUM_SCALE_BOTH     = ENUM_SCALE_VERT | ENUM_SCALE_HORZ,
    ENUM_SCALE_ALL      = ENUM_SCALE_NONE | ENUM_SCALE_BOTH,

    /* Colorspace metadata to vary */
    ENUM_COLOR_RANGE    = 1 << 3, /* enum AVColorRange */
    ENUM_COLOR_SPACE    = 1 << 4, /* enum AVColorSpace */
    ENUM_COLOR_ALL      = ENUM_COLOR_RANGE | ENUM_COLOR_SPACE,

    /* Extra options to vary */
    ENUM_LUT3D          = 1 << 5, /* also with static and dynamic 3DLUTs */
    ENUM_ROUNDING       = 1 << 6, /* with and without SWS_ACCURATE_RND */
    ENUM_DITHER         = 1 << 7, /* with every SwsDither */
    ENUM_SCALER         = 1 << 8, /* with every SwsScaler */
} SwsEnumFlags;

struct EnumFmtPriv {
    SwsContext *ctx;
    const SwsLut3D *lut3d;
    SwsLut3D *dummy_lut3d;
    SwsEnumFlags flags;
    int (*cb)(SwsContext *ctx, void *opaque, int threadnr, SwsOpList *ops);
    void *opaque;

    /* for slice threading */
    const enum AVPixelFormat *srcs, *dsts;
    int nb_src, nb_dst;
};

typedef struct EnumState {
    int threadnr;
    SwsFormat src, dst;
} EnumState;

typedef struct EnumAxis {
    SwsEnumFlags flag; /* the axis is only enumerated if this flag is set */
    int nb_values;
    /* Applies value `idx`; returns false to skip it */
    bool (*apply)(struct EnumFmtPriv *s, EnumState *st, int idx);
} EnumAxis;

/**
 * Run `leaf` on every combination of values of the enabled `axes`, with
 * the first axis varying slowest.
 */
static int enum_axes(struct EnumFmtPriv *s, const EnumState *st,
                     const EnumAxis *axes, int nb_axes,
                     int (*leaf)(struct EnumFmtPriv *s, const EnumState *st))
{
    if (!nb_axes)
        return leaf(s, st);
    if (!(s->flags & axes->flag))
        return enum_axes(s, st, axes + 1, nb_axes - 1, leaf);

    for (int i = 0; i < axes->nb_values; i++) {
        EnumState tmp = *st;
        if (!axes->apply(s, &tmp, i))
            continue;
        int ret = enum_axes(s, &tmp, axes + 1, nb_axes - 1, leaf);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int enum_ops_size(struct EnumFmtPriv *s, const EnumState *st)
{
    int ret = 0;
    SwsOpList *ops = NULL;
    SwsFormat src = st->src, dst = st->dst;
    bool incomplete = ff_infer_colors(&src.color, &dst.color);
    src.width = src.height = DUMMY_SIZE;

    static const struct {
        SwsEnumFlags flags;
        int width, height;
    } dst_sizes[] = {
        { ENUM_SCALE_NONE, DUMMY_SIZE,     DUMMY_SIZE     },
        { ENUM_SCALE_VERT, DUMMY_SIZE,     DUMMY_SIZE * 2 },
        { ENUM_SCALE_HORZ, DUMMY_SIZE * 2, DUMMY_SIZE     },
        { ENUM_SCALE_BOTH, DUMMY_SIZE * 2, DUMMY_SIZE * 2 },
    };

    SwsEnumFlags flags = s->flags & ENUM_SCALE_ALL;
    if (!flags)
        flags = ENUM_SCALE_NONE;

    for (int i = 0; i < FF_ARRAY_ELEMS(dst_sizes); i++) {
        if (~flags & dst_sizes[i].flags)
            continue;
        dst.width  = dst_sizes[i].width;
        dst.height = dst_sizes[i].height;

        ret = ff_sws_op_list_generate(s->ctx, &src, &dst, s->lut3d, &ops, &incomplete);
        if (ret == AVERROR(ENOTSUP))
            return 0; /* silently skip unsupported formats */
        else if (ret < 0)
            return ret;

        ret = ff_sws_op_list_optimize(ops);
        if (ret < 0)
            goto fail;

        ret = s->cb(s->ctx, s->opaque, st->threadnr, ops);
        if (ret < 0)
            goto fail;

        ff_sws_op_list_free(&ops);
    }

fail:
    ff_sws_op_list_free(&ops);
    return ret;
}

static bool fmt_is_yuv(const SwsFormat *fmt)
{
    return fmt->csp != AVCOL_SPC_RGB && fmt->desc->nb_components >= 3 &&
           !(fmt->desc->flags & AV_PIX_FMT_FLAG_XYZ);
}

static bool fmt_has_range(const SwsFormat *fmt)
{
    return fmt_is_yuv(fmt) && !(fmt->desc->flags & AV_PIX_FMT_FLAG_FLOAT);
}

static bool apply_space(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    if (!idx)
        return true;

    /**
     * This only checks each src and dst colorspace pair independently,
     * rather than testing every possible cross combination. However,
     * this results in the exact same set of uops being generated.
     */
    const enum AVColorSpace csp = (idx - 1) / 3;
    const int sides = (idx - 1) % 3 + 1; /* 1 = src, 2 = dst, 3 = both */
    if (csp == AVCOL_SPC_UNSPECIFIED)
        return false;

    if (sides & 1) {
        if (!fmt_is_yuv(&st->src) || !sws_test_colorspace(csp, 0))
            return false;
        st->src.csp = csp;
    }

    if (sides & 2) {
        if (!fmt_is_yuv(&st->dst) || !sws_test_colorspace(csp, 1))
            return false;
        st->dst.csp = csp;
    }

    return true;
}

static bool apply_range(SwsFormat *fmt, int idx)
{
    if (!fmt_has_range(fmt))
        return !idx;
    fmt->range = idx ? AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG;
    return true;
}

static bool apply_src_range(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    return apply_range(&st->src, idx);
}

static bool apply_dst_range(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    return apply_range(&st->dst, idx);
}

/* Varied per format pair; these may only modify `st` */
static const EnumAxis pair_axes[] = {
    { ENUM_COLOR_SPACE, 1 + 3 * AVCOL_SPC_NB, apply_space     },
    { ENUM_COLOR_RANGE, 2,                    apply_src_range },
    { ENUM_COLOR_RANGE, 2,                    apply_dst_range },
};

static int enum_fmt_slice(void *priv, int jobnr, int threadnr, int nb_jobs,
                          int nb_threads)
{
    struct EnumFmtPriv *s = priv;
    EnumState st = { .threadnr = threadnr };
    ff_fmt_from_pixfmt(s->srcs[jobnr / s->nb_dst], &st.src);
    ff_fmt_from_pixfmt(s->dsts[jobnr % s->nb_dst], &st.dst);
    return enum_axes(s, &st, pair_axes, FF_ARRAY_ELEMS(pair_axes), enum_ops_size);
}

static int enum_fmt_pairs(struct EnumFmtPriv *s, const EnumState *st)
{
    const int nb_jobs = s->nb_src * s->nb_dst;
    assert(nb_jobs > 0);
    return ff_sws_thread_exec(s, enum_fmt_slice, s->ctx->threads, nb_jobs);
}

static bool apply_scaler(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    if (idx == SWS_SCALE_AUTO)
        return false;
    s->ctx->scaler = idx;
    return true;
}

static bool apply_dither(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    if (idx == SWS_DITHER_AUTO)
        return false;
    s->ctx->dither = idx;
    return true;
}

static bool apply_rounding(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    s->ctx->flags = idx ? (s->ctx->flags |  SWS_ACCURATE_RND)
                        : (s->ctx->flags & ~SWS_ACCURATE_RND);
    return true;
}

static bool apply_lut3d(struct EnumFmtPriv *s, EnumState *st, int idx)
{
    s->lut3d = idx ? s->dummy_lut3d : NULL;
    if (idx)
        s->dummy_lut3d->dynamic = idx == 2;
    return true;
}

/* Shared by all threads; varied outside of the threaded section */
static const EnumAxis ctx_axes[] = {
    { ENUM_SCALER,   SWS_SCALE_NB,  apply_scaler   },
    { ENUM_DITHER,   SWS_DITHER_NB, apply_dither   },
    { ENUM_ROUNDING, 2,             apply_rounding },
    { ENUM_LUT3D,    3,             apply_lut3d    }, /* none, static, dynamic */
};

static int count_pix_fmts(const enum AVPixelFormat *fmts)
{
    int count = 0;
    while (fmts[count] != AV_PIX_FMT_NONE)
        count++;
    return count;
}

/**
 * Helper function to enumerate over all possible (optimized) operation lists,
 * under the current set of options in `ctx`, and run the given callback on
 * each list.
 *
 * @note `ctx` may be temporarily mutated depending on ENUM_* flags.
 *
 * @param src_fmts List of src formats, terminated by AV_PIX_FMT_NONE, or NULL
 * @param dst_fmts List of dst formats, terminated by AV_PIX_FMT_NONE, or NULL
 * @param flags Set of SwsEnumFlags
 * @param cb Callback to run on each op list. If ctx->threads != 1, this may be
 *           called from multiple threads.
 * @return 0 on success, the return value if cb() < 0, or a negative error code
 *
 * @note `ops` belongs to sws_enum_op_lists(), but may be mutated by `cb`.
 */
static inline
int ff_sws_enum_op_lists(SwsContext *ctx, void *opaque,
                         const enum AVPixelFormat *src_fmts,
                         const enum AVPixelFormat *dst_fmts, SwsEnumFlags flags,
                         int (*cb)(SwsContext *ctx, void *opaque, int threadnr,
                                   SwsOpList *ops))
{
    enum AVPixelFormat all_fmts[AV_PIX_FMT_NB];
    int nb_fmts = 0;

    const AVPixFmtDescriptor *desc = av_pix_fmt_desc_next(NULL);
    while (desc && (!src_fmts || !dst_fmts)) {
        assert(nb_fmts < FF_ARRAY_ELEMS(all_fmts));
        all_fmts[nb_fmts++] = av_pix_fmt_desc_get_id(desc);
        desc = av_pix_fmt_desc_next(desc);
    }

    struct EnumFmtPriv s = {
        .ctx    = ctx,
        .cb     = cb,
        .opaque = opaque,
        .flags  = flags,
        .srcs   = src_fmts ? src_fmts : all_fmts,
        .dsts   = dst_fmts ? dst_fmts : all_fmts,
        .nb_src = src_fmts ? count_pix_fmts(src_fmts) : nb_fmts,
        .nb_dst = dst_fmts ? count_pix_fmts(dst_fmts) : nb_fmts,
    };

    if (!s.nb_src || !s.nb_dst)
        return 0;

    if (flags & ENUM_LUT3D) {
        /* Dummy 3DLUT, to force generation of 3DLUT ops */
        s.dummy_lut3d = ff_sws_lut3d_alloc();
        if (!s.dummy_lut3d)
            return AVERROR(ENOMEM);
    }

    const SwsFlags ctx_flags = ctx->flags;
    const SwsDither dither   = ctx->dither;
    const SwsScaler scaler   = ctx->scaler;

    int ret = enum_axes(&s, &(EnumState) {0}, ctx_axes,
                        FF_ARRAY_ELEMS(ctx_axes), enum_fmt_pairs);

    ctx->flags  = ctx_flags;
    ctx->dither = dither;
    ctx->scaler = scaler;
    av_refstruct_unref(&s.dummy_lut3d);
    return ret;
}
