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
 * Generators of the twiddle kernels (see twiddle_impl.h).
 * NOTE: This file is #include'd directly by uops_static.c.
 */

/*********************************************************************/
/* Whole-row frame of all twiddle kernels (see SwsAArch64RowHeader) */

/**
 * Generate the frame of a whole-row kernel with `nin` inputs and `nout`
 * outputs: either one input and nout outputs written with the same data,
 * or nin == nout independent planes (in[i] -> out[i]). The caller inserts the code that processes one block (and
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
static void asmgen_row_process(SwsAArch64Context *s, int nin, int nout,
                               int in_bytes, int out_bytes)
{
    RasmContext *r = s->rctx;
    const SwsCompMask imask = SWS_COMP_ELEMS(nin);
    const SwsCompMask omask = SWS_COMP_ELEMS(nout);
    const bool paired = nin > 1;
    av_assert0(!paired || nin == nout);

    RasmOp width    = a64op_gpx(6);
    RasmOp left     = a64op_gpx(7);
    RasmOp block    = a64op_gpx(8);
    RasmOp in_size  = a64op_gpx(2);  /* reused from bx_start */
    RasmOp out_size = a64op_gpx(4);  /* reused from bx_end */
    RasmOp tmp0     = s->tmp0;
    RasmOp tmp1     = s->tmp1;
    RasmOp wbyte    = a64op_gpw(13);
    RasmOp sp       = a64op_sp();

    /**
     * Stack buffers for rows narrower than one block: one per input, and
     * one per output for independent planes (one shared by all outputs
     * otherwise), followed by the saved data pointers.
     */
    const int in_sz   = FFALIGN(in_bytes, 16);
    const int out_sz  = FFALIGN(out_bytes, 16);
    const int in_buf  = 0;
    const int out_buf = nin * in_sz;
    const int saved   = out_buf + (paired ? nout : 1) * out_sz;
    const int frame   = saved + FFALIGN(8 * (nout + nin), 16);

    RasmOp saved_regs[MAX_SAVED_REGS];
    unsigned nsaved = clobbered_regs(s, imask, omask, saved_regs);
    if (nsaved)
        asmgen_prologue(s, saved_regs, nsaved);

    load_regs_mask(s, imask, sizeof(uint8_t *), "in", s->in, "exec->in", s->exec, offsetof_exec_in);
    load_regs_mask(s, omask, sizeof(uint8_t *), "out", s->out, "exec->out", s->exec, offsetof_exec_out);
    load_regs_mask(s, imask, sizeof(uint8_t *), "in_bump", s->in_bump, "exec->in_bump", s->exec, offsetof_exec_in_bump);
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
    LOOP(imask, i) { i_sub(r, s->in[i], s->in[i], tmp1); CMTF("in[%d] -= back * in_size;", i); }
    i_mul (r, tmp1, tmp0, out_size);
    LOOP(omask, i) { i_sub(r, s->out[i], s->out[i], tmp1); CMTF("out[%d] -= back * out_size;", i); }
    i_mov (r, left, IMM(0));                            CMT("left = 0; /* one more block */");
    i_b   (r, rasm_op_label(next));                     CMT("goto next;");

    rasm_add_label(r, row_end);                         CMT("row_end:");
    LOOP(imask, i) { i_add(r, s->in[i], s->in[i], s->in_bump[i]); CMTF("in[%d] += in_bump[%d];", i, i); }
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
    LOOP(imask, j) {
        const int copy_in_j = j ? rasm_new_label(r, NULL) : copy_in;
        i_mul(r, tmp0, width, in_size);                 CMT("bytes = width * in_size;");
        i_add(r, tmp1, sp, IMM(in_buf + j * in_sz));
        rasm_add_label(r, copy_in_j);                   CMTF("copy_in[%d]:", j);
        i_ldrb(r, wbyte, a64op_post(s->in[j], 1));
        i_strb(r, wbyte, a64op_post(tmp1, 1));
        i_subs(r, tmp0, tmp0, IMM(1));
        i_bne (r, copy_in_j);
    }
    LOOP(imask, j) { i_str(r, s->in[j], a64op_off(sp, saved + 8 * j)); CMTF("save end of input row %d", j); }
    LOOP(omask, i) { i_str(r, s->out[i], a64op_off(sp, saved + 8 * (nin + i))); CMTF("save out[%d]", i); }
    LOOP(imask, j) { i_add(r, s->in[j], sp, IMM(in_buf + j * in_sz)); }
    LOOP(omask, i) { i_add(r, s->out[i], sp, IMM(out_buf + (paired ? i * out_sz : 0))); }
    s->loop_small = rasm_get_current_node(r);
    LOOP(imask, j) { i_ldr(r, s->in[j], a64op_off(sp, saved + 8 * j)); CMTF("restore in[%d]", j); }
    LOOP(omask, i) {
        const int copy_out = rasm_new_label(r, NULL);
        i_ldr(r, s->out[i], a64op_off(sp, saved + 8 * (nin + i))); CMTF("restore out[%d]", i);
        i_mul(r, tmp0, width, out_size);                CMT("bytes = width * out_size;");
        i_add(r, tmp1, sp, IMM(out_buf + (paired ? i * out_sz : 0)));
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
/* SWS_TWIDDLE_TBL: packed shuffle with tbl */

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
 * on each load/store (`inorder`), or with offsets from the same base
 * followed by a single add.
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

static void asmgen_shuffle(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry)
{
    const SwsAArch64TwiddleParams *p = &entry->params;
    const int planes = FFMAX(p->planes, 1);
    const int nout = p->planes ? planes : p->num_out;
    RasmContext *r = s->rctx;

    SwsAArch64ShuffleLayout l;
    const bool clear = p->clear;
    av_assert0(shuffle_layout(p->read_size, p->write_size, p->lane_bytes,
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

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(planes), SWS_COMP_ELEMS(nout));

    s->extra_regs_count = 0;
    asmgen_row_process(s, planes, nout, l.in_bytes, l.out_bytes);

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
         * Independent planes (planes > 1) are processed one block of each
         * in turn, with the same tbl indices, so that the stores to all
         * planes form one stream.
         */
        for (int pl = 0; pl < planes; pl++) {
            const RasmOp in_ptr = s->in[pl];

            /**
             * Prefetch the input, if enabled (s->prfm_dist). When the output
             * streams to DRAM, the loop can be fast enough to issue its input
             * loads ahead of the hardware prefetcher, so that they miss all the
             * way to DRAM. Whether a software prefetch helps depends on the core
             * and on the memory system, so it is only enabled for a known board
             * and core (see uops_static). Kernels that read less than a cache
             * line per iteration are never prefetched: they would prefetch each
             * line more than once.
             */
            if (!b && s->prfm_dist && l.in_bytes >= 64) {
                for (int i = 0; i < l.in_bytes; i += 64) {
                    i_prfm(r, a64prf_pldl1strm(), a64op_off(in_ptr, s->prfm_dist + i));
                    CMTF("prefetch input + %d", s->prfm_dist + i);
                }
            }
            shuffle_load(s, false, in_ptr, vin, l.num_in, l.in_bytes);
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
                    shuffle_store(s, false, ptr, &vout[k], num_full, 16 * (k));                   \
                if (num_full < (n)) {                                                             \
                    i_add(r, ptr, ptr, IMM(16 * full));                                           \
                    shuffle_store_partial(s, ptr, vout[full], vin[0], l.out_bytes & 15);          \
                }                                                                                 \
            } while (0)

            if (planes > 1 || nout == 1) {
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
                    SHUFFLE_STORE(s->out[pl], k, n);
                }
            } else {
                /**
                 * With several outputs, store the whole block of each output
                 * at once: alternating 32-byte pieces between the outputs is
                 * more than twice as slow on Cortex-A55.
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
            for (int o = planes > 1 ? pl : 0; o < (planes > 1 ? pl + 1 : nout); o++) {
                if (!(l.out_bytes & 15))
                    i_add(r, s->out[o], s->out[o], IMM(l.out_bytes));
            }
            CMTF("write %d bytes", l.out_bytes);
        }
    }
}

/*********************************************************************/
/* SWS_TWIDDLE_LDST: packed shuffle with ldN/stN (see shuffle_ldst()) */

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

static void asmgen_shuffle_ldst(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry)
{
    const SwsAArch64TwiddleParams *p = &entry->params;
    const SwsAArch64ShuffleLdSt *ldst = &p->ldst;
    RasmContext *r = s->rctx;

    const int size   = ff_sws_pixel_type_size(p->type);
    const int ni     = ldst->num_in;
    const int no     = ldst->num_out;
    const int offset = shuffle_ldst_offset(ldst);
    const int count  = shuffle_ldst_count(ldst);
    const int nout   = p->num_out;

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
    asmgen_row_process(s, 1, nout, 16 * ni * count, 16 * no * count);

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
/* SWS_TWIDDLE_COPY and SWS_TWIDDLE_SHIFT */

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
 * SWS_TWIDDLE_COPY: copy one plane to num_out planes, 64 bytes per
 * block, reading the input only once.
 */
static void asmgen_row_copy(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry)
{
    const int nout = entry->params.num_out;
    RasmContext *r = s->rctx;
    RasmOp v[4];
    for (int i = 0; i < 4; i++)
        v[i] = a64op_vec16b(i);

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));
    s->extra_regs_count = 0;
    asmgen_row_process(s, 1, nout, 64, 64);

    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);
        i_ldp(r, v_q(v[0]), v_q(v[1]), a64op_post(s->in[0], 32));
        i_ldp(r, v_q(v[2]), v_q(v[3]), a64op_post(s->in[0], 32));
        CMT("read 64 bytes");
        row_store4(s, nout, v);
    }
}

/* Load and shift one block of 32 pixels from ptr into v[0..3]. */
static void row_shift_block(SwsAArch64Context *s, int flags, RasmOp ptr,
                            const RasmOp v[4], const RasmOp vb[2],
                            RasmOp vr, RasmOp vl)
{
    RasmContext *r = s->rctx;
    if (flags & SWS_TWIDDLE_SHIFT_U8IN) {
        i_ldp(r, v_q(vb[0]), v_q(vb[1]), a64op_post(ptr, 32));
        CMT("read 32 bytes");
        for (int i = 0; i < 4; i++) {
            const RasmOp src = a64op_make_vec(a64op_vec_n(vb[i >> 1]), i & 1 ? 16 : 8, 1);
            if (i & 1)
                i_uxtl2(r, v[i], src);
            else
                i_uxtl(r, v[i], src);
        }
    } else {
        i_ldp(r, v_q(v[0]), v_q(v[1]), a64op_post(ptr, 32));
        i_ldp(r, v_q(v[2]), v_q(v[3]), a64op_post(ptr, 32));
        CMT("read 64 bytes");
    }
#define V16B(i) a64op_make_vec(a64op_vec_n(v[i]), 16, 1)
    for (int i = 0; flags & SWS_TWIDDLE_SHIFT_SWAP && i < 4; i++)
        i_rev16(r, V16B(i), V16B(i));
    for (int i = 0; flags & SWS_TWIDDLE_SHIFT_RIGHT && i < 4; i++)
        i_ushl(r, v[i], v[i], vr);
    for (int i = 0; flags & SWS_TWIDDLE_SHIFT_LEFT && i < 4; i++)
        i_ushl(r, v[i], v[i], vl);
    for (int i = 0; flags & SWS_TWIDDLE_SHIFT_SWAPO && i < 4; i++)
        i_rev16(r, V16B(i), V16B(i));
#undef V16B
}

/**
 * SWS_TWIDDLE_SHIFT: read u16 (or u8, zero-extended), optionally swap the
 * bytes, shift right (logical), shift left, optionally swap the bytes,
 * write u16, 32 pixels per block, either from one input to num_out
 * outputs, or on `planes` independent planes (in[i] -> out[i]). The
 * planes are processed one block of each in turn, so that the stores to
 * all planes form one stream. The shift amounts are loaded from priv
 * (after the row header), the right shift amount negated, for ushl.
 */
static void asmgen_row_shift(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry)
{
    const SwsAArch64TwiddleParams *p = &entry->params;
    const int planes = FFMAX(p->planes, 1);
    const int nout  = p->planes ? planes : p->num_out;
    const int flags = p->flags;
    const bool u8in = flags & SWS_TWIDDLE_SHIFT_U8IN;
    RasmContext *r = s->rctx;

    /**
     * Vector registers of each plane: v[4 * k .. 4 * k + 3] (v0-v7, then
     * v16-v23). For a single plane, the u8 input is loaded into v4-v5; for
     * several planes, into the upper two registers of the plane, which
     * uxtl/uxtl2 consume before overwriting them.
     */
    static const int base[4] = { 0, 4, 16, 20 };
    RasmOp v[4][4], vb[4][2];
    for (int k = 0; k < planes; k++) {
        for (int i = 0; i < 4; i++)
            v[k][i] = a64op_make_vec(base[k] + i, 8, 2);
        for (int i = 0; i < 2; i++)
            vb[k][i] = a64op_vec16b(planes == 1 ? 4 + i : base[k] + 2 + i);
    }
    const RasmOp vr = a64op_make_vec(30, 8, 2);
    const RasmOp vl = a64op_make_vec(31, 8, 2);

    rasm_func_begin(r, entry->name, true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(planes), SWS_COMP_ELEMS(nout));
    s->extra_regs_count = 0;
    const int unroll = planes > 1 ? TW_UNROLL : 1;
    asmgen_row_process(s, planes, nout, (u8in ? 32 : 64) * unroll, 64 * unroll);

    rasm_set_current_node(r, s->setup);
    i_ldp(r, a64op_w(s->tmp0), a64op_w(s->tmp1), a64op_off(s->impl, ROW_HEADER_SIZE));
    CMT("-rshift, lshift");
    if (flags & SWS_TWIDDLE_SHIFT_RIGHT)
        i_dup(r, vr, a64op_w(s->tmp0));
    if (flags & SWS_TWIDDLE_SHIFT_LEFT)
        i_dup(r, vl, a64op_w(s->tmp1));

    RasmNode *const block_nodes[2] = { s->loop, s->loop_small };
    for (int b = 0; b < 2; b++) {
        rasm_set_current_node(r, block_nodes[b]);
        if (planes == 1) {
            row_shift_block(s, flags, s->in[0], v[0], vb[0], vr, vl);
            row_store4(s, nout, v[0]);
            continue;
        }
        for (int k = 0; k < planes; k++) {
            for (int u = 0; u < unroll; u++) {
                row_shift_block(s, flags, s->in[k], v[k], vb[k], vr, vl);
                for (int i = 0; i < 4; i++)
                    i_str(r, v_q(v[k][i]), a64op_post(s->out[k], 16));
                CMTF("out[%d]: write 64 bytes", k);
            }
        }
    }
}
/*********************************************************************/
/* Generate all functions described by twiddle_entries.c */
static void asmgen_twiddle(SwsAArch64Context *s)
{
    for (const SwsAArch64TwiddleEntry *entry = twiddle_entries; entry->name; entry++) {
        switch (entry->params.kind) {
        case SWS_TWIDDLE_COPY:  asmgen_row_copy(s, entry);     break;
        case SWS_TWIDDLE_SHIFT: asmgen_row_shift(s, entry);    break;
        case SWS_TWIDDLE_TBL:   asmgen_shuffle(s, entry);      break;
        case SWS_TWIDDLE_LDST:  asmgen_shuffle_ldst(s, entry); break;
        default: av_assert0(0);
        }
        if (s->rctx->error)
            return;
    }
}
