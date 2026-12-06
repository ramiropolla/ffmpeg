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

/* Name of the variant of the function being generated (see s->inorder). */
static const char *twiddle_entry_name(const SwsAArch64Context *s,
                                      const SwsAArch64TwiddleEntry *entry)
{
    return s->inorder ? entry->name_inorder : entry->name;
}

/*********************************************************************/
/* Whole-row frame of all twiddle kernels (see SwsAArch64RowHeader) */

/* Pixels left in the row (see asmgen_row_process()) */
static RasmOp row_left(void)
{
    return a64op_gpx(7);
}

/**
 * Generate the frame of a whole-row kernel with one input and `nout`
 * outputs. The caller inserts the code that processes one block (and
 * increments the data pointers by one block) at s->loop, the code that
 * processes the `left` (1 to block - 1) pixels after the last whole block
 * with scalar code (and increments the data pointers by as many pixels) at
 * s->tail, and the setup code at s->setup.
 *
 * The tail code may use `left`, tmp0, tmp1, x13 and x15 (in[1] and
 * in_bump[1], which are unused since there is only one input), and the
 * setup registers that hold priv, in_size (x2) and out_size (x4).
 */
static void asmgen_row_process(SwsAArch64Context *s, int nout)
{
    RasmContext *r = s->rctx;
    const SwsCompMask omask = SWS_COMP_ELEMS(nout);

    RasmOp width    = a64op_gpx(6);
    RasmOp left     = row_left();
    RasmOp block    = a64op_gpx(8);
    RasmOp in_size  = a64op_gpx(2);  /* reused from bx_start */
    RasmOp out_size = a64op_gpx(4);  /* reused from bx_end */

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
    const int row_tail = rasm_new_label(r, NULL);
    const int row_end  = rasm_new_label(r, NULL);

    rasm_add_label(r, row);                             CMT("row:");
    i_subs(r, left, width, block);                      CMT("left = width - block;");
    i_blo (r, row_tail);                                CMT("if (width < block) goto row_tail;");

    rasm_add_label(r, next);                            CMT("next:");
    s->loop = rasm_get_current_node(r);
    i_subs(r, left, left, block);                       CMT("left -= block;");
    i_bhs (r, next);                                    CMT("if (left >= 0) goto next;");

    rasm_add_label(r, row_tail);                        CMT("row_tail:");
    i_add (r, left, left, block);                       CMT("left += block; /* remaining pixels */");
    i_cmp (r, left, IMM(0));
    i_beq (r, row_end);                                 CMT("if (!left) goto row_end;");
    s->tail = rasm_get_current_node(r);

    rasm_add_label(r, row_end);                         CMT("row_end:");
    i_add(r, s->in[0], s->in[0], s->in_bump[0]);        CMT("in[0] += in_bump[0];");
    LOOP(omask, i) { i_add(r, s->out[i], s->out[i], s->out_bump[i]); CMTF("out[%d] += out_bump[%d];", i, i); }
    i_add(r, s->y, s->y, IMM(1));                       CMT("y += 1;");
    i_cmp(r, s->y, s->y_end);                           CMT("if (y != y_end)");
    i_bne(r, row);                                      CMT("    goto row;");
    if (nsaved)
        asmgen_epilogue(s, saved_regs, nsaved);
    i_ret(r);
}

/**
 * Start and end the loop over the `left` pixels of the tail (after any
 * setup code of the tail, at s->tail).
 */
static int tail_begin(SwsAArch64Context *s)
{
    RasmContext *r = s->rctx;
    const int pixel = rasm_new_label(r, NULL);
    rasm_add_label(r, pixel);                           CMT("pixel:");
    return pixel;
}

static void tail_end(SwsAArch64Context *s, int pixel)
{
    RasmContext *r = s->rctx;
    i_subs(r, row_left(), row_left(), IMM(1));
    i_bne (r, pixel);                                   CMT("if (--left) goto pixel;");
}

/* Load or store one element of `size` (1 or 2) bytes */
static void scalar_ldr(RasmContext *r, int size, RasmOp w, RasmOp addr)
{
    if (size == 1)
        i_ldrb(r, w, addr);
    else
        i_ldrh(r, w, addr);
}

static void scalar_str(RasmContext *r, int size, RasmOp w, RasmOp addr)
{
    if (size == 1)
        i_strb(r, w, addr);
    else
        i_strh(r, w, addr);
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

/**
 * Tail of the tbl shuffle, one pixel at a time, shared by all tbl kernels
 * with `nout` outputs, which call it with bl. The input pixel (at most 16
 * bytes) is copied to a buffer on the stack, followed by the clear values
 * of one output pixel, and each output byte is then taken from that buffer
 * with the byte map (see SwsAArch64ShuffleTail), whose address the caller
 * passes in tmp0.
 *
 * It takes the registers of the tail of asmgen_row_process(), and
 * increments in[0] and out[] by `left` pixels.
 */
static int asmgen_shuffle_tail_func(SwsAArch64Context *s, int nout)
{
    RasmContext *r = s->rctx;

    char name[64];
    snprintf(name, sizeof(name), "ff_sws_twiddle_tbl_tail%s_neon",
             nout > 1 ? (nout == 3 ? "_x3" : nout == 2 ? "_x2" : "_x4") : "");
    const int func = rasm_func_begin(r, name, false, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));

    RasmOp in_size  = a64op_gpx(2);
    RasmOp out_size = a64op_gpx(4);
    RasmOp map      = s->tmp0;
    RasmOp ptr      = s->tmp1;
    RasmOp count    = a64op_gpx(15);
    RasmOp byte     = a64op_gpx(13);
    RasmOp sp       = a64op_sp();

    const int pixel    = rasm_new_label(r, NULL);
    const int copy_in  = rasm_new_label(r, NULL);
    const int copy_out = rasm_new_label(r, NULL);

    i_sub (r, sp, sp, IMM(32));
    i_ldp (r, byte, count, a64op_off(map, 16));
    i_stp (r, byte, count, a64op_off(sp, 16));          CMT("buf[16..31] = tail->clear;");
    rasm_add_label(r, pixel);                           CMT("pixel:");
    i_add (r, ptr, sp, IMM(0));
    i_mov (r, count, in_size);
    rasm_add_label(r, copy_in);                         CMT("copy_in:");
    i_ldrb(r, a64op_w(byte), a64op_post(s->in[0], 1));
    i_strb(r, a64op_w(byte), a64op_post(ptr, 1));      CMT("buf[i] = *in[0]++;");
    i_subs(r, count, count, IMM(1));
    i_bne (r, copy_in);
    i_mov (r, count, out_size);
    rasm_add_label(r, copy_out);                        CMT("copy_out:");
    i_ldrb(r, a64op_w(byte), a64op_post(map, 1));
    i_add (r, ptr, sp, byte);
    i_ldrb(r, a64op_w(byte), a64op_base(ptr));         CMT("byte = buf[tail->map[j]];");
    for (int o = 0; o < nout; o++)
        i_strb(r, a64op_w(byte), a64op_post(s->out[o], 1));
    i_subs(r, count, count, IMM(1));
    i_bne (r, copy_out);
    i_sub (r, map, map, out_size);                      CMT("rewind map");
    i_subs(r, row_left(), row_left(), IMM(1));
    i_bne (r, pixel);                                   CMT("if (--left) goto pixel;");
    i_add (r, sp, sp, IMM(32));
    i_ret (r);
    return func;
}

static void asmgen_shuffle(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry,
                           int tail_func)
{
    const SwsAArch64TwiddleParams *p = &entry->params;
    const int nout = p->num_out;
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

    rasm_func_begin(r, twiddle_entry_name(s, entry), true, false);
    asmgen_process_frame(s, SWS_COMP_ELEMS(1), SWS_COMP_ELEMS(nout));

    s->extra_regs_count = 0;
    s->extra_regs[s->extra_regs_count++] = a64op_lr(); /* for the tail call */
    asmgen_row_process(s, nout);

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

    /* Shuffle one block. */
    rasm_set_current_node(r, s->loop);
    {
        /**
         * On out-of-order cores, prefetch the input when each iteration reads at
         * least a whole cache line. When the output streams to DRAM, the loop is
         * fast enough to issue its loads ahead of the hardware prefetcher
         * (measured on Cortex-A76). Kernels that read less would prefetch each
         * line more than once, which costs more than it gains in cache.
         */
        if (!s->inorder && l.in_bytes >= 64) {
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
        for (int o = 0; o < nout; o++) {
            if (!s->inorder && !(l.out_bytes & 15))
                i_add(r, s->out[o], s->out[o], IMM(l.out_bytes));
        }
        CMTF("write %d bytes", l.out_bytes);
    }

    /* Tail (see asmgen_shuffle_tail_func()) */
    rasm_set_current_node(r, s->tail);
    i_add(r, s->tmp0, s->impl, IMM(ROW_HEADER_SIZE + 16 * num_load));
    CMT("tmp0 = &priv->tail;");
    i_bl (r, rasm_op_label(tail_func));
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
    asmgen_row_process(s, nout);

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
    rasm_set_current_node(r, s->loop);
    {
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

    /**
     * Tail, one pixel at a time: each output element is loaded from its
     * input element, or taken from the clear value (the first element of
     * the clear values in priv).
     */
    RasmOp wval = a64op_gpw(13);
    RasmOp wclr = a64op_gpw(15);
    rasm_set_current_node(r, s->tail);
    if (num_clr)
        scalar_ldr(r, size, wclr, a64op_off(s->impl, ROW_HEADER_SIZE));
    const int pixel = tail_begin(s);
    for (int k = 0; k < no; k++) {
        RasmOp w = wclr;
        if (ldst->src[k] >= 0) {
            w = wval;
            scalar_ldr(r, size, w, a64op_off(s->in[0], ldst->src[k] * size));
        }
        for (int o = 0; o < nout; o++)
            scalar_str(r, size, w, a64op_post(s->out[o], size));
        CMTF("out[%d] = %s;", k, ldst->src[k] >= 0 ? "in" : "clear");
    }
    i_add(r, s->in[0], s->in[0], IMM(ni * size));
    tail_end(s, pixel);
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
    asmgen_row_process(s, nout);

    rasm_set_current_node(r, s->loop);
    i_ldp(r, v_q(v[0]), v_q(v[1]), a64op_post(s->in[0], 32));
    i_ldp(r, v_q(v[2]), v_q(v[3]), a64op_post(s->in[0], 32));
    CMT("read 64 bytes");
    row_store4(s, nout, v);

    /* Tail, one byte at a time */
    RasmOp left  = row_left();
    RasmOp wbyte = a64op_gpw(13);
    const int byte = rasm_new_label(r, NULL);
    rasm_set_current_node(r, s->tail);
    i_mul (r, left, left, a64op_gpx(4));                CMT("left *= out_size;");
    rasm_add_label(r, byte);                            CMT("byte:");
    i_ldrb(r, wbyte, a64op_post(s->in[0], 1));
    for (int o = 0; o < nout; o++)
        i_strb(r, wbyte, a64op_post(s->out[o], 1));
    i_subs(r, left, left, IMM(1));
    i_bne (r, byte);                                    CMT("if (--left) goto byte;");
}

/**
 * SWS_TWIDDLE_SHIFT: 32 pixels per block of (u8 or u16 input): optional
 * byte swap, logical right shift, left shift, optional byte swap, written
 * as u16 to num_out planes. The shift amounts are loaded from priv
 * (after the row header), the right shift amount negated, for ushl.
 */
static void asmgen_row_shift(SwsAArch64Context *s, const SwsAArch64TwiddleEntry *entry)
{
    const SwsAArch64TwiddleParams *p = &entry->params;
    const int nout  = p->num_out;
    const int flags = p->flags;
    const bool u8in = flags & SWS_TWIDDLE_SHIFT_U8IN;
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
    asmgen_row_process(s, nout);

    rasm_set_current_node(r, s->setup);
    i_ldp(r, a64op_w(s->tmp0), a64op_w(s->tmp1), a64op_off(s->impl, ROW_HEADER_SIZE));
    CMT("-rshift, lshift");
    if (flags & SWS_TWIDDLE_SHIFT_RIGHT)
        i_dup(r, vr, a64op_w(s->tmp0));
    if (flags & SWS_TWIDDLE_SHIFT_LEFT)
        i_dup(r, vl, a64op_w(s->tmp1));

    rasm_set_current_node(r, s->loop);
    {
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
        for (int i = 0; flags & SWS_TWIDDLE_SHIFT_SWAP && i < 4; i++)
            i_rev16(r, a64op_make_vec(i, 16, 1), a64op_make_vec(i, 16, 1));
        for (int i = 0; flags & SWS_TWIDDLE_SHIFT_RIGHT && i < 4; i++)
            i_ushl(r, v[i], v[i], vr);
        for (int i = 0; flags & SWS_TWIDDLE_SHIFT_LEFT && i < 4; i++)
            i_ushl(r, v[i], v[i], vl);
        for (int i = 0; flags & SWS_TWIDDLE_SHIFT_SWAPO && i < 4; i++)
            i_rev16(r, a64op_make_vec(i, 16, 1), a64op_make_vec(i, 16, 1));
        row_store4(s, nout, v);
    }

    /* Tail, one pixel at a time */
    RasmOp w      = a64op_gpw(13);
    RasmOp rshift = a64op_w(s->tmp0);
    RasmOp lshift = a64op_w(s->tmp1);
    rasm_set_current_node(r, s->tail);
    if (flags & (SWS_TWIDDLE_SHIFT_RIGHT | SWS_TWIDDLE_SHIFT_LEFT)) {
        i_ldp(r, rshift, lshift, a64op_off(s->impl, ROW_HEADER_SIZE));
        CMT("-rshift, lshift");
    }
    if (flags & SWS_TWIDDLE_SHIFT_RIGHT)
        i_neg(r, rshift, rshift);
    const int pixel = tail_begin(s);
    scalar_ldr(r, u8in ? 1 : 2, w, a64op_post(s->in[0], u8in ? 1 : 2));
    if (flags & SWS_TWIDDLE_SHIFT_SWAP)
        i_rev16(r, w, w);
    if (flags & SWS_TWIDDLE_SHIFT_RIGHT)
        i_lsr(r, w, w, rshift);
    if (flags & SWS_TWIDDLE_SHIFT_LEFT)
        i_lsl(r, w, w, lshift);
    if (flags & SWS_TWIDDLE_SHIFT_SWAPO)
        i_rev16(r, w, w);
    for (int o = 0; o < nout; o++)
        i_strh(r, w, a64op_post(s->out[o], 2));
    tail_end(s, pixel);
}
/*********************************************************************/
/* Generate all functions described by twiddle_entries.c */
static void asmgen_twiddle(SwsAArch64Context *s)
{
    /* Shared tails of the tbl kernels, per number of outputs */
    int tbl_tail[5] = { -1, -1, -1, -1, -1 };
    for (const SwsAArch64TwiddleEntry *entry = twiddle_entries; entry->name; entry++) {
        const int nout = entry->params.num_out;
        if (entry->params.kind != SWS_TWIDDLE_TBL || tbl_tail[nout] >= 0)
            continue;
        av_assert0(nout >= 1 && nout <= 4);
        tbl_tail[nout] = asmgen_shuffle_tail_func(s, nout);
        if (s->rctx->error)
            return;
    }

    for (const SwsAArch64TwiddleEntry *entry = twiddle_entries; entry->name; entry++) {
        /* Generate the variants for both kinds of cores of ENTRY_PER_CORE(). */
        for (int inorder = 0; inorder <= !!entry->name_inorder; inorder++) {
            s->inorder = inorder;
            switch (entry->params.kind) {
            case SWS_TWIDDLE_COPY:  asmgen_row_copy(s, entry);     break;
            case SWS_TWIDDLE_SHIFT: asmgen_row_shift(s, entry);    break;
            case SWS_TWIDDLE_TBL:   asmgen_shuffle(s, entry, tbl_tail[entry->params.num_out]); break;
            case SWS_TWIDDLE_LDST:  asmgen_shuffle_ldst(s, entry); break;
            default: av_assert0(0);
            }
            if (s->rctx->error)
                return;
        }
    }
}
