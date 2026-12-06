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
/* SWS_TWIDDLE_COPY */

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

/*********************************************************************/
/* Generate all functions described by twiddle_entries.c */
static void asmgen_twiddle(SwsAArch64Context *s)
{
    for (const SwsAArch64TwiddleEntry *entry = twiddle_entries; entry->name; entry++) {
        switch (entry->params.kind) {
        case SWS_TWIDDLE_COPY: asmgen_row_copy(s, entry); break;
        default: av_assert0(0);
        }
        if (s->rctx->error)
            return;
    }
}
