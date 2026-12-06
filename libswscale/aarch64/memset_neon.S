/*
 * Copyright (c) 2012-2020, Arm Limited.
 * Copyright (c) 2025 Ramiro Polla
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include "libavutil/aarch64/asm.S"

#define dstin   x0
#define val     x1
#define valw    w1
#define count   x2
#define dst     x3
#define dstend  x4

.macro MEMSET_LONG
        /* Set more than 96 bytes using q0. */
        bic             dst, dstin, #15
        str             q0, [dstin]
        add             dst, dst, #16           /* first 16-byte boundary after dstin */
        sub             count, dstend, dst
        sub             count, count, #64       /* bytes left after the next 64 */
        /* Post-indexed str is faster than stp or offsets on Cortex-A55. */
0:      str             q0, [dst], #16
        str             q0, [dst], #16
        str             q0, [dst], #16
        str             q0, [dst], #16
        subs            count, count, #64
        b.hi            0b
        /* Set the last 1..64 bytes. */
        stp             q0, q0, [dstend, #-64]
        stp             q0, q0, [dstend, #-32]
.endm

function ff_sws_memset16_neon, export=1, align=6
        dup             v0.8h, valw
        add             dstend, dstin, count, lsl #1
        cmp             count, #48
        b.ls            .Lmemset16_small
        MEMSET_LONG
        ret
        .p2align 4
.Lmemset16_small:
        mov             val, v0.d[0]
        /* Set 0..48 halfwords. */
        tbz             count, #5, 4f
        stp             q0, q0, [dstin]
        stp             q0, q0, [dstend, #-32]
        stp             q0, q0, [dstin, #32]
        ret
        .p2align 4
4:      tbz             count, #4, 3f
        stp             q0, q0, [dstin]
        stp             q0, q0, [dstend, #-32]
        ret
3:      tbz             count, #3, 2f
        str             q0, [dstin]
        str             q0, [dstend, #-16]
        ret
2:      tbz             count, #2, 1f
        str             val, [dstin]
        str             val, [dstend, #-8]
        ret
1:      cbz             count, 0f
        strh            valw, [dstin]
        tbz             count, #1, 0f
        str             valw, [dstend, #-4]
0:      ret
endfunc

function ff_sws_memset32_neon, export=1, align=6
        dup             v0.4s, valw
        add             dstend, dstin, count, lsl #2
        cmp             count, #24
        b.ls            .Lmemset32_small
        MEMSET_LONG
        ret
        .p2align 4
.Lmemset32_small:
        mov             val, v0.d[0]
        /* Set 0..24 words. */
        tbz             count, #4, 3f
        stp             q0, q0, [dstin]
        stp             q0, q0, [dstend, #-32]
        stp             q0, q0, [dstin, #32]
        ret
        .p2align 4
3:      tbz             count, #3, 2f
        stp             q0, q0, [dstin]
        stp             q0, q0, [dstend, #-32]
        ret
2:      tbz             count, #2, 1f
        str             q0, [dstin]
        str             q0, [dstend, #-16]
        ret
1:      cbz             count, 0f
        str             valw, [dstin]
        tbz             count, #1, 0f
        str             val, [dstend, #-8]
0:      ret
endfunc
