;******************************************************************************
;* AVX-512 horizontal line scaling functions
;* Copyright 2020 Google LLC
;* Copyright (c) 2011 Ronald S. Bultje <rsbultje@gmail.com>
;* Copyright (c) 2026 Niklas Haas <ffmpeg@haasn.dev>
;*
;* This file is part of FFmpeg.
;*
;* FFmpeg is free software; you can redistribute it and/or
;* modify it under the terms of the GNU Lesser General Public
;* License as published by the Free Software Foundation; either
;* version 2.1 of the License, or (at your option) any later version.
;*
;* FFmpeg is distributed in the hope that it will be useful,
;* but WITHOUT ANY WARRANTY; without even the implied warranty of
;* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
;* Lesser General Public License for more details.
;*
;* You should have received a copy of the GNU Lesser General Public
;* License along with FFmpeg; if not, write to the Free Software
;* Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
;******************************************************************************

%include "libavutil/x86/x86util.asm"

SECTION_RODATA 64

odd_tap: times 16 dd 0x10000

int19_max: dd 0x7ffff

SECTION .text

;-----------------------------------------------------------------------------
; horizontal line scaling
;
; void hscale<srcBits>to<dstBits>_<filterSize>_<opt>
;                   (enum AVPixelFormat src_format, int16_t *dst,
;                    int dstW, const uint8_t *src,
;                    const int16_t *filter,
;                    const int32_t *filterPos, int filterSize);
;
; Horizontally filter blocks of 16 output pixels by reading a 64 byte input
; window and permuting inside a vector using vpermb/vpermw.
;-----------------------------------------------------------------------------

%macro SCALE_FUNC 3
%assign src_bits %2
%assign dst_bits %3
%assign src_bpp  src_bits > 8 ? 2 : 1

cglobal hscale%2to%3_%1, 7, 10, 5, pos0, dst, w, srcmem, filter, fltpos, fltsize, count, inner, lim
    xor countq, countq
    movsxd wq, wd
%ifidn %1, X4
    shr fltsized, 2
%endif
    movsxd limq, [fltposq + wq * 4 - 4]
    sub limq, 64 / src_bpp - 2
%if src_bits == 8
    mov pos0q, 0x5555555555555555
    kmovq k1, pos0q
%endif
.loop:
    movu m1, [fltposq]
    movsxd pos0q, [fltposq]
    cmp pos0q, limq
    cmovg pos0q, limq
    vpbroadcastd m2, pos0d
    psubd m1, m2
    pslld m2, m1, 16
    por m1, m2
    paddd m1, [odd_tap]
    lea pos0q, [srcmemq + pos0q * src_bpp]
%ifidn %1, X4
    pxor m3, m3
    pxor m4, m4
    xor innerq, innerq
.innerloop:
%endif
%if src_bits == 8
    vpermb m0{k1}{z}, m1, [pos0q]
    vpermb m2{k1}{z}, m1, [pos0q + 2]
%else
    vpermw m0, m1, [pos0q]
    vpermw m2, m1, [pos0q + 4]
%endif
    vpmaddwd m0, m0, [filterq]
    vpmaddwd m2, m2, [filterq + 0x40]
    add filterq, 0x80
%ifidn %1, X4
    paddd m3, m0
    paddd m4, m2
    add pos0q, 4 * src_bpp
    add innerq, 1
    cmp innerq, fltsizeq
    jl .innerloop
    paddd m0, m3, m4
%else
    paddd m0, m2
%endif
    vpsrad m0, src_bits + 14 - dst_bits
%if dst_bits == 15
    vpmovsdw [dstq + countq * 2], m0
%else ; dst_bits == 19
    vpminsd m0, m0, [int19_max] {1to16}
    movu [dstq + countq * 4], m0
%endif
    add fltposq, 0x40
    add countq, 0x10
    cmp countq, wq
    jl .loop
RET
%endmacro

%macro SCALE_FUNCS 1 ; src_bits
SCALE_FUNC 4,  %1, 15
SCALE_FUNC X4, %1, 15
SCALE_FUNC 4,  %1, 19
SCALE_FUNC X4, %1, 19
%endmacro

%if ARCH_X86_64
%if HAVE_AVX512ICL_EXTERNAL
INIT_ZMM avx512icl
SCALE_FUNCS  8
SCALE_FUNCS  9
SCALE_FUNCS 10
SCALE_FUNCS 12
SCALE_FUNCS 14
%endif
%endif
