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

#ifndef SWSCALE_AARCH64_CORES_H
#define SWSCALE_AARCH64_CORES_H

/**
 * Kinds of cores (in-order or out-of-order) of the system, used to choose
 * between kernels scheduled for either kind.
 *
 * The kind of each core only depends on the hardware, so it is detected
 * once per process. The affinity of the process or of its threads is not
 * taken into account, since it can change at any time. On systems with
 * both kinds of cores, the kernel is chosen on each call, by the kind of
 * the core that the calling thread is running on.
 *
 * Misdetection only affects the speed: both kinds of kernels are correct
 * on any core.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"

/**
 * Number of the current CPU on Linux: glibc keeps it up to date in the
 * rseq area of each thread that it registered with the kernel. Including
 * any glibc header (stdint.h above) defines __GLIBC__ and __GLIBC_PREREQ.
 */
#if defined(__linux__) && defined(__GLIBC__)
#if __GLIBC_PREREQ(2, 35)
#include <sys/rseq.h>
#define SWS_AARCH64_CORES_RSEQ 1
#endif
#endif
#ifndef SWS_AARCH64_CORES_RSEQ
#define SWS_AARCH64_CORES_RSEQ 0
#endif

/* Number of the current CPU on Windows (desktop only, for the registry). */
#if defined(_WIN32) && !HAVE_WINRT
#define SWS_AARCH64_CORES_WIN32 1
#else
#define SWS_AARCH64_CORES_WIN32 0
#endif

typedef enum SwsAArch64CoreMode {
    SWS_AARCH64_CORES_OOO = 0,  /* use the out-of-order kernels (default) */
    SWS_AARCH64_CORES_INORDER,  /* all cores are in-order */
    SWS_AARCH64_CORES_DYNAMIC,  /* both kinds: choose on each call */
} SwsAArch64CoreMode;

typedef struct SwsAArch64Cores {
    SwsAArch64CoreMode mode;
    uint64_t inorder_mask;  /* in-order CPUs, if there are both kinds */
#if SWS_AARCH64_CORES_RSEQ
    ptrdiff_t rseq_cpu_id;  /* offset of rseq.cpu_id from the thread pointer */
#endif
} SwsAArch64Cores;

/**
 * Detect the kinds of cores on the first call, and return the result,
 * which is valid for the lifetime of the process. Thread-safe.
 */
const SwsAArch64Cores *ff_sws_aarch64_get_cores(void);

/**
 * Mode to compile kernels for on the calling thread: SWS_AARCH64_CORES_INORDER
 * if its affinity only allows in-order cores, otherwise the mode of the
 * system. Threads created later by the calling thread inherit its affinity.
 */
SwsAArch64CoreMode ff_sws_aarch64_compile_mode(void);

#if SWS_AARCH64_CORES_WIN32
unsigned ff_sws_aarch64_current_cpu(void);
#endif

struct SwsCompiledOp;

/**
 * Combine the compiled ops for out-of-order and in-order cores into one,
 * which runs the variant for the kind of the current core on each call
 * (SWS_AARCH64_CORES_DYNAMIC mode). On success, the references to `ooo`
 * and `inorder` are taken over. Both must have the same block size.
 */
int ff_sws_aarch64_compile_dyn(const struct SwsCompiledOp *ooo,
                               const struct SwsCompiledOp *inorder,
                               struct SwsCompiledOp *out);

/**
 * Whether the calling thread is running on an in-order core. Only valid in
 * SWS_AARCH64_CORES_DYNAMIC mode. The thread may be migrated right after
 * the check, which only affects the speed.
 */
static inline bool ff_sws_aarch64_on_inorder_core(const SwsAArch64Cores *c)
{
#if SWS_AARCH64_CORES_RSEQ
    const char *tp = __builtin_thread_pointer();
    const uint32_t cpu = *(const volatile uint32_t *) (tp + c->rseq_cpu_id);
#elif SWS_AARCH64_CORES_WIN32
    const unsigned cpu = ff_sws_aarch64_current_cpu();
#else
    return false; /* SWS_AARCH64_CORES_DYNAMIC is never set */
#endif
#if SWS_AARCH64_CORES_RSEQ || SWS_AARCH64_CORES_WIN32
    /* rseq.cpu_id is (uint32_t) -1 or -2 if the thread is not registered. */
    return cpu < 64 && ((c->inorder_mask >> cpu) & 1);
#endif
}

#endif /* SWSCALE_AARCH64_CORES_H */
