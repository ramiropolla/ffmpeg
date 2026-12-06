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

#include "config.h"

#if HAVE_SCHED_GETAFFINITY
#ifndef _GNU_SOURCE
# define _GNU_SOURCE
#endif
#include <sched.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cores.h"

#if defined(__linux__)
#include <unistd.h>
#endif
#if SWS_AARCH64_CORES_WIN32
#include <windows.h>
#endif

#include "libavutil/attributes.h"
#include "libavutil/cpu.h"
#include "libavutil/error.h"
#include "libavutil/macros.h"
#include "libavutil/mem.h"
#include "libavutil/thread.h"

#include "../ops_dispatch.h"

#define MAX_CPUS 64

enum CoreKind {
    KIND_UNKNOWN = 0,   /* not identified */
    KIND_INORDER,
    KIND_OOO,           /* or any core not known to be in-order */
};

/**
 * Kind of core from its MIDR_EL1 value. The in-order cores are the
 * "LITTLE" cores of big.LITTLE systems, and the only cores of some
 * low-end ones. Apple has never used in-order cores.
 */
static av_unused enum CoreKind midr_kind(uint64_t midr)
{
    const unsigned implementer = (midr >> 24) & 0xff;
    const unsigned part        = (midr >>  4) & 0xfff;

    switch (implementer) {
    case 0x41: /* Arm */
        switch (part) {
        case 0xd03: /* Cortex-A53 */
        case 0xd04: /* Cortex-A35 */
        case 0xd05: /* Cortex-A55 */
        case 0xd46: /* Cortex-A510 */
        case 0xd80: /* Cortex-A520 */
            return KIND_INORDER;
        }
        break;
    case 0x51: /* Qualcomm */
        switch (part) {
        case 0x801: /* Kryo 2xx Silver (Cortex-A53) */
        case 0x803: /* Kryo 3xx Silver (Cortex-A55) */
        case 0x805: /* Kryo 4xx/5xx Silver (Cortex-A55) */
            return KIND_INORDER;
        }
        break;
    }

    return KIND_OOO;
}

#if defined(__linux__)
/**
 * MIDR_EL1 of each CPU from sysfs (Linux 4.7+). Also works for CPUs that
 * the process may not run on, but not for offline CPUs.
 */
static av_cold void kinds_from_sysfs(enum CoreKind kinds[], int num_cpus)
{
    for (int cpu = 0; cpu < num_cpus; cpu++) {
        char path[80];
        snprintf(path, sizeof(path),
                 "/sys/devices/system/cpu/cpu%d/regs/identification/midr_el1", cpu);
        FILE *f = fopen(path, "r");
        if (!f)
            continue;
        unsigned long long midr;
        if (fscanf(f, "%llx", &midr) == 1)
            kinds[cpu] = midr_kind(midr);
        fclose(f);
    }
}

/**
 * Fallback for CPUs that sysfs did not identify (older kernels, or sysfs
 * not readable, as may be the case on Android): the "CPU implementer" and
 * "CPU part" of each "processor" in /proc/cpuinfo. Only online CPUs are
 * listed.
 */
static av_cold void kinds_from_cpuinfo(enum CoreKind kinds[], int num_cpus)
{
    FILE *f = fopen("/proc/cpuinfo", "r");
    if (!f)
        return;

    int implementer[MAX_CPUS];
    int part[MAX_CPUS];
    for (int i = 0; i < num_cpus; i++)
        implementer[i] = part[i] = -1;

    char line[1024];
    int cpu = -1;
    while (fgets(line, sizeof(line), f)) {
        const char *value = strchr(line, ':');
        if (!value)
            continue;
        value++;
        if (!strncmp(line, "processor", 9)) {
            cpu = strtol(value, NULL, 0);
            if (cpu < 0 || cpu >= num_cpus)
                cpu = -1;
        } else if (cpu >= 0 && !strncmp(line, "CPU implementer", 15)) {
            implementer[cpu] = strtol(value, NULL, 0);
        } else if (cpu >= 0 && !strncmp(line, "CPU part", 8)) {
            part[cpu] = strtol(value, NULL, 0);
        }
    }
    fclose(f);

    for (int i = 0; i < num_cpus; i++) {
        if (kinds[i] == KIND_UNKNOWN && implementer[i] >= 0 && part[i] >= 0) {
            const uint64_t midr = (uint64_t) (implementer[i] & 0xff) << 24 |
                                  (uint64_t) (part[i] & 0xfff) << 4;
            kinds[i] = midr_kind(midr);
        }
    }
}

/* CPU numbers are the ones of sched_getcpu() and rseq.cpu_id. */
static av_cold int detect_kinds(enum CoreKind kinds[MAX_CPUS])
{
    const long num_cpus = sysconf(_SC_NPROCESSORS_CONF);
    if (num_cpus <= 0 || num_cpus > MAX_CPUS)
        return 0;
    kinds_from_sysfs(kinds, num_cpus);
    for (int i = 0; i < num_cpus; i++) {
        if (kinds[i] == KIND_UNKNOWN) {
            kinds_from_cpuinfo(kinds, num_cpus);
            break;
        }
    }
    return num_cpus;
}

#elif SWS_AARCH64_CORES_WIN32
/**
 * MIDR_EL1 of each processor from the registry ("CP 4000"). CPU numbers
 * are the ones of GetCurrentProcessorNumber(), which are relative to the
 * processor group of the thread, so only systems with a single processor
 * group (at most 64 processors) are supported.
 */
static av_cold int detect_kinds(enum CoreKind kinds[MAX_CPUS])
{
    if (GetActiveProcessorGroupCount() != 1)
        return 0;
    const DWORD num_cpus = GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
    if (num_cpus == 0 || num_cpus > MAX_CPUS)
        return 0;

    HKEY key;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE,
                      "HARDWARE\\DESCRIPTION\\System\\CentralProcessor",
                      0, KEY_READ, &key) != ERROR_SUCCESS)
        return 0;
    for (DWORD cpu = 0; cpu < num_cpus; cpu++) {
        char name[16];
        snprintf(name, sizeof(name), "%lu", (unsigned long) cpu);
        DWORD64 midr;
        DWORD size = sizeof(midr);
        if (RegGetValueA(key, name, "CP 4000", RRF_RT_QWORD, NULL,
                         &midr, &size) == ERROR_SUCCESS)
            kinds[cpu] = midr_kind(midr);
    }
    RegCloseKey(key);
    return num_cpus;
}

unsigned ff_sws_aarch64_current_cpu(void)
{
    return GetCurrentProcessorNumber();
}

#else
/**
 * Apple: no in-order cores. Other systems: not implemented, so the cores
 * are not identified, which means that the out-of-order kernels are used.
 */
static av_cold int detect_kinds(enum CoreKind kinds[MAX_CPUS])
{
    return 0;
}
#endif

static SwsAArch64Cores cores;
static AVOnce cores_once = AV_ONCE_INIT;

static av_cold void cores_init(void)
{
    enum CoreKind kinds[MAX_CPUS] = { KIND_UNKNOWN };
    const int num_cpus = detect_kinds(kinds);

    uint64_t inorder = 0;
    int num_inorder = 0;
    for (int i = 0; i < num_cpus; i++) {
        if (kinds[i] == KIND_INORDER) {
            inorder |= UINT64_C(1) << i;
            num_inorder++;
        }
    }
    if (!num_inorder)
        return;

    /* All cores are in-order (and were identified). */
    if (num_inorder == num_cpus) {
        cores.mode = SWS_AARCH64_CORES_INORDER;
        return;
    }

    /**
     * Both kinds of cores (unidentified cores count as out-of-order): only
     * choose on each call if the current CPU number can be read cheaply.
     */
    cores.inorder_mask = inorder;
#if SWS_AARCH64_CORES_RSEQ
    /* __rseq_size is 0 if glibc didn't register the rseq area. */
    if (__rseq_size < offsetof(struct rseq, cpu_id) + sizeof(uint32_t))
        return;
    cores.rseq_cpu_id = __rseq_offset + offsetof(struct rseq, cpu_id);
#elif !SWS_AARCH64_CORES_WIN32
    return;
#endif
    cores.mode = SWS_AARCH64_CORES_DYNAMIC;
}

const SwsAArch64Cores *ff_sws_aarch64_get_cores(void)
{
    ff_thread_once(&cores_once, cores_init);
    return &cores;
}

SwsAArch64CoreMode ff_sws_aarch64_compile_mode(void)
{
    const SwsAArch64Cores *c = ff_sws_aarch64_get_cores();
#if HAVE_SCHED_GETAFFINITY && defined(CPU_ISSET)
    cpu_set_t set;
    if (!c->inorder_mask || sched_getaffinity(0, sizeof(set), &set))
        return c->mode;
    for (int cpu = 0; cpu < CPU_SETSIZE; cpu++) {
        if (CPU_ISSET(cpu, &set) &&
            (cpu >= 64 || !((c->inorder_mask >> cpu) & 1)))
            return c->mode;
    }
    return SWS_AARCH64_CORES_INORDER;
#else
    return c->mode;
#endif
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

int ff_sws_aarch64_compile_dyn(const SwsCompiledOp *ooo, const SwsCompiledOp *inorder,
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
