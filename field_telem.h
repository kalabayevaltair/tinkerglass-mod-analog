// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * field_telem.h — Lock-free seqlocked live 4-antenna telemetry shared between
 * analog_view (writer, ~20 Hz) and Finder Mode / tools (reader).
 *
 * Stored as a fixed-size mmap'd file under $TG_RUN_ROOT/analog/telemetry
 * (never renamed or unlinked on updates; zero allocations).
 */
#ifndef ANALOG_FIELD_TELEM_H
#define ANALOG_FIELD_TELEM_H

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg_contract.h"

#define ANALOG_TELEM_MAGIC   0x4d4c5441u /* "ATLM" */
#define ANALOG_TELEM_VERSION 1u
#define ANALOG_TELEM_REL     "analog/telemetry"

/* Antenna index layout matches Sparrow2 dump engine mask bits:
 *   0 = R0 (center crossed)
 *   1 = R1 (center crossed)
 *   2 = A2 (left fold-out)
 *   3 = A3 (right fold-out)
 */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;         /* odd while writing, even when stable */
    uint32_t ants_mask;   /* active antenna bitmask (0x0f = all four) */
    int64_t  ts_ms;       /* CLOCK_MONOTONIC ms */
    int32_t  pid;
    int32_t  freq_mhz;
    int32_t  signal_db;   /* strongest antenna dB */
    int32_t  ant_db[4];   /* per-antenna dB: R0, R1, A2(left), A3(right) */
    float    ant_power[4];/* linear EMA power from g_antnow[4] */
    int32_t  four;        /* 1 when all 4 antennas are active (IQ8X4 / IQ8_MRC4) */
    int32_t  video;       /* 1 when CVBS video is locked */
    int32_t  sync;        /* % lines on time */
    char     channel[8];  /* e.g. "R5" */
} analog_telem_t;

static inline void analog_telem_path(char *out, size_t n)
{
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, ANALOG_TELEM_REL);
}

typedef struct {
    analog_telem_t *map;
    char path[256];
} analog_telem_writer_t;

static inline int analog_telem_writer_open(analog_telem_writer_t *w, const char *path)
{
    memset(w, 0, sizeof *w);
    if (path && *path) snprintf(w->path, sizeof w->path, "%s", path);
    else analog_telem_path(w->path, sizeof w->path);
    /* ensure parent dir exists (best effort for host tests) */
    char dir[256];
    snprintf(dir, sizeof dir, "%s", w->path);
    char *slash = strrchr(dir, '/');
    if (slash) { *slash = 0; mkdir(dir, 0755); }

    int fd = open(w->path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    if (posix_fallocate(fd, 0, (off_t)sizeof(analog_telem_t)) != 0) {
        if (ftruncate(fd, (off_t)sizeof(analog_telem_t)) < 0) { close(fd); return -1; }
    }
    analog_telem_t *m = mmap(NULL, sizeof(analog_telem_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return -1;
    if (m->magic != ANALOG_TELEM_MAGIC || m->version != ANALOG_TELEM_VERSION) {
        memset(m, 0, sizeof *m);
        m->magic = ANALOG_TELEM_MAGIC;
        m->version = ANALOG_TELEM_VERSION;
    }
    w->map = m;
    return 0;
}

static inline void analog_telem_write(analog_telem_writer_t *w, const analog_telem_t *in)
{
    if (!w || !w->map) return;
    analog_telem_t *m = w->map;
    uint32_t seq = __atomic_load_n(&m->seq, __ATOMIC_RELAXED);
    if (seq & 1u) seq++;
    __atomic_store_n(&m->seq, seq + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);

    m->magic = ANALOG_TELEM_MAGIC;
    m->version = ANALOG_TELEM_VERSION;
    m->ants_mask = in->ants_mask;
    m->ts_ms = in->ts_ms;
    m->pid = in->pid;
    m->freq_mhz = in->freq_mhz;
    m->signal_db = in->signal_db;
    memcpy(m->ant_db, in->ant_db, sizeof m->ant_db);
    memcpy(m->ant_power, in->ant_power, sizeof m->ant_power);
    m->four = in->four;
    m->video = in->video;
    m->sync = in->sync;
    memcpy(m->channel, in->channel, sizeof m->channel);

    uint32_t next = seq + 2u;
    if (next == 0) next = 2u;
    __atomic_store_n(&m->seq, next, __ATOMIC_RELEASE);
}

static inline void analog_telem_writer_close(analog_telem_writer_t *w)
{
    if (!w || !w->map) return;
    /* mark inactive by zeroing ts_ms */
    analog_telem_t z = { 0 };
    analog_telem_write(w, &z);
    munmap(w->map, sizeof(analog_telem_t));
    w->map = NULL;
}

typedef struct {
    const analog_telem_t *map;
    ino_t ino;
    char path[256];
} analog_telem_reader_t;

static inline void analog_telem_reader_init(analog_telem_reader_t *r, const char *path)
{
    memset(r, 0, sizeof *r);
    if (path && *path) snprintf(r->path, sizeof r->path, "%s", path);
    else analog_telem_path(r->path, sizeof r->path);
}

static inline void analog_telem_reader_close(analog_telem_reader_t *r)
{
    if (r && r->map) {
        munmap((void *)r->map, sizeof(analog_telem_t));
        r->map = NULL;
        r->ino = 0;
    }
}

/* Returns 1 if a fresh, consistent telemetry snapshot was read, 0 otherwise. */
static inline int analog_telem_read(analog_telem_reader_t *r, analog_telem_t *out, int64_t now_ms, int64_t max_age_ms)
{
    if (!r || !out) return 0;
    struct stat st;
    if (stat(r->path, &st) < 0 || (size_t)st.st_size < sizeof(analog_telem_t)) {
        analog_telem_reader_close(r);
        return 0;
    }
    if (!r->map || st.st_ino != r->ino) {
        analog_telem_reader_close(r);
        int fd = open(r->path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) return 0;
        const analog_telem_t *m = mmap(NULL, sizeof(analog_telem_t), PROT_READ, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) return 0;
        r->map = m;
        r->ino = st.st_ino;
    }
    const analog_telem_t *m = r->map;
    for (int tries = 0; tries < 4; tries++) {
        uint32_t s1 = __atomic_load_n(&m->seq, __ATOMIC_ACQUIRE);
        if (!s1 || (s1 & 1u)) continue;
        analog_telem_t snap = *m;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s2 = __atomic_load_n(&m->seq, __ATOMIC_RELAXED);
        if (s1 != s2) continue;
        if (snap.magic != ANALOG_TELEM_MAGIC || snap.version != ANALOG_TELEM_VERSION) return 0;
        if (snap.ts_ms <= 0) return 0;
        if (max_age_ms > 0 && now_ms > 0 && now_ms - snap.ts_ms > max_age_ms) return 0;
        *out = snap;
        return 1;
    }
    return 0;
}

#endif /* ANALOG_FIELD_TELEM_H */
