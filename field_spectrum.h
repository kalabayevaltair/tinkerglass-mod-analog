// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * field_spectrum.h — Shared 48-channel (R, F, E, B, A, L) 5.8 GHz spectrum
 * table and seqlocked live snapshot IPC between `analog_view spectrum` and
 * the graphical `spectrum` tg_ui app.
 */
#ifndef ANALOG_FIELD_SPECTRUM_H
#define ANALOG_FIELD_SPECTRUM_H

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

#define SPEC_MAGIC      0x43455053u /* "SPEC" */
#define SPEC_VERSION    1u
#define SPEC_REL        "analog/spectrum.live"

#define SPEC_NBANDS     6
#define SPEC_NCH        8
#define SPEC_TOTAL      (SPEC_NBANDS * SPEC_NCH) /* 48 channels: R, F, E, B, A, L */
#define SPEC_RADIO_MIN  5470
#define SPEC_RADIO_MAX  5969
#define SPEC_DBM_NONE   (-127)

static const char SPEC_BAND_LETTER[SPEC_NBANDS + 1] = "RFEBAL";
static const char *const SPEC_BAND_NAME[SPEC_NBANDS] = {
    "Raceband", "Fatshark", "Boscam E", "Boscam B", "Boscam A", "Lowband",
};
/* Exact frequencies matching view/scan.c and channels.c */
static const unsigned short SPEC_MHZ[SPEC_NBANDS][SPEC_NCH] = {
    { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 }, /* R */
    { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 }, /* F */
    { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 }, /* E */
    { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 }, /* B */
    { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 }, /* A */
    { 5333, 5373, 5413, 5453, 5493, 5533, 5573, 5613 }, /* L (L1-L4 untunable on Sparrow2) */
};

static inline int spec_freq_of(int idx)
{
    if (idx < 0 || idx >= SPEC_TOTAL) return 0;
    return SPEC_MHZ[idx / SPEC_NCH][idx % SPEC_NCH];
}

static inline int spec_tunable_idx(int idx)
{
    int f = spec_freq_of(idx);
    return f >= SPEC_RADIO_MIN && f <= SPEC_RADIO_MAX;
}

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;             /* odd = writing, even = complete */
    uint32_t sweeps;          /* completed full sweeps */
    int64_t  ts_ms;           /* CLOCK_MONOTONIC ms of last update */
    int32_t  cursor;          /* channel index 0..47 currently being measured, or -1 */
    int32_t  dbm[SPEC_TOTAL]; /* latest est_dbm per channel, or SPEC_DBM_NONE */
    int32_t  peak[SPEC_TOTAL];/* peak-hold est_dbm per channel, or SPEC_DBM_NONE */
    uint8_t  valid[SPEC_TOTAL]; /* 1 = measured at least once */
} analog_spec_t;

static inline void analog_spec_path(char *out, size_t n)
{
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, SPEC_REL);
}

/* Index (0..47) of the cleanest (lowest RF level) tunable measured channel, or -1 if none yet. */
static inline int spec_cleanest(const analog_spec_t *s)
{
    int best = -1;
    for (int i = 0; i < SPEC_TOTAL; i++) {
        if (!spec_tunable_idx(i) || !s->valid[i]) continue;
        if (best < 0 || s->dbm[i] < s->dbm[best] ||
            (s->dbm[i] == s->dbm[best] && s->peak[i] < s->peak[best])) {
            best = i;
        }
    }
    return best;
}

/* Auto-Find VTX: strongest active signal across standard bands R/F/E/B/A (0..39, excluding Lowband L).
 * Requires dbm >= min_dbm and (when a quiet floor channel exists) at least min_snr_db above the cleanest floor. */
static inline int spec_strongest_vtx(const analog_spec_t *s, int min_dbm, int min_snr_db)
{
    int best = -1;
    const int limit = 5 * SPEC_NCH; /* R, F, E, B, A only (no L1-L8) */
    for (int i = 0; i < limit; i++) {
        if (!spec_tunable_idx(i) || !s->valid[i]) continue;
        if (best < 0 || s->dbm[i] > s->dbm[best] ||
            (s->dbm[i] == s->dbm[best] && s->peak[i] > s->peak[best])) {
            best = i;
        }
    }
    if (best < 0 || s->dbm[best] < min_dbm) return -1;
    if (min_snr_db > 0) {
        const int floor_idx = spec_cleanest(s);
        if (floor_idx >= 0 && s->dbm[best] - s->dbm[floor_idx] < min_snr_db) return -1;
    }
    return best;
}

typedef struct {
    analog_spec_t *map;
    char path[256];
} analog_spec_writer_t;

static inline int analog_spec_writer_open(analog_spec_writer_t *w, const char *path)
{
    memset(w, 0, sizeof *w);
    if (path && *path) snprintf(w->path, sizeof w->path, "%s", path);
    else analog_spec_path(w->path, sizeof w->path);
    char dir[256];
    snprintf(dir, sizeof dir, "%s", w->path);
    char *slash = strrchr(dir, '/');
    if (slash) { *slash = 0; mkdir(dir, 0755); }

    int fd = open(w->path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    if (posix_fallocate(fd, 0, (off_t)sizeof(analog_spec_t)) != 0) {
        if (ftruncate(fd, (off_t)sizeof(analog_spec_t)) < 0) { close(fd); return -1; }
    }
    analog_spec_t *m = mmap(NULL, sizeof(analog_spec_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return -1;
    memset(m, 0, sizeof *m);
    m->magic = SPEC_MAGIC;
    m->version = SPEC_VERSION;
    m->cursor = -1;
    for (int i = 0; i < SPEC_TOTAL; i++) {
        m->dbm[i] = SPEC_DBM_NONE;
        m->peak[i] = SPEC_DBM_NONE;
    }
    w->map = m;
    return 0;
}

static inline void analog_spec_write(analog_spec_writer_t *w, const analog_spec_t *in)
{
    if (!w || !w->map) return;
    analog_spec_t *m = w->map;
    uint32_t seq = __atomic_load_n(&m->seq, __ATOMIC_RELAXED);
    if (seq & 1u) seq++;
    __atomic_store_n(&m->seq, seq + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);

    m->magic = SPEC_MAGIC;
    m->version = SPEC_VERSION;
    m->sweeps = in->sweeps;
    m->ts_ms = in->ts_ms;
    m->cursor = in->cursor;
    memcpy(m->dbm, in->dbm, sizeof m->dbm);
    memcpy(m->peak, in->peak, sizeof m->peak);
    memcpy(m->valid, in->valid, sizeof m->valid);

    uint32_t next = seq + 2u;
    if (next == 0) next = 2u;
    __atomic_store_n(&m->seq, next, __ATOMIC_RELEASE);
}

static inline void analog_spec_writer_close(analog_spec_writer_t *w)
{
    if (!w || !w->map) return;
    munmap(w->map, sizeof(analog_spec_t));
    w->map = NULL;
}

typedef struct {
    const analog_spec_t *map;
    ino_t ino;
    char path[256];
} analog_spec_reader_t;

static inline void analog_spec_reader_init(analog_spec_reader_t *r, const char *path)
{
    memset(r, 0, sizeof *r);
    if (path && *path) snprintf(r->path, sizeof r->path, "%s", path);
    else analog_spec_path(r->path, sizeof r->path);
}

static inline void analog_spec_reader_close(analog_spec_reader_t *r)
{
    if (r && r->map) {
        munmap((void *)r->map, sizeof(analog_spec_t));
        r->map = NULL;
        r->ino = 0;
    }
}

static inline int analog_spec_read(analog_spec_reader_t *r, analog_spec_t *out)
{
    if (!r || !out) return 0;
    struct stat st;
    if (stat(r->path, &st) < 0 || (size_t)st.st_size < sizeof(analog_spec_t)) {
        analog_spec_reader_close(r);
        return 0;
    }
    if (!r->map || st.st_ino != r->ino) {
        analog_spec_reader_close(r);
        int fd = open(r->path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) return 0;
        const analog_spec_t *m = mmap(NULL, sizeof(analog_spec_t), PROT_READ, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) return 0;
        r->map = m;
        r->ino = st.st_ino;
    }
    const analog_spec_t *m = r->map;
    for (int tries = 0; tries < 4; tries++) {
        uint32_t s1 = __atomic_load_n(&m->seq, __ATOMIC_ACQUIRE);
        if (!s1 || (s1 & 1u)) continue;
        analog_spec_t snap = *m;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s2 = __atomic_load_n(&m->seq, __ATOMIC_RELAXED);
        if (s1 != s2) continue;
        if (snap.magic != SPEC_MAGIC || snap.version != SPEC_VERSION) return 0;
        *out = snap;
        return 1;
    }
    return 0;
}

#endif /* ANALOG_FIELD_SPECTRUM_H */
