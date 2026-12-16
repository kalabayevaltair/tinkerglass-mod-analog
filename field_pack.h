// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * field_pack.h — Pack Counter state machine and atomic persistence.
 *
 * Counts flown LiPo packs automatically:
 *  - When count == 0, the first sustained analog video lock (>= confirm_ms) sets count = 1.
 *  - Whenever video is lost continuously for >= gap_ms (5-15 s, battery swap on drone)
 *    and then returns continuously for >= confirm_ms, count increments by +1.
 *  - Persisted atomically in packs.state only on count change or explicit reset.
 */
#ifndef ANALOG_FIELD_PACK_H
#define ANALOG_FIELD_PACK_H

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define FIELD_PACK_FILE       "packs.state"
#define FIELD_PACK_CONFIRM_MS 1500
#define FIELD_PACK_MAX        99

typedef struct {
    int count;
    int had_video;
    int armed_swap;
    int64_t video_since_ms;
    int64_t lost_since_ms;
} field_pack_t;

static inline void field_pack_init(field_pack_t *p, int initial_count)
{
    memset(p, 0, sizeof *p);
    if (initial_count < 0) initial_count = 0;
    if (initial_count > FIELD_PACK_MAX) initial_count = FIELD_PACK_MAX;
    p->count = initial_count;
    p->had_video = initial_count > 0 ? 1 : 0;
}

/* Feed current video lock state (1 = video present, 0 = NO SIG) at monotonic time now_ms.
 * Returns 1 if p->count changed, 0 otherwise. */
static inline int field_pack_tick(field_pack_t *p, int video_ok, int64_t now_ms, int64_t gap_ms)
{
    if (gap_ms < 5000) gap_ms = 5000;
    if (video_ok) {
        p->lost_since_ms = 0;
        if (!p->video_since_ms) p->video_since_ms = now_ms;
        if (!p->had_video) {
            if (now_ms - p->video_since_ms >= FIELD_PACK_CONFIRM_MS) {
                p->had_video = 1;
                p->armed_swap = 0;
                if (p->count == 0) {
                    p->count = 1;
                    return 1;
                }
            }
        } else if (p->armed_swap) {
            if (now_ms - p->video_since_ms >= FIELD_PACK_CONFIRM_MS) {
                p->armed_swap = 0;
                if (p->count < FIELD_PACK_MAX) {
                    p->count++;
                    return 1;
                }
            }
        }
    } else {
        p->video_since_ms = 0;
        if (p->had_video) {
            if (!p->lost_since_ms) p->lost_since_ms = now_ms;
            if (now_ms - p->lost_since_ms >= gap_ms) p->armed_swap = 1;
        }
    }
    return 0;
}

static inline int field_pack_read(const char *path, int *out_count)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    char buf[64];
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = 0;
    int v = 0;
    if (sscanf(buf, "count=%d", &v) != 1 || v < 0 || v > FIELD_PACK_MAX) return -1;
    *out_count = v;
    return 0;
}

static inline int field_pack_write(const char *path, int count)
{
    if (count < 0) count = 0;
    if (count > FIELD_PACK_MAX) count = FIELD_PACK_MAX;
    char tmp[320], buf[32];
    if (snprintf(tmp, sizeof tmp, "%s.%d.tmp", path, (int)getpid()) >= (int)sizeof tmp) return -1;
    int len = snprintf(buf, sizeof buf, "count=%d\n", count);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    int ok = write(fd, buf, (size_t)len) == len;
    if (close(fd) < 0) ok = 0;
    if (!ok || rename(tmp, path) < 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

#endif /* ANALOG_FIELD_PACK_H */
