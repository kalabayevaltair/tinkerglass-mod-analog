// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * beep.h — Unix SOCK_DGRAM bridge to DJI's BuzzerManager::playBack inside dji_glasses.
 * Allows standalone tg_ui apps (Finder Mode) to play short piezo tones safely without
 * touching PWM sysfs directly, respecting DJI's mutex and tinkerglass-mod-sounds.
 */
#ifndef ANALOG_BEEP_H
#define ANALOG_BEEP_H

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "tg_contract.h"

#define ANALOG_BEEP_MAGIC 0x50454542u /* "BEEP" */
#define ANALOG_BEEP_REL   "analog/beep.sock"

typedef struct {
    uint32_t magic;
    uint16_t hz;    /* 1500..5000 Hz */
    uint16_t duty;  /* 1..30 % */
    uint16_t ms;    /* 10..200 ms */
    uint16_t pad;
} analog_beep_req_t;

static inline void analog_beep_socket_path(char *out, size_t n)
{
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, ANALOG_BEEP_REL);
}

/* Client helper (for finder / tools): fire-and-forget non-blocking datagram. */
static inline int analog_beep_send(int *fd_cache, uint16_t hz, uint16_t duty, uint16_t ms)
{
    if (!fd_cache) return -1;
    if (*fd_cache < 0) {
        int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
        if (fd < 0) return -1;
        if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0 || fcntl(fd, F_SETFL, O_NONBLOCK) < 0) {
            close(fd);
            return -1;
        }
        *fd_cache = fd;
    }
    struct sockaddr_un a;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    analog_beep_socket_path(a.sun_path, sizeof a.sun_path);
    analog_beep_req_t req = {
        .magic = ANALOG_BEEP_MAGIC,
        .hz = hz,
        .duty = duty,
        .ms = ms,
        .pad = 0,
    };
    ssize_t w = sendto(*fd_cache, &req, sizeof req, MSG_NOSIGNAL, (struct sockaddr *)&a, sizeof a);
    return w == (ssize_t)sizeof req ? 0 : -1;
}

#ifdef TG_H
/* Preload side (called once from tg_mod_init inside dji_glasses). */
int analog_beep_start(const tg_host *host);
#endif

#endif /* ANALOG_BEEP_H */
