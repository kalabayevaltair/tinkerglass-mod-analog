// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * beep.c — Preload buzzer service inside dji_glasses for Field Toolkit Finder Mode.
 * Uses the exact verified DJI BuzzerManager symbols from tinkerglass-mod-sounds:
 *   _ZN13BuzzerManager11getInstanceEv
 *   _ZN13BuzzerManager8playBackEiii
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include "tg.h"
#include "beep.h"

typedef void *(*buzzer_inst_fn)(void);
typedef int (*buzzer_play_back_fn)(void *, int, int, int);

static const tg_host *H;
static buzzer_inst_fn g_inst;
static buzzer_play_back_fn g_play_back;
static int g_fd = -1;

static int open_sock(const char *path)
{
    struct sockaddr_un a;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    if (snprintf(a.sun_path, sizeof a.sun_path, "%s", path) >= (int)sizeof a.sun_path) return -1;
    struct stat st;
    if (lstat(path, &st) == 0) {
        if (!S_ISSOCK(st.st_mode)) return -1;
        unlink(path);
    }
    int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0 || fcntl(fd, F_SETFL, O_NONBLOCK) < 0 ||
        bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        close(fd);
        return -1;
    }
    chmod(path, 0666);
    return fd;
}

static void *beep_worker(void *arg)
{
    (void)arg;
    for (;;) {
        struct pollfd p = { .fd = g_fd, .events = POLLIN };
        int r = poll(&p, 1, 1000);
        if (r <= 0) continue;
        /* Drain queue and play only the most recent request (no backlog buildup) */
        analog_beep_req_t latest = { 0 };
        int have = 0;
        for (int i = 0; i < 32; i++) {
            analog_beep_req_t req;
            ssize_t n = recv(g_fd, &req, sizeof req, 0);
            if (n < 0) break;
            if (n == (ssize_t)sizeof req && req.magic == ANALOG_BEEP_MAGIC) {
                latest = req;
                have = 1;
            }
        }
        if (!have) continue;
        int hz = latest.hz < 1500 ? 1500 : latest.hz > 5000 ? 5000 : latest.hz;
        int duty = latest.duty < 1 ? 1 : latest.duty > 30 ? 30 : latest.duty;
        int ms = latest.ms < 10 ? 10 : latest.ms > 200 ? 200 : latest.ms;
        void *mgr = g_inst ? g_inst() : NULL;
        if (mgr && g_play_back) g_play_back(mgr, hz, duty, ms);
    }
    return NULL;
}

int analog_beep_start(const tg_host *host)
{
    H = host;
    g_inst = (buzzer_inst_fn)dlsym(RTLD_DEFAULT, "_ZN13BuzzerManager11getInstanceEv");
    g_play_back = (buzzer_play_back_fn)dlsym(RTLD_DEFAULT, "_ZN13BuzzerManager8playBackEiii");
    if (!g_inst || !g_play_back) {
        TG_LOG(H, TG_WARN, "beep: BuzzerManager symbols not found; finder audio disabled");
        return 0;
    }
    char run[200], sock_path[256];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0)
        snprintf(sock_path, sizeof sock_path, "%s/beep.sock", run);
    else
        analog_beep_socket_path(sock_path, sizeof sock_path);

    g_fd = open_sock(sock_path);
    if (g_fd < 0) {
        TG_LOG(H, TG_WARN, "beep: cannot open %s: %s", sock_path, strerror(errno));
        return 0;
    }
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, beep_worker, NULL);
    pthread_attr_destroy(&a);
    if (r != 0) {
        close(g_fd);
        g_fd = -1;
        TG_LOG(H, TG_WARN, "beep: worker thread failed");
        return 0;
    }
    TG_LOG(H, TG_INFO, "beep: listening on %s", sock_path);
    return 0;
}
