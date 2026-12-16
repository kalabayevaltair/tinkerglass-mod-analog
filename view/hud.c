// SPDX-License-Identifier: AGPL-3.0-or-later
#include "hud.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "tg_contract.h"
#include "../beep.h"
#include "../field_math.h"
#include "../field_pack.h"
#include "../field_telem.h"

/* An antenna's bars. The picture falls apart from -82 to -88 dB (safety.md) */
static int level_bars(int db) { return db >= -55 ? 4 : db >= -65 ? 3 : db >= -75 ? 2 : db >= -85 ? 1 : 0; }

#define HUD_LOW 10              /* looks, 2 s */

static void settle(int *shown, int now, int by) { if (now > *shown + by || now < *shown - by) *shown = now; }

/* A report comes every 2 s. In logs of analog sessions (2026-12-08, 20 to 100 KB/s) the last 64 KB had one in only half
 * of the looks at worst, 256 KB in 97 %. */
#define HUD_BATTERY_TAIL (256 * 1024)

int hud_battery_read(const char *path, int *soc, int *charging, long *at) {
    FILE *f = path && *path ? fopen(path, "re") : NULL;
    if (!f) return 0;
    static char buf[HUD_BATTERY_TAIL + 1];
    size_t got = 0;
    long from = 0;
    if (fseek(f, 0, SEEK_END) == 0) {
        const long n = ftell(f), take = n > HUD_BATTERY_TAIL ? HUD_BATTERY_TAIL : n;
        from = n - take;
        if (take > 0 && fseek(f, from, SEEK_SET) == 0) got = fread(buf, 1, (size_t)take, f);
    }
    fclose(f);
    for (size_t i = 0; i < got; i++) if (!buf[i]) buf[i] = ' ';
    while (got && buf[got - 1] != '\n') got--;          /* a line still being written: 97 could read as 9 */
    buf[got] = 0;
    const char *last = NULL;
    for (const char *q = strstr(buf, "real_soc:"); q; q = strstr(q + 1, "real_soc:")) last = q;
    int v = 0, ch = 0;
    if (!last || sscanf(last, "real_soc:%d", &v) != 1 || v < 0 || v > 100) return 0;
    const char *c = strstr(last, "bat_on_charge:");
    *soc = v;
    *at = from + (last - buf);
    *charging = c && c < last + strcspn(last, "\n") && sscanf(c, "bat_on_charge:%d", &ch) == 1 && ch != 0;
    return 1;
}

void hud_battery_look(hud_battery_t *b, const char *path) {
    int pct, charging;
    long at;
    if (hud_battery_read(path, &pct, &charging, &at) && at != b->at) *b = (hud_battery_t){ pct, charging, 0, at };
    else if (b->missed < HUD_BATTERY_MISSED && ++b->missed == HUD_BATTERY_MISSED) b->pct = -1, b->charging = 0;
}

static int g_battery;                                   /* atomic: the card has a value */
int hud_battery_known(void) { return __atomic_load_n(&g_battery, __ATOMIC_RELAXED); }

void hud_params(const hud_in_t *in, const analog_settings_t *set, hud_shown_t *shown, g3h_params_t *out) {
    static const int ROW[4] = { G3H_R0, G3H_R1, G3H_A2, G3H_A3 };       /* by mask bit */
    memset(out, 0, sizeof *out);
    out->side = set->hud_side;
    out->vpos = set->hud_vpos;
    out->size = set->hud_size;
    out->is_4_3 = in->bars_beside;
    out->batt_pct = in->batt_pct;
    out->batt_charging = in->batt_charging ? 1 : 0;
    out->pack_show = set->pack_counter ? 1 : 0;
    out->pack_count = in->pack_count;
    out->pack_limit = set->pack_limit > 0 ? set->pack_limit : 6;
    out->dist_show = set->show_distance ? 1 : 0;
    out->hist_show = set->hud_rssi_hist ? 1 : 0;
    if (out->hist_show) {
        if (in->rssi_hist) memcpy(out->hist_db, in->rssi_hist, sizeof out->hist_db);
        else memset(out->hist_db, FIELD_HIST_NONE, sizeof out->hist_db);
    }
    float max = 0;
    int best = 0;
    for (int a = 0; a < 4; a++) {
        if (in->ants >> a & 1u) out->used |= 1u << ROW[a];
        if (in->four && in->power[a] > max) max = in->power[a];
    }
    /* always rows for two: the pair in use, or the one in use and its neighbour */
    const unsigned u = out->used, a23 = 1u << G3H_A2 | 1u << G3H_A3, r01 = 1u << G3H_R0 | 1u << G3H_R1;
    out->shown = in->four ? a23 | r01 : u & (u - 1u) ? u : u & r01 ? r01 : a23;
    snprintf(out->channel, sizeof out->channel, "%.2s", in->channel ? in->channel : "");
    /* the colour from the lines on time: 98 % with a good picture, 80 to 95 at the edge of range, 55 to 73 where it tears */
    settle(&shown->sync, in->sync, 5);
    out->quality = shown->sync >= 80 ? 3 : shown->sync >= 60 ? 2 : 1;
    if (!(out->cvbs_ok = in->video)) {              /* NO SIG: no level, no bars */
        shown->low = shown->weak = 0;
        return;
    }
    settle(&shown->db, in->signal_db, 1);
    out->sig_db = shown->db;
    if (out->dist_show) {
        int ref1m = field_effective_rssi_1m(set->vtx_preset, set->rssi_1m, set->rssi_1m_25mw, set->rssi_1m_100mw);
        double dist_m = field_distance_m((double)shown->db, (double)ref1m, set->dist_env);
        field_format_dist(dist_m, 1, out->dist_text, sizeof out->dist_text);
    }
    for (int a = 0; a < 4; a++) {
        if (!(in->ants >> a & 1u)) continue;
        /* with two only the stronger one's level is known: both get it */
        const float down = max > 0 ? 10 * log10f(in->power[a] > max * 1e-6f ? in->power[a] / max : 1e-6f) : 0;
        settle(&shown->ant[a], in->signal_db + (int)lrintf(down), 2);
        out->bars[ROW[a]] = level_bars(shown->ant[a]);
        if (out->bars[ROW[a]] > best) best = out->bars[ROW[a]];
    }
    /* Near the end of range the picture still holds (at -81 dB, 2026-12-13): amber by the level, when it has stayed down.
     * A fading signal crosses one bar many times a second. */
    if (best <= 1) shown->low += shown->low < HUD_LOW; else shown->low -= shown->low > 0;
    if (shown->low == HUD_LOW) shown->weak = 1; else if (!shown->low) shown->weak = 0;
    if (shown->weak && out->quality > 2) out->quality = 2;
}

static void hud_withdraw(hud_out_t *o) {
    if (unlink(o->path) == 0 || errno == ENOENT) {
        if (o->map) { munmap(o->map, o->len); o->map = NULL; }
    }
}

int hud_publish(hud_out_t *o, const g3h_cache_t *c) {
    if (!c->main_valid) {
        const int u = unlink(o->path);
        if (u < 0 && errno != ENOENT) return -1;                 /* the next call tries again */
        if (o->map) { munmap(o->map, o->len); o->map = NULL; return 1; }
        return u == 0 ? 1 : 0;
    }
    tg_popup_hdr *m = o->map;
    if (m && m->x == c->main_x && m->y == c->main_y && m->w == c->main_w && m->h == c->main_h)
        return tg_popup_write_card(m, c->main_px, c->main_w, 1);
    /* a new place or size: a new file, complete before it is renamed into place */
    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.new", o->path);
    const size_t len = sizeof(tg_popup_hdr) + (size_t)c->main_w * (size_t)c->main_h * 4;
    const int fd = open(tmp, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);    /* NO SIG: do not leave stale bars */
        return -1;
    }
    /* blocks reserved, not a sparse file: a full run directory fails here, not as SIGBUS on a write to the map */
    m = posix_fallocate(fd, 0, (off_t)len) == 0 ? mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
    close(fd);
    if (m == MAP_FAILED) {
        unlink(tmp);
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);
        return -1;
    }
    *m = (tg_popup_hdr){ .magic = TG_POPUP_MAGIC, .x = c->main_x, .y = c->main_y, .w = c->main_w, .h = c->main_h };
    tg_popup_write_card(m, c->main_px, c->main_w, 1);
    if (rename(tmp, o->path) < 0) {
        munmap(m, len);
        unlink(tmp);
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);
        return -1;
    }
    if (o->map) munmap(o->map, o->len);
    o->map = m;
    o->len = len;
    return 1;
}

static struct {
    pthread_t th;
    int on, lock;
    int quit;                       /* an eventfd: a stop does not wait for the next look */
    hud_sample_fn sample;
    const char *config;
} R = { .quit = -1, .lock = -1 };

/* 50 ms (~20 Hz telemetry; HUD redraws every 4th tick = 200 ms); 1 at once when stopping */
static int wait_quit(int ms) { return poll(&(struct pollfd){ R.quit, POLLIN, 0 }, 1, ms) > 0; }
static g3h_cache_t g_cache;                         /* ~1.2 MB */

static int64_t hud_mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void run_path(char *out, size_t n, const char *name) {
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, name);
}

/* Non-blocking check: returns 1 if an interactive popup (e.g. Drone Finder / menu) holds popup.lock. */
static int popup_is_open(void) {
    char p[256];
    run_path(p, sizeof p, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int busy = flock(fd, LOCK_SH | LOCK_NB) < 0 && errno == EWOULDBLOCK;
    close(fd);
    return busy;
}

static void telem_publish(analog_telem_writer_t *tw, const hud_in_t *in, int64_t now_ms) {
    if (!tw || !tw->map) return;
    analog_telem_t t = { 0 };
    t.ants_mask = in->ants;
    t.ts_ms = now_ms;
    t.pid = (int32_t)getpid();
    t.freq_mhz = in->freq_mhz;
    t.signal_db = in->signal_db;
    t.four = in->four;
    t.video = in->video;
    t.sync = in->sync;
    snprintf(t.channel, sizeof t.channel, "%.7s", in->channel ? in->channel : "");
    float max_p = 0.0f;
    for (int a = 0; a < 4; a++) {
        t.ant_power[a] = in->power[a];
        if (in->four && in->power[a] > max_p) max_p = in->power[a];
    }
    for (int a = 0; a < 4; a++) {
        if (in->four && max_p > 0.0f) {
            float ratio = in->power[a] > max_p * 1e-6f ? in->power[a] / max_p : 1e-6f;
            t.ant_db[a] = in->signal_db + (int32_t)lrintf(10.0f * log10f(ratio));
        } else {
            t.ant_db[a] = (in->ants >> a & 1u) ? in->signal_db : -120;
        }
    }
    analog_telem_write(tw, &t);
}

static void *run(void *arg) {
    (void)arg;
    const struct sched_param sp = { 0 };            /* not the viewer's real-time priority: last in line */
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    setpriority(PRIO_PROCESS, 0, 10);
    hud_out_t out = { .map = NULL };
    run_path(out.path, sizeof out.path, TG_FILE_OVERLAY);
    /* Open live telemetry writer only when run/analog already exists (tgd creates it on device) */
    analog_telem_writer_t telem = { 0 };
    char tdir[256], tpath[256];
    run_path(tdir, sizeof tdir, "analog");
    struct stat st_tdir;
    if (stat(tdir, &st_tdir) == 0 && S_ISDIR(st_tdir.st_mode)) {
        run_path(tpath, sizeof tpath, ANALOG_TELEM_REL);
        analog_telem_writer_open(&telem, tpath);
    }
    /* Pack counter state file in data/analog/packs.state */
    char pack_path[256];
    snprintf(pack_path, sizeof pack_path, "%s/%s", TG_PATH_ANALOG_DIR, FIELD_PACK_FILE);
    int init_packs = 0;
    (void)field_pack_read(pack_path, &init_packs);
    field_pack_t pack;
    field_pack_init(&pack, init_packs);
    struct stat pack_st = { 0 };
    (void)stat(pack_path, &pack_st);

    /* The lock is what core.display shows the card for; it goes with this process, also when it crashes. Taken here,
     * not on the viewer's way, and tried again: core.display's look holds it shared for a moment every 20 ms, and a
     * viewer that is restarting may still hold it. */
    for (int warned = 0; flock(R.lock, LOCK_EX | LOCK_NB) < 0; warned = 1) {
        if (!warned) fprintf(stderr, "hud: the overlay is taken, trying again\n");
        if (wait_quit(200)) { analog_telem_writer_close(&telem); return NULL; }
    }
    unlink(out.path);                               /* a previous writer's, e.g. after a crash; core.display drops it */
    analog_settings_t set;
    settings_read(R.config, &set);
    hud_shown_t shown = { 0 };
    hud_battery_t batt = HUD_BATTERY_NONE;
    field_rssi_alert_t rssi_alert = { 0 };
    field_rssi_hist_t rssi_hist;
    field_rssi_hist_init(&rssi_hist);
    int8_t hist_buf[FIELD_HIST_LEN];
    int beep_fd = -1;
    for (unsigned tick = 0;; tick++) {
        const int64_t now_ms = hud_mono_ms();
        hud_in_t in;
        memset(&in, 0, sizeof in);
        R.sample(&in);
        telem_publish(&telem, &in, now_ms);
        if (set.rssi_alert_db < 0 &&
            field_rssi_alert_tick(&rssi_alert, (float)in.signal_db, in.video,
                                  set.rssi_alert_db, now_ms, FIELD_ALERT_COOLDOWN_MS) &&
            !popup_is_open()) {
            (void)analog_beep_send(&beep_fd, 2500, 12, 65);
        }
        if (tick % 4 == 0) {
            const unsigned hud_tick = tick / 4;
            if (hud_tick % 5 == 0) {
                settings_read(R.config, &set);   /* live, as Settings changes them */
                /* Pick up external reset (e.g. "Reset pack counter" action) */
                struct stat cur_st;
                if (stat(pack_path, &cur_st) == 0 &&
                    (cur_st.st_ino != pack_st.st_ino || cur_st.st_mtim.tv_sec != pack_st.st_mtim.tv_sec ||
                     cur_st.st_mtim.tv_nsec != pack_st.st_mtim.tv_nsec)) {
                    int ext = 0;
                    if (field_pack_read(pack_path, &ext) == 0 && ext != pack.count)
                        field_pack_init(&pack, ext);
                    pack_st = cur_st;
                }
            }
            if (hud_tick % 10 == 0) hud_battery_look(&batt, TG_PATH_BLACKBOX_LOG);
            if (set.pack_counter && field_pack_tick(&pack, in.video, now_ms, (int64_t)set.pack_gap_s * 1000)) {
                if (field_pack_write(pack_path, pack.count) == 0) (void)stat(pack_path, &pack_st);
            }
            (void)field_rssi_hist_push(&rssi_hist, in.signal_db, in.video, now_ms);
            if (set.hud_rssi_hist) {
                field_rssi_hist_copy(&rssi_hist, hist_buf);
                in.rssi_hist = hist_buf;
            }
            in.batt_pct = batt.pct;
            in.batt_charging = batt.charging;
            in.pack_count = pack.count;
            g3h_params_t p;
            hud_params(&in, &set, &shown, &p);
            g3h_update_cache(&g_cache, &p);
            const int published = hud_publish(&out, &g_cache) >= 0;       /* else the card may still say --% */
            __atomic_store_n(&g_battery, published && g_cache.main_valid && batt.pct >= 0, __ATOMIC_RELAXED);
        }
        if (wait_quit(50)) break;
    }
    if (beep_fd >= 0) close(beep_fd);
    analog_telem_writer_close(&telem);
    g_cache.main_valid = 0;
    hud_publish(&out, &g_cache);                    /* the card goes with the picture */
    return NULL;
}

void hud_start(hud_sample_fn sample, const char *config) {
    char lock[300];
    run_path(lock, sizeof lock, TG_FILE_OVERLAY_LOCK);
    R.lock = open(lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);   /* locked by the thread */
    if (R.lock < 0) {
        fprintf(stderr, "hud: no overlay (no run directory)\n");
        return;
    }
    R.sample = sample;
    R.config = config;
    R.quit = eventfd(0, EFD_CLOEXEC);
    R.on = R.quit >= 0 && pthread_create(&R.th, NULL, run, NULL) == 0;
    if (!R.on) hud_stop();                          /* no writer: no lock kept either */
}

void hud_stop(void) {
    if (R.on) {
        eventfd_write(R.quit, 1);
        pthread_join(R.th, NULL);
        R.on = 0;
    }
    if (R.quit >= 0) close(R.quit);
    if (R.lock >= 0) close(R.lock);
    R.quit = R.lock = -1;
}
