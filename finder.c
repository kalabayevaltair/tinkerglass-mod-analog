// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * finder — Drone Finder Mode fullscreen overlay (core.display popup via tg_ui)
 * plus `--reset-packs` action for Pack Counter reset.
 *
 * Reads live 20 Hz 4-antenna telemetry from $TG_RUN_ROOT/analog/telemetry
 * (published by analog_view without interrupting live video), displays:
 *   - large smoothed RSSI bar (0.4 s EMA) + sliding 5 s MAX peak
 *   - left/right directional arrow from A2 (left) vs A3 (right) antenna delta
 *   - 4-antenna mini meters (A2, R0, R1, A3)
 *   - approximate distance (~XX m) with Set 1m calibration and Open/Obstacles toggle
 *   - acoustic parktronic beeper over $TG_RUN_ROOT/analog/beep.sock (BuzzerManager)
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg_ui.h"
#include "files_lock.h"
#include "tgc.h"
#include "beep.h"
#include "field_math.h"
#include "field_pack.h"
#include "field_telem.h"

#define POLL_MS       50   /* 20 Hz update loop for smooth RSSI & crisp parktronic timing */
#define TELEM_MAX_AGE 2000
#define RSSI_MIN_DB   (-95.0f)
#define RSSI_MAX_DB   (-20.0f)

/* Palette (0xAARRGGBB) */
#define C_BG       0xf6080c12u
#define C_CARD     0xff121923u
#define C_BORDER   0x38ffffffu
#define C_TEXT     0xffffffffu
#define C_MUTED    0xff8c98a8u
#define C_DIM      0xff2a3340u
#define C_GREEN    0xff34f5a4u
#define C_CYAN     0xff38e0ffu
#define C_AMBER    0xffffb020u
#define C_RED      0xffe5484du

typedef struct {
    int rssi_1m;       /* -75..-10 (Standard / Custom) */
    int rssi_1m_25mw;  /* -75..-10 (25 mW preset) */
    int rssi_1m_100mw; /* -75..-10 (100 mW+ preset) */
    int vtx_preset;    /* FIELD_VTX_STD / 25MW / 100MW / CUSTOM */
    int dist_env;      /* FIELD_ENV_OPEN / FIELD_ENV_OBSTACLES */
    int pack_limit;    /* 1..20 */
} cfg_t;

static char g_cfg_path[TGC_PATH_MAX];
static char g_pack_path[TGC_PATH_MAX];

static void load_cfg(cfg_t *c)
{
    c->rssi_1m = -35;
    c->rssi_1m_25mw = -40;
    c->rssi_1m_100mw = -28;
    c->vtx_preset = FIELD_VTX_STD;
    c->dist_env = FIELD_ENV_OPEN;
    c->pack_limit = 6;
    char buf[4096];
    if (tgc_read(g_cfg_path, buf, sizeof buf) <= 0) return;
    char *save = NULL;
    for (char *line = strtok_r(buf, "\r\n", &save); line; line = strtok_r(NULL, "\r\n", &save)) {
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq++ = 0;
        if (!strcmp(line, "rssi_1m")) {
            int v = atoi(eq);
            if (v >= -75 && v <= -10) c->rssi_1m = v;
        } else if (!strcmp(line, "rssi_1m_25mw")) {
            int v = atoi(eq);
            if (v >= -75 && v <= -10) c->rssi_1m_25mw = v;
        } else if (!strcmp(line, "rssi_1m_100mw")) {
            int v = atoi(eq);
            if (v >= -75 && v <= -10) c->rssi_1m_100mw = v;
        } else if (!strcmp(line, "vtx_preset")) {
            if (!strcmp(eq, "25 mW")) c->vtx_preset = FIELD_VTX_25MW;
            else if (!strcmp(eq, "100 mW+")) c->vtx_preset = FIELD_VTX_100MW;
            else if (!strcmp(eq, "Custom")) c->vtx_preset = FIELD_VTX_CUSTOM;
            else c->vtx_preset = FIELD_VTX_STD;
        } else if (!strcmp(line, "dist_env")) {
            c->dist_env = !strcmp(eq, "Obstacles") ? FIELD_ENV_OBSTACLES : FIELD_ENV_OPEN;
        } else if (!strcmp(line, "pack_limit")) {
            int v = atoi(eq);
            if (v >= 1 && v <= 20) c->pack_limit = v;
        }
    }
}

/* Update a single key=value in config/analog.conf atomically while preserving all other keys. */
static int save_cfg_kv(const char *key, const char *val)
{
    static char cur[8192], out[8192 + 128];
    const int lock = files_lock(g_cfg_path);
    if (lock < 0) return -1;
    const long n = tgc_read(g_cfg_path, cur, sizeof cur);
    if (n < 0) cur[0] = 0;
    int ok = n < 0 ? files_missing(g_cfg_path) : n < (long)sizeof cur - 1;
    int done = 0;
    size_t o = 0;
    const size_t kl = strlen(key);
    for (const char *p = cur; ok && p && *p;) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        int hit = !done && len > kl && !memcmp(p, key, kl) && p[kl] == '=';
        int k = hit ? snprintf(out + o, sizeof out - o, "%s=%s\n", key, val)
                    : snprintf(out + o, sizeof out - o, "%.*s\n", (int)len, p);
        if (hit) done = 1;
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
        p = eol ? eol + 1 : NULL;
    }
    if (ok && !done) {
        int k = snprintf(out + o, sizeof out - o, "%s=%s\n", key, val);
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
    }
    ok = ok && tgc_write_atomic(g_cfg_path, out, o, 0644) == 0;
    close(lock);
    return ok ? 0 : -1;
}

/* ---- vector arrow drawing on tg_ui canvas ----------------------------------- */

static void draw_arrow_left(tg_ui *ui, int cx, int cy, int active, uint32_t col)
{
    uint32_t *px = tg_ui_pixels(ui);
    const uint32_t c = active ? col : C_DIM;
    /* Arrowhead pointing left: tip at cx - 72, base at cx - 10, half-height 54 */
    for (int dx = 0; dx <= 62; dx++) {
        int x = cx - 72 + dx;
        int hh = (dx * 54) / 62;
        for (int y = cy - hh; y <= cy + hh; y++) {
            if (x >= 0 && x < TG_UI_W && y >= 0 && y < TG_UI_H) px[(size_t)y * TG_UI_W + x] = c;
        }
    }
    /* Shaft */
    tg_ui_rect(ui, cx - 12, cy - 22, 84, 44, 6, c);
}

static void draw_arrow_right(tg_ui *ui, int cx, int cy, int active, uint32_t col)
{
    uint32_t *px = tg_ui_pixels(ui);
    const uint32_t c = active ? col : C_DIM;
    /* Arrowhead pointing right: tip at cx + 72, base at cx + 10, half-height 54 */
    for (int dx = 0; dx <= 62; dx++) {
        int x = cx + 72 - dx;
        int hh = (dx * 54) / 62;
        for (int y = cy - hh; y <= cy + hh; y++) {
            if (x >= 0 && x < TG_UI_W && y >= 0 && y < TG_UI_H) px[(size_t)y * TG_UI_W + x] = c;
        }
    }
    /* Shaft */
    tg_ui_rect(ui, cx - 72, cy - 22, 84, 44, 6, c);
}

static uint32_t rssi_color(float db)
{
    if (db >= -45.0f) return C_GREEN;
    if (db >= -62.0f) return C_CYAN;
    if (db >= -76.0f) return C_AMBER;
    return C_RED;
}

static float rssi_frac(float db)
{
    float f = (db - RSSI_MIN_DB) / (RSSI_MAX_DB - RSSI_MIN_DB);
    return f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
}

typedef struct {
    int have_telem;
    analog_telem_t t;
    float smooth_db;
    float max_5s_db;
    int dir;          /* FIELD_DIR_* */
    float lr_diff;    /* A2 - A3 dB */
    int muted;
    int beep_ms;
    int pack_count;
    cfg_t cfg;
    char note[64];
    int64_t note_until_ms;
} view_t;

static void draw_ant_meter(tg_ui *ui, int x, int y, int w, const char *name, int db, int active)
{
    tg_ui_rect(ui, x, y, w, 74, 12, 0xff19222eu);
    tg_ui_text(ui, TG_FONT_STRONG, x + 16, y + 10, name, active ? C_TEXT : C_MUTED);
    char dbs[16];
    if (active) snprintf(dbs, sizeof dbs, "%d dB", db);
    else snprintf(dbs, sizeof dbs, "-- dB");
    const int dw = tg_ui_text_width(ui, TG_FONT_SMALL, dbs);
    tg_ui_text(ui, TG_FONT_SMALL, x + w - 16 - dw, y + 14, dbs, active ? C_CYAN : C_MUTED);
    const int bx = x + 16, by = y + 48, bw = w - 32, bh = 14;
    tg_ui_rect(ui, bx, by, bw, bh, 5, C_DIM);
    if (active) {
        int fw = (int)(rssi_frac((float)db) * (float)bw);
        if (fw < 6) fw = 6;
        tg_ui_rect(ui, bx, by, fw, bh, 5, rssi_color((float)db));
    }
}

static void draw(tg_ui *ui, const view_t *v, int64_t now_ms)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (size_t i = 0; i < (size_t)TG_UI_W * TG_UI_H; i++) px[i] = C_BG;

    /* Header bar */
    tg_ui_rect(ui, 40, 24, TG_UI_W - 80, 102, 18, C_CARD);
    tg_ui_outline(ui, 40, 24, TG_UI_W - 80, 102, 18, 1, C_BORDER);
    const int tw_title = tg_ui_text(ui, TG_FONT_TITLE, 72, 42, "DRONE FINDER", C_TEXT);

    char ch_info[64];
    if (v->have_telem && v->t.channel[0])
        snprintf(ch_info, sizeof ch_info, "%s · %d MHz · %s", v->t.channel, v->t.freq_mhz, v->t.four ? "4-ANT" : "1/2-ANT");
    else
        snprintf(ch_info, sizeof ch_info, "WAITING FOR ANALOG SIGNAL...");
    tg_ui_text(ui, TG_FONT_BODY, 72 + tw_title + 40, 56, ch_info, v->have_telem ? C_CYAN : C_AMBER);

    /* Pack + Beeper status badges on header right */
    char badge[64];
    snprintf(badge, sizeof badge, "PACK %d/%d   ·   BEEPER: %s",
             v->pack_count, v->cfg.pack_limit, v->muted ? "MUTED" : "ON");
    const int bdw = tg_ui_text_width(ui, TG_FONT_STRONG, badge);
    tg_ui_text(ui, TG_FONT_STRONG, TG_UI_W - 72 - bdw, 56, badge, v->muted ? C_AMBER : C_GREEN);

    /* Main RSSI Card (top center) */
    tg_ui_rect(ui, 40, 146, TG_UI_W - 80, 290, 18, C_CARD);
    tg_ui_outline(ui, 40, 146, TG_UI_W - 80, 290, 18, 1, C_BORDER);

    char rssi_s[32], max_s[48], rate_s[48];
    if (v->have_telem) {
        snprintf(rssi_s, sizeof rssi_s, "%+.0f dB", (double)v->smooth_db);
        snprintf(max_s, sizeof max_s, "MAX (5s):  %+.0f dB", (double)v->max_5s_db);
        snprintf(rate_s, sizeof rate_s, "PULSE: %d ms", v->beep_ms);
    } else {
        snprintf(rssi_s, sizeof rssi_s, "-- dB");
        snprintf(max_s, sizeof max_s, "MAX (5s):  -- dB");
        snprintf(rate_s, sizeof rate_s, "PULSE: --");
    }
    const uint32_t rc = v->have_telem ? rssi_color(v->smooth_db) : C_MUTED;
    tg_ui_text(ui, TG_FONT_SMALL, 80, 170, "SMOOTHED RSSI (0.4 s)", C_MUTED);
    tg_ui_text(ui, TG_FONT_TITLE, 80, 200, rssi_s, rc);

    const int mx_x = 560;
    tg_ui_rect(ui, mx_x, 184, 380, 74, 14, 0xff19222eu);
    tg_ui_outline(ui, mx_x, 184, 380, 74, 14, 1, C_BORDER);
    tg_ui_text(ui, TG_FONT_STRONG, mx_x + 24, 206, max_s, C_TEXT);

    const int rt_w = tg_ui_text_width(ui, TG_FONT_BODY, rate_s);
    tg_ui_text(ui, TG_FONT_BODY, TG_UI_W - 80 - rt_w, 208, rate_s, v->muted ? C_MUTED : C_CYAN);

    /* Large RSSI horizontal scale */
    const int bx = 80, by = 288, bw = TG_UI_W - 160, bh = 86;
    tg_ui_rect(ui, bx, by, bw, bh, 16, C_DIM);
    /* Scale ticks at -80, -65, -50, -35 dB */
    static const int TICKS[] = { -85, -70, -55, -40, -25 };
    if (v->have_telem) {
        int fw = (int)(rssi_frac(v->smooth_db) * (float)bw);
        if (fw < 14) fw = 14;
        tg_ui_rect(ui, bx, by, fw, bh, 16, rc);
        /* 5-second MAX peak vertical bar */
        int px_max = bx + (int)(rssi_frac(v->max_5s_db) * (float)bw);
        if (px_max > bx + bw - 8) px_max = bx + bw - 8;
        tg_ui_rect(ui, px_max - 3, by - 8, 6, bh + 16, 3, C_TEXT);
    }
    for (unsigned i = 0; i < sizeof TICKS / sizeof TICKS[0]; i++) {
        int tx = bx + (int)(rssi_frac((float)TICKS[i]) * (float)bw);
        tg_ui_rect(ui, tx, by + bh + 6, 2, 10, 0, C_BORDER);
        char tl[12];
        snprintf(tl, sizeof tl, "%d", TICKS[i]);
        int tw = tg_ui_text_width(ui, TG_FONT_SMALL, tl);
        tg_ui_text(ui, TG_FONT_SMALL, tx - tw / 2, by + bh + 18, tl, C_MUTED);
    }

    /* Middle Left Card: Direction (A2 left vs A3 right) */
    const int dy = 456, dh = 310;
    tg_ui_rect(ui, 40, dy, 1080, dh, 18, C_CARD);
    tg_ui_outline(ui, 40, dy, 1080, dh, 18, 1, C_BORDER);
    tg_ui_text(ui, TG_FONT_SMALL, 76, dy + 22, "DIRECTION (LEFT A2 vs RIGHT A3)", C_MUTED);

    const int acy = dy + 158;
    const int left_on = v->have_telem && v->t.four && v->dir == FIELD_DIR_LEFT;
    const int right_on = v->have_telem && v->t.four && v->dir == FIELD_DIR_RIGHT;
    draw_arrow_left(ui, 230, acy, left_on, C_GREEN);
    draw_arrow_right(ui, 930, acy, right_on, C_GREEN);

    const char *dir_lbl = !v->have_telem ? "NO SIGNAL"
                        : !v->t.four     ? "4-ANT OFF"
                        : left_on        ? "TURN LEFT"
                        : right_on       ? "TURN RIGHT"
                        :                  "ON TARGET";
    const uint32_t dir_col = (!v->have_telem || !v->t.four) ? C_AMBER
                           : (left_on || right_on) ? C_GREEN : C_CYAN;
    const int dlw = tg_ui_text_width(ui, TG_FONT_TITLE, dir_lbl);
    tg_ui_text(ui, TG_FONT_TITLE, 580 - dlw / 2, acy - 36, dir_lbl, dir_col);

    char diff_s[48];
    if (v->have_telem && v->t.four)
        snprintf(diff_s, sizeof diff_s, "A2 - A3: %+.1f dB", (double)v->lr_diff);
    else if (v->have_telem)
        snprintf(diff_s, sizeof diff_s, "Enable 'All four' antennas in Settings");
    else
        snprintf(diff_s, sizeof diff_s, "Tune drone VTX channel first");
    const int dfw = tg_ui_text_width(ui, TG_FONT_SMALL, diff_s);
    tg_ui_text(ui, TG_FONT_SMALL, 580 - dfw / 2, acy + 34, diff_s, C_MUTED);

    /* Middle Right Card: Approximate Distance (~XX m) + Calibration */
    tg_ui_rect(ui, 1144, dy, 736, dh, 18, C_CARD);
    tg_ui_outline(ui, 1144, dy, 736, dh, 18, 1, C_BORDER);
    tg_ui_text(ui, TG_FONT_SMALL, 1180, dy + 22, "ESTIMATED DISTANCE", C_MUTED);

    const int eff_ref1m = field_effective_rssi_1m(v->cfg.vtx_preset, v->cfg.rssi_1m,
                                                  v->cfg.rssi_1m_25mw, v->cfg.rssi_1m_100mw);
    char dist_s[24];
    if (v->have_telem) {
        double d = field_distance_m((double)v->smooth_db, (double)eff_ref1m, v->cfg.dist_env);
        field_format_dist(d, 1, dist_s, sizeof dist_s);
    } else {
        field_format_dist(0.0, 0, dist_s, sizeof dist_s);
    }
    const int dtw = tg_ui_text_width(ui, TG_FONT_TITLE, dist_s);
    tg_ui_text(ui, TG_FONT_TITLE, 1144 + (736 - dtw) / 2, dy + 88, dist_s, v->have_telem ? C_CYAN : C_MUTED);

    char cal_s[96];
    if (v->cfg.vtx_preset != FIELD_VTX_STD) {
        snprintf(cal_s, sizeof cal_s, "1m [%s]: %d dB  ·  ENV: %s (n=%.1f)",
                 field_vtx_preset_name(v->cfg.vtx_preset), eff_ref1m,
                 v->cfg.dist_env == FIELD_ENV_OBSTACLES ? "Obstacles" : "Open",
                 field_env_exponent(v->cfg.dist_env));
    } else {
        snprintf(cal_s, sizeof cal_s, "1m REF: %d dB   ·   ENV: %s (n=%.1f)",
                 eff_ref1m,
                 v->cfg.dist_env == FIELD_ENV_OBSTACLES ? "Obstacles" : "Open",
                 field_env_exponent(v->cfg.dist_env));
    }
    const int clw = tg_ui_text_width(ui, TG_FONT_SMALL, cal_s);
    tg_ui_text(ui, TG_FONT_SMALL, 1144 + (736 - clw) / 2, dy + 184, cal_s, C_TEXT);

    if (v->note[0] && now_ms < v->note_until_ms) {
        const int nw = tg_ui_text_width(ui, TG_FONT_STRONG, v->note);
        tg_ui_rect(ui, 1180, dy + 230, 664, 52, 12, 0x2a34f5a4u);
        tg_ui_outline(ui, 1180, dy + 230, 664, 52, 12, 1, C_GREEN);
        tg_ui_text(ui, TG_FONT_STRONG, 1144 + (736 - nw) / 2, dy + 242, v->note, C_GREEN);
    } else {
        const char *hint1m = "Press OK at 1 m from drone to Set 1m";
        const int hw = tg_ui_text_width(ui, TG_FONT_SMALL, hint1m);
        tg_ui_text(ui, TG_FONT_SMALL, 1144 + (736 - hw) / 2, dy + 244, hint1m, C_MUTED);
    }

    /* Bottom row: 4-antenna individual live meters (A2 left, R0, R1, A3 right) */
    const int ay = 786, aw = 442, ag = 24;
    const int a_on = v->have_telem && v->t.four;
    draw_ant_meter(ui, 40 + 0 * (aw + ag), ay, aw, "A2  (LEFT)",   v->t.ant_db[2], a_on || (v->have_telem && (v->t.ants_mask & 4u)));
    draw_ant_meter(ui, 40 + 1 * (aw + ag), ay, aw, "R0  (CENTER)", v->t.ant_db[0], a_on || (v->have_telem && (v->t.ants_mask & 1u)));
    draw_ant_meter(ui, 40 + 2 * (aw + ag), ay, aw, "R1  (CENTER)", v->t.ant_db[1], a_on || (v->have_telem && (v->t.ants_mask & 2u)));
    draw_ant_meter(ui, 40 + 3 * (aw + ag), ay, aw, "A3  (RIGHT)",  v->t.ant_db[3], a_on || (v->have_telem && (v->t.ants_mask & 8u)));

    /* Footer key hints */
    tg_ui_rect(ui, 40, 886, TG_UI_W - 80, 66, 14, C_CARD);
    tg_ui_text(ui, TG_FONT_BODY, 72, 904,
               "OK: Set 1m calibration     ·     UP/DOWN: Open / Obstacles     ·     LEFT/RIGHT: Mute beeper     ·     BACK: Exit",
               C_TEXT);

    tg_ui_present(ui);
}

int main(int argc, char **argv)
{
    char dir[TGC_PATH_MAX], cfg_dir[TGC_PATH_MAX];
    tgc_path(dir, sizeof dir, TG_PATH_ANALOG_DIR);
    tgc_path(cfg_dir, sizeof cfg_dir, TG_PATH_CONFIG);
    tgc_join(g_pack_path, sizeof g_pack_path, dir, FIELD_PACK_FILE);
    tgc_join(g_cfg_path, sizeof g_cfg_path, cfg_dir, "analog.conf");

    /* Instant non-UI menu action: Reset pack counter */
    if (argc > 1 && !strcmp(argv[1], "--reset-packs")) {
        if (field_pack_write(g_pack_path, 0) == 0) {
            tgc_log('I', "analog", "field: pack counter reset to 0");
            return 0;
        }
        tgc_log('W', "analog", "field: failed to reset %s", g_pack_path);
        return 1;
    }

    tg_ui *ui = tg_ui_open_popup_at("analog", 0, 0, TG_UI_W, TG_UI_H);
    if (!ui) ui = tg_ui_open_popup("analog");
    if (!ui) return 1;
    tg_ui_key_sounds(ui);

    view_t v;
    memset(&v, 0, sizeof v);
    load_cfg(&v.cfg);
    (void)field_pack_read(g_pack_path, &v.pack_count);

    analog_telem_reader_t tr;
    analog_telem_reader_init(&tr, NULL);
    field_ema_t rssi_ema = { 0 };
    field_peak_t peak5s = { 0 };
    field_dir_t dir_st = { 0 };
    int beep_fd = -1;
    int64_t next_beep_ms = 0;
    int64_t last_cfg_ms = 0;

    draw(ui, &v, tgc_mono_ms());

    for (;;) {
        const int k = tg_ui_key(ui, POLL_MS);
        const int64_t now_ms = tgc_mono_ms();
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;

        if (now_ms - last_cfg_ms >= 1000) {
            load_cfg(&v.cfg);
            (void)field_pack_read(g_pack_path, &v.pack_count);
            last_cfg_ms = now_ms;
        }

        analog_telem_t snap;
        v.have_telem = analog_telem_read(&tr, &snap, now_ms, TELEM_MAX_AGE);
        if (v.have_telem) {
            v.t = snap;
            v.smooth_db = field_ema_update(&rssi_ema, (float)snap.signal_db, now_ms, 400.0f);
            v.max_5s_db = field_peak_push(&peak5s, now_ms, v.smooth_db, 5000);
            v.dir = field_dir_update(&dir_st, (float)snap.ant_db[2], (float)snap.ant_db[3], snap.four, now_ms);
            v.lr_diff = snap.four ? dir_st.diff_ema.val : 0.0f;
            v.beep_ms = field_parktronic_interval_ms(v.smooth_db);
        }

        switch (k) {
        case TG_UI_OK:
            if (v.have_telem) {
                int ref = (int)lrintf(v.smooth_db);
                if (ref < -75) ref = -75;
                if (ref > -10) ref = -10;
                char sval[16];
                snprintf(sval, sizeof sval, "%d", ref);
                const char *cal_key = field_vtx_preset_key(v.cfg.vtx_preset);
                if (save_cfg_kv(cal_key, sval) == 0) {
                    if (v.cfg.vtx_preset == FIELD_VTX_25MW) v.cfg.rssi_1m_25mw = ref;
                    else if (v.cfg.vtx_preset == FIELD_VTX_100MW) v.cfg.rssi_1m_100mw = ref;
                    else v.cfg.rssi_1m = ref;
                    if (v.cfg.vtx_preset != FIELD_VTX_STD)
                        snprintf(v.note, sizeof v.note, "CALIBRATED %s = %d dB",
                                 field_vtx_preset_name(v.cfg.vtx_preset), ref);
                    else
                        snprintf(v.note, sizeof v.note, "CALIBRATED 1m = %d dB", ref);
                    v.note_until_ms = now_ms + 3000;
                    tgc_log('I', "analog", "finder: calibrated %s=%d dB", cal_key, ref);
                    if (!v.muted) (void)analog_beep_send(&beep_fd, 3200, 12, 45);
                } else {
                    snprintf(v.note, sizeof v.note, "FAILED TO SAVE CALIBRATION");
                    v.note_until_ms = now_ms + 3000;
                }
            } else {
                snprintf(v.note, sizeof v.note, "NO SIGNAL TO CALIBRATE");
                v.note_until_ms = now_ms + 2500;
            }
            break;
        case TG_UI_UP:
        case TG_UI_DOWN: {
            v.cfg.dist_env = v.cfg.dist_env == FIELD_ENV_OPEN ? FIELD_ENV_OBSTACLES : FIELD_ENV_OPEN;
            const char *env_s = v.cfg.dist_env == FIELD_ENV_OBSTACLES ? "Obstacles" : "Open";
            (void)save_cfg_kv("dist_env", env_s);
            snprintf(v.note, sizeof v.note, "ENV: %s (n=%.1f)", env_s, field_env_exponent(v.cfg.dist_env));
            v.note_until_ms = now_ms + 2000;
            break;
        }
        case TG_UI_LEFT:
        case TG_UI_RIGHT:
            v.muted = !v.muted;
            snprintf(v.note, sizeof v.note, v.muted ? "BEEPER MUTED" : "BEEPER ON");
            v.note_until_ms = now_ms + 1500;
            break;
        default:
            break;
        }

        /* Acoustic parktronic beeper */
        if (!v.muted && v.have_telem && v.smooth_db > -105.0f && now_ms >= next_beep_ms) {
            uint16_t hz = (uint16_t)field_parktronic_hz(v.smooth_db);
            (void)analog_beep_send(&beep_fd, hz, 10, 28);
            next_beep_ms = now_ms + v.beep_ms;
        }

        draw(ui, &v, now_ms);
    }

    if (beep_fd >= 0) close(beep_fd);
    analog_telem_reader_close(&tr);
    tg_ui_close(ui);
    return 0;
}
