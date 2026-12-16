// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * spectrum — real-time 5.8 GHz 48-channel (R, F, E, B, A, L) graphical spectrum
 * analyzer on DJI Goggles 3 through core.display's popup canvas (tg_ui).
 *
 * Uses analog_view's continuous 10 MHz scanner (`spectrum` command in analog.cmd ->
 * view/service.c -> view/scan.c::scan_spectrum), reading live seqlocked sweeps from
 * $TG_RUN_ROOT/analog/spectrum.live.
 *
 * Highlights the cleanest tunable channel (5470-5969 MHz; L1-L4 are marked N/A) and
 * tunes the selected channel immediately on OK, or restores the previous mode on BACK.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg_ui.h"
#include "files_lock.h"
#include "tgc.h"
#include "field_spectrum.h"

#define POLL_MS           100
#define DB_TOP            (-25)
#define DB_BOT            (-100)
#define SPEC_SEL_AUTOFIND (-1)
#define AUTOFIND_MIN_DBM  (-85)
#define AUTOFIND_MIN_SNR  8

/* Palette (0xAARRGGBB) */
#define C_BG       0xf2090d12u
#define C_PANEL    0xff131922u
#define C_BORDER   0x38ffffffu
#define C_GRID     0x22ffffffu
#define C_TEXT     0xffffffffu
#define C_MUTED    0xff8c98a8u
#define C_BEST     0xff34f5a4u
#define C_QUIET    0xff38c4e8u
#define C_BUSY     0xffffb020u
#define C_HOT      0xffe5484du
#define C_NA       0xff353d47u
#define C_PEAK     0xd8ffffffu
#define C_SEL      0xffffffffu
#define C_SEL_BG   0x28ffffffu
#define C_CURSOR   0xff58a6ffu

typedef struct {
    int mode, locked, band_idx, channel, freq;
    char band_letter;
} prev_conf_t;

static char g_dir[TGC_PATH_MAX], g_conf[TGC_PATH_MAX], g_cmd[TGC_PATH_MAX], g_flying[TGC_PATH_MAX];

static const char *kv_find(const char *text, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = text; p && *p;) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > n && !memcmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static int kv_int(const char *text, const char *key, int dflt)
{
    const char *v = kv_find(text, key);
    return v ? atoi(v) : dflt;
}

static void load_prev_conf(prev_conf_t *c)
{
    static char buf[16384];
    memset(c, 0, sizeof *c);
    c->band_letter = 'R';
    if (tgc_read(g_conf, buf, sizeof buf) < 0) buf[0] = 0;
    c->mode = kv_int(buf, "mode", 0);
    c->locked = kv_int(buf, "locked", 0);
    c->channel = kv_int(buf, "channel", 0);
    c->freq = kv_int(buf, "freq_mhz", 0);
    if (c->channel < 0 || c->channel > 7) c->channel = 0;
    const char *b = kv_find(buf, "band");
    if (b && *b >= 'A' && *b <= 'Z') c->band_letter = *b;
    c->band_idx = 0;
    for (int i = 0; i < SPEC_NBANDS; i++) {
        if (SPEC_BAND_LETTER[i] == c->band_letter) { c->band_idx = i; break; }
    }
}

static int conf_write_tuned(int idx)
{
    static char cur[16384], out[16384 + 256];
    const int b = idx / SPEC_NCH, ch = idx % SPEC_NCH;
    char bs[2] = { SPEC_BAND_LETTER[b], 0 }, cs[8], fs[16];
    snprintf(cs, sizeof cs, "%d", ch);
    snprintf(fs, sizeof fs, "%d", SPEC_MHZ[b][ch]);
    const struct { const char *k, *v; } kv[] = {
        { "mode", "1" }, { "band", bs }, { "channel", cs }, { "freq_mhz", fs }, { "locked", "1" },
    };
    enum { NKV = sizeof kv / sizeof kv[0] };
    int done[NKV] = { 0 };
    const int lock = files_lock(g_conf);
    if (lock < 0) return -1;
    const long n = tgc_read(g_conf, cur, sizeof cur);
    if (n < 0) cur[0] = 0;
    int ok = n < 0 ? files_missing(g_conf) : n < (long)sizeof cur - 1;
    size_t o = 0;
    for (const char *p = cur; ok && p && *p;) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        int set = -1;
        for (int i = 0; i < NKV && set < 0; i++) {
            size_t kl = strlen(kv[i].k);
            if (!done[i] && len > kl && !memcmp(p, kv[i].k, kl) && p[kl] == '=') set = i;
        }
        const int k = set >= 0 ? snprintf(out + o, sizeof out - o, "%s=%s\n", kv[set].k, kv[set].v)
                               : snprintf(out + o, sizeof out - o, "%.*s\n", (int)len, p);
        if (set >= 0) done[set] = 1;
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
        p = eol ? eol + 1 : NULL;
    }
    for (int i = 0; ok && i < NKV; i++) if (!done[i]) {
        const int k = snprintf(out + o, sizeof out - o, "%s=%s\n", kv[i].k, kv[i].v);
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
    }
    ok = ok && tgc_write_atomic(g_conf, out, o, 0644) == 0;
    close(lock);
    return ok ? 0 : -1;
}

static int tune_idx(int idx)
{
    if (!spec_tunable_idx(idx)) return -3;
    if (access(g_flying, F_OK) == 0) return -2;
    const int b = idx / SPEC_NCH, ch = idx % SPEC_NCH;
    char line[64];
    snprintf(line, sizeof line, "set-mode analog band %c ch %d freq %d",
             SPEC_BAND_LETTER[b], ch + 1, SPEC_MHZ[b][ch]);
    if (cmd_append(g_cmd, line) != 0) return -1;
    (void)conf_write_tuned(idx);
    tgc_log('I', "analog", "spectrum: tuned %c%d %d MHz", SPEC_BAND_LETTER[b], ch + 1, SPEC_MHZ[b][ch]);
    return 0;
}

static void restore_prev(const prev_conf_t *prev)
{
    if (access(g_flying, F_OK) == 0) return;
    if (prev->mode && prev->freq >= SPEC_RADIO_MIN && prev->freq <= SPEC_RADIO_MAX) {
        char line[64];
        snprintf(line, sizeof line, "set-mode analog band %c ch %d freq %d",
                 prev->band_letter, prev->channel + 1, prev->freq);
        (void)cmd_append(g_cmd, line);
    } else {
        (void)cmd_append(g_cmd, "set-mode digital");
    }
}

/* Seed initial values from scan-results.txt if available before the first live sweep arrives */
static void seed_from_scan(analog_spec_t *st)
{
    char p[TGC_PATH_MAX];
    static char text[16384];
    tgc_join(p, sizeof p, g_dir, "scan-results.txt");
    if (tgc_read(p, text, sizeof text) <= 0) return;
    char *save = NULL;
    for (char *line = strtok_r(text, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        if (line[0] == '#' || !line[0]) continue;
        char b = 0;
        int ch = 0, freq = 0;
        char nf[24], rms[24];
        int dbm = SPEC_DBM_NONE, hit = 0;
        if (sscanf(line, " %c %d %d %23s %23s %d %d", &b, &ch, &freq, nf, rms, &dbm, &hit) != 7) continue;
        if (ch < 1 || ch > SPEC_NCH) continue;
        for (int bi = 0; bi < SPEC_NBANDS; bi++) {
            if (SPEC_BAND_LETTER[bi] == b) {
                int idx = bi * SPEC_NCH + (ch - 1);
                if (spec_tunable_idx(idx)) {
                    st->dbm[idx] = dbm;
                    st->peak[idx] = dbm;
                    st->valid[idx] = 1;
                }
                break;
            }
        }
    }
}

/* ---- drawing ---------------------------------------------------------------- */

static int db_to_y(int dbm, int y_top, int y_bot)
{
    if (dbm > DB_TOP) dbm = DB_TOP;
    if (dbm < DB_BOT) dbm = DB_BOT;
    return y_top + (DB_TOP - dbm) * (y_bot - y_top) / (DB_TOP - DB_BOT);
}

static uint32_t bar_color(int dbm, int is_best)
{
    if (is_best) return C_BEST;
    if (dbm <= -82) return C_QUIET;
    if (dbm <= -65) return C_BUSY;
    return C_HOT;
}

static void draw(tg_ui *ui, const analog_spec_t *st, int sel, int armed, const char *note)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (size_t i = 0; i < (size_t)TG_UI_W * TG_UI_H; i++) px[i] = C_BG;

    const int best = spec_cleanest(st);
    const int strongest = spec_strongest_vtx(st, AUTOFIND_MIN_DBM, AUTOFIND_MIN_SNR);
    const int on_autofind = (sel == SPEC_SEL_AUTOFIND);

    /* Header panel */
    tg_ui_rect(ui, 36, 24, TG_UI_W - 72, 112, 18, C_PANEL);
    tg_ui_outline(ui, 36, 24, TG_UI_W - 72, 112, 18, 1, C_BORDER);
    tg_ui_text(ui, TG_FONT_TITLE, 64, 38, "5.8 GHz SPECTRUM", C_TEXT);
    tg_ui_text(ui, TG_FONT_SMALL, 66, 94, "48 CHANNELS (R F E B A L)  ·  SPARROW2 5470-5969 MHz", C_MUTED);

    /* Cleanest channel badge */
    char best_s[64];
    if (best >= 0) {
        snprintf(best_s, sizeof best_s, "CLEAN: %c%d %d MHz (%d dB)",
                 SPEC_BAND_LETTER[best / SPEC_NCH], (best % SPEC_NCH) + 1, spec_freq_of(best), st->dbm[best]);
    } else {
        snprintf(best_s, sizeof best_s, "CLEAN: SCANNING...");
    }
    const int bw = tg_ui_text_width(ui, TG_FONT_STRONG, best_s) + 32;
    const int bx = 660;
    tg_ui_rect(ui, bx, 48, bw, 56, 14, best >= 0 ? 0x2634f5a4u : 0x20ffffffu);
    tg_ui_outline(ui, bx, 48, bw, 56, 14, 2, best >= 0 ? C_BEST : C_BORDER);
    tg_ui_text(ui, TG_FONT_STRONG, bx + 16, 62, best_s, best >= 0 ? C_BEST : C_MUTED);

    /* Focusable Auto-Find VTX action button (R/F/E/B/A only) */
    char af_s[64];
    if (strongest >= 0) {
        snprintf(af_s, sizeof af_s, "AUTO-FIND VTX: %c%d (%d dB)",
                 SPEC_BAND_LETTER[strongest / SPEC_NCH], (strongest % SPEC_NCH) + 1, st->dbm[strongest]);
    } else {
        snprintf(af_s, sizeof af_s, "AUTO-FIND VTX (R-A)");
    }
    const int af_w = tg_ui_text_width(ui, TG_FONT_STRONG, af_s) + 32;
    const int af_x = bx + bw + 20;
    const uint32_t af_bg = on_autofind ? 0x48ffb020u : strongest >= 0 ? 0x26ffb020u : 0x1cffffffu;
    const uint32_t af_bd = on_autofind ? C_SEL : strongest >= 0 ? C_BUSY : C_BORDER;
    tg_ui_rect(ui, af_x, 48, af_w, 56, 14, af_bg);
    tg_ui_outline(ui, af_x, 48, af_w, 56, 14, on_autofind ? 3 : 2, af_bd);
    tg_ui_text(ui, TG_FONT_STRONG, af_x + 16, 62, af_s, on_autofind ? C_TEXT : strongest >= 0 ? C_BUSY : C_MUTED);

    /* Sweep status badge */
    char sw_s[40];
    if (armed) snprintf(sw_s, sizeof sw_s, "O4 ARMED");
    else if (st->sweeps > 0) snprintf(sw_s, sizeof sw_s, "LIVE · SWEEP #%u", st->sweeps);
    else snprintf(sw_s, sizeof sw_s, "SWEEPING...");
    const int sw_w = tg_ui_text_width(ui, TG_FONT_SMALL, sw_s);
    tg_ui_text(ui, TG_FONT_SMALL, TG_UI_W - 64 - sw_w, 66, sw_s, armed ? C_HOT : C_CURSOR);

    /* Selected channel details strip */
    tg_ui_rect(ui, 36, 150, TG_UI_W - 72, 62, 14, C_PANEL);
    char sel_s[160];
    uint32_t sel_col = C_TEXT;
    if (on_autofind) {
        if (strongest >= 0) {
            const int vb = strongest / SPEC_NCH, vc = strongest % SPEC_NCH;
            snprintf(sel_s, sizeof sel_s, "AUTO-FIND VTX: Press OK to tune strongest active signal %c%d (%s · %d MHz · %d dB)",
                     SPEC_BAND_LETTER[vb], vc + 1, SPEC_BAND_NAME[vb], spec_freq_of(strongest), st->dbm[strongest]);
            sel_col = C_BUSY;
        } else {
            snprintf(sel_s, sizeof sel_s, "AUTO-FIND VTX: Searching R/F/E/B/A (excl. L1-L4) for strongest active VTX...");
            sel_col = C_MUTED;
        }
    } else {
        const int sb = sel / SPEC_NCH, sc = sel % SPEC_NCH, sf = spec_freq_of(sel);
        if (!spec_tunable_idx(sel)) {
            snprintf(sel_s, sizeof sel_s, "SELECTED: %c%d (%s)  ·  %d MHz  ·  N/A (Hardware range 5470-5969 MHz)",
                     SPEC_BAND_LETTER[sb], sc + 1, SPEC_BAND_NAME[sb], sf);
            sel_col = C_MUTED;
        } else if (st->valid[sel]) {
            snprintf(sel_s, sizeof sel_s, "SELECTED: %c%d (%s)  ·  %d MHz  ·  NOW %d dB  ·  PEAK %d dB%s%s",
                     SPEC_BAND_LETTER[sb], sc + 1, SPEC_BAND_NAME[sb], sf, st->dbm[sel], st->peak[sel],
                     sel == best ? "  [CLEANEST]" : "", sel == strongest ? "  [STRONGEST VTX]" : "");
            sel_col = sel == best ? C_BEST : C_TEXT;
        } else {
            snprintf(sel_s, sizeof sel_s, "SELECTED: %c%d (%s)  ·  %d MHz  ·  WAITING FOR SWEEP",
                     SPEC_BAND_LETTER[sb], sc + 1, SPEC_BAND_NAME[sb], sf);
        }
    }
    tg_ui_text(ui, TG_FONT_BODY, 64, 166, sel_s, sel_col);
    if (note && *note) {
        const int nw = tg_ui_text_width(ui, TG_FONT_STRONG, note);
        tg_ui_text(ui, TG_FONT_STRONG, TG_UI_W - 64 - nw, 166, note, C_BUSY);
    }

    /* Plot frame */
    const int px0 = 112, px1 = 1864, py0 = 236, py1 = 860;
    tg_ui_rect(ui, px0 - 12, py0 - 12, (px1 - px0) + 24, (py1 - py0) + 24, 14, C_PANEL);
    tg_ui_outline(ui, px0 - 12, py0 - 12, (px1 - px0) + 24, (py1 - py0) + 24, 14, 1, C_BORDER);

    /* Horizontal dB gridlines */
    static const int GRIDS[] = { -30, -45, -60, -75, -90 };
    for (unsigned g = 0; g < sizeof GRIDS / sizeof GRIDS[0]; g++) {
        const int gy = db_to_y(GRIDS[g], py0 + 16, py1 - 8);
        tg_ui_rect(ui, px0, gy, px1 - px0, 1, 0, C_GRID);
        char gl[16];
        snprintf(gl, sizeof gl, "%d", GRIDS[g]);
        const int gw = tg_ui_text_width(ui, TG_FONT_SMALL, gl);
        tg_ui_text(ui, TG_FONT_SMALL, px0 - 22 - gw, gy - 12, gl, C_MUTED);
    }

    /* 48 channel bars grouped into 6 bands (R, F, E, B, A, L) */
    const int bar_w = 26, bar_gap = 8, band_gap = 18;
    const int group_w = SPEC_NCH * (bar_w + bar_gap) - bar_gap;
    const int total_w = SPEC_NBANDS * group_w + (SPEC_NBANDS - 1) * band_gap;
    const int start_x = px0 + ((px1 - px0) - total_w) / 2;

    for (int b = 0; b < SPEC_NBANDS; b++) {
        const int gx = start_x + b * (group_w + band_gap);
        if (b > 0) {
            const int div_x = gx - band_gap / 2;
            tg_ui_rect(ui, div_x, py0 + 8, 1, (py1 - py0) - 16, 0, C_BORDER);
        }
        /* Band footer pill */
        const int is_sel_band = !on_autofind && (sel / SPEC_NCH) == b;
        tg_ui_rect(ui, gx, 916, group_w, 44, 10, is_sel_band ? 0x3058a6ffu : 0xff161d28u);
        if (is_sel_band) tg_ui_outline(ui, gx, 916, group_w, 44, 10, 2, C_CURSOR);
        char blbl[24];
        snprintf(blbl, sizeof blbl, "%c · %s", SPEC_BAND_LETTER[b], SPEC_BAND_NAME[b]);
        const int blw = tg_ui_text_width(ui, TG_FONT_SMALL, blbl);
        tg_ui_text(ui, TG_FONT_SMALL, gx + (group_w - blw) / 2, 926, blbl, is_sel_band ? C_TEXT : C_MUTED);

        for (int c = 0; c < SPEC_NCH; c++) {
            const int idx = b * SPEC_NCH + c;
            const int x = gx + c * (bar_w + bar_gap);
            const int tun = spec_tunable_idx(idx);

            if (idx == sel) {
                tg_ui_rect(ui, x - 3, py0 + 4, bar_w + 6, (py1 - py0) - 8, 6, C_SEL_BG);
                tg_ui_outline(ui, x - 3, py0 + 4, bar_w + 6, (py1 - py0) - 8, 6, 2, C_SEL);
            }

            if (!tun) {
                /* Out of Sparrow2 range (L1-L4): flat dim N/A stub */
                tg_ui_rect(ui, x, py1 - 14, bar_w, 10, 3, C_NA);
            } else if (st->valid[idx]) {
                const int y = db_to_y(st->dbm[idx], py0 + 16, py1 - 8);
                int bh = (py1 - 8) - y;
                if (bh < 6) bh = 6;
                const uint32_t col = bar_color(st->dbm[idx], idx == best);
                tg_ui_rect(ui, x, py1 - 8 - bh, bar_w, bh, 4, col);
                /* Peak hold marker */
                const int py = db_to_y(st->peak[idx], py0 + 16, py1 - 8);
                tg_ui_rect(ui, x, py, bar_w, 3, 1, C_PEAK);
                /* Best channel top marker */
                if (idx == best) tg_ui_rect(ui, x + 6, py0 + 8, bar_w - 12, 8, 4, C_BEST);
            } else {
                tg_ui_rect(ui, x, py1 - 12, bar_w, 4, 2, 0x40ffffffu);
            }

            /* Active scan cursor indicator at bottom of bar */
            if (idx == st->cursor) tg_ui_rect(ui, x + 5, py1 - 4, bar_w - 10, 4, 2, C_CURSOR);

            /* Channel number label */
            char cl[4];
            snprintf(cl, sizeof cl, "%d", c + 1);
            const int cw = tg_ui_text_width(ui, TG_FONT_SMALL, cl);
            tg_ui_text(ui, TG_FONT_SMALL, x + (bar_w - cw) / 2, 874, cl,
                       idx == sel ? C_SEL : idx == best ? C_BEST : tun ? C_MUTED : C_NA);
        }
    }

    /* Footer key hints + color legend */
    tg_ui_rect(ui, 36, 986, TG_UI_W - 72, 64, 14, C_PANEL);
    tg_ui_text(ui, TG_FONT_SMALL, 64, 1006, "LEFT/RIGHT Ch   ·   UP/DOWN Band / Auto-Find   ·   OK Tune   ·   BACK Exit", C_TEXT);
    tg_ui_rect(ui, 1290, 1012, 14, 14, 4, C_BEST);
    tg_ui_text(ui, TG_FONT_SMALL, 1312, 1006, "Cleanest", C_MUTED);
    tg_ui_rect(ui, 1430, 1012, 14, 14, 4, C_QUIET);
    tg_ui_text(ui, TG_FONT_SMALL, 1452, 1006, "Quiet", C_MUTED);
    tg_ui_rect(ui, 1545, 1012, 14, 14, 4, C_BUSY);
    tg_ui_text(ui, TG_FONT_SMALL, 1567, 1006, "Busy", C_MUTED);
    tg_ui_rect(ui, 1660, 1012, 14, 14, 4, C_HOT);
    tg_ui_text(ui, TG_FONT_SMALL, 1682, 1006, "Strong", C_MUTED);
    tg_ui_rect(ui, 1785, 1017, 16, 4, 1, C_PEAK);
    tg_ui_text(ui, TG_FONT_SMALL, 1808, 1006, "Peak", C_MUTED);

    tg_ui_present(ui);
}

int main(void)
{
    tgc_path(g_dir, sizeof g_dir, TG_PATH_ANALOG_DIR);
    tgc_join(g_conf, sizeof g_conf, g_dir, "analog.conf");
    tgc_join(g_cmd, sizeof g_cmd, g_dir, "analog.cmd");
    tgc_join(g_flying, sizeof g_flying, g_dir, FILES_FLYING);

    tg_ui *ui = tg_ui_open_popup_at("analog", 0, 0, TG_UI_W, TG_UI_H);
    if (!ui) ui = tg_ui_open("analog");
    if (!ui) return 1;
    tg_ui_key_sounds(ui);

    prev_conf_t prev;
    load_prev_conf(&prev);
    int sel = prev.band_idx * SPEC_NCH + prev.channel;
    if (sel < 0 || sel >= SPEC_TOTAL || !spec_tunable_idx(sel)) sel = 0;
    int last_ch = sel;

    analog_spec_t st;
    memset(&st, 0, sizeof st);
    st.cursor = -1;
    for (int i = 0; i < SPEC_TOTAL; i++) { st.dbm[i] = SPEC_DBM_NONE; st.peak[i] = SPEC_DBM_NONE; }
    seed_from_scan(&st);

    const int armed = access(g_flying, F_OK) == 0;
    int started_scan = 0;
    if (!armed) {
        if (cmd_append(g_cmd, "spectrum") == 0) started_scan = 1;
    }

    analog_spec_reader_t reader;
    analog_spec_reader_init(&reader, NULL);
    int tuned = 0;
    const char *note = armed ? "O4 aircraft armed: scan refused" : NULL;
    uint32_t last_seq = 0;
    draw(ui, &st, sel, armed, note);

    for (;;) {
        const int k = tg_ui_key(ui, POLL_MS);
        int dirty = 0;
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;
        if (k != TG_UI_NONE) {
            note = armed ? "O4 aircraft armed: scan refused" : NULL;
            dirty = 1;
        }
        switch (k) {
        case TG_UI_LEFT:
            sel = ((sel == SPEC_SEL_AUTOFIND ? last_ch : sel) + SPEC_TOTAL - 1) % SPEC_TOTAL;
            last_ch = sel;
            break;
        case TG_UI_RIGHT:
            sel = ((sel == SPEC_SEL_AUTOFIND ? last_ch : sel) + 1) % SPEC_TOTAL;
            last_ch = sel;
            break;
        case TG_UI_UP:
            if (sel == SPEC_SEL_AUTOFIND) {
                sel = (SPEC_NBANDS - 1) * SPEC_NCH + (last_ch % SPEC_NCH);
                last_ch = sel;
            } else if (sel / SPEC_NCH == 0) {
                last_ch = sel;
                sel = SPEC_SEL_AUTOFIND;
            } else {
                sel -= SPEC_NCH;
                last_ch = sel;
            }
            break;
        case TG_UI_DOWN:
            if (sel == SPEC_SEL_AUTOFIND) {
                sel = last_ch % SPEC_NCH;
                last_ch = sel;
            } else if (sel / SPEC_NCH == SPEC_NBANDS - 1) {
                last_ch = sel;
                sel = SPEC_SEL_AUTOFIND;
            } else {
                sel += SPEC_NCH;
                last_ch = sel;
            }
            break;
        case TG_UI_OK: {
            int target = sel;
            if (sel == SPEC_SEL_AUTOFIND) {
                target = spec_strongest_vtx(&st, AUTOFIND_MIN_DBM, AUTOFIND_MIN_SNR);
                if (target < 0) {
                    note = "No active VTX found on R/F/E/B/A";
                    break;
                }
            }
            int r = tune_idx(target);
            if (r == 0) { tuned = 1; goto done; }
            note = r == -2 ? "O4 armed: cannot tune" : r == -3 ? "Out of hardware range (5470-5969 MHz)" : "Tune failed";
            break;
        }
        default: break;
        }

        analog_spec_t live;
        if (analog_spec_read(&reader, &live) && live.seq != last_seq) {
            st = live;
            last_seq = live.seq;
            dirty = 1;
        }
        if (dirty) draw(ui, &st, sel, armed, note);
    }

done:
    analog_spec_reader_close(&reader);
    if (!tuned && started_scan) restore_prev(&prev);
    tg_ui_close(ui);
    return 0;
}
