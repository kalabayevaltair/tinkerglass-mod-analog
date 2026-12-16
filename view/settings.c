// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int on(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
}

/* click_filter's 0 and 1 from before it got a third choice: the default, as Settings shows them (tgc_cfg_get) */
static int click_choice(const char *v, int dflt) {
    if (!strncmp(v, "Off", 3)) return 0;
    if (!strncmp(v, "Single", 6)) return 1;
    if (!strncmp(v, "Phase", 5)) return 2;
    return dflt;
}
/* an enum's label (mod.json's options, in G3H_* order) as its index; anything else keeps the default */
static int choice(const char *v, const char *const *labels, int dflt) {
    for (int i = 0; labels[i]; i++) if (!strcmp(v, labels[i])) return i;
    return dflt;
}
static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };
static const char *const DIST_ENV[] = { "Open", "Obstacles", NULL };
static const char *const VTX_PRESET[] = { "Standard", "25 mW", "100 mW+", "Custom", NULL };

static int clamp_int(const char *v, int lo, int hi, int dflt) {
    char *end = NULL;
    long x = strtol(v, &end, 10);
    if (!v || !*v || (end && *end)) return dflt;
    return x < lo ? lo : x > hi ? hi : (int)x;
}

/* Parse rssi_alert enum ("Off" or "-82 dB" / "-82 dBm" / "-82"); returns 0 (Off) or -90..-75. */
static int alert_choice(const char *v, int dflt) {
    if (!v || !*v) return dflt;
    if (!strncmp(v, "Off", 3) || !strcmp(v, "0")) return 0;
    char *end = NULL;
    long x = strtol(v, &end, 10);
    if (end == v || x > -75 || x < -90) return dflt;
    return (int)x;
}

void settings_read(const char *path, analog_settings_t *s) {
    s->wide = 1;
    s->combine = 2;
    s->shape = PIC_SHAPE_43;
    s->click_filter = 2;
    s->temporal = 1;
    s->channel_filter = 1;
    s->steady_black = 1;
    s->flywheel = 1;
    s->hold_lost = 1;
    s->cp_offload = 1;
    s->hud_side = 3;                    /* Center */
    s->hud_vpos = 2;                    /* Top */
    s->hud_size = 1;                    /* Medium */
    s->pack_counter = 1;
    s->pack_limit = 6;
    s->pack_gap_s = 7;
    s->show_distance = 1;
    s->dist_env = 0;                    /* Open (n=2.0) */
    s->rssi_1m = -35;
    s->vtx_preset = 0;                  /* Standard */
    s->rssi_1m_25mw = -40;
    s->rssi_1m_100mw = -28;
    s->rssi_alert_db = 0;               /* Off by default */
    s->hud_rssi_hist = 0;               /* Off by default */
    s->quickbar_tools = 0;              /* Off by default */
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (!v) continue;
        *v++ = 0;
        if (!strcmp(line, "bandwidth")) s->wide = !strncmp(v, "20", 2) ? 1 : !strncmp(v, "10", 2) ? 0 : s->wide;
        if (!strcmp(line, "antennas"))
            s->combine = !strncmp(v, "All", 3) ? 2 : !strncmp(v, "Two", 3) ? 1 : !strncmp(v, "Best", 4) ? 0 : s->combine;
        if (!strcmp(line, "picture_shape")) s->shape = !strcmp(v, "16:9") ? PIC_SHAPE_169 : !strcmp(v, "Native 2x") ? PIC_SHAPE_2X : !strcmp(v, "4:3") ? PIC_SHAPE_43 : s->shape;
        if (!strcmp(line, "click_filter")) s->click_filter = click_choice(v, 2);
        if (!strcmp(line, "channel_filter")) s->channel_filter = on(v, 1);
        if (!strcmp(line, "steady_black")) s->steady_black = on(v, 1);
        if (!strcmp(line, "sync_flywheel")) s->flywheel = on(v, 1);
        if (!strcmp(line, "hold_lost_lines")) s->hold_lost = on(v, 1);
        if (!strcmp(line, "temporal_filter")) s->temporal = on(v, 1);
        if (!strcmp(line, "cp_offload")) s->cp_offload = on(v, 1);
        if (!strcmp(line, "hud_side")) s->hud_side = choice(v, HUD_SIDE, 3);
        if (!strcmp(line, "hud_vpos")) s->hud_vpos = choice(v, HUD_VPOS, 2);
        if (!strcmp(line, "hud_size")) s->hud_size = choice(v, HUD_SIZE, 1);
        if (!strcmp(line, "pack_counter")) s->pack_counter = on(v, 1);
        if (!strcmp(line, "pack_limit")) s->pack_limit = clamp_int(v, 1, 20, 6);
        if (!strcmp(line, "pack_gap_s")) s->pack_gap_s = clamp_int(v, 5, 15, 7);
        if (!strcmp(line, "show_distance")) s->show_distance = on(v, 1);
        if (!strcmp(line, "dist_env")) s->dist_env = choice(v, DIST_ENV, 0);
        if (!strcmp(line, "rssi_1m")) s->rssi_1m = clamp_int(v, -75, -10, -35);
        if (!strcmp(line, "vtx_preset")) s->vtx_preset = choice(v, VTX_PRESET, 0);
        if (!strcmp(line, "rssi_1m_25mw")) s->rssi_1m_25mw = clamp_int(v, -75, -10, -40);
        if (!strcmp(line, "rssi_1m_100mw")) s->rssi_1m_100mw = clamp_int(v, -75, -10, -28);
        if (!strcmp(line, "rssi_alert")) s->rssi_alert_db = alert_choice(v, 0);
        if (!strcmp(line, "hud_rssi_hist")) s->hud_rssi_hist = on(v, 0);
        if (!strcmp(line, "quickbar_tools")) s->quickbar_tools = on(v, 0);
    }
    fclose(f);
}

void settings_apply(const analog_settings_t *s, int *despike, int *steady, int *calm, int *lowpass, int *flywheel, int *hold) {
    *despike = s->click_filter;
    *steady = s->steady_black;
    *flywheel = s->flywheel;
    __atomic_store_n(hold, s->hold_lost, __ATOMIC_RELAXED);
    __atomic_store_n(lowpass, s->channel_filter, __ATOMIC_RELAXED);
    __atomic_store_n(calm, s->temporal, __ATOMIC_RELAXED);
}
