// SPDX-License-Identifier: AGPL-3.0-or-later
/* Unit tests for field_math.h, field_pack.h, and field_telem.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../field_math.h"
#include "../field_pack.h"
#include "../field_spectrum.h"
#include "../field_telem.h"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    /* 1. Distance formula: d = 10^((RSSI_1m - RSSI_now) / (10 * n)) */
    CHECK(fabs(field_distance_m(-35.0, -35.0, FIELD_ENV_OPEN) - 1.0) < 0.001);
    /* -20 dB drop at n=2.0 => 10^(20/20) = 10 m */
    CHECK(fabs(field_distance_m(-55.0, -35.0, FIELD_ENV_OPEN) - 10.0) < 0.01);
    /* -40 dB drop at n=2.0 => 100 m */
    CHECK(fabs(field_distance_m(-75.0, -35.0, FIELD_ENV_OPEN) - 100.0) < 0.05);
    /* -28 dB drop at n=2.8 (Obstacles) => 10^(28/28) = 10 m */
    CHECK(fabs(field_distance_m(-63.0, -35.0, FIELD_ENV_OBSTACLES) - 10.0) < 0.01);
    /* Stronger than 1 m reference => < 1 m */
    CHECK(field_distance_m(-25.0, -35.0, FIELD_ENV_OPEN) < 0.4);

    char dstr[32];
    field_format_dist(0.5, 1, dstr, sizeof dstr); CHECK(!strcmp(dstr, "~<1 m"));
    field_format_dist(14.6, 1, dstr, sizeof dstr); CHECK(!strcmp(dstr, "~15 m"));
    field_format_dist(1200.0, 1, dstr, sizeof dstr); CHECK(!strcmp(dstr, "~999+ m"));
    field_format_dist(10.0, 0, dstr, sizeof dstr); CHECK(!strcmp(dstr, "-- m"));

    /* 2. RSSI EMA smoother (~400 ms tau) & 5 s sliding peak MAX */
    field_ema_t ema = { 0 };
    CHECK(fabsf(field_ema_update(&ema, -70.0f, 1000, 400.0f) - (-70.0f)) < 0.01f);
    float s1 = field_ema_update(&ema, -50.0f, 1400, 400.0f);
    /* After 1 tau: -70 + (1 - 1/e) * 20 ~= -57.36 */
    CHECK(s1 > -58.0f && s1 < -56.5f);

    field_peak_t pk = { 0 };
    CHECK(fabsf(field_peak_push(&pk, 1000, -60.0f, 5000) - (-60.0f)) < 0.01f);
    CHECK(fabsf(field_peak_push(&pk, 2000, -40.0f, 5000) - (-40.0f)) < 0.01f);
    CHECK(fabsf(field_peak_push(&pk, 6500, -55.0f, 5000) - (-40.0f)) < 0.01f); /* -40 is 4.5s old */
    CHECK(fabsf(field_peak_push(&pk, 7500, -55.0f, 5000) - (-55.0f)) < 0.01f); /* -40 expired (>5s) */

    /* 3. Left/Right antenna direction (A2 left vs A3 right, hysteresis) */
    field_dir_t dir = { 0 };
    CHECK(field_dir_update(&dir, -50.0f, -55.0f, 1, 1000) == FIELD_DIR_LEFT);
    /* Small drop to +1.0 dB stays LEFT due to hysteresis */
    CHECK(field_dir_update(&dir, -50.0f, -51.0f, 1, 1500) == FIELD_DIR_LEFT);
    /* Reversal to right antenna stronger */
    for (int t = 2000; t <= 4000; t += 200)
        field_dir_update(&dir, -60.0f, -54.0f, 1, t);
    CHECK(dir.dir == FIELD_DIR_RIGHT);
    /* Non-4-antenna mode resets cleanly to CENTER */
    CHECK(field_dir_update(&dir, -50.0f, -60.0f, 0, 4200) == FIELD_DIR_CENTER);

    /* 4. Parktronic intervals & pitch monotonicity */
    int i_weak = field_parktronic_interval_ms(-88.0f);
    int i_mid  = field_parktronic_interval_ms(-55.0f);
    int i_hot  = field_parktronic_interval_ms(-25.0f);
    CHECK(i_weak >= 950 && i_weak <= 1050);
    CHECK(i_hot >= 80 && i_hot <= 95);
    CHECK(i_weak > i_mid && i_mid > i_hot);
    CHECK(field_parktronic_hz(-25.0f) > field_parktronic_hz(-88.0f));

    /* 5. Pack Counter state machine + atomic persistence */
    field_pack_t pack;
    field_pack_init(&pack, 0);
    CHECK(pack.count == 0);
    /* Brief 500ms glitch does not count as pack 1 */
    CHECK(field_pack_tick(&pack, 1, 1000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 1500, 7000) == 0);
    CHECK(field_pack_tick(&pack, 0, 1600, 7000) == 0);
    CHECK(pack.count == 0);
    /* Sustained 1.5s video lock => Pack 1 */
    CHECK(field_pack_tick(&pack, 1, 2000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 3500, 7000) == 1);
    CHECK(pack.count == 1);
    /* Short 3s dropout (< 7s gap) => NOT a battery swap */
    CHECK(field_pack_tick(&pack, 0, 4000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 0, 7000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 7100, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 9000, 7000) == 0);
    CHECK(pack.count == 1);
    /* 8s dropout (>= 7s gap) followed by sustained return => Pack 2 */
    CHECK(field_pack_tick(&pack, 0, 10000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 0, 17500, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 18000, 7000) == 0);
    CHECK(field_pack_tick(&pack, 1, 19600, 7000) == 1);
    CHECK(pack.count == 2);

    char pfile[] = "/tmp/tg-pack-XXXXXX";
    int pfd = mkstemp(pfile);
    CHECK(pfd >= 0);
    close(pfd);
    CHECK(field_pack_write(pfile, 4) == 0);
    int rcnt = -1;
    CHECK(field_pack_read(pfile, &rcnt) == 0 && rcnt == 4);
    unlink(pfile);

    /* 6. Seqlocked live telemetry round-trip */
    char tfile[] = "/tmp/tg-telem-XXXXXX";
    int tfd = mkstemp(tfile);
    CHECK(tfd >= 0);
    close(tfd);
    analog_telem_writer_t tw;
    analog_telem_reader_t tr;
    CHECK(analog_telem_writer_open(&tw, tfile) == 0);
    analog_telem_reader_init(&tr, tfile);
    analog_telem_t in = {
        .ants_mask = 0x0f,
        .ts_ms = 50000,
        .pid = 1234,
        .freq_mhz = 5806,
        .signal_db = -48,
        .ant_db = { -52, -55, -48, -54 },
        .ant_power = { 40.0f, 20.0f, 100.0f, 25.0f },
        .four = 1,
        .video = 1,
        .sync = 97,
        .channel = "R5",
    };
    analog_telem_write(&tw, &in);
    analog_telem_t out = { 0 };
    CHECK(analog_telem_read(&tr, &out, 50100, 2000) == 1);
    CHECK(out.signal_db == -48 && out.ant_db[2] == -48 && out.ant_db[3] == -54 && !strcmp(out.channel, "R5"));
    /* Stale telemetry is rejected */
    CHECK(analog_telem_read(&tr, &out, 55000, 2000) == 0);
    analog_telem_writer_close(&tw);
    /* Closed writer marks inactive */
    CHECK(analog_telem_read(&tr, &out, 50100, 2000) == 0);
    analog_telem_reader_close(&tr);
    unlink(tfile);

    /* 7. VTX power presets */
    CHECK(field_effective_rssi_1m(FIELD_VTX_STD, -35, -40, -28) == -35);
    CHECK(field_effective_rssi_1m(FIELD_VTX_25MW, -35, -40, -28) == -40);
    CHECK(field_effective_rssi_1m(FIELD_VTX_100MW, -35, -40, -28) == -28);
    CHECK(field_effective_rssi_1m(FIELD_VTX_CUSTOM, -33, -40, -28) == -33);
    CHECK(!strcmp(field_vtx_preset_key(FIELD_VTX_25MW), "rssi_1m_25mw"));
    CHECK(!strcmp(field_vtx_preset_key(FIELD_VTX_100MW), "rssi_1m_100mw"));
    CHECK(!strcmp(field_vtx_preset_key(FIELD_VTX_STD), "rssi_1m"));

    /* 8. RSSI Low Alert: smoothing, hold debounce, cooldown & hysteresis */
    field_rssi_alert_t al = { 0 };
    /* Disabled (0) or no video -> never triggers */
    CHECK(field_rssi_alert_tick(&al, -90.0f, 1, 0, 1000, 4000) == 0);
    CHECK(field_rssi_alert_tick(&al, -90.0f, 0, -82, 1000, 4000) == 0);
    /* Start strong (-60), then drop to -86 -> wait for EMA + 600 ms hold */
    CHECK(field_rssi_alert_tick(&al, -60.0f, 1, -82, 2000, 4000) == 0);
    int fired = 0;
    int64_t first_fire = 0;
    for (int64_t t = 2100; t <= 4500; t += 100) {
        if (field_rssi_alert_tick(&al, -86.0f, 1, -82, t, 4000)) {
            fired++;
            if (!first_fire) first_fire = t;
        }
    }
    CHECK(fired == 1 && first_fire >= 2600);
    /* During 4 s cooldown -> suppressed; after cooldown -> fires again */
    int fired_cool = 0;
    for (int64_t t = first_fire + 100; t < first_fire + 3900; t += 100)
        fired_cool += field_rssi_alert_tick(&al, -86.0f, 1, -82, t, 4000);
    CHECK(fired_cool == 0);
    CHECK(field_rssi_alert_tick(&al, -86.0f, 1, -82, first_fire + 4100, 4000) == 1);
    /* Recovery above threshold + hysteresis resets */
    for (int64_t t = first_fire + 4200; t <= first_fire + 6000; t += 100)
        CHECK(field_rssi_alert_tick(&al, -70.0f, 1, -82, t, 4000) == 0);
    CHECK(al.below_since_ms == 0);

    /* 9. 30-second RSSI history sparkline ring buffer */
    field_rssi_hist_t hist;
    field_rssi_hist_init(&hist);
    int8_t hcopy[FIELD_HIST_LEN];
    field_rssi_hist_copy(&hist, hcopy);
    CHECK(hcopy[0] == FIELD_HIST_NONE && hcopy[FIELD_HIST_LEN - 1] == FIELD_HIST_NONE);
    for (int s = 0; s < 35; s++) {
        int db = -90 + s;
        for (int sub = 0; sub < 5; sub++)
            (void)field_rssi_hist_push(&hist, db, s == 5 ? 0 : 1, (int64_t)s * 1000 + sub * 200 + 200);
    }
    field_rssi_hist_copy(&hist, hcopy);
    /* After 35 s, newest bin should be close to -56 and oldest around -85 (wraparound) */
    CHECK(hist.count == FIELD_HIST_LEN);
    CHECK(hcopy[FIELD_HIST_LEN - 1] >= -58 && hcopy[FIELD_HIST_LEN - 1] <= -55);
    CHECK(hcopy[0] == FIELD_HIST_NONE || hcopy[0] <= -80);

    /* 10. Auto-Find VTX (R/F/E/B/A only, ignores Lowband and noise) */
    analog_spec_t sp;
    memset(&sp, 0, sizeof sp);
    for (int i = 0; i < SPEC_TOTAL; i++) { sp.dbm[i] = -92; sp.peak[i] = -90; sp.valid[i] = 1; }
    /* Flat noise floor -> no active VTX */
    CHECK(spec_strongest_vtx(&sp, -85, 8) == -1);
    /* Strong signal ONLY on Lowband L5 (idx 44) -> ignored by R/F/E/B/A Auto-Find */
    sp.dbm[44] = -35; sp.peak[44] = -34;
    CHECK(spec_strongest_vtx(&sp, -85, 8) == -1);
    /* Active VTX on Raceband R5 (idx 4) -> found */
    sp.dbm[4] = -52; sp.peak[4] = -50;
    CHECK(spec_strongest_vtx(&sp, -85, 8) == 4);

    if (fails) printf("%d failure(s)\n", fails);
    return fails != 0;
}
