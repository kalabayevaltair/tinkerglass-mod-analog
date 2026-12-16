# Analog FPV — Field Toolkit (`analog`)

> Community fork of [`tinkerglass-org/tinkerglass-mod-analog`](https://github.com/tinkerglass-org/tinkerglass-mod-analog) adding the **Field Toolkit** (`v0.5.0`) for **DJI Goggles 3** (`zv902`, firmware `01.00.1600`, build `38460`) on [tinkerglass](https://github.com/tinkerglass-org/tinkerglass).

Analog 5.8 GHz video on the DJI Goggles 3, received directly by their own 4-antenna O4 radio — no receiver module, no PC, nothing to solder: **ANALOG** appears as an aircraft in the stock **Select Aircraft** menu.

```text
VTX ))) Goggles 3 O4 radio ─ receive hook ─USB─► analog_view ─ FM, NTSC/PAL ─► VIDEO0, below the stock UI
                                                      ├──► Reception HUD (Pack Counter, Distance, optional 30 s RSSI History)
                                                      ├──► RSSI Low Alert ─► beep.sock (BuzzerManager)
                                                      └──► 20 Hz 4-antenna telemetry ─► Drone Finder + Parktronic Buzzer
```

Status: **beta**, DJI Goggles 3 with firmware `01.00.1600` (build `38460`) only. On any other firmware the mod changes nothing. See [docs/safety.md](https://github.com/tinkerglass-org/tinkerglass/blob/main/docs/safety.md) for what has been validated.

---

## Screenshots

| 5.8 GHz Spectrum Analyzer | Drone Finder Mode |
| :---: | :---: |
| ![5.8 GHz Spectrum Analyzer](screenshots/spectrum.png) | ![Drone Finder Mode](screenshots/finder.png) |
| *Real-time 48-channel histogram (`R/F/E/B/A/L`), cleanest-channel highlight, `L1–L4 N/A`* | *Smoothed RSSI, `MAX 5s`, `A2/A3` direction arrows, 4 antenna bars, distance & `Set 1m`* |

![Field Toolkit Settings](screenshots/settings.png)
*Analog FPV & Field Toolkit settings in the tinkerglass console (`More > tinkerglass > Mods > Analog FPV`)*

---

## Field Toolkit Features

All tools are accessible from **More > tinkerglass > Mods > Analog FPV** on the goggles.

### 1. 5.8 GHz Spectrum Analyzer & Auto-Find VTX (`5.8 GHz Spectrum`)

- Sweeps all **48 standard FPV channels** across 6 bands (`R, F, E, B, A, L`) continuously through the goggles' Sparrow2 radio (`service.c` + `view/scan.c`) and draws a live graphical histogram via `core.display`.
- Automatically highlights the **cleanest channel** on the band and displays frequency, noise floor, and live signal bar for the selected channel.
- **Auto-Find VTX:** focusable **`AUTO-FIND VTX`** button in the header (`UP` from band `R`) scans active signals across standard bands **`R/F/E/B/A`** (excluding Lowband `L` / `L1–L4`) and tunes the strongest active transmitter immediately on `OK`.
- Channels **`L1–L4` (`5333–5453 MHz`)** are clearly marked **`N/A`** because the Sparrow2 radio's hardware tuning range is `5470–5969 MHz`.
- Respects the O4 safety gate: scanning and tuning are refused while a connected O4 aircraft is armed.

| Joystick | Action |
|---|---|
| `Left` / `Right` | Select previous / next channel |
| `Up` / `Down` | Jump between bands (`R / F / E / B / A / L`) and the top **`AUTO-FIND VTX`** button |
| `OK` | Tune selected channel — or lock onto the strongest VTX when **`AUTO-FIND VTX`** is focused |
| `Back` | Exit analyzer and restore previous channel |

### 2. Drone Finder Mode (`Drone Finder`)

- Fullscreen `core.display` popup rendered over live analog video, fed by `20 Hz` 4-antenna telemetry from `analog_view`.
- **Smoothed RSSI bar** (`0.4 s` EMA) alongside a sliding **5-second peak (`MAX`)** indicator.
- **Left / Right direction arrows (`←` / `→`)** computed from the smoothed dB difference between the goggles' fold-out antennas **`A2` (left)** and **`A3` (right)**, plus live per-antenna signal meters for all four antennas (`A2`, `R0`, `R1`, `A3`; requires `Antennas = All four`).
- **VTX power calibration presets (`vtx_preset`):** supports `Standard` (default single `rssi_1m`), `25 mW` (`rssi_1m_25mw`), `100 mW+` (`rssi_1m_100mw`), and `Custom` — pressing `OK` (`Set 1m`) saves into the active preset slot.
- **Acoustic parktronic buzzer:** drives the goggles' built-in piezo buzzer via DJI's `BuzzerManager::playBack` over a dedicated `run/analog/beep.sock` bridge (coexists cleanly with `tinkerglass-mod-sounds`). Beep interval shortens and tone pitch rises as signal strength increases.

| Joystick | Action |
|---|---|
| `OK` | Calibrate reference level at 1 meter (**`Set 1m`** → saves active preset's `rssi_1m*` key to `analog.conf`) |
| `Up` / `Down` | Toggle propagation environment (**`Open n=2.0`** / **`Obstacles n=2.8`**) |
| `Left` / `Right` | Mute / unmute parktronic beeper |
| `Back` | Close Drone Finder |

### 3. Pack Counter & Optional 30 s RSSI History (`PACK X/Y`)

- Compact battery counter widget integrated directly into the **Reception HUD** (`core.display` overlay) with persistent state (`packs.state`).
- **Auto-increment:** when analog video drops out for at least `pack_gap_s` (`5–15 s`, default `7 s` — e.g. swapping a 1S/LiPo pack on a quad) and locks back in cleanly, the counter increments by `+1`.
- Configurable session limit (`pack_limit`, `1–20`, default `6`, highlighted amber once reached) and a one-click **`Reset pack counter`** action in the mod menu.
- **Optional 30 s RSSI History (`hud_rssi_hist`, default `Off`):** adds a compact 30-second color-coded sparkline graph inside the Reception HUD (supported in `Center`, 4:3 sidebars, and 16:9 strip).

### 4. RSSI Low Alert, Approximate Distance & Optional Quickbar Shortcuts

- **RSSI Low Alert (`rssi_alert`, default `Off`):** configurable threshold (`-75 dB` … `-90 dB`). When smoothed RSSI stays below the threshold during live analog reception, emits a short piezo warning beep through `beep.sock` with a 4-second cooldown (automatically suppressed on `NO SIG` or while a popup such as Drone Finder is open).
- **Approximate RSSI Distance (`~XX m`):** log-distance path-loss estimate shown in both the Reception HUD and Drone Finder:

  $$d = 10^{\frac{\text{RSSI}_{1\text{m}} - \text{RSSI}_{\text{now}}}{10 \cdot n}}$$

- **Optional Quickbar Tool Shortcuts (`quickbar_tools`, default `Off`):** when enabled, adds `SPECTRUM` and `FINDER` tiles directly to the analog quick bar (joystick `Up` over live video) for one-click access.

---

## Installation

> **Note:** Because this is a community fork outside `tinkerglass-org`, tinkerglass marks it as an untrusted third-party release unless you enable untrusted mods (the release ZIP still carries a verified GitHub Actions Sigstore provenance attestation signed by `tinkerglass-org/tinkerglass/.github/workflows/mod-release.yml`).

### Option 1 — tinkerglass Web UI / Marketplace

1. Open the tinkerglass web app / marketplace and enable **Allow untrusted mods**.
2. Add this repository URL (or select it in the catalog once indexed):
   `https://github.com/kalabayevaltair/tinkerglass-mod-analog`
3. Apply the mod selection to your DJI Goggles 3.

### Option 2 — tinkerglass CLI (`./tg`)

Install directly from GitHub (pass `--temporary` first to test safely in RAM; a reboot restores `/vendor`):

```sh
# Preview plan (RAM-only test with --temporary)
./tg mod plan --bundle=out/tinkerglass-<version>.zip \
  https://github.com/kalabayevaltair/tinkerglass-mod-analog \
  --allow-untrusted --temporary

# Apply to goggles
./tg mod apply --bundle=out/tinkerglass-<version>.zip \
  https://github.com/kalabayevaltair/tinkerglass-mod-analog \
  --allow-untrusted --temporary
```

Or download `tinkerglass-mod.zip` from [GitHub Releases](https://github.com/kalabayevaltair/tinkerglass-mod-analog/releases) and pass the local archive path instead of the repository URL:

```sh
./tg mod apply --bundle=out/tinkerglass-<version>.zip \
  ./tinkerglass-mod.zip --allow-untrusted --temporary
```

You can optionally verify the release archive's Sigstore provenance attestation:

```sh
gh attestation verify tinkerglass-mod.zip \
  --repo kalabayevaltair/tinkerglass-mod-analog \
  --signer-workflow tinkerglass-org/tinkerglass/.github/workflows/mod-release.yml
```

---

## Using Analog FPV

1. Middle button > **Status** > **Switch** > **ANALOG**. If a channel is remembered it tunes straight to it; on the first entry it opens the channel matrix right away so you can pick any channel or press **Search**.
2. Change channel or open Field Toolkit tools: **More > tinkerglass > Mods > Analog FPV** (`Band and channel`, `5.8 GHz Spectrum`, `Drone Finder`, `Reset pack counter`).
3. **Quick bar:** push the joystick **up** over live analog video to adjust Band/Channel or start a quick search (`Left/Right` switch tiles, `Up/Down` pick value, `OK` tunes, `Back` closes).
4. Back to O4: select your digital aircraft in **Select Aircraft**. The radio restarts with DJI's stock firmware.

### Settings

In **More > tinkerglass > Mods > Analog FPV** (or via `tg config analog key=value`):

#### Field Toolkit settings

| Setting | Default | Description |
|---|---|---|
| `pack_counter` | `on` | Show `PACK X/Y` in the Reception HUD and auto-increment after a video dropout (battery swap). |
| `pack_limit` | `6` | Target number of packs for the session (`1–20`; highlighted amber once reached). |
| `pack_gap_s` | `7 s` | Seconds without analog video before the next video lock counts as a new pack (`5–15 s`). |
| `show_distance` | `on` | Show approximate distance (`~XX m`) in the HUD and Drone Finder. |
| `dist_env` | `Open` | Path-loss exponent for distance calculation: `Open` (`n = 2.0`) or `Obstacles` (`n = 2.8`). |
| `rssi_1m` | `-35 dB` | Calibrated reference signal level at 1 m for `Standard` / `Custom` (`-75` to `-10 dB`; also captured via `OK` / `Set 1m` in Drone Finder). |
| `vtx_preset` | `Standard` | 1 m calibration preset slot (`Standard`, `25 mW`, `100 mW+`, `Custom`). |
| `rssi_1m_25mw` | `-40 dB` | Calibrated 1 m reference for the `25 mW` VTX preset (`-75` to `-10 dB`). |
| `rssi_1m_100mw` | `-28 dB` | Calibrated 1 m reference for the `100 mW+` VTX preset (`-75` to `-10 dB`). |
| `rssi_alert` | `Off` | Low-RSSI piezo warning threshold (`Off`, `-75 dB` … `-90 dB`) with 4 s cooldown during live analog reception. |
| `hud_rssi_hist` | `off` | Show a compact 30-second RSSI history sparkline inside the Reception HUD. |
| `quickbar_tools` | `off` | Add `SPECTRUM` and `FINDER` shortcut tiles to the analog quick bar. |

#### Analog receiver & HUD settings

| Setting | Default | Description |
|---|---|---|
| `bandwidth` | `20 MHz` | `20 MHz` gives cleaner color and less grain on weak links; `10 MHz` reduces radio load. |
| `antennas` | `All four` | Combine all four antennas (`A2/R0/R1/A3`), best two, or best one. (`All four` is required for per-antenna bars and Finder direction arrows.) |
| `picture_shape` | `4:3` | `4:3` (`1440×1080`), `16:9` (`1920×1080`), or `Native 2x` (`1280×960` crisp OSD). |
| `hud_side` | `Center` | Reception HUD layout: `Center`, `Right`, `Left`, or `Off`. |
| `hud_vpos` | `Top` | Vertical placement: `Top`, `Middle`, or `Bottom`. |
| `hud_size` | `Medium` | `Small`, `Medium`, `Large`, or `Extra large`. |
| `click_filter` | `Phase impulses` | Impulsive FM noise suppression (`Off`, `Single samples`, `Phase impulses`). See [FM-CLICKS.md](FM-CLICKS.md). |
| `channel_filter` | `on` | 6 MHz low-pass on combined 4-antenna I/Q before phase extraction. |
| `steady_black` | `on` | Smoothed black level per line to reduce horizontal banding on weak links. |
| `sync_flywheel` | `on` | Predictive line/field sync to prevent tearing in noise. See [SYNC.md](SYNC.md). |
| `hold_lost_lines` | `on` | Replaces burst-corrupted lines (up to 2 frames) with previous frame data. |
| `temporal_filter` | `on` | Blends static areas with previous frame to reduce grain. |
| `search_on_open` | `off` | Automatically run a band scan when opening the channel picker if no recent video was found. |
| `cp_offload` | `on` | Offloads 4-antenna MRC combining onto the Sparrow2 radio's idle 624 MHz CP core. |

---

## Safety

- **Receive-only:** the radio hook has no transmit path and refuses writes to TX registers.
- **2.4 GHz link disabled while in analog:** DJI's 2.4 GHz remote module is held off while analog runs and restored on exit.
- **Stock radio firmware untouched:** the receive hook (`radio_hook.bin` / `cp_hook.bin`) is loaded strictly into Sparrow2 RAM; leaving analog or rebooting restores stock DJI firmware.
- **O4 armed-aircraft gate:** entering analog, scanning, or switching channels is refused while a connected O4 aircraft is armed (and for 10 s after link loss).
- **No `/system` or `/vendor` writes by the mod itself.**

---

## Build and Test

Inside a `tinkerglass` workspace with this repository checked out at `mods-external/analog`:

```sh
./tg dev build --only=analog
./node_modules/.bin/tsx --test mods-external/analog/test/*.test.ts
./tg dev pack --dir=mods-external/analog
```

---

## Upstream & Credits

This repository is a fork of **[tinkerglass-org/tinkerglass-mod-analog](https://github.com/tinkerglass-org/tinkerglass-mod-analog)**, extended with the Field Toolkit features (5.8 GHz spectrum analyzer, Pack Counter, Drone Finder with `A2/A3` direction & piezo parktronic, and calibrated RSSI distance) by [kalabayevaltair](https://github.com/kalabayevaltair).

Huge thanks to the upstream authors and contributors who built the analog receiver, 4-antenna MRC, HUD, and platform:

- [MacieGx](https://github.com/MacieGx): initial Analog FPV mod, 4-antenna combining, gain control, picture sync, recording
- [yi5](https://github.com/0x796935) (`0x796935`): CP-core antenna combining, Reception HUD (`view/g3_analog_hud.h` from [AnalG3N](https://codeberg.org/yi5/AnalG3N)), Native 2x scaling, click filter threshold
- [LAP87](https://github.com/LAP87): [OpenDJI](https://github.com/LAP87/OpenDJI) (receive hook, loader, sample format, and CVBS video decoder under MIT — see [view/LICENSE.OpenDJI](view/LICENSE.OpenDJI))
- [dmitrii-galantsev](https://github.com/dmitrii-galantsev): weak NTSC color, faster scaler, console channel page, leaving analog cleanly
- [IIIEBA](https://github.com/IIIEBA): quick bar
- [FLORIANSV35](https://github.com/FLORIANSV35): quick bar button sounds, smoothed per-antenna HUD bars
- [Zuim](https://github.com/zuim): display code, `aircraft_list` compatibility, Status menu channel list
- [stv0g](https://github.com/stv0g): keycap hints, safer file writes
- [FelipeCris](https://github.com/FelipeCris): automatic color control, PAL line averaging, and strided input concepts (OpenDJI PR 6)

Licensed under **AGPL-3.0-or-later** (with OpenDJI components under MIT as noted in [view/LICENSE.OpenDJI](view/LICENSE.OpenDJI)).
