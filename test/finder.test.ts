// Drone Finder Mode & Pack Counter reset host tests:
// compiles finder.c with -DTG_HOST, feeds live seqlocked 4-antenna telemetry,
// verifies Set 1m calibration writes rssi_1m to config/analog.conf, environment
// toggle writes dist_env, parktronic sends valid BEEP datagrams, and --reset-packs
// resets packs.state to 0.
import assert from "node:assert/strict";
import { execFileSync, spawn, spawnSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const MOD = resolve(DIR, "..");
const REPO = resolve(DIR, "../../..");
const CONTRACT = JSON.parse(readFileSync(join(REPO, "contract/device.json"), "utf8"));
const { analog_dir: DATA, log: LOG, run: RUN, config: CONFIG } = CONTRACT.paths;
const POPUP_DIR = dirname(CONTRACT.files.popup as string);
const TMP = tmpDir("tg-finder-");
const BIN = join(TMP, "finder");
const SEED_BIN = join(TMP, "seed_telem");
const BEEP_BIN = join(TMP, "beep_recv");

const BEEP_RECV_SRC = `
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include "beep.h"
int main(int argc, char **argv) {
  unlink(argv[1]);
  int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
  if (fd < 0) return 2;
  struct sockaddr_un a = { .sun_family = AF_UNIX };
  snprintf(a.sun_path, sizeof a.sun_path, "%s", argv[1]);
  if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) return 3;
  puts("READY"); fflush(stdout);
  struct pollfd p = { .fd = fd, .events = POLLIN };
  if (poll(&p, 1, 2000) <= 0) return 4;
  analog_beep_req_t req = { 0 };
  if (recv(fd, &req, sizeof req, 0) != (ssize_t)sizeof req) return 5;
  printf("BEEP magic=%x hz=%u duty=%u ms=%u\\n", req.magic, req.hz, req.duty, req.ms);
  close(fd);
  unlink(argv[1]);
  return req.magic == ANALOG_BEEP_MAGIC && req.hz >= 2200 && req.hz <= 3400 && req.duty >= 1 && req.ms >= 10 ? 0 : 6;
}
`;

const SEED_SRC = `
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "field_telem.h"
static int64_t mono_ms(void) {
  struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}
int main(int argc, char **argv) {
  analog_telem_writer_t w;
  if (analog_telem_writer_open(&w, argv[1]) < 0) return 1;
  analog_telem_t t = {
    .ants_mask = 0x0f,
    .ts_ms = mono_ms(),
    .pid = 42,
    .freq_mhz = 5806,
    .signal_db = -42,
    .ant_db = { -46, -48, -42, -49 },
    .ant_power = { 50.0f, 35.0f, 100.0f, 20.0f },
    .four = 1,
    .video = 1,
    .sync = 98,
    .channel = "R5",
  };
  analog_telem_write(&w, &t);
  return 0;
}
`;

before(() => {
  execFileSync("cc", [
    "-DTG_HOST", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-format-truncation", "-std=gnu11",
    "-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"), "-I", join(REPO, "device/lib/ui"),
    "-o", BIN, join(MOD, "finder.c"), join(REPO, "device/lib/ui/ui.c"),
    join(REPO, "device/lib/ui/draw.c"), join(REPO, "device/runtime/common/tgc.c"), "-lm", "-lpthread",
  ], { stdio: "inherit" });
  const seedC = join(TMP, "seed.c");
  writeFileSync(seedC, SEED_SRC);
  execFileSync("cc", [
    "-O1", "-std=gnu11", "-D_GNU_SOURCE",
    "-I", join(REPO, "device/sdk"), "-I", MOD,
    "-o", SEED_BIN, seedC,
  ], { stdio: "inherit" });
  const beepC = join(TMP, "beep_recv.c");
  writeFileSync(beepC, BEEP_RECV_SRC);
  execFileSync("cc", [
    "-O1", "-std=gnu11", "-D_GNU_SOURCE",
    "-I", join(REPO, "device/sdk"), "-I", MOD,
    "-o", BEEP_BIN, beepC,
  ], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

function makeRoot(): string {
  const r = mkdtempSync(join(TMP, "root-"));
  mkdirSync(join(r, DATA), { recursive: true });
  mkdirSync(join(r, CONFIG), { recursive: true });
  mkdirSync(join(r, LOG), { recursive: true });
  mkdirSync(join(r, RUN, POPUP_DIR), { recursive: true });
  mkdirSync(join(r, RUN, "analog"), { recursive: true });
  writeFileSync(join(r, CONFIG, "analog.conf"), "bandwidth=20 MHz\ndist_env=Open\nrssi_1m=-35\n");
  writeFileSync(join(r, DATA, "packs.state"), "count=5\n");
  return r;
}

test("finder --reset-packs resets packs.state atomically to 0", () => {
  const root = makeRoot();
  const r = spawnSync(BIN, ["--reset-packs"], {
    encoding: "utf8",
    env: { ...process.env, TG_ROOT: root, TG_RUN_ROOT: join(root, RUN) },
  });
  assert.equal(r.status, 0, r.stderr);
  assert.equal(readFileSync(join(root, DATA, "packs.state"), "utf8"), "count=0\n");
});

test("finder calibrates Set 1m (OK) and toggles environment (UP) preserving other settings", () => {
  const root = makeRoot();
  const telemPath = join(root, RUN, "analog/telemetry");
  assert.equal(spawnSync(SEED_BIN, [telemPath]).status, 0);

  const r = spawnSync(BIN, {
    encoding: "utf8",
    env: {
      ...process.env,
      TG_ROOT: root,
      TG_RUN_ROOT: join(root, RUN),
      TG_UI_FONTS: join(REPO, "device/lib/ui/font"),
      TG_UI_KEYS: "OK,UP,LEFT,BACK",
    },
  });
  assert.equal(r.status, 0, `finder exited ${r.status}:\n${r.stderr}`);
  const cfg = readFileSync(join(root, CONFIG, "analog.conf"), "utf8");
  assert.match(cfg, /bandwidth=20 MHz/);
  assert.match(cfg, /rssi_1m=-42/);
  assert.match(cfg, /dist_env=Obstacles/);
});

test("finder Set 1m saves into active VTX power preset slot (25 mW) without overwriting standard rssi_1m", () => {
  const root = makeRoot();
  writeFileSync(join(root, CONFIG, "analog.conf"), "vtx_preset=25 mW\nrssi_1m=-35\nrssi_1m_25mw=-40\n");
  const telemPath = join(root, RUN, "analog/telemetry");
  assert.equal(spawnSync(SEED_BIN, [telemPath]).status, 0);

  const r = spawnSync(BIN, {
    encoding: "utf8",
    env: {
      ...process.env,
      TG_ROOT: root,
      TG_RUN_ROOT: join(root, RUN),
      TG_UI_FONTS: join(REPO, "device/lib/ui/font"),
      TG_UI_KEYS: "OK,BACK",
    },
  });
  assert.equal(r.status, 0, `finder exited ${r.status}:\n${r.stderr}`);
  const cfg = readFileSync(join(root, CONFIG, "analog.conf"), "utf8");
  assert.match(cfg, /vtx_preset=25 mW/);
  assert.match(cfg, /rssi_1m=-35/);
  assert.match(cfg, /rssi_1m_25mw=-42/);
});

test("finder sends parktronic BEEP datagram to run/analog/beep.sock", async () => {
  const root = makeRoot();
  const telemPath = join(root, RUN, "analog/telemetry");
  const sockPath = join(root, RUN, "analog/beep.sock");
  assert.equal(spawnSync(SEED_BIN, [telemPath]).status, 0);

  const srv = spawn(BEEP_BIN, [sockPath], { stdio: ["ignore", "pipe", "pipe"] });
  let out = "";
  await new Promise<void>((res, rej) => {
    srv.stdout.on("data", (d) => {
      out += d.toString();
      if (out.includes("READY")) res();
    });
    srv.on("error", rej);
  });

  const r = spawnSync(BIN, {
    encoding: "utf8",
    env: {
      ...process.env,
      TG_ROOT: root,
      TG_RUN_ROOT: join(root, RUN),
      TG_UI_FONTS: join(REPO, "device/lib/ui/font"),
      TG_UI_KEYS: "TIMEOUT,BACK",
    },
  });
  assert.equal(r.status, 0, r.stderr);
  const code = await new Promise<number | null>((res) => srv.on("close", res));
  assert.equal(code, 0, `beep listener failed (${code}): ${out}`);
  assert.match(out, /BEEP magic=50454542/);
});
