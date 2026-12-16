// 5.8 GHz 48-channel Spectrum Analyzer host tests:
// launches spectrum with -DTG_HOST, verifies spectrum command issuance,
// live mmap reading, navigation across bands/channels, untunable L1-L4 guard,
// OK tuning, and BACK restoration.
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const MOD = resolve(DIR, "..");
const REPO = resolve(DIR, "../../..");
const CONTRACT = JSON.parse(readFileSync(join(REPO, "contract/device.json"), "utf8"));
const { analog_dir: DATA, log: LOG, run: RUN } = CONTRACT.paths;
const POPUP_DIR = dirname(CONTRACT.files.popup as string);
const TMP = tmpDir("tg-spectrum-");
const BIN = join(TMP, "spectrum");

before(() => {
  execFileSync("cc", [
    "-DTG_HOST", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-format-truncation", "-std=gnu11",
    "-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"), "-I", join(REPO, "device/lib/ui"),
    "-o", BIN, join(MOD, "spectrum.c"), join(REPO, "device/lib/ui/ui.c"),
    join(REPO, "device/lib/ui/draw.c"), join(REPO, "device/runtime/common/tgc.c"), "-lm", "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

function makeRoot(conf = "mode=1\nband=R\nchannel=0\nfreq_mhz=5658\nlocked=1\n", armed = false): string {
  const r = mkdtempSync(join(TMP, "root-"));
  mkdirSync(join(r, DATA), { recursive: true });
  mkdirSync(join(r, LOG), { recursive: true });
  mkdirSync(join(r, RUN, POPUP_DIR), { recursive: true });
  mkdirSync(join(r, RUN, "analog"), { recursive: true });
  writeFileSync(join(r, DATA, "analog.conf"), conf);
  writeFileSync(join(r, DATA, "scan-results.txt"),
    "# band ch freq nf rms est_dbm hit\n" +
    "R 1 5658 0x10 10.00 -72 0\n" +
    "R 2 5695 0x11 2.00 -91 0\n" +
    "F 1 5740 0x12 50.00 -54 1\n");
  if (armed) writeFileSync(join(r, DATA, "flying"), "1\n");
  return r;
}

function runSpectrum(root: string, keys: string) {
  const r = spawnSync(BIN, {
    encoding: "utf8",
    env: {
      ...process.env,
      TG_ROOT: root,
      TG_RUN_ROOT: join(root, RUN),
      TG_UI_FONTS: join(REPO, "device/lib/ui/font"),
      TG_UI_KEYS: keys,
    },
  });
  assert.equal(r.status, 0, `spectrum exited ${r.status}:\n${r.stderr}`);
  const cmdPath = join(root, DATA, "analog.cmd");
  return {
    cmd: existsSync(cmdPath) ? readFileSync(cmdPath, "utf8") : "",
    conf: readFileSync(join(root, DATA, "analog.conf"), "utf8"),
  };
}

test("spectrum starts sweep, navigates to R2 (RIGHT + OK), tunes and saves conf", () => {
  const root = makeRoot();
  const { cmd, conf } = runSpectrum(root, "RIGHT,OK");
  assert.equal(cmd, "spectrum\nset-mode analog band R ch 2 freq 5695\n");
  assert.match(conf, /band=R/);
  assert.match(conf, /channel=1/);
  assert.match(conf, /freq_mhz=5695/);
});

test("spectrum DOWN jumps to next band (R1 -> F1) and tunes F1 on OK", () => {
  const root = makeRoot();
  const { cmd } = runSpectrum(root, "DOWN,OK");
  assert.equal(cmd, "spectrum\nset-mode analog band F ch 1 freq 5740\n");
});

test("spectrum refuses to tune untunable Lowband L1 (5333 MHz) and restores previous channel on BACK", () => {
  const root = makeRoot();
  // R1 -> UP focuses AUTO-FIND VTX -> second UP wraps to L1 (band 5, ch 0 = 5333 MHz untunable), OK refused, BACK restores R1
  const { cmd } = runSpectrum(root, "UP,UP,OK,BACK");
  assert.equal(cmd, "spectrum\nset-mode analog band R ch 1 freq 5658\n");
});

test("spectrum Auto-Find VTX (UP + OK) jumps to strongest active signal on R/F/E/B/A", () => {
  const root = makeRoot();
  // Seeded scan has F1 at -54 dB (strongest) vs R2 at -91 dB (floor)
  const { cmd, conf } = runSpectrum(root, "UP,OK");
  assert.equal(cmd, "spectrum\nset-mode analog band F ch 1 freq 5740\n");
  assert.match(conf, /band=F/);
  assert.match(conf, /channel=0/);
  assert.match(conf, /freq_mhz=5740/);
});

test("spectrum Auto-Find VTX ignores Lowband and quiet noise, restoring previous channel on BACK", () => {
  const root = makeRoot();
  writeFileSync(join(root, DATA, "scan-results.txt"),
    "# band ch freq nf rms est_dbm hit\n" +
    "R 1 5658 0x10 2.00 -91 0\n" +
    "R 2 5695 0x11 2.00 -92 0\n" +
    "L 5 5493 0x12 90.00 -38 1\n");
  const { cmd } = runSpectrum(root, "UP,OK,BACK");
  assert.equal(cmd, "spectrum\nset-mode analog band R ch 1 freq 5658\n");
});

test("spectrum refuses scan and tune while O4 aircraft is armed", () => {
  const root = makeRoot("mode=0\n", true);
  const { cmd } = runSpectrum(root, "OK,BACK");
  assert.equal(cmd, "");
});
