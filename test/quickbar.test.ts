// Quick bar optional Field Toolkit shortcuts host tests:
// verifies default quickbar_tools=0 keeps classic 5-tile focus, and quickbar_tools=1
// launches Spectrum (analog.2) and Drone Finder (analog.3) via core.menu launch requests.
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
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
const LAUNCH_DIR = dirname(CONTRACT.files.launch as string);
const TMP = tmpDir("tg-quickbar-");
const BIN = join(TMP, "quickbar");

before(() => {
  execFileSync("cc", [
    "-DTG_HOST", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-format-truncation", "-std=gnu11",
    "-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"), "-I", join(REPO, "device/lib/ui"),
    "-o", BIN, join(MOD, "quickbar.c"), join(REPO, "device/lib/ui/ui.c"),
    join(REPO, "device/lib/ui/draw.c"), join(REPO, "device/runtime/common/tgc.c"), "-lm", "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

function makeRoot(cfgText: string, armed = false): string {
  const r = mkdtempSync(join(TMP, "root-"));
  mkdirSync(join(r, DATA), { recursive: true });
  mkdirSync(join(r, CONFIG), { recursive: true });
  mkdirSync(join(r, LOG), { recursive: true });
  mkdirSync(join(r, RUN, POPUP_DIR), { recursive: true });
  mkdirSync(join(r, RUN, LAUNCH_DIR), { recursive: true });
  writeFileSync(join(r, DATA, "analog.conf"), "mode=1\nband=R\nchannel=4\nfreq_mhz=5806\nlocked=1\n");
  writeFileSync(join(r, DATA, "analog.status"), "state=viewing\nlink=1\nvideo=1\nsync=98\nsignal_db=-52\nstandard=NTSC\n");
  writeFileSync(join(r, CONFIG, "analog.conf"), cfgText);
  if (armed) writeFileSync(join(r, DATA, "flying"), "1\n");
  return r;
}

function runQuickbar(root: string, keys: string): string[] {
  const r = spawnSync(BIN, {
    encoding: "utf8",
    env: {
      ...process.env,
      TG_ROOT: root,
      TG_RUN_ROOT: join(root, RUN),
      TG_CONFIG_FILE: join(root, CONFIG, "analog.conf"),
      TG_UI_FONTS: join(REPO, "device/lib/ui/font"),
      TG_UI_KEYS: keys,
    },
  });
  assert.equal(r.status, 0, `quickbar exited ${r.status}:\n${r.stderr}`);
  const launchDir = join(root, RUN, LAUNCH_DIR);
  return readdirSync(launchDir)
    .filter((f) => f.startsWith("launch-"))
    .map((f) => readFileSync(join(launchDir, f), "utf8").trim());
}

test("quickbar_tools=0 (default) does not expose Spectrum or Finder shortcuts", () => {
  const root = makeRoot("");
  // Initial focus is BAND -> RIGHT -> CHANNEL -> RIGHT clamped at CHANNEL -> OK does nothing
  const reqs = runQuickbar(root, "RIGHT,RIGHT,OK,BACK");
  assert.deepEqual(reqs, []);
});

test("quickbar_tools=1 launches Spectrum (analog.2) and Drone Finder (analog.3)", () => {
  const root1 = makeRoot("quickbar_tools=1\n");
  // BAND -> CHANNEL -> SPECTRUM -> OK
  assert.deepEqual(runQuickbar(root1, "RIGHT,RIGHT,OK"), ["analog.2"]);

  const root2 = makeRoot("quickbar_tools=1\n");
  // BAND -> CHANNEL -> SPECTRUM -> FINDER -> OK
  assert.deepEqual(runQuickbar(root2, "RIGHT,RIGHT,RIGHT,OK"), ["analog.3"]);
});

test("quickbar_tools=1 blocks Spectrum while O4 armed but still allows Finder", () => {
  const root1 = makeRoot("quickbar_tools=1\n", true);
  assert.deepEqual(runQuickbar(root1, "RIGHT,RIGHT,OK,BACK"), []);

  const root2 = makeRoot("quickbar_tools=1\n", true);
  assert.deepEqual(runQuickbar(root2, "RIGHT,RIGHT,RIGHT,OK"), ["analog.3"]);
});
