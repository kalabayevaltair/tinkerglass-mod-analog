// Field Toolkit primitives: distance estimation, RSSI smoothing, 5s MAX peak,
// A2/A3 left-right direction, parktronic timing, pack counter, and seqlocked telemetry.
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-field-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE",
    "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "field_math_test"), join(DIR, "field_math_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("field toolkit primitives: distance, smoother, peak, direction, pack counter, telemetry", () => {
  const r = spawnSync(join(BIN, "field_math_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
