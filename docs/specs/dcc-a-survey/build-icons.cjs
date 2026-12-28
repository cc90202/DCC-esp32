// Run with --check to verify that the firmware uses the gallery's exact pixels.
const { icons, codes, names } = require("./tn218.js");
const fs = require("node:fs");
const assert = require("node:assert/strict");
const path = require("node:path").resolve(
  __dirname,
  "../../../src/display/tn218.bin",
);
assert.equal(icons.length, 143);
assert.equal(new Set(icons.map(String)).size, 143);
icons.forEach((bitmap, i) => {
  assert.equal(codes[i], i < 128 ? i : i + 64);
  assert.equal(bitmap.length, 72);
  assert(bitmap.some(Boolean));
});
const data = Buffer.concat(icons);
if (process.argv.includes("--check"))
  assert(data.equals(fs.readFileSync(path)));
else fs.writeFileSync(path, data);

const labels = require("node:path").resolve(__dirname, "../../../crates/dcc-web/pages/icon-names.json");
const json = JSON.stringify(names, null, 2) + "\n";
if (process.argv.includes("--check")) assert.equal(fs.readFileSync(labels, "utf8"), json);
else fs.writeFileSync(labels, json);
