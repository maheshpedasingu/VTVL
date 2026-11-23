// math_check.mjs - prints the viewer's calculations for given inputs as JSON, so the
// Python tests can compare them with the reference (python/tests/test_viewer.py).
// Usage: node math_check.mjs <replay.json> <t1> <t2> ...
import { readFileSync } from "node:fs";
import { sampleAt, slerp, toThreeQuaternion, toThreeVector, rotate, nozzleAxisB, footL } from "../replay_math.js";

const [, , path, ...times] = process.argv;
const doc = JSON.parse(readFileSync(path, "utf8"));
const out = { samples: [], feet: [], extra: {} };
for (const t of times.map(Number)) {
  const s = sampleAt(doc.series, t);
  out.samples.push(s);
  out.feet.push([0, 1, 2, 3].slice(0, doc.geometry.legs.count).map((k) => footL(doc.geometry, s, k)));
}
out.extra.slerp_half = slerp([1, 0, 0, 0], [Math.cos(0.5), 0, Math.sin(0.5), 0], 0.5);
out.extra.slerp_neg = slerp([1, 0, 0, 0], [-Math.cos(0.5), 0, -Math.sin(0.5), 0], 0.5);
out.extra.three_up = toThreeVector([0, 0, 1]);
out.extra.three_north = toThreeVector([0, 1, 0]);
out.extra.three_q = toThreeQuaternion([0.1, 0.2, 0.3, 0.4]);
out.extra.rotate = rotate([Math.cos(0.3), Math.sin(0.3), 0, 0], [0, 1, 0]);
out.extra.nozzle = nozzleAxisB(0.05, -0.03);
process.stdout.write(JSON.stringify(out, (k, v) => (typeof v === "number" && Number.isNaN(v) ? null : v)));
