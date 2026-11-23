// smoke.mjs - runs viewer.js without a browser, against stand-ins for Three.js and the
// page, to catch errors in the viewer's own code (undefined names, wrong logic paths) in
// replay and live mode. It cannot check what Three.js draws; that is the manual check
// list (docs/learning/PHASE10B_WALKTHROUGH.md).
//
// Usage (from python/tests/test_viewer.py, which builds the folder layout):
//   node smoke.mjs <viewer.js copy> replay <replay.json>
//   node smoke.mjs <viewer.js copy> live <stream.ndjson>
// Prints a JSON report: the HUD texts, events listed, errors.
import { readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";

const [, , viewerPath, mode, dataPath] = process.argv;
const errors = [];
console.error = (...a) => errors.push(a.map(String).join(" "));

// --- the page -----------------------------------------------------------------------
const elements = new Map();
function element(id) {
  const listeners = {};
  const classes = new Set(id === "message" ? ["hidden"] : []);
  return {
    id, textContent: "", value: id === "speed" ? "1" : id === "camera" ? "chase" : "0", checked: true,
    disabled: false, title: "", className: "", tagName: "DIV", type: "", children: [],
    classList: { add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c) },
    addEventListener: (k, f) => { (listeners[k] ??= []).push(f); },
    fire: (k, e = {}) => (listeners[k] ?? []).forEach((f) => f({ target: elements.get(id), ...e })),
    appendChild(c) { this.children.push(c); return c; },
  };
}
globalThis.document = {
  getElementById: (id) => { if (!elements.has(id)) elements.set(id, element(id)); return elements.get(id); },
  createElement: () => element(""),
  createTextNode: (t) => ({ text: t }),
  activeElement: null,
};
const winListeners = {};
globalThis.window = {
  innerWidth: 1280, innerHeight: 720, devicePixelRatio: 2,
  location: { search: mode === "live" ? "?live" : "" },
  addEventListener: (k, f) => { (winListeners[k] ??= []).push(f); },
};

// --- data -----------------------------------------------------------------------------
let streamLines = [];
if (mode === "replay") {
  const doc = JSON.parse(readFileSync(dataPath, "utf8"));
  globalThis.fetch = async () => ({ ok: true, status: 200, json: async () => doc });
} else {
  streamLines = readFileSync(dataPath, "utf8").split("\n").filter((l) => l.trim());
}
let source = null;
globalThis.EventSource = class {
  constructor(url) { this.url = url; source = this; this.closed = false; }
  close() { this.closed = true; }
};
const deliver = (n) => {  // n more stream lines to the page
  for (let k = 0; k < n && streamLines.length; k++) {
    const line = streamLines.shift();
    const msg = JSON.parse(line);
    if (msg.type === "header") msg.live_speed = 1;
    source.onmessage({ data: JSON.stringify(msg) });
  }
};

// --- run ------------------------------------------------------------------------------
await import(pathToFileURL(viewerPath).href);
const loop = () => globalThis.__vtvl_loop;
if (mode === "live") {
  for (let i = 0; i < 50 && !source; i++) await new Promise((r) => setTimeout(r, 10));
  deliver(1);  // the header
}
for (let i = 0; i < 200 && !loop(); i++) await new Promise((r) => setTimeout(r, 10));
if (!loop()) errors.push("the animation loop never started");

let now = 0;
const frames = (n, step = 1000 / 60) => { for (let i = 0; i < n; i++) { now += step; loop()(now); } };
const hud = () => Object.fromEntries([...elements].filter(([k]) => k.startsWith("h_") || k === "verdict" || k === "title")
  .map(([k, e]) => [k, e.textContent]));
const report = { mode, errors, snapshots: [] };
if (loop()) {
  if (mode === "replay") {
    frames(2);
    report.snapshots.push(hud());
    elements.get("play").fire("click");  // play at 1x for 5 s
    frames(300);
    report.snapshots.push(hud());
    for (const v of ["0", "500", "1000"]) {  // scrub
      elements.get("scrub").value = v;
      elements.get("scrub").fire("input");
      frames(2);
      report.snapshots.push(hud());
    }
    elements.get("back").fire("click");
    elements.get("fwd").fire("click");
    for (const c of ["pad", "free", "chase"]) {
      elements.get("camera").value = c;
      elements.get("camera").fire("change");
      frames(2);
    }
    elements.get("event_list").children.at(-1)?.fire?.("click");
    frames(2);
    report.snapshots.push(hud());
  } else {
    frames(3);  // header only: the ground, no vehicle yet
    while (streamLines.length) { deliver(40); frames(2); }
    frames(5);
    report.snapshots.push(hud());
    report.stream_closed = source.closed;
  }
}
report.events_listed = elements.get("event_list")?.children.length ?? 0;
report.message = elements.get("message")?.textContent ?? "";
process.stdout.write(JSON.stringify(report));
