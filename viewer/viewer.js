// viewer.js - VTVL replay viewer (Phase 10b; requirements VIS-01 to VIS-05, VIS-08).
//
// Replay: loads ./replay.json (schema vtvl-replay, version 1; docs/MATHEMATICAL_MODEL.md
// section 24) and draws the logged flight. Live (Phase 10c, page opened with ?live):
// receives the stream (schema vtvl-stream, version 1) from /live by Server-Sent Events,
// draws each sample as it arrives, and keeps the run for replay when it ends. The only calculations are those of
// replay_math.js: interpolation between two logged samples and the frame map from
// L (East, North, Up) to Three.js (y up). Nothing here integrates motion (VIS-01).
//
// Body-frame geometry is laid out in mapped body axes (bodyToThree), because the
// attitude is mapped with the same rotation (toThreeQuaternion).

import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";
import {
  bodyToThree, footL, locate, nozzleAxisB, sampleAt, stationToL, toThreeQuaternion, toThreeVector,
} from "./replay_math.js";

const SCHEMA = "vtvl-replay";
const LIVE_SCHEMA = "vtvl-stream";
const VERSION = 1;
const $ = (id) => document.getElementById(id);

function showMessage(text) {
  const m = $("message");
  m.textContent = text;
  m.classList.remove("hidden");
}

function v3(a) {
  const [x, y, z] = toThreeVector(a);
  return new THREE.Vector3(x, y, z);
}

function setQuaternion(obj, qLB) {
  const [w, x, y, z] = toThreeQuaternion(qLB);
  obj.quaternion.set(x, y, z, w);  // THREE.Quaternion takes (x, y, z, w)
}

// ---------------------------------------------------------------------------
// Scene pieces

// A frustum between stations xa (radius ra) and xb (radius rb), along mapped body x.
function frustum(seg, material, pivot = 0) {
  const len = Math.max(seg.x_b_m - seg.x_a_m, 1e-3);
  const g = new THREE.CylinderGeometry(seg.r_b_m, seg.r_a_m, len, 32, 1, false);
  const mesh = new THREE.Mesh(g, material);
  mesh.rotation.z = -Math.PI / 2;  // cylinder axis +y -> body +x (top at xb)
  mesh.position.set((seg.x_a_m + seg.x_b_m) / 2 - pivot, 0, 0);
  return mesh;
}

// The vehicle: root at the CoM with the attitude; inside it, the structure shifted by
// -x_cm; inside that, the engine group at the gimbal pivot (station 0), rotated to the
// nozzle axis, carrying the engine frustum and the plume.
function buildVehicle(geometry, materials, withPlume) {
  const root = new THREE.Group();
  const structure = new THREE.Group();
  root.add(structure);
  const engine = new THREE.Group();
  structure.add(engine);
  const segs = geometry.segments.length > 0
    ? geometry.segments
    : [{ x_a_m: 0, r_a_m: 0.6, x_b_m: 10, r_b_m: 0.6 }];  // no collision geometry: a plain cylinder
  // The engine is the segment that starts at the nozzle exit; the others are the body.
  let engineIndex = 0;
  segs.forEach((s, k) => {
    if (Math.abs(s.x_a_m - geometry.nozzle_exit_x_m) < Math.abs(segs[engineIndex].x_a_m - geometry.nozzle_exit_x_m)) {
      engineIndex = k;
    }
  });
  segs.forEach((s, k) => {
    if (k === engineIndex) engine.add(frustum(s, materials.engine));
    else structure.add(frustum(s, materials.body));
  });
  let plume = null;
  if (withPlume) {
    const exit = segs[engineIndex];
    const r0 = Math.min(exit.r_a_m, exit.r_b_m);
    const g = new THREE.CylinderGeometry(r0, r0 * 3.0, 1, 24, 1, true);
    g.translate(0, -0.5, 0);  // top at y = 0, extends to y = -1
    const mat = new THREE.MeshBasicMaterial({
      color: 0xffa040, transparent: true, opacity: 0.55, depthWrite: false,
      blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
    });
    const mesh = new THREE.Mesh(g, mat);
    mesh.rotation.z = -Math.PI / 2;  // +y -> +x: the plume extends toward -x
    plume = new THREE.Group();
    plume.position.set(geometry.nozzle_exit_x_m, 0, 0);
    plume.add(mesh);
    engine.add(plume);
  }
  return { root, structure, engine, plume };
}

function buildGround(scene, siteL) {
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(6000, 6000),
                                new THREE.MeshLambertMaterial({ color: 0x24301f }));
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = -0.02;
  scene.add(ground);
  const fine = new THREE.GridHelper(200, 20, 0x4a5a44, 0x36432f);  // 10 m lines
  fine.position.y = 0.005;
  scene.add(fine);
  const coarse = new THREE.GridHelper(2000, 20, 0x56664f, 0x3b4834);  // 100 m lines
  coarse.position.y = 0.002;
  scene.add(coarse);
  const pad = new THREE.Mesh(new THREE.CircleGeometry(5, 48), new THREE.MeshLambertMaterial({ color: 0x6e7681 }));
  pad.rotation.x = -Math.PI / 2;
  pad.position.y = 0.01;
  scene.add(pad);
  const site = new THREE.Mesh(new THREE.RingGeometry(1.0, 1.3, 48),
                              new THREE.MeshBasicMaterial({ color: 0xf0b72f, side: THREE.DoubleSide }));
  site.rotation.x = -Math.PI / 2;
  site.position.copy(v3(siteL));
  site.position.y = 0.015;
  scene.add(site);
  // North arrow on the pad (L +y), 8 m long.
  scene.add(new THREE.ArrowHelper(v3([0, 1, 0]), new THREE.Vector3(0, 0.05, 0), 8, 0x58a6ff, 1.2, 0.6));
}

// ---------------------------------------------------------------------------
// Main

// Replay: the whole run at once.
async function loadReplay() {
  const response = await fetch("./replay.json");
  if (!response.ok) throw new Error(`replay.json: HTTP ${response.status}`);
  const doc = await response.json();
  if (doc.schema !== SCHEMA || doc.version !== VERSION) {
    throw new Error(`replay.json is ${doc.schema} version ${doc.version}; this viewer reads ${SCHEMA} version ${VERSION}`);
  }
  return doc;
}

// Live: a document that grows as the stream arrives. Resolves at the header; later
// messages append samples and events, and the end record sets the verdict.
function connectLive() {
  return new Promise((resolve, reject) => {
    const source = new EventSource("./live");
    let doc = null;
    let live = null;
    source.onmessage = (m) => {
      const msg = JSON.parse(m.data);
      if (msg.type === "header") {
        if (msg.schema !== LIVE_SCHEMA || msg.version !== VERSION) {
          source.close();
          reject(new Error(`stream is ${msg.schema} version ${msg.version}; this viewer reads ${LIVE_SCHEMA} ${VERSION}`));
          return;
        }
        doc = { ...msg, events: [], touchdown: null, termination: "", series: {} };
        for (const c of msg.columns) doc.series[c] = [];
        live = { speed: msg.live_speed ?? 1, ended: false, onSample: [], onEvent: [], onEnd: [] };
        resolve({ doc, live });
      } else if (msg.type === "sample" && doc) {
        msg.v.forEach((v, k) => doc.series[doc.columns[k]].push(v));
        live.onSample.forEach((f) => f(doc.series.t_s.length - 1));
      } else if (msg.type === "event" && doc) {
        doc.events.push({ t_s: msg.t_s, name: msg.name });
        live.onEvent.forEach((f) => f(doc.events.length - 1));
      } else if (msg.type === "end" && doc) {
        doc.termination = msg.termination;
        doc.touchdown = msg.touchdown;
        live.ended = true;
        source.close();
        live.onEnd.forEach((f) => f());
      }
    };
    source.onerror = () => {
      if (!doc) {
        source.close();
        reject(new Error("no live stream at /live (start the viewer with python -m vtvl.live)"));
      } else if (!live.ended) {
        showMessage("The live stream stopped before the run ended (see the terminal running python -m vtvl.live).");
        source.close();
      }
    };
  });
}

async function main() {
  const isLive = new URLSearchParams(window.location.search).has("live");
  if (isLive) {
    const { doc, live } = await connectLive();
    start(doc, live);
  } else {
    start(await loadReplay(), null);
  }
}

function start(doc, live) {
  const S = doc.series;
  const G = doc.geometry;
  const ts = S.t_s;  // grows in live mode
  const t0 = () => ts[0] ?? 0;
  const t1 = () => ts[ts.length - 1] ?? 0;
  $("title").textContent = `${doc.scenario} (${doc.vehicle})${live ? " - live" : ""}`;

  // Renderer, scene, camera (VIS-08: pixel ratio capped, no shadows).
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
  renderer.setSize(window.innerWidth, window.innerHeight);
  $("scene").appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0d1117);
  const camera = new THREE.PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.1, 8000);
  scene.add(new THREE.HemisphereLight(0xc8d8ff, 0x303028, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(300, 500, 200);
  scene.add(sun);
  buildGround(scene, doc.site_L);

  const vehicle = buildVehicle(G, {
    body: new THREE.MeshStandardMaterial({ color: 0xd9dde3, metalness: 0.1, roughness: 0.6 }),
    engine: new THREE.MeshStandardMaterial({ color: 0x5b6470, metalness: 0.6, roughness: 0.4 }),
  }, true);
  scene.add(vehicle.root);
  const ghostMat = new THREE.MeshBasicMaterial({ color: 0x58a6ff, transparent: true, opacity: 0.25, depthWrite: false });
  const ghost = buildVehicle(G, { body: ghostMat, engine: ghostMat }, false);
  scene.add(ghost.root);

  // Legs: drawn in world space from the attachment point (lowest body station, body
  // radius) to the foot, which sits where the logged compression puts it.
  const nLegs = G.legs ? G.legs.count : 0;
  const bodySegs = G.segments.filter((s) => Math.abs(s.x_a_m - G.nozzle_exit_x_m) > 1e-9);
  const attach = bodySegs.length > 0
    ? bodySegs.reduce((a, b) => (b.x_a_m < a.x_a_m ? b : a))
    : { x_a_m: 0.5, r_a_m: 0.6 };
  const legGeom = new THREE.BufferGeometry();
  legGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(Math.max(nLegs, 1) * 6), 3));
  const legLines = new THREE.LineSegments(legGeom, new THREE.LineBasicMaterial({ color: 0xc9d1d9 }));
  scene.add(legLines);
  const feet = [];
  for (let k = 0; k < nLegs; k++) {
    const f = new THREE.Mesh(new THREE.SphereGeometry(0.22, 12, 8), new THREE.MeshStandardMaterial({ color: 0x8b949e }));
    scene.add(f);
    feet.push(f);
  }

  // Trajectory: the whole path faint, the flown part bright (draw range). In live mode
  // points are added as samples arrive, up to the run's longest possible length.
  const capacity = live ? Math.ceil(doc.max_time_s / doc.sample_period_s) + 16 : ts.length;
  const path = new Float32Array(capacity * 3);
  let pathCount = 0;
  const pathGeom = new THREE.BufferGeometry();
  pathGeom.setAttribute("position", new THREE.BufferAttribute(path, 3));
  const flownGeom = new THREE.BufferGeometry();
  flownGeom.setAttribute("position", new THREE.BufferAttribute(path, 3));
  const addPathPoint = (i) => {
    if (i >= capacity) return;
    path.set(toThreeVector([S.x_m[i], S.y_m[i], S.z_m[i]]), i * 3);
    pathCount = Math.max(pathCount, i + 1);
    pathGeom.setDrawRange(0, pathCount);
    pathGeom.attributes.position.needsUpdate = true;
    flownGeom.attributes.position.needsUpdate = true;
  };
  for (let i = 0; i < ts.length; i++) addPathPoint(i);
  scene.add(new THREE.Line(pathGeom, new THREE.LineBasicMaterial({ color: 0x30363d })));
  const flown = new THREE.Line(flownGeom, new THREE.LineBasicMaterial({ color: 0xf0b72f }));
  scene.add(flown);

  // Plume scale: the largest logged thrust (replay) or the engine's vacuum rating (live).
  const thrustMax = live ? Math.max(1, doc.thrust_vacuum_max_n) : Math.max(1, ...S.thrust_n);

  // Cameras (VIS-05).
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enabled = false;
  let cameraMode = "chase";
  const setCamera = (mode, here) => {
    cameraMode = mode;
    $("camera").value = mode;
    controls.enabled = mode === "free";
    if (mode === "free") {
      controls.target.copy(here);
      camera.position.copy(here).add(new THREE.Vector3(25, 12, 25));
      controls.update();
    }
  };

  // Playback state (VIS-02).
  const state = { t: t0(), playing: false, speed: 1 };
  let scrubbing = false;

  // Events list (VIS-04).
  const list = $("event_list");
  const items = [];
  const addEventItem = (k) => {
    const e = doc.events[k];
    const li = document.createElement("li");
    const t = document.createElement("span");
    t.className = "t";
    t.textContent = e.t_s.toFixed(2);
    li.appendChild(t);
    li.appendChild(document.createTextNode(e.name));
    li.title = e.name;
    li.addEventListener("click", () => { state.t = e.t_s; play(false); });
    list.appendChild(li);
    items.push(li);
  };
  doc.events.forEach((_, k) => addEventItem(k));

  window.vtvlViewer = { doc, state };  // for checks from the browser console
  // In live mode, play means "follow the stream"; pause lets you look back through what
  // has arrived; play again jumps back to the latest sample.
  const following = () => live && !live.ended;
  const play = (on) => {
    state.playing = on;
    if (on && !following() && state.t >= t1()) state.t = t0();
    $("play").textContent = on ? (following() ? "pause (live)" : "pause") : (following() ? "follow live" : "play");
  };
  // One logged sample forward or back: forward is always sample i+1; back is sample i
  // if between samples, else i-1.
  const step = (d) => {
    const { i, u } = locate(ts, state.t);
    const k = Math.min(ts.length - 1, Math.max(0, d > 0 ? i + 1 : (u > 0 ? i : i - 1)));
    state.t = ts[k];
    play(false);
  };
  $("play").addEventListener("click", () => play(!state.playing));
  $("back").addEventListener("click", () => step(-1));
  $("fwd").addEventListener("click", () => step(+1));
  $("speed").addEventListener("change", (e) => { state.speed = Number(e.target.value); });
  $("scrub").addEventListener("input", (e) => {
    state.t = t0() + (t1() - t0()) * Number(e.target.value) / 1000;
    if (following()) play(false);
  });
  $("scrub").addEventListener("pointerdown", () => { scrubbing = true; });
  window.addEventListener("pointerup", () => { scrubbing = false; });
  $("camera").addEventListener("change", (e) => setCamera(e.target.value, vehicle.root.position));
  const hasEstimate = () => S.est_x_m.some((v) => v !== null);
  if (!live) {
    $("ghost").disabled = !hasEstimate();
    if (!hasEstimate()) $("ghost").checked = false;
  }
  if (live) {
    $("speed").disabled = true;  // the bridge sets the pace (python -m vtvl.live --speed)
    $("speed").title = `live at ${live.speed}x (set with --speed)`;
    live.onSample.push((i) => addPathPoint(i));
    live.onEvent.push((k) => addEventItem(k));
    live.onEnd.push(() => {
      $("speed").disabled = false;
      $("title").textContent = `${doc.scenario} (${doc.vehicle}) - live run ended, now a replay`;
      play(false);
    });
  }
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" && e.target.type !== "checkbox") return;
    if (e.code === "Space") { play(!state.playing); e.preventDefault(); }
    else if (e.code === "ArrowLeft") step(-1);
    else if (e.code === "ArrowRight") step(+1);
    else if (e.key === "1") setCamera("chase", vehicle.root.position);
    else if (e.key === "2") setCamera("pad", vehicle.root.position);
    else if (e.key === "3") setCamera("free", vehicle.root.position);
  });
  window.addEventListener("resize", () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });

  const fmt = (x, d, unit) => (Number.isFinite(x) ? `${x.toFixed(d)} ${unit}` : "-");

  // One frame: interpolate the state at state.t and place everything.
  const place = (s) => {
    const r = [s.x_m, s.y_m, s.z_m];
    const q = [s.qw, s.qx, s.qy, s.qz];
    vehicle.root.position.copy(v3(r));
    setQuaternion(vehicle.root, q);
    vehicle.structure.position.set(-s.x_cm_m, 0, 0);
    const d = bodyToThree(nozzleAxisB(s.gimbal_pitch_actual_rad, s.gimbal_yaw_actual_rad));
    vehicle.engine.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), new THREE.Vector3(d[0], d[1], d[2]).normalize());
    const lit = s.thrust_n > 1 && s.engine_mode !== 0;
    vehicle.plume.visible = lit;
    if (lit) vehicle.plume.scale.set(1.0 + 9.0 * s.thrust_n / thrustMax, 1, 1);

    const showGhost = $("ghost").checked && Number.isFinite(s.est_x_m) && Number.isFinite(s.est_qw);
    ghost.root.visible = showGhost;
    if (showGhost) {
      ghost.root.position.copy(v3([s.est_x_m, s.est_y_m, s.est_z_m]));
      setQuaternion(ghost.root, [s.est_qw, s.est_qx, s.est_qy, s.est_qz]);
      ghost.structure.position.set(-s.x_cm_m, 0, 0);
      ghost.engine.quaternion.copy(vehicle.engine.quaternion);
    }

    const pos = legGeom.attributes.position;
    for (let k = 0; k < nLegs; k++) {
      const th = (G.legs.azimuth_deg[k] * Math.PI) / 180;
      const a = stationToL(attach.x_a_m, attach.r_a_m * Math.cos(th), attach.r_a_m * Math.sin(th), r, q, s.x_cm_m);
      const f = footL(G, s, k);
      pos.setXYZ(2 * k, ...toThreeVector(a));
      pos.setXYZ(2 * k + 1, ...toThreeVector(f));
      feet[k].position.copy(v3(f));
    }
    pos.needsUpdate = true;
    flown.geometry.setDrawRange(0, Math.min(pathCount, locate(ts, state.t).i + 1));
  };

  const hud = (s) => {
    $("h_t").textContent = fmt(state.t, 2, "s");
    $("h_phase").textContent = doc.phase_names[s.phase] ?? String(s.phase);
    $("h_alt").textContent = fmt(s.z_m, 1, "m");
    $("h_vz").textContent = fmt(s.vz_m_s, 2, "m/s");
    $("h_vh").textContent = fmt(Math.hypot(s.vx_m_s, s.vy_m_s), 2, "m/s");
    $("h_tilt").textContent = fmt(s.tilt_deg, 2, "deg");
    $("h_throttle").textContent = fmt(100 * s.throttle_actual, 1, "%");
    $("h_engine").textContent = doc.engine_mode_names[s.engine_mode] ?? String(s.engine_mode);
    $("h_prop").textContent = fmt(s.usable_propellant_kg, 1, "kg");
    const ws = Math.hypot(s.wind_x_m_s, s.wind_y_m_s);
    const toward = (Math.atan2(s.wind_x_m_s, s.wind_y_m_s) * 180 / Math.PI + 360) % 360;
    $("h_wind").textContent = ws > 0.01 ? `${ws.toFixed(1)} m/s toward ${toward.toFixed(0)} deg` : "calm";
    $("h_legs").textContent = String(s.legs_in_contact);
    const e = Math.hypot(s.x_m - s.est_x_m, s.y_m - s.est_y_m, s.z_m - s.est_z_m);
    $("h_est").textContent = fmt(e, 2, "m");
    let current = -1;
    doc.events.forEach((ev, k) => { if (ev.t_s <= state.t + 1e-9) current = k; });
    items.forEach((li, k) => {
      li.className = k === current ? "current" : k < current ? "past" : "";
    });
    const v = $("verdict");
    const td = doc.touchdown;  // null until a live run ends
    const atEnd = !following() && state.t >= t1() - 1e-9;
    if (td && td.occurred && state.t >= td.t_s) {
      const end = atEnd ? `; run ended: ${doc.termination}` : "";
      v.textContent = `touchdown ${td.vertical_speed_m_s.toFixed(2)} m/s down, ${td.horizontal_speed_m_s.toFixed(2)} m/s `
        + `sideways, tilt ${td.tilt_deg.toFixed(2)} deg: ${td.outcome || "-"}`
        + `${td.outcome ? (td.within_limits ? " (within limits)" : " (OUTSIDE limits)") : ""}${end}`;
      v.className = td.within_limits ? "ok" : "bad";
    } else if (atEnd && doc.termination) {
      v.textContent = `run ended: ${doc.termination}`;
      v.className = "";
    } else {
      v.textContent = "";
    }
  };

  const camPad = v3([60, -60, 6]);  // south-east of the pad, 6 m up
  const target = new THREE.Vector3();
  const updateCamera = () => {
    target.copy(vehicle.root.position);
    if (cameraMode === "chase") {
      camera.position.copy(target).add(new THREE.Vector3(22, 8, 22));
      camera.lookAt(target);
    } else if (cameraMode === "pad") {
      camera.position.copy(camPad);
      camera.lookAt(target);
    } else {
      const delta = target.clone().sub(controls.target);
      camera.position.add(delta);  // the free camera travels with the vehicle
      controls.target.copy(target);
      controls.update();
    }
  };

  let last = performance.now();
  let frames = 0;
  let fpsT = last;
  renderer.setAnimationLoop((now) => {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (following() && state.playing) {
      // Follow the stream: advance at the live speed, never past the latest sample, and
      // catch up if more than 0.3 s behind (only logged samples are shown, VIS-01).
      state.t = Math.min(state.t + dt * live.speed, t1());
      if (t1() - state.t > 0.3) state.t = t1() - 0.05;
    } else if (state.playing) {
      state.t += dt * state.speed;
      if (state.t >= t1()) { state.t = t1(); play(false); }
    }
    if (ts.length < 2) {  // live, before the first two samples: the ground only
      renderer.render(scene, camera);
      return;
    }
    const s = sampleAt(S, state.t);
    place(s);
    hud(s);
    if (!scrubbing && t1() > t0()) {
      $("scrub").value = String(Math.round(1000 * (state.t - t0()) / (t1() - t0())));
    }
    updateCamera();
    renderer.render(scene, camera);
    frames++;
    if (now - fpsT > 500) {
      $("fps").textContent = `${Math.round((frames * 1000) / (now - fpsT))} fps`;
      frames = 0;
      fpsT = now;
    }
  });
  setCamera("chase", vehicle.root.position);
  if (live) play(true);  // follow the stream from the start
}

main().catch((e) => {
  console.error(e);
  showMessage(`The viewer could not start: ${e.message}`);
});
