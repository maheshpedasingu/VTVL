// viewer.js - VTVL replay viewer (Phase 10b; requirements VIS-01 to VIS-05, VIS-08).
//
// Loads ./replay.json (schema vtvl-replay, version 1; docs/MATHEMATICAL_MODEL.md
// section 24) and draws the logged flight. The only calculations are those of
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

async function main() {
  const response = await fetch("./replay.json");
  if (!response.ok) throw new Error(`replay.json: HTTP ${response.status}`);
  const doc = await response.json();
  if (doc.schema !== SCHEMA || doc.version !== VERSION) {
    throw new Error(`replay.json is ${doc.schema} version ${doc.version}; this viewer reads ${SCHEMA} version ${VERSION}`);
  }
  const S = doc.series;
  const G = doc.geometry;
  const ts = S.t_s;
  const t0 = ts[0];
  const t1 = ts[ts.length - 1];
  const hasEstimate = S.est_x_m.some((v) => v !== null);
  $("title").textContent = `${doc.scenario} (${doc.vehicle})`;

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

  // Trajectory: the whole path faint, the flown part bright (draw range).
  const path = new Float32Array(ts.length * 3);
  for (let i = 0; i < ts.length; i++) {
    const p = toThreeVector([S.x_m[i], S.y_m[i], S.z_m[i]]);
    path.set(p, i * 3);
  }
  const pathGeom = new THREE.BufferGeometry();
  pathGeom.setAttribute("position", new THREE.BufferAttribute(path, 3));
  scene.add(new THREE.Line(pathGeom, new THREE.LineBasicMaterial({ color: 0x30363d })));
  const flownGeom = new THREE.BufferGeometry();
  flownGeom.setAttribute("position", new THREE.BufferAttribute(path, 3));
  const flown = new THREE.Line(flownGeom, new THREE.LineBasicMaterial({ color: 0xf0b72f }));
  scene.add(flown);

  const thrustMax = Math.max(1, ...S.thrust_n);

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
  const state = { t: t0, playing: false, speed: 1 };
  let scrubbing = false;

  // Events list (VIS-04).
  const list = $("event_list");
  const items = doc.events.map((e) => {
    const li = document.createElement("li");
    const t = document.createElement("span");
    t.className = "t";
    t.textContent = e.t_s.toFixed(2);
    li.appendChild(t);
    li.appendChild(document.createTextNode(e.name));
    li.title = e.name;
    li.addEventListener("click", () => { state.t = e.t_s; state.playing = false; });
    list.appendChild(li);
    return li;
  });

  window.vtvlViewer = { doc, state };  // for checks from the browser console
  const play = (on) => {
    state.playing = on;
    if (on && state.t >= t1) state.t = t0;
    $("play").textContent = on ? "pause" : "play";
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
  $("scrub").addEventListener("input", (e) => { state.t = t0 + (t1 - t0) * Number(e.target.value) / 1000; });
  $("scrub").addEventListener("pointerdown", () => { scrubbing = true; });
  window.addEventListener("pointerup", () => { scrubbing = false; });
  $("camera").addEventListener("change", (e) => setCamera(e.target.value, vehicle.root.position));
  $("ghost").disabled = !hasEstimate;
  if (!hasEstimate) $("ghost").checked = false;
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
  const td = doc.touchdown;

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
    flown.geometry.setDrawRange(0, locate(ts, state.t).i + 1);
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
    if (td.occurred && state.t >= td.t_s) {
      const end = state.t >= t1 - 1e-9 ? `; run ended: ${doc.termination}` : "";
      v.textContent = `touchdown ${td.vertical_speed_m_s.toFixed(2)} m/s down, ${td.horizontal_speed_m_s.toFixed(2)} m/s `
        + `sideways, tilt ${td.tilt_deg.toFixed(2)} deg: ${td.outcome || "-"}`
        + `${td.outcome ? (td.within_limits ? " (within limits)" : " (OUTSIDE limits)") : ""}${end}`;
      v.className = td.within_limits ? "ok" : "bad";
    } else if (state.t >= t1 - 1e-9) {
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
    if (state.playing) {
      state.t += dt * state.speed;
      if (state.t >= t1) { state.t = t1; play(false); }
    }
    const s = sampleAt(S, state.t);
    place(s);
    hud(s);
    if (!scrubbing) {
      $("scrub").value = String(Math.round(1000 * (state.t - t0) / (t1 - t0)));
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
}

main().catch((e) => {
  console.error(e);
  showMessage(`The viewer could not start: ${e.message}`);
});
