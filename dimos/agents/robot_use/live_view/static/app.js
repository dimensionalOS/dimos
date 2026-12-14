// The live view: one WebSocket (see server.py) feeds every panel.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

const $ = (id) => document.getElementById(id);
const esc = (v) =>
  String(v ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
const clock = (t) => (t ? new Date(t * 1000).toLocaleTimeString([], { hour12: false }) : "");
const fmt = (v, d = 1) => (typeof v === "number" && isFinite(v) ? v.toFixed(d) : "–");
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const MASK_COLORS = ["#ff4a3d", "#3c8cff", "#ffb400", "#2fc46b", "#c45cff", "#00b8c8", "#ff7ac2", "#9bd12f"];
const maskColor = (id) => MASK_COLORS[(id - 1) % MASK_COLORS.length];

// ---------------------------------------------------------------- state
const S = {
  hello: null,
  cams: {}, // name -> {info, pose, fig, canvas, ctx, busy, next, frames[], stamp}
  joints: null,
  command: null,
  episode: null,
  step: null,
  finds: [], // segmentation events, newest last
  findShown: null,
  targets: [], // goto targets {xyz, t}
  things: [], // measured Things
  moves: [], // Move results
  conv: new Map(), // id -> {items: [], live: null, row}
  rows: [],
  selected: null,
  pinned: false,
  agentStatus: null,
  lastJointAt: 0,
};

// ---------------------------------------------------------------- socket
let socket = null;
let retry = 500;
function connect() {
  socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  socket.binaryType = "arraybuffer";
  socket.onopen = () => {
    retry = 500;
    chip("chip-link", "live", "Connected");
  };
  socket.onclose = () => {
    chip("chip-link", "bad", "Disconnected");
    setTimeout(connect, retry);
    retry = Math.min(retry * 2, 5000);
  };
  socket.onmessage = (e) => {
    if (typeof e.data === "string") {
      try {
        handle(JSON.parse(e.data));
      } catch (err) {
        console.error("live view message", err, e.data.slice(0, 300));
      }
    } else frame(e.data);
  };
}

function handle(m) {
  switch (m.type) {
    case "hello": return hello(m);
    case "camera_info": return cameraInfo(m);
    case "joints": return joints(m);
    case "command": return command(m);
    case "episode": return episode(m);
    case "event": return robotEvent(m);
    case "agent_status": return agentStatus(m);
    case "agent_rows": return agentRows(m.rows);
    case "agent_items": return agentItems(m);
    case "agent_live": return agentLive(m);
    case "agent_closed": return agentClosed(m);
    case "agent_error": return agentError(m);
  }
}

function chip(id, cls, label, detail) {
  const el = $(id);
  el.className = `chip ${cls || ""}`;
  el.querySelector("b").textContent = label;
  const em = el.querySelector("em");
  if (em && detail !== undefined) {
    em.textContent = detail;
    el.title = detail;
  }
}

// ---------------------------------------------------------------- hello / reset
function hello(m) {
  S.hello = m;
  document.title = m.title;
  $("title").textContent = m.title;
  // A reconnect starts over: everything that follows is the server's whole state.
  S.conv.clear();
  S.finds = [];
  S.targets = [];
  S.things = [];
  S.moves = [];
  S.selected = null;
  $("feed").innerHTML = '<p class="empty">Waiting for the agent\'s conversation…</p>';
  $("calls").innerHTML = "";
  callRows.length = 0;
  setupCameras(m.cameras);
  if (m.arm) loadArm(m.arm);
  else $("three-note").textContent = "No arm model";
  if (!m.agent) chip("chip-agent", "", "Agent", "not followed");
}

// ---------------------------------------------------------------- cameras
function setupCameras(names) {
  const box = $("cams");
  box.innerHTML = "";
  box.className = names.length > 1 ? "two" : "";
  for (const name of names) {
    const fig = document.createElement("figure");
    fig.className = "cam";
    fig.innerHTML = `<canvas width="640" height="360"></canvas><figcaption>${esc(label(name))} · waiting</figcaption>`;
    box.append(fig);
    const canvas = fig.querySelector("canvas");
    S.cams[name] = {
      ...(S.cams[name] || {}),
      fig, canvas, ctx: canvas.getContext("2d"), busy: false, next: null, times: [], stamp: 0, bitmap: null,
    };
  }
}
const label = (name) => name.replace(/^cam_/, "") + " camera";

function cameraInfo(m) {
  const cam = S.cams[m.camera];
  if (!cam) return;
  cam.info = m;
  cam.canvas.style.setProperty("--ar", `${m.width} / ${m.height}`);
}

function frame(buffer) {
  const bytes = new Uint8Array(buffer);
  if (bytes[0] !== 1) return;
  const n = bytes[1];
  const name = new TextDecoder().decode(bytes.subarray(2, 2 + n));
  const stamp = new DataView(buffer, 2 + n, 8).getFloat64(0, true);
  const cam = S.cams[name];
  if (!cam) return;
  const blob = new Blob([bytes.subarray(10 + n)], { type: "image/jpeg" });
  if (cam.busy) {
    cam.next = { blob, stamp };
    return;
  }
  decode(cam, name, blob, stamp);
}

function decode(cam, name, blob, stamp) {
  cam.busy = true;
  createImageBitmap(blob)
    .then((bitmap) => {
      cam.bitmap?.close?.();
      cam.bitmap = bitmap;
      cam.stamp = stamp;
      const now = performance.now();
      cam.times.push(now);
      while (cam.times.length && now - cam.times[0] > 2000) cam.times.shift();
      drawCamera(name);
    })
    .catch(() => {})
    .finally(() => {
      cam.busy = false;
      if (cam.next) {
        const next = cam.next;
        cam.next = null;
        decode(cam, name, next.blob, next.stamp);
      }
    });
}

function drawCamera(name) {
  const cam = S.cams[name];
  if (!cam?.bitmap) return;
  const { canvas, ctx, bitmap } = cam;
  const w = cam.info?.width || bitmap.width;
  const h = cam.info?.height || bitmap.height;
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
    canvas.style.setProperty("--ar", `${w} / ${h}`);
  }
  ctx.drawImage(bitmap, 0, 0, w, h);
  const scale = w / 640;
  if ($("show-masks").checked) drawMasks(ctx, name, scale);
  const project = projector(cam);
  if (project) {
    if ($("show-targets").checked) {
      for (const t of S.targets.slice(-3)) ring(ctx, project(t.xyz), 14 * scale, css("--blue"), t.name, scale);
      for (const t of S.things.slice(-6)) ring(ctx, project(t.center), 10 * scale, "#ffb400", t.name, scale);
    }
    const tip = tipXyz();
    if (tip && $("show-tip").checked) cross(ctx, project(tip), 12 * scale, "#ff4a3d", scale);
  }
  const fps = cam.times.length > 1 ? ((cam.times.length - 1) * 1000) / (cam.times.at(-1) - cam.times[0]) : 0;
  const lag = Date.now() / 1000 - cam.stamp;
  cam.fig.querySelector("figcaption").textContent =
    `${label(name)} · ${fps.toFixed(0)} fps · ${lag < 10 ? Math.round(lag * 1000) + " ms" : "stale"}`;
}

function drawMasks(ctx, name, scale) {
  const find = [...S.finds].reverse().find((f) => f.masks.some((k) => k.camera === name));
  if (!find) return;
  const age = Date.now() / 1000 - find.t;
  ctx.save();
  ctx.globalAlpha = age < 30 ? 1 : 0.45;
  outlines(ctx, find.masks.filter((k) => k.camera === name), scale);
  ctx.restore();
}

function outlines(ctx, masks, scale) {
  for (const k of masks) {
    const color = maskColor(k.id);
    ctx.beginPath();
    for (const poly of k.outline || []) {
      poly.forEach(([u, v], i) => (i ? ctx.lineTo(u, v) : ctx.moveTo(u, v)));
      ctx.closePath();
    }
    ctx.fillStyle = color + "40";
    ctx.fill("evenodd");
    ctx.lineWidth = 2 * scale;
    ctx.strokeStyle = color;
    ctx.stroke();
    const [u, v] = k.box_px;
    tag(ctx, u, v, `#${k.id} ${k.label} ${k.score.toFixed(2)}`, color, scale);
  }
}

function tag(ctx, u, v, text, color, scale) {
  ctx.font = `${Math.round(13 * scale)}px JetBrains Mono, monospace`;
  const w = ctx.measureText(text).width + 8 * scale;
  const h = 18 * scale;
  const y = Math.max(0, v - h - 2);
  ctx.fillStyle = color;
  ctx.fillRect(u, y, w, h);
  ctx.fillStyle = "#000";
  ctx.fillText(text, u + 4 * scale, y + 13.5 * scale);
}

function ring(ctx, p, r, color, text, scale) {
  if (!p) return;
  ctx.lineWidth = 2.5 * scale;
  ctx.strokeStyle = color;
  ctx.beginPath();
  ctx.arc(p[0], p[1], r, 0, Math.PI * 2);
  ctx.stroke();
  if (text) tag(ctx, p[0] + r, p[1] - r, text, color, scale);
}

function cross(ctx, p, r, color, scale) {
  if (!p) return;
  ctx.lineWidth = 2.5 * scale;
  ctx.strokeStyle = color;
  ctx.beginPath();
  ctx.arc(p[0], p[1], r * 0.55, 0, Math.PI * 2);
  ctx.moveTo(p[0] - r, p[1]); ctx.lineTo(p[0] - r * 0.3, p[1]);
  ctx.moveTo(p[0] + r * 0.3, p[1]); ctx.lineTo(p[0] + r, p[1]);
  ctx.moveTo(p[0], p[1] - r); ctx.lineTo(p[0], p[1] - r * 0.3);
  ctx.moveTo(p[0], p[1] + r * 0.3); ctx.lineTo(p[0], p[1] + r);
  ctx.stroke();
}

/** World point -> pixel in this camera, with its lens distortion; null when behind or far outside. */
function projector(cam) {
  const info = cam.info;
  const pose = cam.pose;
  if (!info || !pose || !info.K?.length) return null;
  const [fx, , cx, , fy, cy] = info.K;
  const D = [...(info.D || []), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const radial = info.model === "plumb_bob" || info.model === "rational_polynomial";
  const R = [pose[0], pose[1], pose[2], pose[4], pose[5], pose[6], pose[8], pose[9], pose[10]];
  const t = [pose[3], pose[7], pose[11]];
  return (xyz) => {
    if (!xyz) return null;
    const d = [xyz[0] - t[0], xyz[1] - t[1], xyz[2] - t[2]];
    const X = R[0] * d[0] + R[3] * d[1] + R[6] * d[2];
    const Y = R[1] * d[0] + R[4] * d[1] + R[7] * d[2];
    const Z = R[2] * d[0] + R[5] * d[1] + R[8] * d[2];
    if (Z < 0.02) return null;
    let x = X / Z, y = Y / Z;
    if (radial) {
      const [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4] = D;
      const r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
      const k = (1 + k1 * r2 + k2 * r4 + k3 * r6) / (1 + k4 * r2 + k5 * r4 + k6 * r6);
      const xd = x * k + 2 * p1 * x * y + p2 * (r2 + 2 * x * x) + s1 * r2 + s2 * r4;
      const yd = y * k + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y + s3 * r2 + s4 * r4;
      x = xd; y = yd;
    }
    const u = fx * x + cx, v = fy * y + cy;
    if (u < -info.width || u > 2 * info.width || v < -info.height || v > 2 * info.height) return null;
    return [u, v];
  };
}

// ---------------------------------------------------------------- joints
const JOINT_SPAN_S = 30;
const series = {}; // short name -> {t[], m[], c[]}
let jointRows = {};

function shortName(n) {
  const base = n.split("/").pop();
  const m = base.match(/joint_?(\d+)$/);
  if (base === "joint7" || base === "joint8") return "Grip";
  return m ? `J${m[1]}` : base;
}
const isGrip = (n) => shortName(n) === "Grip";

function joints(m) {
  S.joints = m;
  S.lastJointAt = performance.now();
  for (const [cam, pose] of Object.entries(m.cameras || {})) if (S.cams[cam]) S.cams[cam].pose = pose;
  m.names.forEach((n, i) => {
    const key = shortName(n);
    const s = (series[key] ||= { t: [], m: [], c: [], cmd: null, effort: 0, name: n });
    s.t.push(m.t);
    s.m.push(m.position[i]);
    s.c.push(s.cmd);
    s.effort = m.effort[i] ?? 0;
    s.vel = m.velocity[i] ?? 0;
    while (s.t.length && m.t - s.t[0] > JOINT_SPAN_S) { s.t.shift(); s.m.shift(); s.c.shift(); }
  });
  if (m.links) arm.update(m.links);
  const tip = tipXyz();
  if (tip) {
    $("tip-xyz").textContent = tip.map((v) => Math.round(v * 1000)).join("  ");
    trail.push(tip);
  }
  trackingError();
}

function command(m) {
  S.command = m;
  m.names.forEach((n, i) => {
    const s = series[shortName(n)];
    if (s) s.cmd = m.position[i];
  });
  if (m.links) ghost.update(m.links);
}

function tipXyz() {
  const tip = S.hello?.arm?.tip;
  const pose = tip && S.joints?.links?.[tip];
  return pose ? [pose[3], pose[7], pose[11]] : null;
}

function trackingError() {
  const tip = S.hello?.arm?.tip;
  const a = S.joints?.links?.[tip];
  const b = S.command?.links?.[tip];
  const el = $("track");
  if (!a || !b || Math.abs(S.joints.t - S.command.t) > 1.0) {
    el.textContent = "–";
    $("track-u").textContent = "no command";
    return;
  }
  const e = Math.hypot(a[3] - b[3], a[7] - b[7], a[11] - b[11]) * 1000;
  el.textContent = e.toFixed(1);
  el.classList.toggle("bad", e > 15);
  $("track-u").textContent = "mm, command to measured";
}

function drawJoints() {
  const box = $("joints");
  const keys = Object.keys(series).sort((a, b) => (a === "Grip") - (b === "Grip") || a.localeCompare(b, undefined, { numeric: true }));
  if (keys.join() !== Object.keys(jointRows).join()) {
    box.innerHTML = keys
      .map((k) => `<div class="joint"><b>${esc(k)}</b><div class="val"></div><canvas></canvas><div class="effort"><i></i><span></span></div></div>`)
      .join("");
    jointRows = {};
    [...box.children].forEach((row, i) => (jointRows[keys[i]] = row));
  }
  const ink = css("--ink"), blue = css("--blue"), red = css("--red");
  for (const k of keys) {
    const s = series[k];
    const row = jointRows[k];
    const grip = isGrip(s.name);
    const unit = grip ? (v) => (v * 1000).toFixed(1) + " mm" : (v) => ((v * 180) / Math.PI).toFixed(1) + "°";
    const last = s.m.at(-1);
    const err = s.cmd == null ? null : grip ? (last - s.cmd) * 1000 : ((last - s.cmd) * 180) / Math.PI;
    const bad = err != null && Math.abs(err) > (grip ? 5 : 2);
    row.querySelector(".val").innerHTML =
      `${unit(last)}<small class="${bad ? "bad" : ""}">${err == null ? "no cmd" : (err >= 0 ? "+" : "") + err.toFixed(grip ? 1 : 2) + (grip ? " mm" : "°")}</small>`;
    // Effort: a bar from the middle, full scale at the larger of 10 Nm (j1-3), 3 Nm (others), and the reading.
    const full = Math.max(/J[123]$/.test(k) ? 10 : 3, Math.abs(s.effort));
    const frac = Math.max(-1, Math.min(1, s.effort / full)) / 2;
    const bar = row.querySelector(".effort i");
    bar.style.left = `${50 + Math.min(0, frac) * 100}%`;
    bar.style.width = `${Math.abs(frac) * 100}%`;
    bar.style.background = Math.abs(s.effort) > full * 0.8 ? red : ink;
    row.querySelector(".effort span").textContent = grip ? "" : `${s.effort.toFixed(1)} Nm`;
    spark(row.querySelector("canvas"), s, ink, blue);
  }
}

function spark(canvas, s, ink, blue) {
  const dpr = devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w) return;
  if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  if (s.t.length < 2) return;
  const t1 = s.t.at(-1), t0 = t1 - JOINT_SPAN_S;
  let lo = Infinity, hi = -Infinity;
  for (const arr of [s.m, s.c]) for (const v of arr) if (v != null) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  const pad = Math.max((hi - lo) * 0.15, isGrip(s.name) ? 0.002 : 0.02);
  lo -= pad; hi += pad;
  const X = (t) => ((t - t0) / JOINT_SPAN_S) * w;
  const Y = (v) => h - ((v - lo) / (hi - lo)) * h;
  const line = (arr, color, dash) => {
    ctx.beginPath();
    let on = false;
    arr.forEach((v, i) => {
      if (v == null) { on = false; return; }
      const x = X(s.t[i]), y = Y(v);
      on ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      on = true;
    });
    ctx.setLineDash(dash);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.stroke();
  };
  line(s.c, blue, [4, 3]);
  line(s.m, ink, []);
  ctx.setLineDash([]);
}

// ---------------------------------------------------------------- 3-D arm
const view = { renderer: null, scene: null, camera: null, controls: null, labels: [] };
const arm = { links: {}, update(poses) { place(this.links, poses); } };
const ghost = { links: {}, update(poses) { place(this.links, poses); } };
const trail = {
  max: 900, n: 0, line: null, pos: null,
  push(p) {
    if (!this.line) return;
    const a = this.pos;
    if (this.n) {
      const i = (this.n - 1) * 3;
      if (Math.hypot(a[i] - p[0], a[i + 1] - p[1], a[i + 2] - p[2]) < 0.002) return;
    }
    if (this.n === this.max) { a.copyWithin(0, 3); this.n--; }
    a.set(p, this.n * 3);
    this.n++;
    this.line.geometry.setDrawRange(0, this.n);
    this.line.geometry.attributes.position.needsUpdate = true;
  },
};

function place(links, poses) {
  for (const [name, obj] of Object.entries(links)) {
    const p = poses[name];
    if (!p) continue;
    obj.matrix.set(...p);
    obj.matrixWorldNeedsUpdate = true;
  }
}

function initView() {
  if (view.renderer) return;
  THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
  const host = $("three");
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  host.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 20);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  Object.assign(view, { renderer, scene, camera, controls });
  resetView();
  scene.add(new THREE.HemisphereLight(0xffffff, 0x6b7680, 2.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(-1, -2, 3);
  scene.add(sun);
  // The table (z = 0) and a 10 cm grid.
  const table = new THREE.Mesh(
    new THREE.PlaneGeometry(1.6, 1.4),
    new THREE.MeshStandardMaterial({ color: 0xb9c1c8, roughness: 0.95, transparent: true, opacity: 0.55 }),
  );
  table.position.set(0.35, 0, -0.0005);
  scene.add(table);
  const grid = new THREE.GridHelper(1.6, 16, 0x7d8790, 0x9aa3ab);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(0.35, 0, 0);
  scene.add(grid);
  scene.add(new THREE.AxesHelper(0.1));
  // The grasp point's trail.
  const geo = new THREE.BufferGeometry();
  trail.pos = new Float32Array(trail.max * 3);
  geo.setAttribute("position", new THREE.BufferAttribute(trail.pos, 3));
  geo.setDrawRange(0, 0);
  trail.line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xff4a3d }));
  trail.line.frustumCulled = false;
  scene.add(trail.line);
  view.markers = new THREE.Group();
  scene.add(view.markers);
  view.frustums = new THREE.Group();
  scene.add(view.frustums);
  new ResizeObserver(() => resize()).observe(host);
  resize();
  renderer.setAnimationLoop(render);
}

function resetView() {
  view.camera.position.set(0.95, -0.85, 0.7);
  view.controls.target.set(0.25, 0, 0.12);
  view.controls.update();
}

function resize() {
  const host = $("three");
  const w = host.clientWidth, h = host.clientHeight;
  if (!w || !h) return;
  view.renderer.setSize(w, h, false);
  view.renderer.domElement.style.width = w + "px";
  view.renderer.domElement.style.height = h + "px";
  view.camera.aspect = w / h;
  view.camera.updateProjectionMatrix();
}

let lastFrustums = 0;
function render() {
  if (document.hidden) return;
  view.controls.update();
  ghost.group && (ghost.group.visible = $("show-ghost").checked && !!S.command);
  trail.line.visible = $("show-trail").checked;
  view.frustums.visible = $("show-frustums").checked;
  if (performance.now() - lastFrustums > 500) {
    lastFrustums = performance.now();
    drawFrustums();
  }
  view.renderer.render(view.scene, view.camera);
  placeLabels();
}

async function loadArm(desc) {
  initView();
  const loader = new GLTFLoader();
  const metal = new THREE.MeshStandardMaterial({ color: 0xc8ced4, metalness: 0.35, roughness: 0.45 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x2b3036, metalness: 0.2, roughness: 0.6 });
  const shade = new THREE.MeshBasicMaterial({ color: 0x5c9bff, transparent: true, opacity: 0.22, depthWrite: false });
  for (const group of [arm.group, ghost.group]) if (group) view.scene.remove(group);
  arm.group = new THREE.Group();
  ghost.group = new THREE.Group();
  arm.links = {};
  ghost.links = {};
  view.scene.add(arm.group, ghost.group);
  await Promise.all(
    desc.links.map(async (link) => {
      const gltf = await loader.loadAsync(`/model/${encodeURIComponent(link)}.glb`);
      const solid = gltf.scene;
      const material = /finger|hand/.test(link) ? dark : metal;
      solid.traverse((o) => { if (o.isMesh) o.material = material; });
      const copy = solid.clone(true);
      copy.traverse((o) => { if (o.isMesh) o.material = shade; });
      for (const [target, obj] of [[arm, solid], [ghost, copy]]) {
        obj.matrixAutoUpdate = false;
        target.group.add(obj);
        target.links[link] = obj;
      }
    }),
  ).catch((err) => ($("three-note").textContent = `Arm model failed: ${err}`));
  // The grasp point.
  const tip = new THREE.Group();
  tip.matrixAutoUpdate = false;
  tip.add(new THREE.AxesHelper(0.05));
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.006), new THREE.MeshBasicMaterial({ color: 0xff4a3d }));
  tip.add(dot);
  arm.group.add(tip);
  arm.links[desc.tip] = tip;
  $("three-note").remove();
  if (S.joints?.links) arm.update(S.joints.links);
}

function drawFrustums() {
  const g = view.frustums;
  g.clear();
  for (const [name, cam] of Object.entries(S.cams)) {
    const info = cam.info, pose = cam.pose;
    if (!info || !pose) continue;
    const [fx, , cx, , fy, cy] = info.K;
    const d = name.includes("head") ? 0.14 : 0.08;
    const m = new THREE.Matrix4().set(...pose);
    const corner = (u, v) => new THREE.Vector3(((u - cx) / fx) * d, ((v - cy) / fy) * d, d).applyMatrix4(m);
    const o = new THREE.Vector3().setFromMatrixPosition(m);
    const c = [corner(0, 0), corner(info.width, 0), corner(info.width, info.height), corner(0, info.height)];
    const pts = [];
    for (let i = 0; i < 4; i++) pts.push(o, c[i], c[i], c[(i + 1) % 4]);
    const color = name.includes("head") ? 0x0a5cff : 0xffb400;
    g.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color })));
  }
}

function drawMarkers() {
  if (!view.markers) return;
  view.markers.clear();
  view.labels = [];
  $("labels").innerHTML = "";
  for (const t of S.targets.slice(-3)) {
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.008), new THREE.MeshBasicMaterial({ color: 0x0a5cff }));
    s.position.set(...t.xyz);
    view.markers.add(s);
    addLabel(t.name, t.xyz);
  }
  for (const thing of S.things.slice(-6)) {
    const [l, w, h] = thing.size;
    const box = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(l, w, h)),
      new THREE.LineBasicMaterial({ color: 0xffb400 }),
    );
    box.position.set(...thing.center);
    box.rotation.z = (thing.yaw_deg * Math.PI) / 180;
    view.markers.add(box);
    addLabel(thing.name, [thing.center[0], thing.center[1], thing.center[2] + h / 2]);
  }
}

function addLabel(text, xyz) {
  const el = document.createElement("span");
  el.textContent = text;
  $("labels").append(el);
  view.labels.push({ el, at: new THREE.Vector3(...xyz) });
}

function placeLabels() {
  const host = $("three");
  const w = host.clientWidth, h = host.clientHeight;
  for (const { el, at } of view.labels) {
    const p = at.clone().project(view.camera);
    el.style.display = p.z > 1 ? "none" : "";
    el.style.left = `${((p.x + 1) / 2) * w}px`;
    el.style.top = `${((1 - p.y) / 2) * h}px`;
  }
}

// ---------------------------------------------------------------- robot API events
const callRows = []; // pending rows by name, for matching results
const MAX_CALLS = 400;

function episode(m) {
  S.episode = m;
  chip("chip-episode", "live", "Episode", m.name);
  $("calls").innerHTML = "";
  callRows.length = 0;
  S.finds = [];
  S.targets = [];
  S.things = [];
  S.moves = [];
  drawFinds();
  drawMarkers();
  drawMoves();
}

function robotEvent(e) {
  if (typeof e.step === "number") {
    S.step = e.step;
    $("chip-step").querySelector("em").textContent = e.step;
  }
  switch (e.event) {
    case "robot_call": return call(e);
    case "robot_result": return result(e);
    case "robot_error": return failure(e);
    case "segmentation": return segmentation(e);
    case "scene": case "scene_error": return sceneRow(e);
  }
}

function argText(e) {
  const a = e.arguments || Object.fromEntries((e.args || []).map((v, i) => [i, v]));
  return Object.entries(a)
    .filter(([, v]) => v !== null && v !== false && v !== "auto")
    .map(([k, v]) => `${/^\d+$/.test(k) ? "" : k + "="}${short(v)}`)
    .join(", ");
}
const short = (v) => {
  const s = JSON.stringify(v, (k, x) => (typeof x === "number" ? Math.round(x * 1000) / 1000 : x));
  return s && s.length > 80 ? s.slice(0, 77) + "…" : s;
};

function call(e) {
  // Robot calls run one at a time: an earlier one still open logged no result (a harness
  // from before failures were logged).
  for (const r of callRows.splice(0)) {
    r.li.classList.remove("pending");
    r.li.classList.add("bad");
    r.li.querySelector(".r").textContent = "no result logged (failed?)";
  }
  const li = document.createElement("li");
  li.className = "pending";
  li.innerHTML = `<div class="h"><time>${clock(e.t)}</time><span class="n">${esc(e.name)}(${esc(argText(e))})</span></div><div class="r"></div><pre></pre>`;
  li.querySelector("pre").textContent = JSON.stringify(e.arguments ?? e.args, null, 1);
  li.onclick = () => li.classList.toggle("open");
  li.dataset.t = e.t;
  addRow(li);
  callRows.push({ name: e.name, li, t: e.t });
  if (e.name === "goto" || e.name === "check") {
    const xyz = e.arguments?.xyz ?? e.args?.[1];
    if (Array.isArray(xyz) && xyz.length === 3 && xyz.every((v) => typeof v === "number")) {
      S.targets.push({ xyz, t: e.t, name: e.name });
      drawMarkers();
    }
  }
}

function addRow(li) {
  const list = $("calls");
  list.prepend(li);
  while (list.children.length > MAX_CALLS) list.lastChild.remove();
  $("call-count").textContent = `${list.children.length} shown`;
}

function pendingRow(name) {
  const i = callRows.findLastIndex((r) => r.name === name);
  if (i < 0) return null;
  return callRows.splice(i, 1)[0];
}

/** ``key=value`` pairs of a result's repr: numbers, booleans, None, 'strings' and [lists]. */
function reprFields(r) {
  const out = {};
  for (const m of r.matchAll(/(\w+)=('([^']*)'|True|False|None|\[[^\]]*\]|-?[\d.]+(?:e-?\d+)?)/g)) {
    const raw = m[2];
    out[m[1]] =
      raw === "True" ? true : raw === "False" ? false : raw === "None" ? null
      : raw.startsWith("'") ? m[3] : raw.startsWith("[") ? safeJson(raw) : +raw;
  }
  return out;
}

/** The structured result; from its repr for events logged before results were. */
function valueOf(e) {
  if (e.value !== undefined && e.value !== null) return e.value;
  const r = e.result || "";
  if (r === "[]") return [];
  for (const kind of ["Mask", "Thing"])
    if (r.startsWith(`[${kind}(`)) return r.split(`${kind}(`).slice(1).map(reprFields);
  if (r.startsWith("State(")) {
    const f = reprFields(r);
    return { step: f.step, arms: { arm: f } };
  }
  return /^\w+\(/.test(r) ? reprFields(r) : null;
}

function result(e) {
  const row = pendingRow(e.name);
  const kind = (e.result || "").match(/^(\w+)\(/)?.[1] || "";
  const v = valueOf(e);
  let text = e.result || "";
  let bad = false;
  if (kind === "Move" && v) {
    text = `${v.ok ? "ok" : "failed"} · ${fmt(v.error_mm)} mm · ${fmt(v.error_deg)}° · ${v.steps} steps · ${v.stop}${v.blocked ? " · blocked" : ""}`;
    bad = !v.ok || v.blocked;
    S.moves.push({ ...v, t: e.t });
    drawMoves();
  } else if (kind === "State" && v) {
    const a = Object.entries(v.arms || {})[0];
    if (a) {
      const s = a[1];
      text = `tip ${s.tip.map((x) => fmt(x, 3)).join(", ")} · yaw ${fmt(s.yaw_deg)}° · pitch ${fmt(s.pitch_deg)}° · jaw ${fmt(s.gripper, 2)}`;
      $("arm-state").textContent = `robot.state at step ${v.step}: ${text}${s.holding ? " · holding" : ""}`;
    }
  } else if (kind === "DryRunResult" && v) {
    text = v.reachable ? `reachable · ${v.path} · ${v.steps} steps` : `unreachable${v.reason ? ": " + v.reason : ""}`;
    bad = !v.reachable;
  } else if (Array.isArray(v) && v.length && v[0]?.center && v[0]?.size) {
    text = v.map((k) => `${k.label}: centre ${k.center.map((x) => fmt(x, 3)).join(", ")} · ${k.size.map((x) => fmt(x * 100, 1)).join(" × ")} cm`).join("; ");
    for (const k of v) addThing(k, e.t);
    drawMarkers();
  } else if (Array.isArray(v) && v.length && v[0]?.label !== undefined) {
    text = `${v.length} mask${v.length > 1 ? "s" : ""}: ` + v.map((k) => `#${k.id} ${k.label} ${k.score}`).join(", ");
  } else if (Array.isArray(v) && v.length === 0) {
    text = "nothing found";
  } else if (kind === "Thing" && v) {
    text = `centre ${v.center.map((x) => fmt(x, 3)).join(", ")} · size ${v.size.map((x) => fmt(x * 100, 1)).join(" × ")} cm · yaw ${fmt(v.yaw_deg)}°`;
    addThing(v, e.t);
    drawMarkers();
  }
  if (!row) return addRow(plainRow(e, `${e.name} → ${text}`, bad));
  row.li.classList.remove("pending");
  row.li.classList.toggle("bad", bad);
  const took = e.t - row.t;
  row.li.querySelector(".r").textContent = `${text}${took >= 0.05 ? ` · ${took.toFixed(1)} s` : ""}`;
  row.li.querySelector("pre").textContent += `\n→ ${e.result}`;
}

/** A measured object for the 3-D view and overlays; a newer one replaces one of its label. */
function addThing(k, t) {
  const name = k.label || `thing ${S.things.length + 1}`;
  S.things = S.things.filter((x) => x.name !== name);
  S.things.push({ ...k, name, t });
}

function failure(e) {
  const row = pendingRow(e.name);
  if (!row) return addRow(plainRow(e, `${e.name} ✗ ${e.error}`, true));
  row.li.classList.remove("pending");
  row.li.classList.add("bad");
  row.li.querySelector(".r").textContent = e.error;
}

function plainRow(e, text, bad) {
  const li = document.createElement("li");
  li.className = bad ? "bad" : "";
  li.innerHTML = `<div class="h"><time>${clock(e.t)}</time><span class="r"></span></div>`;
  li.querySelector(".r").textContent = text;
  return li;
}

function sceneRow(e) {
  const li = plainRow(e, `scene.${e.call} → ${e.error || e.result}`, e.event === "scene_error");
  li.classList.add("scene");
  addRow(li);
}

function drawMoves() {
  const last = S.moves.at(-1);
  const v = $("move");
  if (!last) {
    v.textContent = "–";
    $("move-u").textContent = "no move yet";
    $("move-bars").innerHTML = "";
    return;
  }
  v.textContent = `${fmt(last.error_mm)} mm`;
  v.classList.toggle("bad", !last.ok || last.blocked);
  $("move-u").textContent = `${fmt(last.error_deg)}° · ${last.steps} steps · ${last.stop}`;
  const recent = S.moves.slice(-40);
  const top = Math.max(10, ...recent.map((m) => m.error_mm || 0));
  $("move-bars").innerHTML = recent
    .map((m) => `<i class="${!m.ok || m.blocked ? "bad" : ""}" style="height:${(100 * (m.error_mm || 0)) / top}%" title="${fmt(m.error_mm)} mm at ${clock(m.t)}"></i>`)
    .join("");
}

// ---------------------------------------------------------------- segmentation
function segmentation(e) {
  S.finds.push(e);
  if (S.finds.length > 12) S.finds.shift();
  S.findShown = null;
  drawFinds();
}

function drawFinds() {
  const tabs = $("finds");
  tabs.innerHTML = S.finds
    .map((f, i) => `<button data-i="${i}" aria-pressed="${(S.findShown ?? S.finds.length - 1) === i}">${esc(f.text)} · ${f.masks.length}</button>`)
    .join("");
  tabs.querySelectorAll("button").forEach((b) => (b.onclick = () => { S.findShown = +b.dataset.i; drawFinds(); }));
  const f = S.finds[S.findShown ?? S.finds.length - 1];
  const box = $("seg");
  if (!f) {
    box.innerHTML = '<p class="empty">No robot.find yet</p>';
    return;
  }
  const pics = Object.entries(f.pictures || {});
  box.innerHTML =
    `<div class="pics">${pics.map(([cam]) => `<canvas data-cam="${esc(cam)}" width="640" height="360"></canvas>`).join("")}</div>` +
    `<ul>${f.masks.length ? f.masks.map((k) => `<li><i style="background:${maskColor(k.id)}"></i>#${k.id} ${esc(k.label)} <span>${esc(label(k.camera))} · score ${k.score} · ${k.area_px} px</span></li>`).join("") : `<li><span>“${esc(f.text)}”: nothing found at ${clock(f.t)}</span></li>`}</ul>`;
  for (const [cam, path] of pics) {
    const canvas = box.querySelector(`canvas[data-cam="${CSS.escape(cam)}"]`);
    const img = new Image();
    img.onload = () => {
      canvas.width = img.naturalWidth;
      canvas.height = img.naturalHeight;
      const ctx = canvas.getContext("2d");
      ctx.drawImage(img, 0, 0);
      outlines(ctx, f.masks.filter((k) => k.camera === cam), img.naturalWidth / 640);
    };
    img.src = `/episodes/${encodeURIComponent(S.episode?.name || "")}/${path}`;
  }
}

// ---------------------------------------------------------------- agent
function agentStatus(m) {
  S.agentStatus = m;
  updateAgentChip();
}

function agentRows(rows) {
  S.rows = rows;
  for (const r of rows) {
    const c = S.conv.get(String(r.id));
    if (c) c.row = r;
  }
  autoSelect();
  drawTabs();
  updateAgentChip();
}

function conv(id) {
  id = String(id);
  if (!S.conv.has(id)) S.conv.set(id, { items: [], live: null, row: S.rows.find((r) => String(r.id) === id) });
  return S.conv.get(id);
}

function agentItems(m) {
  const c = conv(m.conversation);
  if (m.history) c.items = [];
  c.items.push(...m.items);
  autoSelect();
  drawTabs();
  if (S.selected === String(m.conversation)) {
    if (m.history) drawFeed();
    else appendItems(m.items);
  }
}

function agentLive(m) {
  const c = conv(m.conversation);
  c.live = m.live;
  if (S.selected === String(m.conversation)) drawLive();
  updateAgentChip();
}

function agentClosed(m) {
  const id = String(m.conversation);
  S.conv.delete(id);
  if (S.selected === id) S.selected = null;
  autoSelect();
  drawTabs();
}

function agentError(m) {
  console.warn("agent watcher", m);
}

function autoSelect() {
  if (S.pinned && S.conv.has(S.selected)) return;
  const running = S.rows.filter((r) => r.running && S.conv.has(String(r.id)));
  const pool = running.length ? running : S.rows.filter((r) => S.conv.has(String(r.id)));
  const best = pool.sort((a, b) => b.updatedAt - a.updatedAt)[0];
  const id = best ? String(best.id) : [...S.conv.keys()].at(-1) ?? null;
  if (id !== S.selected) {
    S.selected = id;
    drawFeed();
  }
}

function drawTabs() {
  const tabs = $("convs");
  const ids = [...S.conv.keys()];
  tabs.innerHTML =
    ids
      .map((id) => {
        const r = S.conv.get(id).row;
        const title = (r?.title || "").replace(/^#\s*/, "").slice(0, 24);
        return `<button data-id="${esc(id)}" aria-pressed="${id === S.selected}" title="${esc(r?.title || "")}">${r?.running ? '<span class="dot"></span>' : ""}#${esc(id)} ${esc(title)}</button>`;
      })
      .join("") + (S.pinned ? '<button data-id="" title="Follow the running conversation">Follow</button>' : "");
  tabs.querySelectorAll("button").forEach(
    (b) =>
      (b.onclick = () => {
        if (!b.dataset.id) {
          S.pinned = false;
          autoSelect();
        } else {
          S.pinned = true;
          S.selected = b.dataset.id;
          drawFeed();
        }
        drawTabs();
      }),
  );
}

function updateAgentChip() {
  const st = S.agentStatus;
  if (st && st.status !== "connected") return chip("chip-agent", st.status === "waiting" ? "" : "bad", "Agent", st.status === "waiting" ? "no gateway" : st.status);
  const c = S.selected && S.conv.get(S.selected);
  const run = c?.row?.running;
  const live = c?.live;
  const tool = live?.tools?.find((t) => t.status === "running");
  if (tool) return chip("chip-agent", "busy", "Agent", `running ${tool.name}`);
  if (live?.generation) {
    const block = live.generation.message?.content?.at(-1)?.type;
    const doing = { text: "writing", toolCall: "calling a tool" }[block] || "thinking";
    return chip("chip-agent", "busy", "Agent", doing);
  }
  if (run) return chip("chip-agent", "busy", "Agent", run.kind === "tool" ? `running ${run.name || "tool"}` : run.kind);
  chip("chip-agent", "live", "Agent", c ? "idle" : "connected");
}

// Feed rendering.
const feed = $("feed");
let stick = true;
feed.addEventListener("scroll", () => {
  stick = feed.scrollHeight - feed.scrollTop - feed.clientHeight < 80;
  $("jump").hidden = stick;
});
$("jump").onclick = () => {
  feed.scrollTop = feed.scrollHeight;
};
function keepBottom(fn) {
  const was = stick;
  fn();
  if (was) feed.scrollTop = feed.scrollHeight;
}

function drawFeed() {
  keepBottom(() => {
    feed.innerHTML = "";
    const c = S.selected && S.conv.get(S.selected);
    if (!c) {
      feed.innerHTML = '<p class="empty">Waiting for the agent\'s conversation…</p>';
      return;
    }
    // In the feed one by one: a tool result finds its call there.
    for (const item of c.items) {
      const el = itemNode(item);
      if (el) feed.append(el);
    }
    drawLive();
  });
  stick = true;
  feed.scrollTop = feed.scrollHeight;
}

function appendItems(items) {
  keepBottom(() => {
    const live = feed.querySelector(".live");
    for (const item of items) {
      const el = itemNode(item);
      if (el) feed.insertBefore(el, live);
    }
    feed.querySelector(".empty")?.remove();
  });
}

function drawLive() {
  keepBottom(() => {
    feed.querySelector(".live")?.remove();
    const c = S.selected && S.conv.get(S.selected);
    const live = c?.live;
    if (!live || (!live.generation && !live.tools?.length && !live.run)) return;
    const box = document.createElement("div");
    box.className = "live";
    const msg = live.generation?.message;
    if (msg) box.append(assistantNode(msg, true));
    else if (live.generation || (live.run && !live.tools?.some((t) => t.status !== "done"))) {
      const wait = document.createElement("div");
      wait.className = "msg live-gen";
      wait.innerHTML = `<div class="meta"><b>Assistant</b><span class="dots">${live.generation?.retry ? "retrying: " + esc(live.generation.retry.error) : "thinking"}</span></div>`;
      box.append(wait);
    }
    for (const slot of live.tools || []) {
      if (slot.status === "done") continue;
      const el = document.createElement("div");
      el.className = "msg running";
      el.innerHTML = `<div class="meta"><b>${esc(slot.name)}</b><span class="dots">${esc(slot.status)}</span></div><pre class="text"></pre>`;
      el.querySelector("pre").textContent = (slot.output || "").slice(-4000);
      box.append(el);
    }
    feed.append(box);
  });
  updateAgentChip();
}

function itemNode(item) {
  switch (item.kind) {
    case "input": return inputNode(item.input?.text ?? "", item.input?.source?.kind ?? "input");
    case "user": return inputNode(textOf(item.message?.content), "user");
    case "assistant": return assistantNode(item.message, false);
    case "tool_result": return resultNode(item.result);
    case "compaction": case "summary": return noteNode(`Context ${item.kind}`, item.summary || item.text || "");
    case "reset": return noteNode("Reset", "");
  }
  return null;
}

const textOf = (content) =>
  typeof content === "string" ? content : (content || []).map((c) => (c.type === "text" ? c.text : c.type === "image" ? "[image]" : "")).join("\n");

function inputNode(text, source) {
  const el = document.createElement("div");
  el.className = "msg input";
  const long = text.length > 500;
  el.innerHTML = `<div class="meta"><b>${source === "user" ? "Task" : esc(source)}</b></div>`;
  if (long) {
    const d = document.createElement("details");
    d.innerHTML = `<summary></summary><div class="text"></div>`;
    d.querySelector("summary").textContent = text.split("\n").find((l) => l.trim())?.slice(0, 120) + ` (${text.length} characters)`;
    d.querySelector(".text").innerHTML = md(text);
    el.append(d);
  } else {
    const t = document.createElement("div");
    t.className = "text";
    t.innerHTML = md(text);
    el.append(t);
  }
  return el;
}

function assistantNode(msg, live) {
  const el = document.createElement("div");
  el.className = `msg${live ? " live-gen" : ""}${msg.stopReason === "error" ? " error" : ""}`;
  const u = msg.usage;
  const meta = [
    `<b>Assistant</b>`,
    msg.timestamp ? `<span>${clock(msg.timestamp / 1000)}</span>` : "",
    msg.model ? `<span>${esc(msg.model)}</span>` : "",
    u && !live ? `<span>${u.input} in · ${u.output} out${u.reasoning ? ` · ${u.reasoning} thinking` : ""}</span>` : "",
    live ? `<span class="dots">streaming</span>` : "",
  ].join("");
  el.innerHTML = `<div class="meta">${meta}</div>`;
  for (const c of msg.content || []) {
    if (c.type === "thinking") {
      if (!c.thinking && c.redacted) continue;
      const t = document.createElement("div");
      t.className = "think";
      t.innerHTML = c.redacted ? "<i>(redacted thinking)</i>" : md(c.thinking);
      el.append(t);
    } else if (c.type === "text" && c.text) {
      const t = document.createElement("div");
      t.className = "text";
      t.innerHTML = md(c.text);
      el.append(t);
    } else if (c.type === "toolCall") {
      el.append(callNode(c));
    }
  }
  if (msg.errorMessage) {
    const t = document.createElement("div");
    t.className = "text";
    t.style.color = "var(--red)";
    t.textContent = msg.errorMessage;
    el.append(t);
  }
  return el;
}

function callNode(c) {
  const el = document.createElement("div");
  el.className = "call";
  el.dataset.call = c.id;
  const args = typeof c.arguments === "string" ? safeJson(c.arguments) ?? c.arguments : c.arguments;
  el.innerHTML = `<header><b>${esc(c.name)}</b></header><pre></pre>`;
  el.querySelector("pre").textContent =
    args && typeof args === "object" && typeof args.code === "string" ? args.code : JSON.stringify(args, null, 2);
  return el;
}

function resultNode(r) {
  const el = document.createElement("div");
  el.className = `result${r.isError ? " error" : ""}`;
  let text = textOf(r.content);
  let status = null;
  const parsed = safeJson(text);
  if (parsed && typeof parsed === "object" && "output" in parsed) {
    text = String(parsed.output ?? "");
    status = parsed.status;
    if (parsed.error) text += (text ? "\n" : "") + String(parsed.error);
  }
  const bits = [
    `<b>${esc(r.toolName)}</b>`,
    r.durationMs ? `<span>${(r.durationMs / 1000).toFixed(1)} s</span>` : "",
    status ? Object.entries(status).filter(([, v]) => v != null).map(([k, v]) => `<span>${esc(k)} ${esc(short(v))}</span>`).join("") : "",
    r.isError ? `<span style="color:var(--red)">error</span>` : "",
  ].join("");
  el.innerHTML = `<div class="meta">${bits}</div><pre></pre>`;
  el.querySelector("pre").textContent = text || "(no output)";
  // Put the result under its call when the call is on screen.
  const call = feed.querySelector(`.call[data-call="${CSS.escape(r.toolCallId)}"]`);
  if (call) {
    call.append(el);
    return null;
  }
  const wrap = document.createElement("div");
  wrap.className = "msg";
  wrap.append(el);
  return wrap;
}

function noteNode(title, text) {
  const el = document.createElement("div");
  el.className = "msg";
  el.innerHTML = `<div class="meta"><b>${esc(title)}</b></div><div class="text"></div>`;
  el.querySelector(".text").textContent = text;
  return el;
}

function safeJson(s) {
  try {
    return JSON.parse(s);
  } catch {
    return null;
  }
}

/** A little Markdown: code blocks, inline code, bold, headings; everything escaped first. */
function md(src) {
  const parts = String(src ?? "").split(/```/);
  return parts
    .map((p, i) => {
      if (i % 2) return `<pre><code>${esc(p.replace(/^\w*\n/, ""))}</code></pre>`;
      return esc(p)
        .replace(/`([^`\n]+)`/g, "<code>$1</code>")
        .replace(/\*\*([^*\n]+)\*\*/g, "<b>$1</b>")
        .replace(/^#{1,4} (.+)$/gm, "<b>$1</b>");
    })
    .join("");
}

// ---------------------------------------------------------------- loops and controls
$("show-thinking").onchange = (e) => document.body.classList.toggle("no-think", !e.target.checked);
$("reset-view").onclick = () => view.controls && resetView();
for (const id of ["show-masks", "show-tip", "show-targets"])
  $(id).onchange = () => Object.keys(S.cams).forEach(drawCamera);

setInterval(() => {
  drawJoints();
  const age = (performance.now() - S.lastJointAt) / 1000;
  if (!S.joints) chip("chip-arm", "", "Arm", "no data");
  else if (age > 1.5) chip("chip-arm", "bad", "Arm", `no reading for ${age.toFixed(0)} s`);
  else chip("chip-arm", "live", "Arm", "live");
}, 150);

connect();
