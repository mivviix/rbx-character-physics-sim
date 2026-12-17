import * as THREE from 'three';

const $ = id => document.getElementById(id);
const INT_KEYS = new Set(['contact_iterations', 'max_substeps', 'physics_hz']);
const PALETTE = ['#4fc3f7', '#ffb74d', '#ba68c8', '#81c784', '#f06292', '#fff176', '#4db6ac', '#e57373'];
const BG = new THREE.Color('#14161a');

const S = {
  mode: 'play', fps: 60, scene: null, sceneName: '', info: null, overrides: {},
  paused: false, acc: 0, stepReq: false, busy: false,
  keys: new Set(), jump: false, shiftLock: false, rightDrag: false,
  viewYaw: 0, simYaw: 0, pitch: 0.35, dist: 18,
  rec: [], recorded: null, customTimeline: null, customName: '',
  record: null, debug: null, events: [], trail: [],
  body: 'rig', replay: null, // {runs, T, playing, dur}
};

// ---------------------------------------------------------------- api
async function api(path, body) {
  const opt = body === undefined ? {} : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) };
  const r = await fetch(path, opt);
  let j;
  try { j = await r.json(); } catch (e) { throw new Error(`bad response (${r.status})`); }
  if (!r.ok || (j && j.error)) throw new Error(j && j.error ? j.error : `HTTP ${r.status}`);
  return j;
}
function showErr(e) { $('err').textContent = e ? String(e.message || e) : ''; }
async function guard(fn) { try { const v = await fn(); showErr(null); return v; } catch (e) { showErr(e); return undefined; } }

// ---------------------------------------------------------------- three setup
const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
const scene3 = new THREE.Scene();
scene3.background = BG.clone();
const camera = new THREE.PerspectiveCamera(60, 1, 0.1, 4000);
scene3.add(new THREE.HemisphereLight(0xdfe8ff, 0x303540, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(40, 80, 25);
scene3.add(sun);
const grid = new THREE.GridHelper(1000, 250, 0x4a5262, 0x2b303a);
grid.position.y = 0.03;
scene3.add(grid);

const worldGroup = new THREE.Group();
scene3.add(worldGroup);
const charGroup = new THREE.Group();
scene3.add(charGroup);
const rayGroup = new THREE.Group();
scene3.add(rayGroup);

const MAX_SEG = 80;
const raySegs = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false }));
raySegs.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_SEG * 6), 3));
raySegs.geometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_SEG * 6), 3));
raySegs.frustumCulled = false;
raySegs.renderOrder = 10;
rayGroup.add(raySegs);
const originPts = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xffee00, size: 9, sizeAttenuation: false, depthTest: false }));
originPts.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_SEG * 3), 3));
originPts.frustumCulled = false;
originPts.renderOrder = 11;
rayGroup.add(originPts);

const TRAIL_N = 150;
const trailLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ vertexColors: true }));
trailLine.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_N * 3), 3));
trailLine.geometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(TRAIL_N * 3), 3));
trailLine.frustumCulled = false;
scene3.add(trailLine);

let colliderGroup = new THREE.Group();
let rig = null;   // {group, limbs:{armL,armR,legL,legR}, phase}
const ghostGroup = new THREE.Group();
scene3.add(ghostGroup);
let ghostMarks = [];

function hueColor(name) {
  let h = 0;
  for (const ch of name) h = (h * 31 + ch.charCodeAt(0)) >>> 0;
  return new THREE.Color().setHSL((h % 360) / 360, 0.35, 0.5);
}

function buildWorld(info) {
  for (const o of [...worldGroup.children]) {
    worldGroup.remove(o);
    o.traverse(n => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); });
  }
  for (const p of info.parts) {
    const [sx, sy, sz] = p.size;
    const truss = p.class === 'TrussPart';
    const big = sx > 100 && sy <= 2;
    const mat = new THREE.MeshStandardMaterial({
      color: truss ? 0xe08a2e : big ? 0x3a404b : hueColor(p.name), roughness: 0.9,
      transparent: !p.can_collide || truss, opacity: !p.can_collide ? 0.22 : truss ? 0.55 : 1,
      depthWrite: p.can_collide && !truss,
    });
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat);
    mesh.matrixAutoUpdate = false;
    mesh.matrix.makeBasis(new THREE.Vector3(...p.axes[0]), new THREE.Vector3(...p.axes[1]), new THREE.Vector3(...p.axes[2]));
    mesh.matrix.setPosition(...p.position);
    const ec = truss ? 0xffc27a : p.can_collide ? 0x9aa4b5 : 0x7a8496;
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry), new THREE.LineBasicMaterial({ color: ec })));
    if (truss) {
      const pts = [], step = Math.max(1, sy / 200), h = 0.505;
      for (let y = -sy / 2 + 0.5; y < sy / 2; y += step) {
        const a = [-sx * h, y, -sz * h], b = [sx * h, y, -sz * h], c = [sx * h, y, sz * h], d = [-sx * h, y, sz * h];
        pts.push(...a, ...b, ...b, ...c, ...c, ...d, ...d, ...a);
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
      mesh.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xffd9a8 })));
    }
    worldGroup.add(mesh);
  }
  // character: collision boxes (local frame; group rotation.y = yaw) + facing arrow
  for (const o of [...charGroup.children]) {
    charGroup.remove(o);
    o.traverse(n => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); });
  }
  colliderGroup = new THREE.Group();
  charGroup.add(colliderGroup);
  for (const b of info.char_boxes) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(...b.size),
      new THREE.MeshStandardMaterial({ color: 0x40c4ff, transparent: true, opacity: 0.28, depthWrite: false }));
    m.position.set(...b.offset);
    m.add(new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry), new THREE.LineBasicMaterial({ color: 0x9be3ff })));
    colliderGroup.add(m);
  }
  const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, -0.6), 2.6, 0xffffff, 0.8, 0.6);
  arrow.line.material.depthTest = false; arrow.cone.material.depthTest = false;
  arrow.renderOrder = 12;
  colliderGroup.add(arrow);
  rig = null;
  rebuildRig();
}


// ---------------------------------------------------------------- R6 / R15 visual rig (visual only; forward is -Z)
const SKIN = 0xF8D95B, TORSO_C = 0x0D69AC, LEG_C = 0xA4BD47;
function rigBox(parent, size, pos, color) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(...size), new THREE.MeshStandardMaterial({ color }));
  m.position.set(...pos);
  m.add(new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry), new THREE.LineBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35 })));
  parent.add(m);
  return m;
}
function addFace(head, depth) {
  for (const x of [-0.18, 0.18]) {
    const e = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.16, 0.02), new THREE.MeshBasicMaterial({ color: 0x111111 }));
    e.position.set(x, 0.08, -depth / 2 - 0.01);
    head.add(e);
  }
  const mouth = new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.05, 0.02), new THREE.MeshBasicMaterial({ color: 0x111111 }));
  mouth.position.set(0, -0.17, -depth / 2 - 0.01);
  head.add(mouth);
}
// limb hanging from a pivot at its top joint; segs = [[height, colour], ...] stacked downward, width 1 x depth 1
function makeLimb(root, pivot, segs) {
  const g = new THREE.Group();
  g.position.set(...pivot);
  let y = 0;
  for (const [h, c] of segs) { rigBox(g, [1, h, 1], [0, y - h / 2, 0], c); y -= h; }
  root.add(g);
  return g;
}
function buildRig(kind) {
  const g = new THREE.Group();
  const limbs = {};
  if (kind === 'R6') {
    rigBox(g, [2, 2, 1], [0, 0, 0], TORSO_C);
    const head = new THREE.Mesh(new THREE.CylinderGeometry(0.6, 0.6, 1, 24), new THREE.MeshStandardMaterial({ color: SKIN }));
    head.position.set(0, 1.5, 0); g.add(head);
    addFace(head, 1.2);
    limbs.armL = makeLimb(g, [-1.5, 1, 0], [[2, SKIN]]);
    limbs.armR = makeLimb(g, [1.5, 1, 0], [[2, SKIN]]);
    limbs.legL = makeLimb(g, [-0.5, -1, 0], [[2, LEG_C]]);
    limbs.legR = makeLimb(g, [0.5, -1, 0], [[2, LEG_C]]);
  } else {
    rigBox(g, [2, 0.4, 1], [0, -0.8, 0], TORSO_C);
    rigBox(g, [2, 1.6, 1], [0, 0.2, 0], TORSO_C);
    const head = rigBox(g, [1.2, 1.2, 1.2], [0, 1.6, 0], SKIN);
    addFace(head, 1.2);
    const arm = [[1.2, SKIN], [0.9, SKIN], [0.3, SKIN]];
    const leg = [[0.9, LEG_C], [0.8, LEG_C], [0.3, LEG_C]];
    limbs.armL = makeLimb(g, [-1.5, 1, 0], arm);
    limbs.armR = makeLimb(g, [1.5, 1, 0], arm);
    limbs.legL = makeLimb(g, [-0.5, -1, 0], leg);
    limbs.legR = makeLimb(g, [0.5, -1, 0], leg);
  }
  return { group: g, limbs, phase: 0 };
}
function disposeTree(o) { o.traverse(n => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); }); }
function rebuildRig() {
  if (rig) { charGroup.remove(rig.group); disposeTree(rig.group); rig = null; }
  if (S.body !== 'boxes') { rig = buildRig(S.body); charGroup.add(rig.group); }
  colliderGroup.visible = S.body === 'boxes' || $('showCol').checked;
  if (S.record) poseRig(S.record, 0);
}
function poseRig(r, dt) {
  if (!rig) return;
  const L = rig.limbs;
  const hs = Math.hypot(r.vel[0], r.vel[2]);
  let aL = 0, aR = 0, lL = 0, lR = 0;
  if (r.state === 'Running' && hs > 0.5) {
    rig.phase += dt * 2 * Math.PI * hs * 0.5 / 4;  // ~ one full stride cycle per (8/speed) s... 16 studs/s -> 2 Hz
    const a = 0.8 * Math.min(hs / 16, 1.5), s = Math.sin(rig.phase) * a;
    aL = s; aR = -s; lL = -s; lR = s;
  } else if (r.state === 'Jumping' || r.state === 'Freefall') {
    aL = aR = 2.6; lL = 0.12; lR = -0.12;   // +X rotation swings a hanging limb toward -Z (forward) and up
    L.legL.rotation.z = -0.12; L.legR.rotation.z = 0.12;
  } else if (r.state === 'Climbing' && Math.abs(r.vel[1]) > 0.3) {
    rig.phase += dt * 2 * Math.PI * Math.min(Math.abs(r.vel[1]) * 0.15, 3) * Math.sign(r.vel[1]);
    const s = Math.sin(rig.phase);
    aL = 2.9 + 0.5 * s; aR = 2.9 - 0.5 * s; lL = -0.5 * s; lR = 0.5 * s;
  } else if (r.state === 'Climbing' || r.state === 'LedgeGrab') { aL = aR = 2.9; }
  if (r.state !== 'Jumping' && r.state !== 'Freefall') { L.legL.rotation.z = 0; L.legR.rotation.z = 0; }
  L.armL.rotation.x = aL; L.armR.rotation.x = aR; L.legL.rotation.x = lL; L.legR.rotation.x = lR;
}
function setBody(b) {
  S.body = b;
  $('bodyPick').value = b;
  $('showCol').disabled = b === 'boxes';
  rebuildRig();
}
async function pickBody() {
  const b = $('bodyPick').value;
  if (b === 'boxes') { setBody(b); return; }
  if (S.info && S.info.config.rig !== b) {
    stashRecording();
    await guard(async () => {
      const info = await api('/api/config', { overrides: { rig: b } });
      S.overrides.rig = b;
      S.body = b;
      applyInfo(info);
    });
  } else setBody(b);
}

// ---------------------------------------------------------------- drawing a record
function setRays(dbg) {
  const pos = raySegs.geometry.attributes.position, col = raySegs.geometry.attributes.color, op = originPts.geometry.attributes.position;
  let n = 0, np = 0;
  const put = (o, e, c, inside) => {
    if (n >= MAX_SEG) return;
    pos.array.set(o, n * 6); pos.array.set(e, n * 6 + 3);
    col.array.set(c, n * 6); col.array.set(c, n * 6 + 3);
    n++;
    if (inside && np < MAX_SEG) { op.array.set(o, np * 3); np++; }
  };
  if (dbg) {
    for (const r of dbg.floor) {
      put(r.o, r.hit || r.e, r.inside ? [1, 0.93, 0] : r.hit ? [0.2, 0.9, 0.35] : [0.95, 0.25, 0.25], r.inside);
    }
    for (const r of dbg.climb) put(r.o, r.hit || r.e, r.inside ? [1, 0.93, 0] : r.hit ? [0.3, 0.8, 1] : [0.35, 0.4, 0.5], r.inside);
  }
  raySegs.geometry.setDrawRange(0, n * 2);
  originPts.geometry.setDrawRange(0, np);
  pos.needsUpdate = col.needsUpdate = op.needsUpdate = true;
}

function setTrail(points, color) {
  const pos = trailLine.geometry.attributes.position, col = trailLine.geometry.attributes.color;
  const pts = points.slice(-TRAIL_N), n = pts.length;
  const c = new THREE.Color(color || '#7fd4ff');
  const t = new THREE.Color();
  for (let i = 0; i < n; i++) {
    pos.array.set(pts[i], i * 3);
    t.copy(BG).lerp(c, (i + 1) / n);
    col.array.set([t.r, t.g, t.b], i * 3);
  }
  trailLine.geometry.setDrawRange(0, n);
  pos.needsUpdate = col.needsUpdate = true;
}

function showRecord(rec, dbg) {
  S.record = rec; S.debug = dbg;
  charGroup.position.set(...rec.pos);
  charGroup.rotation.y = rec.yaw * Math.PI / 180;
  poseRig(rec, 0);
  setRays(dbg);
  renderHud(rec);
}

function renderHud(r) {
  if (!r) { $('hud').textContent = ''; return; }
  const hv = Math.hypot(r.vel[0], r.vel[2]);
  const f = (v, d = 3) => v.toFixed(d);
  $('hud').textContent =
    `state     ${r.state}\ngrounded  ${r.grounded}\nfloor     ${r.floor ?? '-'}\n` +
    `pos       ${r.pos.map(v => f(v)).join(', ')}\n` +
    `vel       h ${f(hv)}   v ${f(r.vel[1])}\n` +
    `yaw       ${f(r.yaw, 1)}   cam ${f(r.camera_yaw ?? 0, 1)}\n` +
    `time      ${f(r.sim_time, 4)} s\nframe     ${r.frame}   substeps ${r.substeps}` +
    (S.mode === 'play' ? `\n${S.paused ? 'PAUSED' : 'live'}  ${S.shiftLock ? 'shift-lock' : ''}` : '');
}

function renderLog(events) {
  const el = $('log');
  const stick = el.scrollTop + el.clientHeight >= el.scrollHeight - 4;
  el.textContent = events.slice(-300).map(e => `${e[0].toFixed(4).padStart(8)}s  ${e[1]} -> ${e[2]}`).join('\n');
  if (stick) el.scrollTop = el.scrollHeight;
}

// ---------------------------------------------------------------- scene loading
function applyInfo(info) {
  S.info = info;
  S.fps = info.fps;
  $('fps').value = info.fps;
  if (S.body !== 'boxes') S.body = info.config.rig;  // 'rig' (initial) / R6 / R15 follow the physics rig
  buildWorld(info);
  setBody(S.body);
  S.events = []; S.trail = []; S.acc = 0; S.rec = []; S.busy = false;
  S.simYaw = S.viewYaw = info.record.camera_yaw * Math.PI / 180;  // UI keeps radians, engine takes degrees
  S.dur = info.duration;
  $('dur').value = info.duration;
  S.replay = null; clearGhosts(); $('cmpTable').hidden = true;
  S.trail.push(info.record.pos);
  setTrail(S.trail);
  showRecord(info.record, info.debug);
  renderLog([]);
  buildSettings(info);
  updateRecInfo();
  $('tlSrc').textContent = S.customTimeline ? `timeline: ${S.customName}` : 'timeline: scene';
  const d = $('scenePick');
  if (info.scene && ![...d.options].some(o => o.value === info.scene)) d.add(new Option(info.scene.split('/').pop(), info.scene));
  if (S.mode === 'replay') runReplay();
}

async function loadScene(scene, name, keepTimeline) {
  return guard(async () => {
    const info = await api('/api/load', { scene, fps: S.fps, overrides: {} });
    S.scene = scene; S.sceneName = name || ''; S.overrides = {};
    if (!keepTimeline) { S.customTimeline = null; S.customName = ''; }
    applyInfo(info);
    if (typeof scene === 'string') $('scenePick').value = scene;
  });
}

async function doReset() {
  stashRecording();
  await guard(async () => { applyInfo(await api('/api/reset', {})); });
}

// ---------------------------------------------------------------- recording
function buildTimeline(frames, fps) {
  const out = [];
  let prev = null;
  frames.forEach((f, i) => {
    const cur = { keys: f.keys, jump: f.jump, shift_lock: f.shift_lock, camera_yaw: Math.round(f.camera_yaw * 1e4) / 1e4 };
    const key = {};
    for (const k of Object.keys(cur)) {
      if (prev === null || (k === 'camera_yaw' ? Math.abs(cur[k] - prev[k]) > 1e-9 : cur[k] !== prev[k])) key[k] = cur[k];
    }
    if (Object.keys(key).length) out.push({ t: Math.round(i / fps * 1e6) / 1e6, ...key });
    prev = cur;
  });
  return out;
}
function stashRecording() {
  if (S.rec.length) S.recorded = { timeline: buildTimeline(S.rec, S.fps), duration: S.rec.length / S.fps, frames: S.rec.length };
}
function updateRecInfo() {
  $('recInfo').textContent = S.rec.length ? `rec ${S.rec.length} fr (${(S.rec.length / S.fps).toFixed(2)}s)` : (S.recorded ? `last rec ${S.recorded.frames} fr` : '');
}
function currentRecording() {
  if (S.rec.length) return { timeline: buildTimeline(S.rec, S.fps), duration: S.rec.length / S.fps, frames: S.rec.length };
  return S.recorded;
}
function download(name, obj) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 1)], { type: 'application/json' }));
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ---------------------------------------------------------------- play mode
function keyString() { return ['w', 'a', 's', 'd'].filter(k => S.keys.has(k)).join(''); }

async function sendFrames(n) {
  S.busy = true;
  try {
    const keys = keyString(), jump = S.jump, shift = S.shiftLock;
    const delta = S.viewYaw - S.simYaw, base = S.simYaw;
    const inputs = [];
    for (let k = 0; k < n; k++) inputs.push({ keys, jump, shift_lock: shift, camera_yaw: (base + delta * (k + 1) / n) * 180 / Math.PI });
    S.simYaw = S.viewYaw;
    const res = await api('/api/frames', { inputs });
    showErr(null);
    for (const i of inputs) S.rec.push(i);
    for (const r of res.records) S.trail.push(r.pos);
    if (S.trail.length > TRAIL_N) S.trail.splice(0, S.trail.length - TRAIL_N);
    S.events.push(...res.events);
    if (S.mode === 'play') {
      setTrail(S.trail);
      showRecord(res.records[res.records.length - 1], res.debug);
      renderLog(S.events);
      updateRecInfo();
    }
  } catch (e) { showErr(e); S.paused = true; updatePauseBtn(); }
  S.busy = false;
}

function playTick(dt) {
  if (!S.info || S.busy) { if (!S.paused) S.acc += dt; return; }
  if (S.paused) {
    if (S.stepReq) { S.stepReq = false; sendFrames(1); }
    return;
  }
  S.acc = Math.min(S.acc + dt, 0.25);
  const n = Math.floor(S.acc * S.fps + 1e-9);
  if (n >= 1) {
    S.acc -= n / S.fps;
    sendFrames(n);
  }
}

function updatePauseBtn() { $('pauseBtn').textContent = S.paused ? 'Resume' : 'Pause'; $('pauseBtn').classList.toggle('on', S.paused); }

// ---------------------------------------------------------------- replay mode
function clearGhosts() {
  for (const o of [...ghostGroup.children]) { ghostGroup.remove(o); if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); }
  ghostMarks = [];
}

async function runReplay() {
  const cmp = $('cmp').value.split(',').map(s => parseFloat(s)).filter(v => v > 0);
  const fpss = [S.fps, ...cmp.filter(v => v !== S.fps)];
  const dur = parseFloat($('dur').value) || S.dur;
  await guard(async () => {
    const body = { scene: S.scene, fps: fpss, duration: dur, overrides: S.overrides };
    if (S.customTimeline) body.timeline = S.customTimeline;
    const res = await api('/api/run', body);
    S.replay = { runs: res.runs, T: 0, playing: false, dur: res.duration, shown: -1 };
    buildGhosts();
    buildCmpTable();
    $('scrub').max = res.duration;
    $('scrub').value = 0;
    replayShow();
  });
}

function buildGhosts() {
  clearGhosts();
  S.replay.runs.forEach((run, i) => {
    const color = PALETTE[i % PALETTE.length];
    const pts = run.frames.map(f => f.pos);
    if (pts.length > 1) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pts.flat(), 3));
      ghostGroup.add(new THREE.Line(g, new THREE.LineBasicMaterial({ color })));
    }
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.45, 12, 8), new THREE.MeshBasicMaterial({ color }));
    m.visible = i > 0;
    ghostGroup.add(m);
    ghostMarks.push(m);
  });
}

function buildCmpTable() {
  const runs = S.replay.runs, el = $('cmpTable');
  el.hidden = runs.length < 2;
  if (runs.length < 2) return;
  const fmt = p => '(' + p.map(v => v.toFixed(2)).join(', ') + ')';
  let h = 'fps    jumps lands grabs  max y   final pos                 state\n';
  runs.forEach((r, i) => {
    const s = r.summary;
    h += `<span class="sw" style="background:${PALETTE[i % PALETTE.length]}"></span>${String(r.fps).padEnd(5)} ${String(s.jumps).padStart(5)} ${String(s.lands).padStart(5)} ${String(s.grabs || 0).padStart(5)} ${s.max_y.toFixed(2).padStart(7)}  ${fmt(s.final_pos).padEnd(25)} ${s.final_state}\n`;
  });
  el.innerHTML = h;
}

function frameIndex(run, T) { return Math.max(0, Math.min(run.frames.length - 1, Math.floor(T * run.fps + 1e-9))); }

function replayShow() {
  const R = S.replay;
  if (!R || !R.runs.length) return;
  R.runs.forEach((run, i) => {
    if (!run.frames.length) return;
    const f = run.frames[frameIndex(run, R.T)];
    if (i > 0) ghostMarks[i].position.set(...f.pos);
  });
  const main = R.runs[0];
  if (!main.frames.length) return;
  const idx = frameIndex(main, R.T);
  const f = main.frames[idx];
  const tr = main.frames.slice(Math.max(0, idx - TRAIL_N), idx + 1).map(x => x.pos);
  setTrail(tr, PALETTE[0]);
  showRecord(f, f.debug);
  const evs = main.events.filter(e => e[0] <= f.sim_time + 1e-9);
  if (R.shown !== evs.length) { R.shown = evs.length; renderLog(evs); }
  $('scrub').value = R.T;
  $('rpTime').textContent = `${R.T.toFixed(3)} / ${R.dur.toFixed(2)}s  fr ${idx}`;
}

function replayTick(dt) {
  const R = S.replay;
  if (!R || !R.playing) return;
  R.T += dt * parseFloat($('speed').value);
  if (R.T >= R.dur) { R.T = R.dur; R.playing = false; $('rpPlay').textContent = 'Play'; }
  replayShow();
}

function replayStep(d) {
  const R = S.replay;
  if (!R) return;
  R.playing = false; $('rpPlay').textContent = 'Play';
  const main = R.runs[0];
  R.T = Math.max(0, Math.min(R.dur, (frameIndex(main, R.T) + d) / main.fps));
  replayShow();
}

function setMode(m) {
  S.mode = m;
  $('modePlay').classList.toggle('on', m === 'play');
  $('modeReplay').classList.toggle('on', m === 'replay');
  $('replaybar').hidden = m !== 'replay';
  $('log').style.top = m === 'replay' ? '130px' : '90px';
  $('settings').style.top = m === 'replay' ? '130px' : '90px';
  ghostGroup.visible = m === 'replay';
  for (const b of ['pauseBtn', 'stepBtn', 'saveTl', 'useRec']) $(b).hidden = m === 'replay' && b !== 'saveTl' && b !== 'useRec';
  if (m === 'replay') {
    if (S.shiftLock) setShiftLock(false);
    S.replay ? (S.replay.shown = -1, replayShow()) : runReplay();
    renderHud(S.record);
  } else {
    setTrail(S.trail);
    S.acc = 0;
    if (S.info) { renderLog(S.events); }
  }
}

// ---------------------------------------------------------------- settings
function buildSettings(info) {
  const box = $('settingsFields');
  box.textContent = '';
  for (const [k, v] of Object.entries(info.config)) {
    if (Array.isArray(v)) continue;
    const row = document.createElement('div');
    row.className = 'row';
    const lab = document.createElement('label');
    lab.textContent = k;
    let inp;
    if (typeof v === 'boolean') { inp = document.createElement('input'); inp.type = 'checkbox'; inp.checked = v; }
    else if (info.choices[k]) {
      inp = document.createElement('select');
      for (const c of info.choices[k]) inp.add(new Option(c, c));
      inp.value = v;
    } else { inp = document.createElement('input'); inp.type = 'number'; inp.step = 'any'; inp.value = v; }
    inp.dataset.key = k;
    const mark = () => row.classList.toggle('changed', readField(inp) !== info.defaults[k]);
    inp.addEventListener('input', mark); inp.addEventListener('change', mark);
    mark();
    row.append(lab, inp);
    box.append(row);
  }
}
function readField(inp) {
  if (inp.type === 'checkbox') return inp.checked;
  if (inp.tagName === 'SELECT') return inp.value;
  const v = parseFloat(inp.value);
  return INT_KEYS.has(inp.dataset.key) ? Math.round(v) : v;
}
async function applySettings() {
  const ov = {};
  for (const inp of $('settingsFields').querySelectorAll('[data-key]')) {
    const k = inp.dataset.key, v = readField(inp);
    if (typeof v === 'number' && Number.isNaN(v)) continue;
    if (v !== S.info.config[k]) ov[k] = v;
  }
  stashRecording();
  await guard(async () => {
    const info = await api('/api/config', { overrides: ov });
    Object.assign(S.overrides, ov);
    applyInfo(info);
  });
}

// ---------------------------------------------------------------- input
function typing(e) { const t = e.target; return t && (t.tagName === 'INPUT' && t.type !== 'range' && t.type !== 'checkbox' || t.tagName === 'SELECT'); }

function setShiftLock(on) {
  S.shiftLock = on;
  if (on) canvas.requestPointerLock && canvas.requestPointerLock();
  else if (document.pointerLockElement) document.exitPointerLock();
}
document.addEventListener('pointerlockchange', () => {
  if (!document.pointerLockElement && S.shiftLock) S.shiftLock = false;
});

addEventListener('keydown', e => {
  if (typing(e)) return;
  const k = e.key.toLowerCase();
  if ('wasd'.includes(k) && k.length === 1) { if (S.mode === 'play') S.keys.add(k); e.preventDefault(); }
  else if (e.code === 'Space') { S.jump = true; e.preventDefault(); }
  else if (e.key === 'Shift' && !e.repeat && S.mode === 'play') setShiftLock(!S.shiftLock);
  else if (k === 'r' && !e.repeat && !e.ctrlKey && !e.metaKey) doReset();
  else if (k === 'p' && !e.repeat) { S.paused = !S.paused; updatePauseBtn(); }
  else if (e.key === '.' && S.mode === 'play' && S.paused) S.stepReq = true;
});
addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if ('wasd'.includes(k) && k.length === 1) S.keys.delete(k);
  else if (e.code === 'Space') S.jump = false;
});
addEventListener('blur', () => { S.keys.clear(); S.jump = false; S.rightDrag = false; });

canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => { if (e.button === 2) S.rightDrag = true; });
addEventListener('mouseup', e => { if (e.button === 2) S.rightDrag = false; });
addEventListener('mousemove', e => {
  if (!S.rightDrag && document.pointerLockElement !== canvas) return;
  S.viewYaw -= e.movementX * 0.0045;
  S.pitch = Math.max(-0.25, Math.min(1.45, S.pitch + e.movementY * 0.004));
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  S.dist = Math.max(4, Math.min(120, S.dist * Math.exp(e.deltaY * 0.001)));
}, { passive: false });

// drag and drop: scene (has "parts") or timeline (array / {timeline})
addEventListener('dragover', e => e.preventDefault());
addEventListener('drop', async e => {
  e.preventDefault();
  const f = e.dataTransfer.files[0];
  if (!f) return;
  let d;
  try { d = JSON.parse(await f.text()); } catch (err) { return showErr('not valid JSON: ' + f.name); }
  if (Array.isArray(d) || (d && !d.parts && Array.isArray(d.timeline))) {
    S.customTimeline = Array.isArray(d) ? d : d.timeline;
    S.customName = f.name;
    const last = S.customTimeline.reduce((m, k) => Math.max(m, k.t || 0), 0);
    $('dur').value = d.duration || +(last + 1).toFixed(2);
    $('tlSrc').textContent = 'timeline: ' + f.name;
    setMode('replay');
    S.replay = null;
    runReplay();
  } else if (d && d.parts) {
    const o = new Option('(dropped) ' + f.name, '');
    $('scenePick').add(o);
    $('scenePick').value = '';
    o.selected = true;
    await loadScene(d, f.name);
  } else showErr('JSON is neither a scene (parts) nor a timeline');
});

// ---------------------------------------------------------------- UI wiring
$('scenePick').addEventListener('change', e => { if (e.target.value) loadScene(e.target.value, e.target.selectedOptions[0].text); });
$('fps').addEventListener('change', async () => {
  const v = parseFloat($('fps').value);
  if (!(v >= 1 && v <= 1000)) { $('fps').value = S.fps; return; }
  S.fps = v;
  if (S.scene) {
    stashRecording();
    await guard(async () => {
      const info = await api('/api/load', { scene: S.scene, fps: v, overrides: S.overrides });
      applyInfo(info);
    });
  }
});
$('modePlay').onclick = () => setMode('play');
$('modeReplay').onclick = () => setMode('replay');
$('resetBtn').onclick = doReset;
$('pauseBtn').onclick = () => { S.paused = !S.paused; updatePauseBtn(); };
$('stepBtn').onclick = () => { if (S.paused) S.stepReq = true; };
$('saveTl').onclick = () => {
  const r = currentRecording();
  if (!r) return showErr('nothing recorded yet');
  download('timeline.json', { timeline: r.timeline, duration: +r.duration.toFixed(4), fps: S.fps });
};
$('useRec').onclick = () => {
  const r = currentRecording();
  if (!r) return showErr('nothing recorded yet');
  S.customTimeline = r.timeline; S.customName = 'recording';
  $('dur').value = +r.duration.toFixed(3);
  $('tlSrc').textContent = 'timeline: recording';
  setMode('replay');
  S.replay = null;
  runReplay();
};
$('rpRun').onclick = runReplay;
$('rpClear').onclick = () => { S.customTimeline = null; S.customName = ''; $('dur').value = S.info ? S.info.duration : 3; $('tlSrc').textContent = 'timeline: scene'; runReplay(); };
$('rpPlay').onclick = () => {
  const R = S.replay;
  if (!R) return;
  if (!R.playing && R.T >= R.dur) R.T = 0;
  R.playing = !R.playing;
  $('rpPlay').textContent = R.playing ? 'Pause' : 'Play';
};
$('rpBack').onclick = () => replayStep(-1);
$('rpFwd').onclick = () => replayStep(1);
$('scrub').addEventListener('input', e => { if (S.replay) { S.replay.T = parseFloat(e.target.value); replayShow(); } });
$('speed').addEventListener('input', e => { $('speedV').textContent = parseFloat(e.target.value).toFixed(1) + 'x'; });
$('settingsBtn').onclick = () => { $('settings').hidden = !$('settings').hidden; };
$('applyBtn').onclick = applySettings;
$('settings').hidden = true;

// ---------------------------------------------------------------- main loop
function updateCamera() {
  if (!S.record) return;
  const p = S.record.pos;
  const cy = Math.cos(S.pitch), sy = Math.sin(S.pitch);
  const fx = -Math.sin(S.viewYaw), fz = -Math.cos(S.viewYaw);
  const off = S.shiftLock ? 1.75 : 0;  // Roblox shift-lock camera sits 1.75 studs to the right
  const tx = p[0] - fz * off, ty = p[1] + 1.2, tz = p[2] + fx * off;
  camera.position.set(tx - fx * S.dist * cy, ty + S.dist * sy, tz - fz * S.dist * cy);
  camera.lookAt(tx, ty, tz);
}

let last = performance.now();
function tick(now) {
  requestAnimationFrame(tick);
  const dt = Math.min((now - last) / 1000, 0.25);
  last = now;
  if (S.mode === 'play') playTick(dt); else replayTick(dt);
  // shift lock: draw the character on the camera's yaw this frame, like the Roblox client; the sim snaps to it on the next frame anyway
  if (S.mode === 'play' && S.shiftLock) charGroup.rotation.y = S.viewYaw;
  if (rig && S.record && ((S.mode === 'play' && !S.paused) || (S.mode === 'replay' && S.replay && S.replay.playing))) poseRig(S.record, dt * (S.mode === 'replay' ? parseFloat($('speed').value) : 1));
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.floor(w * renderer.getPixelRatio()) || canvas.height !== Math.floor(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  updateCamera();
  renderer.render(scene3, camera);
}

$('bodyPick').addEventListener('change', pickBody);
$('showCol').addEventListener('change', () => { colliderGroup.visible = S.body === 'boxes' || $('showCol').checked; });
(async function init() {
  setMode('play');
  updatePauseBtn();
  await guard(async () => {
    const [ex, init] = await Promise.all([api('/api/examples'), api('/api/init')]);
    const d = $('scenePick');
    for (const e of ex) d.add(new Option(e.name, e.path));
    S.fps = init.fps || 60;
    $('fps').value = S.fps;
    const first = init.scene || (ex.find(e => e.name === 'wallhop_seam') || ex[0] || {}).path;
    if (first) await loadScene(first, first.split('/').pop());
  });
  requestAnimationFrame(tick);
})();
