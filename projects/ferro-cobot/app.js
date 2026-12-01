// FERRO digital twin — rendering, UI, motion executor, simulated CiA-402 bus.
import * as THREE from 'three';
import { OrbitControls } from './lib/OrbitControls.js';
import * as K from './kin.js';

const D = 180 / Math.PI, R = Math.PI / 180;
const JCOL = ['#4d9de0', '#2ec27e', '#f5a623', '#e05c5c', '#a78bfa', '#34d399'];
const $ = (id) => document.getElementById(id);
const fmt = (v, n = 1) => (Math.abs(v) < 0.5 * Math.pow(10, -n) ? 0 : v).toFixed(n);

// ══════════════════════════════ STATE ══════════════════════════════
const S = {
  q: K.POSES.ready.slice(),
  motion: null,            // { plan, t0, label, onDone, kind }
  program: null,           // { idx, loop }
  trail: true, caps: false,
  rec: { t: [], q: [], qd: [], t0: 0 },
  graphMode: 'pos', graphOn: [true, true, true, true, true, true],
};

// ══════════════════════════════ 3D SCENE ══════════════════════════════
const vp = $('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
vp.prepend(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x05070b);
const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 50);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
function resetView() {
  camera.position.set(2.1, 1.55, 2.0);
  controls.target.set(0.25, 0.55, 0.05);
  controls.update();
}
resetView();

scene.add(new THREE.HemisphereLight(0xcfe6ff, 0x0a0f18, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(2.5, 4, 2);
sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 10 });
scene.add(sun);
const rim = new THREE.DirectionalLight(0x4d9de0, 0.6);
rim.position.set(-3, 2, -2);
scene.add(rim);

const floor = new THREE.Mesh(new THREE.PlaneGeometry(8, 8), new THREE.ShadowMaterial({ opacity: 0.35 }));
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.GridHelper(4, 40, 0x1f3350, 0x111a28);
grid.position.y = 0.0005;
scene.add(grid);

// robot root: robot frame is Z-up, three.js world is Y-up
const root = new THREE.Group();
root.rotation.x = -Math.PI / 2;
scene.add(root);
root.add(new THREE.AxesHelper(0.25));

const matWhite = new THREE.MeshStandardMaterial({ color: 0xe4e8ec, roughness: 0.42, metalness: 0.08 });
const matDark = new THREE.MeshStandardMaterial({ color: 0x2f343b, roughness: 0.6, metalness: 0.3 });
const matHit = new THREE.MeshStandardMaterial({ color: 0xe05c5c, roughness: 0.5, emissive: 0x401010 });

// cylinder along a robot-frame axis ('x'|'y'|'z') from a to b (scalars along that axis)
function cyl(axis, r, a, b, mat, off = [0, 0, 0]) {
  const g = new THREE.CylinderGeometry(r, r, Math.abs(b - a), 40);
  const m = new THREE.Mesh(g, mat);
  const c = (a + b) / 2;
  if (axis === 'y') m.position.set(off[0], c, off[2]);
  else if (axis === 'z') { m.rotation.x = Math.PI / 2; m.position.set(off[0], off[1], c); }
  else { m.rotation.z = Math.PI / 2; m.position.set(c, off[1], off[2]); }
  m.castShadow = true;
  m.receiveShadow = true;
  return m;
}
// thin glowing LED band around a joint housing (torus normal = joint axis)
function ring(axis, r, at, color) {
  const m = new THREE.Mesh(new THREE.TorusGeometry(r, 0.0045, 10, 64),
    new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.8, roughness: 0.4 }));
  if (axis === 'y') { m.rotation.x = Math.PI / 2; m.position.y = at; }
  else if (axis === 'z') { m.position.z = at; }
  else { m.rotation.y = Math.PI / 2; m.position.x = at; }
  return m;
}

// link groups (each rotates about its joint axis)
const linkMeshes = [[], [], [], [], [], []];      // for collision highlighting (index = capsule id)
function add(group, mesh, link) { group.add(mesh); if (link != null && mesh.material === matWhite) linkMeshes[link].push(mesh); return mesh; }

add(root, cyl('z', 0.095, 0, 0.014, matDark));
add(root, cyl('z', 0.082, 0.014, 0.125, matWhite), 0);
root.add(ring('z', 0.084, 0.13, JCOL[0]));

const J = [];
for (let i = 0; i < 6; i++) {
  const g = new THREE.Group();
  const p = K.JOINTS[i].xyz;
  g.position.set(p[0], p[1], p[2]);
  J.push(g);
  (i === 0 ? root : J[i - 1]).add(g);
}
// J1 group: turret + shoulder housing (J2 axis along y)
add(J[0], cyl('z', 0.075, -0.03, 0.0, matWhite), 0);
add(J[0], cyl('y', 0.078, -0.08, 0.08, matWhite), 1);
add(J[0], cyl('y', 0.05, -0.088, -0.08, matDark));
J[0].add(ring('y', 0.08, 0.084, JCOL[1]));
// J2 group: upper arm + elbow housing
add(J[1], cyl('z', 0.056, 0.04, 0.555, matWhite), 1);
add(J[1], cyl('y', 0.067, -0.07, 0.07, matWhite, [0, 0, 0.595]), 2);
add(J[1], cyl('y', 0.042, 0.07, 0.078, matDark, [0, 0, 0.595]));
// J3 group: forearm
J[2].add(ring('y', 0.069, -0.074, JCOL[2]));
add(J[2], cyl('z', 0.045, 0.04, 0.54, matWhite), 2);
// J4 group: wrist 1 housing along y to J5
add(J[3], cyl('y', 0.05, -0.05, 0.1315 - 0.048, matWhite), 3);
add(J[3], cyl('y', 0.034, -0.057, -0.05, matDark));
J[3].add(ring('y', 0.052, -0.046, JCOL[3]));
// J5 group: wrist 2 along z to J6
add(J[4], cyl('z', 0.048, -0.048, 0.115 - 0.046, matWhite), 4);
J[4].add(ring('z', 0.05, -0.05, JCOL[4]));
// J6 group: wrist 3 along y to the flange
add(J[5], cyl('y', 0.046, -0.046, 0.1045, matWhite), 5);
add(J[5], cyl('y', 0.033, 0.1045, 0.1145, matDark));
J[5].add(ring('y', 0.048, -0.048, JCOL[5]));
// flange frame (z out of the flange) with a small two-finger gripper + TCP axes
const flange = new THREE.Group();
flange.position.set(0, 0.1145, 0);
flange.rotation.x = -Math.PI / 2;
J[5].add(flange);
const gripBody = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.035, 0.04), matDark);
gripBody.position.z = 0.02; gripBody.castShadow = true;
flange.add(gripBody);
for (const s of [-1, 1]) {
  const fgr = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.026, 0.05), matDark);
  fgr.position.set(s * 0.024, 0, 0.064); fgr.castShadow = true;
  flange.add(fgr);
}
const tcpAxes = new THREE.AxesHelper(0.1);
flange.add(tcpAxes);

// target marker (in robot frame)
const target = new THREE.Group();
const tSphere = new THREE.Mesh(new THREE.SphereGeometry(0.014, 20, 14), new THREE.MeshBasicMaterial({ color: 0xf5a623 }));
target.add(tSphere, new THREE.AxesHelper(0.09));
target.matrixAutoUpdate = false;
root.add(target);

// TCP trail
const TRAIL_N = 1500;
const trailGeom = new THREE.BufferGeometry();
trailGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_N * 3), 3));
trailGeom.setDrawRange(0, 0);
const trail = new THREE.Line(trailGeom, new THREE.LineBasicMaterial({ color: 0x2ec27e, transparent: true, opacity: 0.85 }));
trail.frustumCulled = false;
root.add(trail);
let trailCount = 0;
function trailPush(p) {
  const arr = trailGeom.attributes.position.array;
  if (trailCount >= TRAIL_N) { arr.copyWithin(0, 3); trailCount = TRAIL_N - 1; }
  arr[trailCount * 3] = p[0]; arr[trailCount * 3 + 1] = p[1]; arr[trailCount * 3 + 2] = p[2];
  trailCount++;
  trailGeom.setDrawRange(0, trailCount);
  trailGeom.attributes.position.needsUpdate = true;
}
function trailClear() { trailCount = 0; trailGeom.setDrawRange(0, 0); }

// collision capsules (debug view)
const capMat = new THREE.MeshBasicMaterial({ color: 0x2ec27e, transparent: true, opacity: 0.22, depthWrite: false, depthTest: false });
const capMatHot = new THREE.MeshBasicMaterial({ color: 0xe05c5c, transparent: true, opacity: 0.45, depthWrite: false, depthTest: false });
const capMeshes = K.capsules(S.q).map((c) => {
  const m = new THREE.Mesh(new THREE.CapsuleGeometry(c.r, 1, 6, 16), capMat);
  m.visible = false;
  m.renderOrder = 10;
  root.add(m);
  return m;
});
const _up = new THREE.Vector3(0, 1, 0);
function updateCapsules(q, hotLinks) {
  const C = K.capsules(q);
  C.forEach((c, i) => {
    const m = capMeshes[i];
    m.visible = S.caps;
    if (!S.caps) return;
    const a = new THREE.Vector3(...c.a), b = new THREE.Vector3(...c.b);
    const len = Math.max(1e-4, a.distanceTo(b));
    m.position.copy(a).add(b).multiplyScalar(0.5);
    m.quaternion.setFromUnitVectors(_up, b.clone().sub(a).normalize());
    m.scale.set(1, 1, 1);
    m.geometry.dispose();
    m.geometry = new THREE.CapsuleGeometry(c.r, len, 6, 16);
    m.material = hotLinks.includes(i) ? capMatHot : capMat;
  });
}

let hitFlash = { links: [], until: 0 };
function applyPose(q) {
  for (let i = 0; i < 6; i++) {
    const ax = K.JOINTS[i].axis;
    J[i].rotation.set(0, ax === 1 ? q[i] : 0, ax === 2 ? q[i] : 0);
  }
}
function paintHits(links) {
  linkMeshes.forEach((arr, i) => arr.forEach((m) => { m.material = links.includes(i) ? matHit : matWhite; }));
}

function resize() {
  const w = vp.clientWidth, h = vp.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(vp);
resize();

// ══════════════════════════════ SIMULATED CiA-402 BUS ══════════════════════════════
const SW = { disabled: 0x0250, ready: 0x0231, switched: 0x0233, enabled: 0x0237, qstop: 0x0217, fault: 0x0218 };
const ST_TXT = { disabled: 'SWITCH ON DIS.', ready: 'READY', switched: 'SWITCHED ON', enabled: 'OP ENABLED', qstop: 'QUICK STOP', fault: 'FAULT' };
const ST_CLS = { disabled: 'dis', ready: 'so', switched: 'so', enabled: 'en', qstop: 'flt', fault: 'flt' };
const nodes = [1, 2, 3, 4, 5, 6].map((n, i) => ({ node: n, bus: i < 3 ? 'CAN1' : 'CAN2', state: 'disabled', err: 0 }));
let busBusy = false;

const traceEl = $('trace');
const traceLines = [];
let traceDirty = false;
const hex = (v, n) => v.toString(16).toUpperCase().padStart(n, '0');
const bytesLE = (v, n) => { const out = []; let x = v >>> 0; for (let i = 0; i < n; i++) { out.push(hex(x & 0xff, 2)); x = Math.floor(x / 256); } return out; };
function trace(cls, txt) {
  if ($('chkTracePause').checked) return;
  if (cls === 'hb' && !$('chkTraceHb').checked) return;
  const t = (performance.now() / 1000).toFixed(3).padStart(9, ' ');
  traceLines.push(`<span class="${cls}">${t}  ${txt}</span>`);
  if (traceLines.length > 400) traceLines.splice(0, traceLines.length - 400);
  traceDirty = true;
}
function flushTrace() {
  if (!traceDirty) return;
  const atBottom = traceEl.scrollTop + traceEl.clientHeight >= traceEl.scrollHeight - 30;
  traceEl.innerHTML = traceLines.join('\n');
  if (atBottom) traceEl.scrollTop = traceEl.scrollHeight;
  traceDirty = false;
}
// expedited SDO download (write) + its acknowledgement
function sdoWrite(nd, index, sub, size, value) {
  const cmd = { 1: 0x2F, 2: 0x2B, 4: 0x23 }[size];
  const v = value < 0 ? (value + 0x100000000) >>> 0 : value;
  const data = [hex(cmd, 2), hex(index & 0xff, 2), hex(index >> 8, 2), hex(sub, 2), ...bytesLE(v, size)];
  while (data.length < 8) data.push('00');
  trace('tx', `${nd.bus} TX 0x${hex(0x600 + nd.node, 3)} [8] ${data.join(' ')}   ${hex(index, 4)}h.${sub} = ${value}`);
  trace('rx', `${nd.bus} RX 0x${hex(0x580 + nd.node, 3)} [8] 60 ${hex(index & 0xff, 2)} ${hex(index >> 8, 2)} ${hex(sub, 2)} 00 00 00 00`);
}
function sdoReadSW(nd) {
  const sw = SW[nd.state];
  trace('rx', `${nd.bus} RX 0x${hex(0x580 + nd.node, 3)} [8] 4B 41 60 00 ${bytesLE(sw, 2).join(' ')} 00 00   6041h = 0x${hex(sw, 4)} (${ST_TXT[nd.state]})`);
}
const counts = (i, q) => Math.round(q * K.countsPerRad);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const allEnabled = () => nodes.every((n) => n.state === 'enabled');

async function enableAll() {
  if (busBusy) return;
  if (nodes.some((n) => n.state === 'fault')) { setMsg('moveMsg', 'A drive is in FAULT — press Fault reset first.', 'err'); return; }
  busBusy = true;
  trace('nt', '── enable: Profile Position, target = actual, controlword 06 → 07 → 0F → 2F ──');
  for (const [i, nd] of nodes.entries()) {
    if (nd.state === 'enabled') continue;
    const vraw = Math.round(K.VMAX[i] * 0.01 * 60 / (2 * Math.PI) * K.CAN.RATIO * 10);   // 0.1 rpm motor side
    const araw = Math.round(K.AMAX[i] * 60 / (2 * Math.PI) * K.CAN.RATIO * 10);
    sdoWrite(nd, 0x6060, 0, 1, 1);
    sdoWrite(nd, 0x607A, 0, 4, counts(i, S.q[i]));
    sdoWrite(nd, 0x6081, 0, 4, vraw);
    sdoWrite(nd, 0x6083, 0, 4, araw);
    sdoWrite(nd, 0x6084, 0, 4, araw);
    for (const [cw, st] of [[0x06, 'ready'], [0x07, 'switched'], [0x0F, 'enabled']]) {
      sdoWrite(nd, 0x6040, 0, 2, cw);
      await sleep(45);
      nd.state = st;
      sdoReadSW(nd);
      renderNodes();
    }
    sdoWrite(nd, 0x6040, 0, 2, 0x2F);
  }
  trace('nt', '── all 6 drives OPERATION ENABLED, holding current pose ──');
  busBusy = false;
  refreshStatus();
}
function disableAll(reason) {
  stopMotion(true);
  for (const nd of nodes) {
    if (nd.state === 'fault') continue;
    sdoWrite(nd, 0x6040, 0, 2, 0x00);
    nd.state = 'disabled';
  }
  if (reason) trace('nt', `── ${reason} ──`);
  renderNodes(); refreshStatus();
}
async function quickStopAll(reason) {
  stopMotion(true);
  trace('em', `── TRIP: ${reason} → quick stop + disable ALL joints ──`);
  for (const nd of nodes) {
    if (nd.state === 'fault') continue;
    sdoWrite(nd, 0x6040, 0, 2, 0x02);
    nd.state = 'qstop';
  }
  renderNodes(); refreshStatus();
  await sleep(350);
  for (const nd of nodes) if (nd.state === 'qstop') { sdoWrite(nd, 0x6040, 0, 2, 0x00); nd.state = 'disabled'; }
  renderNodes(); refreshStatus();
}
function injectFault() {
  const nd = nodes[2];
  nd.state = 'fault'; nd.err = 0x8611;
  trace('em', `${nd.bus} RX 0x${hex(0x080 + nd.node, 3)} [8] 11 86 80 00 00 00 00 00   EMCY 0x8611 following error (node ${nd.node})`);
  quickStopAll('joint_3 drive FAULT A.11 following error (0x8611)');
  setMsg('moveMsg', 'TRIP: joint_3 following-error fault. CAN Bus → Fault reset, then Enable.', 'err');
  setMsg('progMsg', 'Program aborted by drive fault.', 'err');
}
function faultReset() {
  let any = false;
  for (const nd of nodes) if (nd.state === 'fault') {
    any = true;
    trace('tx', `${nd.bus} TX 0x${hex(0x600 + nd.node, 3)} [8] 2B 40 60 00 80 00 00 00   6040h.0 = 0x80 (fault reset)`);
    nd.state = 'disabled'; nd.err = 0;
    sdoReadSW(nd);
  }
  if (!any) trace('nt', '── no drive in fault ──');
  renderNodes(); refreshStatus();
}
function renderNodes() {
  $('nodeRows').innerHTML = nodes.map((nd, i) =>
    `<tr><td style="color:${JCOL[i]}">${nd.node} · J${i + 1}</td><td>${nd.bus}</td>` +
    `<td class="st ${ST_CLS[nd.state]}">${ST_TXT[nd.state]}</td><td>0x${hex(SW[nd.state], 4)}</td>` +
    `<td>${counts(i, S.q[i]).toLocaleString('en-US')}</td></tr>`).join('');
}
let lastHb = 0, lastPdo = 0;
function busTick(now) {
  if (now - lastHb > 1000) {
    lastHb = now;
    for (const nd of nodes) {
      const nmt = nd.state === 'fault' ? '7F' : '05';
      trace('hb', `${nd.bus} RX 0x${hex(0x700 + nd.node, 3)} [1] ${nmt}         heartbeat node ${nd.node}`);
    }
  }
  if (S.motion && now - lastPdo > 250) {          // streaming set-points while moving (4 Hz shown)
    lastPdo = now;
    nodes.forEach((nd, i) => {
      const c = counts(i, S.q[i]);
      trace('tx', `${nd.bus} TX 0x${hex(0x600 + nd.node, 3)} [8] 23 7A 60 00 ${bytesLE(c < 0 ? c + 0x100000000 : c, 4).join(' ')}   607Ah = ${c}`);
    });
    nodes.forEach((nd) => trace('tx', `${nd.bus} TX 0x${hex(0x600 + nd.node, 3)} [8] 2B 40 60 00 3F 00 00 00   new set-point`));
  }
}

// ══════════════════════════════ UI HELPERS ══════════════════════════════
function setMsg(id, text, cls = '') { const el = $(id); el.textContent = text; el.className = 'msg' + (cls ? ' ' + cls : ''); }
function canMove(msgId) {
  if (busBusy) { setMsg(msgId, 'Drives are being enabled…', 'warn'); return false; }
  if (!allEnabled()) {
    const flt = nodes.some((n) => n.state === 'fault');
    setMsg(msgId, flt ? 'A drive is in FAULT — CAN Bus tab → Fault reset → Enable.' : 'Drives are not enabled — CAN Bus tab → Enable.', 'err');
    return false;
  }
  return true;
}

// joint rows
const jr = $('jointRows');
const sliders = [], nums = [];
K.JOINTS.forEach((jt, i) => {
  const lo = K.LIMITS[i][0] * D, hi = K.LIMITS[i][1] * D;
  const row = document.createElement('div');
  row.className = 'jrow';
  row.innerHTML = `<span class="jn" style="color:${JCOL[i]}">J${i + 1}</span>
    <button class="mini" data-j="${i}" data-d="-5" title="−5°">−</button>
    <input type="range" min="${lo.toFixed(1)}" max="${hi.toFixed(1)}" step="0.5" aria-label="Joint ${i + 1}">
    <button class="mini" data-j="${i}" data-d="5" title="+5°">+</button>
    <input type="number" step="1" min="${lo.toFixed(1)}" max="${hi.toFixed(1)}" aria-label="Joint ${i + 1} degrees">`;
  jr.appendChild(row);
  const sl = row.querySelector('input[type=range]'), nm = row.querySelector('input[type=number]');
  sliders.push(sl); nums.push(nm);
  sl.addEventListener('input', () => jog(i, +sl.value * R));
  nm.addEventListener('change', () => {
    const v = Math.min(hi, Math.max(lo, +nm.value || 0));
    const qt = S.q.slice(); qt[i] = v * R;
    moveJoints(qt, `J${i + 1} → ${fmt(v)}°`, 'moveMsg');
  });
});
jr.addEventListener('click', (e) => {
  const b = e.target.closest('button[data-j]');
  if (!b) return;
  const i = +b.dataset.j, qt = S.q.slice();
  qt[i] = Math.min(K.LIMITS[i][1], Math.max(K.LIMITS[i][0], qt[i] + +b.dataset.d * R));
  moveJoints(qt, `J${i + 1} ${+b.dataset.d > 0 ? '+' : '−'}5°`, 'moveMsg');
});
function syncSliders() {
  for (let i = 0; i < 6; i++) {
    if (document.activeElement !== sliders[i]) sliders[i].value = (S.q[i] * D).toFixed(1);
    if (document.activeElement !== nums[i]) nums[i].value = fmt(S.q[i] * D);
  }
}

function jog(i, v) {
  if (S.motion) stopMotion(true);
  if (!canMove('moveMsg')) { syncSliders(); flashTab('can'); return; }
  const qt = S.q.slice(); qt[i] = v;
  const c = K.checkCollision(qt);
  if (c.hit) {
    hitFlash = { links: c.links, until: performance.now() + 700 };
    setMsg('moveMsg', `Jog blocked — ${c.text}.`, 'err');
    syncSliders();
    return;
  }
  if (S.lastAct !== 'jog') { trailClear(); S.lastAct = 'jog'; }
  S.q = qt;
  trailPush(K.pos(K.fk(S.q).tcp));
  refreshStatus();
}
function flashTab(name) {
  const t = document.querySelector(`.tab[data-tab="${name}"]`);
  t.style.color = 'var(--red)';
  setTimeout(() => { t.style.color = ''; }, 900);
}

// ══════════════════════════════ MOTION ══════════════════════════════
function speedScale() { return +$('speed').value / 100; }
function profile() { return $('selProfile').value; }

function startMotion(plan, label, msgId, onDone) {
  S.motion = { plan, t0: performance.now(), label, msgId, onDone };
  S.lastAct = 'move';
  if (!S.program || S.program.first) {
    S.rec = { t: [], q: [], qd: [], t0: performance.now() };
    if (S.program) S.program.first = false;
    trailClear();
  }
  setMsg(msgId, `${label} · ${plan.T.toFixed(2)} s`, 'ok');
  trace('nt', `── ${label}: ${plan.T.toFixed(2)} s, ${profile() === 'scurve' ? 'S-curve' : 'trapezoid'}, ${Math.round(speedScale() * 100)} % ──`);
}
function moveJoints(qt, label, msgId, onDone) {
  if (S.motion) stopMotion(true);
  if (!canMove(msgId)) { syncSliders(); return false; }
  const plan = K.planJoint(S.q, qt, profile(), speedScale());
  const hit = K.pathCollision(plan);
  if (hit) {
    setMsg(msgId, `Rejected — ${hit.text} at ${Math.round(hit.at * 100)} % of the path. Go via Ready first.`, 'err');
    hitFlash = { links: hit.links, until: performance.now() + 900 };
    syncSliders();
    return false;
  }
  startMotion(plan, label, msgId, onDone);
  return true;
}
function stopMotion(silent) {
  if (S.program) { S.program = null; renderWps(); }
  if (!S.motion) return;
  const m = S.motion;
  S.motion = null;
  $('progFill').style.width = '0%';
  if (!silent) setMsg(m.msgId, 'Stopped.', 'warn');
}
// smooth stop: every joint decelerates linearly to rest, all finishing together
function smoothStop() {
  if (!S.motion) { S.program = null; return; }
  const m = S.motion, t = Math.max(0, (performance.now() - m.t0) / 1000);
  const st = m.plan.at(t), q0 = st.q, v0 = st.qd;
  let T = 0.05;
  v0.forEach((v, i) => { T = Math.max(T, Math.abs(v) / K.AMAX[i]); });
  const plan = {
    T,
    at(tt) {
      const u = Math.min(tt, T);
      return { q: K.clampJ(q0.map((x, i) => x + v0[i] * (u - u * u / (2 * T)))), qd: v0.map((v) => v * (1 - u / T)) };
    },
  };
  S.program = null;
  S.motion = { plan, t0: performance.now(), label: 'stop', msgId: m.msgId, onDone: () => setMsg(m.msgId, 'Stopped (smooth decel).', 'warn') };
}

function tickMotion(now) {
  const m = S.motion;
  if (!m) return;
  const t = Math.max(0, (now - m.t0) / 1000);
  const st = m.plan.at(t);
  // driver-side guard: never apply a colliding or out-of-window sample
  const c = K.checkCollision(st.q);
  if (c.hit) {
    S.motion = null;
    hitFlash = { links: c.links, until: now + 900 };
    quickStopAll(c.text);
    setMsg(m.msgId, `TRIP: ${c.text}.`, 'err');
    S.program = null;
    return;
  }
  S.q = st.q;
  const tr = (now - S.rec.t0) / 1000;
  S.rec.t.push(tr); S.rec.q.push(st.q.map((v) => v * D)); S.rec.qd.push(st.qd.map((v) => v * D));
  trailPush(K.pos(K.fk(S.q).tcp));
  $('progFill').style.width = `${Math.min(100, (t / m.plan.T) * 100)}%`;
  if (t >= m.plan.T) {
    S.motion = null;
    $('progFill').style.width = '0%';
    if (m.onDone) m.onDone(); else setMsg(m.msgId, `Done: ${m.label} (${m.plan.T.toFixed(2)} s).`, 'ok');
    if ($('pane-graph').classList.contains('active')) drawGraph();
    trace('nt', `── target reached: ${m.label} ──`);
  }
}

// ── Move tab ──
const tIds = ['tX', 'tY', 'tZ', 'tR', 'tP', 'tW'];
function readTarget() {
  const v = tIds.map((id) => +$(id).value);
  if (v.some((x) => !Number.isFinite(x))) return null;
  return { p: [v[0] / 1000, v[1] / 1000, v[2] / 1000], R: K.rpyToR(v[3] * R, v[4] * R, v[5] * R) };
}
function writeTargetFromTcp() {
  const f = K.fk(S.q), p = K.pos(f.tcp), rpy = K.rToRpy(K.rot3(f.tcp));
  [p[0] * 1000, p[1] * 1000, p[2] * 1000].forEach((v, i) => { $(tIds[i]).value = fmt(v, 1); });
  rpy.forEach((v, i) => { $(tIds[3 + i]).value = fmt(v * D, 1); });
  updateTargetMarker();
}
function updateTargetMarker() {
  const t = readTarget();
  if (!t) return;
  const r = t.R;
  target.matrix.set(r[0], r[1], r[2], t.p[0], r[3], r[4], r[5], t.p[1], r[6], r[7], r[8], t.p[2], 0, 0, 0, 1);
  target.matrixWorldNeedsUpdate = true;
}
tIds.forEach((id) => $(id).addEventListener('input', updateTargetMarker));
$('btnFromTcp').onclick = () => { writeTargetFromTcp(); setMsg('moveMsg', 'Target set to the current TCP.'); };
$('btnDown').onclick = () => { $('tZ').value = fmt(+$('tZ').value - 100, 1); updateTargetMarker(); };
$('btnFwd').onclick = () => { $('tX').value = fmt(+$('tX').value + 100, 1); updateTargetMarker(); };
$('speed').addEventListener('input', () => { $('speedVal').textContent = `${$('speed').value} %`; });

function moveJ(tg, label, msgId, onDone) {
  const sol = K.ik(tg.p, tg.R, S.q);
  if (!sol.ok) { setMsg(msgId, `IK failed — ${sol.reason}.`, 'err'); return false; }
  return moveJoints(sol.q, label, msgId, onDone);
}
function moveL(tg, label, msgId, onDone) {
  if (S.motion) stopMotion(true);
  if (!canMove(msgId)) return false;
  const plan = K.planLinear(S.q, tg.p, tg.R, profile(), speedScale());
  if (!plan.ok) { setMsg(msgId, `Move L refused — ${plan.reason}.`, 'err'); return false; }
  startMotion(plan, label, msgId, onDone);
  return true;
}
$('btnMoveJ').onclick = () => { const t = readTarget(); if (!t) return setMsg('moveMsg', 'Enter numbers in all six fields.', 'err'); moveJ(t, 'Move J', 'moveMsg'); };
$('btnMoveL').onclick = () => { const t = readTarget(); if (!t) return setMsg('moveMsg', 'Enter numbers in all six fields.', 'err'); moveL(t, 'Move L', 'moveMsg'); };
$('btnStop').onclick = () => smoothStop();

document.querySelectorAll('[data-pose]').forEach((b) => {
  b.onclick = () => moveJoints(K.POSES[b.dataset.pose].slice(), `pose "${b.dataset.pose}"`, 'moveMsg');
});

// ── CAN buttons ──
$('btnEnable').onclick = () => enableAll();
$('btnDisable').onclick = () => disableAll('disable: controlword 0x00 on all nodes');
$('btnQStop').onclick = () => quickStopAll('operator quick stop');
$('btnFault').onclick = () => injectFault();
$('btnReset').onclick = () => faultReset();
$('btnTraceClr').onclick = () => { traceLines.length = 0; traceDirty = true; flushTrace(); };

// ══════════════════════════════ STATUS ══════════════════════════════
function refreshStatus() {
  const f = K.fk(S.q), p = K.pos(f.tcp), rpy = K.rToRpy(K.rot3(f.tcp));
  const col = K.checkCollision(S.q), sing = K.singularity(S.q), w = K.manipulability(S.q), cl = K.clearance(S.q);
  $('vpTcp').innerHTML =
    `<span>TCP </span><b>X ${fmt(p[0] * 1000)}  Y ${fmt(p[1] * 1000)}  Z ${fmt(p[2] * 1000)}</b> <span>mm</span><br>` +
    `<span>RPY </span><b>${fmt(rpy[0] * D)}  ${fmt(rpy[1] * D)}  ${fmt(rpy[2] * D)}</b> <span>°</span><br>` +
    `<span>q </span><b>${S.q.map((v) => fmt(v * D, 0)).join(' ')}</b>`;
  const drv = nodes.some((n) => n.state === 'fault') ? ['err', 'DRIVE FAULT'] : allEnabled() ? ['ok', 'DRIVES ENABLED'] : busBusy ? ['warn', 'ENABLING…'] : ['warn', 'DRIVES DISABLED'];
  const badges = [drv,
    col.hit ? ['err', 'COLLISION'] : ['ok', 'COLLISION-FREE'],
    sing.length ? ['warn', 'SINGULAR: ' + sing[0].split(' ')[0].toUpperCase()] : ['ok', 'NO SINGULARITY']];
  if (S.motion) badges.push(['ok', '● MOVING']);
  $('vpBadges').innerHTML = badges.map(([c, t]) => `<div class="badge ${c}">${t}</div>`).join('');
  $('guardStats').innerHTML =
    `<span>Manipulability</span><b>${w.toFixed(3)}</b>` +
    `<span>Self clearance</span><b>${fmt(cl.self * 1000, 0)} mm</b>` +
    `<span>Floor clearance</span><b>${fmt(cl.floor * 1000, 0)} mm</b>` +
    `<span>Singularity</span><b>${sing.length ? sing.join(', ') : 'none'}</b>`;
  syncSliders();
  renderNodes();
}

// ══════════════════════════════ GRAPH ══════════════════════════════
const gc = $('graph');
function drawGraph() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const W = gc.clientWidth, H = gc.clientHeight;
  if (!W || !H) return;
  gc.width = W * dpr; gc.height = H * dpr;
  const g = gc.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  const data = S.graphMode === 'pos' ? S.rec.q : S.rec.qd, T = S.rec.t;
  $('legend').innerHTML = JCOL.map((c, i) => `<span class="lg${S.graphOn[i] ? '' : ' off'}" data-i="${i}" style="color:${c};border-color:${c}55">J${i + 1}</span>`).join('');
  if (T.length < 2) { setMsg('graphMsg', 'Run a move to record a trajectory.'); return; }
  let lo = Infinity, hi = -Infinity;
  data.forEach((row) => row.forEach((v, i) => { if (S.graphOn[i]) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }));
  if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
  if (hi - lo < 1) { lo -= 1; hi += 1; }
  const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
  const L = 44, Rr = 8, Tp = 10, B = 22, t1 = T[T.length - 1] || 1;
  const X = (t) => L + (t / t1) * (W - L - Rr), Y = (v) => Tp + (1 - (v - lo) / (hi - lo)) * (H - Tp - B);
  g.font = '9px JetBrains Mono, monospace'; g.fillStyle = '#3a4455'; g.strokeStyle = '#1c2330'; g.lineWidth = 1;
  for (let k = 0; k <= 4; k++) {
    const v = lo + (hi - lo) * k / 4, y = Y(v);
    g.beginPath(); g.moveTo(L, y); g.lineTo(W - Rr, y); g.stroke();
    g.fillText(v.toFixed(0), 4, y + 3);
  }
  for (let k = 0; k <= 5; k++) {
    const t = t1 * k / 5, x = X(t);
    g.beginPath(); g.moveTo(x, Tp); g.lineTo(x, H - B); g.stroke();
    g.fillText(t.toFixed(1) + 's', x - 10, H - 8);
  }
  if (lo < 0 && hi > 0) { g.strokeStyle = '#263040'; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(W - Rr, Y(0)); g.stroke(); }
  const step = Math.max(1, Math.floor(T.length / 900));
  for (let i = 0; i < 6; i++) {
    if (!S.graphOn[i]) continue;
    g.strokeStyle = JCOL[i]; g.lineWidth = 1.6; g.beginPath();
    for (let k = 0; k < T.length; k += step) { const x = X(T[k]), y = Y(data[k][i]); if (k === 0) g.moveTo(x, y); else g.lineTo(x, y); }
    g.stroke();
  }
  setMsg('graphMsg', `${T.length} samples · ${t1.toFixed(2)} s · ${S.graphMode === 'pos' ? 'joint position (°)' : 'joint velocity (°/s)'}`);
}
$('legend').addEventListener('click', (e) => { const s = e.target.closest('.lg'); if (!s) return; S.graphOn[+s.dataset.i] = !S.graphOn[+s.dataset.i]; drawGraph(); });
$('gPos').onclick = () => { S.graphMode = 'pos'; $('gPos').classList.add('primary'); $('gVel').classList.remove('primary'); drawGraph(); };
$('gVel').onclick = () => { S.graphMode = 'vel'; $('gVel').classList.add('primary'); $('gPos').classList.remove('primary'); drawGraph(); };
window.addEventListener('resize', () => { if ($('pane-graph').classList.contains('active')) drawGraph(); });

// ══════════════════════════════ PROGRAM ══════════════════════════════
let wps = [];
function renderWps(cur = -1) {
  if (!wps.length) { $('wpList').innerHTML = '<div class="note" style="margin-top:0;">No waypoints yet — teach the current pose or load the sample.</div>'; return; }
  $('wpList').innerHTML = wps.map((w, i) => {
    const p = K.pos(K.fk(w.q).tcp);
    return `<div class="wp${i === cur ? ' cur' : ''}"><b>${i + 1}</b><span>${fmt(p[0] * 1000, 0)}, ${fmt(p[1] * 1000, 0)}, ${fmt(p[2] * 1000, 0)} mm</span>` +
      `<select data-i="${i}" aria-label="Move type"><option value="J"${w.type === 'J' ? ' selected' : ''}>J</option><option value="L"${w.type === 'L' ? ' selected' : ''}>L</option></select>` +
      `<button class="mini" data-del="${i}" title="Delete">×</button></div>`;
  }).join('');
}
$('wpList').addEventListener('change', (e) => { const s = e.target.closest('select[data-i]'); if (s) wps[+s.dataset.i].type = s.value; });
$('wpList').addEventListener('click', (e) => { const b = e.target.closest('button[data-del]'); if (!b || S.program) return; wps.splice(+b.dataset.del, 1); renderWps(); });
$('btnTeach').onclick = () => {
  if (S.program) return;
  if (K.checkCollision(S.q).hit) return setMsg('progMsg', 'Current pose collides — not taught.', 'err');
  wps.push({ q: S.q.slice(), type: wps.length ? 'L' : 'J' });
  renderWps();
  setMsg('progMsg', `Waypoint ${wps.length} taught.`, 'ok');
};
function loadSample() {
  const Rd = K.rpyToR(Math.PI, 0, -Math.PI / 2);
  const pts = [[0.55, 0.15, 0.45, 'J'], [0.55, 0.15, 0.25, 'L'], [0.55, 0.15, 0.45, 'L'], [0.10, 0.60, 0.45, 'J'], [0.10, 0.60, 0.25, 'L'], [0.10, 0.60, 0.45, 'L']];
  let q = K.POSES.ready.slice();
  const out = [{ q: q.slice(), type: 'J' }];
  for (const [x, y, z, type] of pts) {
    const r = K.ik([x, y, z], Rd, q);
    if (!r.ok) break;
    out.push({ q: r.q, type });
    q = r.q;
  }
  out.push({ q: K.POSES.ready.slice(), type: 'J' });
  return out;
}
$('btnSample').onclick = () => { if (S.program) return; wps = loadSample(); renderWps(); setMsg('progMsg', 'Sample pick-and-place loaded (8 waypoints). Press Run.', 'ok'); };
$('btnClear').onclick = () => { if (S.program) return; wps = []; renderWps(); setMsg('progMsg', ''); };
$('btnRunStop').onclick = () => { if (S.program || S.motion) { smoothStop(); setMsg('progMsg', 'Program stopped.', 'warn'); } };
$('btnRun').onclick = () => {
  if (S.program) return;
  if (wps.length < 1) return setMsg('progMsg', 'Teach or load waypoints first.', 'err');
  if (!canMove('progMsg')) return;
  S.program = { idx: 0, first: true };
  runStep();
};
function runStep() {
  if (!S.program) return;
  if (S.program.idx >= wps.length) {
    if ($('chkLoop').checked) S.program.idx = 0;
    else { S.program = null; renderWps(); setMsg('progMsg', 'Program finished.', 'ok'); if ($('pane-graph').classList.contains('active')) drawGraph(); return; }
  }
  const i = S.program.idx, w = wps[i];
  renderWps(i);
  setMsg('progMsg', `Waypoint ${i + 1}/${wps.length} · Move ${w.type}`, 'ok');
  const next = () => { if (S.program) { S.program.idx++; runStep(); } };
  const same = w.q.every((v, k) => Math.abs(v - S.q[k]) < 1e-6);
  if (same) { next(); return; }
  let ok;
  if (w.type === 'L') {
    const f = K.fk(w.q);
    ok = moveL({ p: K.pos(f.tcp), R: K.rot3(f.tcp) }, `waypoint ${i + 1} (L)`, 'progMsg', next);
  } else ok = moveJoints(w.q, `waypoint ${i + 1} (J)`, 'progMsg', next);
  if (!ok) { S.program = null; renderWps(); }
}

// ══════════════════════════════ TABS / VIEW BUTTONS ══════════════════════════════
document.querySelectorAll('.tab').forEach((t) => {
  t.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach((x) => x.classList.remove('active'));
    document.querySelectorAll('.pane').forEach((x) => x.classList.remove('active'));
    t.classList.add('active');
    $('pane-' + t.dataset.tab).classList.add('active');
    if (t.dataset.tab === 'graph') drawGraph();
    if (t.dataset.tab === 'can') { traceDirty = true; flushTrace(); }
  });
});
$('btnTrail').onclick = (e) => { S.trail = !S.trail; trail.visible = S.trail; e.target.classList.toggle('on', S.trail); };
$('btnCaps').onclick = (e) => { S.caps = !S.caps; e.target.classList.toggle('on', S.caps); };
$('btnView').onclick = () => resetView();

// ══════════════════════════════ MAIN LOOP ══════════════════════════════
let lastStatus = 0, lastFlush = 0;
function frame(now) {
  try { step(now); } catch (err) {
    // never let one bad frame freeze the twin: halt motion, report, keep rendering
    console.error(err);
    if (S.motion) { const id = S.motion.msgId; S.motion = null; S.program = null; setMsg(id, 'Motion aborted (internal error) — see console.', 'err'); }
  }
  requestAnimationFrame(frame);
}
function step(now) {
  tickMotion(now);
  applyPose(S.q);
  const hot = now < hitFlash.until ? hitFlash.links : [];
  paintHits(hot);
  updateCapsules(S.q, hot);
  busTick(now);
  if (now - lastStatus > 80) { refreshStatus(); lastStatus = now; }
  if (now - lastFlush > 200) { flushTrace(); lastFlush = now; }
  controls.update();
  renderer.render(scene, camera);
}

// boot
applyPose(S.q);
writeTargetFromTcp();
wps = loadSample();
renderWps();
refreshStatus();
requestAnimationFrame(frame);
setTimeout(() => enableAll().then(() => setMsg('moveMsg', 'Drives enabled. Set a target and press Move J or Move L.', 'ok')), 400);

// test / debug hook (read-only snapshot)
window.__ferro = { K, get q() { return S.q.slice(); }, get moving() { return !!S.motion; }, nodes, flangeWorld: () => { flange.updateWorldMatrix(true, false); const v = new THREE.Vector3(); flange.getWorldPosition(v); return [v.x, v.y, v.z]; } };
