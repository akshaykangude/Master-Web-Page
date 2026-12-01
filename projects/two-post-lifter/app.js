// Two-post lifter digital twin — UI, 3D machine, protocol log.
import * as THREE from 'three';
import { OrbitControls } from '../ferro-cobot/lib/OrbitControls.js';
import { Lifter, checksum, defaultParams, PINS, GEO, FORK_NAMES, TICK_MS } from './core.js';

const $ = (id) => document.getElementById(id);
const S = 0.001;                                     // mm -> m
let L = new Lifter();
let speed = 5, wifiOk = true, lastFault = '', logIdx = 0;
const held = new Map();                              // command -> release command
const logLines = [];
let logDirty = false;

// ═════════════════════════ protocol + log ═════════════════════════
function log(cls, txt) {
  if ($('chkPause').checked) return;
  const t = (L.t / 1000).toFixed(2).padStart(8, ' ');
  logLines.push(`<span class="${cls}">${t}  ${txt.replace(/</g, '&lt;')}</span>`);
  if (logLines.length > 600) logLines.splice(0, logLines.length - 600);
  logDirty = true;
}
function send(cmd, silent = false) {
  const line = `${cmd} *${checksum(cmd)}`;
  if (!wifiOk && !cmd.startsWith('MASTER')) {
    if (!silent) log('er', `> ${line}   (not sent — Wi-Fi link down)`);
    return;
  }
  if (!silent) log('tx', `> ${line}`);
  L.handle(line);
}
function drainEvents() {
  while (logIdx < L.events.length) {
    const e = L.events[logIdx++];
    const bad = /!|DROPPED|timeout|lost while|rejected|refused|blocked|bad checksum|not homed/i.test(e.s);
    log(bad ? 'er' : 'rx', `< I ${e.s}`);
    if (/!|DROPPED|run timeout|lost while moving/.test(e.s)) lastFault = e.s;
  }
  while (L.learnedOut.length) {
    const [i, v] = L.learnedOut.shift();
    log('ln', `< L ${i + 1} ${v.toFixed(2)}   (app saved learned speed)`);
    const el = $(`p_mms_${i}`); if (el && document.activeElement !== el) el.value = v.toFixed(2);
  }
}
function flushLog() {
  if (!logDirty) return;
  const el = $('log'), atBottom = el.scrollTop + el.clientHeight >= el.scrollHeight - 30;
  el.innerHTML = logLines.join('\n');
  if (atBottom) el.scrollTop = el.scrollHeight;
  logDirty = false;
}

// ═════════════════════════ 3D machine ═════════════════════════
const vp = $('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
vp.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x05070b);
const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 60);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.dampingFactor = 0.08;
function resetView() {
  const k = camera.aspect < 1 ? 1.9 : camera.aspect < 1.2 ? 1.1 : 0.95;      // narrow screens: step back
  camera.position.set(2.6 * k, 2.3 * k, 4.4 * k); controls.target.set(-0.25, 0.75, 0); controls.update();
}
resetView();
scene.add(new THREE.HemisphereLight(0xcfe6ff, 0x0a0f18, 0.85));
const sun = new THREE.DirectionalLight(0xffffff, 1.5);
sun.position.set(3, 6, 4); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -4, right: 4, top: 4, bottom: -4, near: 0.5, far: 15 });
scene.add(sun);
const rimL = new THREE.DirectionalLight(0x4d9de0, 0.5); rimL.position.set(-4, 3, -3); scene.add(rimL);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.ShadowMaterial({ opacity: 0.35 }));
floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; scene.add(floor);
const grid = new THREE.GridHelper(8, 16, 0x1f3350, 0x111a28); grid.position.y = 0.0005; scene.add(grid);

const mat = (color, o = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.2, ...o });
function box(w, h, d, m, x, y, z) {               // mm in, metres out; (x,y,z) = min corner
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(w * S, h * S, d * S), m);
  mesh.position.set((x + w / 2) * S, (y + h / 2) * S, (z + d / 2) * S);
  mesh.castShadow = true; mesh.receiveShadow = true;
  return mesh;
}
const G = GEO, half = G.post_gap / 2, carZ = G.fork_spacing / 2 + G.fork_w / 2 + 60;
const mPost = mat(0x2d5d8f), mCap = mat(0x234a72), mCar = mat(0x3b4656), mPlate = mat(0x3a4350);
const mFork = mat(0xf0b429, { metalness: 0.35, roughness: 0.4 }), mForkHit = mat(0xe05c5c, { emissive: 0x401010 });
const wood = mat(0xa0703c, { roughness: 0.85, metalness: 0 }), woodD = mat(0x7d5630, { roughness: 0.9, metalness: 0 }), woodL = mat(0xb07d45, { roughness: 0.85, metalness: 0 });
const mSensor = mat(0x1c222c, { metalness: 0.5, roughness: 0.4 });
const chrome = mat(0xd5dbe3, { metalness: 0.95, roughness: 0.18 });
const glowTex = (() => {
  const c = document.createElement('canvas'); c.width = c.height = 64;
  const g = c.getContext('2d'), r = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  r.addColorStop(0, 'rgba(255,255,255,1)'); r.addColorStop(0.35, 'rgba(255,255,255,.45)'); r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r; g.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(c);
})();
// limit-switch sensor: dark housing + lens that glows (with a halo) when the contact is closed
function sensor(parent, size = 1) {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.05 * size, 0.032 * size, 0.05 * size), mSensor);
  const lens = new THREE.Mesh(new THREE.SphereGeometry(0.021 * size, 16, 12), new THREE.MeshStandardMaterial({ color: 0x2a3240, roughness: 0.3 }));
  lens.position.y = 0.028 * size;
  const halo = new THREE.Sprite(new THREE.SpriteMaterial({ map: glowTex, color: 0xff3030, transparent: true, depthWrite: false, opacity: 0 }));
  halo.scale.set(0.2 * size, 0.2 * size, 1); halo.position.y = 0.028 * size;
  body.castShadow = true;
  g.add(body, lens, halo); parent.add(g);
  g.userData = { lens, halo, on: null };
  return g;
}
function setSensor(sn, on, col = 0xff3b3b) {
  const u = sn.userData; if (u.on === on) return; u.on = on;
  u.lens.material.color.set(on ? col : 0x2a3240);
  u.lens.material.emissive.set(on ? col : 0x000000); u.lens.material.emissiveIntensity = on ? 2 : 0;
  u.halo.material.color.set(col); u.halo.material.opacity = on ? 0.95 : 0;
}
// text label sprite (redrawn only when its text changes)
function label(w = 256, h = 64, scale = 0.42) {
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthTest: false }));
  sp.scale.set(scale, scale * h / w, 1); sp.renderOrder = 20;
  sp.userData = { c, txt: null };
  scene.add(sp);
  return sp;
}
function setLabel(sp, txt, col = '#f0b429', bg = 'rgba(8,11,17,.82)') {
  const key = txt + col; if (sp.userData.txt === key) return; sp.userData.txt = key;
  const { c } = sp.userData, g = c.getContext('2d');
  g.clearRect(0, 0, c.width, c.height);
  g.fillStyle = bg; g.strokeStyle = col; g.lineWidth = 3;
  g.beginPath(); g.roundRect(3, 3, c.width - 6, c.height - 6, 10); g.fill(); g.stroke();
  let fs = Math.round(c.height * 0.5);
  do { g.font = `700 ${fs}px JetBrains Mono, monospace`; } while (g.measureText(txt).width > c.width - 24 && --fs > 8);   // shrink to fit
  g.fillStyle = col; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(txt, c.width / 2, c.height / 2 + 2);
  sp.material.map.needsUpdate = true;
}

// posts, caps, base plates, lift limit switches, hydraulic cylinders
const lsLift = { top: [], bot: [] }, cyl = [];
const cylBottom = 80, cylBarrelTop = 520;
for (const sg of [-1, 1]) {
  const cx = sg * (half + G.post_w / 2);
  scene.add(box(G.post_w + 200, 30, 2 * carZ + 120, mPlate, cx - G.post_w / 2 - 100, 0, -carZ - 60));
  scene.add(box(G.post_w, G.post_h - 30, G.post_w, mPost, cx - G.post_w / 2, 30, -G.post_w / 2));
  scene.add(box(G.post_w + 40, 40, G.post_w + 40, mCap, cx - G.post_w / 2 - 20, G.post_h, -G.post_w / 2 - 20));
  // TOP / BOTTOM limit switches on the front face of each post (outer edge)
  const zf = (G.post_w / 2 + 2) * S, xs = (cx + sg * 80) * S;
  const top = sensor(scene, 1.3); top.position.set(xs, (G.fork_min_h + G.lift_h + G.car_h + 30) * S, zf); top.rotation.x = Math.PI / 2;
  const bot = sensor(scene, 1.3); bot.position.set(xs, (G.fork_min_h + 30) * S, zf); bot.rotation.x = Math.PI / 2;
  lsLift.top.push(top); lsLift.bot.push(bot);
  // hydraulic cylinder on the front face: barrel + chrome rod + bracket to the carriage
  const zc = (G.post_w / 2 + 60) * S, xcy = (cx - sg * 20) * S;
  const barrel = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.048, (cylBarrelTop - cylBottom) * S, 28), mat(0x2b3038, { metalness: 0.4 }));
  barrel.position.set(xcy, ((cylBottom + cylBarrelTop) / 2) * S, zc); barrel.castShadow = true; scene.add(barrel);
  const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.024, 1, 20), chrome);
  rod.castShadow = true; scene.add(rod);
  const bracket = new THREE.Mesh(new THREE.BoxGeometry((G.post_w / 2 + G.car_d + 30) * S, 0.03, 0.09), mat(0x3b4656));
  bracket.castShadow = true; scene.add(bracket);
  cyl.push({ barrel, rod, bracket, xcy, zc, sg });
}
const topLbl = label(360, 56, 0.62), botLbl = label(360, 56, 0.62);
topLbl.position.set(-(half - 260) * S, (G.fork_min_h + G.lift_h + G.car_h + 30) * S, (G.post_w / 2 + 40) * S);
botLbl.position.set(-(half + G.post_w / 2 + 80) * S, (G.fork_min_h + 160) * S, (G.post_w / 2 + 40) * S);
// carriages (move with the lift)
const carriages = [-1, 1].map((sg) => {
  const g = new THREE.Group();
  const x0 = sg > 0 ? half - G.car_d : -half;
  g.add(box(G.car_d, G.car_h, 2 * carZ, mCar, x0, 0, -carZ));
  scene.add(g);
  return g;
});
// forks: F1 post-1 FRONT, F2 post-1 REAR, F3 post-2 FRONT, F4 post-2 REAR (FRONT = near the viewer)
const xfRoot = half - G.car_d;
const forkMesh = [], forkLS = [], forkLbl = [];
for (let i = 0; i < 4; i++) {
  const sg = i < 2 ? -1 : 1, z = (i % 2 === 0 ? 1 : -1) * G.fork_spacing / 2;
  const m = new THREE.Mesh(new THREE.BoxGeometry(1, G.fork_t * S, G.fork_w * S), mFork);
  m.castShadow = true; m.receiveShadow = true; m.userData = { sg, z };
  scene.add(m); forkMesh.push(m);
  // BACK LS: on the carriage at the fork root.  FRONT LS: rides at the fork tip.
  const lb = sensor(carriages[i < 2 ? 0 : 1], 1.25);
  lb.position.set(sg * (xfRoot - 45) * S, (G.fork_t + 2) * S, z * S);
  const lf = sensor(scene, 1.25);
  forkLS.push({ lb, lf });
  forkLbl.push(label(256, 64, 0.56));
}
// pallet
const pallet = new THREE.Group();
{
  const PL = G.pal_l, PW = G.pal_w, PH = G.pal_h, bw = Math.min(145, PL / 6), bd = Math.min(100, PW / 8);
  pallet.add(box(PL, 22, PW, woodD, -PL / 2, 0, -PW / 2));
  for (const zr of [-PW / 2, -bd / 2, PW / 2 - bd]) for (const bx of [-PL / 2, -bw / 2, PL / 2 - bw]) pallet.add(box(bw, PH - 44, bd, wood, bx, 22, zr));
  const nb = 7, bwid = PL / (nb * 1.6);
  for (let k = 0; k < nb; k++) pallet.add(box(bwid, 22, PW, woodL, -PL / 2 + k * (PL - bwid) / (nb - 1), PH - 22, -PW / 2));
  scene.add(pallet);
}
// power pack: tank + motor + spinning fan, pressure gauge, hoses with oil flow, lamp tower
const packX1 = -(half + G.post_w + 200), packX0 = packX1 - 540;
scene.add(box(540, 420, 420, mat(0x30363f), packX0, 0, -210));
const motorMat = mat(0x2d5d8f);
const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.09, 0.28, 24), motorMat);
motor.rotation.z = Math.PI / 2; motor.position.set((packX0 + 300) * S, 0.52, 0); motor.castShadow = true; scene.add(motor);
const fan = new THREE.Group();
fan.position.set((packX0 + 300 - 150) * S, 0.52, 0); scene.add(fan);
const fanCover = new THREE.Mesh(new THREE.CylinderGeometry(0.092, 0.092, 0.02, 24), mat(0x1c222c));
fanCover.rotation.z = Math.PI / 2; fan.add(fanCover);
const blades = new THREE.Group(); fan.add(blades);
for (let k = 0; k < 4; k++) { const bl = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.16, 0.03), mat(0xf0b429)); bl.position.x = -0.014; bl.rotation.x = k * Math.PI / 4; blades.add(bl); }
const pumpBlock = box(110, 90, 110, mat(0x4a525e), packX0 + 400, 420, -55); scene.add(pumpBlock);
const packLbl = label(400, 64, 0.8); packLbl.position.set((packX0 + 270) * S, 0.98, 0.05);
const hoseMat = mat(0x3a2a12, { emissive: 0x000000, roughness: 0.6 });
const hoseCurves = [];
function hose(pts) {
  const path = new THREE.CurvePath();
  for (let k = 0; k < pts.length - 1; k++) path.add(new THREE.LineCurve3(new THREE.Vector3(...pts[k].map((v) => v * S)), new THREE.Vector3(...pts[k + 1].map((v) => v * S))));
  const tube = new THREE.Mesh(new THREE.TubeGeometry(path, 64, 0.014, 8, false), hoseMat);
  tube.castShadow = true; scene.add(tube);
  const dots = [];
  for (let k = 0; k < 14; k++) { const d = new THREE.Mesh(new THREE.SphereGeometry(0.017, 8, 6), new THREE.MeshBasicMaterial({ color: 0xffb347 })); d.visible = false; scene.add(d); dots.push(d); }
  hoseCurves.push({ path, dots, len: path.getLength() });
}
const toCyl = (sg) => [sg * (half + G.post_w / 2) - sg * 20, cylBottom, G.post_w / 2 + 60];
hose([[packX0 + 455, 420, 0], [packX0 + 455, 60, 230], [packX1 + 40, 60, 330], toCyl(-1).map((v, k) => (k === 1 ? 60 : v)), toCyl(-1)]);
hose([[packX0 + 455, 420, 40], [packX0 + 470, 40, 360], [toCyl(1)[0], 40, carZ + 260], [toCyl(1)[0], 40, toCyl(1)[2]], toCyl(1)]);
scene.add(box(30, 700, 30, mat(0x555d6a), packX0 + 60, 420, 120));
const lampMeshes = ['r', 'g', 'b'].map((k, j) => {
  const col = { r: 0xff4d4d, g: 0x2ee27e, b: 0x4da3ff }[k];
  const m = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.08, 20), new THREE.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: 0, transparent: true, opacity: 0.55 }));
  m.position.set((packX0 + 75) * S, (1150 + 90 * (2 - j)) * S, 0.135); scene.add(m);
  return m;
});
const lampLight = new THREE.PointLight(0xffffff, 0, 1.6); lampLight.position.set((packX0 + 75) * S, 1.25, 0.3); scene.add(lampLight);

// hydraulic state (pressure / flow model of the power pack)
const HY = { p: 0, q: 0, flowPhase: 0 };
function hydraulics(st, dt) {
  const loaded = st.pallet.state === 'carried';
  const up = st.hyd.cmd === 'U' && !st.estop, dn = st.hyd.cmd === 'D' && !st.estop;
  const atEnd = (up && L.h >= 1.03 * G.lift_h - 1) || (dn && L.h <= -0.03 * G.lift_h + 1);
  const pT = up ? (atEnd ? 160 : 48 + (loaded ? 24 : 0)) : dn ? 9 + (loaded ? 12 : 0) : (L.h > 5 ? 30 + (loaded ? 20 : 0) : 0);
  const qT = atEnd ? 0 : up ? 6.4 : dn ? 5.1 : 0;
  HY.p += (pT - HY.p) * Math.min(1, dt * 6); HY.q += (qT - HY.q) * Math.min(1, dt * 8);
  HY.up = up; HY.dn = dn; HY.relief = atEnd && up; HY.pump = up;
  HY.speed = (up || dn) && !atEnd ? G.lift_h / L.cfg.stroke_s : 0;
  HY.run = st.hyd.cmd !== 'S' ? (L.t - st.hyd.tStart) / 1000 : 0;
}

let lastT3 = performance.now(), fanAng = 0;
function update3D(st) {
  const now = performance.now(), dt = Math.min(0.1, (now - lastT3) / 1000); lastT3 = now;
  hydraulics(st, dt * speed);
  const fy = G.fork_min_h + st.h;
  carriages.forEach((c) => { c.position.y = fy * S; });
  for (let i = 0; i < 4; i++) {
    const m = forkMesh[i], { sg, z } = m.userData, f = st.forks[i];
    const len = G.fork_closed + Math.max(-3, f.x);
    m.scale.x = len * S;
    m.position.set(sg * (xfRoot - len / 2) * S, (fy + G.fork_t / 2) * S, z * S);
    m.material = f.clash ? mForkHit : mFork;
    const tipX = sg * (xfRoot - len + 40);
    forkLS[i].lf.position.set(tipX * S, (fy + G.fork_t + 2) * S, z * S);
    setSensor(forkLS[i].lb, f.limB, 0xff3b3b);
    setSensor(forkLS[i].lf, f.limF, 0x2ee27e);
    forkLbl[i].position.set(tipX * S, (fy + G.fork_t + 150) * S, z * S);
    setLabel(forkLbl[i], `F${i + 1} ${f.homed ? Math.round(f.pos) + ' mm' : '?'}${f.limF ? ' ●F' : f.limB ? ' ●B' : ''}`,
      f.clash ? '#e05c5c' : !f.homed ? '#e05c5c' : f.pwm !== 0 ? '#4da3ff' : '#f0b429');
  }
  lsLift.top.forEach((b) => setSensor(b, st.limU, 0xff3b3b));
  lsLift.bot.forEach((b) => setSensor(b, st.limD, 0xff3b3b));
  setLabel(topLbl, `TOP LS ${st.limU ? '● CLOSED' : '○'}`, st.limU ? '#ff6b6b' : '#6b7a90');
  setLabel(botLbl, `BOTTOM LS ${st.limD ? '● CLOSED' : '○'}`, st.limD ? '#ff6b6b' : '#6b7a90');
  // cylinders: rod from the barrel to the carriage top
  const rodTop = fy + G.car_h - 15;
  for (const c of cyl) {
    const len = Math.max(10, rodTop - cylBarrelTop);
    c.rod.scale.y = len * S; c.rod.position.set(c.xcy, (cylBarrelTop + len / 2) * S, c.zc);
    c.bracket.position.set((c.xcy + c.sg * -1 * ((G.post_w / 2 + G.car_d + 30) / 2 - 20) * S), (rodTop + 15) * S, c.zc - 0.03);
    c.barrel.material.emissive.set(HY.up ? 0x3a1c00 : 0x000000);
  }
  // power pack: fan spins while the pump runs, hoses glow + oil dots flow
  fanAng += (HY.pump ? 40 : 0) * dt; blades.rotation.x = fanAng;
  motorMat.emissive.set(HY.pump ? 0x10305a : 0x000000);
  const pulse = 0.5 + 0.5 * Math.sin(now / 120);
  hoseMat.emissive.set(HY.up ? 0xff7a00 : HY.dn ? 0x7a4a00 : 0x000000);
  hoseMat.emissiveIntensity = HY.up ? 0.5 + 0.5 * pulse : HY.dn ? 0.6 : 0;
  HY.flowPhase += (HY.up ? 1 : HY.dn ? -1 : 0) * dt * 0.6 * Math.max(0.3, Math.min(3, speed / 3));
  for (const h of hoseCurves) h.dots.forEach((d, k) => {
    d.visible = HY.q > 0.3;
    if (!d.visible) return;
    const u = (((k / h.dots.length) + HY.flowPhase) % 1 + 1) % 1;
    d.position.copy(h.path.getPointAt(u));
    d.material.color.set(HY.up ? 0xffb347 : 0xd08a20);
  });
  setLabel(packLbl, HY.pump ? (HY.relief ? 'PUMP ● RELIEF 160 bar' : `PUMP ● RUN  ${HY.p.toFixed(0)} bar`) : HY.dn ? `DOWN valve ● ${HY.p.toFixed(0)} bar` : `POWER PACK ○ ${HY.p.toFixed(0)} bar`,
    HY.relief ? '#e05c5c' : HY.pump ? '#2ee27e' : HY.dn ? '#f5a623' : '#6b7a90');
  pallet.position.y = st.pallet.y * S;
  const on = st.lamps;
  ['r', 'g', 'b'].forEach((k, j) => { lampMeshes[j].material.emissiveIntensity = on[k] ? 1.6 : 0.02; lampMeshes[j].material.opacity = on[k] ? 1 : 0.35; });
  lampLight.color.set(on.r ? 0xff4d4d : on.b ? 0x4da3ff : 0x2ee27e);
  lampLight.intensity = on.r || on.g || on.b ? 0.8 : 0;
}
function resize() {
  const w = vp.clientWidth, h = vp.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(vp); resize(); resetView();

// ═════════════════════════ Operate tab ═════════════════════════
const fc = $('forkCards');
FORK_NAMES.forEach((name, i) => {
  const n = i + 1, d = document.createElement('div');
  d.className = 'fork';
  d.innerHTML = `<div class="fork-h"><b>F${n} · ${name}</b><span class="pos" id="fpos${i}">— mm</span></div>
    <div class="row" style="margin:0;">
      <button class="btn sm" data-hold="JOG ${n} B" data-release="JOG ${n} S">◀ jog</button>
      <button class="btn sm" data-hold="JOG ${n} F" data-release="JOG ${n} S">jog ▶</button>
      <button class="btn sm" data-cmd="SEEK ${n} B">|◀ close</button>
      <button class="btn sm" data-cmd="SEEK ${n} F">open ▶|</button>
      <button class="btn sm" data-cmd="HOME ${n}">⌂</button>
      <button class="btn sm stop" data-cmd="FSTOP ${n}">■</button>
    </div>
    <div class="gl">go to <input type="number" id="goto${i}" value="250" min="0" max="500" step="10"> mm
      <button class="btn sm blue" data-goto="${i}">GO</button>
      <button class="btn sm" data-cmd="ZERO ${n}">zero here</button>
      <span id="fmode${i}" style="margin-left:auto;"></span></div>`;
  fc.appendChild(d);
});
document.addEventListener('click', (e) => {
  const b = e.target.closest('[data-cmd]');
  if (b) { send(b.dataset.cmd); if (b.dataset.cmd === 'SEEK A F') setKnob('F'); if (b.dataset.cmd === 'SEEK A B') setKnob('B'); if (b.dataset.cmd === 'FSTOP A') setKnob('S'); return; }
  const g = e.target.closest('[data-goto]');
  if (g) { const i = +g.dataset.goto, v = +$(`goto${i}`).value; if (Number.isFinite(v)) send(`GOTO ${i + 1} ${Math.round(v)}`); }
});
document.querySelectorAll('[id^=goto]').forEach((inp, i) => inp.addEventListener('keydown', (e) => { if (e.key === 'Enter') send(`GOTO ${i + 1} ${Math.round(+inp.value || 0)}`); }));
// hold-to-run buttons (refreshed every frame while held, like the app's 150 ms refresh)
function holdStart(b) {
  if (held.has(b.dataset.hold)) return;
  held.set(b.dataset.hold, b.dataset.release); b.classList.add('held'); send(b.dataset.hold);
}
function holdEnd(b) {
  if (!held.has(b.dataset.hold)) return;
  held.delete(b.dataset.hold); b.classList.remove('held'); send(b.dataset.release);
}
document.addEventListener('pointerdown', (e) => { const b = e.target.closest('[data-hold]'); if (b) { e.preventDefault(); b.setPointerCapture?.(e.pointerId); holdStart(b); } });
for (const ev of ['pointerup', 'pointercancel']) document.addEventListener(ev, (e) => { const b = e.target.closest('[data-hold]'); if (b) holdEnd(b); else document.querySelectorAll('[data-hold].held').forEach(holdEnd); });
window.addEventListener('blur', () => document.querySelectorAll('[data-hold].held').forEach(holdEnd));

function stopAll() { document.querySelectorAll('[data-hold].held').forEach(holdEnd); send('STOP'); setKnob('S'); }
$('btnStopAll').onclick = stopAll;
document.addEventListener('keydown', (e) => { if (e.key === 'Escape') stopAll(); });
$('btnReset').onclick = () => send('RESET');
$('chkByp').onchange = (e) => send(`BYP 0 ${e.target.checked ? 1 : 0}`);
$('chkEstop').onchange = (e) => { L.simEstop = e.target.checked; log('ln', `[sim] E-STOP ${e.target.checked ? 'pressed' : 'released'}`); };
$('btnWifi').onclick = () => {
  wifiOk = !wifiOk;
  $('btnWifi').textContent = wifiOk ? 'Simulate Wi-Fi drop' : 'Restore Wi-Fi';
  $('btnWifi').classList.toggle('stop', !wifiOk);
  log('ln', wifiOk ? '[sim] Wi-Fi restored — app reconnects' : '[sim] Wi-Fi dropped — no more commands reach the Mega');
  if (!wifiOk) { $('chkByp').checked = false; }
};
$('btnPallet').onclick = () => {
  if (L.pallet.state === 'carried') { log('er', '[sim] lower the pallet first'); return; }
  L.pallet = { y: 0, state: 'floor' }; log('ln', '[sim] pallet put back on the floor');
};
// selector switch
const knob = $('knob');
function setKnob(p) {
  knob.style.transform = `rotate(${p === 'F' ? 45 : p === 'B' ? -45 : 0}deg)`;
  document.querySelectorAll('.sel-side').forEach((s) => s.classList.toggle('on', s.dataset.sel === p));
}
document.querySelectorAll('.sel-side').forEach((s) => s.addEventListener('click', () => { setKnob(s.dataset.sel); send(`SEEK A ${s.dataset.sel}`); }));
knob.addEventListener('click', () => { setKnob('S'); send('FSTOP A'); });
document.querySelectorAll('[data-speed]').forEach((b) => b.addEventListener('click', () => {
  speed = +b.dataset.speed;
  document.querySelectorAll('[data-speed]').forEach((x) => x.classList.toggle('on', x === b));
}));
$('btnView').onclick = resetView;

// ═════════════════════════ Parameters tab ═════════════════════════
const PF = [['max', 'Travel back→front LS (mm)'], ['mms', 'Speed @255 (mm/s, learned)'], ['spd', 'Run speed (PWM)'], ['slow', 'Approach speed (PWM)'], ['dinv', 'Invert direction (0/1)']];
const PG = [['homespd', 'Homing speed (PWM 0-255)'], ['hydto', 'Hydraulic max run time (s)'], ['stroke_s', 'Full lift stroke time (s)'], ['estopuse', 'Use E-stop input (1/0)']];
function renderParams(cfg) {
  $('parForks').innerHTML = PF.map(([k, lab]) => `<tr><td>${lab}</td>${[0, 1, 2, 3].map((i) =>
    `<td><input type="number" id="p_${k}_${i}" value="${k === 'mms' ? (+cfg.f[i][k]).toFixed(2) : cfg.f[i][k]}" step="${k === 'mms' ? 0.01 : 1}"></td>`).join('')}</tr>`).join('');
  $('parGen').innerHTML = PG.map(([k, lab]) => `<tr><td>${lab}</td><td><input type="number" id="g_${k}" value="${cfg[k]}"></td></tr>`).join('');
}
function readParams() {
  const cfg = JSON.parse(JSON.stringify(L.cfg));
  for (let i = 0; i < 4; i++) for (const [k] of PF) { const v = parseFloat($(`p_${k}_${i}`).value); if (Number.isFinite(v)) cfg.f[i][k] = v; }
  for (const [k] of PG) { const v = parseFloat($(`g_${k}`).value); if (Number.isFinite(v)) cfg[k] = v; }
  return cfg;
}
function applyParams(cfg) {
  let n = 0;
  for (let i = 0; i < 4; i++) for (const [k] of PF) if (Math.abs(cfg.f[i][k] - L.cfg.f[i][k]) > (k === 'mms' ? 0.006 : 1e-9)) { send(`SET f${i + 1}.${k} ${cfg.f[i][k]}`); n++; }
  for (const [k] of PG) if (cfg[k] !== L.cfg[k]) { send(`SET ${k} ${cfg[k]}`); n++; }
  renderParams(L.cfg);
  $('parMsg').textContent = n ? `✔ ${n} setting(s) sent and confirmed by the controller` : 'No changes';
}
$('btnApply').onclick = () => applyParams(readParams());
$('btnDefaults').onclick = () => { renderParams(defaultParams()); $('parMsg').textContent = 'Defaults loaded — press APPLY & SAVE'; };
$('btnDl').onclick = () => {
  const blob = new Blob([JSON.stringify({ controller: L.cfg, app: { geo: GEO } }, null, 2)], { type: 'application/json' });
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = 'lifter_params.json'; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};
$('btnUl').onclick = () => $('fileIn').click();
$('fileIn').onchange = async (e) => {
  const f = e.target.files[0]; if (!f) return;
  try {
    const j = JSON.parse(await f.text()), c = j.controller || j;
    if (!Array.isArray(c.f) || c.f.length !== 4) throw new Error('no fork table');
    const cfg = readParams();
    c.f.forEach((fp, i) => { for (const [k] of PF) if (Number.isFinite(+fp[k])) cfg.f[i][k] = +fp[k]; });
    for (const [k] of PG) if (Number.isFinite(+c[k])) cfg[k] = +c[k];
    applyParams(cfg);
    $('parMsg').textContent = `Loaded ${f.name} and applied`;
  } catch (err) { $('parMsg').textContent = `Could not load: ${err.message}`; }
  e.target.value = '';
};
renderParams(L.cfg);

// ═════════════════════════ I/O tab ═════════════════════════
const pinTxt = (p) => (p >= 54 ? `A${p - 54}` : `D${p}`);
function renderIO(st) {
  const ins = [['Lift TOP LS', PINS.top, st.limU], ['Lift BOTTOM LS', PINS.bot, st.limD]];
  for (let i = 0; i < 4; i++) {
    ins.push([`F${i + 1} front LS`, PINS[`f${i + 1}f`], st.forks[i].limF]);
    ins.push([`F${i + 1} back LS`, PINS[`f${i + 1}b`], st.forks[i].limB]);
  }
  ins.push(['E-STOP (sim input)', null, L.estopIn]);
  $('ioIn').innerHTML = ins.map(([n, p, on]) => `<tr><td>${n}</td><td>${p == null ? '—' : pinTxt(p)}</td><td><i class="dot${on ? ' on' : ''}"></i>${on ? 'closed' : 'open'}</td></tr>`).join('');
  const closed = ins.filter((r) => r[2] && r[1] != null).map((r) => pinTxt(r[1]));
  $('ioClosed').textContent = `Closed right now: ${closed.length ? closed.join(', ') : 'none'}`;
  const up = st.hyd.cmd === 'U' && !st.estop, dn = st.hyd.cmd === 'D' && !st.estop;
  const outs = [['Lift UP valve relay', PINS.up, up], ['Lift DOWN valve relay', PINS.dn, dn], ['Pump contactor', PINS.pump, L.cfg.pump > 0 && (up || (L.cfg.pump > 1 && dn))],
    ['RED lamp', PINS.lr, st.lamps.r], ['GREEN lamp', PINS.lg, st.lamps.g], ['BLUE lamp', PINS.lb, st.lamps.b]];
  $('ioOut').innerHTML = outs.map(([n, p, on]) => `<tr><td>${n}</td><td>${pinTxt(p)}</td><td><i class="dot${on ? ' ok' : ''}"></i>${on ? 'ON' : 'off'}</td></tr>`).join('');
  $('ioMot').innerHTML = [0, 1, 2, 3].map((i) => {
    const v = L.fk[i].out || 0;
    return `<tr><td>F${i + 1}</td><td>${pinTxt(PINS[`p${i + 1}`])} / ${pinTxt(PINS[`d${i + 1}`])}</td><td><span class="bar"><i style="width:${Math.abs(v) / 255 * 100}%"></i></span> ${v === 0 ? 'stop' : (v > 0 ? 'FWD ' : 'BACK ') + Math.abs(v)}</td></tr>`;
  }).join('');
}

// ═════════════════════════ status overlay ═════════════════════════
function renderStatus(st) {
  const hp = Math.round(st.h);
  const ps = st.pallet.state === 'carried' ? `<b>lifted ${Math.round(st.pallet.y)} mm</b>` : st.pallet.state === 'dropped' ? '<b class="q">DROPPED</b>' : '<span>on the floor</span>';
  const dot = (on, cls = 'on') => `<i class="d ${on ? cls : ''}"></i>`;
  $('info').innerHTML = `<div class="hh">LIFT &amp; HYDRAULICS</div>` +
    `<span>height </span><b>${hp} mm</b> <span>${st.hyd.cmd === 'U' ? '▲' : st.hyd.cmd === 'D' ? '▼' : '■'} ${HY.speed ? HY.speed.toFixed(0) + ' mm/s' : 'stopped'}</span><br>` +
    `<span>valve </span>${dot(HY.up, 'ok')}<b>UP</b> ${dot(HY.dn, 'ok')}<b>DOWN</b> <span>· pump </span>${dot(HY.pump, 'ok')}<b>${HY.pump ? 'RUN' : 'off'}</b><br>` +
    `<span>pressure </span><b class="${HY.relief ? 'q' : ''}">${HY.p.toFixed(0)} bar</b>${HY.relief ? ' <b class="q">RELIEF</b>' : ''} <span>· flow </span><b>${HY.q.toFixed(1)} L/min</b><br>` +
    `<span>run time </span><b>${HY.run.toFixed(1)} s</b> <span>/ ${L.cfg.hydto} s timeout</span><br>` +
    `<span>limit SW </span>${dot(st.limU)}<b>TOP</b> ${dot(st.limD)}<b>BOTTOM</b> <span>· bypass </span><b class="${st.hyd.byp ? 'q' : ''}">${st.hyd.byp ? 'ON' : 'off'}</b><br>` +
    `<span>pallet </span>${ps}`;
  $('forksHud').innerHTML = `<div class="hh">FORKS</div><table><tr><th></th><th>pos</th><th>PWM</th><th>mode</th><th>B</th><th>F</th><th>mm/s</th></tr>` +
    st.forks.map((f, i) => `<tr><td style="color:#f0b429">F${i + 1}</td><td class="${f.homed ? '' : 'q'}">${f.homed ? f.pos.toFixed(0) : '?'}</td>` +
      `<td>${f.pwm ? (f.pwm > 0 ? '+' : '') + Math.round(f.pwm / 2.55) + '%' : '0'}</td><td>${f.mode === 'IDLE' ? '–' : f.mode}</td>` +
      `<td>${dot(f.limB)}</td><td>${dot(f.limF, 'ok')}</td><td>${L.cfg.f[i].mms.toFixed(1)}</td></tr>`).join('') + '</table>';
  $('lampR').classList.toggle('on', st.lamps.r); $('lampG').classList.toggle('on', st.lamps.g); $('lampB').classList.toggle('on', st.lamps.b);
  $('dTop').classList.toggle('on', st.limU); $('dBot').classList.toggle('on', st.limD);
  $('liftTxt').textContent = `${hp} / ${G.lift_h} mm`;
  st.forks.forEach((f, i) => {
    const el = $(`fpos${i}`);
    el.textContent = f.homed ? `${f.pos.toFixed(1)} mm` : 'not homed';
    el.classList.toggle('q', !f.homed);
    $(`fmode${i}`).textContent = f.mode !== 'IDLE' ? f.mode : (f.limF ? 'front LS' : f.limB ? 'back LS' : '');
  });
  $('selF').textContent = st.forks.every((f) => f.limF) ? 'all on front LS' : 'to front LS';
  $('selB').textContent = st.forks.every((f) => f.limB) ? 'all on back LS' : 'to back LS';
  $('connTxt').textContent = !wifiOk ? '● Wi-Fi DOWN — reconnecting…' : st.link ? '● Simulator — Wi-Fi link OK' : '● link recovering…';
  $('connTxt').style.color = !wifiOk ? 'var(--red)' : 'var(--green)';
  if (!st.hyd.byp && $('chkByp').checked) $('chkByp').checked = false;
  const bn = $('banner');
  let txt = '', cls = 'err';
  if (st.estop) txt = '⚠ E-STOP ACTIVE — release E-stop, then RESET';
  else if (!st.link) txt = 'APP LINK LOST — the Mega stopped everything the app started';
  else if (st.fault) txt = `FAULT: ${lastFault || 'see Log'} — press RESET`;
  else if (st.hyd.byp) { txt = '⚠ HYDRAULIC LIMIT BYPASS ON — hold-to-run only'; cls = 'warn'; }
  else if (st.forks.some((f) => f.clash)) { txt = 'Fork blocked by the pallet — lower the lift to the bottom first'; cls = 'warn'; }
  bn.textContent = txt; bn.className = `banner ${cls}${txt ? ' show' : ''}`;
}

// ═════════════════════════ tabs + main loop ═════════════════════════
document.querySelectorAll('.tab').forEach((t) => t.addEventListener('click', () => {
  document.querySelectorAll('.tab').forEach((x) => x.classList.remove('active'));
  document.querySelectorAll('.pane').forEach((x) => x.classList.remove('active'));
  t.classList.add('active'); $(`pane-${t.dataset.tab}`).classList.add('active');
  if (t.dataset.tab === 'log') { logDirty = true; flushLog(); }
}));
$('btnLogClr').onclick = () => { logLines.length = 0; logDirty = true; flushLog(); };

let last = performance.now(), acc = 0, lastUi = 0;
function frame(now) {
  try {
    const dt = Math.min(0.1, (now - last) / 1000); last = now;
    acc += dt * 1000 * speed;
    let n = 0;
    while (acc >= TICK_MS && n < 120) {
      if (wifiOk) { L.ping(); for (const c of held.keys()) if (!c.startsWith('MASTER')) L.handle(`${c} *${checksum(c)}`); }
      L.step(TICK_MS); acc -= TICK_MS; n++;
    }
    if (n >= 120) acc = 0;
    const st = L.status();
    drainEvents();
    update3D(st);
    if (now - lastUi > 90) {
      renderStatus(st);
      if ($('pane-io').classList.contains('active')) renderIO(st);
      if ($('pane-log').classList.contains('active')) flushLog();
      lastUi = now;
    }
    controls.update();
    renderer.render(scene, camera);
  } catch (err) { console.error(err); }
  requestAnimationFrame(frame);
}
log('ln', '[sim] Simulator connected — lifter_mega.ino logic running in the browser');
requestAnimationFrame(frame);
window.__lifter = { get L() { return L; }, send, get speed() { return speed; } };
