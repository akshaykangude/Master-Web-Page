// Ackermann robot twin — Control Center style UI.
import { GEOM, LIDAR, World, Robot, OccGrid, planPath, PurePursuit, patternCmd, frontWheelAngles, footprint, clamp, wrap } from './core.js';

const $ = (id) => document.getElementById(id);
const D = 180 / Math.PI;
const world = new World();
let bot = new Robot(world);
const grid = new OccGrid(world.W, world.H, 0.04);
const pp = new PurePursuit();
let mode = 'teleop', patternT = 0, pattern = null, goal = null, path = null, lastPlan = 0, recover = false;
let scan = bot.scan();
const trails = { slam: [], odom: [], ekf: [] };
const keys = new Set();
const joy = { x: 0, y: 0, active: false };

// ═════════════ mode / buttons ═════════════
function setMode(m) {
  mode = m;
  document.querySelectorAll('[data-mode]').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  $('modeBadge').textContent = { teleop: 'TELEOP', nav: 'NAV2 GOAL', pattern: 'DEMO PATTERN' }[m];
  if (m !== 'pattern') pattern = null;
  if (m !== 'nav') { goal = null; path = null; pp.setPath(null); }
  if (m === 'nav') navMsg(goal ? 'Driving to goal…' : 'Click on mapped (free) floor to send a goal.', '');
  bot.cmd = { v: 0, w: 0 };
}
document.querySelectorAll('[data-mode]').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
function estop(on = !bot.estop) {
  bot.estop = on;
  $('btnEstop').textContent = on ? '⟲ RELEASE E-STOP (Space)' : '■ E-STOP (Space)';
  $('btnEstop').classList.toggle('go', on); $('btnEstop').classList.toggle('stop', !on);
  if (on) { pattern = null; pp.setPath(null); path = null; goal = null; }
}
$('btnEstop').onclick = () => estop();
$('btnResetBot').onclick = () => {
  bot = new Robot(world); trails.slam.length = trails.odom.length = trails.ekf.length = 0;
  estop(false); setMode('teleop');
};
$('btnPattern').onclick = () => {
  if (bot.estop) return;
  setMode('pattern'); pattern = $('selPattern').value; patternT = 0;
  trails.odom.length = trails.ekf.length = trails.slam.length = 0;
  bot.odom = { x: bot.x, y: bot.y, yaw: bot.yaw }; bot.ekf = { ...bot.odom };
};
$('spdLim').oninput = () => { $('spdVal').textContent = `${$('spdLim').value} %`; };
$('btnCancel').onclick = () => { goal = null; path = null; pp.setPath(null); bot.cmd = { v: 0, w: 0 }; navMsg('Goal cancelled.', ''); };
$('btnClear').onclick = () => { grid.clear(); };
$('btnSave').onclick = () => {
  const dl = (data, name, type) => { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([data], { type })); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000); };
  dl(grid.toPGM(), 'room.pgm', 'image/x-portable-graymap');
  setTimeout(() => dl(grid.yaml('room'), 'room.yaml', 'text/yaml'), 300);
};
function navMsg(t, cls) { $('navMsg').textContent = t; $('navMsg').className = `msg ${cls}`; }

// keyboard
const KEYMAP = { w: 'f', arrowup: 'f', s: 'b', arrowdown: 'b', a: 'l', arrowleft: 'l', d: 'r', arrowright: 'r' };
window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.code === 'Space') { e.preventDefault(); estop(); return; }
  const k = KEYMAP[e.key.toLowerCase()];
  if (k) { e.preventDefault(); keys.add(k); if (mode !== 'teleop') setMode('teleop'); }
});
window.addEventListener('keyup', (e) => { const k = KEYMAP[e.key.toLowerCase()]; if (k) keys.delete(k); });
window.addEventListener('blur', () => keys.clear());

// joystick
const jc = $('joy');
function joyMove(e) {
  const r = jc.getBoundingClientRect(), R = r.width / 2;
  let x = (e.clientX - r.left - R) / (R * 0.8), y = -(e.clientY - r.top - R) / (R * 0.8);
  const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; }
  joy.x = x; joy.y = y;
}
jc.addEventListener('pointerdown', (e) => { jc.setPointerCapture(e.pointerId); joy.active = true; joyMove(e); if (mode !== 'teleop') setMode('teleop'); });
jc.addEventListener('pointermove', (e) => { if (joy.active) joyMove(e); });
for (const ev of ['pointerup', 'pointercancel']) jc.addEventListener(ev, () => { joy.active = false; joy.x = joy.y = 0; });

// ═════════════ map canvas: view transform + goal click ═════════════
const mc = $('map'), mctx = mc.getContext('2d');
let view = { s: 100, ox: 0, oy: 0 };
function fitMap() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = mc.clientWidth, h = mc.clientHeight;
  if (!w || !h) return;
  mc.width = w * dpr; mc.height = h * dpr;
  mctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const pad = 30;
  const s = Math.min((w - 2 * pad) / world.W, (h - 2 * pad - 20) / world.H);
  view = { s, ox: (w - world.W * s) / 2, oy: (h + world.H * s) / 2 + 10 };
}
new ResizeObserver(fitMap).observe($('viewport'));
const X = (x) => view.ox + x * view.s, Y = (y) => view.oy - y * view.s;
mc.addEventListener('pointerdown', (e) => {
  if (mode !== 'nav') { setMode('nav'); }
  const r = mc.getBoundingClientRect();
  const wx = (e.clientX - r.left - view.ox) / view.s, wy = (view.oy - (e.clientY - r.top)) / view.s;
  if (bot.estop) { navMsg('Release the E-STOP first.', 'err'); return; }
  const p = planPath(grid, bot.slamPose(), { x: wx, y: wy });
  if (!p) { navMsg(`No path to (${wx.toFixed(2)}, ${wy.toFixed(2)}) — pick mapped free floor (drive around first to map it).`, 'err'); return; }
  goal = { x: wx, y: wy }; path = p; pp.setPath(p); lastPlan = bot.t;
  navMsg(`Goal (${wx.toFixed(2)}, ${wy.toFixed(2)}) · path ${pathLen(p).toFixed(2)} m`, 'ok');
});
const pathLen = (p) => p.reduce((a, q, i) => (i ? a + Math.hypot(q[0] - p[i - 1][0], q[1] - p[i - 1][1]) : 0), 0);

// ═════════════ control ═════════════
function teleopCmd() {
  const lim = +$('spdLim').value / 100 * GEOM.max_speed;
  let v = 0, steer = 0;
  if (joy.active) { v = joy.y * lim; steer = -joy.x * GEOM.max_steer; }
  else {
    if (keys.has('f')) v += lim; if (keys.has('b')) v -= lim * 0.7;
    if (keys.has('l')) steer += GEOM.max_steer * 0.9; if (keys.has('r')) steer -= GEOM.max_steer * 0.9;
  }
  if (Math.abs(v) < 0.01) return { v: 0, w: steer ? Math.sign(steer) * 0.5 : 0 };   // pre-steer at standstill
  return { v, w: v * Math.tan(steer) / GEOM.wheelbase };
}
function control(dt) {
  if (bot.estop) { bot.cmd = { v: 0, w: 0 }; return; }
  if (mode === 'teleop') bot.cmd = teleopCmd();
  else if (mode === 'pattern' && pattern) {
    patternT += dt; bot.cmd = patternCmd(pattern, patternT);
    if (bot.bumped) { pattern = null; bot.cmd = { v: 0, w: 0 }; flash('Pattern stopped — bumper contact. Reset the robot or drive to open floor.'); }
  } else if (mode === 'nav' && pp.path) {
    if (bot.t - lastPlan > 1.0 && goal) {                  // replan on the growing map
      lastPlan = bot.t;
      const p = planPath(grid, bot.slamPose(), goal);
      if (p) { path = p; const keep = pp.reverseUntil; pp.setPath(p); pp.reverseUntil = keep; }
    }
    const c = pp.command(bot.slamPose(), bot.t, bot.bumped);
    recover = !!c.recovering;
    if (c.done) { navMsg('✔ Goal reached.', 'ok'); goal = null; path = null; bot.cmd = { v: 0, w: 0 }; }
    else bot.cmd = { v: c.v, w: c.w };
  } else bot.cmd = { v: 0, w: 0 };
}
let flashTxt = '', flashUntil = 0;
function flash(t) { flashTxt = t; flashUntil = performance.now() + 4000; }

// ═════════════ drawing ═════════════
const gridCanvas = document.createElement('canvas');
gridCanvas.width = grid.w; gridCanvas.height = grid.h;
const gctx = gridCanvas.getContext('2d'), gimg = gctx.createImageData(grid.w, grid.h);
function paintGrid() {
  const d = gimg.data;
  for (let j = 0; j < grid.h; j++) for (let i = 0; i < grid.w; i++) {
    const s = grid.state(j * grid.w + i), o = ((grid.h - 1 - j) * grid.w + i) * 4;
    const c = s === 1 ? [222, 230, 240] : s === 0 ? [26, 36, 52] : [11, 15, 22];
    d[o] = c[0]; d[o + 1] = c[1]; d[o + 2] = c[2]; d[o + 3] = 255;
  }
  gctx.putImageData(gimg, 0, 0);
}
function drawRobot(ctx, pose, style) {
  const fp = footprint(pose.x, pose.y, pose.yaw);
  ctx.beginPath(); fp.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.closePath();
  if (style === 'ghost') { ctx.strokeStyle = 'rgba(245,166,35,.8)'; ctx.setLineDash([4, 3]); ctx.lineWidth = 1.2; ctx.stroke(); ctx.setLineDash([]); return; }
  ctx.fillStyle = bot.bumped ? 'rgba(224,92,92,.45)' : 'rgba(46,194,126,.22)'; ctx.fill();
  ctx.strokeStyle = bot.bumped ? '#e05c5c' : '#2ec27e'; ctx.lineWidth = 1.6; ctx.stroke();
  // wheels: rear fixed, front steered with real Ackermann angles
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw), [fl, fr] = frontWheelAngles(bot.delta);
  const wheel = (u, v, ang) => {
    const wx = pose.x + u * c - v * s, wy = pose.y + u * s + v * c, a = pose.yaw + ang;
    const hl = GEOM.wheel_radius, hw = GEOM.wheel_width / 2, ca = Math.cos(a), sa = Math.sin(a);
    ctx.beginPath();
    [[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]].forEach(([p, q], i) => { const x = wx + p * ca - q * sa, y = wy + p * sa + q * ca; i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)); });
    ctx.closePath(); ctx.fillStyle = '#dce4f0'; ctx.fill();
  };
  const t = GEOM.track / 2;
  wheel(0, t, 0); wheel(0, -t, 0); wheel(GEOM.wheelbase, t, fl); wheel(GEOM.wheelbase, -t, fr);
  // heading + LiDAR puck
  const lx = pose.x + GEOM.lidar_x * c, ly = pose.y + GEOM.lidar_x * s;
  ctx.beginPath(); ctx.arc(X(lx), Y(ly), Math.max(3, 0.028 * view.s), 0, 2 * Math.PI); ctx.fillStyle = '#0d1017'; ctx.fill(); ctx.strokeStyle = '#ff5a5a'; ctx.lineWidth = 1.5; ctx.stroke();
  ctx.beginPath(); ctx.moveTo(X(pose.x), Y(pose.y)); ctx.lineTo(X(pose.x + 0.3 * c), Y(pose.y + 0.3 * s)); ctx.strokeStyle = '#2ec27e'; ctx.lineWidth = 2; ctx.stroke();
}
function drawTrail(ctx, pts, color) {
  if (pts.length < 2) return;
  ctx.beginPath(); pts.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
  ctx.strokeStyle = color; ctx.lineWidth = 1.4; ctx.stroke();
}
function drawMap() {
  const ctx = mctx, w = mc.clientWidth, h = mc.clientHeight;
  ctx.clearRect(0, 0, w, h);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(gridCanvas, X(0), Y(world.H), world.W * view.s, world.H * view.s);
  if ($('lyInfl').checked) {
    ctx.fillStyle = 'rgba(77,157,224,.12)';
    const R = 0.13 * view.s;
    for (let q = 0; q < grid.lo.length; q++) if (grid.state(q) === 1) { const x = (q % grid.w + 0.5) * grid.res, y = ((q / grid.w | 0) + 0.5) * grid.res; ctx.beginPath(); ctx.arc(X(x), Y(y), R, 0, 2 * Math.PI); ctx.fill(); }
  }
  // 1 m grid
  ctx.strokeStyle = 'rgba(77,157,224,.08)'; ctx.lineWidth = 1;
  for (let x = 0; x <= world.W + 1e-9; x += 1) { ctx.beginPath(); ctx.moveTo(X(x), Y(0)); ctx.lineTo(X(x), Y(world.H)); ctx.stroke(); }
  for (let y = 0; y <= world.H + 1e-9; y += 1) { ctx.beginPath(); ctx.moveTo(X(0), Y(y)); ctx.lineTo(X(world.W), Y(y)); ctx.stroke(); }
  ctx.fillStyle = '#3a4455'; ctx.font = '10px JetBrains Mono, monospace';
  ctx.fillText('1 m grid · map frame', X(0), Y(0) + 16);
  if ($('lyTruth').checked) { ctx.strokeStyle = 'rgba(167,139,250,.75)'; ctx.lineWidth = 1; for (const [x1, y1, x2, y2] of world.segs) { ctx.beginPath(); ctx.moveTo(X(x1), Y(y1)); ctx.lineTo(X(x2), Y(y2)); ctx.stroke(); } }
  if ($('lyOdom').checked) { drawTrail(ctx, trails.odom, 'rgba(245,166,35,.85)'); drawRobot(ctx, bot.odom, 'ghost'); }
  if ($('lyEkf').checked) drawTrail(ctx, trails.ekf, 'rgba(167,139,250,.85)');
  drawTrail(ctx, trails.slam, 'rgba(46,194,126,.9)');
  if (path) { ctx.setLineDash([6, 4]); drawTrail(ctx, path, '#4d9de0'); ctx.setLineDash([]); }
  if (goal) {
    ctx.beginPath(); ctx.arc(X(goal.x), Y(goal.y), 7, 0, 2 * Math.PI); ctx.strokeStyle = '#4d9de0'; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(X(goal.x), Y(goal.y), 2.5, 0, 2 * Math.PI); ctx.fillStyle = '#4d9de0'; ctx.fill();
  }
  const sp = bot.slamPose();
  if ($('lyScan').checked) {
    ctx.fillStyle = '#ff5a5a';
    const lx = sp.x + GEOM.lidar_x * Math.cos(sp.yaw), ly = sp.y + GEOM.lidar_x * Math.sin(sp.yaw);
    for (let k = 0; k < scan.length; k += 2) {
      const d = scan[k]; if (!Number.isFinite(d)) continue;
      const a = sp.yaw + (k / scan.length) * 2 * Math.PI;
      ctx.fillRect(X(lx + d * Math.cos(a)) - 1.2, Y(ly + d * Math.sin(a)) - 1.2, 2.4, 2.4);
    }
  }
  drawRobot(ctx, sp, 'robot');
}
// steering gauge: top view of the front axle with the virtual + real wheel angles
function drawSteer() {
  const c = $('steer'), ctx = c.getContext('2d'), dpr = Math.min(window.devicePixelRatio || 1, 2), w = c.clientWidth, h = 170;
  c.width = w * dpr; c.height = h * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, w, h);
  const cx = w / 2, cy = 95, sc = 330;
  const [fl, fr] = frontWheelAngles(bot.delta), t = GEOM.track / 2 * sc, L = GEOM.wheelbase * sc * 0.55;
  ctx.strokeStyle = '#263040'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(cx - t, cy); ctx.lineTo(cx + t, cy); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, cy + L); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(cx - t, cy + L); ctx.lineTo(cx + t, cy + L); ctx.stroke();
  const wheel = (x, y, a, col) => { ctx.save(); ctx.translate(x, y); ctx.rotate(-a); ctx.fillStyle = col; ctx.fillRect(-5, -16, 10, 32); ctx.restore(); };
  wheel(cx - t, cy, fl, '#4d9de0'); wheel(cx + t, cy, fr, '#4d9de0'); wheel(cx - t, cy + L, 0, '#3a4455'); wheel(cx + t, cy + L, 0, '#3a4455');
  ctx.save(); ctx.translate(cx, cy); ctx.rotate(-bot.delta); ctx.strokeStyle = '#f5a623'; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(0, 18); ctx.lineTo(0, -40); ctx.stroke(); ctx.restore(); ctx.setLineDash([]);
  ctx.font = '10px JetBrains Mono, monospace'; ctx.fillStyle = '#6b7a90';
  ctx.fillText(`δ virtual ${(bot.delta * D).toFixed(1)}°`, 8, 16);
  ctx.fillText(`FL ${(fl * D).toFixed(1)}°   FR ${(fr * D).toFixed(1)}°`, 8, 30);
  ctx.fillText(`servo ≈ ${Math.round(1500 + 1000 * bot.delta)} µs`, w - 128, 16);
  ctx.fillStyle = '#3a4455'; ctx.fillText('front axle (Ackermann)', 8, h - 8);
}
function drawLidar() {
  const c = $('lidar'), ctx = c.getContext('2d'), dpr = Math.min(window.devicePixelRatio || 1, 2), w = c.clientWidth, h = 300;
  c.width = w * dpr; c.height = h * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, w, h);
  const cx = w / 2, cy = h / 2, R = Math.min(w, h) / 2 - 12, maxR = 3.5, k = R / maxR;
  ctx.strokeStyle = '#1c2330'; ctx.fillStyle = '#3a4455'; ctx.font = '9px JetBrains Mono, monospace';
  for (let r = 1; r <= 3; r++) { ctx.beginPath(); ctx.arc(cx, cy, r * k, 0, 2 * Math.PI); ctx.stroke(); ctx.fillText(`${r} m`, cx + r * k + 2, cy - 2); }
  ctx.beginPath(); ctx.moveTo(cx, cy - R); ctx.lineTo(cx, cy + R); ctx.moveTo(cx - R, cy); ctx.lineTo(cx + R, cy); ctx.stroke();
  let near = Infinity;
  for (let i = 0; i < scan.length; i++) {
    const d = scan[i]; if (!Number.isFinite(d)) continue;
    near = Math.min(near, d); if (d > maxR) continue;
    const a = (i / scan.length) * 2 * Math.PI;                       // robot frame: forward = up
    ctx.fillStyle = d < 0.3 ? '#ff5a5a' : d < 0.8 ? '#f5a623' : '#2ec27e';
    ctx.fillRect(cx - d * k * Math.sin(a) - 1.5, cy - d * k * Math.cos(a) - 1.5, 3, 3);
  }
  ctx.fillStyle = '#4d9de0'; ctx.beginPath(); ctx.moveTo(cx, cy - 9); ctx.lineTo(cx - 6, cy + 6); ctx.lineTo(cx + 6, cy + 6); ctx.fill();
  ctx.fillStyle = '#6b7a90'; ctx.fillText(`nearest ${near.toFixed(2)} m · ${scan.filter(Number.isFinite).length} pts`, 8, h - 8);
}
function drawCam() {
  const c = $('cam'), ctx = c.getContext('2d'), w = c.clientWidth, h = 150, dpr = Math.min(window.devicePixelRatio || 1, 2);
  c.width = w * dpr; c.height = h * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const sky = ctx.createLinearGradient(0, 0, 0, h / 2); sky.addColorStop(0, '#0b1018'); sky.addColorStop(1, '#151c27');
  ctx.fillStyle = sky; ctx.fillRect(0, 0, w, h / 2);
  const fl = ctx.createLinearGradient(0, h / 2, 0, h); fl.addColorStop(0, '#1a1f27'); fl.addColorStop(1, '#2a3038');
  ctx.fillStyle = fl; ctx.fillRect(0, h / 2, w, h / 2);
  const cols = 120, fov = 62 / D, cxp = bot.x + GEOM.camera_x * Math.cos(bot.yaw), cyp = bot.y + GEOM.camera_x * Math.sin(bot.yaw);
  for (let i = 0; i < cols; i++) {
    const rel = (0.5 - (i + 0.5) / cols) * fov, d = world.raycast(cxp, cyp, bot.yaw + rel, 8) * Math.cos(rel);
    const hh = Math.min(h * 1.6, (0.55 / Math.max(d, 0.05)) * h * 0.55);
    const lum = clamp(1.25 - d / 4.5, 0.12, 1);
    ctx.fillStyle = `rgb(${Math.round(70 * lum + 20)},${Math.round(110 * lum + 25)},${Math.round(150 * lum + 35)})`;
    ctx.fillRect(i * w / cols, h / 2 - hh * 0.55, w / cols + 1, hh);
  }
  ctx.fillStyle = 'rgba(255,255,255,.5)'; ctx.font = '9px JetBrains Mono, monospace'; ctx.fillText('camera_ros · 640×480 (rendered)', 6, 12);
}

// ═════════════ status text ═════════════
function renderText() {
  const sp = bot.slamPose();
  $('info').innerHTML = `<span>v </span><b>${bot.v.toFixed(2)} m/s</b> <span>ω </span><b>${bot.w.toFixed(2)} rad/s</b><br>` +
    `<span>δ </span><b>${(bot.delta * D).toFixed(1)}°</b> <span>cmd_vel </span><b>${bot.cmd.v.toFixed(2)}, ${bot.cmd.w.toFixed(2)}</b><br>` +
    `<span>pose </span><b>${sp.x.toFixed(2)}, ${sp.y.toFixed(2)}, ${(sp.yaw * D).toFixed(0)}°</b><br>` +
    `<span>odometer </span><b>${bot.dist.toFixed(1)} m</b>`;
  $('driveStats').innerHTML = `<span>rear L speed</span><b>${bot.wheels.vl.toFixed(3)} m/s</b><span>rear R speed</span><b>${bot.wheels.vr.toFixed(3)} m/s</b>` +
    `<span>turn radius</span><b>${Math.abs(bot.delta) < 1e-3 ? '∞' : (GEOM.wheelbase / Math.tan(Math.abs(bot.delta))).toFixed(2) + ' m'}</b><span>min radius</span><b>${(GEOM.wheelbase / Math.tan(GEOM.max_steer)).toFixed(2)} m</b>`;
  $('senseStats').innerHTML = `<span>IMU yaw</span><b>${(bot.imu.yaw * D).toFixed(1)}°</b><span>gyro z</span><b>${bot.imu.gz.toFixed(3)} rad/s</b>` +
    `<span>encoder L</span><b>${Math.round(bot.wheels.enc[0])}</b><span>encoder R</span><b>${Math.round(bot.wheels.enc[1])}</b>` +
    `<span>battery (INA219)</span><b>${bot.battery.toFixed(2)} V</b><span>scan rate</span><b>${LIDAR.hz} Hz</b>`;
  const e = (p) => Math.hypot(p.x - bot.x, p.y - bot.y);
  $('locStats').innerHTML = `<span>wheel odom</span><b style="color:#f5a623">${(e(bot.odom) * 100).toFixed(1)} cm</b><span>EKF (odom+IMU)</span><b style="color:#a78bfa">${(e(bot.ekf) * 100).toFixed(1)} cm</b>` +
    `<span>SLAM Toolbox</span><b style="color:#2ec27e">${(e(sp) * 100).toFixed(1)} cm</b><span>yaw error odom</span><b>${(Math.abs(wrap(bot.odom.yaw - bot.yaw)) * D).toFixed(1)}°</b>`;
  const st = grid.stats();
  $('mapStats').innerHTML = `<span>explored</span><b>${(st.known * 100).toFixed(0)} %</b><span>occupied cells</span><b>${st.occ}</b><span>size</span><b>${grid.w}×${grid.h} px</b><span>resolution</span><b>${grid.res} m</b>`;
  const bn = $('banner');
  let t = '', cls = 'err';
  if (bot.estop) t = '■ E-STOP — motors disabled (Space to release)';
  else if (performance.now() < flashUntil) { t = flashTxt; cls = 'warn'; }
  else if (recover && mode === 'nav') { t = 'Recovery: backing up'; cls = 'warn'; }
  else if (bot.bumped) { t = 'Bumper contact — robot stopped'; cls = 'warn'; }
  bn.textContent = t; bn.className = `banner ${cls}${t ? ' show' : ''}`;
}
function drawJoy() {
  const ctx = jc.getContext('2d'), W = 300, R = 150;
  ctx.clearRect(0, 0, W, W);
  ctx.strokeStyle = '#263040'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(R, R, R * 0.8, 0, 2 * Math.PI); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(R, 30); ctx.lineTo(R, 270); ctx.moveTo(30, R); ctx.lineTo(270, R); ctx.stroke();
  const kx = R + joy.x * R * 0.8, ky = R - joy.y * R * 0.8;
  ctx.beginPath(); ctx.arc(kx, ky, 34, 0, 2 * Math.PI); ctx.fillStyle = joy.active ? '#4d9de0' : '#263040'; ctx.fill();
}

// ═════════════ tabs + main loop ═════════════
document.querySelectorAll('.tab').forEach((t) => t.addEventListener('click', () => {
  document.querySelectorAll('.tab').forEach((x) => x.classList.remove('active'));
  document.querySelectorAll('.pane').forEach((x) => x.classList.remove('active'));
  t.classList.add('active'); $(`pane-${t.dataset.tab}`).classList.add('active');
}));
const DT = 0.02;
let last = performance.now(), acc = 0, scanAcc = 0, mapAcc = 0, uiAcc = 0, trailAcc = 0;
function frame(now) {
  try {
    const dt = Math.min(0.1, (now - last) / 1000); last = now; acc += dt;
    while (acc >= DT) {
      control(DT); bot.step(DT); acc -= DT;
      scanAcc += DT; mapAcc += DT; trailAcc += DT;
      if (scanAcc >= 1 / LIDAR.hz) { scanAcc = 0; scan = bot.scan(); }
      if (mapAcc >= 0.2) { mapAcc = 0; grid.update(bot.slamPose(), scan); paintGrid(); }
      if (trailAcc >= 0.1 && Math.abs(bot.v) > 0.005) {
        trailAcc = 0; const sp = bot.slamPose();
        trails.slam.push([sp.x, sp.y]); trails.odom.push([bot.odom.x, bot.odom.y]); trails.ekf.push([bot.ekf.x, bot.ekf.y]);
        for (const k in trails) if (trails[k].length > 1500) trails[k].shift();
      }
    }
    drawMap(); drawJoy();
    uiAcc += dt;
    if (uiAcc > 0.1) {
      uiAcc = 0; renderText();
      if ($('pane-drive').classList.contains('active')) drawSteer();
      if ($('pane-sense').classList.contains('active')) { drawLidar(); drawCam(); }
    }
  } catch (err) { console.error(err); }
  requestAnimationFrame(frame);
}
fitMap();
grid.update(bot.slamPose(), scan); paintGrid();
requestAnimationFrame(frame);
window.__akm = { get bot() { return bot; }, grid, get mode() { return mode; }, setMode, get goal() { return goal; } };
