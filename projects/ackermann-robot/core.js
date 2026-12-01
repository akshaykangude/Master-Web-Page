// Ackermann robot (Hiwonder chassis, Raspberry Pi 5) — simulation core.
// Kinematics are a direct port of ackermann_bot/kinematics.py; geometry from config/geometry.yaml.
// Pure module (no DOM) so it can be unit-tested in Node.

export const GEOM = {
  wheel_radius: 0.0325, wheel_width: 0.026, wheelbase: 0.170, track: 0.165,
  max_steer: 0.45, max_speed: 0.35, chassis_length: 0.270, chassis_width: 0.120,
  rear_overhang: 0.05, lidar_x: 0.040, camera_x: 0.125,
};
export const LIDAR = { rays: 360, range_min: 0.05, range_max: 12.0, hz: 10, noise: 0.008 };

export const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
export const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// ── kinematics.py ────────────────────────────────────────────
export function twistToAckermann(v, w, L = GEOM.wheelbase, track = GEOM.track, maxSteer = GEOM.max_steer) {
  if (Math.abs(v) < 1e-4) {
    const delta = Math.abs(w) < 1e-4 ? 0 : Math.sign(w) * maxSteer;
    return { delta, vl: 0, vr: 0 };
  }
  const delta = clamp(Math.atan(L * w / v), -maxSteer, maxSteer);
  const k = track * Math.tan(delta) / (2 * L);
  return { delta, vl: v * (1 - k), vr: v * (1 + k) };
}
export function frontWheelAngles(delta, L = GEOM.wheelbase, track = GEOM.track) {
  if (Math.abs(delta) < 1e-6) return [0, 0];
  const R = L / Math.tan(delta);
  return [Math.atan(L / (R - track / 2)), Math.atan(L / (R + track / 2))];
}
export function rearToBody(vl, vr, delta, L = GEOM.wheelbase) {
  const v = 0.5 * (vl + vr);
  return { v, w: v * Math.tan(delta) / L };
}
export function integratePose(x, y, yaw, v, w, dt) {
  if (Math.abs(w) < 1e-6) {
    x += v * dt * Math.cos(yaw + 0.5 * w * dt);
    y += v * dt * Math.sin(yaw + 0.5 * w * dt);
  } else {
    const r = v / w;
    x += r * (Math.sin(yaw + w * dt) - Math.sin(yaw));
    y -= r * (Math.cos(yaw + w * dt) - Math.cos(yaw));
  }
  return [x, y, wrap(yaw + w * dt)];
}

// ── world: a room with furniture (line segments, metres) ─────
export class World {
  constructor() {
    this.W = 5.0; this.H = 3.6;
    const rect = (x, y, w, h) => [[x, y, x + w, y], [x + w, y, x + w, y + h], [x + w, y + h, x, y + h], [x, y + h, x, y]];
    this.boxes = [
      [0.0, 3.05, 1.6, 0.55],     // shelf
      [1.9, 2.55, 0.9, 0.55],     // table
      [3.75, 0.55, 0.35, 0.35],   // pillar
      [3.6, 2.7, 1.4, 0.9],       // sofa
      [0.0, 0.0, 0.5, 0.35],      // box
      [4.55, 1.4, 0.45, 0.6],     // cabinet
    ];
    this.segs = [...rect(0, 0, this.W, this.H)];
    for (const b of this.boxes) this.segs.push(...rect(...b));
    this.start = { x: 1.6, y: 1.3, yaw: 0 };
  }
  raycast(x, y, a, maxR = LIDAR.range_max) {
    const dx = Math.cos(a), dy = Math.sin(a);
    let best = maxR;
    for (const [x1, y1, x2, y2] of this.segs) {
      const ex = x2 - x1, ey = y2 - y1;
      const den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const t = ((x1 - x) * ey - (y1 - y) * ex) / den;
      const u = ((x1 - x) * dy - (y1 - y) * dx) / den;
      if (t > 1e-6 && u >= 0 && u <= 1 && t < best) best = t;
    }
    return best;
  }
  inObstacle(px, py) {
    if (px <= 0 || py <= 0 || px >= this.W || py >= this.H) return true;
    return this.boxes.some(([x, y, w, h]) => px > x && px < x + w && py > y && py < y + h);
  }
}

export function footprint(x, y, yaw, pad = 0) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const x0 = -GEOM.rear_overhang - pad, x1 = GEOM.chassis_length - GEOM.rear_overhang + pad;
  const hw = Math.max(GEOM.chassis_width, GEOM.track + GEOM.wheel_width) / 2 + pad;
  return [[x0, -hw], [x1, -hw], [x1, hw], [x0, hw]].map(([u, v]) => [x + u * c - v * s, y + u * s + v * c]);
}
function segsCross(a, b, c, d) {
  const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
}
export function collides(world, x, y, yaw) {
  const fp = footprint(x, y, yaw);
  if (fp.some(([px, py]) => world.inObstacle(px, py))) return true;
  for (let i = 0; i < 4; i++) {
    const a = fp[i], b = fp[(i + 1) % 4];
    for (const [x1, y1, x2, y2] of world.segs) if (segsCross(a, b, [x1, y1], [x2, y2])) return true;
  }
  return false;
}

// deterministic noise so runs are reproducible
export function rng(seed = 7) { let s = seed >>> 0; return () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 4294967296; }; }
export function gauss(r) { const u = Math.max(1e-9, r()), v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

// ── robot: base_driver + plant + odometry + EKF (IMU yaw) ─────
export class Robot {
  constructor(world) {
    this.world = world; this.r = rng(11);
    const s = world.start;
    this.x = s.x; this.y = s.y; this.yaw = s.yaw;          // ground truth (base_link = rear axle centre)
    this.v = 0; this.delta = 0; this.w = 0;
    this.cmd = { v: 0, w: 0 };                              // /cmd_vel
    this.estop = false; this.bumped = false;
    this.odom = { x: s.x, y: s.y, yaw: s.yaw };             // wheel odometry (steer-based yaw) → drifts
    this.ekf = { x: s.x, y: s.y, yaw: s.yaw };              // wheel speed + IMU yaw (robot_localization)
    this.gyroBias = 0.003; this.steerBias = 0.010;          // rad/s, rad — realistic small errors
    this.imu = { yaw: s.yaw, gz: 0, ax: 0 };
    this.wheels = { vl: 0, vr: 0, fl: 0, fr: 0, enc: [0, 0] };
    this.battery = 12.4; this.dist = 0; this.t = 0;
  }
  step(dt) {
    this.t += dt;
    const cmd = this.estop ? { v: 0, w: 0 } : this.cmd;
    const vTarget = clamp(cmd.v, -GEOM.max_speed, GEOM.max_speed);
    const ak = twistToAckermann(vTarget, cmd.w);
    // steering servo (LD-1501MG ≈ 0.16 s/60°) and motor speed loop (first order)
    const dMax = 6.0 * dt;
    this.delta += clamp(ak.delta - this.delta, -dMax, dMax);
    const tau = this.estop ? 0.05 : 0.18;
    this.v += (vTarget - this.v) * Math.min(1, dt / tau);
    if (Math.abs(this.v) < 1e-4 && vTarget === 0) this.v = 0;
    this.w = this.v * Math.tan(this.delta) / GEOM.wheelbase;
    const [nx, ny, nyaw] = integratePose(this.x, this.y, this.yaw, this.v, this.w, dt);
    if (collides(this.world, nx, ny, nyaw)) {
      if (!this.bumped) this.bumped = true;
      this.v = 0; this.w = 0;
    } else {
      this.bumped = false;
      this.dist += Math.hypot(nx - this.x, ny - this.y);
      this.x = nx; this.y = ny; this.yaw = nyaw;
    }
    // encoders: rear wheels with electronic differential + slip noise
    const k = GEOM.track * Math.tan(this.delta) / (2 * GEOM.wheelbase);
    const slip = 1 + 0.02 * gauss(this.r);
    const vl = this.v * (1 - k) * slip, vr = this.v * (1 + k) * slip;
    this.wheels.vl = vl; this.wheels.vr = vr;
    [this.wheels.fl, this.wheels.fr] = frontWheelAngles(this.delta);
    this.wheels.enc[0] += vl * dt / (2 * Math.PI * GEOM.wheel_radius) * 1980;   // JGB37 1:90 → 1980 CPR (x4)
    this.wheels.enc[1] += vr * dt / (2 * Math.PI * GEOM.wheel_radius) * 1980;
    // odometry (rear_to_body, steer-based yaw — with the servo's calibration bias)
    const ob = rearToBody(vl, vr, this.delta + this.steerBias);
    [this.odom.x, this.odom.y, this.odom.yaw] = integratePose(this.odom.x, this.odom.y, this.odom.yaw, ob.v, ob.w, dt);
    // IMU: gyro with bias + noise; EKF fuses wheel speed with IMU yaw rate
    const gz = this.w + this.gyroBias + 0.01 * gauss(this.r);
    this.imu.gz = gz; this.imu.yaw = wrap(this.imu.yaw + gz * dt); this.imu.ax = (vTarget - this.v) / Math.max(tau, 0.05) * 0.1;
    const wEkf = 0.85 * gz + 0.15 * ob.w;
    [this.ekf.x, this.ekf.y, this.ekf.yaw] = integratePose(this.ekf.x, this.ekf.y, this.ekf.yaw, ob.v, wEkf, dt);
    this.battery = Math.max(10.8, 12.4 - this.t * 0.0004 - Math.abs(this.v) * 0.15);
  }
  // SLAM Toolbox: scan matching pulls the map→odom estimate back to the truth (small residual)
  slamPose() { return { x: this.x + 0.006 * Math.sin(this.t * 0.7), y: this.y + 0.006 * Math.cos(this.t * 0.9), yaw: wrap(this.yaw + 0.004 * Math.sin(this.t)) }; }
  scan() {
    const lx = this.x + GEOM.lidar_x * Math.cos(this.yaw), ly = this.y + GEOM.lidar_x * Math.sin(this.yaw);
    const out = new Float32Array(LIDAR.rays);
    for (let i = 0; i < LIDAR.rays; i++) {
      const a = this.yaw + (i / LIDAR.rays) * 2 * Math.PI;
      let d = this.world.raycast(lx, ly, a) + LIDAR.noise * gauss(this.r);
      out[i] = d >= LIDAR.range_max ? Infinity : Math.max(LIDAR.range_min, d);
    }
    return out;
  }
}

// ── occupancy grid (log-odds, like slam_toolbox's map) ───────
export class OccGrid {
  constructor(W, H, res = 0.04) {
    this.res = res; this.w = Math.ceil(W / res); this.h = Math.ceil(H / res);
    this.lo = new Float32Array(this.w * this.h);
  }
  clear() { this.lo.fill(0); }
  idx(x, y) { const i = Math.floor(x / this.res), j = Math.floor(y / this.res); return i < 0 || j < 0 || i >= this.w || j >= this.h ? -1 : j * this.w + i; }
  update(pose, scan) {
    const sx = pose.x + GEOM.lidar_x * Math.cos(pose.yaw), sy = pose.y + GEOM.lidar_x * Math.sin(pose.yaw);
    const i0 = Math.floor(sx / this.res), j0 = Math.floor(sy / this.res);
    for (let k = 0; k < scan.length; k += 1) {
      const d = scan[k], hit = Number.isFinite(d) && d < 6;
      const r = hit ? d : Math.min(Number.isFinite(d) ? d : 6, 6);
      const a = pose.yaw + (k / scan.length) * 2 * Math.PI;
      const ex = sx + r * Math.cos(a), ey = sy + r * Math.sin(a);
      let i = i0, j = j0;
      const i1 = Math.floor(ex / this.res), j1 = Math.floor(ey / this.res);
      const di = Math.abs(i1 - i), dj = Math.abs(j1 - j), si = i < i1 ? 1 : -1, sj = j < j1 ? 1 : -1;
      let err = di - dj;
      for (let n = 0; n < 400; n++) {
        if (i === i1 && j === j1) break;
        // free space — but never erase a confirmed wall with a grazing ray, and stop one cell short of the hit
        const nearHit = hit && Math.abs(i - i1) <= 1 && Math.abs(j - j1) <= 1;
        if (!nearHit && i >= 0 && j >= 0 && i < this.w && j < this.h) { const q = j * this.w + i; this.lo[q] = Math.max(-4, this.lo[q] - (this.lo[q] > 1.5 ? 0.05 : 0.4)); }
        const e2 = 2 * err;
        if (e2 > -dj) { err -= dj; i += si; }
        if (e2 < di) { err += di; j += sj; }
      }
      if (hit && i1 >= 0 && j1 >= 0 && i1 < this.w && j1 < this.h) { const q = j1 * this.w + i1; this.lo[q] = Math.min(4, this.lo[q] + 0.9); }
    }
  }
  state(q) { const v = this.lo[q]; return v > 0.6 ? 1 : v < -0.6 ? 0 : -1; }   // 1 occupied, 0 free, -1 unknown
  stats() { let o = 0, f = 0; for (let q = 0; q < this.lo.length; q++) { const s = this.state(q); if (s === 1) o++; else if (s === 0) f++; } return { occ: o, free: f, known: (o + f) / this.lo.length }; }
  toPGM() {                                         // map_saver format: 0 = occupied, 254 = free, 205 = unknown, rows top-down
    const header = `P5\n# CREATOR: ackermann_bot web twin ${this.res.toFixed(3)} m/pix\n${this.w} ${this.h}\n255\n`;
    const body = new Uint8Array(this.w * this.h);
    for (let j = 0; j < this.h; j++) for (let i = 0; i < this.w; i++) {
      const s = this.state(j * this.w + i);
      body[(this.h - 1 - j) * this.w + i] = s === 1 ? 0 : s === 0 ? 254 : 205;
    }
    const hb = new TextEncoder().encode(header), out = new Uint8Array(hb.length + body.length);
    out.set(hb); out.set(body, hb.length); return out;
  }
  yaml(name) { return `image: ${name}.pgm\nmode: trinary\nresolution: ${this.res}\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n`; }
}

// ── planner: A* on the inflated map (unknown = traversable, like allow_unknown) ──
export function planPath(grid, start, goal, inflate = 0.13) {
  const { w, h, res } = grid, R = Math.ceil(inflate / res);
  const blocked = new Uint8Array(w * h);
  for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) if (grid.state(j * w + i) === 1)
    for (let dj = -R; dj <= R; dj++) for (let di = -R; di <= R; di++) {
      if (di * di + dj * dj > R * R) continue;
      const a = i + di, b = j + dj; if (a >= 0 && b >= 0 && a < w && b < h) blocked[b * w + a] = 1;
    }
  for (let i = 0; i < w; i++) { blocked[i] = 1; blocked[(h - 1) * w + i] = 1; }
  for (let j = 0; j < h; j++) { blocked[j * w] = 1; blocked[j * w + w - 1] = 1; }
  const s = [Math.floor(start.x / res), Math.floor(start.y / res)], g = [Math.floor(goal.x / res), Math.floor(goal.y / res)];
  const gi = g[1] * w + g[0];
  if (g[0] < 0 || g[1] < 0 || g[0] >= w || g[1] >= h || blocked[gi] || grid.state(gi) !== 0) return null;   // goal must be mapped free space
  const si = s[1] * w + s[0];
  const gs = new Float32Array(w * h).fill(Infinity), came = new Int32Array(w * h).fill(-1), closed = new Uint8Array(w * h);
  gs[si] = 0;
  const heap = [[0, si]];
  const push = (f, q) => { heap.push([f, q]); let c = heap.length - 1; while (c > 0) { const p = (c - 1) >> 1; if (heap[p][0] <= heap[c][0]) break; [heap[p], heap[c]] = [heap[c], heap[p]]; c = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let c = 0; for (;;) { const l = 2 * c + 1, r = l + 1; let m = c; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === c) break; [heap[m], heap[c]] = [heap[c], heap[m]]; c = m; } } return top; };
  const N = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, 1.414], [1, -1, 1.414], [-1, 1, 1.414], [-1, -1, 1.414]];
  let found = false, iter = 0;
  while (heap.length && iter++ < 200000) {
    const [, q] = pop();
    if (closed[q]) continue; closed[q] = 1;
    if (q === gi) { found = true; break; }
    const qi = q % w, qj = (q / w) | 0;
    for (const [di, dj, c] of N) {
      const a = qi + di, b = qj + dj; if (a < 0 || b < 0 || a >= w || b >= h) continue;
      const n = b * w + a;
      if (closed[n] || (blocked[n] && n !== si)) continue;
      if (di && dj && (blocked[qj * w + a] || blocked[b * w + qi])) continue;
      const unk = grid.state(n) === -1 ? 0.4 : 0;
      const ng = gs[q] + c + unk;
      if (ng < gs[n]) { gs[n] = ng; came[n] = q; push(ng + Math.hypot(a - g[0], b - g[1]), n); }
    }
  }
  if (!found) return null;
  let pts = [];
  for (let q = gi; q !== -1; q = came[q]) pts.push([(q % w + 0.5) * res, (((q / w) | 0) + 0.5) * res]);
  pts.reverse();
  // string-pulling: keep a point only when the straight line to the next is not clear
  const clear = (a, b) => { const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / (res / 2)); for (let k = 0; k <= n; k++) { const x = a[0] + (b[0] - a[0]) * k / n, y = a[1] + (b[1] - a[1]) * k / n; const i = Math.floor(x / res), j = Math.floor(y / res); if (blocked[j * w + i]) return false; } return true; };
  const out = [pts[0]];
  let k = 0;
  while (k < pts.length - 1) { let m = pts.length - 1; while (m > k + 1 && !clear(pts[k], pts[m])) m--; out.push(pts[m]); k = m; }
  // densify for the follower
  const dense = [];
  for (let i = 0; i < out.length - 1; i++) { const a = out[i], b = out[i + 1], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05)); for (let t = 0; t < n; t++) dense.push([a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n]); }
  dense.push(out[out.length - 1]);
  dense[0] = [start.x, start.y];
  return dense;
}

// ── follower: regulated pure pursuit with a reverse manoeuvre for goals behind ──
export class PurePursuit {
  constructor() { this.path = null; this.idx = 0; this.reverseUntil = 0; this.backupUntil = 0; this.backupV = 0; this.lastV = 0; this.lookahead = 0.28; }
  setPath(p) { this.path = p; this.idx = 0; this.reverseUntil = 0; }
  command(pose, t, bumped = false) {
    if (!this.path) return { v: 0, w: 0, done: false };
    // recovery (like Nav2's BackUp behaviour): touching something -> drive straight the other way
    if (bumped && t >= this.backupUntil) { this.backupUntil = t + 0.9; this.backupV = this.lastV >= 0 ? -0.15 : 0.15; this.reverseUntil = 0; this.idx = 0; }
    if (t < this.backupUntil) return { v: this.backupV, w: 0, done: false, recovering: true };
    const P = this.path, goal = P[P.length - 1];
    const dg = Math.hypot(goal[0] - pose.x, goal[1] - pose.y);
    if (dg < 0.1) { this.path = null; return { v: 0, w: 0, done: true }; }
    while (this.idx < P.length - 1 && Math.hypot(P[this.idx][0] - pose.x, P[this.idx][1] - pose.y) < this.lookahead) this.idx++;
    const tx = P[this.idx][0], ty = P[this.idx][1];
    const alpha = wrap(Math.atan2(ty - pose.y, tx - pose.x) - pose.yaw);
    if (t < this.reverseUntil || Math.abs(alpha) > 1.75) {
      // target behind: back up with opposite lock to swing the nose round (3-point turn)
      if (t >= this.reverseUntil) this.reverseUntil = t + 1.4;
      const v = -0.16; this.lastV = v;
      return { v, w: v * Math.tan(-Math.sign(alpha) * GEOM.max_steer) / GEOM.wheelbase, done: false };
    }
    const ld = Math.max(0.12, Math.hypot(tx - pose.x, ty - pose.y));
    const kappa = 2 * Math.sin(alpha) / ld;
    let v = GEOM.max_speed * 0.7;
    v *= clamp(1 - Math.abs(kappa) * 0.12, 0.35, 1);                 // regulate on curvature
    v *= clamp(dg / 0.35, 0.35, 1);                                   // slow on approach
    this.lastV = v;
    return { v, w: v * kappa, done: false };
  }
}

// ── demo patterns (demo_drive.py: figure8 | slalom | square | reverse_park) ──
export function patternCmd(name, t) {
  const v = 0.22;
  if (name === 'figure8') { const R = 0.45, T = 2 * Math.PI * R / v; return { v, w: (Math.floor(t / T) % 2 ? -1 : 1) * v / R }; }
  if (name === 'slalom') return { v, w: 1.3 * Math.sin(t * 1.4) };
  if (name === 'square') { const leg = 4.5, turn = (Math.PI / 2) / (v * Math.tan(GEOM.max_steer) / GEOM.wheelbase); const p = t % (leg + turn); return { v, w: p < leg ? 0 : v * Math.tan(GEOM.max_steer) / GEOM.wheelbase }; }
  if (name === 'reverse_park') {
    const seq = [[2.5, 0.2, 0], [1.8, -0.15, 1], [1.8, -0.15, -1], [1.5, 0.15, 0], [1.0, 0, 0]];
    let acc = 0, total = seq.reduce((a, s) => a + s[0], 0), p = t % total;
    for (const [d, sv, st] of seq) { if (p < acc + d) return { v: sv, w: sv * Math.tan(st * GEOM.max_steer) / GEOM.wheelbase }; acc += d; }
  }
  return { v: 0, w: 0 };
}
