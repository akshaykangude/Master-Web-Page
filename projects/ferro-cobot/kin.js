// FERRO 6-DOF cobot — kinematics core (no rendering dependencies).
// Geometry, limits and named poses mirror ferro_description (kinematics.yaml,
// joint_limits.yaml) and ferro_moveit_config (SRDF group states).
// Zero pose = arm straight up. Units: metres, radians.

export const JOINTS = [
  { name: 'joint_1', xyz: [0, 0, 0.16265], axis: 2 }, // base mount face -> J2 axis height
  { name: 'joint_2', xyz: [0, 0, 0],       axis: 1 },
  { name: 'joint_3', xyz: [0, 0, 0.595],   axis: 1 }, // upper arm
  { name: 'joint_4', xyz: [0, 0, 0.5715],  axis: 1 }, // forearm
  { name: 'joint_5', xyz: [0, 0.1315, 0],  axis: 2 }, // wrist side offset (d4)
  { name: 'joint_6', xyz: [0, 0, 0.115],   axis: 1 }, // d5
];
export const FLANGE_XYZ = [0, 0.1145, 0];            // d6, flange rpy = (-pi/2, 0, 0)
export const TOOL_LEN = 0.0;                          // TCP = flange face

const TWO_PI = 2 * Math.PI;
export const LIMITS = [
  [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI], [-2.7925, 2.7925],
  [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI],
];
export const VMAX = [2.0944, 2.0944, 2.0944, 3.1416, 3.1416, 3.1416]; // rad/s
export const AMAX = [3.0, 3.0, 3.0, 5.0, 5.0, 5.0];                   // rad/s^2

export const POSES = {
  zero:     [0, 0, 0, 0, 0, 0],
  ready:    [0, -0.17, 2.06, -0.31, -1.5708, 0],
  pick_low: [0, 0.08, 2.18, -0.68, -1.5708, 0],
};

// CAN layout (ferro_driver.yaml): CAN1 nodes 1-3, CAN2 nodes 4-6, gear 101, 17-bit encoder
export const CAN = { ENC: 131072, RATIO: 101 };
export const countsPerRad = CAN.ENC * CAN.RATIO / TWO_PI;

// ── 4x4 row-major matrix helpers ─────────────────────────────
export function ident() { return [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]; }
export function mul(a, b) {
  const r = new Array(16);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += a[i*4+k] * b[k*4+j];
      r[i*4+j] = s;
    }
  return r;
}
function trans(x, y, z) { return [1,0,0,x, 0,1,0,y, 0,0,1,z, 0,0,0,1]; }
function rotAxis(axis, t) {
  const c = Math.cos(t), s = Math.sin(t);
  if (axis === 0) return [1,0,0,0, 0,c,-s,0, 0,s,c,0, 0,0,0,1];
  if (axis === 1) return [c,0,s,0, 0,1,0,0, -s,0,c,0, 0,0,0,1];
  return [c,-s,0,0, s,c,0,0, 0,0,1,0, 0,0,0,1];
}
export const pos = (T) => [T[3], T[7], T[11]];
export const col = (T, j) => [T[j], T[4+j], T[8+j]];
export function rot3(T) { return [T[0],T[1],T[2], T[4],T[5],T[6], T[8],T[9],T[10]]; }

// ── Forward kinematics ───────────────────────────────────────
// Returns { joints: [T of each joint frame after rotation], flange: T, tcp: T }
export function fk(q) {
  let T = ident();
  const joints = [];
  for (let i = 0; i < 6; i++) {
    const J = JOINTS[i];
    T = mul(T, trans(J.xyz[0], J.xyz[1], J.xyz[2]));
    T = mul(T, rotAxis(J.axis, q[i]));
    joints.push(T);
  }
  let F = mul(T, trans(FLANGE_XYZ[0], FLANGE_XYZ[1], FLANGE_XYZ[2]));
  F = mul(F, rotAxis(0, -Math.PI / 2));
  const tcp = TOOL_LEN ? mul(F, trans(0, 0, TOOL_LEN)) : F;
  return { joints, flange: F, tcp };
}

// ── Rotations: ROS fixed-axis RPY  R = Rz(yaw) Ry(pitch) Rx(roll) ───
export function rpyToR(r, p, y) {
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr,
          sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr,
          -sp,   cp*sr,            cp*cr];
}
export function rToRpy(R) {
  const sp = -R[6];
  if (Math.abs(sp) > 0.999999) {                  // gimbal lock: put everything in yaw
    const p = Math.sign(sp) * Math.PI / 2;
    const y = Math.atan2(-R[1], R[4]);
    return [0, p, y];
  }
  return [Math.atan2(R[7], R[8]), Math.asin(sp), Math.atan2(R[3], R[0])];
}
function mat3mul(a, b) {
  const r = new Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
    r[i*3+j] = a[i*3]*b[j] + a[i*3+1]*b[3+j] + a[i*3+2]*b[6+j];
  return r;
}
const transpose3 = (a) => [a[0],a[3],a[6], a[1],a[4],a[7], a[2],a[5],a[8]];

// axis*angle vector of rotation R (log map), robust near pi
export function logR(R) {
  const tr = R[0] + R[4] + R[8];
  const c = Math.min(1, Math.max(-1, (tr - 1) / 2));
  const th = Math.acos(c);
  if (th < 1e-9) return [0, 0, 0];
  if (Math.PI - th < 1e-4) {
    // near pi: axis from diagonal
    const xx = Math.sqrt(Math.max(0, (R[0] + 1) / 2)), yy = Math.sqrt(Math.max(0, (R[4] + 1) / 2)), zz = Math.sqrt(Math.max(0, (R[8] + 1) / 2));
    let ax;
    if (xx >= yy && xx >= zz) ax = [xx, R[1] / (2*xx), R[2] / (2*xx)];
    else if (yy >= zz) ax = [R[1] / (2*yy), yy, R[5] / (2*yy)];
    else ax = [R[2] / (2*zz), R[5] / (2*zz), zz];
    const n = Math.hypot(ax[0], ax[1], ax[2]);
    return [ax[0]/n*th, ax[1]/n*th, ax[2]/n*th];
  }
  const k = th / (2 * Math.sin(th));
  return [(R[7] - R[5]) * k, (R[2] - R[6]) * k, (R[3] - R[1]) * k];
}
export function rotErr(Rtarget, Rcur) { return logR(mat3mul(Rtarget, transpose3(Rcur))); }

// ── Quaternions (for Cartesian interpolation) ────────────────
export function rToQuat(R) {
  const t = R[0] + R[4] + R[8];
  let w, x, y, z;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s/4; x = (R[7]-R[5])/s; y = (R[2]-R[6])/s; z = (R[3]-R[1])/s; }
  else if (R[0] > R[4] && R[0] > R[8]) { const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2; w = (R[7]-R[5])/s; x = s/4; y = (R[1]+R[3])/s; z = (R[2]+R[6])/s; }
  else if (R[4] > R[8]) { const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2; w = (R[2]-R[6])/s; x = (R[1]+R[3])/s; y = s/4; z = (R[5]+R[7])/s; }
  else { const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2; w = (R[3]-R[1])/s; x = (R[2]+R[6])/s; y = (R[5]+R[7])/s; z = s/4; }
  return [w, x, y, z];
}
export function quatToR([w, x, y, z]) {
  return [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y),
          2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x),
          2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
}
export function slerp(a, b, t) {
  let d = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
  if (d < 0) { b = b.map(v => -v); d = -d; }
  if (d > 0.9995) {
    const r = a.map((v, i) => v + t * (b[i] - v)); const n = Math.hypot(...r); return r.map(v => v / n);
  }
  const th = Math.acos(d), s = Math.sin(th);
  const wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
  return a.map((v, i) => wa * v + wb * b[i]);
}

// ── Jacobian (geometric, at the TCP) ─────────────────────────
export function jacobian(q, f = fk(q)) {
  const pe = pos(f.tcp);
  const J = [[], [], [], [], [], []];
  for (let i = 0; i < 6; i++) {
    const Ti = f.joints[i], z = col(Ti, JOINTS[i].axis), p = pos(Ti);
    const d = [pe[0]-p[0], pe[1]-p[1], pe[2]-p[2]];
    const v = [z[1]*d[2]-z[2]*d[1], z[2]*d[0]-z[0]*d[2], z[0]*d[1]-z[1]*d[0]];
    J[0][i] = v[0]; J[1][i] = v[1]; J[2][i] = v[2];
    J[3][i] = z[0]; J[4][i] = z[1]; J[5][i] = z[2];
  }
  return J;
}
function solve6(A, b) {               // Gaussian elimination with partial pivoting
  const n = 6, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c];
    if (Math.abs(d) < 1e-14) return null;
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / d;
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}
function det6(A) {
  const M = A.map(r => r.slice()); let det = 1;
  for (let c = 0; c < 6; c++) {
    let p = c;
    for (let r = c + 1; r < 6; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-15) return 0;
    if (p !== c) { [M[c], M[p]] = [M[p], M[c]]; det = -det; }
    det *= M[c][c];
    for (let r = c + 1; r < 6; r++) { const f = M[r][c] / M[c][c]; for (let k = c; k < 6; k++) M[r][k] -= f * M[c][k]; }
  }
  return det;
}
// Yoshikawa manipulability sqrt(det(J J^T)) = |det J| for a square Jacobian
export function manipulability(q) { return Math.abs(det6(jacobian(q))); }

// ── Inverse kinematics: damped least squares, multi-seed ─────
export const clampJ = (q) => q.map((v, i) => Math.min(LIMITS[i][1], Math.max(LIMITS[i][0], v)));
function wrapNear(v, ref, i) {        // choose v ± 2πk closest to ref that is inside the limits
  let best = v, bd = Infinity;
  for (let k = -2; k <= 2; k++) {
    const c = v + k * TWO_PI;
    if (c < LIMITS[i][0] - 1e-9 || c > LIMITS[i][1] + 1e-9) continue;
    const d = Math.abs(c - ref);
    if (d < bd) { bd = d; best = c; }
  }
  return best;
}
function dlsSolve(pT, RT, seed, iters = 250) {
  let q = seed.slice();
  for (let it = 0; it < iters; it++) {
    const f = fk(q), pe = pos(f.tcp);
    const ep = [pT[0]-pe[0], pT[1]-pe[1], pT[2]-pe[2]];
    const ew = rotErr(RT, rot3(f.tcp));
    const pn = Math.hypot(...ep), wn = Math.hypot(...ew);
    if (pn < 1e-5 && wn < 1e-4) return { q, pos: pn, rot: wn, ok: true };
    // limit the task-space step so DLS stays well behaved far from the goal
    const sp = Math.min(1, 0.15 / Math.max(pn, 1e-12)), sw = Math.min(1, 0.4 / Math.max(wn, 1e-12));
    const e = [ep[0]*sp, ep[1]*sp, ep[2]*sp, ew[0]*sw, ew[1]*sw, ew[2]*sw];
    const J = jacobian(q, f);
    const lam2 = 0.0025;
    const JJt = [];
    for (let r = 0; r < 6; r++) { JJt.push([]); for (let c = 0; c < 6; c++) { let s = 0; for (let k = 0; k < 6; k++) s += J[r][k] * J[c][k]; JJt[r][c] = s + (r === c ? lam2 : 0); } }
    const y = solve6(JJt, e);
    if (!y) break;
    for (let k = 0; k < 6; k++) { let s = 0; for (let r = 0; r < 6; r++) s += J[r][k] * y[r]; q[k] += s; }
    q = clampJ(q);
  }
  const f = fk(q), pe = pos(f.tcp);
  const pn = Math.hypot(pT[0]-pe[0], pT[1]-pe[1], pT[2]-pe[2]), wn = Math.hypot(...rotErr(RT, rot3(f.tcp)));
  return { q, pos: pn, rot: wn, ok: pn < 1e-3 && wn < 0.0087 };   // 1 mm, 0.5°
}
// Deterministic pseudo-random seeds so results are reproducible
function lcg(seed) { let s = seed >>> 0; return () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296); }

export function ik(pT, RT, seed, { requireCollisionFree = true } = {}) {
  const seeds = [seed.slice(), POSES.ready.slice(), POSES.pick_low.slice()];
  const rnd = lcg(12345);
  for (let i = 0; i < 12; i++) seeds.push(seed.map((v, j) => LIMITS[j][0] / 2 + rnd() * (LIMITS[j][1] - LIMITS[j][0]) / 2));
  let best = null, bestCost = Infinity, closestFail = null;
  for (const s of seeds) {
    const r = dlsSolve(pT, RT, s);
    if (!r.ok) { if (!closestFail || r.pos < closestFail.pos) closestFail = r; continue; }
    const q = r.q.map((v, i) => wrapNear(v, seed[i], i));
    if (requireCollisionFree && (checkCollision(q).hit)) continue;
    const cost = q.reduce((a, v, i) => a + (i < 3 ? 2 : 1) * Math.abs(v - seed[i]), 0);
    if (cost < bestCost) { bestCost = cost; best = { ...r, q }; }
    if (s === seeds[0] && cost < 0.5) break;          // the current-pose seed converged nearby: done
  }
  if (best) return { ok: true, q: best.q, pos: best.pos, rot: best.rot };
  return { ok: false, q: null, reason: closestFail && closestFail.pos < 1e-3 ? 'only colliding solutions' : 'target out of reach' };
}

// ── Self-collision + floor check (capsules) ──────────────────
export function segDist(p1, q1, p2, q2) {
  const d1 = [q1[0]-p1[0], q1[1]-p1[1], q1[2]-p1[2]], d2 = [q2[0]-p2[0], q2[1]-p2[1], q2[2]-p2[2]];
  const r = [p1[0]-p2[0], p1[1]-p2[1], p1[2]-p2[2]];
  const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
  let s, t;
  if (a <= 1e-12 && e <= 1e-12) { s = t = 0; }
  else if (a <= 1e-12) { s = 0; t = Math.min(1, Math.max(0, f / e)); }
  else {
    const c = dot(d1, r);
    if (e <= 1e-12) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
    else {
      const b = dot(d1, d2), den = a*e - b*b;
      s = den > 1e-12 ? Math.min(1, Math.max(0, (b*f - c*e) / den)) : 0;
      t = (b*s + f) / e;
      if (t < 0) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
      else if (t > 1) { t = 1; s = Math.min(1, Math.max(0, (b - c) / a)); }
    }
  }
  const c1 = [p1[0]+d1[0]*s, p1[1]+d1[1]*s, p1[2]+d1[2]*s], c2 = [p2[0]+d2[0]*t, p2[1]+d2[1]*t, p2[2]+d2[2]*t];
  return Math.hypot(c1[0]-c2[0], c1[1]-c2[1], c1[2]-c2[2]);
}
export const LINK_NAMES = ['base', 'upper arm', 'forearm', 'wrist 1', 'wrist 2', 'wrist 3'];
export function capsules(q, f = fk(q)) {
  const P = f.joints.map(pos), F = pos(f.flange);
  const zF = col(f.flange, 2);
  const tip = [F[0] + zF[0]*0.03, F[1] + zF[1]*0.03, F[2] + zF[2]*0.03];
  return [
    { a: [0, 0, 0], b: [0, 0, 0.16265], r: 0.08 },  // base
    { a: P[1], b: P[2], r: 0.06 },                    // upper arm   J2 -> J3
    { a: P[2], b: P[3], r: 0.05 },                    // forearm     J3 -> J4
    { a: P[3], b: P[4], r: 0.045 },                   // wrist 1     J4 -> J5
    { a: P[4], b: P[5], r: 0.045 },                   // wrist 2     J5 -> J6
    { a: P[5], b: tip,  r: 0.045 },                   // wrist 3     J6 -> flange (+3 cm tool)
  ];
}
export const PAIRS = [[0, 2], [0, 3], [0, 4], [0, 5], [1, 3], [1, 4], [1, 5], [2, 4], [2, 5]];
export function checkCollision(q, f = fk(q)) {
  const C = capsules(q, f);
  for (const [i, j] of PAIRS) {
    const d = segDist(C[i].a, C[i].b, C[j].a, C[j].b);
    if (d < C[i].r + C[j].r) return { hit: true, kind: 'self', links: [i, j], text: `self-collision: ${LINK_NAMES[i]} ↔ ${LINK_NAMES[j]}` };
  }
  for (let i = 2; i < 6; i++) {
    const zmin = Math.min(C[i].a[2], C[i].b[2]) - C[i].r;
    if (zmin < 0) return { hit: true, kind: 'floor', links: [i], text: `${LINK_NAMES[i]} below the floor` };
  }
  return { hit: false, links: [] };
}

// ── Singularity classification (mirrors the motion guard) ────
export function singularity(q) {
  const out = [];
  if (Math.abs(Math.sin(q[4])) < 0.05) out.push('wrist (J4 ∥ J6)');
  if (Math.abs(Math.sin(q[2])) < 0.05) out.push('elbow (arm stretched)');
  const f = fk(q), w = pos(f.joints[5]);
  const p1 = pos(f.joints[0]), z1 = col(f.joints[0], 2), y1 = col(f.joints[1], 1);
  // shoulder: wrist centre lies in the plane spanned by the J1 and J2 axes
  const n = [z1[1]*y1[2]-z1[2]*y1[1], z1[2]*y1[0]-z1[0]*y1[2], z1[0]*y1[1]-z1[1]*y1[0]];
  const nn = Math.hypot(...n);
  if (nn > 1e-9) {
    const d = Math.abs(((w[0]-p1[0])*n[0] + (w[1]-p1[1])*n[1] + (w[2]-p1[2])*n[2]) / nn);
    if (d < 0.02 && Math.hypot(w[0], w[1]) < 0.02) out.push('shoulder (wrist on J1 axis)');
  }
  return out;
}

// ── Time-synchronised joint trajectories (all axes finish together) ──
export const PROFILES = {
  scurve:    { label: 'S-curve (quintic)', s: t => t*t*t*(10 - 15*t + 6*t*t), v: t => 30*t*t*(1-t)*(1-t), kv: 1.875, ka: 5.7735 },
  trapezoid: { label: 'Trapezoid (25 % ramps)', f: 0.25 },
};
function trapS(t, f) {                 // normalised trapezoid, accel fraction f
  const vp = 1 / (1 - f);
  if (t < f) return 0.5 * vp / f * t * t;
  if (t < 1 - f) return 0.5 * vp * f + vp * (t - f);
  const u = 1 - t; return 1 - 0.5 * vp / f * u * u;
}
function trapV(t, f) { const vp = 1 / (1 - f); if (t < f) return vp * t / f; if (t < 1 - f) return vp; return vp * (1 - t) / f; }
export function planJoint(q0, q1, profile = 'scurve', scale = 0.3) {
  const dq = q1.map((v, i) => v - q0[i]);
  let T = 0.2;
  for (let i = 0; i < 6; i++) {
    const d = Math.abs(dq[i]), v = VMAX[i] * scale, a = AMAX[i] * scale;
    if (d < 1e-9) continue;
    if (profile === 'trapezoid') { const f = 0.25; T = Math.max(T, d / (v * (1 - f)), Math.sqrt(d / (a * f * (1 - f)))); }
    else T = Math.max(T, 1.875 * d / v, Math.sqrt(5.7735 * d / a));
  }
  const S = profile === 'trapezoid' ? (t => trapS(t, 0.25)) : PROFILES.scurve.s;
  const V = profile === 'trapezoid' ? (t => trapV(t, 0.25)) : PROFILES.scurve.v;
  return {
    T, dq,
    at(t) {
      const u = Math.min(1, Math.max(0, t / T)), s = S(u), v = V(u) / T;
      return { q: q0.map((x, i) => x + dq[i] * s), qd: dq.map(d => d * v) };
    },
  };
}

// Linear (Cartesian) move: straight TCP line + slerped orientation, IK per sample.
export function planLinear(q0, pT, RT, profile = 'scurve', scale = 0.3) {
  const f0 = fk(q0), p0 = pos(f0.tcp), Q0 = rToQuat(rot3(f0.tcp)), Q1 = rToQuat(RT);
  const dist = Math.hypot(pT[0]-p0[0], pT[1]-p0[1], pT[2]-p0[2]);
  const ang = Math.hypot(...rotErr(RT, rot3(f0.tcp)));
  const n = Math.max(20, Math.ceil(dist / 0.004), Math.ceil(ang / 0.01));
  const path = [q0.slice()];
  let q = q0.slice();
  for (let k = 1; k <= n; k++) {
    const t = k / n;
    const p = [p0[0] + (pT[0]-p0[0]) * t, p0[1] + (pT[1]-p0[1]) * t, p0[2] + (pT[2]-p0[2]) * t];
    const R = quatToR(slerp(Q0, Q1, t));
    const r = dlsSolve(p, R, q, 60);
    if (!r.ok) return { ok: false, reason: `line leaves the workspace at ${(t*100).toFixed(0)} %` };
    const qn = r.q.map((v, i) => wrapNear(v, q[i], i));
    const jump = Math.max(...qn.map((v, i) => Math.abs(v - q[i])));
    if (jump > 0.12) return { ok: false, reason: `singularity on the line at ${(t*100).toFixed(0)} % (joint jump ${(jump*180/Math.PI).toFixed(0)}°) — use Move J` };
    const c = checkCollision(qn);
    if (c.hit) return { ok: false, reason: `${c.text} at ${(t*100).toFixed(0)} % of the line` };
    path.push(qn); q = qn;
  }
  // time-scale the path so the slowest joint respects its limits
  const vlin = 0.5 * scale;                             // m/s Cartesian cap
  let T = Math.max(0.3, 1.875 * dist / vlin, 1.875 * ang / (1.0 * scale));
  for (let i = 0; i < 6; i++) {
    let maxStep = 0;
    for (let k = 1; k < path.length; k++) maxStep = Math.max(maxStep, Math.abs(path[k][i] - path[k-1][i]));
    const vreq = maxStep * n * 1.875;                   // peak-of-S-curve estimate
    T = Math.max(T, vreq / (VMAX[i] * scale));
  }
  const S = profile === 'trapezoid' ? (t => trapS(t, 0.25)) : PROFILES.scurve.s;
  return {
    ok: true, T, path,
    at(t) {
      const u = Math.min(1, Math.max(0, t / T)), x = S(u) * n, k = Math.min(n - 1, Math.floor(x)), fr = x - k;
      const qa = path[k], qb = path[k + 1];
      const qq = qa.map((v, i) => v + (qb[i] - v) * fr);
      const dt = 1e-3, u2 = Math.min(1, Math.max(0, (t + dt) / T)), x2 = S(u2) * n, k2 = Math.min(n - 1, Math.floor(x2)), f2 = x2 - k2;
      const q2 = path[k2].map((v, i) => v + (path[k2 + 1][i] - v) * f2);
      return { q: qq, qd: q2.map((v, i) => (v - qq[i]) / dt) };
    },
  };
}

// Smallest gap between any checked capsule pair (m) and the floor gap of the moving links.
export function clearance(q, f = fk(q)) {
  const C = capsules(q, f);
  let best = { gap: Infinity, pair: null };
  for (const [i, j] of PAIRS) {
    const g = segDist(C[i].a, C[i].b, C[j].a, C[j].b) - C[i].r - C[j].r;
    if (g < best.gap) best = { gap: g, pair: [i, j] };
  }
  let floor = Infinity;
  for (let i = 2; i < 6; i++) floor = Math.min(floor, Math.min(C[i].a[2], C[i].b[2]) - C[i].r);
  return { self: best.gap, pair: best.pair, floor };
}

// First colliding sample along a planned joint motion (null if the whole path is clear).
export function pathCollision(plan, samples = 80) {
  for (let k = 1; k <= samples; k++) {
    const q = plan.at(plan.T * k / samples).q;
    const c = checkCollision(q);
    if (c.hit) return { ...c, at: k / samples };
  }
  return null;
}
