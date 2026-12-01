// Two-post lifter — controller twin.
// A line-for-line port of the control logic in lifter_mega.ino (forks, lift, limit
// switches, homing, go-to, speed learning, wiring-fault protection, lamps, link
// timeout) plus the physical machine (true fork speeds, switches, pallet).
// Pure module: no DOM, so it can be unit-tested in Node.

export const FORK_NAMES = ['Post-1 FRONT', 'Post-1 REAR', 'Post-2 FRONT', 'Post-2 REAR'];
export const TICK_MS = 20;                 // FORK_TICK_MS (50 Hz)
const HOLD_KEEP_MS = 400;
const APP_TIMEOUT_MS = 1500;
const LS_LEAVE_MS = 10000;
const LS_REARM_MS = 500;
const GOTO_TOL_MM = 0.5;
const SLOW_ZONE_MM = 15;
const ACCEL_STEP = 12;
const FORK_MMS_DEFAULT = 10;

// Final machine pin map (locked 18-11-2026) — from lifter_params.json
export const PINS = {
  top: 42, bot: 43, f1f: 51, f1b: 52, f2f: 50, f2b: 53, f3f: 46, f3b: 45, f4f: 47, f4b: 44,
  up: 22, dn: 24, pump: 68, lr: 23, lg: 25, lb: 26,
  p1: 5, d1: 4, p2: 7, d2: 6, p3: 9, d3: 8, p4: 11, d4: 10,
};
// Machine geometry (mm) — lifter_params.json "geo"
export const GEO = {
  post_gap: 2700, post_w: 250, post_h: 2400, lift_h: 1500, fork_min_h: 60, car_h: 450, car_d: 150,
  fork_closed: 500, fork_open: 1000, fork_w: 120, fork_t: 45, fork_spacing: 600,
  pal_l: 1200, pal_w: 1000, pal_h: 144,
};

export function checksum(line) {
  let x = 0;
  for (const ch of line) x ^= ch.charCodeAt(0) & 0xff;
  return x.toString(16).toUpperCase().padStart(2, '0');
}

export function defaultParams() {
  return {
    f: [0, 1, 2, 3].map(() => ({ max: 500, mms: FORK_MMS_DEFAULT, spd: 200, slow: 70, dinv: 1 })),
    homespd: 120, hydto: 60, pump: 0, hydnc: 0, forknc: 0, estopnc: 1, estopuse: 1, stroke_s: 30,
  };
}

export class Lifter {
  constructor(params = defaultParams()) {
    this.cfg = JSON.parse(JSON.stringify(params));
    // ---- physical truth (unknown to the controller) ----
    this.phys = {
      trueMms: [12.6, 15.4, 11.2, 10.6],       // real fork speeds at PWM 255 (mm/s)
      frontX: [500, 503, 497, 501],            // where each front LS actually trips (mm)
      wiredDinv: [1, 1, 1, 1],                 // motor wiring needs "invert direction" = 1
    };
    this.t = 0;                                // ms since boot
    this.x = [40, 25, 60, 15];                 // true fork positions (mm)
    this.h = 0;                                // lift height above bottom LS (mm)
    this.fk = [0, 1, 2, 3].map(() => ({
      mode: 'IDLE', dir: 0, pwm: 0, target: 0, est: 0, homed: false, tKeep: 0, app: false, master: false,
      tLast: 0, stroke: 0, strokeDir: 0, prevLimB: false, prevLimF: false,
      blkF: +1, blkB: -1, sF: false, sB: false, tRelF: -1e9, tRelB: -1e9, tOnSw: 0, clash: false,
    }));
    this.hyd = { cmd: 'S', src: '-', tStart: 0, tKeep: 0, byp: false };
    this.estopIn = false; this.estopLatched = false; this.faultLatched = false;
    this.simEstop = false;
    this.link = true; this.tAppRx = 0;
    this.pallet = { y: 0, state: 'floor' };    // y = pallet underside height (mm)
    this.events = [];
    this.learnedOut = [];
    this.warn = '';
    this.evt('Controller booted - lamp test');
  }

  evt(s) { this.events.push({ t: this.t, s }); }

  // ---------------- switches ----------------
  limF(i) { return this.x[i] >= this.phys.frontX[i] - 0.5; }
  limB(i) { return this.x[i] <= 0.5; }
  get limU() { return this.h >= this.stroke - 0.5; }
  get limD() { return this.h <= 0.5; }
  get stroke() { return GEO.lift_h; }
  limBlocks(i, d) { const f = this.fk[i]; return (this.limF(i) && f.blkF === d) || (this.limB(i) && f.blkB === d); }

  // ---------------- lift ----------------
  hydStop(why) {
    if (this.hyd.cmd !== 'S' && why) {
      this.evt(`Lift hydraulic stop: ${why}`);
      if (why === 'run timeout') this.faultLatched = true;
    }
    this.hyd.cmd = 'S'; this.hyd.src = '-';
  }
  hydCommand(d, src) {
    if (d === 'S') { this.hydStop(); return; }
    if (this.estopLatched) { this.evt('Lift rejected: E-STOP latched'); return; }
    this.faultLatched = false;
    const h = this.hyd;
    if (src === 'L' && h.byp) { this.evt('Lift: auto move not allowed with bypass ON (use hold)'); return; }
    if (d === 'U' && !h.byp && this.limU) { this.evt('Lift already at TOP'); return; }
    if (d === 'D' && !h.byp && this.limD) { this.evt('Lift already at BOTTOM'); return; }
    if (h.cmd !== d) { h.tStart = this.t; if (src === 'L') this.evt(`Lift auto ${d === 'U' ? 'UP' : 'DOWN'}`); }
    h.cmd = d; h.src = src; h.tKeep = this.t;
  }
  hydTick() {
    const h = this.hyd;
    if (h.cmd === 'S') return;
    if (this.estopLatched) { this.hydStop('E-STOP'); return; }
    if (!h.byp && h.cmd === 'U' && this.limU) { this.hydStop(); this.evt('Lift at TOP LS'); return; }
    if (!h.byp && h.cmd === 'D' && this.limD) { this.hydStop(); this.evt('Lift at BOTTOM LS'); return; }
    if (h.src === 'H' && this.t - h.tKeep > HOLD_KEEP_MS) { this.hydStop(); return; }
    if (this.t - h.tStart > this.cfg.hydto * 1000) this.hydStop('run timeout');
  }

  // ---------------- forks ----------------
  forkStop(i, why) {
    const f = this.fk[i];
    if (f.mode !== 'IDLE' && why) this.evt(`F${i + 1} stop: ${why}`);
    f.mode = 'IDLE'; f.pwm = 0; f.dir = 0; f.master = false;
  }
  stopAll(forksOnly) { for (let i = 0; i < 4; i++) this.forkStop(i); if (!forksOnly) this.hydStop(); }
  forkCanStart(i) {
    if (this.estopLatched) { this.evt(`F${i + 1} rejected: E-STOP latched`); return false; }
    this.faultLatched = false;
    return true;
  }
  forkJog(i, dir) {
    if (dir === 0) { this.forkStop(i); return; }
    if (!this.forkCanStart(i)) return;
    const f = this.fk[i];
    if (this.limBlocks(i, dir)) {
      if (this.t - (f.tSaid || -1e9) > 2000) this.evt(`F${i + 1} at ${this.limF(i) && f.blkF === dir ? 'FRONT' : 'BACK'} limit - can not jog ${dir > 0 ? 'forward' : 'back'}`);
      f.tSaid = this.t; return;
    }
    if (f.mode !== 'JOG' || f.dir !== dir) f.pwm = 0;
    Object.assign(f, { mode: 'JOG', dir, tKeep: this.t, app: true, master: false });
  }
  forkSeek(i, dir, master = false) {
    if (!this.forkCanStart(i)) return;
    const f = this.fk[i];
    if (this.limBlocks(i, dir)) {
      if (dir > 0 && this.limF(i) && f.blkF === 1) return;
      if (dir < 0 && this.limB(i) && f.blkB === -1) { f.est = 0; f.homed = true; return; }
      this.evt(`F${i + 1} blocked by a limit switch`); return;
    }
    Object.assign(f, { mode: 'SEEK', dir, pwm: 0, app: !master, master });
  }
  forkHome(i) {
    if (!this.forkCanStart(i)) return;
    const f = this.fk[i];
    if (this.limB(i) && f.blkB === -1) { f.est = 0; f.homed = true; this.evt(`F${i + 1} homed (already on back LS)`); return; }
    Object.assign(f, { mode: 'HOME', dir: -1, pwm: 0, app: true, master: false });
  }
  forkGoto(i, mm) {
    if (!this.forkCanStart(i)) return;
    const f = this.fk[i];
    if (!f.homed) { this.evt(`F${i + 1} not homed - home first`); return; }
    mm = Math.max(0, Math.min(mm, this.cfg.f[i].max));
    Object.assign(f, { target: mm, mode: 'GOTO', pwm: 0, app: true, master: false });
  }
  forkZero(i) { const f = this.fk[i]; f.est = 0; f.homed = true; this.evt(`F${i + 1} zeroed here`); }

  learned(i) {
    this.evt(`F${i + 1} speed learned: ${Math.round(this.cfg.f[i].mms * 100) / 100} mm/s @255`);
    this.learnedOut.push([i, this.cfg.f[i].mms]);
  }

  forkTick() {
    for (let i = 0; i < 4; i++) {
      const f = this.fk[i], c = this.cfg.f[i];
      const now = this.t;
      let dt = f.tLast ? (now - f.tLast) / 1000 : 0; f.tLast = now;
      if (dt > 0.2) dt = 0.2;
      const run = f.pwm / 255 * dt;
      const limF = this.limF(i), limB = this.limB(i);
      f.est += run * c.mms;
      if (f.strokeDir && run !== 0 && ((run > 0) === (f.strokeDir > 0))) f.stroke += Math.abs(run);
      else if (f.strokeDir && f.pwm !== 0) f.strokeDir = 0;
      if (!limB && f.prevLimB && f.pwm > 0) { f.strokeDir = +1; f.stroke = 0; }
      if (!limF && f.prevLimF && f.pwm < 0) { f.strokeDir = -1; f.stroke = 0; }
      if (limF && !f.prevLimF && f.strokeDir > 0 && f.stroke > 0.5) { c.mms = c.max / f.stroke; f.strokeDir = 0; this.learned(i); }
      if (limB && !f.prevLimB && f.strokeDir < 0 && f.stroke > 0.5) { c.mms = c.max / f.stroke; f.strokeDir = 0; this.learned(i); }
      if (limB) f.est = 0;
      if (limF && f.homed) f.est = c.max;
      f.est = Math.max(0, Math.min(c.max, f.est));
      if (limB && !f.prevLimB) { if (!f.homed) this.evt(`F${i + 1} homed on back LS`); f.homed = true; }
      f.prevLimB = limB; f.prevLimF = limF;

      const pos = f.est;
      let want = 0;
      switch (f.mode) {
        case 'JOG':
          if (now - f.tKeep > HOLD_KEEP_MS) { this.forkStop(i); break; }
          want = f.dir * c.spd; break;
        case 'SEEK':
          if (this.limBlocks(i, f.dir)) { const fr = limF && f.blkF === f.dir; this.forkStop(i); this.evt(`F${i + 1} reached ${fr ? 'FRONT' : 'BACK'} LS`); break; }
          want = f.dir * c.spd; break;
        case 'HOME':
          if (limB) { this.forkStop(i); f.est = 0; f.homed = true; this.evt(`F${i + 1} homed`); break; }
          want = -this.cfg.homespd; break;
        case 'GOTO': {
          const err = f.target - pos;
          if (Math.abs(err) <= GOTO_TOL_MM) { this.forkStop(i); this.evt(`F${i + 1} at ${Math.round(f.target)} mm`); break; }
          const k = Math.min(1, Math.abs(err) / SLOW_ZONE_MM);
          const s = c.slow + Math.round((c.spd - c.slow) * k);
          want = err > 0 ? s : -s; break;
        }
        default: break;
      }
      if (want !== 0 && this.limBlocks(i, want > 0 ? 1 : -1)) {
        const front = limF && f.blkF === (want > 0 ? 1 : -1);
        want = 0; if (f.mode !== 'IDLE') this.forkStop(i, f.mode === 'SEEK' ? null : (front ? 'FRONT LS' : 'BACK LS'));
      }
      if (want > 0 && f.homed && pos >= c.max && f.mode !== 'SEEK' && !(limF && f.blkF !== 1)) { want = 0; this.forkStop(i, 'soft max travel'); }
      if (this.estopLatched) { if (f.mode !== 'IDLE') this.forkStop(i, 'E-STOP'); want = 0; }
      if (want === 0) f.pwm = 0;
      else if (f.pwm !== 0 && ((want > 0) !== (f.pwm > 0))) f.pwm = 0;
      else { let d = want - f.pwm; d = Math.max(-ACCEL_STEP, Math.min(ACCEL_STEP, d)); f.pwm += d; }
    }
  }

  // second safety layer — runs every pass, straight from the switches
  motorsApply() {
    for (let i = 0; i < 4; i++) {
      const f = this.fk[i], now = this.t;
      const limF = this.limF(i), limB = this.limB(i);
      const run = f.pwm > 0 ? 1 : f.pwm < 0 ? -1 : 0;
      if (!limF && f.sF) f.tRelF = now;
      if (!limB && f.sB) f.tRelB = now;
      if (limF && !f.sF && run && f.blkF !== run && now - f.tRelF > LS_REARM_MS) {
        f.blkF = run; this.faultLatched = true;
        this.evt(`F${i + 1} ran ${run > 0 ? 'FWD' : 'BACK'} into FRONT LS! Set Invert dir or swap F${i + 1}f/F${i + 1}b pins`);
      }
      if (limB && !f.sB && run && f.blkB !== run && now - f.tRelB > LS_REARM_MS) {
        f.blkB = run; this.faultLatched = true;
        this.evt(`F${i + 1} ran ${run > 0 ? 'FWD' : 'BACK'} into BACK LS! Set Invert dir or swap F${i + 1}f/F${i + 1}b pins`);
      }
      if (run && (limF || limB)) {
        if (!f.tOnSw) f.tOnSw = now || 1;
        else if (now - f.tOnSw > LS_LEAVE_MS) {
          if (limF) f.blkF = run; else f.blkB = run;
          this.faultLatched = true; f.tOnSw = 0;
          this.evt(`F${i + 1} ${limF ? 'FRONT' : 'BACK'} LS not released - pushing into it! Set Invert dir or swap F${i + 1}f/F${i + 1}b`);
        }
      } else f.tOnSw = 0;
      if (!limF) f.blkF = +1;
      if (!limB) f.blkB = -1;
      f.sF = limF; f.sB = limB;
      let v = f.pwm;
      if (v !== 0 && this.limBlocks(i, v > 0 ? 1 : -1)) v = 0;
      if (this.estopLatched) v = 0;
      f.out = v;                                            // what the Cytron actually gets (before inversion)
    }
  }

  // ---------------- physics + pallet ----------------
  forkY() { return GEO.fork_min_h + this.h; }               // fork underside height
  engaged(i) { return this.x[i] >= GEO.xf_engage; }
  physics(dt) {
    // lift: one hydraulic unit, speed from the stroke time
    const v = this.stroke / this.cfg.stroke_s;
    if (this.hyd.cmd === 'U') this.h += v * dt;
    if (this.hyd.cmd === 'D') this.h -= v * dt;
    this.h = Math.max(-0.03 * this.stroke, Math.min(1.03 * this.stroke, this.h));
    // forks: physical direction depends on how the motor is wired vs. the invert setting
    const fy = this.forkY();
    const P = GEO, deckBot = P.pal_h - 22;
    for (let i = 0; i < 4; i++) {
      const f = this.fk[i];
      const sign = this.cfg.f[i].dinv === this.phys.wiredDinv[i] ? 1 : -1;
      let dx = Math.sign(f.out || 0) * sign * Math.abs(f.out || 0) / 255 * this.phys.trueMms[i] * dt;
      // clearance: a fork entering the pallet at the wrong height hits it and stalls
      f.clash = false;
      if (dx > 0 && this.pallet.state !== 'carried') {
        const py = this.pallet.y, nx = this.x[i] + dx;
        const inPallet = nx > GEO.x_pallet_edge;
        const hitsDeck = (fy < py + 22) || (fy + P.fork_t > py + deckBot && fy < py + P.pal_h);
        if (inPallet && hitsDeck && py < 5) {
          dx = Math.max(0, GEO.x_pallet_edge - this.x[i]);
          f.clash = true;
          if (this.t - (f.tClash || -1e9) > 3000) this.evt(`F${i + 1} blocked by the pallet - lower the lift to the bottom before closing in`);
          f.tClash = this.t;
        }
      }
      this.x[i] = Math.max(-3, Math.min(this.phys.frontX[i] + 3, this.x[i] + dx));
    }
    // pallet
    const all = [0, 1, 2, 3].every((i) => this.engaged(i));
    const contact = fy + P.fork_t - deckBot;                 // >0: forks pushing on the top deck
    if (this.pallet.state === 'carried') {
      if (!all) {
        this.pallet.state = 'dropped';
        this.faultLatched = true;
        this.evt('PALLET DROPPED - a fork left the pallet while it was lifted');
      } else {
        this.pallet.y = Math.max(0, contact);
        if (this.pallet.y <= 0) { this.pallet.state = 'floor'; this.pallet.y = 0; }
      }
    } else if (this.pallet.state === 'dropped') {
      this.pallet.y = Math.max(0, this.pallet.y - 2000 * dt);
      if (this.pallet.y <= 0) { this.pallet.state = 'floor'; this.pallet.y = 0; }
    } else if (contact > 0 && this.pallet.y === 0) {
      if (all) { this.pallet.state = 'carried'; this.pallet.y = contact; this.evt('Pallet lifted on all 4 forks'); }
      else if ([0, 1, 2, 3].some((i) => this.x[i] > GEO.x_pallet_edge) && this.t - (this.tTilt || -1e9) > 4000) {
        this.tTilt = this.t;
        this.evt(`Only ${[0, 1, 2, 3].filter((i) => this.engaged(i)).length} of 4 forks engaged - pallet not lifted`);
      }
    }
  }

  // ---------------- link, e-stop, lamps ----------------
  ping() { this.tAppRx = this.t; }
  linkTick() {
    this.estopIn = !!this.cfg.estopuse && this.simEstop;
    if (this.estopIn && !this.estopLatched) { this.estopLatched = true; this.stopAll(); this.evt('E-STOP pressed - everything stopped'); }
    if (this.link && this.t - this.tAppRx > APP_TIMEOUT_MS) {
      this.link = false;
      const moving = this.hyd.cmd !== 'S' || this.fk.some((f) => f.app && f.mode !== 'IDLE');
      for (let i = 0; i < 4; i++) if (this.fk[i].app) this.forkStop(i);
      this.hydStop();
      if (this.hyd.byp) { this.hyd.byp = false; this.evt('Bypass OFF (app link lost)'); }
      if (moving) { this.faultLatched = true; this.evt('App link lost while moving - everything the app started was stopped'); }
      else this.evt('App link lost');
    } else if (!this.link && this.t - this.tAppRx <= APP_TIMEOUT_MS) { this.link = true; this.evt('App link OK'); }
  }
  moving() { return this.hyd.cmd !== 'S' || this.fk.some((f) => f.pwm !== 0); }
  lamps() {
    if (this.t < 1000) return { r: true, g: true, b: true };
    const r = this.estopLatched || this.faultLatched || this.hyd.byp;
    const b = this.moving();
    return { r, g: !r && !b, b };
  }
  tryReset() {
    if (this.estopIn) { this.evt('Reset refused: E-stop input still active'); return; }
    this.estopLatched = false; this.faultLatched = false;
    for (const f of this.fk) { f.blkF = +1; f.blkB = -1; }
    this.evt('RESET: E-stop and faults cleared');
  }

  // ---------------- protocol (same command set as the real Mega) ----------------
  forks(sel) {
    if (sel === 'A' || sel === 'ALL') return [0, 1, 2, 3];
    if (sel === 'P1') return [0, 1];
    if (sel === 'P2') return [2, 3];
    const n = parseInt(sel, 10);
    return n >= 1 && n <= 4 ? [n - 1] : [];
  }
  handle(line) {
    const m = line.match(/^(.*) \*([0-9A-F]{2})$/);
    if (!m || checksum(m[1]) !== m[2]) { this.evt(`bad checksum - line dropped: ${line}`); return false; }
    const p = m[1].trim().split(/\s+/), cmd = p[0];
    this.ping();
    switch (cmd) {
      case 'PING': break;
      case 'STOP': this.stopAll(); this.evt('STOP ALL'); break;
      case 'RESET': this.tryReset(); break;
      case 'HYD': this.hydCommand(p[2], p[3] || 'H'); break;
      case 'BYP': this.hyd.byp = p[2] === '1'; if (!this.hyd.byp && this.hyd.src === 'H') this.hydStop(); this.evt(`Lift limit bypass ${this.hyd.byp ? 'ON - hold-to-run only' : 'OFF'}`); break;
      case 'JOG': for (const i of this.forks(p[1])) this.forkJog(i, p[2] === 'F' ? 1 : p[2] === 'B' ? -1 : 0); break;
      case 'SEEK': for (const i of this.forks(p[1])) this.forkSeek(i, p[2] === 'F' ? 1 : -1); break;
      case 'MASTER': for (const i of [0, 1, 2, 3]) { if (p[1] === 'S') { if (this.fk[i].master) this.forkStop(i); } else this.forkSeek(i, p[1] === 'F' ? 1 : -1, true); } break;
      case 'HOME': for (const i of this.forks(p[1])) this.forkHome(i); break;
      case 'GOTO': for (const i of this.forks(p[1])) this.forkGoto(i, parseFloat(p[2])); break;
      case 'FSTOP': for (const i of this.forks(p[1])) this.forkStop(i); break;
      case 'ZERO': for (const i of this.forks(p[1])) this.forkZero(i); break;
      case 'SET': this.set(p[1], parseFloat(p[2])); break;
      default: this.evt(`unknown command: ${cmd}`); return false;
    }
    return true;
  }
  set(key, v) {
    if (!Number.isFinite(v)) return;
    const m = key.match(/^f([1-4])\.(max|mms|spd|slow|dinv)$/);
    if (m) {
      const c = this.cfg.f[+m[1] - 1];
      if (m[2] === 'dinv') c.dinv = v ? 1 : 0;
      else if (m[2] === 'spd' || m[2] === 'slow') c[m[2]] = Math.max(0, Math.min(255, Math.round(v)));
      else c[m[2]] = Math.max(1, v);
      return;
    }
    if (key in this.cfg && key !== 'f') this.cfg[key] = v;
  }

  // ---------------- one 20 ms controller tick ----------------
  step(dtMs = TICK_MS) {
    this.t += dtMs;
    this.linkTick();
    this.hydTick();
    this.forkTick();
    this.motorsApply();
    this.physics(dtMs / 1000);
  }
  status() {
    return {
      t: this.t, h: this.h, limU: this.limU, limD: this.limD, hyd: { ...this.hyd },
      forks: this.fk.map((f, i) => ({ pos: f.est, x: this.x[i], homed: f.homed, mode: f.mode, pwm: f.pwm, limF: this.limF(i), limB: this.limB(i), clash: f.clash, target: f.target })),
      estop: this.estopLatched, fault: this.faultLatched, link: this.link, lamps: this.lamps(), pallet: { ...this.pallet },
    };
  }
}
// derived geometry used by the pallet / clearance model
GEO.xf = GEO.post_gap / 2 - GEO.car_d;                                  // fork root, from centre
GEO.x_pallet_edge = GEO.xf - GEO.fork_closed - GEO.pal_l / 2;          // fork travel where its tip meets the pallet (100 mm)
GEO.xf_engage = GEO.xf - GEO.pal_l / 2 + 50 - GEO.fork_closed;         // travel to support the pallet (150 mm) — app rule
