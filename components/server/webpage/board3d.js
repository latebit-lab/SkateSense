// SkateSense 3D board view - a small flat-shaded renderer on a 2D canvas
// (no WebGL, no libraries: the ESP32 only serves this file, all work is done
// by the browser).
//
// Orientation comes from the IMU samples with a Mahony filter (gyro
// integration, corrected towards gravity while |acc| is close to 1 g). There
// is no magnetometer, so the heading (yaw) is free and slowly drifts: "Reset"
// turns the nose back to the right.
//
// Frames: sensor (raw IMU axes), board (x = nose, y = left, z = up, from the
// calibrated up axis + the chosen nose axis) and world (z = up).

const D2R = Math.PI / 180;

// ---- Small vector / quaternion helpers (arrays; q = [w, x, y, z]) ---------
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const len = a => Math.hypot(a[0], a[1], a[2]);
const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const norm = a => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };

function qmul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
function qnormalize(q) { const l = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / l, q[1] / l, q[2] / l, q[3] / l]; }
function qaxis(axis, angle) { const s = Math.sin(angle / 2); return [Math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s]; }
function qrot(q, v) { const r = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q)); return [r[1], r[2], r[3]]; }

/** Rotation taking unit vector a onto unit vector b (shortest arc). */
function qfromTo(a, b) {
  const c = dot(a, b);
  if (c < -0.9999) {                       // opposite: any perpendicular axis
    const p = Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    return qaxis(norm(cross(a, p)), Math.PI);
  }
  const x = cross(a, b);
  return qnormalize([1 + c, x[0], x[1], x[2]]);
}

function qslerp(a, b, t) {
  let c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  if (c < 0) { b = b.map(v => -v); c = -c; }
  if (c > 0.9995) return qnormalize(a.map((v, i) => v + (b[i] - v) * t));
  const th = Math.acos(c), s = Math.sin(th);
  const ka = Math.sin((1 - t) * th) / s, kb = Math.sin(t * th) / s;
  return a.map((v, i) => v * ka + b[i] * kb);
}

function qmat(q) {   // columns = rotated unit axes
  return [qrot(q, [1, 0, 0]), qrot(q, [0, 1, 0]), qrot(q, [0, 0, 1])];
}

const AXES = { "+X": [1, 0, 0], "-X": [-1, 0, 0], "+Y": [0, 1, 0], "-Y": [0, -1, 0], "+Z": [0, 0, 1], "-Z": [0, 0, -1] };

/** The four sensor axes that can point to the nose for a given up axis. */
export function noseChoices(up) {
  const u = AXES[up] || AXES["+Z"];
  return Object.keys(AXES).filter(k => Math.abs(dot(AXES[k], u)) < 0.5);
}

// ---- Board model (board frame, metres) ------------------------------------

const DECK_L = 0.80, DECK_W = 0.205, DECK_T = 0.012;
const KICK_START = 0.27, KICK_TAN = Math.tan(20 * D2R);
const TRUCK_X = 0.178, AXLE_Z = -0.042, WHEEL_R = 0.027, WHEEL_HW = 0.016, WHEEL_Y = 0.10;
const GROUND_Z = AXLE_Z - WHEEL_R;

const COLORS = {
  grip: "#262626", notch: "#d9955f", ply: "#c9a777", bottom: "#d9955f",
  metal: "#a3a7ad", wheel: "#ece6d6",
};

function hexRgb(h) { const n = parseInt(h.slice(1), 16); return [(n >> 16) & 255, (n >> 8) & 255, n & 255]; }

function buildModel() {
  const faces = [];
  const face = (verts, color, hint) => {
    let n = cross(sub(verts[1], verts[0]), sub(verts[2], verts[0]));
    if (len(n) < 1e-9 && verts.length > 3) n = cross(sub(verts[2], verts[0]), sub(verts[3], verts[0]));
    n = norm(n);
    if (dot(n, hint) < 0) n = scale(n, -1);
    faces.push({ v: verts, n, rgb: hexRgb(color) });
  };

  // Deck: stations along x (half width h, kick height z), rounded ends.
  // Tail notch (a coloured stripe, not a geometric cutout): the nose is on
  // +X, so the stripe sits on -X, a bit inboard of the tail's own kick.
  const TAIL_NOTCH_X0 = -0.20, TAIL_NOTCH_X1 = -0.18;
  const r = DECK_W / 2, straight = DECK_L / 2 - r;
  const xs = new Set([0, 0.1, 0.2, KICK_START, TAIL_NOTCH_X0, TAIL_NOTCH_X1].flatMap(x => [x, -x]));
  for (let k = 0; k <= 7; k++) {
    const th = (k / 7) * Math.PI / 2;
    const x = straight + r * Math.sin(th);
    xs.add(+x.toFixed(5)); xs.add(-x.toFixed(5));
  }
  const st = [...xs].sort((a, b) => a - b).map(x => {
    const ax = Math.abs(x);
    const h = ax <= straight ? r : Math.sqrt(Math.max(0, r * r - (ax - straight) ** 2));
    const z = ax > KICK_START ? (ax - KICK_START) * KICK_TAN : 0;
    return { x, h, z };
  });
  const t = DECK_T / 2;
  for (let i = 0; i + 1 < st.length; i++) {
    const a = st[i], b = st[i + 1];
    const xm = (a.x + b.x) / 2;
    const notch = a.x >= TAIL_NOTCH_X0 - 1e-6 && b.x <= TAIL_NOTCH_X1 + 1e-6;
    face([[a.x, -a.h, a.z + t], [b.x, -b.h, b.z + t], [b.x, b.h, b.z + t], [a.x, a.h, a.z + t]],
         notch ? COLORS.notch : COLORS.grip, [0, 0, 1]);
    face([[a.x, -a.h, a.z - t], [b.x, -b.h, b.z - t], [b.x, b.h, b.z - t], [a.x, a.h, a.z - t]], COLORS.bottom, [0, 0, -1]);
    const out = xm - Math.max(-straight, Math.min(straight, xm));   // outward x component at the ends
    for (const s of [1, -1]) {
      face([[a.x, s * a.h, a.z - t], [b.x, s * b.h, b.z - t], [b.x, s * b.h, b.z + t], [a.x, s * a.h, a.z + t]],
           COLORS.ply, [out, s * ((a.h + b.h) / 2), 0]);
    }
  }

  const box = (c, sz, color) => {
    const [hx, hy, hz] = sz.map(v => v / 2);
    const P = (sx, sy, sz2) => [c[0] + sx * hx, c[1] + sy * hy, c[2] + sz2 * hz];
    face([P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1)], color, [1, 0, 0]);
    face([P(-1, -1, -1), P(-1, 1, -1), P(-1, 1, 1), P(-1, -1, 1)], color, [-1, 0, 0]);
    face([P(-1, 1, -1), P(1, 1, -1), P(1, 1, 1), P(-1, 1, 1)], color, [0, 1, 0]);
    face([P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1)], color, [0, -1, 0]);
    face([P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1)], color, [0, 0, 1]);
    face([P(-1, -1, -1), P(1, -1, -1), P(1, 1, -1), P(-1, 1, -1)], color, [0, 0, -1]);
  };
  const wheel = (cx, cy) => {
    const N = 12, ring = s => Array.from({ length: N }, (_, k) => {
      const a = (k / N) * 2 * Math.PI;
      return [cx + WHEEL_R * Math.cos(a), cy + s * WHEEL_HW, AXLE_Z + WHEEL_R * Math.sin(a)];
    });
    const r1 = ring(1), r2 = ring(-1);
    for (let k = 0; k < N; k++) {
      const k2 = (k + 1) % N, a = ((k + 0.5) / N) * 2 * Math.PI;
      face([r1[k], r1[k2], r2[k2], r2[k]], COLORS.wheel, [Math.cos(a), 0, Math.sin(a)]);
    }
    face(r1, COLORS.wheel, [0, 1, 0]);
    face(r2, COLORS.wheel, [0, -1, 0]);
  };
  for (const sx of [1, -1]) {
    box([sx * TRUCK_X, 0, -t - 0.006], [0.06, 0.07, 0.012], COLORS.metal);       // baseplate
    box([sx * TRUCK_X, 0, AXLE_Z + 0.007], [0.03, 0.17, 0.022], COLORS.metal);   // hanger
    for (const sy of [1, -1]) wheel(sx * TRUCK_X, sy * WHEEL_Y);
  }

  // Deck outline (for the shadow on the ground)
  const outline = [...st.map(s => [s.x, s.h, s.z]), ...st.slice().reverse().map(s => [s.x, -s.h, s.z])];
  return { faces, outline };
}

// ---- Orientation filter ----------------------------------------------------

const KP_LIVE = 1.5, KP_REPLAY = 1.0;

/** One Mahony step: q (sensor -> world), a in g, w in rad/s (sensor frame). */
function mahony(q, a, w, dt, kp) {
  const an = len(a);
  if (an > 0.8 && an < 1.2) {               // only trust the accelerometer when it measures ~gravity
    const v = qrot(qconj(q), [0, 0, 1]);      // expected gravity direction in the sensor frame
    const e = cross(scale(a, 1 / an), v);
    w = [w[0] + kp * e[0], w[1] + kp * e[1], w[2] + kp * e[2]];
  }
  const ang = len(w) * dt;
  if (ang < 1e-9) return q;
  return qnormalize(qmul(q, qaxis(scale(w, 1 / len(w)), ang)));
}

// ---- The view --------------------------------------------------------------

export class Board3D {
  constructor(canvas) {
    this.canvas = canvas;
    this.model = buildModel();
    this.accLsb = 2048; this.gyrLsb = 16.4; this.liveDt = 0.04;
    this.mount = ""; this.nose = "+X";
    this.updateFrame();

    this.q = null;                 // live orientation (sensor -> world)
    this.queue = [];               // live orientations waiting to be shown
    this.playPos = 0;
    this.heading = [1, 0, 0, 0];   // yaw correction applied to the shown orientation
    this.replay = null;            // { qs, dt, trig, seq, t, hold }
    this.speed = 0.5;
    this.camAz = -70 * D2R; this.camEl = 24 * D2R;
    this.lastFrame = 0;
    this.active = false;
    this.lastShown = null;

    this.installPointer();
    setInterval(() => this.tick(), 33);
  }

  /** Calibrated up axis ("+Z", ... or "" when not calibrated) and nose axis. */
  setAxes(mount, nose) {
    if (mount === this.mount && nose === this.nose) return;
    this.mount = mount || "";
    const choices = noseChoices(this.mount || "+Z");
    this.nose = choices.includes(nose) ? nose : choices[0];
    this.updateFrame();
    this.resetHeading();
  }

  updateFrame() {
    const U = AXES[this.mount] || AXES["+Z"], N = AXES[this.nose] || AXES["+X"];
    // board -> sensor: columns N, L = U x N, U (all unit sensor axes)
    this.bN = N; this.bL = cross(U, N); this.bU = U;
  }

  setScales(accLsb, gyrLsb, liveDt) {
    this.accLsb = accLsb || 2048; this.gyrLsb = gyrLsb || 16.4; this.liveDt = liveDt || 0.04;
  }

  rowToUnits(r) {
    return [[r[0] / this.accLsb, r[1] / this.accLsb, r[2] / this.accLsb],
            [r[3] / this.gyrLsb * D2R, r[4] / this.gyrLsb * D2R, r[5] / this.gyrLsb * D2R]];
  }

  /** Orientation from gravity alone, nose turned to world +x. */
  initialFromAcc(a) {
    let q = qfromTo(norm(a), [0, 0, 1]);
    const n = qrot(q, this.bN);
    if (Math.hypot(n[0], n[1]) > 0.2) q = qmul(qaxis([0, 0, 1], -Math.atan2(n[1], n[0])), q);
    return q;
  }

  pushLive(rows) {
    for (const r of rows) {
      const [a, w] = this.rowToUnits(r);
      this.q = this.q ? mahony(this.q, a, w, this.liveDt, KP_LIVE) : this.initialFromAcc(a);
      this.queue.push(this.q);
    }
    // Keep a little history only; batches arrive ~5x per second.
    if (this.queue.length > 60) { const drop = this.queue.length - 30; this.queue.splice(0, drop); this.playPos = Math.max(0, this.playPos - drop); }
  }

  setReplay(d, dt, trig, seq) {
    if (!d || d.length < 2) { this.replay = null; return; }
    const pre = Math.max(1, Math.min(d.length, Math.round(0.2 / dt)));
    const mean = [0, 0, 0];
    for (let i = 0; i < pre; i++) { const [a] = this.rowToUnits(d[i]); for (let k = 0; k < 3; k++) mean[k] += a[k] / pre; }
    let q = this.initialFromAcc(mean);
    const qs = [q];
    for (let i = 1; i < d.length; i++) {
      const [a, w] = this.rowToUnits(d[i]);
      q = mahony(q, a, w, dt, KP_REPLAY);
      qs.push(q);
    }
    const keep = this.replay && this.replay.seq === seq;
    this.replay = { qs, dt, trig, seq, t: keep ? this.replay.t : 0, hold: 0 };
  }

  clearReplay() { this.replay = null; }

  /** Nose back to the right (live) and the camera to its default angle. */
  resetView() {
    this.camAz = -70 * D2R; this.camEl = 24 * D2R;
    this.resetHeading();
  }

  resetHeading() {
    this.heading = [1, 0, 0, 0];
    if (!this.q) return;
    const n = qrot(this.q, this.bN);
    if (Math.hypot(n[0], n[1]) > 0.2) this.heading = qaxis([0, 0, 1], -Math.atan2(n[1], n[0]));
  }

  installPointer() {
    const c = this.canvas;
    let drag = null;
    c.addEventListener("pointerdown", ev => { drag = { x: ev.clientX, y: ev.clientY, id: ev.pointerId }; try { c.setPointerCapture(ev.pointerId); } catch (e) { /* ignore */ } });
    c.addEventListener("pointermove", ev => {
      if (!drag || ev.pointerId !== drag.id) return;
      this.camAz -= (ev.clientX - drag.x) * 0.01;
      this.camEl = Math.max(3 * D2R, Math.min(85 * D2R, this.camEl + (ev.clientY - drag.y) * 0.01));
      drag.x = ev.clientX; drag.y = ev.clientY;
    });
    const end = ev => { if (drag && ev.pointerId === drag.id) drag = null; };
    c.addEventListener("pointerup", end);
    c.addEventListener("pointercancel", end);
    c.addEventListener("dblclick", () => this.resetView());
  }

  tick() {
    const now = performance.now();
    const dt = this.lastFrame ? Math.min(0.1, (now - this.lastFrame) / 1000) : 0;
    this.lastFrame = now;
    if (!this.active) return;

    let q = null, label = "LIVE";
    const rp = this.replay;
    if (rp) {
      const dur = (rp.qs.length - 1) * rp.dt;
      if (rp.t >= dur) { rp.hold += dt; if (rp.hold > 0.8) { rp.t = 0; rp.hold = 0; } }
      else rp.t = Math.min(dur, rp.t + dt * this.speed);
      const f = rp.t / rp.dt, i = Math.min(rp.qs.length - 2, Math.floor(f));
      q = qslerp(rp.qs[i], rp.qs[i + 1], Math.min(1, f - i));
      label = `REPLAY #${rp.seq} · ${this.speed}×`;
    } else if (this.queue.length) {
      // Play the live orientations back smoothly, ~6 samples behind the newest.
      const n = this.queue.length;
      this.playPos += dt / this.liveDt;
      if (n - 1 - this.playPos > 12) this.playPos = n - 7;
      this.playPos = Math.max(0, Math.min(n - 1, this.playPos));
      const i = Math.min(n - 2, Math.floor(this.playPos));
      q = n > 1 ? qslerp(this.queue[i], this.queue[i + 1], Math.min(1, this.playPos - i)) : this.queue[0];
      q = qmul(this.heading, q);
    }
    this.draw(q, label);
  }

  draw(q, label) {
    const cv = this.canvas;
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    const ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    // board -> world rotation: sensor->world (q) times board->sensor
    let R;
    if (q) {
      const M = qmat(q);   // M[k] = world image of sensor axis k
      const toWorld = v => [0, 1, 2].map(r => M[0][r] * v[0] + M[1][r] * v[1] + M[2][r] * v[2]);
      R = [toWorld(this.bN), toWorld(this.bL), toWorld(this.bU)];
    } else {
      R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    }
    const bw = p => [R[0][0] * p[0] + R[1][0] * p[1] + R[2][0] * p[2],
                     R[0][1] * p[0] + R[1][1] * p[1] + R[2][1] * p[2],
                     R[0][2] * p[0] + R[1][2] * p[1] + R[2][2] * p[2]];

    // Camera (orbit around the board centre)
    const target = [0, 0, -0.02], dist = 1.25;
    const ce = Math.cos(this.camEl);
    const C = [target[0] + dist * ce * Math.cos(this.camAz), target[1] + dist * ce * Math.sin(this.camAz), target[2] + dist * Math.sin(this.camEl)];
    const f = norm(sub(target, C)), rgt = norm(cross(f, [0, 0, 1])), up = cross(rgt, f);
    const F = Math.min(w * 0.85, h * 2.0), cx = w / 2, cy = h * 0.55;
    const proj = p => { const d = sub(p, C); const z = Math.max(0.05, dot(d, f)); return [cx + F * dot(d, rgt) / z, cy - F * dot(d, up) / z, z]; };

    // Ground grid and shadow
    ctx.lineWidth = 1; ctx.strokeStyle = "#2a2a2a";
    for (let k = -3; k <= 3; k++) {
      const g = k * 0.2;
      for (const [a, b] of [[[g, -0.6, GROUND_Z], [g, 0.6, GROUND_Z]], [[-0.6, g, GROUND_Z], [0.6, g, GROUND_Z]]]) {
        const pa = proj(a), pb = proj(b);
        ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke();
      }
    }
    ctx.fillStyle = "rgba(0,0,0,0.45)";
    ctx.beginPath();
    this.model.outline.forEach((p, i) => { const g = bw(p); const s = proj([g[0], g[1], GROUND_Z]); if (i) ctx.lineTo(s[0], s[1]); else ctx.moveTo(s[0], s[1]); });
    ctx.closePath(); ctx.fill();

    // Faces: transform, cull back faces, sort far to near, shade
    const L = norm([0.35, -0.5, 0.8]);
    const list = [];
    for (const fc of this.model.faces) {
      const vw = fc.v.map(bw), nw = bw(fc.n);
      const c = scale(vw.reduce((s, v) => [s[0] + v[0], s[1] + v[1], s[2] + v[2]], [0, 0, 0]), 1 / vw.length);
      const toCam = sub(C, c);
      if (dot(nw, toCam) <= 0) continue;
      const pts = vw.map(proj);
      const k = Math.min(1.15, 0.3 + 0.6 * Math.max(0, dot(nw, L)) + 0.15 * Math.max(0, dot(nw, norm(toCam))));
      list.push({ pts, depth: len(toCam), col: `rgb(${fc.rgb.map(v => Math.min(255, Math.round(v * k))).join(",")})` });
    }
    list.sort((a, b) => b.depth - a.depth);
    ctx.lineJoin = "round"; ctx.lineWidth = 0.6;
    for (const it of list) {
      ctx.beginPath();
      it.pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
      ctx.closePath();
      ctx.fillStyle = it.col; ctx.strokeStyle = it.col;
      ctx.fill(); ctx.stroke();
    }

    // Overlay: mode, calibration hint, replay timeline
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillStyle = "#888";
    ctx.fillText(q ? label : "waiting for data", 8, 16);
    if (!this.mount) ctx.fillText("not calibrated (assuming +Z up)", 8, 32);
    const rp = this.replay;
    if (rp) {
      const x0 = 10, x1 = w - 10, y = h - 10, n = rp.qs.length - 1;
      ctx.strokeStyle = "#444"; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(x1, y); ctx.stroke();
      const xt = x0 + (x1 - x0) * (rp.trig / n);
      ctx.strokeStyle = "#ffd400"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(xt, y - 6); ctx.lineTo(xt, y + 4); ctx.stroke();
      const xp = x0 + (x1 - x0) * Math.min(1, rp.t / (n * rp.dt));
      ctx.fillStyle = "#d9955f";
      ctx.beginPath(); ctx.arc(xp, y, 5, 0, 2 * Math.PI); ctx.fill();
    }
  }
}
