/* physics.js — vehicle dynamics, non-fatal collisions and AI drivers for NITRO COAST.
   Pure JavaScript (no three.js, no DOM), runs at a fixed 120 Hz. Units: metres, seconds, kilograms, radians.
   Heading h: forward = (sin h, cos h) in (x, z); h grows when turning left; "left" axis = (cos h, -sin h). */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api; else root.PDPhysics = api;
})(typeof globalThis !== 'undefined' ? globalThis : self, function () {
'use strict';
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v), lerp = (a, b, t) => a + (b - a) * t;
const smooth = (e0, e1, x) => { const t = clamp((x - e0) / (e1 - e0), 0, 1); return t * t * (3 - 2 * t); };
const damp = (a, b, r, dt) => a + (b - a) * (1 - Math.exp(-r * dt)), wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const G = 9.81;

const DEF = { mass: 1480, wb: 2.65, rear: 0.57, track: 1.66, hcg: 0.42, power: 430e3, vmax: 92, gears: 7, redline: 8400, mu: 1.36, down: 1.5, brake: 1.0, front: 0, steer: 0.6, L: 4.5, W: 1.95, H: 1.2, grip: 1, slide: 1, off: 1 };
// front: share of drive sent to the front axle; down: downforce in N per (m/s)^2; slide: >1 = tail-happy; off: grip bonus away from asphalt

class Car {
  constructor(spec = {}) {
    this.spec = {}; this.setSpec(spec);
    Object.assign(this, { x: 0, y: 0, z: 0, h: 0, vx: 0, vy: 0, vz: 0, yawRate: 0, pitch: 0, roll: 0, pitchV: 0, rollV: 0, steer: 0, thr: 0, brk: 0, rpm: 900, gear: 1, shiftT: 0, boost: 1, boosting: false,
      vF: 0, vL: 0, speed: 0, slip: 0, aLong: 0, aLat: 0, air: false, airT: 0, braking: false, reversing: false, wheelAng: 0, spinR: 0, wheelspin: 0, steerAng: 0, hand: false, scrape: 0, hitT: 9, ghost: false, wet: 0, shifted: 0, landed: 0, waterT: 0 });
    this.susp = new Float64Array(4); this.wy = new Float64Array(4); this.load = new Float64Array(4); this.sF = { grip: 1, drag: 0, bump: 0, mat: 0, y: 0 }; this.sR = { grip: 1, drag: 0, bump: 0, mat: 0, y: 0 };
  }
  setSpec(s) {
    const p = Object.assign(this.spec, DEF, s); p.a = p.wb * p.rear; p.b = p.wb - p.a; p.Iz = p.mass * (p.a * p.b * 1.12 + 0.12); p.hl = p.L / 2; p.hw = p.W / 2;
    const v1 = 17 + p.vmax * 0.045, r = Math.pow(p.vmax * 1.05 / v1, 1 / (p.gears - 1)); p.vg = Array.from({ length: p.gears }, (_, i) => v1 * Math.pow(r, i)); // speed at the red line in each gear
    p.kn = 0; for (let q = 0.1; q <= 1; q += 0.02) p.kn = Math.max(p.kn, q * torque(q)); p.cd = p.power * 0.9 / p.vmax ** 3; // drag balances power at top speed
  }
  place(x, z, h, world, v = 0) {
    Object.assign(this, { x, z, h, vx: Math.sin(h) * v, vz: Math.cos(h) * v, vy: 0, yawRate: 0, pitchV: 0, rollV: 0, steer: 0, air: false, airT: 0, slip: 0, gear: 1, rpm: 900, scrape: 0, hitT: 9, waterT: 0, speed: v, vF: v, vL: 0, aLong: 0, aLat: 0 });
    const s = Math.sin(h), c = Math.cos(h), p = this.spec, f = world.ground(x + s * p.a, z + c * p.a), r = world.ground(x - s * p.b, z - c * p.b), l = world.ground(x + c * p.track / 2, z - s * p.track / 2), q = world.ground(x - c * p.track / 2, z + s * p.track / 2);
    this.y = (f * p.b + r * p.a) / p.wb; this.pitch = -Math.atan2(f - r, p.wb); this.roll = Math.atan2(l - q, p.track); this.susp.fill(0);
  }
  driveForce(v, gear) { const p = this.spec, q = v / p.vg[gear - 1]; return q > 1.02 ? 0 : p.power * torque(Math.max(q, 0.12)) / (p.vg[gear - 1] * p.kn); }
  // One fixed step. c = { steer: -1 (left) .. 1 (right), thr: 0..1, brk: 0..1, hand, boost }
  step(dt, c, world) {
    const p = this.spec, m = p.mass, sh = Math.sin(this.h), ch = Math.cos(this.h), cp = Math.cos(this.pitch);
    let vF = this.vx * sh + this.vz * ch, vL = this.vx * ch - this.vz * sh; const av = Math.abs(vF), sp = Math.hypot(this.vx, this.vz);

    /* --- suspension: four springs on the real ground, so crests unload the tyres and landings compress --- */
    const t2 = p.track / 2, w2 = 12.6, kz = w2 * w2 * m / 4, cz = 2 * 0.5 * w2 * m / 4, off = [[p.a, t2], [p.a, -t2], [-p.b, t2], [-p.b, -t2]], static_ = [p.b / p.wb / 2, p.b / p.wb / 2, p.a / p.wb / 2, p.a / p.wb / 2];
    let Fz = 0, Mp = 0, Mr = 0, contact = 0; const dn = p.down * sp * sp, sP = Math.sin(this.pitch), sR = Math.sin(this.roll);
    for (let i = 0; i < 4; i++) {
      const [oz, ox] = off[i], wx = this.x + sh * oz * cp + ch * ox, wz = this.z + ch * oz * cp - sh * ox, gy = world.ground(wx, wz), cy = this.y - sP * oz + sR * ox, d = cy - gy, dv = clamp((d - this.susp[i]) / dt, -9, 9);
      this.wy[i] = gy; let F = 0; if (d < 0.13) { F = static_[i] * (m * G + dn * 0.9) - kz * d - cz * dv; if (d < -0.09) F += (-0.09 - d) * kz * 9; F = clamp(F, 0, m * G * 1.9); contact++; }
      this.susp[i] = d; this.load[i] = F; Fz += F; Mp += oz < 0 ? F * p.b : -F * p.a; Mr += ox > 0 ? F * t2 : -F * t2;
    }
    const wasAir = this.air; this.air = contact === 0; if (this.air) this.airT += dt; else { if (wasAir && this.airT > 0.18) this.landed = Math.max(0, -this.vy); this.airT = 0; }
    const fF = this.load[0] + this.load[1], fR = this.load[2] + this.load[3], grounded = clamp((fF + fR) / (m * G * 0.6), 0, 1);

    /* --- surface under each axle --- */
    if (!this.tick || (this.tick & 1) === 0 || !world.cheap) { world.surface(this.x + sh * p.a, this.z + ch * p.a, this.sF); world.surface(this.x - sh * p.b, this.z - ch * p.b, this.sR); } this.tick = (this.tick | 0) + 1;
    const gripOf = (s) => { let g = s.grip * (s.mat === 0 || s.mat === 6 ? 1 - 0.2 * this.wet : 1); if (s.mat !== 0 && s.mat !== 6) g = Math.min(0.97, g * p.off); return g * p.mu * p.grip; };
    // tyre load sensitivity: a tyre pressed harder grips less per kilo, so weight transfer shifts the balance (trail-braking tucks the nose, lifting off loosens the rear)
    const sens = (f, share) => { const st = share * (m * G + dn * 0.9); return clamp(1.0 - 0.16 * (f / Math.max(st, 1) - 1), 0.82, 1.1); }, muF = gripOf(this.sF) * sens(fF, p.b / p.wb), muR = gripOf(this.sR) * sens(fR, p.a / p.wb), drag = (this.sF.drag + this.sR.drag) / 2 / Math.max(1, p.off * p.off), mu = (muF + muR) / 2, inWater = this.sF.mat === 7 || this.sR.mat === 7;

    /* --- steering: keyboard-friendly rate, lock limited to the angle where the front tyres still bite, counter-steer help in slides --- */
    const st = clamp(c.steer, -1, 1), rate = Math.abs(st) < 0.05 ? 9 : st * this.steer < 0 ? 9 : lerp(5.5, 3.4, clamp(sp / 60, 0, 1)); this.steer += clamp(st - this.steer, -rate * dt, rate * dt);
    const pk = 0.185, lock = Math.min(p.steer, pk * 0.98 + p.wb * mu * G * 1.05 / Math.max(16, vF * vF)), bF = Math.atan2(vL + this.yawRate * p.a, Math.max(av, 2.5)), bR = Math.atan2(vL - this.yawRate * p.b, Math.max(av, 2.5)), dir = vF >= -0.3 ? 1 : -1;
    const slide = smooth(0.09, 0.26, Math.abs(bR)) * (vF > 4 ? 1 : 0), delta = clamp(-this.steer * lock + bF * 0.86 * slide, -0.72, 0.72); this.steerAng = delta;

    /* --- engine, gearbox, brakes --- */
    this.thr = damp(this.thr, c.thr, 11, dt); this.brk = damp(this.brk, c.brk, 14, dt); this.hand = !!c.hand; this.shiftT -= dt;
    const drivenZ = fF * p.front + fR * (1 - p.front); let Fx = 0, FxF = 0, FxR = 0; this.reversing = false; this.braking = false;
    this.boosting = !!c.boost && this.boost > 0.015 && vF > 3; this.boost = clamp(this.boost + (this.boosting ? -0.24 / (p.tank || 1) : 0.045) * dt, 0, 1);
    if (c.thr > 0.02) { if (vF < -0.5) { FxF = -1; this.braking = true; } else Fx = this.driveForce(Math.max(av, 0), this.gear) * this.thr * (this.shiftT > 0 ? 0.25 : 1); }
    if (this.boosting) Fx += p.power * 0.34 * (p.nos || 1) / Math.max(22, av) * (vF < p.vmax * 1.09 ? 1 : 0);
    // traction control: cornering gets first call on rear grip, but it backs off once the driver has provoked a slide
    const latUse = Math.abs(Math.sin(1.42 * Math.atan(10.2 * bR))) * (1 - 0.75 * slide * p.slide), limit = mu * drivenZ * 0.98 * Math.sqrt(Math.max(0.1, 1 - (0.9 * latUse) ** 2)); this.wheelspin = damp(this.wheelspin, Fx > limit && vF < 30 ? clamp(Fx / Math.max(limit, 1) - 1, 0, 1) : 0, 8, dt); Fx = Math.min(Fx, limit);
    const maxB = (mu * 1.02 * p.brake) * (fF + fR); let Fb = 0;
    if (c.brk > 0.02) { if (vF > 0.6) { Fb = maxB * this.brk; this.braking = true; } else { Fx = -Math.min(m * 5.2, limit) * this.brk * (vF > -13 ? 1 : 0); this.reversing = true; } }
    if (FxF < 0) Fb = maxB * 0.8;
    if (this.hand && av > 0.5) Fb += muR * fR * 0.5;
    const roll = m * G * 0.011 + (c.thr < 0.05 && vF > 1 ? m * (0.35 + 0.012 * av) : 0);

    /* --- tyres: slip-angle curve with a friction circle shared with drive and braking --- */
    const kin = 1 - smooth(1.5, 5, sp), B = 10.2, C = 1.42, curve = (a) => Math.sin(C * Math.atan(B * a)), aF = bF - delta * dir, aR = bR;
    const fxr = Fx * (1 - p.front) + (this.hand ? muR * fR * 0.75 : Fb * 0.36), fxf = Fx * p.front + Fb * 0.64, circ = (f, cap) => Math.sqrt(Math.max(0.1, 1 - 0.78 * (f / Math.max(cap, 1)) ** 2));
    let fyF = -muF * fF * curve(aF) * circ(fxf, muF * fF), fyR = -muR * fR * curve(aR) * circ(fxr, muR * fR) * (this.hand ? 0.5 : 1.06 - 0.05 * (p.slide - 1)) * (c.thr > 0.6 && slide > 0.3 ? lerp(1, 0.9, p.slide * 0.8) : 1);
    fyF *= 1 - kin; fyR *= 1 - kin;
    /* --- slopes: gravity pulls along the ground --- */
    const gF = -(Math.sin(this.pitch)), gL = Math.sin(this.roll), sl = this.air ? 0 : grounded;
    let aX = (Fx - Math.sign(vF) * Math.min(Fb + roll, Math.abs(vF) * m / dt * 0.98) - p.cd * vF * av) / m - drag * vF - G * gF * sl - Math.abs(fyF * Math.sin(delta)) / m * Math.sign(vF) * 0.6;
    let aY = (fyF * Math.cos(delta) + fyR) / m - G * gL * sl * 0.8;
    if (this.air) { aX = -p.cd * vF * av / m; aY = 0; }
    if (!this.air && sp < 0.4 && c.thr < 0.05 && c.brk < 0.05) { this.vx *= 1 - 8 * dt; this.vz *= 1 - 8 * dt; aX = aY = 0; } // parked cars stay put on hills
    /* --- yaw --- */
    if (!this.air) {
      let M = (fyF * Math.cos(delta) * p.a - fyR * p.b) / p.Iz; const beta = Math.atan2(vL, Math.max(av, 2)); M -= this.yawRate * (0.9 + 1.6 * slide);
      if (!this.hand && dir > 0) M += (-this.steer * Math.min(mu * G * 0.95 / Math.max(av, 6), av / 5.5) - this.yawRate) * 3.4 * (1 - 0.6 * slide * Math.min(1, p.slide)) * (1 - kin); // stability control: steer towards the turn the driver asked for
      if (Math.abs(beta) > 0.72 && av > 5) M += (beta - Math.sign(beta) * 0.72) * 9; // spin limiter: big slides can always be caught // catches spins before they become a full loop
      this.yawRate += M * dt; if (kin > 0) { const wk = vF * Math.tan(clamp(-this.steer * p.steer, -0.65, 0.65)) / p.wb; this.yawRate = lerp(this.yawRate, wk, clamp(kin * 12 * dt, 0, 1)); vL *= Math.exp(-9 * kin * dt); }
      this.yawRate = clamp(this.yawRate, -4, 4);
    } else this.yawRate *= Math.exp(-0.25 * dt);
    if (kin > 0 && !this.air) { this.vx = sh * vF + ch * vL; this.vz = ch * vF - sh * vL; }
    this.vx += (sh * aX + ch * aY) * dt; this.vz += (ch * aX - sh * aY) * dt; if (inWater) { const k = Math.exp(-1.7 * dt); this.vx *= k; this.vz *= k; this.waterT += dt; } else this.waterT = 0;
    this.h += this.yawRate * dt; this.x += this.vx * dt; this.z += this.vz * dt;

    /* --- body motion on the springs --- */
    this.vy += (Fz / m - (dn * (contact / 4)) / m - G * (this.air ? 1.12 : 1)) * dt; this.y += this.vy * dt;
    const Ip = m * 1.9, Ir = m * 0.52, hc = p.hcg; if (this.air) { this.pitchV = damp(this.pitchV, (clamp(-Math.atan2(this.vy, Math.max(sp, 6)) * 0.6, -0.3, 0.3) - this.pitch) * 1.4, 1.6, dt); this.rollV = damp(this.rollV, -this.roll * 1.2, 1.2, dt); }
    else { this.pitchV += (Mp - m * (aX + drag * vF) * hc * grounded * 1.0) / Ip * dt; this.rollV += (Mr + m * aY * hc * grounded * 1.0) / Ir * dt; }
    this.pitch = clamp(this.pitch + this.pitchV * dt, -0.9, 0.9); this.roll = clamp(this.roll + this.rollV * dt, -0.8, 0.8);
    const cy = world.ground(this.x, this.z); if (this.y < cy - 0.16) { this.y = cy - 0.16; if (this.vy < 0) this.vy *= -0.05; } // never sink through the ground

    /* --- bookkeeping for sound, effects and the HUD --- */
    const s2 = Math.sin(this.h), c2 = Math.cos(this.h), nF = this.vx * s2 + this.vz * c2; this.aLong = damp(this.aLong, (nF - vF) / dt, 10, dt); this.aLat = damp(this.aLat, aY, 10, dt); this.vF = nF; this.vL = this.vx * c2 - this.vz * s2; this.speed = Math.hypot(this.vx, this.vz);
    this.slip = this.speed > 2 ? Math.atan2(this.vL, Math.max(Math.abs(nF), 1)) : 0; this.wheelAng += nF * dt / 0.34; this.spinR += (nF + this.wheelspin * 22) * dt / 0.34 * (this.hand && !this.air ? 0.1 : 1); this.hitT += dt; this.scrape = Math.max(0, this.scrape - dt * 4);
    const q = Math.abs(nF) / p.vg[this.gear - 1]; let r = Math.max(0.12, q); if (this.gear === 1 && av < 9) r = Math.max(r, 0.12 + this.thr * 0.42); r += this.wheelspin * 0.25 + (this.air ? 0.16 * this.thr : 0) + (Math.abs(this.slip) > 0.3 ? 0.07 * this.thr : 0);
    this.rpm = damp(this.rpm, clamp(r, 0.1, 1.01) * p.redline, this.shiftT > 0 ? 24 : 14, dt); this.shifted = 0;
    if (this.shiftT <= 0 && !this.air) { if (this.gear < p.gears && q > (c.thr > 0.5 ? 0.965 : 0.72)) { this.gear++; this.shiftT = 0.13; this.shifted = 1; } else if (this.gear > 1 && Math.abs(nF) < p.vg[this.gear - 2] * (c.thr > 0.5 ? 0.86 : 0.58)) { this.gear--; this.shiftT = 0.1; this.shifted = -1; } }
  }
}
function torque(q) { return q > 1 ? Math.max(0, 1 - (q - 1) * 30) : 0.62 + 0.38 * Math.sin(Math.PI * Math.min(1, q * 0.78 + 0.1)) - 0.14 * Math.max(0, q - 0.86) / 0.14; }

/* ============================================================
   CONTACTS: impulses with friction. Hits cost speed and may turn the car, but never end the run.
   n always points from the obstacle towards the car. Each solver returns { v, slide, px, pz, nx, nz } or null.
   ============================================================ */
const SPIN = 0.62; // share of the off-centre impulse that turns the car; below 1 keeps cars recoverable
function contact(car, nx, nz, pen, px, pz, e, mu) {
  const m = car.spec.mass, I = car.spec.Iz; car.x += nx * pen; car.z += nz * pen; const rx = px - car.x, rz = pz - car.z, rn = rz * nx - rx * nz, vx = car.vx + car.yawRate * rz, vz = car.vz - car.yawRate * rx, vn = vx * nx + vz * nz, tx = -nz, tz = nx, vt = vx * tx + vz * tz;
  if (vn >= 0) return { v: 0, slide: Math.abs(vt), px, pz, nx, nz };
  const j = -(1 + e * (vn < -1 ? 1 : 0)) * vn / (1 / m + rn * rn * SPIN / I), rt = rz * tx - rx * tz, jt = clamp(-vt / (1 / m + rt * rt * SPIN / I), -mu * j, mu * j), jx = nx * j + tx * jt, jz = nz * j + tz * jt;
  car.vx += jx / m; car.vz += jz / m; car.yawRate = clamp(car.yawRate + (rz * jx - rx * jz) * SPIN / I, -3.4, 3.4); car.hitT = 0; if (Math.abs(vt) > 3) car.scrape = 1;
  return { v: -vn, slide: Math.abs(vt), px, pz, nx, nz };
}
// Separating-axis test between two oriented boxes. Returns the push-out normal (from b to a), depth and contact point.
function boxes(ax, az, as, ac, al, aw, bx, bz, bs, bc, bl, bw) {
  const dx = ax - bx, dz = az - bz; let pen = 1e9, nx = 0, nz = 0, face = 0; const AX = [[as, ac], [ac, -as], [bs, bc], [bc, -bs]];
  for (let k = 0; k < 4; k++) { const [ux, uz] = AX[k], d = dx * ux + dz * uz, ra = al * Math.abs(as * ux + ac * uz) + aw * Math.abs(ac * ux - as * uz), rb = bl * Math.abs(bs * ux + bc * uz) + bw * Math.abs(bc * ux - bs * uz), o = ra + rb - Math.abs(d); if (o <= 0) return null; if (o < pen - 1e-4) { pen = o; const s = d < 0 ? -1 : 1; nx = ux * s; nz = uz * s; face = k; } }
  const deep = (cx, cz, s, c, l, w, sx, sz) => { let best = -1e9, X = 0, Z = 0, n = 0; for (const [f, u] of [[l, w], [l, -w], [-l, w], [-l, -w]]) { const x = cx + s * f + c * u, z = cz + c * f - s * u, p = x * sx + z * sz; if (p > best + 0.08) { best = p; X = x; Z = z; n = 1; } else if (p > best - 0.08) { X += x; Z += z; n++; } } return [X / n, Z / n]; };
  const p = face > 1 ? deep(ax, az, as, ac, al, aw, -nx, -nz) : deep(bx, bz, bs, bc, bl, bw, nx, nz); return { nx, nz, pen, px: p[0], pz: p[1] };
}
function hitCars(a, b) {
  const A = a.spec, B = b.spec, dx = a.x - b.x, dz = a.z - b.z, R = A.hl + B.hl + 1; if (dx * dx + dz * dz > R * R || Math.abs(a.y - b.y) > 1.25 || a.ghost || b.ghost) return null;
  const h = boxes(a.x, a.z, Math.sin(a.h), Math.cos(a.h), A.hl, A.hw, b.x, b.z, Math.sin(b.h), Math.cos(b.h), B.hl, B.hw); if (!h) return null;
  const { nx, nz, pen, px, pz } = h, w = B.mass / (A.mass + B.mass); a.x += nx * pen * w; a.z += nz * pen * w; b.x -= nx * pen * (1 - w); b.z -= nz * pen * (1 - w);
  const ax = px - a.x, az = pz - a.z, bx = px - b.x, bz = pz - b.z, vx = a.vx + a.yawRate * az - b.vx - b.yawRate * bz, vz = a.vz - a.yawRate * ax - b.vz + b.yawRate * bx, vn = vx * nx + vz * nz, tx = -nz, tz = nx, vt = vx * tx + vz * tz; h.v = Math.max(0, -vn); h.slide = Math.abs(vt); if (vn >= 0) return h;
  const an = az * nx - ax * nz, bn = bz * nx - bx * nz, at = az * tx - ax * tz, bt = bz * tx - bx * tz, im = 1 / A.mass + 1 / B.mass, j = -(1 + (vn < -2 ? 0.18 : 0)) * vn / (im + (an * an / A.Iz + bn * bn / B.Iz) * SPIN), jt = clamp(-vt / (im + (at * at / A.Iz + bt * bt / B.Iz) * SPIN), -0.28 * j, 0.28 * j), jx = nx * j + tx * jt, jz = nz * j + tz * jt;
  a.vx += jx / A.mass; a.vz += jz / A.mass; b.vx -= jx / B.mass; b.vz -= jz / B.mass; a.yawRate = clamp(a.yawRate + (az * jx - ax * jz) * SPIN / A.Iz, -3.4, 3.4); b.yawRate = clamp(b.yawRate - (bz * jx - bx * jz) * SPIN / B.Iz, -3.4, 3.4); a.hitT = b.hitT = 0; h.dvA = j / A.mass; h.dvB = j / B.mass; return h;
}
function hitBox(car, cx, cz, hw, hd) { // axis-aligned solid (building)
  const p = car.spec; if (Math.abs(car.x - cx) > hw + p.hl + 0.5 || Math.abs(car.z - cz) > hd + p.hl + 0.5) return null;
  const h = boxes(car.x, car.z, Math.sin(car.h), Math.cos(car.h), p.hl, p.hw, cx, cz, 0, 1, hd, hw); return h ? contact(car, h.nx, h.nz, h.pen, h.px, h.pz, 0.16, 0.3) : null;
}
function hitCircle(car, cx, cz, r, e = 0.14) { // tree trunk, boulder, pole
  const p = car.spec, s = Math.sin(car.h), c = Math.cos(car.h), dx = cx - car.x, dz = cz - car.z, R = p.hl + r + 0.3; if (dx * dx + dz * dz > R * R) return null;
  const f = dx * s + dz * c, l = dx * c - dz * s, qf = clamp(f, -p.hl, p.hl), ql = clamp(l, -p.hw, p.hw), ex = qf - f, ey = ql - l, d2 = ex * ex + ey * ey; if (d2 >= r * r) return null; let nf, nl, pen; const d = Math.sqrt(d2);
  if (d > 1e-4) { nf = ex / d; nl = ey / d; pen = r - d; } else { const a = p.hl - Math.abs(f), b = p.hw - Math.abs(l); if (a < b) { nf = -Math.sign(f) || 1; nl = 0; pen = a + r; } else { nf = 0; nl = -Math.sign(l) || 1; pen = b + r; } }
  return contact(car, s * nf + c * nl, c * nf - s * nl, Math.min(pen, 0.6), cx, cz, e, 0.25);
}
const RF0 = {}, RF1 = {};
function hitRails(car, world) { // guard rails, bridge parapets and the highway's central barrier run parallel to the road, so test in the road's own frame
  const f = world.roadFrame(car.x, car.z, RF0); if (!f || !f.rf || f.over || car.y > f.y + 1.0 || car.y < f.y - 2.2) return null;
  const p = car.spec, s = Math.sin(car.h), c = Math.cos(car.h), br = f.rf & 8, U = []; if (f.rf & 1) U.push([br ? f.w + f.sh - 0.1 : f.w + f.sh * 0.62, 0.12]); if (f.rf & 2) U.push([br ? -f.w - f.sh + 0.1 : -f.w - f.sh * 0.62, 0.12]); if (f.rf & 4) U.push([0, 0.32]);
  let out = null; const u0 = f.u, e = f.e;
  for (const [u, th] of U) { const side = u0 >= u ? 1 : -1; if (Math.abs(u0 - u) > p.hl + 0.6) continue; let best = 0, bx = 0, bz = 0, nx = 0, nz = 0;
    for (const [a, b] of [[p.hl, p.hw], [p.hl, -p.hw], [-p.hl, p.hw], [-p.hl, -p.hw]]) { const x = car.x + s * a + c * b, z = car.z + c * a - s * b, q = world.roadFrame(x, z, RF1); if (!q || q.e !== e) continue; const pen = th - (q.u - u) * side; if (pen > best) { best = pen; bx = x; bz = z; nx = q.tz * side; nz = -q.tx * side; } }
    if (best > 0) { const h = contact(car, nx, nz, Math.min(best, 0.8), bx, bz, 0.08, 0.1); h.rail = true; h.median = u === 0; if (!out || h.v > out.v) out = h; } }
  return out;
}

// Everything solid around a car. `cells(x, z)` yields { trees, rocks } for a 64 m cell (records of 8: x, y, z, rot, scale, hScale, variant, radius).
function collideWorld(car, world, hits, cells) {
  const push = (h, kind, ref) => { if (h) { h.kind = kind; h.ref = ref; hits.push(h); } return h; }, p = car.spec, bl = world.buildingsAt(car.x, car.z);
  if (bl) { const D = world.data.bld; for (const i of bl) if (car.y < D[i + 4] + D[i + 5]) push(hitBox(car, D[i], D[i + 1], D[i + 2], D[i + 3]), 'building'); }
  push(hitRails(car, world), 'rail'); if (!cells) return;
  const m = p.hl + 2.4, x0 = Math.floor((car.x - m) / 64), x1 = Math.floor((car.x + m) / 64), z0 = Math.floor((car.z - m) / 64), z1 = Math.floor((car.z + m) / 64);
  for (let cx = x0; cx <= x1; cx++) for (let cz = z0; cz <= z1; cz++) { const t = cells(cx, cz); if (!t) continue;
    for (const [a, kind] of [[t.trees, 'tree'], [t.rocks, 'rock']]) for (let o = 0; o < a.length; o += 8) { const r = a[o + 7]; if (r <= 0) continue; const dx = a[o] - car.x, dz = a[o + 2] - car.z; if (dx * dx + dz * dz > (p.hl + r + 0.4) ** 2 || car.y > a[o + 1] + (kind === 'rock' ? a[o + 4] * a[o + 5] * 0.75 : 5)) continue; push(hitCircle(car, a[o], a[o + 2], r), kind, o); } }
}

/* ============================================================
   RACING LINE + AI DRIVER
   ============================================================ */
// Smooths a road path into a fast line inside the available width, then works out how quickly each point can be driven
function racingLine(P, o = {}) {
  const n = P.n, off = new Float32Array(n), margin = o.margin || 1.7, cl = P.closed, X = Float64Array.from(P.x), Z = Float64Array.from(P.z), at = cl ? (i) => (i + n) % n : (i) => clamp(i, 0, n - 1), lim = Float32Array.from(P.w, (w) => Math.max(0, w - margin));
  for (const [st, it] of [[12, 26], [7, 26], [4, 30], [2, 30], [1, 14]]) for (let r = 0; r < it; r++) for (let i = cl ? 0 : 1; i < (cl ? n : n - 1); i++) {
    const a = at(i - st), b = at(i + st), mx = (X[a] + X[b]) / 2, mz = (Z[a] + Z[b]) / 2, d = (mx - X[i]) * P.tz[i] - (mz - Z[i]) * P.tx[i]; off[i] = clamp(off[i] + d * 0.55, -lim[i], lim[i]); X[i] = P.x[i] + P.tz[i] * off[i]; Z[i] = P.z[i] - P.tx[i] * off[i]; }
  const L = { n, ds: P.ds, len: P.len, closed: cl, x: Float32Array.from(X), z: Float32Array.from(Z), y: P.y, off, w: P.w, tx: P.tx, tz: P.tz, k: new Float32Array(n), v: new Float32Array(n), snow: P.snow, cls: P.cls };
  for (let i = 0; i < n; i++) { const a = at(i - 2), b = at(i + 2), x1 = X[i] - X[a], z1 = Z[i] - Z[a], x2 = X[b] - X[i], z2 = Z[b] - Z[i], l = Math.hypot(x1, z1) * Math.hypot(x2, z2) * Math.hypot(X[b] - X[a], Z[b] - Z[a]); L.k[i] = l > 1e-3 ? 2 * (z1 * x2 - x1 * z2) / l : 0; } return L;
}
function speedProfile(L, spec, wet = 0) {
  const n = L.n, v = new Float32Array(n), p = Object.assign({}, DEF, spec), g = (i) => { const s = smooth(0.35, 0.72, L.snow[i]), road = L.cls[i] === 5 ? 0.76 : 1 - 0.2 * wet; return p.mu * Math.min(0.99, lerp(road, 0.56, s) * (s > 0.5 || L.cls[i] === 5 ? p.off : 1)) * G; };
  for (let i = 0; i < n; i++) { const a = L.closed ? (i + n - 1) % n : Math.max(0, i - 1), b = L.closed ? (i + 1) % n : Math.min(n - 1, i + 1), k = (Math.abs(L.k[a]) + 2 * Math.abs(L.k[i]) + Math.abs(L.k[b])) / 4; v[i] = Math.min(p.vmax, Math.sqrt(g(i) * 0.9 / Math.max(k, 1e-5))); }
  for (let r = 0; r < (L.closed ? 2 : 1); r++) for (let i = n - 1; i >= 0; i--) { const b = i + 1 < n ? i + 1 : L.closed ? 0 : -1; if (b >= 0) v[i] = Math.min(v[i], Math.sqrt(v[b] * v[b] + 2 * g(i) * 0.72 * L.ds)); } return v;
}
class Driver {
  constructor(line, v, o = {}) { Object.assign(this, { L: line, v, i: 0, s: 0, lap: 0, shift: 0, want: o.lane || 0, skill: o.skill || 0.95, pace: 1, stuck: 0, rev: 0, lost: 0, reset: false, c: { steer: 0, thr: 0, brk: 0, hand: false, boost: false } }); }
  start(i) { this.i = i; this.s = i * this.L.ds; this.lap = 0; }
  locate(x, z, back = 8, fwd = 26) { // closest line point near the previous one; keeps lap count on closed circuits
    const L = this.L, n = L.n; let b = 0, bd = 1e18; for (let k = -back; k <= fwd; k++) { let j = this.i + k; if (L.closed) j = (j + n) % n; else if (j < 0 || j >= n) continue; const d = (L.x[j] - x) ** 2 + (L.z[j] - z) ** 2; if (d < bd) { bd = d; b = k; } }
    let j = this.i + b; if (L.closed) { if (j >= n) { j -= n; this.lap++; } else if (j < 0) { j += n; this.lap--; } } this.i = j; this.s = (this.lap * n + j) * L.ds; this.dist = Math.sqrt(bd); return this.dist;
  }
  control(car, dt, others) {
    const L = this.L, n = L.n, c = this.c, v = car.speed, at = (i) => (L.closed ? ((i % n) + n) % n : clamp(i, 0, n - 1)); this.locate(car.x, car.z);
    // move over for slower cars ahead and make room for cars alongside
    const sh = Math.sin(car.h), ch = Math.cos(car.h); let want = this.want, slow = 99;
    for (const o of others) { if (o === car || o.ghost) continue; const dx = o.x - car.x, dz = o.z - car.z, f = dx * sh + dz * ch, l = dx * ch - dz * sh; if (f < -3 || f > 9 + v * 0.75 || Math.abs(l) > 3.6) continue; const rel = car.vF - (o.vx * sh + o.vz * ch); if (f > 4 && rel < 0.5) continue;
      const side = Math.abs(l) < 0.4 ? (L.off[this.i] > 0 ? -1 : 1) : l > 0 ? -1 : 1; want += side * (3.1 - Math.min(3, Math.abs(l))) * (f > 0 ? 1 : 0.6); if (f > 0 && f < 6 + rel * 1.1 && Math.abs(l) < 1.9) slow = Math.min(slow, Math.max(2, o.speed - 0.5)); }
    const lim = Math.max(0.2, L.w[this.i] - 1.5); this.shift = damp(this.shift, clamp(want, -lim - L.off[this.i], lim - L.off[this.i]), 1.8, dt);
    const look = clamp(5.5 + v * 0.4, 7, 42), j = at(this.i + Math.round(look / L.ds)), o2 = clamp(L.off[j] + this.shift, -L.w[j] + 1.4, L.w[j] - 1.4) - L.off[j], tx = L.x[j] + L.tz[j] * o2 - car.x, tz = L.z[j] - L.tx[j] * o2 - car.z, e = wrap(Math.atan2(tx, tz) - car.h), ld = Math.max(5, Math.hypot(tx, tz)), k = 2 * Math.sin(clamp(e, -1.5, 1.5)) / ld, mu = car.spec.mu * Math.min(car.sF.grip, 1), lock = Math.min(car.spec.steer, 0.181 + car.spec.wb * mu * G * 1.05 / Math.max(16, v * v));
    c.steer = clamp(-(k * (car.spec.wb + 0.13 * v * v / (mu * G)) - 0.05 * (car.yawRate - v * k)) / lock, -1, 1);
    let vt = 1e9; const lead = Math.round(v * 0.16 / L.ds); for (let q = 0; q <= 2; q++) vt = Math.min(vt, this.v[at(this.i + lead + q)]); vt = Math.min(vt * this.skill * this.pace, slow); if (Math.abs(e) > 0.5) vt = Math.min(vt, 13);
    const d = vt - v; c.thr = d > 0 ? clamp(0.35 + d * 0.6, 0, 1) : d > -0.8 ? 0.2 : 0; c.brk = d < -1.2 ? clamp(-d * 0.22, 0.15, 1) : 0; if (Math.abs(car.slip) > 0.35) { c.thr *= 0.45; c.brk *= 0.5; } c.hand = false; c.boost = false;
    // unstick: reverse a little, and ask to be put back on the road if that does not help
    if (v < 1.6 && c.thr > 0.2) this.stuck += dt; else if (v > 4) this.stuck = Math.max(0, this.stuck - dt * 2); if (this.stuck > 1.4 && this.rev <= 0) { this.rev = 1.3; this.stuck = 0.7; this.tries = (this.tries || 0) + 1; } if (this.rev > 0) { this.rev -= dt; c.thr = 0; c.brk = 1; c.steer = -c.steer; }
    this.lost = this.dist > L.w[this.i] + 14 || car.waterT > 1.2 ? this.lost + dt : 0; if (this.lost > 2.2 || (this.tries || 0) > 3) { this.reset = true; this.lost = 0; this.tries = 0; } if (v > 12) this.tries = 0; return c;
  }
}
return { Car, Driver, racingLine, speedProfile, hitCars, hitBox, hitCircle, hitRails, collideWorld, contact, boxes, clamp, lerp, smooth, damp, wrap, DEF, G };
});
