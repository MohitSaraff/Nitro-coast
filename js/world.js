/* world.js — procedural open world for NITRO COAST.
   Pure JavaScript (no three.js, no DOM): the page uses it for physics and the map, Web Workers use it to
   mesh terrain and roads off the main thread, and Node uses it for tests. Same seed => same world. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api; else root.PDWorld = api;
})(typeof globalThis !== 'undefined' ? globalThis : self, function () {
'use strict';

const TAU = Math.PI * 2;
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const lerp = (a, b, t) => a + (b - a) * t;
const smooth = (e0, e1, x) => { let t = (x - e0) / (e1 - e0); t = t < 0 ? 0 : t > 1 ? 1 : t; return t * t * (3 - 2 * t); };

/* ---------- seeded noise ---------- */
function mulberry32(a) {
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
function hashI(ix, iy, seed) {
  let h = (Math.imul(ix | 0, 374761393) + Math.imul(iy | 0, 668265263) + Math.imul(seed | 0, 1442695041)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177); h ^= h >>> 16;
  return (h >>> 0) / 4294967296;
}
// 128 evenly spread gradients: the classic 8-direction set makes low-frequency ridges run dead straight
const GX = new Float64Array(128), GY = new Float64Array(128);
for (let i = 0; i < 128; i++) { GX[i] = Math.cos((i + 0.37) / 128 * TAU); GY[i] = Math.sin((i + 0.37) / 128 * TAU); }
const F2 = 0.5 * (Math.sqrt(3) - 1), G2 = (3 - Math.sqrt(3)) / 6;
class Simplex2 {
  constructor(seed) {
    const r = mulberry32(seed), p = new Uint8Array(256);
    for (let i = 0; i < 256; i++) p[i] = i;
    for (let i = 255; i > 0; i--) { const j = Math.floor(r() * (i + 1)), t = p[i]; p[i] = p[j]; p[j] = t; }
    this.perm = new Uint8Array(512); this.pm = new Uint8Array(512);
    for (let i = 0; i < 512; i++) { this.perm[i] = p[i & 255]; this.pm[i] = this.perm[i] & 127; }
  }
  n(xin, yin) {
    const perm = this.perm, pm = this.pm, s = (xin + yin) * F2, i = Math.floor(xin + s), j = Math.floor(yin + s);
    const t = (i + j) * G2, x0 = xin - (i - t), y0 = yin - (j - t), i1 = x0 > y0 ? 1 : 0, j1 = 1 - i1;
    const x1 = x0 - i1 + G2, y1 = y0 - j1 + G2, x2 = x0 - 1 + 2 * G2, y2 = y0 - 1 + 2 * G2, ii = i & 255, jj = j & 255;
    let n = 0, a = 0.5 - x0 * x0 - y0 * y0, g;
    if (a > 0) { g = pm[ii + perm[jj]]; a *= a; n += a * a * (GX[g] * x0 + GY[g] * y0); }
    a = 0.5 - x1 * x1 - y1 * y1;
    if (a > 0) { g = pm[ii + i1 + perm[jj + j1]]; a *= a; n += a * a * (GX[g] * x1 + GY[g] * y1); }
    a = 0.5 - x2 * x2 - y2 * y2;
    if (a > 0) { g = pm[ii + 1 + perm[jj + 1]]; a *= a; n += a * a * (GX[g] * x2 + GY[g] * y2); }
    return 96 * n;
  }
}

/* ---------- constants ---------- */
const HALF = 6144, SIZE = HALF * 2, LAND_R = 5450, SEA = 0, DS = 4;
const HIGHWAY = 0, MAIN = 1, AVENUE = 2, STREET = 3, MOUNTAIN = 4, DIRT = 5;
// w: half width of the driving surface, sh: shoulder / sidewalk, grade: steepest slope, sig: vertical smoothing (m), cp: control point spacing (grid cells)
const ROAD = [
  { name: 'HIGHWAY', w: 12.4, sh: 2.4, grade: 0.062, sig: 85, cp: 4, minR: 190, v: 78, limit: 130 },
  { name: 'MAIN ROAD', w: 6.4, sh: 1.8, grade: 0.095, sig: 44, cp: 2, minR: 62, v: 48, limit: 90 },
  { name: 'AVENUE', w: 8.2, sh: 3.9, grade: 0.06, sig: 40, cp: 2, minR: 60, v: 40, limit: 70 },
  { name: 'STREET', w: 6.0, sh: 3.4, grade: 0.06, sig: 40, cp: 2, minR: 40, v: 32, limit: 50 },
  { name: 'MOUNTAIN PASS', w: 5.8, sh: 1.6, grade: 0.125, sig: 25, cp: 1.5, minR: 34, v: 38, limit: 70 },
  { name: 'DIRT TRAIL', w: 4.7, sh: 1.2, grade: 0.15, sig: 20, cp: 1.5, minR: 30, v: 34, limit: 60 }];
const MEDIAN = 0.45;                       // half thickness of the highway's central barrier
const INFL = 84;                           // how far a road reshapes the terrain
const NG = 1024, NCELL = SIZE / NG;        // nearest-road lookup grid (12 m cells)
const CG = 256, CCELL = SIZE / CG;         // coarse height / biome grid (48 m cells), also used for route finding
// surface materials returned by surface()
const MAT = { ASPHALT: 0, SNOWROAD: 1, DIRTROAD: 2, GRASS: 3, SNOW: 4, SAND: 5, PAVE: 6, WATER: 7, SHOULDER: 8 };

class Heap { // binary min-heap of (key, value)
  constructor() { this.k = []; this.v = []; }
  get size() { return this.k.length; }
  clear() { this.k.length = this.v.length = 0; }
  push(k, v) { const K = this.k, V = this.v; let i = K.length; K.push(k); V.push(v);
    while (i > 0) { const p = (i - 1) >> 1; if (K[p] <= k) break; K[i] = K[p]; V[i] = V[p]; i = p; } K[i] = k; V[i] = v; }
  pop() { const K = this.k, V = this.v, top = V[0], k = K.pop(), v = V.pop(), n = K.length;
    if (n) { let i = 0; for (;;) { let c = i * 2 + 1; if (c >= n) break; if (c + 1 < n && K[c + 1] < K[c]) c++; if (K[c] >= k) break; K[i] = K[c]; V[i] = V[c]; i = c; } K[i] = k; V[i] = v; }
    return top; }
}
const segCross = (ax, az, bx, bz, cx, cz, dx, dz) => {
  const d = (bx - ax) * (dz - cz) - (bz - az) * (dx - cx); if (Math.abs(d) < 1e-9) return null;
  const t = ((cx - ax) * (dz - cz) - (cz - az) * (dx - cx)) / d, u = ((cx - ax) * (bz - az) - (cz - az) * (bx - ax)) / d;
  return t > 0 && t < 1 && u > 0 && u < 1 ? [t, u] : null;
};

/* ============================================================
   createWorld(seed[, data]): `data` is the serialisable result of generate(); pass it to skip generation
   ============================================================ */
function createWorld(seed, data) {
  seed = Math.abs(seed | 0) || 1;
  const NA = new Simplex2(seed), NB = new Simplex2((seed * 7 + 3) | 0), NC = new Simplex2((seed * 13 + 11) | 0);

  /* ---------- regions: snow mountains and desert sit on different sides of the island, countryside and the city between them ---------- */
  const rs = mulberry32(seed ^ 0x3c6ef372), aS = rs() * TAU, aD = aS + (rs() < 0.5 ? -1 : 1) * (2.0 + rs() * 0.55);
  const sX = Math.sin(aS), sZ = Math.cos(aS), dX = Math.sin(aD), dZ = Math.cos(aD);
  const city = (() => {
    const r = mulberry32(seed ^ 0x51ed27), nx = 10 + ((r() * 3) | 0), nz = 10 + ((r() * 3) | 0);
    const mid = Math.atan2(sX + dX, sZ + dZ) + Math.PI, dist = 700 + r() * 500, cx = Math.sin(mid) * dist, cz = Math.cos(mid) * dist;
    const line = (n, c) => { const a = [0]; for (let i = 1; i < n; i++) a.push(a[i - 1] + 106 + r() * 46); const m = a[n - 1] / 2; return a.map((v) => v - m + c); };
    const aven = (n) => { const s = new Array(n).fill(false); s[0] = s[n - 1] = true; s[Math.round((n - 1) / 3)] = s[Math.round((n - 1) * 2 / 3)] = true; return s; };
    const sx = line(nx, cx), sz = line(nz, cz);
    return { cx, cz, sx, sz, ax: aven(nx), az: aven(nz), hx: (sx[nx - 1] - sx[0]) / 2, hz: (sz[nz - 1] - sz[0]) / 2, y: 8, dtx: cx + (r() - 0.5) * 260, dtz: cz + (r() - 0.5) * 260 };
  })();
  const cityDist = (x, z) => { const a = Math.abs(x - city.cx) - city.hx, b = Math.abs(z - city.cz) - city.hz; return a > 0 && b > 0 ? Math.sqrt(a * a + b * b) : Math.max(a, b); };

  // The bay: the city's outer edge looks onto a palm promenade, a wide beach and open water
  const bay = (() => { const onX = Math.abs(city.cx) > Math.abs(city.cz), s = Math.sign(onX ? city.cx : city.cz) || 1; return { onX, s, edge: onX ? city.cx + s * city.hx : city.cz + s * city.hz, mid: onX ? city.cz : city.cx, half: onX ? city.hz : city.hx }; })();
  const shoreY = (d) => (d < 40 ? city.y - 1.6 * smooth(16, 40, d) : d < 112 ? lerp(city.y - 1.6, 0.7, (d - 40) / 72) : d < 175 ? lerp(0.7, -2.4, (d - 112) / 63) : lerp(-2.4, -9, smooth(175, 320, d)));

  // Natural ground height (no roads). Fills `o` with biome weights when given.
  function natural(x, z, o) {
    const rr = Math.sqrt(x * x + z * z) / LAND_R;
    const land = 1 - smooth(0.9, 1.07, rr + 0.1 * NA.n(x * 0.00021 + 3.1, z * 0.00021 - 1.7) + 0.03 * NB.n(x * 0.0008, z * 0.0008));
    if (land <= 0) { if (o) { o.snow = o.desert = o.autumn = o.city = o.forest = o.beach = 0; o.land = 0; } return -18; }
    const q1 = NB.n(x * 0.00027 + 7.7, z * 0.00027), q2 = NC.n(x * 0.00062, z * 0.00062 - 4.4);
    const s = (x * sX + z * sZ) / LAND_R + 0.15 * q1 + 0.05 * q2, d = (x * dX + z * dZ) / LAND_R - 0.14 * q1 + 0.06 * q2;
    let snow = smooth(0.17, 0.36, s); const mt = smooth(0.14, 0.66, s), des = smooth(0.19, 0.36, d) * (1 - snow);
    let h = 19 + 7 * NA.n(x * 0.00055 + 11, z * 0.00055) + 3 * NB.n(x * 0.0013, z * 0.0013 + 5);
    const hl = NC.n(x * 0.0009, z * 0.0009) + 0.5 * NC.n(x * 0.0019 + 9, z * 0.0019) + 0.22 * NA.n(x * 0.0043, z * 0.0043);
    h += (1 - 0.55 * des) * 26 * Math.max(0, hl * 0.6 + 0.12);
    if (mt > 0) { // snow mountains: ridged multifractal
      const wx = x + 330 * q2 + 90 * NA.n(x * 0.0017, z * 0.0017 + 8), wz = z + 330 * NB.n(x * 0.00058 + 3, z * 0.00058) + 90 * NC.n(x * 0.0017 + 8, z * 0.0017);
      let r = 1 - Math.abs(NA.n(wx * 0.00033 - 4, wz * 0.00033 + 2)); let m = r * r;
      r = 1 - Math.abs(NB.n(wx * 0.00072, wz * 0.00072 + 6)); m += 0.42 * r * r * m;
      r = 1 - Math.abs(NC.n(wx * 0.0016 + 3, wz * 0.0016)); m += 0.16 * r * r * m;
      h += mt * (40 + 225 * m * mt) + mt * 4 * NA.n(x * 0.006, z * 0.006);
    }
    if (des > 0) { // desert: terraced mesas and soft dunes
      const m = NA.n(x * 0.00088 + 21, z * 0.00088) + 0.35 * NB.n(x * 0.0021, z * 0.0021 + 13);
      h += des * (40 * smooth(0.2, 0.31, m) + 34 * smooth(0.5, 0.6, m) + 22 * smooth(0.78, 0.86, m) + 3.2 * (1 - Math.abs(NC.n(x * 0.006, z * 0.0035))));
    }
    const lake = smooth(0.64, 0.83, NC.n(x * 0.00074 - 31, z * 0.00074 + 17) + 0.1 * q2) * (1 - smooth(0.02, 0.3, mt)) * (1 - des);
    if (lake > 0) h = lerp(h, -7, lake);
    h += 1.3 * NB.n(x * 0.021, z * 0.021) + 0.32 * NA.n(x * 0.12, z * 0.12);
    const cd = cityDist(x, z), ck = 1 - smooth(70, 520, cd);
    if (ck > 0) h = lerp(h, city.y + 1.6 * NC.n(x * 0.0016, z * 0.0016), ck);
    let beach = 0, prom = 0, bw = 0; const bd = ((bay.onX ? x : z) - bay.edge) * bay.s; if (bd > 16 && bd < 1320) { bw = (1 - smooth(bay.half * 0.94, bay.half * 1.55, Math.abs((bay.onX ? z : x) - bay.mid))) * (1 - smooth(820, 1320, bd)); if (bw > 0) { h = lerp(h, shoreY(bd) + 0.16 * NC.n(x * 0.045, z * 0.045), bw); beach = bw * smooth(22.5, 25.5, bd); prom = bw * (1 - smooth(22, 24.5, bd)); } }
    h = lerp(-18, h, land);
    if (o) {
      snow = Math.max(snow, smooth(120, 165, h)); o.snow = snow; o.desert = des * (1 - smooth(120, 165, h)); o.land = land; o.city = bw > 0.2 ? prom : 1 - smooth(4, 26, cd);
      o.autumn = smooth(0.08, 0.34, NA.n(x * 0.00034 - 9, z * 0.00034 + 9)) * (1 - snow) * (1 - des) * smooth(10, 260, cd);
      o.forest = clamp(0.5 + 0.75 * NB.n(x * 0.0017 + 11.3, z * 0.0017 - 7.1) + 0.3 * NC.n(x * 0.006, z * 0.006), 0, 1) * (1 - 0.86 * des) * smooth(2.5, 7, h) * (1 - Math.min(1, bw * 1.6)); o.beach = beach;
    }
    return h;
  }
  const relief = (x, z, r) => { const h = natural(x, z); let m = 0; for (let k = 0; k < 10; k++) for (const f of [0.5, 1]) m = Math.max(m, Math.abs(natural(x + Math.sin(k * 0.628) * r * f, z + Math.cos(k * 0.628) * r * f) - h)); return m; };
  const slopeAt = (x, z, e = 24) => Math.hypot(natural(x + e, z) - natural(x - e, z), natural(x, z + e) - natural(x, z - e)) / (2 * e);

  /* ============================================================
     ROAD NETWORK: city grid + hubs joined by a planar proximity graph, each link routed over the terrain with A*
     ============================================================ */
  let CH, CB; // coarse natural height and biome weights (R snow, G desert, B autumn, A forest)
  function coarse() {
    if (CH) return; CH = new Float32Array(CG * CG); CB = new Uint8Array(CG * CG * 4); const o = {};
    for (let j = 0; j < CG; j++) for (let i = 0; i < CG; i++) {
      const c = j * CG + i, x = -HALF + (i + 0.5) * CCELL, z = -HALF + (j + 0.5) * CCELL;
      CH[c] = natural(x, z, o); CB[c * 4] = o.snow * 255; CB[c * 4 + 1] = o.desert * 255; CB[c * 4 + 2] = o.autumn * 255; CB[c * 4 + 3] = o.forest * (1 - o.city) * 255;
    }
  }
  const ccell = (x, z) => clamp(Math.floor((z + HALF) / CCELL), 0, CG - 1) * CG + clamp(Math.floor((x + HALF) / CCELL), 0, CG - 1);

  function bspline(P, sub) { // clamped uniform cubic B-spline -> dense polyline
    const Q = [P[0], P[0], ...P, P[P.length - 1], P[P.length - 1]], out = [];
    for (let i = 0; i + 3 < Q.length; i++) for (let k = 0; k < sub; k++) {
      const t = k / sub, t2 = t * t, t3 = t2 * t, a = (1 - 3 * t + 3 * t2 - t3) / 6, b = (4 - 6 * t2 + 3 * t3) / 6, c = (1 + 3 * t + 3 * t2 - 3 * t3) / 6, d = t3 / 6;
      out.push([a * Q[i][0] + b * Q[i + 1][0] + c * Q[i + 2][0] + d * Q[i + 3][0], a * Q[i][1] + b * Q[i + 1][1] + c * Q[i + 2][1] + d * Q[i + 3][1]]);
    }
    out.push(P[P.length - 1]); return out;
  }
  function resample(pts, ds) { // even arc-length spacing, end points kept
    const L = [0]; for (let i = 1; i < pts.length; i++) L.push(L[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
    const len = L[L.length - 1], n = Math.max(2, Math.round(len / ds)), out = []; let j = 0;
    for (let i = 0; i <= n; i++) {
      const s = len * i / n; while (j < L.length - 2 && L[j + 1] < s) j++;
      const t = clamp((s - L[j]) / Math.max(1e-9, L[j + 1] - L[j]), 0, 1); out.push([lerp(pts[j][0], pts[j + 1][0], t), lerp(pts[j][1], pts[j + 1][1], t)]);
    }
    return { pts: out, len };
  }
  const curv = (a, b, c) => { // signed curvature through 3 points (positive = turning left, heading increases)
    const x1 = b[0] - a[0], z1 = b[1] - a[1], x2 = c[0] - b[0], z2 = c[1] - b[1], l1 = Math.hypot(x1, z1), l2 = Math.hypot(x2, z2), l3 = Math.hypot(c[0] - a[0], c[1] - a[1]);
    return 2 * (z1 * x2 - x1 * z2) / Math.max(1e-6, l1 * l2 * l3);
  };
  function limitCurvature(pts, minR) {
    const n = pts.length, kmax = 1 / minR; if (n < 16) return pts;
    for (let it = 0; it < 260; it++) {
      let worst = 0;
      for (let i = 5; i < n - 5; i++) {
        const k = Math.abs(curv(pts[i - 2], pts[i], pts[i + 2])); if (k <= kmax) continue; worst = Math.max(worst, k);
        for (let j = Math.max(3, i - 4); j <= Math.min(n - 4, i + 4); j++) { const f = 0.42 * (1 - Math.abs(j - i) / 5); pts[j] = [lerp(pts[j][0], (pts[j - 1][0] + pts[j + 1][0]) / 2, f), lerp(pts[j][1], (pts[j - 1][1] + pts[j + 1][1]) / 2, f)]; }
      }
      if (!worst) break;
    }
    return pts;
  }

  function network(attempt) {
    const rng = mulberry32((seed * 31 + attempt * 7919 + 5) | 0), nodes = [], links = []; coarse();
    const addNode = (x, z, kind, ex) => { nodes.push({ id: nodes.length, x, z, y: 0, r: 0, kind, ...ex }); return nodes.length - 1; };
    /* --- city streets --- */
    const { sx, sz, ax, az } = city, nx = sx.length, nz = sz.length, cn = [], pi = ax.indexOf(true, 1), pj = az.indexOf(true, 1);
    for (let i = 0; i < nx; i++) { cn.push([]); for (let j = 0; j < nz; j++) cn[i].push(i === pi + 1 && j === pj + 1 ? -1 : addNode(sx[i], sz[j], 'city')); }
    const deg = new Map(), bump = (n, d) => deg.set(n, (deg.get(n) || 0) + d), cl = [];
    for (let i = 0; i < nx; i++) for (let j = 0; j < nz; j++) for (const [di, dj] of [[1, 0], [0, 1]]) {
      const a = cn[i][j], b = i + di < nx && j + dj < nz ? cn[i + di][j + dj] : -1; if (a < 0 || b < 0) continue;
      const av = di ? az[j] : ax[i]; cl.push({ a, b, cls: av ? AVENUE : STREET }); bump(a, 1); bump(b, 1);
    }
    for (const l of cl) { if (l.cls === STREET && rng() < 0.09 && deg.get(l.a) > 3 && deg.get(l.b) > 3) { bump(l.a, -1); bump(l.b, -1); continue; } links.push({ ...l, city: true }); }
    /* --- gates: avenues leaving the city to approach nodes --- */
    const hubs = [], gateDir = new Map(), ii = [pi, ax.indexOf(true, pi + 1)], jj = [pj, az.indexOf(true, pj + 1)];
    for (const [i, j, ox, oz] of [...ii.flatMap((i) => [[i, nz - 1, 0, 1], [i, 0, 0, -1]]), ...jj.flatMap((j) => [[nx - 1, j, 1, 0], [0, j, -1, 0]])]) {
      const d = 250 + rng() * 110, h = addNode(sx[i] + ox * d, sz[j] + oz * d, 'hub', { gate: true });
      hubs.push(h); gateDir.set(h, Math.atan2(-ox, -oz)); links.push({ a: cn[i][j], b: h, cls: MAIN, city: true, gate: true });
    }
    /* --- rural hubs (dart throwing), plus one at the best mountain viewpoint --- */
    const o = {}, minD = (x, z) => { let m = 1e9; for (const h of hubs) m = Math.min(m, Math.hypot(nodes[h].x - x, nodes[h].z - z)); return m; };
    { let bs = -1e9, bx = 0, bz = 0; for (let c = 0; c < CG * CG; c++) { const x = -HALF + (c % CG + 0.5) * CCELL, z = -HALF + (Math.floor(c / CG) + 0.5) * CCELL;
        const v = CH[c] - 300 * slopeAt(x, z, 40) - Math.max(0, Math.hypot(x, z) - LAND_R * 0.72) * 0.2; if (v > bs) { bs = v; bx = x; bz = z; } }
      hubs.push(addNode(bx, bz, 'hub', { summit: true })); }
    for (let t = 0; t < 5200; t++) {
      const a = rng() * TAU, r = Math.sqrt(rng()) * LAND_R * 0.87, x = Math.sin(a) * r, z = Math.cos(a) * r;
      if (cityDist(x, z) < 640) continue; const h = natural(x, z, o); if (h < 6 || o.land < 0.97) continue;
      if (minD(x, z) < (o.snow > 0.5 ? 960 : 1130) || relief(x, z, 230) > (o.snow > 0.5 ? 34 : 17)) continue; // hubs sit on open ground, not on a mesa or a cliff
      hubs.push(addNode(x, z, 'hub'));
    }
    /* --- proximity graph (relative neighbourhood + some Gabriel edges): planar and connected --- */
    const cand = [], N = (h) => nodes[h];
    const hitsCity = (a, b) => { for (let k = 1; k < 24; k++) if (cityDist(lerp(a.x, b.x, k / 24), lerp(a.z, b.z, k / 24)) < 130) return true; return false; };
    for (let i = 0; i < hubs.length; i++) for (let j = i + 1; j < hubs.length; j++) {
      const A = N(hubs[i]), B = N(hubs[j]), d = Math.hypot(A.x - B.x, A.z - B.z); if (d > 3000 || hitsCity(A, B)) continue;
      let rn = true, gb = true;
      for (let k = 0; k < hubs.length; k++) { if (k === i || k === j) continue; const C = N(hubs[k]), a = Math.hypot(A.x - C.x, A.z - C.z), b = Math.hypot(B.x - C.x, B.z - C.z);
        if (Math.max(a, b) < d) rn = false; if (a * a + b * b < d * d) { gb = false; break; } }
      if (rn || gb) cand.push({ a: hubs[i], b: hubs[j], d, rn: rn && gb });
    }
    cand.sort((p, q) => p.d - q.d);
    const uf = nodes.map((_, i) => i), find = (i) => { while (uf[i] !== i) i = uf[i] = uf[uf[i]]; return i; }; for (const h of gateDir.keys()) uf[find(h)] = find([...gateDir.keys()][0]);
    const rural = [];
    for (const c of cand) { const a = find(c.a), b = find(c.b); if (a !== b) { uf[a] = b; c.tree = true; } }
    for (const c of cand) if (c.tree || (c.rn && rng() < 0.92) || (!c.rn && rng() < 0.34)) {
      const mx = (N(c.a).x + N(c.b).x) / 2, mz = (N(c.a).z + N(c.b).z) / 2; natural(mx, mz, o);
      c.snow = o.snow; c.cls = o.snow > 0.45 ? MOUNTAIN : !c.tree && rng() < (o.desert > 0.4 ? 0.62 : c.rn ? 0.2 : 0.5) ? DIRT : MAIN; rural.push(c);
    }
    for (const h of hubs) { // dead ends get a second way out when the graph offers one
      if (gateDir.has(h) || rural.filter((e) => e.a === h || e.b === h).length > 1) continue; const c = cand.find((q) => (q.a === h || q.b === h) && !rural.includes(q));
      if (c) { natural((N(c.a).x + N(c.b).x) / 2, (N(c.a).z + N(c.b).z) / 2, o); c.snow = o.snow; c.cls = o.snow > 0.45 ? MOUNTAIN : o.desert > 0.4 ? DIRT : MAIN; rural.push(c); } }
    const adjOf = () => { const m = new Map(hubs.map((h) => [h, []])); for (const e of rural) { m.get(e.a).push([e.b, e]); m.get(e.b).push([e.a, e]); } return m; };
    /* --- highway: a loop around the island plus two spurs into the city --- */
    const hwPath = (from, goal) => { const adj = adjOf(), D = new Map([[from, 0]]), pv = new Map(), q = new Heap(), done = new Set(); q.push(0, from);
      while (q.size) { const u = q.pop(); if (done.has(u)) continue; done.add(u); if (goal(u)) { const es = []; let c = u; while (c !== from) { const [p, e] = pv.get(c); es.push(e); c = p; } return es; }
        for (const [v, e] of adj.get(u)) { const w = D.get(u) + e.d * (1 + 3.5 * e.snow + (N(e.a).summit || N(e.b).summit ? 12 : 0)) * (e.cls === HIGHWAY ? 0.55 : 1); if (!(w >= D.get(v))) { D.set(v, w); pv.set(v, [u, e]); q.push(w, v); } } }
      return []; };
    { const n = 8, off = rng() * TAU, ring = []; const plain = hubs.filter((h) => !gateDir.has(h) && !N(h).summit);
      for (let k = 0; k < n; k++) { const a = off + k / n * TAU, r = LAND_R * 0.57, x = Math.sin(a) * r, z = Math.cos(a) * r; let b = -1, bd = 1e9; for (const h of plain) { const d = Math.hypot(N(h).x - x, N(h).z - z); if (d < bd) { bd = d; b = h; } } if (b >= 0 && !ring.includes(b)) ring.push(b); }
      for (let k = 0; k < ring.length; k++) for (const e of hwPath(ring[k], (u) => u === ring[(k + 1) % ring.length])) e.cls = HIGHWAY;
      const isHw = (u) => rural.some((e) => e.cls === HIGHWAY && (e.a === u || e.b === u)), gs = [...gateDir.keys()]; for (const g of [gs[0], gs[Math.min(3, gs.length - 1)]]) if (!isHw(g)) for (const e of hwPath(g, isHw)) e.cls = HIGHWAY; }
    /* --- keep junctions readable: at most 4 rural arms --- */
    const linked = (skip) => { const u = nodes.map((_, i) => i), f = (i) => { while (u[i] !== i) i = u[i] = u[u[i]]; return i; }; const g0 = [...gateDir.keys()]; for (const h of g0) u[f(h)] = f(g0[0]); for (const e of rural) if (e !== skip) u[f(e.a)] = f(e.b); const r = f(g0[0]); return hubs.every((h) => f(h) === r); };
    for (const h of hubs) for (;;) { const es = rural.filter((e) => e.a === h || e.b === h); if (es.length <= (gateDir.has(h) ? 3 : 4)) break;
      const cut = es.filter((e) => e.cls !== HIGHWAY && linked(e)).sort((p, q) => q.d - p.d)[0]; if (!cut) break; rural.splice(rural.indexOf(cut), 1); }
    /* --- leaving direction of every arm: spread apart, straight through at two-way hubs --- */
    const arm = new Map(); // `${hub}|${edge index}` -> heading
    for (const h of hubs) {
      const es = rural.filter((e) => e.a === h || e.b === h), L = es.map((e) => { const t = N(e.a === h ? e.b : e.a); return { e, h: Math.atan2(t.x - N(h).x, t.z - N(h).z), fix: false }; });
      if (gateDir.has(h)) L.push({ e: null, h: gateDir.get(h), fix: true });
      if (L.length === 2) { const [p, q] = L; if (q.fix) p.h = q.h + Math.PI; else if (p.fix) q.h = p.h + Math.PI; else { const m = Math.atan2(Math.sin(p.h) - Math.sin(q.h), Math.cos(p.h) - Math.cos(q.h)); p.h = m; q.h = m + Math.PI; } }
      else if (L.length > 2) { const gap = Math.min(1.15, TAU / L.length * 0.92), hw = L.filter((a) => a.e && a.e.cls === HIGHWAY);
        if (hw.length === 2 && !L.some((a) => a.fix)) { const [p, q] = hw, m = Math.atan2(Math.sin(p.h) - Math.sin(q.h), Math.cos(p.h) - Math.cos(q.h)); p.h = m; q.h = m + Math.PI; p.fix = q.fix = true; } // the highway runs straight through, other roads join it
        for (let it = 0; it < 60; it++) { for (const a of L) a.h = Math.atan2(Math.sin(a.h), Math.cos(a.h)); L.sort((a, b) => a.h - b.h);
          for (let k = 0; k < L.length; k++) { const p = L[k], q = L[(k + 1) % L.length]; let g = q.h - p.h; if (g < 0) g += TAU; if (g >= gap) continue; const f = (gap - g) * 0.5; if (!p.fix) p.h -= q.fix ? f * 2 : f; if (!q.fix) q.h += p.fix ? f * 2 : f; } } }
      for (const a of L) if (a.e) arm.set(h + '|' + cand.indexOf(a.e), a.h);
    }

    /* --- A* over the coarse grid: prefers gentle grades, avoids water, the city and existing roads --- */
    const NC2 = CG * CG, Gc = new Float32Array(NC2), from = new Int32Array(NC2), seen = new Uint32Array(NC2), shut = new Uint32Array(NC2), occ = new Float32Array(NC2), wnd = new Float32Array(NC2), blk = new Uint8Array(NC2), hp = new Heap();
    const DIR = [[1, 0], [0, 1], [-1, 0], [0, -1], [1, 1], [-1, 1], [-1, -1], [1, -1], [2, 1], [1, 2], [-1, 2], [-2, 1], [-2, -1], [-1, -2], [1, -2], [2, -1]], DL = DIR.map(([a, b]) => Math.hypot(a, b) * CCELL); let stamp = 0;
    for (let c = 0; c < NC2; c++) { const x = -HALF + (c % CG + 0.5) * CCELL, z = -HALF + (Math.floor(c / CG) + 0.5) * CCELL; wnd[c] = clamp(0.5 + 0.75 * NC.n(x * 0.0026 + attempt * 5, z * 0.0026), 0, 1); blk[c] = cityDist(x, z) < 175 ? 1 : 0; }
    function route(ax_, az_, bx_, bz_, cls, avoid, steep) {
      const gm = ROAD[cls].grade * steep, s = ccell(ax_, az_), t = ccell(bx_, bz_), ti = t % CG, tj = (t / CG) | 0, wk = cls === HIGHWAY ? 0.35 : cls === DIRT ? 1.5 : 1.0; stamp++; hp.clear();
      Gc[s] = 0; seen[s] = stamp; from[s] = -1; hp.push(0, s);
      while (hp.size) {
        const c = hp.pop(); if (shut[c] === stamp) continue; shut[c] = stamp; if (c === t) break; const ci = c % CG, cj = (c / CG) | 0;
        for (let k = 0; k < 16; k++) {
          const ni = ci + DIR[k][0], nj = cj + DIR[k][1]; if (ni < 2 || nj < 2 || ni > CG - 3 || nj > CG - 3) continue; const n = nj * CG + ni; if (shut[n] === stamp) continue;
          const gr = Math.abs(CH[n] - CH[c]) / DL[k] / gm; let w = DL[k] * (1 + 4 * gr * gr + (gr > 1 ? 24 * (gr - 1) : 0)) * (1 + wk * wnd[n]) * (1 + occ[n] * avoid);
          if (CH[n] < 3) w *= 5; if (blk[n]) w *= 70;
          const g = Gc[c] + w; if (seen[n] !== stamp || g < Gc[n]) { seen[n] = stamp; Gc[n] = g; from[n] = c; hp.push(g + Math.hypot(ni - ti, nj - tj) * CCELL, n); }
        }
      }
      const out = []; for (let c = t; c >= 0 && seen[c] === stamp; c = from[c]) out.push([-HALF + (c % CG + 0.5) * CCELL, -HALF + (Math.floor(c / CG) + 0.5) * CCELL]);
      return out.reverse();
    }
    const placed = new Map(); // coarse cell -> [x, z, w, link]
    const place = (l) => { for (let i = 0; i < l.pts.length; i += 2) { const [x, z] = l.pts[i], c = ccell(x, z); if (!placed.has(c)) placed.set(c, []); placed.get(c).push([x, z, ROAD[l.cls].w, l]);
      if (i % 4 === 0) { const ci = c % CG, cj = (c / CG) | 0; for (let b = -2; b <= 2; b++) for (let a = -2; a <= 2; a++) { const q = clamp(cj + b, 0, CG - 1) * CG + clamp(ci + a, 0, CG - 1); occ[q] = Math.max(occ[q], Math.abs(a) + Math.abs(b) < 3 ? 1 : 0.4); } } } };
    const conflicts = (l) => { let n = 0; const w = ROAD[l.cls].w, own = new Map();
      for (let i = 0; i < l.pts.length; i += 3) { const [x, z] = l.pts[i], ci = Math.floor(x / 40), cj = Math.floor(z / 40); // the road must not run right beside itself either
        for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) for (const j of own.get((ci + a) * 4096 + cj + b) || []) if (i - j > 34 && Math.hypot(l.pts[j][0] - x, l.pts[j][1] - z) < w * 2 + 20) n++;
        const k = ci * 4096 + cj; if (!own.has(k)) own.set(k, []); own.get(k).push(i); }
      for (let i = 0; i < l.pts.length; i += 2) { const [x, z] = l.pts[i], c = ccell(x, z);
        for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) for (const p of placed.get(c + b * CG + a) || []) {
          if (Math.hypot(p[0] - x, p[1] - z) > w + p[2] + 12) continue;
          const m = p[3], sh = [l.a, l.b].filter((q) => q === m.a || q === m.b); if (sh.some((q) => Math.hypot(nodes[q].x - x, nodes[q].z - z) < 72 && Math.hypot(nodes[q].x - p[0], nodes[q].z - p[1]) < 72)) continue; n++; } }
      return n; };
    for (const l of links) { const A = nodes[l.a], B = nodes[l.b], r = resample([[A.x, A.z], [B.x, B.z]], DS); l.pts = r.pts; l.len = r.len; place(l); }
    let bad = 0; const order = rural.slice().sort((p, q) => (q.cls === HIGHWAY) - (p.cls === HIGHWAY) || (!!q.tree) - (!!p.tree) || p.d - q.d);
    for (const e of order) {
      const A = nodes[e.a], B = nodes[e.b], k = cand.indexOf(e), ha = arm.get(e.a + '|' + k), hb = arm.get(e.b + '|' + k), R = ROAD[e.cls]; let ok = false, l = null;
      const reach = e.cls === HIGHWAY ? 105 : 78;
      for (const [avoid, steep] of [[9, 0.92], [40, 1.15], [160, 1.5], [160, 2.2]]) {
        const a2 = [A.x + Math.sin(ha) * reach, A.z + Math.cos(ha) * reach], b2 = [B.x + Math.sin(hb) * reach, B.z + Math.cos(hb) * reach], path = route(a2[0], a2[1], b2[0], b2[1], e.cls, avoid, steep);
        const P = [[A.x, A.z], [A.x + Math.sin(ha) * reach * 0.5, A.z + Math.cos(ha) * reach * 0.5], a2]; let last = a2;
        for (let i = R.cp; i < path.length - 1; i += R.cp) { const q = path[Math.round(i)]; if (!q || Math.hypot(q[0] - last[0], q[1] - last[1]) < 44 || Math.hypot(q[0] - b2[0], q[1] - b2[1]) < 60) continue; P.push(q); last = q; }
        P.push(b2, [B.x + Math.sin(hb) * reach * 0.5, B.z + Math.cos(hb) * reach * 0.5], [B.x, B.z]);
        let r = resample(bspline(P, 10), DS); r = resample(limitCurvature(r.pts, R.minR), DS);
        l = { a: e.a, b: e.b, cls: e.cls, pts: r.pts, len: r.len, d: e.d, tree: e.tree }; if (path.length > 1 && !conflicts(l)) { ok = true; break; }
      }
      if (!ok) { const rest = linked(e); rural.splice(rural.indexOf(e), 1); if (rest) continue; rural.push(e); bad++; }
      links.push(l); place(l);
    }
    // gates that lead nowhere are closed
    for (const h of gateDir.keys()) if (!links.some((l) => !l.gate && (l.a === h || l.b === h))) links.splice(links.findIndex((l) => l.gate && l.b === h), 1);
    return { nodes, links, bad };
  }

  /* ---------- junction shapes: where each arm's ribbon stops, and the asphalt polygon that joins them ---------- */
  function junctions(nodes, links) {
    for (const n of nodes) n.arms = [];
    links.forEach((l, i) => { const P = l.pts, m = P.length - 1, q = Math.min(4, m); nodes[l.a].arms.push({ l: i, end: 0, h: Math.atan2(P[q][0] - P[0][0], P[q][1] - P[0][1]), w: ROAD[l.cls].w, t: 0 });
      nodes[l.b].arms.push({ l: i, end: 1, h: Math.atan2(P[m - q][0] - P[m][0], P[m - q][1] - P[m][1]), w: ROAD[l.cls].w, t: 0 }); });
    for (const n of nodes) {
      const A = n.arms.sort((p, q) => p.h - q.h), m = A.length, cty = n.kind === 'city'; if (!m) continue;
      if (m === 1) { A[0].t = A[0].w + 6; n.cap = A[0].w + 6; }
      const gap = (k) => { let g = A[(k + 1) % m].h - A[k].h; if (g <= 1e-6) g += TAU; return g; };
      if (m > 1) for (let k = 0; k < m; k++) { const p = A[k], q = A[(k + 1) % m], g = gap(k), s = Math.sin(g), f = cty ? 5.5 : 8; if (g > Math.PI - 0.1) { p.t = Math.max(p.t, 5); q.t = Math.max(q.t, 5); continue; }
        p.t = Math.max(p.t, clamp((q.w + p.w * Math.cos(g)) / s, 0, 48) + f); q.t = Math.max(q.t, clamp((p.w + q.w * Math.cos(g)) / s, 0, 48) + f); }
      const poly = [], open = [], put = (x, z, o) => { poly.push(x, z); open.push(o); };
      for (let k = 0; k < m; k++) {
        const p = A[k], q = A[(k + 1) % m], sn = Math.sin(p.h), cs = Math.cos(p.h), s2 = Math.sin(q.h), c2 = Math.cos(q.h);
        const L = [n.x + sn * p.t + cs * p.w, n.z + cs * p.t - sn * p.w], Rr = [n.x + s2 * q.t - c2 * q.w, n.z + c2 * q.t + s2 * q.w];
        put(n.x + sn * p.t - cs * p.w, n.z + cs * p.t + sn * p.w, 1); put(L[0], L[1], 0);       // right corner -> left corner is the opening of this arm
        if (m === 1) { for (let i = 1; i < 14; i++) { const a = p.h + 0.75 + (TAU - 1.5) * i / 14; put(n.x + Math.sin(a) * n.cap, n.z + Math.cos(a) * n.cap, 0); } continue; }
        const g = gap(k), s = Math.sin(g); let C; if (Math.abs(s) > 0.12) { const t = clamp((q.w + p.w * Math.cos(g)) / s, -60, 60); C = [n.x + sn * t + cs * p.w, n.z + cs * t - sn * p.w]; } else C = [(L[0] + Rr[0]) / 2, (L[1] + Rr[1]) / 2];
        for (let i = 1; i < 8; i++) { const t = i / 8, u = 1 - t; put(u * u * L[0] + 2 * u * t * C[0] + t * t * Rr[0], u * u * L[1] + 2 * u * t * C[1] + t * t * Rr[1], 0); }
      }
      n.poly = new Float32Array(poly); n.open = new Uint8Array(open); n.r = 0; for (let i = 0; i < poly.length; i += 2) n.r = Math.max(n.r, Math.hypot(poly[i] - n.x, poly[i + 1] - n.z));
      for (const a of A) { const l = links[a.l]; if (a.end) l.tb = a.t; else l.ta = a.t; }
    }
  }

  function gauss(y, sig) { // gaussian blur with clamped ends
    const n = y.length, r = Math.max(1, Math.ceil(sig * 2.5)), k = new Float64Array(r + 1), out = new Float64Array(n); for (let i = 0; i <= r; i++) k[i] = Math.exp(-0.5 * (i / sig) ** 2);
    for (let i = 0; i < n; i++) { let s = y[i], w = 1; for (let j = 1; j <= r; j++) { s += k[j] * (y[Math.max(0, i - j)] + y[Math.min(n - 1, i + j)]); w += 2 * k[j]; } out[i] = s / w; } return out;
  }

  function generate() {
    let best = null; for (let a = 0; a < 6; a++) { const d = network(a); if (!best || d.bad < best.bad) best = d; if (!d.bad) break; }
    const { nodes, links } = best, o = {}; junctions(nodes, links);
    for (const n of nodes) { if (n.kind === 'city') { n.y = natural(n.x, n.z); continue; } let s = natural(n.x, n.z), c = 1; for (let k = 0; k < 8; k++) { s += natural(n.x + Math.sin(k) * 32, n.z + Math.cos(k) * 32); c++; } n.y = Math.max(4.5, s / c); }
    let total = 0; for (const l of links) { l.n = l.pts.length - 1; l.off = total; total += l.n + 1; }
    const nl = links.length, E = { count: nl, a: new Int16Array(nl), b: new Int16Array(nl), cls: new Uint8Array(nl), n: new Int32Array(nl), off: new Int32Array(nl), len: new Float32Array(nl), ta: new Float32Array(nl), tb: new Float32Array(nl), city: new Uint8Array(nl) };
    const F = () => new Float32Array(total), S = { count: total, x: F(), z: F(), y: F(), tx: F(), tz: F(), bank: F(), k: F(), br: F(), snow: F(), desert: F(), rf: new Uint8Array(total), e: new Uint16Array(total) };
    links.forEach((l, li) => {
      const n = l.n, ds = l.len / n, R = ROAD[l.cls], ya = nodes[l.a].y, yb = nodes[l.b].y, P = l.pts, g = new Float64Array(n + 1), D = l.off, fa = l.ta + 7, fb = l.tb + 7;
      Object.assign(E, {}); E.a[li] = l.a; E.b[li] = l.b; E.cls[li] = l.cls; E.n[li] = n; E.off[li] = D; E.len[li] = l.len; E.ta[li] = l.ta; E.tb[li] = l.tb; E.city[li] = l.city ? 1 : 0;
      for (let i = 0; i <= n; i++) { g[i] = natural(P[i][0], P[i][1], o); S.snow[D + i] = o.snow; S.desert[D + i] = o.desert; S.x[D + i] = P[i][0]; S.z[D + i] = P[i][1]; S.e[D + i] = li;
        const p = P[Math.max(0, i - 1)], q = P[Math.min(n, i + 1)], L = Math.hypot(q[0] - p[0], q[1] - p[1]) || 1; S.tx[D + i] = (q[0] - p[0]) / L; S.tz[D + i] = (q[1] - p[1]) / L; }
      // vertical alignment: smoothed terrain, flat at both junctions, limited grade
      let y = gauss(g.map((v) => Math.max(v, 3.8)), Math.max(1, R.sig / ds)); const bl = Math.max(8, Math.min(120, (l.len - fa - fb) * 0.5)), gr = Math.max(R.grade, Math.abs(yb - ya) / Math.max(12, l.len - fa - fb) * 1.12);
      for (let i = 0; i <= n; i++) { const s = i * ds; y[i] = lerp(ya, y[i], smooth(fa, fa + bl, s)); y[i] = lerp(yb, y[i], smooth(fb, fb + bl, l.len - s)); }
      for (let r = 0; r < 2; r++) { y[0] = ya; for (let i = 1; i <= n; i++) y[i] = i * ds <= fa ? ya : clamp(y[i], y[i - 1] - gr * ds, y[i - 1] + gr * ds); y[n] = yb; for (let i = n - 1; i >= 0; i--) y[i] = l.len - i * ds <= fb ? yb : clamp(y[i], y[i + 1] - gr * ds, y[i + 1] + gr * ds); }
      y = gauss(y, l.city ? 2 : 4.5); for (let i = 0; i <= n; i++) { const s = i * ds; y[i] = lerp(ya, y[i], smooth(l.ta + 1, fa + 26, s)); y[i] = lerp(yb, y[i], smooth(l.tb + 1, fb + 26, l.len - s)); S.y[D + i] = y[i]; }
      // curvature and superelevation
      let k = new Float64Array(n + 1); for (let i = 2; i < n - 1; i++) k[i] = curv(P[i - 2], P[i], P[i + 2]); k = gauss(k, 3);
      for (let i = 0; i <= n; i++) { const s = i * ds, f = smooth(l.ta + 2, l.ta + 40, s) * smooth(l.tb + 2, l.tb + 40, l.len - s); S.k[D + i] = k[i]; S.bank[D + i] = l.city ? 0 : clamp(k[i] * R.v * R.v / 9.81 * 0.3, -0.07, 0.07) * f; }
      // bridges over water and deep dips
      if (!l.city) { const b = new Float64Array(n + 1); for (let i = 0; i <= n; i++) b[i] = i * ds > fa + 10 && l.len - i * ds > fb + 10 && (y[i] - g[i] > (l.cls === MOUNTAIN ? 8.5 : l.cls === DIRT ? 7 : 6) || g[i] < 0.8) ? 1 : 0;
        for (let i = 0; i <= n;) { if (!b[i]) { i++; continue; } let j = i; while (j <= n && b[j]) j++; if (j - i < 7) for (let q = i; q < j; q++) b[q] = 0; i = j; }
        for (let i = 0; i <= n;) { if (b[i]) { i++; continue; } let j = i; while (j <= n && !b[j]) j++; if (i > 0 && j <= n && j - i < 6) for (let q = i; q < j; q++) b[q] = 1; i = j; }
        for (let i = 0; i <= n; i++) S.br[D + i] = b[i];
        // guard rails: bridges, drops beside the road, the outside of sharp bends, highway verges; central barrier on highways
        const L = new Uint8Array(n + 1), Rr = new Uint8Array(n + 1), off = R.w + R.sh;
        for (let i = 0; i <= n; i++) { const s = i * ds; if (s < l.ta + 12 || l.len - s < l.tb + 12) continue; if (b[i]) { L[i] = Rr[i] = 1; S.rf[D + i] |= 8; continue; } if (l.cls === DIRT) continue;
          for (const sd of [1, -1]) { const nx_ = P[i][0] + sd * S.tz[D + i] * (off + 12), nz_ = P[i][1] - sd * S.tx[D + i] * (off + 12), drop = y[i] - natural(nx_, nz_), out = k[i] * sd < 0 && Math.abs(k[i]) > 1 / 95;
            if (drop > (l.cls === MOUNTAIN ? 3 : 4.2) || (out && drop > 0.6) || (l.cls === HIGHWAY && hashI(Math.floor(s / 180), li * 2 + sd, seed) < 0.55)) (sd > 0 ? L : Rr)[i] = 1; } }
        for (const A of [L, Rr]) { for (let i = 0; i <= n;) { if (A[i]) { i++; continue; } let j = i; while (j <= n && !A[j]) j++; if (i > 0 && j <= n && j - i < 7) for (let q = i; q < j; q++) A[q] = 1; i = j; } for (let i = 0; i <= n;) { if (!A[i]) { i++; continue; } let j = i; while (j <= n && A[j]) j++; if (j - i < 6) for (let q = i; q < j; q++) A[q] = 0; i = j; } }
        for (let i = 0; i <= n; i++) S.rf[D + i] |= L[i] | (Rr[i] << 1);
        if (l.cls === HIGHWAY) for (let i = 0; i <= n; i++) { const s = i * ds; if (s > l.ta + 26 && l.len - s > l.tb + 26) S.rf[D + i] |= 4; } }
    });
    const NS = nodes.map((n) => ({ id: n.id, x: n.x, z: n.z, y: n.y, r: n.r, kind: n.kind, gate: !!n.gate, summit: !!n.summit, cap: n.cap || 0, poly: n.poly, open: n.open, arms: n.arms.map((a) => ({ e: a.l, end: a.end, h: a.h, w: a.w, t: a.t })) }));
    return { seed, nodes: NS, E, S, CH, CB, bad: best.bad };
  }

  /* ============================================================
     QUERIES: nearest road, terrain height, driving surface
     ============================================================ */
  if (!data) data = generate();
  const { nodes, E, S } = data; CH = data.CH; CB = data.CB;
  const N1 = new Int32Array(NG * NG).fill(-1), N2 = new Int32Array(NG * NG).fill(-1), JN = new Int16Array(NG * NG).fill(-1);
  const ncell = (x, z) => clamp(((z + HALF) / NCELL) | 0, 0, NG - 1) * NG + clamp(((x + HALF) / NCELL) | 0, 0, NG - 1);
  { // every cell remembers the two nearest pieces of road (different roads, or far-apart parts of a switchback)
    const D1 = new Float32Array(NG * NG).fill(1e9), D2 = new Float32Array(NG * NG).fill(1e9), R = Math.ceil(INFL / NCELL), lim = (INFL + 9) ** 2, Se = S.e;
    for (let e = 0; e < E.count; e++) for (let i = 0, n = E.n[e], off = E.off[e]; i <= n; i += i + 2 > n && i < n ? 1 : 2) {
      const g = off + i, x = S.x[g], z = S.z[g], ci = ((x + HALF) / NCELL) | 0, cj = ((z + HALF) / NCELL) | 0;
      for (let b = cj - R; b <= cj + R; b++) { if (b < 0 || b >= NG) continue; const dz = -HALF + (b + 0.5) * NCELL - z;
        for (let a = ci - R; a <= ci + R; a++) { if (a < 0 || a >= NG) continue; const dx = -HALF + (a + 0.5) * NCELL - x, d = dx * dx + dz * dz; if (d > lim) continue;
          const c = b * NG + a, q = N1[c], same = q >= 0 && Se[q] === e && Math.abs(q - g) < 26;
          if (d < D1[c]) { if (!same) { N2[c] = q; D2[c] = D1[c]; } N1[c] = g; D1[c] = d; } else if (!same && d < D2[c]) { N2[c] = g; D2[c] = d; } } }
    }
    for (const n of nodes) { if (!n.poly) continue; const rr = n.r + 9, k = Math.ceil(rr / NCELL) + 1, ci = ((n.x + HALF) / NCELL) | 0, cj = ((n.z + HALF) / NCELL) | 0;
      for (let b = cj - k; b <= cj + k; b++) for (let a = ci - k; a <= ci + k; a++) { if (a < 0 || b < 0 || a >= NG || b >= NG) continue; if (Math.hypot(-HALF + (a + 0.5) * NCELL - n.x, -HALF + (b + 0.5) * NCELL - n.z) > rr + 9) continue;
        const c = b * NG + a, o = JN[c]; if (o < 0 || Math.hypot(nodes[o].x - (-HALF + (a + 0.5) * NCELL), nodes[o].z - (-HALF + (b + 0.5) * NCELL)) > Math.hypot(n.x - (-HALF + (a + 0.5) * NCELL), n.z - (-HALF + (b + 0.5) * NCELL))) JN[c] = n.id; } }
  }
  const mkR = () => ({ e: -1, i: 0, s: 0, u: 0, d: 0, y: 0, w: 0, sh: 0, bank: 0, br: 0, snow: 0, cls: 0, cam: 0, tx: 0, tz: 1, k: 0, over: false, wt: 0, ty: 0, rf: 0, dEnd: 0 });
  const RA = mkR(), RB = mkR();
  // Project a point onto the road near sample g: s = distance along it, u = signed offset (positive = left of the direction of travel)
  function project(g, x, z, o) {
    const e = S.e[g], off = E.off[e], n = E.n[e], len = E.len[e], ds = len / n; let i = g - off, t = 0;
    for (let k = 0; k < 6; k++) { // Newton steps along the curve; 1 - k*u is how much an offset curve is stretched relative to the centre line
      const q = off + i, a = x - S.x[q], b = z - S.z[q], st = 1 - (a * S.tz[q] - b * S.tx[q]) * S.k[q]; t = (a * S.tx[q] + b * S.tz[q]) / (ds * (st > 0.35 ? st : 0.35));
      if (t > -0.6 && t < 0.6) break; const ni = clamp(i + Math.round(t), 0, n); if (ni === i) break; i = ni; }
    { const q = off + i, a0 = x - S.x[g], b0 = z - S.z[g], a1 = x - S.x[q], b1 = z - S.z[q];
      if ((a1 * S.tz[q] - b1 * S.tx[q]) * S.k[q] > 0.6 || a1 * a1 + b1 * b1 > a0 * a0 + b0 * b0 + 0.5) { // near or beyond the centre of a tight bend: search for the closest sample instead
        let bd = 1e18; const g0 = g - off, hi = Math.min(n, g0 + 15); for (let j = Math.max(0, g0 - 15); j <= hi; j++) { const a = x - S.x[off + j], b = z - S.z[off + j], d = a * a + b * b; if (d < bd) { bd = d; i = j; } }
        t = clamp(((x - S.x[off + i]) * S.tx[off + i] + (z - S.z[off + i]) * S.tz[off + i]) / ds, -0.5, 0.5); } }
    const p = clamp(i + t, 0, n), i0 = Math.min(p | 0, n - 1), f = p - i0, a = off + i0, b = a + 1; let tx = S.tx[a] + (S.tx[b] - S.tx[a]) * f, tz = S.tz[a] + (S.tz[b] - S.tz[a]) * f; const il = 1 / Math.sqrt(tx * tx + tz * tz); tx *= il; tz *= il;
    const px = x - (S.x[a] + (S.x[b] - S.x[a]) * f), pz = z - (S.z[a] + (S.z[b] - S.z[a]) * f), al = i + t < 0 || i + t > n ? px * tx + pz * tz : 0, R = ROAD[E.cls[e]];
    const y0 = S.y[i0 > 0 ? a - 1 : a], y1 = S.y[a], y2 = S.y[b], y3 = S.y[i0 < n - 1 ? b + 1 : b];
    o.e = e; o.i = i0; o.g = f < 0.5 ? a : b; o.s = p * ds; o.u = px * tz - pz * tx; o.d = Math.sqrt(px * px + pz * pz); o.over = al !== 0; o.tx = tx; o.tz = tz; o.w = R.w; o.sh = R.sh; o.cls = E.cls[e];
    o.y = y1 + 0.5 * f * (y2 - y0 + f * (2 * y0 - 5 * y1 + 4 * y2 - y3 + f * (3 * (y1 - y2) + y3 - y0)));
    o.bank = S.bank[a] + (S.bank[b] - S.bank[a]) * f; o.br = S.br[a] + (S.br[b] - S.br[a]) * f; o.snow = S.snow[a] + (S.snow[b] - S.snow[a]) * f; o.k = S.k[a]; o.rf = S.rf[o.g];
    const da = o.s - E.ta[e], db = len - o.s - E.tb[e]; o.dEnd = da < db ? da : db; o.cam = o.dEnd > 15 ? 1 : smooth(1, 15, o.dEnd); return o;
  }
  // Height of the road's cross-section relative to its centre line
  function section(cls, u, w, sh, cam) {
    const a = u < 0 ? -u : u;
    if (cls === AVENUE || cls === STREET) { if (a <= w) return 0.05 * cam * (1 - (a / w) * (a / w)); if (a < w + 0.22) return 0.13 * (a - w) / 0.22; if (a < w + sh) return 0.13; return 0.13 - 0.6 * Math.min(1, (a - w - sh) / 0.8); }
    if (a <= w) return (cls === DIRT ? 0.03 : 0.07) * cam * (1 - (a / w) * (a / w)); if (a < w + sh) return -0.08 * (a - w) / sh; return -0.08 - 0.6 * Math.min(1, (a - w - sh) / 0.9);
  }
  const roadY = (R) => (R.dEnd < 0 || R.over || Math.abs(R.u) > R.w + R.sh + 0.9 ? -1e9 : R.y - clamp(R.u, -R.w - R.sh, R.w + R.sh) * R.bank + section(R.cls, R.u, R.w, R.sh, R.cam));
  function inPoly(P, x, z) { let c = false; for (let i = 0, j = P.length - 2; i < P.length; j = i, i += 2) if ((P[i + 1] > z) !== (P[j + 1] > z) && x < (P[j] - P[i]) * (z - P[i + 1]) / (P[j + 1] - P[i + 1]) + P[i]) c = !c; return c; }
  function nodeAt(c, x, z, grow) { const j = JN[c]; if (j < 0) return null; const n = nodes[j], dx = x - n.x, dz = z - n.z, d = Math.sqrt(dx * dx + dz * dz); if (d > n.r + grow) return null; const f = d > grow + 0.01 ? (d - grow) / d : 0; return inPoly(n.poly, n.x + dx * f, n.z + dz * f) ? n : null; }
  function influence(R, h0) { // how strongly this road levels the ground here (R.wt) and to which height (R.ty)
    const cty = R.cls === AVENUE || R.cls === STREET, inner = R.w + R.sh * 0.95, y = R.y - clamp(R.u, -inner, inner) * R.bank, D = clamp(8 + Math.abs(h0 - y) * 2.05, 12, 69), a = R.d - inner;
    R.wt = (1 - smooth(0, D, a)) * (1 - R.br); R.ty = y - (cty ? 0.3 - 0.42 * smooth(0, 1.6, a) : 0.34 - 0.36 * smooth(0, 3, a)) + (cty || R.cls === DIRT ? 0 : R.snow * 0.55 * smooth(0.4, 2.2, a) * (1 - smooth(3, 8, a)));
  }
  // Terrain mesh height. lower > 0 (coarse meshes) sinks the ground under roads so big triangles cannot poke through.
  function terrain(x, z, o, lower) {
    const h0 = natural(x, z, o), c = ncell(x, z), g1 = N1[c]; if (o) { o.road = 0; o.dRoad = 1e9; } if (g1 < 0) return h0;
    project(g1, x, z, RA); influence(RA, h0); let h, k = RA.wt; const g2 = N2[c];
    if (g2 >= 0) { project(g2, x, z, RB); influence(RB, h0); const p = RA.wt / (1.0002 - RA.wt), q = RB.wt / (1.0002 - RB.wt), m = p + q; k = Math.max(RA.wt, RB.wt); h = m > 1e-6 ? lerp(h0, (p * RA.ty + q * RB.ty) / m, k) : h0; }
    else h = lerp(h0, RA.ty, k);
    if (lower > 0) { for (const R of g2 >= 0 ? [RA, RB] : [RA]) if (R.br < 0.5 && R.d < R.w + R.sh + lower) h = Math.min(h, R.y - Math.abs(R.bank) * R.w - 0.34 - lower * 0.045); }
    for (let q = 0; q < (g2 >= 0 ? 2 : 1); q++) { const R = q ? RB : RA; if (R.br > 0.01) h = Math.min(h, R.y - 1.7 + Math.max(0, R.d - R.w - R.sh - 1) * 1.25 + (1 - R.br) * 1.35); } // hillsides never poke through a bridge deck
    const n = nodeAt(c, x, z, lower > 0 ? 2.5 + lower : 2.2); if (n) h = Math.min(h, n.y - 0.3 - (lower > 0 ? lower * 0.045 : 0));
    if (o) { o.road = k; o.dRoad = Math.min(RA.d - RA.w - RA.sh, g2 >= 0 ? RB.d - RB.w - RB.sh : 1e9); }
    return h;
  }
  // Height you drive on: junctions, road ribbons, then terrain
  function ground(x, z) {
    const c = ncell(x, z); if (JN[c] >= 0) { const n = nodeAt(c, x, z, 0); if (n) return n.y; }
    const g1 = N1[c]; let best = -1e9;
    if (g1 >= 0) { project(g1, x, z, RA); best = roadY(RA); if (best > -1e8 && Math.abs(RA.u) <= RA.w + 1e-3) return best; const g2 = N2[c]; if (g2 >= 0) { project(g2, x, z, RB); const b = roadY(RB); if (b > best) best = b; if (b > -1e8 && Math.abs(RB.u) <= RB.w) return b; } }
    if (JN[c] >= 0) { const m = nodeAt(c, x, z, 3.4); if (m && m.kind === 'city' && m.y + 0.13 > best) best = m.y + 0.13; }
    const h = terrain(x, z, null, 0); return h > best ? h : best;
  }
  const GRIP = [1.0, 0.56, 0.76, 0.64, 0.42, 0.55, 0.96, 0.3, 0.84], DRAG = [0, 0.012, 0.03, 0.085, 0.15, 0.13, 0.005, 1.5, 0.02], BUMP = [0.0, 0.25, 0.7, 0.8, 0.45, 0.5, 0.1, 0.1, 0.5];
  const W = {};
  // Everything physics, audio and particles need to know about the ground at a point
  function surface(x, z, o) {
    const c = ncell(x, z); let mat = -1, y, sn = 0, road = null; o.edge = -1; o.u = 0; o.w = 0; o.node = -1; o.bridge = false; o.cls = -1;
    const n = nodeAt(c, x, z, 0); natural(x, z, W); sn = smooth(0.35, 0.72, W.snow);
    if (n) { y = n.y; o.node = n.id; mat = n.arms.every((a) => E.cls[a.e] === DIRT) ? MAT.DIRTROAD : MAT.ASPHALT; o.cls = E.cls[n.arms[0].e]; }
    else { const g1 = N1[c]; if (g1 >= 0) { project(g1, x, z, RA); const a = roadY(RA); if (a > -1e8) { road = RA; y = a; } const g2 = N2[c]; if (g2 >= 0) { project(g2, x, z, RB); const b = roadY(RB); if (b > -1e8 && (!road || Math.abs(RB.u) - RB.w < Math.abs(RA.u) - RA.w)) { road = RB; y = b; } } }
      if (road) { const a = Math.abs(road.u), cty = road.cls === AVENUE || road.cls === STREET; o.edge = road.e; o.s = road.s; o.u = road.u; o.w = road.w; o.cls = road.cls; o.bridge = road.br > 0.5; mat = a <= road.w ? (road.cls === DIRT ? MAT.DIRTROAD : MAT.ASPHALT) : cty ? MAT.PAVE : MAT.SHOULDER; }
      if (!road || Math.abs(road.u) > road.w) { const m = nodeAt(c, x, z, 3.4), t = m && m.kind === 'city' ? m.y + 0.13 : terrain(x, z, null, 0); if (!road || t > y) { y = t; if (!road || t > y + 0.02) mat = W.city > 0.5 ? MAT.PAVE : W.desert > 0.5 || W.beach > 0.5 || y < 2.4 ? MAT.SAND : MAT.GRASS; } } }
    const offroad = mat === MAT.GRASS || mat === MAT.SAND || mat === MAT.PAVE, sm = offroad ? MAT.SNOW : MAT.SNOWROAD; if (y < SEA - 0.25) mat = MAT.WATER;
    o.y = y; o.snow = W.snow; o.desert = W.desert; o.cityW = W.city; o.beach = W.beach; o.forest = W.forest; o.autumn = W.autumn; o.land = W.land; if (mat === MAT.WATER) sn = 0;
    o.grip = lerp(GRIP[mat], GRIP[sm], sn); o.drag = lerp(DRAG[mat], DRAG[sm], sn); o.bump = lerp(BUMP[mat], BUMP[sm], sn); o.mat = sn > 0.5 ? sm : mat; o.offroad = o.mat === MAT.GRASS || o.mat === MAT.SNOW || o.mat === MAT.SAND || o.mat === MAT.WATER || (mat === MAT.PAVE && !road && !n); return o;
  }
  function roadFrame(x, z, o) { const g = N1[ncell(x, z)]; return g < 0 ? null : project(g, x, z, o || mkR()); }
  function roadFrame2(x, z, o) { const g = N2[ncell(x, z)]; return g < 0 ? null : project(g, x, z, o || mkR()); }
  function nearestRoad(x, z, filter) { // closest centre-line sample anywhere on the map
    let b = -1, bd = 1e18; for (let g = 0; g < S.count; g += 2) { if (filter && !filter(E.cls[S.e[g]], g)) continue; const dx = S.x[g] - x, dz = S.z[g] - z, d = dx * dx + dz * dz; if (d < bd) { bd = d; b = g; } } return b;
  }

  /* ============================================================
     CITY BUILDINGS + ROADSIDE FURNITURE
     ============================================================ */
  const BS = 8, FS = 6; // building: cx, cz, half width, half depth, base y, height, style, seed. furniture: x, y, z, yaw, type, radius
  const FT = { LAMP: 0, HWLAMP: 1, HYDRANT: 2, TRASH: 3, BENCH: 4, CHEV_L: 5, CHEV_R: 6, POLE: 7, SIGNAL: 8, CONE: 9, BILLBOARD: 10, PALM: 11, TREE: 12, BARREL: 13, HAY: 14, CRATE: 15, UMBRELLA: 16, LOUNGER: 17, TOWER: 18 };
  const cityEdge = new Map(); for (let e = 0; e < E.count; e++) if (E.city[e]) { cityEdge.set(E.a[e] + '|' + E.b[e], e); cityEdge.set(E.b[e] + '|' + E.a[e], e); }
  const { sx, sz } = city, nx = sx.length, nz = sz.length, pi = city.ax.indexOf(true, 1), pj = city.az.indexOf(true, 1);
  const cityNode = (() => { const m = new Map(); for (const n of nodes) if (n.kind === 'city') m.set(Math.round(n.x * 4) + '|' + Math.round(n.z * 4), n.id); return (i, j) => { const v = m.get(Math.round(sx[i] * 4) + '|' + Math.round(sz[j] * 4)); return v === undefined ? -1 : v; }; })();
  const PARK = { x0: sx[pi], x1: sx[pi + 2], z0: sz[pj], z1: sz[pj + 2] };
  function genBuildings() {
    const r = mulberry32(seed ^ 0x2545f491), out = [], wOf = (a, b, av) => (cityEdge.has(a + '|' + b) ? ROAD[av ? AVENUE : STREET].w + ROAD[av ? AVENUE : STREET].sh + 0.7 : 1.2);
    const put = (x0, x1, z0, z1, h, style) => { const cx = (x0 + x1) / 2, cz = (z0 + z1) / 2, hw = (x1 - x0) / 2, hd = (z1 - z0) / 2; if (hw < 3 || hd < 3) return null;
      let y = 1e9; for (const a of [-1, 0, 1]) for (const b of [-1, 0, 1]) y = Math.min(y, natural(cx + a * hw, cz + b * hd)); const b = [cx, cz, hw, hd, y - 1.2, h + 1.2, style, r() * 1000]; out.push(...b); return b; };
    for (let i = 0; i < nx - 1; i++) for (let j = 0; j < nz - 1; j++) {
      if (i >= pi && i < pi + 2 && j >= pj && j < pj + 2) continue; // central park
      const n00 = cityNode(i, j), n10 = cityNode(i + 1, j), n01 = cityNode(i, j + 1), n11 = cityNode(i + 1, j + 1);
      const x0 = sx[i] + wOf(n00, n01, city.ax[i]), x1 = sx[i + 1] - wOf(n10, n11, city.ax[i + 1]), z0 = sz[j] + wOf(n00, n10, city.az[j]), z1 = sz[j + 1] - wOf(n01, n11, city.az[j + 1]);
      const mx = (x0 + x1) / 2, mz = (z0 + z1) / 2, dt = Math.exp(-((mx - city.dtx) ** 2 + (mz - city.dtz) ** 2) / (330 * 330)), roll = r();
      if (roll < 0.05) continue; // open plaza
      if (dt > 0.42 && roll < 0.8) { // downtown: podiums with towers
        const cols = r() < 0.5 ? 1 : 2, rows = r() < 0.4 ? 1 : 2, gx = 5, W_ = (x1 - x0 - gx * (cols - 1)) / cols, H_ = (z1 - z0 - gx * (rows - 1)) / rows;
        for (let a = 0; a < cols; a++) for (let b = 0; b < rows; b++) { const ax = x0 + a * (W_ + gx), az = z0 + b * (H_ + gx), h = (46 + 150 * Math.pow(r(), 1.35)) * (0.42 + 0.72 * dt), ph = 6 + r() * 8, sh = 0.1 + r() * 0.13;
          put(ax, ax + W_, az, az + H_, ph, 4); const tx0 = ax + W_ * sh, tx1 = ax + W_ * (1 - sh), tz0 = az + H_ * sh, tz1 = az + H_ * (1 - sh), st = r() < 0.6 ? 0 : 2; const y0 = put(tx0, tx1, tz0, tz1, h, st);
          if (y0 && h > 90 && r() < 0.6) { const k = 0.2; put(lerp(tx0, tx1, k), lerp(tx1, tx0, k), lerp(tz0, tz1, k), lerp(tz1, tz0, k), h * (1.14 + r() * 0.14), st); } } continue; }
      // perimeter blocks: a row of buildings along every street, courtyard inside
      const dep = Math.min(17 + r() * 7, (z1 - z0) * 0.42, (x1 - x0) * 0.42), base = 8 + 34 * dt + r() * 7;
      const row = (a0, a1, fn) => { let a = a0; while (a < a1 - 7) { let w = 13 + r() * 17; if (a1 - a - w < 11) w = a1 - a; if (r() > 0.05) { const h = Math.max(6.4, base * (0.6 + r() * 0.95)); fn(a, a + w - (r() < 0.25 ? 1.6 : 0.02), h, h > 26 ? (r() < 0.55 ? 2 : 3) : r() < 0.55 ? 1 : 3); } a += w; } };
      row(x0, x1, (a, b, h, s) => put(a, b, z0, z0 + dep, h, s)); row(x0, x1, (a, b, h, s) => put(a, b, z1 - dep, z1, h, s));
      row(z0 + dep + 1, z1 - dep - 1, (a, b, h, s) => put(x0, x0 + dep, a, b, h, s)); row(z0 + dep + 1, z1 - dep - 1, (a, b, h, s) => put(x1 - dep, x1, a, b, h, s));
    }
    return new Float32Array(out);
  }
  function genFurniture() {
    const r = mulberry32(seed ^ 0x7f4a7c15), out = [], at = (e, s, u, o) => { const n = E.n[e], p = clamp(s / E.len[e] * n, 0, n - 1e-4), i = p | 0, f = p - i, a = E.off[e] + i, tx = lerp(S.tx[a], S.tx[a + 1], f), tz = lerp(S.tz[a], S.tz[a + 1], f), l = 1 / Math.hypot(tx, tz);
      o.tx = tx * l; o.tz = tz * l; o.x = lerp(S.x[a], S.x[a + 1], f) + o.tz * u; o.z = lerp(S.z[a], S.z[a + 1], f) - o.tx * u; o.k = S.k[a]; o.rf = S.rf[a]; o.snow = S.snow[a]; o.desert = S.desert[a]; return o; }, o = {};
    // yaw: heading of the object's +z axis; `face` points it at the road
    const put = (x, z, yaw, t, rad) => out.push(x, ground(x, z) - 0.03, z, yaw, t, rad);
    for (let e = 0; e < E.count; e++) {
      const c = E.cls[e], R = ROAD[c], s0 = E.ta[e], s1 = E.len[e] - E.tb[e]; if (s1 - s0 < 8) continue;
      if (c === AVENUE || c === STREET) {
        const palms = c === AVENUE && r() < 0.6; let k = r() < 0.5 ? 0 : 1;
        for (let s = s0 + 5; s < s1 - 4; s += 27) { const sd = k++ % 2 ? 1 : -1; at(e, s, sd * (R.w + 0.75), o); put(o.x, o.z, Math.atan2(-sd * o.tz, sd * o.tx), FT.LAMP, 0.16);
          at(e, s + 9 + r() * 6, -sd * (R.w + 0.95), o); if (s + 15 < s1) put(o.x, o.z, r() * TAU, palms ? FT.PALM : FT.TREE, 0.24); }
        for (let q = 0; q < 3; q++) { const sd = r() < 0.5 ? 1 : -1, s = lerp(s0 + 3, s1 - 3, r()), v = r(), t = v < 0.3 ? FT.HYDRANT : v < 0.7 ? FT.TRASH : FT.BENCH; at(e, s, sd * (R.w + (t === FT.HYDRANT ? 0.6 : R.sh - 0.7)), o); put(o.x, o.z, Math.atan2(-sd * o.tz, sd * o.tx), t, t === FT.BENCH ? 0.7 : 0.3); }
        continue;
      }
      if (c === HIGHWAY) for (let s = s0 + 30, k = 0; s < s1 - 20; s += 62, k++) { const sd = k % 2 ? 1 : -1; at(e, s, sd * (R.w + R.sh + 1.1), o); if (o.rf & 8) continue; put(o.x, o.z, Math.atan2(-sd * o.tz, sd * o.tx), FT.HWLAMP, 0.2); }
      let last = -99, sgn = 0;
      for (let s = s0 + 14; s < s1 - 14; s += 11) { at(e, s, 0, o); if (c !== DIRT && Math.abs(o.k) > (c === HIGHWAY ? 1 / 260 : 1 / 92) && s - last > 10) { const sd = o.k > 0 ? -1 : 1; at(e, s, sd * (R.w + R.sh + 0.9), o); if (o.rf & 8) continue; put(o.x, o.z, Math.atan2(-sd * o.tz, sd * o.tx), sd > 0 ? FT.CHEV_R : FT.CHEV_L, 0.14); last = s; }
        else if (o.snow > 0.55 && c !== HIGHWAY && Math.round(s / 11) % 2 === 0) for (const sd of [1, -1]) { at(e, s, sd * (R.w + R.sh * 0.7), o); if (!(o.rf & (sd > 0 ? 1 : 2))) put(o.x, o.z, 0, FT.POLE, 0.06); }
        else if (c === DIRT && r() < 0.05) { const sd = r() < 0.5 ? 1 : -1, t = o.desert > 0.4 ? FT.BARREL : FT.HAY; for (let q = 0; q < 3; q++) { at(e, s + q * 1.7, sd * (R.w + 1.8 + r()), o); put(o.x, o.z, r() * TAU, t, 0.6); } } }
      if ((c === HIGHWAY || c === MAIN) && s1 - s0 > 500) for (let s = s0 + 160 + r() * 200; s < s1 - 160; s += 520 + r() * 500) { const sd = r() < 0.5 ? 1 : -1; at(e, s, sd * (R.w + R.sh + 9), o); if (o.rf & 8 || ground(o.x, o.z) < 1.5) continue; put(o.x, o.z, Math.atan2(-sd * o.tz + 0.55 * o.tx * (sd > 0 ? -1 : 1), sd * o.tx + 0.55 * o.tz * (sd > 0 ? -1 : 1)), FT.BILLBOARD, 0.35); }
    }
    for (const n of nodes) if (n.kind === 'city' && n.arms.length > 2 && n.arms.some((a) => E.cls[a.e] === AVENUE)) for (const a of n.arms) { const u = -(a.w + 0.8), sn = Math.sin(a.h), cs = Math.cos(a.h), x = n.x + sn * (a.t + 0.4) - cs * u, z = n.z + cs * (a.t + 0.4) + sn * u; put(x, z, a.h, FT.SIGNAL, 0.14); }
    { // beach front: a double row of palms, then umbrellas, loungers and lifeguard towers on the sand
      const pt = (d, l) => (bay.onX ? [bay.edge + bay.s * d, bay.mid + l] : [bay.mid + l, bay.edge + bay.s * d]), sea = Math.atan2(bay.onX ? bay.s : 0, bay.onX ? 0 : bay.s), H = bay.half - 12;
      for (let l = -H; l < H; l += 14.5) { for (const d of [18.5, 29]) { const [x, z] = pt(d + r() * 1.4, l + (d > 25 ? 7 : 0) + r() * 2); put(x, z, r() * TAU, FT.PALM, 0.24); } if (r() < 0.45) { const [x, z] = pt(15.6, l + 4); put(x, z, sea, FT.BENCH, 0.7); } if (r() < 0.2) { const [x, z] = pt(16, l + 9); put(x, z, 0, FT.TRASH, 0.3); } }
      for (let l = -H * 0.96; l < H * 0.96; l += 10.5) for (const d of [56, 69, 82]) { if (r() > 0.5) continue; const [x, z] = pt(d + r() * 5, l + r() * 5), a = sea + (r() - 0.5) * 0.5; put(x, z, a, FT.UMBRELLA, 0.3); for (const k of [-1, 1]) if (r() < 0.8) put(x + Math.cos(a) * k * 1.15 + Math.sin(a) * 0.5, z - Math.sin(a) * k * 1.15 + Math.cos(a) * 0.5, a, FT.LOUNGER, 0.45); }
      for (let l = -H * 0.8; l < H * 0.8; l += 185) { const [x, z] = pt(76, l + 5); put(x, z, sea, FT.TOWER, 1.5); } }
    return new Float32Array(out);
  }
  if (!data.bld) data.bld = genBuildings();
  if (!data.furn) data.furn = genFurniture();
  // spatial index: 64 m cells -> building / furniture record offsets
  const cellKey = (x, z) => (Math.floor(x / 64) + 512) * 1024 + Math.floor(z / 64) + 512, bGrid = new Map(), fGrid = new Map();
  for (let i = 0; i < data.bld.length; i += BS) { const b = data.bld; for (let cx = Math.floor((b[i] - b[i + 2] - 3) / 64); cx <= Math.floor((b[i] + b[i + 2] + 3) / 64); cx++) for (let cz = Math.floor((b[i + 1] - b[i + 3] - 3) / 64); cz <= Math.floor((b[i + 1] + b[i + 3] + 3) / 64); cz++) { const k = (cx + 512) * 1024 + cz + 512; if (!bGrid.has(k)) bGrid.set(k, []); bGrid.get(k).push(i); } }
  for (let i = 0; i < data.furn.length; i += FS) { const k = cellKey(data.furn[i], data.furn[i + 2]); if (!fGrid.has(k)) fGrid.set(k, []); fGrid.get(k).push(i); }

  /* ============================================================
     ROUTES: shortest paths over the road graph, drivable paths through junctions, race events
     ============================================================ */
  const other = (e, n) => (E.a[e] === n ? E.b[e] : E.a[e]);
  function findRoute(from, to, cost, ban) { // Dijkstra -> [{ e, dir }]; dir 1 = driven from node a to node b
    const D = new Float64Array(nodes.length).fill(1e18), pv = new Int32Array(nodes.length).fill(-1), done = new Uint8Array(nodes.length), q = new Heap(); D[from] = 0; q.push(0, from);
    while (q.size) { const u = q.pop(); if (done[u]) continue; done[u] = 1; if (u === to) break;
      for (const a of nodes[u].arms) { if (ban && ban(a.e)) continue; const v = other(a.e, u), w = D[u] + (cost ? cost(a.e) : E.len[a.e]); if (w < D[v]) { D[v] = w; pv[v] = a.e; q.push(w, v); } } }
    if (D[to] > 1e17) return null; const out = []; for (let c = to; c !== from;) { const e = pv[c], p = other(e, c); out.push({ e, dir: E.a[e] === p ? 1 : -1 }); c = p; } return out.reverse();
  }
  const routeLen = (r) => r.reduce((s, q) => s + E.len[q.e], 0), startNode = (q) => (q.dir > 0 ? E.a[q.e] : E.b[q.e]), endNode = (q) => (q.dir > 0 ? E.b[q.e] : E.a[q.e]);
  const hwOff = 6.4; // centre of the right-hand carriageway
  // Turn a list of driven edges into evenly spaced points the AI, checkpoints and racing line can follow.
  // opt: closed loop, s0 = metres into the first edge, s1 = metres left over at the end of the last edge
  function buildPath(route, opt = {}) {
    const raw = [], N = route.length;
    for (let q = 0; q < N; q++) {
      const { e, dir } = route[q], n = E.n[e], len = E.len[e], ds = len / n, off = E.off[e], first = q === 0 && !opt.closed, last = q === N - 1 && !opt.closed, R = ROAD[E.cls[e]], hw = E.cls[e] === HIGHWAY;
      const t0 = first ? opt.s0 || 0 : (dir > 0 ? E.ta[e] : E.tb[e]), t1 = len - (last ? opt.s1 || 0 : (dir > 0 ? E.tb[e] : E.ta[e])), pts = [];
      for (let i = 0; i <= n; i++) { const k = dir > 0 ? i : n - i, s = i * ds; if (s < t0 - 0.01 || s > t1 + 0.01) continue; const g = off + k, tx = S.tx[g] * dir, tz = S.tz[g] * dir;
        const o = hw ? -hwOff * smooth(8, 46, Math.min(s - (dir > 0 ? E.ta[e] : E.tb[e]), len - (dir > 0 ? E.tb[e] : E.ta[e]) - s)) : 0; pts.push([S.x[g] + tz * o, S.z[g] - tx * o, tx, tz, hw ? lerp(R.w, 5.3, Math.min(1, Math.abs(o) / hwOff)) : R.w, E.cls[e], S.snow[g], e]); }
      if (!pts.length) continue;
      if (raw.length) joint(raw, raw[raw.length - 1], pts[0]); raw.push(...pts);
    }
    if (opt.closed) joint(raw, raw[raw.length - 1], raw[0]);
    function joint(out, a, b) { // smooth curve through the junction between two arms
      const d = a[2] * b[3] - a[3] * b[2], dx = b[0] - a[0], dz = b[1] - a[1], L = Math.hypot(dx, dz); let cx = (a[0] + b[0]) / 2, cz = (a[1] + b[1]) / 2;
      if (Math.abs(d) > 0.15) { const t = clamp((dx * b[3] - dz * b[2]) / d, 0, L * 1.4); cx = a[0] + a[2] * t; cz = a[1] + a[3] * t; }
      const m = Math.max(3, Math.round(L / 4)); for (let i = 1; i < m; i++) { const t = i / m, u = 1 - t; out.push([u * u * a[0] + 2 * u * t * cx + t * t * b[0], u * u * a[1] + 2 * u * t * cz + t * t * b[1], 0, 0, Math.min(a[4], b[4]) + 1, t < 0.5 ? a[5] : b[5], lerp(a[6], b[6], t), t < 0.5 ? a[7] : b[7]]); }
    }
    const m = raw.length, L = [0]; for (let i = 1; i < m + (opt.closed ? 1 : 0); i++) L.push(L[i - 1] + Math.hypot(raw[i % m][0] - raw[i - 1][0], raw[i % m][1] - raw[i - 1][1]));
    const len = L[L.length - 1], n = Math.max(4, Math.round(len / DS)), cnt = opt.closed ? n : n + 1, F = () => new Float32Array(cnt), P = { n: cnt, len, ds: len / n, closed: !!opt.closed, x: F(), y: F(), z: F(), tx: F(), tz: F(), k: F(), w: F(), snow: F(), cls: new Uint8Array(cnt), e: new Int16Array(cnt) };
    let j = 0; for (let i = 0; i < cnt; i++) { const s = i * P.ds; while (j < L.length - 2 && L[j + 1] < s) j++; const f = clamp((s - L[j]) / Math.max(1e-6, L[j + 1] - L[j]), 0, 1), a = raw[j], b = raw[(j + 1) % m];
      P.x[i] = lerp(a[0], b[0], f); P.z[i] = lerp(a[1], b[1], f); P.w[i] = lerp(a[4], b[4], f); P.snow[i] = lerp(a[6], b[6], f); P.cls[i] = a[5]; P.e[i] = a[7]; }
    const at = (i) => (opt.closed ? (i + cnt) % cnt : clamp(i, 0, cnt - 1));
    for (let i = 0; i < cnt; i++) { const a = at(i - 1), b = at(i + 1), dx = P.x[b] - P.x[a], dz = P.z[b] - P.z[a], l = Math.hypot(dx, dz) || 1; P.tx[i] = dx / l; P.tz[i] = dz / l; P.y[i] = ground(P.x[i], P.z[i]); }
    for (let i = 0; i < cnt; i++) { const a = at(i - 2), b = at(i + 2); P.k[i] = curv([P.x[a], P.z[a]], [P.x[i], P.z[i]], [P.x[b], P.z[b]]); }
    return P;
  }
  // Directions between two world positions, following the roads
  function gps(x0, z0, x1, z1) {
    const g0 = nearestRoad(x0, z0), g1 = nearestRoad(x1, z1), e0 = S.e[g0], e1 = S.e[g1], i0 = g0 - E.off[e0], i1 = g1 - E.off[e1], d0 = E.len[e0] / E.n[e0], d1 = E.len[e1] / E.n[e1], pts = [];
    const run = (e, i, j) => { const st = i <= j ? 1 : -1; for (let k = i; st > 0 ? k <= j : k >= j; k += st) pts.push(S.x[E.off[e] + k], S.z[E.off[e] + k]); };
    if (e0 === e1) { run(e0, i0, i1); return { pts, len: Math.abs(i1 - i0) * d0 }; }
    let best = null; for (const a of [0, 1]) for (const b of [0, 1]) { const na = a ? E.b[e0] : E.a[e0], nb = b ? E.b[e1] : E.a[e1], la = (a ? E.n[e0] - i0 : i0) * d0, lb = (b ? E.n[e1] - i1 : i1) * d1; const r = na === nb ? [] : findRoute(na, nb, null, (e) => e === e0 || e === e1); if (!r) continue; const l = la + lb + routeLen(r); if (!best || l < best.l) best = { l, r, a, b }; }
    if (!best) return null; run(e0, i0, best.a ? E.n[e0] : 0); for (const q of best.r) run(q.e, q.dir > 0 ? 0 : E.n[q.e], q.dir > 0 ? E.n[q.e] : 0); run(e1, best.b ? E.n[e1] : 0, i1); return { pts, len: best.l };
  }

  const NAMES = {
    street: ['NEON NIGHTS', 'DOWNTOWN DASH', 'MIDNIGHT RUN', 'SKYLINE SPRINT', 'CONCRETE JUNGLE'], circuit: ['CITY GRAND PRIX', 'BOULEVARD LOOP', 'HARBOUR CIRCUIT', 'CROWN CIRCUIT', 'LAKESIDE LOOP', 'FOREST RING', 'ORCHARD CIRCUIT'],
    sprint: ['HIGHWAY RUSH', 'THE LONG HAUL', 'INTERSTATE BLITZ', 'COASTAL SPRINT', 'REDLINE EXPRESS'], touge: ['SUMMIT DESCENT', 'FROSTBITE PASS', 'AVALANCHE ALLEY', 'WHITEOUT CLIMB'], rally: ['MESA TRAIL', 'DUST DEVIL RALLY', 'CANYON SCRAMBLE', 'BACKWOODS RALLY'],
    trial: ['TIME ATTACK: CITY', 'TIME ATTACK: PASS', 'TIME ATTACK: COUNTRY', 'TIME ATTACK: HIGHWAY'], goliath: ['THE NITRO GOLIATH'] };
  function genEvents() {
    const r = mulberry32(seed ^ 0x1b873593), out = [], used = {}, starts = [], pick = (a) => a[Math.floor(r() * a.length)], uses = (n, f) => nodes[n].arms.filter((a) => f(a.e));
    const add = (type, route, o = {}) => {
      if (!route || !route.length) return false; const closed = !!o.closed, L0 = E.len[route[0].e], ta = route[0].dir > 0 ? E.ta[route[0].e] : E.tb[route[0].e], lq = route[route.length - 1], tb = lq.dir > 0 ? E.tb[lq.e] : E.ta[lq.e];
      let s0 = Math.min(ta + 46, L0 * 0.45), rt = route; if (closed) { let bi = 0; route.forEach((q, i) => { if (E.len[q.e] > E.len[route[bi].e]) bi = i; }); rt = [...route.slice(bi), ...route.slice(0, bi)]; s0 = 0; }
      const P = buildPath(rt, { closed, s0, s1: Math.min(tb + 36, E.len[lq.e] * 0.45) }), i0 = closed ? Math.round(P.n * 0.02) + 10 : 6; if (P.len < 700) return false;
      const x = P.x[i0], z = P.z[i0]; if (starts.some((q) => Math.hypot(q[0] - x, q[1] - z) < 130)) return false; starts.push([x, z]);
      const key = o.names || type, list = NAMES[key]; used[key] = used[key] || 0; const name = list[used[key]++ % list.length], total = P.len * (o.laps || 1);
      out.push({ id: out.length, type, name, laps: o.laps || 1, closed, route: rt, s0, s1: Math.min(tb + 36, E.len[lq.e] * 0.45), len: P.len, total, solo: type === 'trial', night: !!o.night, traffic: !!o.traffic, rivals: o.rivals || 7, x, z, y: P.y[i0], h: Math.atan2(P.tx[i0], P.tz[i0]), gridAt: i0 * P.ds, snow: P.snow[P.n >> 1] }); return true; };
    const walk = (n0, ok, target, avoid = new Set()) => { const rt = []; let n = n0, l = 0, hp = null; while (l < target) { const c = nodes[n].arms.filter((a) => ok(a.e) && !avoid.has(a.e) && !rt.some((q) => q.e === a.e)); if (!c.length) break;
        c.sort((p, q) => (hp === null ? r() - 0.5 : Math.cos(q.h - hp) - Math.cos(p.h - hp) + (r() - 0.5) * 0.5)); const a = c[0], m = other(a.e, n); if (rt.some((q) => startNode(q) === m)) break; rt.push({ e: a.e, dir: a.end ? -1 : 1 }); l += E.len[a.e]; const b = nodes[m].arms.find((q) => q.e === a.e); hp = b.h + Math.PI; n = m; } return rt; };
    const loop = (pts, rnd) => { const seen = new Set(), rt = []; for (let i = 0; i < pts.length; i++) { const p = findRoute(pts[i], pts[(i + 1) % pts.length], (e) => E.len[e] * (1 + rnd(e)) * (seen.has(e) ? 60 : 1)); if (!p) return null; for (const q of p) { if (seen.has(q.e)) return null; seen.add(q.e); rt.push(q); } } return rt; };
    const cnodes = nodes.filter((n) => n.kind === 'city' && n.arms.length > 2), hubs = nodes.filter((n) => n.kind === 'hub' && n.arms.length > 1), isCity = (e) => E.city[e] && !nodes[E.b[e]].gate, tries = (n, f) => { for (let i = 0; i < n; i++) if (f()) return true; return false; };
    const cityLoop = (a, b) => { const m = pick(cnodes), ang = r() * TAU, k = 3 + (r() * 2 | 0), R = 210 + r() * 190, pts = []; for (let i = 0; i < k; i++) { const x = m.x + Math.sin(ang + i / k * TAU) * R, z = m.z + Math.cos(ang + i / k * TAU) * R; let bn = null, bd = 1e9; for (const c of cnodes) { const d = Math.hypot(c.x - x, c.z - z); if (d < bd) { bd = d; bn = c.id; } } if (!pts.includes(bn)) pts.push(bn); } if (pts.length < 3) return null; const sd = r() * 1e6 | 0, rt = loop(pts, (e) => (isCity(e) ? hashI(e, 3, sd) * 0.8 : 50)); const l = rt ? routeLen(rt) : 0; return l > a && l < b ? rt : null; };
    const cityRun = (a, b) => { const p = pick(cnodes).id, q = pick(cnodes).id, sd = r() * 1e6 | 0; if (p === q) return null; const rt = findRoute(p, q, (e) => (isCity(e) ? E.len[e] * (0.4 + 2.4 * hashI(e, 5, sd)) : 1e5)); const l = rt ? routeLen(rt) : 0; return l > a && l < b ? rt : null; };
    const ruralLoop = (a, b, bad) => { const h = pick(hubs), arm = pick(h.arms), e = arm.e; if (E.city[e] || bad(e)) return null; const rt = findRoute(other(e, h.id), h.id, (q) => E.len[q] * (bad(q) ? 6 : 1), (q) => q === e || !!E.city[q]); if (!rt) return null; const l = routeLen(rt) + E.len[e]; return l > a && l < b ? [{ e, dir: E.a[e] === h.id ? 1 : -1 }, ...rt] : null; };
    const dirt = (e) => E.cls[e] === DIRT, mtn = (e) => E.cls[e] === MOUNTAIN, hwy = (e) => E.cls[e] === HIGHWAY;
    tries(60, () => { const q = cityLoop(1100, 2300); return q && add('circuit', q, { closed: true, laps: 3, names: 'circuit' }); }); tries(60, () => { const q = cityLoop(1500, 3000); return q && add('circuit', q, { closed: true, laps: 2 }); });
    for (let i = 0; i < 3; i++) tries(60, () => { const q = cityRun(1700, 3800); return q && add('street', q, { night: true, traffic: true, rivals: 5 }); });
    for (let i = 0; i < 3; i++) tries(40, () => { const c = hubs.filter((h) => uses(h.id, hwy).length); if (!c.length) return false; const q = walk(pick(c).id, hwy, 5200 + r() * 2200); return routeLen(q) > 3600 && add('sprint', q); });
    const sm = nodes.find((n) => n.summit && n.arms.length); if (sm) { tries(12, () => { const q = walk(sm.id, mtn, 3600); return routeLen(q) > 1400 && add('touge', q); }); }
    for (let i = 0; i < 3; i++) tries(40, () => { const c = hubs.filter((h) => uses(h.id, mtn).length); if (!c.length) return false; const q = walk(pick(c).id, mtn, 3400 + r() * 1600); return routeLen(q) > 2000 && add('touge', q); });
    for (let i = 0; i < 3; i++) tries(40, () => { const c = hubs.filter((h) => uses(h.id, dirt).length); if (!c.length) return false; const q = walk(pick(c).id, (e) => !E.city[e] && !hwy(e), 3000 + r() * 1800); const l = routeLen(q), d = q.reduce((s, p) => s + (dirt(p.e) ? E.len[p.e] : 0), 0); return l > 1800 && d > l * 0.4 && add('rally', q); });
    for (let i = 0; i < 4; i++) tries(50, () => { const q = ruralLoop(3200, 8200, (e) => hwy(e)); return q && add('circuit', q, { closed: true, laps: routeLen(q) < 4600 ? 2 : 1 }); });
    tries(60, () => { const q = cityLoop(1300, 2600); return q && add('trial', q, { closed: true, laps: 1, names: 'trial' }); }); tries(40, () => { const c = hubs.filter((h) => uses(h.id, mtn).length); if (!c.length) return false; const q = walk(pick(c).id, mtn, 2600); return routeLen(q) > 1500 && add('trial', q); });
    tries(40, () => { const q = ruralLoop(3000, 7000, (e) => hwy(e) || mtn(e)); return q && add('trial', q, { closed: true }); }); tries(40, () => { const c = hubs.filter((h) => uses(h.id, hwy).length); if (!c.length) return false; const q = walk(pick(c).id, hwy, 4000); return routeLen(q) > 2600 && add('trial', q); });
    tries(30, () => { const off = r() * TAU, pts = []; for (let k = 0; k < 6; k++) { const x = Math.sin(off + k / 6 * TAU) * LAND_R * 0.6, z = Math.cos(off + k / 6 * TAU) * LAND_R * 0.6; let bn = -1, bd = 1e9; for (const h of hubs) { const d = Math.hypot(h.x - x, h.z - z); if (d < bd) { bd = d; bn = h.id; } } if (!pts.includes(bn)) pts.push(bn); } const q = loop(pts, (e) => (hwy(e) ? 0 : dirt(e) ? 3 : 0.7) + r() * 0.4); return q && routeLen(q) > 14000 && add('goliath', q, { closed: true, names: 'goliath' }); });
    return out;
  }
  function genTraps() { // speed traps on fast straights
    const r = mulberry32(seed ^ 0x6c62272e), out = [];
    for (let t = 0; t < 900 && out.length < 10; t++) { const g = (r() * S.count) | 0, e = S.e[g], i = g - E.off[e], c = E.cls[e]; if (E.city[e] || c === DIRT || i < 30 || i > E.n[e] - 30) continue; let k = 0; for (let j = -22; j <= 8; j++) k = Math.max(k, Math.abs(S.k[g + j])); if (k > 1 / 300) continue;
      if (out.some((o) => Math.hypot(o.x - S.x[g], o.z - S.z[g]) < 900)) continue; const b = c === HIGHWAY ? 250 : c === MAIN ? 215 : 170; out.push({ id: out.length, x: S.x[g], z: S.z[g], y: S.y[g], h: Math.atan2(S.tx[g], S.tz[g]), w: ROAD[c].w, goal: [b - 50, b, b + 45] }); }
    return out;
  }
  if (!data.events) data.events = genEvents();
  if (!data.traps) data.traps = genTraps();
  // A sensible place to start driving in each region
  function spawn(kind, rnd) {
    const ok = { city: (g, c, e) => c === AVENUE, highway: (g, c) => c === HIGHWAY && S.snow[g] < 0.3, mountain: (g, c) => S.snow[g] > 0.9 && c === MOUNTAIN, desert: (g, c, e) => S.desert[g] > 0.85 && !E.city[e] && c !== DIRT, forest: (g, c, e) => c === MAIN && !E.city[e] && S.snow[g] < 0.1 && S.desert[g] < 0.1, trail: (g, c) => c === DIRT }[kind] || (() => true); const r = rnd || Math.random;
    for (let t = 0; t < 4000; t++) { const g = (r() * S.count) | 0, e = S.e[g], i = g - E.off[e], s = i * E.len[e] / E.n[e]; if (s < E.ta[e] + 20 || E.len[e] - s < E.tb[e] + 40 || S.br[g] > 0 || Math.abs(S.k[g]) > 1 / 140 || !ok(g, E.cls[e], e)) continue; const c = E.cls[e], o = c === HIGHWAY ? -hwOff : c === DIRT ? 0 : -ROAD[c].w * 0.48; return { x: S.x[g] + S.tz[g] * o, z: S.z[g] - S.tx[g] * o, h: Math.atan2(S.tx[g], S.tz[g]), g }; }
    return kind === 'any' ? { x: nodes[0].x, z: nodes[0].z, h: 0, g: 0 } : spawn('any', rnd);
  }

  /* ============================================================
     MESHING (runs in the worker): terrain tiles, road cells, vegetation
     ============================================================ */
  const TN = 32, TV = TN + 3, tH = new Float32Array(TV * TV), RCELL = 256;
  // One terrain tile: 33x33 heights + a skirt that hides cracks between detail levels. spl = snow, sand, paving, worn ground
  function buildTile(x0, z0, size) {
    const st = size / TN, lower = st > 2 ? st : 0, pos = new Float32Array(TV * TV * 3), nor = new Int16Array(TV * TV * 4), spl = new Uint8Array(TV * TV * 4), o = {}; let lo = 1e9, hi = -1e9;
    for (let b = 0; b < TV; b++) for (let a = 0; a < TV; a++) {
      const v = b * TV + a, x = x0 + (a - 1) * st, z = z0 + (b - 1) * st, h = terrain(x, z, o, lower); tH[v] = h;
      const park = x > PARK.x0 && x < PARK.x1 && z > PARK.z0 && z < PARK.z1 ? 1 : 0, k = v * 4;
      spl[k] = o.snow * 255; spl[k + 1] = Math.max(o.desert, o.beach, 1 - smooth(1.5, 3.8, h)) * (1 - o.snow) * 255; spl[k + 2] = o.city * (park && o.dRoad > 1 ? 0 : 1) * 255; spl[k + 3] = o.road > 0 && !o.city ? (1 - smooth(0.3, 4.5, o.dRoad)) * 230 : 0;
    }
    for (let b = 0; b < TV; b++) for (let a = 0; a < TV; a++) {
      const v = b * TV + a, ia = clamp(a, 1, TV - 2), ib = clamp(b, 1, TV - 2), sk = a === 0 || b === 0 || a === TV - 1 || b === TV - 1, q = ib * TV + ia, h = tH[q];
      pos[v * 3] = x0 + (ia - 1) * st; pos[v * 3 + 1] = h - (sk ? 1.2 + st * 0.75 : 0); pos[v * 3 + 2] = z0 + (ib - 1) * st; if (h < lo) lo = h; if (h > hi) hi = h;
      const dx = tH[q - 1] - tH[q + 1], dz = tH[q - TV] - tH[q + TV], dy = 2 * st, l = 32767 / Math.sqrt(dx * dx + dy * dy + dz * dz); nor[v * 4] = dx * l; nor[v * 4 + 1] = dy * l; nor[v * 4 + 2] = dz * l;
      if (sk) for (let c = 0; c < 4; c++) spl[v * 4 + c] = spl[q * 4 + c];
    }
    return { pos, nor, spl, lo: lo - 2 - st, hi };
  }

  let runs = null; const rcKey = (cx, cz) => (cx + 64) * 128 + cz + 64;
  function roadRuns() { // cell -> pieces of road and junctions it contains
    if (runs) return runs; runs = new Map(); const get = (x, z) => { const k = rcKey(Math.floor(x / RCELL), Math.floor(z / RCELL)); if (!runs.has(k)) runs.set(k, { r: [], n: [] }); return [k, runs.get(k)]; };
    for (let e = 0; e < E.count; e++) { let cur = -1, st = 0; for (let i = 0; i < E.n[e]; i++) { const g = E.off[e] + i, [k, c] = get(S.x[g], S.z[g]); if (k !== cur) { cur = k; c.r.push([e, i, i]); } const r = c.r[c.r.length - 1]; r[2] = i; } }
    for (const n of nodes) if (n.poly) get(n.x, n.z)[1].n.push(n.id); return runs;
  }
  class Buf { // growable vertex/index store
    constructor(attrs) { this.a = attrs.map(() => []); this.idx = []; this.n = 0; }
    v(...v) { for (let i = 0; i < v.length; i++) this.a[i].push(...v[i]); return this.n++; }
    strip(prev, cur, m) { for (let i = 0; i < m - 1; i++) this.idx.push(prev + i, cur + i, prev + i + 1, prev + i + 1, cur + i, cur + i + 1); }
  }
  function at(e, s, o) { // centre line at distance s
    const n = E.n[e], ds = E.len[e] / n, p = clamp(s / ds, 0, n), i = Math.min(p | 0, n - 1), f = p - i, a = E.off[e] + i, b = a + 1, tx = lerp(S.tx[a], S.tx[b], f), tz = lerp(S.tz[a], S.tz[b], f), l = 1 / Math.hypot(tx, tz);
    o.x = lerp(S.x[a], S.x[b], f); o.z = lerp(S.z[a], S.z[b], f); o.tx = tx * l; o.tz = tz * l; const y0 = S.y[i > 0 ? a - 1 : a], y1 = S.y[a], y2 = S.y[b], y3 = S.y[i < n - 1 ? b + 1 : b];
    o.y = y1 + 0.5 * f * (y2 - y0 + f * (2 * y0 - 5 * y1 + 4 * y2 - y3 + f * (3 * (y1 - y2) + y3 - y0))); o.gy = (y2 - y1) / ds; o.bank = lerp(S.bank[a], S.bank[b], f); o.snow = lerp(S.snow[a], S.snow[b], f); o.desert = lerp(S.desert[a], S.desert[b], f); o.rf = S.rf[a]; o.br = S.br[a];
    const da = s - E.ta[e], db = E.len[e] - s - E.tb[e]; o.dEnd = Math.min(da, db); o.cam = smooth(1, 15, o.dEnd); return o;
  }
  // All road surface, rails and bridge parts in a 256 m cell. lod 1 = far version with fewer rows and no rails
  function buildRoadCell(cx, cz, lod) {
    const c = roadRuns().get(rcKey(cx, cz)); if (!c) return null; const R = new Buf([0, 0, 0, 0]), steel = new Buf([0, 0]), conc = new Buf([0, 0]), o = {}, q = {};
    for (const [e, i0, i1] of c.r) {
      const cls = E.cls[e], { w, sh } = ROAD[cls], cty = cls === AVENUE || cls === STREET, n = E.n[e], ds = E.len[e] / n, a = E.ta[e], b = E.len[e] - E.tb[e], sa = Math.max(a, i0 * ds), sb = Math.min(b, (i1 + 1) * ds); if (sb - sa < 0.01) continue;
      const U = cty ? (lod ? [-(w + sh), -(w + 0.22), -w, 0, w, w + 0.22, w + sh] : [-(w + sh + 0.8), -(w + sh), -(w + 0.22), -w, -w * 0.5, 0, w * 0.5, w, w + 0.22, w + sh, w + sh + 0.8]) : (lod ? [-(w + sh + 0.9), -w, 0, w, w + sh + 0.9] : [-(w + sh + 0.9), -(w + sh), -w, -w * 0.5, 0, w * 0.5, w, w + sh, w + sh + 0.9]), m = U.length, T = [sa], step = lod ? 4 : 1;
      for (let i = i0 + 1; i <= i1; i++) if (i % step === 0 && i * ds > sa + 0.3 && i * ds < sb - 0.3) T.push(i * ds); T.push(sb); let prev = -1;
      for (const s of T) { at(e, s, o); let first = -1; const Lx = o.tz, Lz = -o.tx, Ly = -o.bank; const nx2 = o.gy * Lz - o.tz * Ly, ny2 = o.tz * Lx - o.tx * Lz, nz2 = o.tx * Ly - o.gy * Lx, il = 1 / Math.hypot(nx2, ny2, nz2);
        for (const u of U) { const cu = clamp(u, -w - sh, w + sh), id = R.v([o.x + Lx * u, o.y - cu * o.bank + section(cls, u, w, sh, o.cam) - (Math.abs(u) > w + sh && o.br > 0.5 ? -0.55 : 0), o.z + Lz * u], [nx2 * il, ny2 * il, nz2 * il], [u, s, w, o.dEnd], [cls, o.snow * 255, o.desert * 255, 0]); if (first < 0) first = id; } if (prev >= 0) R.strip(prev, first, m); prev = first; }
      if (cty) continue;
      // rails, barriers and bridge structure follow the same centre line
      const ext = (buf, prof, u0, side, i, j, nrmUp) => { let pv = -1; for (let k = i; k <= j; k += lod ? 4 : 1) { at(e, clamp(k * ds, a, b), q); const Lx = q.tz, Lz = -q.tx; let f = -1; for (let p = 0; p < prof.length; p++) { const [du, dy] = prof[p], u = u0 + du * side, A = prof[Math.max(0, p - 1)], B = prof[Math.min(prof.length - 1, p + 1)]; let nu = (B[1] - A[1]), ny = -(B[0] - A[0]); const l = Math.hypot(nu, ny) || 1; nu = nu / l * side * (nrmUp ? 1 : -1); ny = ny / l * (nrmUp ? 1 : -1);
            const id = buf.v([q.x + Lx * u, q.y - clamp(u, -w - sh, w + sh) * q.bank + dy, q.z + Lz * u], [Lx * nu, ny, Lz * nu]); if (f < 0) f = id; } if (pv >= 0) buf.strip(pv, f, prof.length); pv = f; if (!lod && buf === steel) post(q, u0 + 0.09 * side); } };
      const post = (q_, u) => { const Lx = q_.tz, Lz = -q_.tx, px = q_.x + Lx * u, pz = q_.z + Lz * u, y = q_.y - clamp(u, -w - sh, w + sh) * q_.bank - 0.35, h = 0.055; const ids = []; for (const [du, dt] of [[-h, -h], [h, -h], [h, h], [-h, h]]) for (const yy of [0, 1.06]) ids.push(steel.v([px + Lx * du + q_.tx * dt, y + yy, pz + Lz * du + q_.tz * dt], [Lx * Math.sign(du) * 0.7 + q_.tx * Math.sign(dt) * 0.7, 0, Lz * Math.sign(du) * 0.7 + q_.tz * Math.sign(dt) * 0.7])); for (let k = 0; k < 4; k++) { const A = ids[k * 2], B = ids[k * 2 + 1], C = ids[((k + 1) % 4) * 2], D = ids[((k + 1) % 4) * 2 + 1]; steel.idx.push(A, B, C, C, B, D); } };
      const spans = (bit, not) => { const out = []; let s = -1; for (let i = i0; i <= i1 + 1; i++) { const f = S.rf[E.off[e] + Math.min(i, n)], on = i <= i1 && (f & bit) && !(not && f & not); if (on && s < 0) s = i; if (!on && s >= 0) { out.push([s, i]); s = -1; } } return out; };
      const beam = [[0, 0.38], [-0.07, 0.47], [0, 0.56], [-0.07, 0.66], [0, 0.75], [0.03, 0.75]], jersey = [[-0.32, -0.05], [-0.2, 0.26], [-0.11, 0.85], [0.11, 0.85], [0.2, 0.26], [0.32, -0.05]], para = [[-0.16, -0.05], [-0.16, 0.92], [0.16, 0.92], [0.16, -1.0]];
      for (const [i, j] of spans(1, 8)) ext(steel, beam, w + sh * 0.62, 1, i, j); for (const [i, j] of spans(2, 8)) ext(steel, beam, -(w + sh * 0.62), -1, i, j);
      for (const [i, j] of spans(4)) ext(conc, jersey, 0, 1, i, j);
      for (const [i, j] of spans(8)) { ext(conc, para, w + sh - 0.1, 1, i, j); ext(conc, para, -(w + sh - 0.1), -1, i, j); const d = w + sh + 0.06; ext(conc, [[-d, -0.12], [-d, -0.95], [-d + 1.8, -1.5], [d - 1.8, -1.5], [d, -0.95], [d, -0.12]], 0, 1, i, j); }
      if (!lod) for (let i = i0; i <= i1; i++) if (i % 8 === 0 && S.br[E.off[e] + i] > 0.5) { at(e, i * ds, q); for (const u of cls === HIGHWAY ? [-6.2, 6.2] : [0]) { const px = q.x + q.tz * u, pz = q.z - q.tx * u, y0 = natural(px, pz) - 1.5, y1 = q.y - 1.35, hw = 1.5, ht = 0.7; if (y1 - y0 < 3) continue; const ids = []; for (const [du, dt] of [[-hw, -ht], [hw, -ht], [hw, ht], [-hw, ht]]) for (const yy of [y0, y1]) ids.push([px + q.tz * du + q.tx * dt, yy, pz - q.tx * du + q.tz * dt]);
          for (let k = 0; k < 4; k++) { const A = ids[k * 2], B = ids[k * 2 + 1], C = ids[((k + 1) % 4) * 2], D = ids[((k + 1) % 4) * 2 + 1], nx = -(C[2] - A[2]), nz = C[0] - A[0], l = -1 / Math.hypot(nx, nz), N = [nx * l, 0, nz * l], v0 = conc.v(A, N); conc.v(B, N); conc.v(C, N); conc.v(D, N); conc.idx.push(v0, v0 + 1, v0 + 2, v0 + 2, v0 + 1, v0 + 3); } } }
    }
    for (const id of c.n) { // junctions: asphalt polygon, then a kerb / shoulder along every closed edge
      const n = nodes[id], P = n.poly, m = P.length / 2, W0 = {}; natural(n.x, n.z, W0); const city_ = n.kind === 'city', dirt = n.arms.every((a) => E.cls[a.e] === DIRT), cls = dirt ? DIRT : city_ ? AVENUE : MAIN, att = (f) => [cls, W0.snow * 255, W0.desert * 255, f], up = [0, 1, 0];
      const c0 = R.v([n.x, n.y, n.z], up, [0, 0, 6, 20], att(1)); let f = -1; for (let i = 0; i < m; i++) { const v = R.v([P[i * 2], n.y, P[i * 2 + 1]], up, [0, 0, 6, 20], att(1)); if (f < 0) f = v; } for (let i = 0; i < m; i++) R.idx.push(c0, f + i, f + (i + 1) % m);
      const sh = city_ ? 3.6 : 1.7, prof = city_ ? [[0, 0], [0.22, 0.13], [sh, 0.13], [sh + 0.8, -0.5]] : [[0, 0], [sh, -0.08], [sh + 0.9, -0.68]];
      for (let i = 0; i < m;) { if (n.open[i]) { i++; continue; } let j = i; while (j - i < m && !n.open[j % m]) j++; let pv = -1; // points i..j form one closed edge (j is the next arm's first corner)
        for (let k = i; k <= j; k++) { const A = Math.max(i, k - 1) % m, B = Math.min(j, k + 1) % m, K = k % m; let ox = -(P[B * 2 + 1] - P[A * 2 + 1]), oz = P[B * 2] - P[A * 2]; const l = Math.hypot(ox, oz) || 1; ox /= l; oz /= l; let fv = -1;
          for (const [d, y] of prof) { const v = R.v([P[K * 2] + ox * d, n.y + y, P[K * 2 + 1] + oz * d], up, [6 + d, k * 1.5, 6, 20], att(2)); if (fv < 0) fv = v; } if (pv >= 0) R.strip(fv, pv, prof.length); pv = fv; }
        i = j + 1; }
    }
    const pack = (B, road) => { if (!B.n) return null; const nn = new Int16Array(B.n * 4); for (let i = 0; i < B.n; i++) for (let k = 0; k < 3; k++) nn[i * 4 + k] = B.a[1][i * 3 + k] * 32767; return { pos: new Float32Array(B.a[0]), nor: nn, idx: B.n > 65535 ? new Uint32Array(B.idx) : new Uint16Array(B.idx), aR: road ? new Float32Array(B.a[2]) : null, aS: road ? new Uint8Array(B.a[3]) : null }; };
    return { road: pack(R, true), steel: pack(steel), conc: pack(conc) };
  }

  /* ---------- vegetation and rocks: deterministic per 64 m cell; far cells keep the first trees of each near cell so nothing jumps ---------- */
  const TS = 8, V = { PINE_L: 0, PINE_M: 1, PINE_S: 2, OAK: 3, ASH: 4, ASPEN: 5, BUSH_A: 6, BUSH_B: 7, CACTUS_A: 8, CACTUS_B: 9 }, TRUNK = [0.42, 0.34, 0.24, 0.4, 0.36, 0.28, 0, 0, 0.3, 0.26];
  function buildTrees(cx, cz, count, far) {
    const x0 = cx * 64, z0 = cz * 64, r = mulberry32((Math.imul(cx, 73856093) ^ Math.imul(cz, 19349663) ^ seed) | 0), o = {}, T = [], K = [], n = far ? Math.ceil(count * far) : count; if (Math.hypot(x0 + 32, z0 + 32) > LAND_R * 1.12) return { trees: new Float32Array(0), rocks: new Float32Array(0) };
    for (let i = 0; i < n; i++) {
      const x = x0 + r() * 64, z = z0 + r() * 64, rv = r(), rd = r(), rs_ = r(), rh = r(), rot = r() * TAU, cd = cityDist(x, z), park = x > PARK.x0 + 14 && x < PARK.x1 - 14 && z > PARK.z0 + 14 && z < PARK.z1 - 14; if (cd < 16 && !park) continue;
      const y = terrain(x, z, o, 0); if (y < 1.7) continue; let dens = o.forest * (o.desert > 0.5 ? 1.5 : 1); if (park) dens = 0.3; if (rd > dens) continue; let v;
      if (o.snow > 0.5) v = rv < 0.3 ? V.PINE_L : rv < 0.78 ? V.PINE_M : V.PINE_S; else if (o.desert > 0.45) v = rv < 0.34 ? V.CACTUS_A : rv < 0.6 ? V.CACTUS_B : rv < 0.85 ? V.BUSH_A : V.BUSH_B;
      else if (o.autumn > 0.4) v = rv < 0.36 ? V.ASPEN : rv < 0.68 ? V.OAK : rv < 0.86 ? V.ASH : V.BUSH_A; else v = rv < 0.27 ? V.OAK : rv < 0.5 ? V.ASH : rv < 0.68 ? V.PINE_M : rv < 0.78 ? V.ASPEN : rv < 0.9 ? V.BUSH_A : V.BUSH_B;
      const bush = v === V.BUSH_A || v === V.BUSH_B; if (far && (bush || v >= V.CACTUS_A)) continue; if (o.dRoad < (bush ? 2.4 : 4.6)) continue; // also keeps trees from growing through bridges
      if (Math.abs(terrain(x + 3, z, null, 0) - y) + Math.abs(terrain(x, z + 3, null, 0) - y) > (o.desert > 0.5 ? 2.2 : 3.6)) continue;
      const s = 0.74 + rs_ * 0.56; T.push(x, y - 0.18, z, rot, s, 0.88 + rh * 0.3, v, TRUNK[v] * s);
    }
    if (!far) { const m = Math.floor(r() * 5.5); for (let i = 0; i < m; i++) { const x = x0 + r() * 64, z = z0 + r() * 64, s = 0.8 + Math.pow(r(), 2.2) * 4.4, v = r() < 0.5 ? 0 : 1, rot = r() * TAU, hs = 0.8 + r() * 0.5; if (cityDist(x, z) < 30) continue; const y = terrain(x, z, o, 0); if (y < 0.4 || o.dRoad < 4 + s) continue; if (o.snow < 0.3 && o.desert < 0.3 && r() < 0.55) continue; K.push(x, y - s * 0.14, z, rot, s, hs, v, s * 0.43); } }
    return { trees: new Float32Array(T), rocks: new Float32Array(K) };
  }
  function buildFarTrees(cx, cz, count) { // 256 m cell -> compact records: x, y, z, scale, variant
    const out = []; for (let a = 0; a < 4; a++) for (let b = 0; b < 4; b++) { const t = buildTrees(cx * 4 + a, cz * 4 + b, count, 0.26).trees; for (let i = 0; i < t.length; i += TS) out.push(t[i], t[i + 1], t[i + 2], t[i + 4] * t[i + 5], t[i + 6]); } return new Float32Array(out);
  }
  /* ---------- black ice on snowy roads: placed by hash, so physics and rendering agree without storing anything ---------- */
  function iceSlot(e, k) { if (E.city[e] || hashI(e * 131 + k, 77, seed) > 0.42) return null; const w = ROAD[E.cls[e]].w, s = (k + 0.25 + 0.5 * hashI(e, k, seed + 5)) * 72, hw = 1.6 + hashI(e, k, seed + 7) * 1.7, hl = 4 + hashI(e, k, seed + 9) * 6; if (s < E.ta[e] + 24 || s > E.len[e] - E.tb[e] - 24) return null; const g = E.off[e] + Math.round(s / E.len[e] * E.n[e]); if (S.snow[g] < 0.8 || S.br[g] > 0) return null; return { s, u: (hashI(e, k, seed + 11) - 0.5) * 2 * (w - hw - 0.4), hw, hl }; }
  function onIce(e, s, u) { const p = iceSlot(e, Math.floor(s / 72)); if (!p) return false; const a = (s - p.s) / p.hl, b = (u - p.u) / p.hw; return a * a + b * b < 0.72; }
  function iceNear(x, z, R, max) { const seen = new Set(), out = []; for (let g = 0; g < S.count; g += 9) { if (S.snow[g] < 0.8 || Math.abs(S.x[g] - x) > R || Math.abs(S.z[g] - z) > R) continue; const e = S.e[g], k = Math.floor((g - E.off[e]) * E.len[e] / E.n[e] / 72), id = e * 1024 + k; if (seen.has(id)) continue; seen.add(id); const p = iceSlot(e, k); if (p) { const o = at(e, p.s, {}); out.push({ id, e, ...p, x: o.x + o.tz * p.u, z: o.z - o.tx * p.u, d: Math.hypot(o.x - x, o.z - z) }); } } return out.sort((a, b) => a.d - b.d).slice(0, max); }

  const surfaceIce = (x, z, o) => { surface(x, z, o); o.ice = o.edge >= 0 && o.mat === MAT.SNOWROAD && Math.abs(o.u) < o.w && onIce(o.edge, o.s, o.u); if (o.ice) { o.grip = 0.24; o.drag = 0.005; } return o; };
  const inCell = (grid, x, z) => grid.get(cellKey(x, z));
  return { seed, data, city, bay, PARK, nodes, E, S, events: data.events, traps: data.traps, natural, terrain, ground, surface: surfaceIce, project, roadFrame, roadFrame2, mkRoad: mkR, nearestRoad, nodeAt: (x, z, g) => nodeAt(ncell(x, z), x, z, g || 0), cityDist,
    buildingsAt: (x, z) => inCell(bGrid, x, z), furnitureAt: (x, z) => inCell(fGrid, x, z), furnitureCells: fGrid, buildPath, gps, spawn, findRoute, routeLen,
    buildTile, buildRoadCell, buildTrees, buildFarTrees, iceNear, at, coarse: () => ({ CH, CB }) };
}
const tileIndex = () => { const TV = 35, n = TV - 1, idx = new Uint16Array(n * n * 6); let k = 0; for (let b = 0; b < n; b++) for (let a = 0; a < n; a++) { const v = b * TV + a; idx[k++] = v; idx[k++] = v + TV; idx[k++] = v + 1; idx[k++] = v + 1; idx[k++] = v + TV; idx[k++] = v + TV + 1; } return idx; };
const FT = { LAMP: 0, HWLAMP: 1, HYDRANT: 2, TRASH: 3, BENCH: 4, CHEV_L: 5, CHEV_R: 6, POLE: 7, SIGNAL: 8, CONE: 9, BILLBOARD: 10, PALM: 11, TREE: 12, BARREL: 13, HAY: 14, CRATE: 15, UMBRELLA: 16, LOUNGER: 17, TOWER: 18 };
return { createWorld, tileIndex, HALF, SIZE, LAND_R, SEA, ROAD, MAT, FT, CG, RCELL: 256, TS: 8, BS: 8, FS: 6, MEDIAN, HIGHWAY, MAIN, AVENUE, STREET, MOUNTAIN, DIRT, Simplex2, mulberry32, hashI, Heap };
});
