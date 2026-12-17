/* Thimphu drone flight simulator: atmosphere, terrain, aircraft physics and autopilot.
   Plain script: defines SimCore in the browser and module.exports in Node.
   Coordinates: x metres east and y metres north of the DHI office, z metres above sea level.
   Energy use follows the same model as the route-fit matrix (performance.py), applied second by second. */
(function (root) {
'use strict';
const MARGIN = 1.25; // rated lift is taken as 80% of full thrust
const G = 9.80665, RG = 287.053, LAPSE = 0.0065, T0 = 288.15, P0 = 101325, RHO0 = 1.225, KR = 4 / 3 * 6371000, DEG = Math.PI / 180;
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const wrap = (a) => { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; };
const pressure = (h) => P0 * Math.pow(1 - LAPSE * h / T0, G / (RG * LAPSE));
const tempC = (h, t) => t - 6.5 * (h - 2320) / 1000;
const sigma = (h, t) => pressure(h) / (RG * (tempC(h, t) + 273.15)) / RHO0;
const isaSigma = (h) => pressure(h) / (RG * (T0 - LAPSE * h)) / RHO0;
const densityAlt = (s) => T0 / LAPSE * (1 - Math.pow(s, 1 / (G / (RG * LAPSE) - 1)));
const k80 = (mtow, alt, empty, pay) => Math.max(0.8 * mtow, empty + 0.5 * pay) / isaSigma(alt);
function rng(seed) { let a = seed >>> 0; return () => { a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
function gauss(r) { let u = 0; while (!u) u = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * r()); }

/* ---------- terrain ---------- */
class Terrain {
  constructor(grid, H) {
    this.g = grid; this.H = H; this.R = grid.rows; this.C = grid.cols; this.pads = [];
    this.xmin = grid.x0; this.xmax = grid.x0 + (grid.cols - 1) * grid.dx;
    this.ymax = grid.y0; this.ymin = grid.y0 - (grid.rows - 1) * grid.dy;
  }
  dsm(x, y) {
    const g = this.g; let c = (x - g.x0) / g.dx, r = (g.y0 - y) / g.dy;
    c = clamp(c, 0, this.C - 1.001); r = clamp(r, 0, this.R - 1.001);
    const c0 = c | 0, r0 = r | 0, fc = c - c0, fr = r - r0, i = r0 * this.C + c0, H = this.H, C = this.C;
    return H[i] * (1 - fr) * (1 - fc) + H[i + 1] * (1 - fr) * fc + H[i + C] * fr * (1 - fc) + H[i + C + 1] * fr * fc;
  }
  at(x, y) {
    for (const p of this.pads) { const dx = x - p.x, dy = y - p.y; if (dx * dx + dy * dy < p.r * p.r) return p.z; }
    const g = this.dsm(x, y), r = this.roof(x, y);
    return r > g ? r : g;
  }
  /* buildings as obstacles: roof heights on a 4 m grid, stored only in 64 m tiles that hold buildings */
  addCity(city) {
    const B = city.buildings, T = new Map(), TS = 64, CS = 4, N = TS / CS;
    const pip = (px, py, xs, ys) => { let inside = false; for (let i = 0, j = xs.length - 1; i < xs.length; j = i++) if ((ys[i] > py) !== (ys[j] > py) && px < (xs[j] - xs[i]) * (py - ys[i]) / (ys[j] - ys[i]) + xs[i]) inside = !inside; return inside; };
    for (let k = 0; k < B.base.length; k++) {
      const a = B.start[k], b = k + 1 < B.start.length ? B.start[k + 1] : B.coords.length / 2, xs = [], ys = [];
      for (let i = a; i < b; i++) { xs.push(B.coords[2 * i] / 10); ys.push(B.coords[2 * i + 1] / 10); }
      const top = (B.base[k] + B.height[k]) / 10;
      const x0 = Math.floor(Math.min(...xs) / CS), x1 = Math.floor(Math.max(...xs) / CS), y0 = Math.floor(Math.min(...ys) / CS), y1 = Math.floor(Math.max(...ys) / CS);
      for (let cx = x0; cx <= x1; cx++) for (let cy = y0; cy <= y1; cy++) {
        if (!pip((cx + 0.5) * CS, (cy + 0.5) * CS, xs, ys)) continue;
        const tx = Math.floor(cx / N), ty = Math.floor(cy / N), key = tx * 100003 + ty;
        let t = T.get(key); if (!t) { t = new Float32Array(N * N).fill(-1e9); T.set(key, t); }
        const i = (cy - ty * N) * N + (cx - tx * N); if (top > t[i]) { t[i] = top; if (B.style && B.style[k]) { if (!t.style) t.style = new Uint8Array(N * N); t.style[i] = B.style[k]; } }
      }
    }
    this.tiles = T; this.TN = N; this.CS = CS;
    // power lines: spans between tower tops, sagging 2% of their length at mid-span, indexed on a 100 m grid
    const PW = city.power; this.spans = []; this.wgrid = new Map();
    if (PW) for (let k = 0; k < PW.spans.length; k += 6) {
      const sp = { x1: PW.spans[k] / 10, y1: PW.spans[k + 1] / 10, z1: PW.spans[k + 2] / 10, x2: PW.spans[k + 3] / 10, y2: PW.spans[k + 4] / 10, z2: PW.spans[k + 5] / 10 };
      sp.len = Math.hypot(sp.x2 - sp.x1, sp.y2 - sp.y1); sp.sag = 0.02 * sp.len; if (sp.len < 1) continue;
      const id = this.spans.push(sp) - 1, G = 100;
      for (let gx = Math.floor((Math.min(sp.x1, sp.x2) - 20) / G); gx <= Math.floor((Math.max(sp.x1, sp.x2) + 20) / G); gx++)
        for (let gy = Math.floor((Math.min(sp.y1, sp.y2) - 20) / G); gy <= Math.floor((Math.max(sp.y1, sp.y2) + 20) / G); gy++) {
          const key = gx * 100003 + gy; let l = this.wgrid.get(key); if (!l) this.wgrid.set(key, (l = [])); l.push(id);
        }
    }
  }
  /* nearest power line: horizontal distance and the wire's height there */
  wire(x, y) {
    if (!this.wgrid) return null;
    const l = this.wgrid.get(Math.floor(x / 100) * 100003 + Math.floor(y / 100)); if (!l) return null;
    let best = null;
    for (const id of l) {
      const sp = this.spans[id], dx = sp.x2 - sp.x1, dy = sp.y2 - sp.y1, t = clamp(((x - sp.x1) * dx + (y - sp.y1) * dy) / (sp.len * sp.len), 0, 1);
      const hd = Math.hypot(sp.x1 + dx * t - x, sp.y1 + dy * t - y), z = sp.z1 + (sp.z2 - sp.z1) * t - 4 * sp.sag * t * (1 - t);
      if (!best || hd < best.d) best = { d: hd, z };
    }
    return best;
  }
  styleAt(x, y) { // 1: temple, lhakhang or dzong; 2: chorten
    if (!this.tiles) return 0;
    const cx = Math.floor(x / this.CS), cy = Math.floor(y / this.CS), N = this.TN, tx = Math.floor(cx / N), ty = Math.floor(cy / N), t = this.tiles.get(tx * 100003 + ty);
    return t && t.style ? t.style[(cy - ty * N) * N + (cx - tx * N)] : 0;
  }
  /* radio link margin, dB: free-space loss plus the worst single terrain or roof edge (ITU-R P.526 knife-edge) */
  linkMargin(ax, ay, az, bx, by, bz, radio) {
    const d = Math.max(1, Math.hypot(bx - ax, by - ay, bz - az)), dh = Math.hypot(bx - ax, by - ay), lam = 299.792458 / radio.mhz;
    let worst = -9;
    const n = Math.max(2, Math.ceil(dh / 60));
    for (let i = 1; i < n; i++) {
      const t = i / n, d1 = t * dh, d2 = dh - d1; if (d1 < 60 || d2 < 15) continue;
      const px = ax + (bx - ax) * t, py = ay + (by - ay) * t, ground = Math.max(this.dsm(px, py), this.roof(px, py)) + d1 * d2 / (2 * KR);
      const v = (ground - (az + (bz - az) * t)) * Math.sqrt(2 / lam * (d1 + d2) / (d1 * d2));
      if (v > worst) worst = v;
    }
    const J = worst > -0.78 ? 6.9 + 20 * Math.log10(Math.sqrt((worst - 0.1) ** 2 + 1) + worst - 0.1) : 0;
    const fspl = 20 * Math.log10(d / 1000) + 20 * Math.log10(radio.mhz) + 32.44;
    return radio.eirp + radio.rxGain - fspl - J - radio.fade - radio.sens;
  }
  /* ---- valley and slope winds ----
     A coarse grid (every 4th terrain cell, ~110 x 120 m) holds: the up-valley direction, upstream along the nearest
     river traced from the terrain (main rivers within ~1.6 km, streams within ~0.9 km), and that river's height; the local slope (smoothed over ~250 m) for slope winds; and the
     valley floor and ridge heights within ~1.3 km, which say how deep in a valley a point is. */
  windField() {
    if (this.wf) return this.wf;
    const S = 4, R = Math.floor((this.R - 1) / S) + 1, Cc = Math.floor((this.C - 1) / S) + 1, N = R * Cc;
    const h = new Float32Array(N);
    for (let r = 0; r < R; r++) for (let c = 0; c < Cc; c++) h[r * Cc + c] = this.H[r * S * this.C + c * S];
    const pass = (src, rad, op) => { // one separable pass of a box blur ('avg') or a min/max filter, rows then columns
      const tmp = new Float32Array(N), out = new Float32Array(N);
      const run = (get, set, len, count) => { for (let k = 0; k < count; k++) for (let i = 0; i < len; i++) {
        let acc = op === 'avg' ? 0 : op === 'min' ? 1e9 : -1e9, n = 0;
        for (let j = Math.max(0, i - rad); j <= Math.min(len - 1, i + rad); j++) { const v = get(k, j); if (op === 'avg') { acc += v; n++; } else if (op === 'min') { if (v < acc) acc = v; } else if (v > acc) acc = v; }
        set(k, i, op === 'avg' ? acc / n : acc); } };
      run((r, c) => src[r * Cc + c], (r, c, v) => (tmp[r * Cc + c] = v), Cc, R);
      run((c, r) => tmp[r * Cc + c], (c, r, v) => (out[r * Cc + c] = v), R, Cc);
      return out;
    };
    const blur = (a, rad, n) => { for (let i = 0; i < n; i++) a = pass(a, rad, 'avg'); return a; };
    const dx = this.g.dx * S, dy = this.g.dy * S, grad = (a) => {
      const gx = new Float32Array(N), gy = new Float32Array(N);
      for (let r = 0; r < R; r++) for (let c = 0; c < Cc; c++) {
        const c0 = Math.max(0, c - 1), c1 = Math.min(Cc - 1, c + 1), r0 = Math.max(0, r - 1), r1 = Math.min(R - 1, r + 1);
        gx[r * Cc + c] = (a[r * Cc + c1] - a[r * Cc + c0]) / ((c1 - c0) * dx);
        gy[r * Cc + c] = -(a[r1 * Cc + c] - a[r0 * Cc + c]) / ((r1 - r0) * dy);   // rows run south
      }
      return [gx, gy];
    };
    const small = blur(h, 2, 2), ridge = blur(pass(h, 12, 'max'), 4, 2), lowAround = blur(pass(h, 12, 'min'), 4, 2);
    const [sgx, sgy] = grad(small);
    // river network: fill pits (priority flood), steepest-descent flow, accumulated catchment
    const heap = [], key = new Float32Array(N);
    const push = (i) => { heap.push(i); let k = heap.length - 1; while (k) { const q = (k - 1) >> 1; if (key[heap[q]] <= key[i]) break; heap[k] = heap[q]; k = q; } heap[k] = i; };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { let k = 0; for (;;) { const a = 2 * k + 1, b = a + 1; let m = k, mv = key[last]; if (a < heap.length && key[heap[a]] < mv) { m = a; mv = key[heap[a]]; } if (b < heap.length && key[heap[b]] < mv) m = b; if (m === k) break; heap[k] = heap[m]; k = m; } heap[k] = last; } return top; };
    const fill = Float32Array.from(h), seen = new Uint8Array(N), NB = [[-1, -1], [-1, 0], [-1, 1], [0, -1], [0, 1], [1, -1], [1, 0], [1, 1]];
    for (let r = 0; r < R; r++) for (let c = 0; c < Cc; c++) if (r === 0 || c === 0 || r === R - 1 || c === Cc - 1) { const i = r * Cc + c; seen[i] = 1; key[i] = fill[i]; push(i); }
    while (heap.length) { const i = pop(), r = (i / Cc) | 0, c = i % Cc; for (const [dr, dc] of NB) { const rr = r + dr, cc = c + dc; if (rr < 0 || cc < 0 || rr >= R || cc >= Cc) continue; const j = rr * Cc + cc; if (seen[j]) continue; seen[j] = 1; fill[j] = Math.max(fill[j], fill[i] + 0.01); key[j] = fill[j]; push(j); } }
    const down = new Int32Array(N).fill(-1);
    for (let r = 0; r < R; r++) for (let c = 0; c < Cc; c++) { const i = r * Cc + c; let best = 0; for (const [dr, dc] of NB) { const rr = r + dr, cc = c + dc; if (rr < 0 || cc < 0 || rr >= R || cc >= Cc) continue; const j = rr * Cc + cc, sl = (fill[i] - fill[j]) / Math.hypot(dr * dy, dc * dx); if (sl > best) { best = sl; down[i] = j; } } }
    const order = Array.from({ length: N }, (_, i) => i).sort((a, b) => fill[b] - fill[a]), acc = new Float32Array(N).fill(1);
    for (const i of order) if (down[i] >= 0) acc[down[i]] += acc[i];
    // up-valley direction along a river: from the point 6 steps downstream back to here
    const dirOf = (i) => { let j = i; for (let k = 0; k < 6 && down[j] >= 0; k++) j = down[j]; const dxm = ((i % Cc) - (j % Cc)) * dx, dym = -(((i / Cc) | 0) - ((j / Cc) | 0)) * dy, l = Math.hypot(dxm, dym) || 1; return [dxm / l, dym / l]; };
    // each cell takes the nearest main river (catchment over ~35 km2) within ~1.6 km, else the nearest stream (over ~4 km2) within ~0.9 km
    const label = (minAcc, maxDist) => {
      const dist = new Float32Array(N).fill(1e9), src = new Int32Array(N).fill(-1); heap.length = 0;
      for (let i = 0; i < N; i++) if (acc[i] >= minAcc) { dist[i] = 0; src[i] = i; key[i] = 0; push(i); }
      while (heap.length) { const i = pop(); if (key[i] > dist[i]) continue; const r = (i / Cc) | 0, c = i % Cc;
        for (const [dr, dc] of NB) { const rr = r + dr, cc = c + dc; if (rr < 0 || cc < 0 || rr >= R || cc >= Cc) continue; const j = rr * Cc + cc, d = dist[i] + Math.hypot(dr * dy, dc * dx);
          if (d < dist[j] && d < maxDist) { dist[j] = d; src[j] = src[i]; key[j] = d; push(j); } } }
      return src;
    };
    const cell = dx * dy, major = label(35e6 / cell, 1600), minor = label(4e6 / cell, 900);
    const vx = new Float32Array(N), vy = new Float32Array(N), floor = Float32Array.from(lowAround);
    for (let i = 0; i < N; i++) { const k = major[i] >= 0 ? major[i] : minor[i]; if (k < 0) continue; const [a, b] = dirOf(k); vx[i] = a; vy[i] = b; floor[i] = Math.min(h[k], lowAround[i] + 200); }
    return (this.wf = { R, C: Cc, S, vx, vy, sgx, sgy, floor, ridge, acc });
  }
  windAt(x, y, z, cfg, out) {
    out = out || {}; out.x = 0; out.y = 0; out.z = 0; out.turb = 0;
    if (!cfg || (!cfg.valley && !cfg.slope && !cfg.aloft)) return out;
    const f = this.windField(), g = this.g;
    let c = (x - g.x0) / (g.dx * f.S), r = (g.y0 - y) / (g.dy * f.S);
    c = clamp(c, 0, f.C - 1.001); r = clamp(r, 0, f.R - 1.001);
    const c0 = c | 0, r0 = r | 0, fc = c - c0, fr = r - r0, i = r0 * f.C + c0, C = f.C;
    const at = (a) => a[i] * (1 - fr) * (1 - fc) + a[i + 1] * (1 - fr) * fc + a[i + C] * fr * (1 - fc) + a[i + C + 1] * fr * fc;
    const fl = at(f.floor), rg = at(f.ridge), vx = at(f.vx), vy = at(f.vy), sgx = at(f.sgx), sgy = at(f.sgy);
    const agl = Math.max(0, z - this.dsm(x, y)), depth = Math.max(rg - fl, 60), hv = (z - fl) / depth;
    const smooth = (a, b, v) => { const t = clamp((v - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
    if (cfg.valley) { // along the valley, strongest in its lower half, fading out toward the ridge tops
      const vm = Math.hypot(vx, vy);
      if (vm > 0.05) { const k = cfg.valley * clamp(hv / 0.08, 0, 1) * (1 - smooth(0.55, 1.15, hv)) * clamp((depth - 150) / 450, 0, 1) / Math.max(vm, 0.6); out.x += vx * k; out.y += vy * k; }
    }
    if (cfg.slope) { // a thin layer up (day) or down (morning) the local slope, peaking ~25 m above the ground
      const sm = Math.hypot(sgx, sgy);
      if (sm > 0.03) { const v = cfg.slope * (agl / 25) * Math.exp(1 - agl / 25) * Math.min(1, sm / 0.35); out.x += sgx / sm * v; out.y += sgy / sm * v; out.z += v * Math.min(0.5, sm) * 0.6; }
    }
    if (cfg.aloft) { // the wind above the ridges, sheltered in the valleys; it lifts on slopes facing it and sinks in their lee
      const a = (cfg.from || 0) * DEG, ux = -Math.sin(a), uy = -Math.cos(a), sh = 0.2 + 0.8 * smooth(0.25, 1.05, hv);
      out.x += ux * cfg.aloft * sh; out.y += uy * cfg.aloft * sh;
      out.z += clamp((ux * sgx + uy * sgy) * cfg.aloft * sh * Math.exp(-agl / 250), -3, 3);
      const up = Math.max(this.dsm(x - ux * 600, y - uy * 600), this.dsm(x - ux * 1200, y - uy * 1200));
      out.turb += 0.3 * cfg.aloft * clamp((up - z + 100) / 300, 0, 1);
    }
    out.turb += 0.18 * Math.hypot(out.x, out.y);
    return out;
  }
  roof(x, y) {
    if (!this.tiles) return -1e9;
    const cx = Math.floor(x / this.CS), cy = Math.floor(y / this.CS), N = this.TN, tx = Math.floor(cx / N), ty = Math.floor(cy / N);
    const t = this.tiles.get(tx * 100003 + ty); return t ? t[(cy - ty * N) * N + (cx - tx * N)] : -1e9;
  }
  inside(x, y, m) { m = m || 0; return x > this.xmin + m && x < this.xmax - m && y > this.ymin + m && y < this.ymax - m; }
  /* radio line of sight from antenna a to point b, earth bulge with k = 4/3, ignoring the first `skip` metres */
  los(ax, ay, az, bx, by, bz, skip) {
    const d = Math.hypot(bx - ax, by - ay); if (d < 1) return true;
    const n = Math.ceil(d / 45);
    for (let i = 1; i < n; i++) {
      const t = i / n, s = t * d; if (s < (skip || 150) || d - s < 25) continue;
      const z = az + (bz - az) * t - s * (d - s) / (2 * KR);
      const px = ax + (bx - ax) * t, py = ay + (by - ay) * t;
      if (this.dsm(px, py) > z || this.roof(px, py) > z) return false;
    }
    return true;
  }
}

/* ---------- aircraft parameters ---------- */
// seasonal valley and slope winds, m/s: + is up-valley / up-slope (afternoon heating), - is down (night cooling)
const VALLEY = { summer: { valley: 7, slope: 2.5 }, winter: { valley: -2.5, slope: -1.2 } };
// the drone rules as published conditions (BCAA via BBS and Business Bhutan); 500 m line of sight is an assumption
const RULES = { maxAgl: 90, vlos: 500, maxKg: 6, airportR: 4828, airport: { x: -21232, y: -7838 } };
const SPAN = { fc100: 3.4, fc30: 3.1, m400: 1.6, m4t: 0.6, m4td: 0.7, mtm2: 1.4, mtm3: 2.1, wc198: 2.0, zp1: 3.3, zp2: 3.4, avy: 2.4, qtrin: 2.4, wray: 1.3, wraystd: 1.3, cw20e: 3.6, cw25: 4.4, dqevo: 2.7 };
const VMAX = { fc100: 20, fc30: 20, m400: 25, m4t: 21, m4td: 21, mtm2: 16, mtm3: 20 };
function params(ac) {
  const p = { id: ac.id, kind: ac.kind, ac, empty: ac.empty_kg, maxPay: ac.max_payload_kg, mtow: ac.mtow_kg, notes: [], span: SPAN[ac.id] || 1.5 };
  const mn = p.empty + 0.5 * p.maxPay;
  if (ac.kind === 'multirotor') {
    p.vmax = VMAX[ac.id] || 18; p.tilt = 30 * DEG; p.vup = 5; p.vdn = 4; p.hover = true;
    if (ac.thrust_k) p.K = ac.thrust_k;
    else if (ac.da_max_m) { p.K = ac.mtow_kg / isaSigma(ac.da_max_m); p.notes.push('Lift sized so it can just carry its maximum weight at its density-altitude limit.'); }
    else p.K = ac.mtow_kg / isaSigma(4000);
    p.CdA = 2 * mn * G * Math.tan(p.tilt) / (RHO0 * p.vmax * p.vmax);
    p.Pref = ac.p_ref_w; p.Wref = ac.hover_kg; p.cf = ac.cruise_factor; p.Wh = ac.battery_wh;
  } else {
    p.hover = ac.kind === 'vtol';
    p.V0 = ac.cruise_ms; p.Vs = 0.62 * ac.cruise_ms; p.LD = 10; p.TW = 0.3;
    p.fref = ac.f_ref; p.ref = ac.ref_kg; p.n = ac.n_c; p.Wh = ac.battery_wh;
    p.vmax = 10; p.tilt = 15 * DEG; p.vup = 4; p.vdn = 4;
    if (ac.thrust_k) p.K = ac.thrust_k;
    else if (ac.hover_max_alt_m) p.K = k80(ac.mtow_kg, ac.hover_max_alt_m, ac.empty_kg, ac.max_payload_kg);
    else { p.K = ac.mtow_kg / isaSigma(5000); if (p.hover) p.notes.push('No altitude limit published: hover lift assumed to carry full weight up to 5,000 m.'); }
    p.CdA = 2 * mn * G * Math.tan(p.tilt) / (RHO0 * 144);
    p.hoverDest = ac.hover_dest_s || 0;
  }
  return p;
}

/* ---------- simulation ---------- */
class Sim {
  constructor(world, terrain, o) {
    this.world = world; this.terrain = terrain; this.o = o;
    this.ac = world.aircraft.find((a) => a.id === o.aircraft);
    this.p = params(this.ac);
    this.route = world.routes.find((r) => r.id === o.route);
    const se = world.seasons[o.season]; this.t2320 = se.t2320; this.cap = se.cap;
    this.hub = world.hubs[this.route.hub];
    this.windMean = { x: 0, y: 0 };
    this.setWind(o.wind || { speed: 0, from: 200, gust: 0.25 });
    this.rand = rng(o.seed || 7);
    this.reset();
  }
  setWind(w) {
    // modes: 'calm'; 'uniform' (one wind everywhere, speed from direction); 'valley' (seasonal valley and slope winds,
    // plus `speed` as the wind aloft from `from`). Older settings without a mode are uniform.
    this.wind = w; const mode = w.mode || (w.speed ? 'uniform' : 'calm'), a = (w.from || 0) * DEG;
    const uni = mode === 'uniform' ? w.speed : 0;
    this.windMean = { x: -uni * Math.sin(a), y: -uni * Math.cos(a) };
    const sv = VALLEY[this.o.season] || VALLEY.summer;
    this.windCfg = mode === 'valley' ? { valley: sv.valley, slope: sv.slope, aloft: w.speed || 0, from: w.from || 0 } : null;
    this.wm = { x: this.windMean.x, y: this.windMean.y }; this._wl = {};
  }
  reset() {
    const r = this.route, h = this.hub;
    this.terrain.pads = Object.values(this.world.hubs).map((hb) => ({ x: hb.x, y: hb.y, r: 9, z: hb.pad }));
    this.s = {
      t: 0, x: h.x, y: h.y, z: h.pad, vx: 0, vy: 0, vz: 0, yaw: Math.atan2(r.x1 - r.x0, r.y1 - r.y0), pitch: 0, roll: 0,
      mode: 'ground', landed: true, used: 0, payload: clamp(this.o.payload || 0, 0, this.p.maxPay), Ve: 0, psi: 0, gamma: 0, bank: 0,
      T: 0, rate: 0, thrustUse: 0, limited: false, stall: false, phase: 'pre', phaseT: 0, done: null, delivered: false,
      maxZ: h.pad, minSig: sigma(h.pad, this.t2320), warnings: [], events: [], limT: 0, startZ: h.pad
    };
    this.s.psi = this.s.yaw;
    this.gust = { x: 0, y: 0, z: 0 }; this.w = { x: 0, y: 0, z: 0 };
    this.log = []; this.logT = -1; this.orbit = null; this.zreqT = -1; this.zreqV = -1e9;
    this.payload0 = this.s.payload;
    this.setLeg(false);
    this.ev('Ready on the ' + this.hub.name + ' pad');
  }
  ev(text) { this.s.events.push({ t: this.s.t, text }); if (this.s.events.length > 40) this.s.events.shift(); }
  setLeg(back) {
    const r = this.route; this.back = back;
    this.A = back ? { x: r.x1, y: r.y1 } : { x: r.x0, y: r.y0 };
    this.B = back ? { x: r.x0, y: r.y0 } : { x: r.x1, y: r.y1 };
    this.L = Math.hypot(this.B.x - this.A.x, this.B.y - this.A.y);
    this.ux = (this.B.x - this.A.x) / this.L; this.uy = (this.B.y - this.A.y) / this.L;
    this.trk = Math.atan2(this.ux, this.uy);
    this.zreqT = -1; this.spiral = null; this._apZ = null;
    // obstacle envelope along the leg: highest surface (ground or roof) within 12 m either side, every 6 m
    const n = Math.ceil(this.L / 6) + 1, env = new Float32Array(n);
    for (let i = 0; i < n; i++) {
      const a = Math.min(i * 6, this.L), x = this.A.x + this.ux * a, y = this.A.y + this.uy * a;
      env[i] = Math.max(this.terrain.at(x, y), this.terrain.at(x + this.uy * 12, y - this.ux * 12), this.terrain.at(x - this.uy * 12, y + this.ux * 12));
      const w = this.terrain.wire(x, y); if (w && w.d < 25) env[i] = Math.max(env[i], w.z + 10);   // keep clear of power lines
    }
    this.env = env;
  }
  envMax(a0, a1) {
    const e = this.env, i0 = clamp(Math.floor(a0 / 6), 0, e.length - 1), i1 = clamp(Math.ceil(a1 / 6), 0, e.length - 1);
    let h = -1e9; for (let i = i0; i <= i1; i++) if (e[i] > h) h = e[i]; return h;
  }
  transZ() { // height to switch to wing-borne flight: 30 m up, and clear of the ground within 450 m by 50 m when the route climbs
    const s = this.s; let h = this.terrain.at(s.x, s.y) + 30;
    const need = this.zReq(0); if (need <= h) return h;
    let hi = -1e9; for (let rr = 100; rr <= 300; rr += 100) for (let k = 0; k < 16; k++) { const t = k / 16 * 2 * Math.PI; hi = Math.max(hi, this.terrain.at(s.x + rr * Math.cos(t), s.y + rr * Math.sin(t))); }
    return Math.max(h, Math.min(need, hi + 40));
  }
  approachZ() { // height to arrive over B on the wing: clear of the ground within 350 m
    if (this._apZ) return this._apZ;
    let h = this.terrain.at(this.B.x, this.B.y);
    for (let rr = 100; rr <= 200; rr += 100) for (let k = 0; k < 16; k++) { const t = k / 16 * 2 * Math.PI; h = Math.max(h, this.terrain.at(this.B.x + rr * Math.cos(t), this.B.y + rr * Math.sin(t))); }
    return (this._apZ = h + 35);
  }
  along() {
    const s = this.s, dx = s.x - this.A.x, dy = s.y - this.A.y;
    return { a: dx * this.ux + dy * this.uy, e: dx * this.uy - dy * this.ux };
  }
  prof(a) { // planned altitude at distance a along the current leg (kept under 90 m above the ground when flying to the rules)
    if (this.o.rulesCap) { const x = this.A.x + this.ux * clamp(a, 0, this.L), y = this.A.y + this.uy * clamp(a, 0, this.L); return Math.min(this.prof0(a), this.terrain.at(x, y) + RULES.maxAgl - 5); }
    return this.prof0(a);
  }
  prof0(a) {
    const pr = this.route.prof;
    let k = clamp(a / this.L, 0, 1) * pr[pr.length - 1][0]; if (this.back) k = pr[pr.length - 1][0] - k;
    let lo = 0, hi = pr.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (pr[m][0] <= k) lo = m; else hi = m; }
    const f = (k - pr[lo][0]) / Math.max(1e-9, pr[hi][0] - pr[lo][0]);
    return pr[lo][1] + (pr[hi][1] - pr[lo][1]) * clamp(f, 0, 1);
  }
  mass() { return this.p.empty + this.s.payload; }
  sig() { return sigma(this.s.z, this.t2320); }
  hoverLift(z) { const s = sigma(z === undefined ? this.s.z : z, this.t2320); return this.p.K * s; } // kg it can hold up

  /* ---- wind with Ornstein-Uhlenbeck gusts ---- */
  updWind(dt) {
    const s = this.s, L = this.terrain.windAt(s.x, s.y, s.z, this.windCfg, this._wl);
    const sp = this.windCfg ? 0 : this.wind.speed, sd = (this.wind.gust || 0.25) * sp + 0.15 + L.turb, tau = 5, k = Math.sqrt(2 * dt / tau);
    this.gust.x += -this.gust.x / tau * dt + sd * k * gauss(this.rand);
    this.gust.y += -this.gust.y / tau * dt + sd * k * gauss(this.rand);
    this.gust.z += -this.gust.z / tau * dt + 0.35 * sd * k * gauss(this.rand);
    const agl = s.z - this.terrain.at(s.x, s.y), f = s.landed ? 0 : clamp(agl / 40, 0.35, 1), on = s.landed ? 0 : 1;
    this.w.x = (this.windMean.x + this.gust.x) * f + L.x * on; this.w.y = (this.windMean.y + this.gust.y) * f + L.y * on; this.w.z = this.gust.z * f + L.z * on;
    this.wm.x = this.windMean.x + L.x; this.wm.y = this.windMean.y + L.y; this.wm.z = L.z; this.wm.turb = sd;
  }

  /* ---- hover physics (multirotors, and VTOLs on their lift rotors) ---- */
  hoverStep(dt, c) {
    const p = this.p, s = this.s, m = this.mass(), sg = this.sig(), rho = sg * RHO0, sq = Math.sqrt(sg);
    const Tmax = s.used >= 1 ? 0 : MARGIN * p.K * sg * G;
    if (p.ac.rel_alt_m && c.vz > 0 && s.z >= s.startZ + p.ac.rel_alt_m) { c.vz = 0; this.flag('height'); }
    if (c.vz < 0) { // descent protection: never sink faster than the motors can stop before the ground
      const ab = clamp(0.5 * (Tmax / m - G), 0.12, 3), agl = s.z - this.terrain.at(s.x, s.y);
      c.vz = Math.max(c.vz, -Math.sqrt(2 * ab * Math.max(agl - 0.4, 0)) - 0.35);
    }
    const rx = s.vx - this.w.x, ry = s.vy - this.w.y, rz = s.vz - this.w.z, rm = Math.hypot(rx, ry, rz);
    const kd = 0.5 * rho * p.CdA * rm, Fx = -kd * rx, Fy = -kd * ry, Fz = -1.5 * kd * rz;
    let ax = 1.1 * (c.vx - s.vx), ay = 1.1 * (c.vy - s.vy);
    const amax = G * Math.tan(p.tilt), am = Math.hypot(ax, ay); if (am > amax) { ax *= amax / am; ay *= amax / am; }
    const az = clamp(1.6 * (c.vz - s.vz), -3, 3);
    let Tz = Math.max(m * (az + G) - Fz, 0.15 * m * G), Tx = m * ax - Fx, Ty = m * ay - Fy, lim = false;
    if (Tz > Tmax) { Tz = Tmax; Tx = 0; Ty = 0; lim = Tmax > 0; }
    else {
      const hm = Math.min(Math.sqrt(Tmax * Tmax - Tz * Tz), Tz * Math.tan(p.tilt)), hl = Math.hypot(Tx, Ty);
      if (hl > hm) { Tx *= hm / hl; Ty *= hm / hl; if (hm < Tz * Math.tan(p.tilt) * 0.98) lim = true; }
    }
    const T = Math.hypot(Tx, Ty, Tz);
    s.vx += (Tx + Fx) / m * dt; s.vy += (Ty + Fy) / m * dt; s.vz += ((Tz + Fz) / m - G) * dt;
    const yr = c.yawTo !== undefined ? clamp(1.5 * wrap(c.yawTo - s.yaw), -0.9, 0.9) : (c.yawRate || 0);
    s.yaw = wrap(s.yaw + yr * dt);
    const tx = Tx / Math.max(Tz, 1), ty = Ty / Math.max(Tz, 1), sy = Math.sin(s.yaw), cy = Math.cos(s.yaw);
    s.pitch = Math.atan(tx * sy + ty * cy); s.roll = Math.atan(tx * cy - ty * sy);
    s.T = T; s.thrustUse = Tmax > 0 ? T / Tmax : 1; s.limited = lim;
    // energy
    const vh = Math.hypot(rx, ry);
    if (p.kind === 'multirotor') {
      let P = p.Pref * Math.pow(Math.max(Tz, 0) / (G * p.Wref), 1.25) / sq;   // forward-flight drag is in the cruise factor
      P *= 1 + (p.cf - 1) * Math.min(vh / 15, 1);
      if (vh > 15) P += 0.5 * rho * p.CdA * (vh * vh * vh - 3375) / 0.7;
      if (s.vz > 0) P += m * G * s.vz / 0.6;
      s.power = P; s.rate = P / 3600 / (p.Wh * this.cap);
    } else {
      let b = 6 * p.V0 * p.fref * Math.pow(T / (G * p.ref), 1.5) / sq;
      if (s.vz > 0) b += p.fref * Math.pow(m / p.ref, p.n) * p.LD * s.vz;
      s.rate = b / this.cap; s.power = p.Wh ? b * p.Wh * 3600 : null;
    }
  }

  /* ---- fixed-wing physics ---- */
  fwStep(dt, c) {
    const p = this.p, s = this.s, m = this.mass(), W = m * G, sg = this.sig(), sq = Math.sqrt(sg);
    const bankCmd = clamp(1.8 * wrap(c.psi - s.psi), -30 * DEG, 30 * DEG);
    s.bank += clamp(bankCmd - s.bank, -25 * DEG * dt, 25 * DEG * dt);
    const TAS = s.Ve / sq, cb = Math.cos(s.bank);
    s.psi = wrap(s.psi + G * Math.tan(s.bank) / Math.max(TAS, 5) * dt);
    const r = s.Ve / p.V0, D = W / p.LD * (0.5 * r * r + 0.5 / (r * r * cb * cb));
    const Tmax = s.used >= 1 ? 0 : p.TW * W * Math.pow(sg, 0.8);
    const dV = clamp(0.4 * (c.Ve - s.Ve), -1.5, 1.5) / sq;     // true-airspeed change wanted, m/s²
    const Treq = D + W * c.vz / TAS + m * dV;
    const T = clamp(Treq, 0, Tmax);
    let vz = c.vz, dT = dV;
    if (Treq > Tmax) { // short of thrust: hold airspeed above stall first, climb with what's left
      vz = ((T - D) * TAS - m * TAS * dT) / W;
      if (vz < c.vz && s.Ve < p.Vs * 1.15) { dT = Math.min(dT, 0); vz = ((T - D) * TAS - m * TAS * dT) / W; }
      s.limited = c.vz > 0.5 && vz < c.vz - 0.5;
    } else s.limited = false;
    s.Ve = Math.max(2, s.Ve + dT * sq * dt);
    s.stall = s.Ve < p.Vs / Math.sqrt(cb);
    if (s.stall) vz = Math.min(vz, -7);
    s.gamma = Math.asin(clamp(vz / Math.max(TAS, 1), -0.9, 0.9));
    const vh = TAS * Math.cos(s.gamma);
    s.vx = vh * Math.sin(s.psi) + this.w.x; s.vy = vh * Math.cos(s.psi) + this.w.y; s.vz = vz + this.w.z;
    s.yaw = s.psi; s.pitch = -s.gamma; s.roll = s.bank;
    s.T = T; s.thrustUse = Tmax > 0 ? T / Tmax : 1;
    const f = p.fref * Math.pow(m / p.ref, p.n);
    s.rate = f * TAS * Math.max(0.25, T / (W / p.LD)) / this.cap; s.power = p.Wh ? s.rate * this.cap * p.Wh * 3600 : null;
  }

  /* ---- VTOL transition: wing takes over the weight as airspeed builds ---- */
  transStep(dt, c, dir) {
    const p = this.p, s = this.s, m = this.mass(), W = m * G, sg = this.sig(), sq = Math.sqrt(sg);
    s.Ve = clamp(s.Ve + dir * 2.2 * dt, 0, p.V0);
    const wl = clamp((s.Ve - 0.3 * p.V0) / (1.1 * p.Vs - 0.3 * p.V0), 0, 1);
    const rotorNeed = (1 - wl) * m, lift = s.used >= 1 ? 0 : MARGIN * p.K * sg;
    let vz = clamp(c.vz, -2, 2);
    if (rotorNeed > lift) { vz = Math.min(vz, -2 * (rotorNeed - lift) / Math.max(rotorNeed, 0.1) - 0.5); s.limited = true; } else s.limited = false;
    s.psi = wrap(s.psi + clamp(1.0 * wrap(c.psi - s.psi), -0.4, 0.4) * dt);
    const TAS = s.Ve / sq;
    s.vx = TAS * Math.sin(s.psi) + this.w.x * (0.4 + 0.6 * wl); s.vy = TAS * Math.cos(s.psi) + this.w.y * (0.4 + 0.6 * wl); s.vz = vz;
    s.yaw = s.psi; s.pitch = 0; s.roll = 0; s.bank = 0; s.gamma = 0;
    const f = p.fref * Math.pow(m / p.ref, p.n);
    const hb = 6 * p.V0 * p.fref * Math.pow(rotorNeed / p.ref, 1.5) / sq;
    const fwb = TAS > 1 ? f * TAS * (0.5 * (s.Ve / p.V0) ** 2 + 0.5 * Math.min(4, (p.V0 / Math.max(s.Ve, 1)) ** 2) * wl) : 0;
    s.rate = (hb + fwb + f * p.LD * Math.max(vz, 0)) / this.cap; s.power = p.Wh ? s.rate * this.cap * p.Wh * 3600 : null;
    s.thrustUse = lift > 0 ? rotorNeed / lift : 1; s.T = rotorNeed * G;
    if (dir > 0 && s.Ve >= 1.12 * p.Vs) { s.mode = 'fw'; this.ev('Wing-borne at ' + Math.round(TAS) + ' m/s'); }
    if (dir < 0 && s.Ve <= 2.5) { s.mode = 'hover'; s.Ve = 0; this.ev('Back on lift rotors'); }
  }

  flag(k) { this._flags[k] = 1; }

  /* ---- one physics step ---- */
  step(dt, input) {
    const s = this.s; if (s.done) return;
    this._flags = {};
    this.updWind(dt);
    let c;
    if (input && input.manual) c = this.manual(input);
    else c = this.autopilot(dt);
    if (!c) return;
    if (s.mode === 'ground') {
      s.rate = 0; s.power = 0; s.T = 0; s.thrustUse = 0;
      if (c.launch) { this.launch(); c = input && input.manual ? { psi: s.psi, vz: 2, Ve: this.p.V0 } : this.autopilot(dt); }
      else if (c.vz > 0.3 && this.p.hover) { s.mode = 'hover'; s.landed = false; this.ev('Lift-off'); }
      else { this.tick(dt); return; }
    }
    if (s.mode !== 'hover') { if (c.psi === undefined || isNaN(c.psi)) c.psi = s.psi; if (c.Ve === undefined) c.Ve = this.p.V0 || 0; if (c.vz === undefined) c.vz = 0; }
    else { if (c.vx === undefined) { c.vx = s.vx; c.vy = s.vy; } if (c.vz === undefined) c.vz = 0; }
    if (s.mode === 'hover') this.hoverStep(dt, c);
    else if (s.mode === 'fw') this.fwStep(dt, c);
    else if (s.mode === 'trans') this.transStep(dt, c, 1);
    else if (s.mode === 'transback') this.transStep(dt, c, -1);
    s.used += s.rate * dt;
    if (s.used >= 1 && !s.emptyT) { s.emptyT = s.t; this.ev('Battery empty'); }
    s.x += s.vx * dt; s.y += s.vy * dt; s.z += s.vz * dt;
    // ground contact
    const gz = this.terrain.at(s.x, s.y);
    if (s.z <= gz) {
      const vh = Math.hypot(s.vx, s.vy);   // touchdown speed over the ground, not through the air
      if (s.mode === 'hover' && s.vz > -2.6 && vh < 2.5 && s.used < 1) {
        s.z = gz; s.vx = s.vy = s.vz = 0; s.mode = 'ground'; s.landed = true; s.pitch = s.roll = 0; this.ev('Touched down');
        if (this.onLand) this.onLand();
      } else {
        s.z = gz; this.finish(s.used >= 1 ? 'empty' : 'crash',
          s.used >= 1 ? 'Came down after the battery ran out' : 'Hit the ground at ' + Math.round(Math.hypot(vh, s.vz)) + ' m/s');
      }
    }
    if (!s.done && !s.landed) { const w = this.terrain.wire(s.x, s.y); if (w && w.d < 1.2 + this.p.span / 2 && Math.abs(s.z - w.z) < 1.5) this.finish('crash', 'Hit a power line'); }
    if (!this.terrain.inside(s.x, s.y, 50)) this.finish('offmap', 'Flew off the edge of the map');
    this.tick(dt);
  }
  tick(dt) {
    const s = this.s; s.t += dt; s.phaseT += dt;
    const sg = this.sig(); s.sig = sg; s.da = densityAlt(sg); s.agl = s.z - this.terrain.at(s.x, s.y);
    if (s.z > s.maxZ) s.maxZ = s.z; if (sg < s.minSig) s.minSig = sg;
    const a = this.ac, f = this._flags || {};
    const lowLift = this.p.hover && !s.landed && (s.mode === 'hover' || s.mode === 'trans' || s.mode === 'transback') && this.mass() > this.hoverLift() * 1.001;
    s.limT = s.limited ? s.limT + dt : 0;
    const W = [];
    if (s.used >= 1) W.push(['empty', 'Battery empty']);
    else if (s.used >= 0.75) W.push(['reserve', 'Into the 25% battery reserve']);
    if (lowLift) W.push(['lift', 'Heavier than its rated lift in this air']);
    if (s.limT > 1) W.push(['thrust', s.mode === 'fw' ? 'Climbing as fast as it can' : 'At full thrust']);
    if (s.stall) W.push(['stall', 'Stall']);
    if (a.max_alt_m && s.z > a.max_alt_m) W.push(['ceiling', 'Above its ' + fmtInt(a.max_alt_m) + ' m ceiling']);
    if (a.da_max_m && s.da > a.da_max_m && !s.landed) W.push(['da', 'Density altitude ' + fmtInt(s.da) + ' m, over its ' + fmtInt(a.da_max_m) + ' m limit']);
    if (a.hover_max_alt_m && (s.mode === 'hover' || s.mode === 'trans' || s.mode === 'transback') && s.z > a.hover_max_alt_m) W.push(['hoveralt', 'Hovering above its ' + fmtInt(a.hover_max_alt_m) + ' m hover limit']);
    if (f.height) W.push(['height', 'At its ' + fmtInt(a.rel_alt_m) + ' m height limit above take-off']);
    if (a.payload_alt_m && s.payload > 0 && s.z > a.payload_alt_m) W.push(['payalt', 'Carrying cargo above ' + fmtInt(a.payload_alt_m) + ' m']);
    if (!s.landed && s.mode === 'fw' && s.agl < 25) W.push(['terrain', 'Terrain close below']);
    s.warnings = W;
    for (const [k, t] of W) { this.seen = this.seen || {}; if (!this.seen[k]) { this.seen[k] = 1; this.ev(t); } }
    this.rules(dt);
    if (s.t - this.logT >= 1) { this.logT = s.t; this.log.push([Math.round(s.t), Math.round(s.x), Math.round(s.y), Math.round(s.z), +(s.used * 100).toFixed(2), +sg.toFixed(3), s.phase]); }
  }
  /* the drone rules: 90 m above ground, visual line of sight from the pilot at the hub, 3 miles from Paro airport,
     stay out of cloud; reported (not in the regulation text): don't overfly religious buildings */
  rules(dt) {
    const s = this.s, R = this.rl || (this.rl = { above: 0, maxAgl: 0, bvlos: 0, maxDist: 0, airport: 0, religious: 0, cloud: 0, losT: -9, los: true });
    if (s.landed || s.done) return;
    const agl = s.agl || 0, h = this.hub, d = Math.hypot(s.x - h.x, s.y - h.y);
    if (agl > R.maxAgl) R.maxAgl = agl; if (d > R.maxDist) R.maxDist = d;
    if (agl > RULES.maxAgl) R.above += dt;
    if (s.t - R.losT > 1) { R.losT = s.t; R.los = this.terrain.los(h.x, h.y, h.pad + 1.7, s.x, s.y, s.z, 20); }
    const cl = this.o.cloud, inCloud = cl && s.z > cl.base && s.z < cl.top; if (inCloud) R.cloud += dt;
    if (d > RULES.vlos || !R.los || inCloud) R.bvlos += dt;
    const ap = (this.world.dests && this.world.dests.paro) || RULES.airport; if (Math.hypot(s.x - ap.x, s.y - ap.y) < RULES.airportR) R.airport += dt;
    if (agl < 60 && this.terrain.styleAt(s.x, s.y) > 0) R.religious += dt;
    s.inCloud = !!inCloud;
  }
  finish(kind, text) {
    const s = this.s; if (s.done) return;
    s.done = { kind, text, t: s.t, used: s.used };
    s.vx = s.vy = s.vz = 0; this.ev(text);
  }
  launch() { // catapult (fixed-wing only)
    const s = this.s, p = this.p;
    s.mode = 'fw'; s.landed = false; s.Ve = p.V0 * 1.1; s.psi = s.yaw; s.z += 6;
    this.ev('Catapult launch');
  }

  /* ---- manual control ---- */
  manual(i) {
    const s = this.s, p = this.p;
    if (i.trans) {
      if (p.hover && p.kind !== 'multirotor' && s.mode === 'hover' && s.agl > 15) { s.mode = 'trans'; s.psi = s.yaw; s.Ve = Math.max(s.Ve, 2); this.ev('Transition to wing-borne flight'); }
      else if (p.hover && s.mode === 'fw') { s.mode = 'transback'; this.ev('Transition back to hover'); }
    }
    if (s.mode === 'fw' || s.mode === 'trans' || s.mode === 'transback') {
      return { psi: s.psi + i.roll * 0.9 + i.yaw * 0.3, vz: -i.pitch * 5 + (s.mode === 'fw' ? 0 : i.thr * 2), Ve: p.V0 * (1 + 0.35 * i.thr) };
    }
    if (s.mode === 'ground' && p.kind === 'fixedwing') return { launch: i.thr > 0.5, vz: 0, vx: 0, vy: 0 };
    const fw = i.pitch * p.vmax, rt = i.roll * p.vmax, sy = Math.sin(s.yaw), cy = Math.cos(s.yaw);
    return { vx: fw * sy + rt * cy, vy: fw * cy - rt * sy, vz: i.thr > 0 ? i.thr * p.vup : i.thr * p.vdn, yawRate: i.yaw * 1.1 };
  }

  /* ---- autopilot ---- */
  setPhase(ph) { this.s.phase = ph; this.s.phaseT = 0; }
  resume() { // hand back to the autopilot from manual
    const s = this.s, p = this.p; this.orbit = null;
    if (s.mode === 'ground') { if (s.phase !== 'done') this.setPhase('pre'); return; }
    const a = this.along();
    if (a.a > this.L - 30 && p.kind === 'multirotor') { this.setPhase('arrive'); return; }
    if (p.kind === 'multirotor') { this.setPhase('leg'); return; }
    if (s.mode === 'fw') { this.setPhase('cruise'); return; }
    if (s.mode === 'trans') { this.setPhase('trans'); return; }
    if (s.mode === 'transback') { this.setPhase('transback'); return; }
    this.setPhase('vto');
  }
  plannedIssue() { // refusal reasons the autopilot checks before take-off
    const a = this.ac, r = this.route, top = Math.max(...r.prof.map((q) => q[1]));
    const out = [];
    if (a.rel_alt_m && top - this.hub.pad > a.rel_alt_m) out.push('The route climbs ' + fmtInt(top - this.hub.pad) + ' m above take-off; the ' + a.name + ' stops at ' + fmtInt(a.rel_alt_m) + ' m.');
    if (a.max_takeoff_alt_m && this.hub.pad > a.max_takeoff_alt_m) out.push('The pad is at ' + fmtInt(this.hub.pad) + ' m, above its ' + fmtInt(a.max_takeoff_alt_m) + ' m take-off limit.');
    return out;
  }
  autopilot(dt) {
    const s = this.s, p = this.p;
    if (p.kind === 'multirotor') return this.apMulti(dt);
    return this.apWing(dt);
  }
  holdAt(tx, ty, tz, vmax) {
    const s = this.s, dx = tx - s.x, dy = ty - s.y, d = Math.hypot(dx, dy), v = Math.min(vmax, 0.5 * d), vv = this.p.kind === 'multirotor' ? 3 : 4;
    return { vx: d > 0.01 ? dx / d * v : 0, vy: d > 0.01 ? dy / d * v : 0, vz: clamp(0.8 * (tz - s.z), -vv, vv) };
  }
  apMulti() {
    const s = this.s, m = this.world.model;
    switch (s.phase) {
      case 'pre': if (s.t > 0.5) { this.setPhase('lift'); this.liftT = s.t; } return { vx: 0, vy: 0, vz: 0 };
      case 'lift': {
        const c = this.holdAt(this.A.x, this.A.y, s.startZ + 4, 2); if (s.mode === 'ground') c.vz = 1.5;
        if (s.phaseT > 20 && s.z < s.startZ + 1.5) { this.finish('abort', "Couldn't climb off the pad: not enough lift in this air"); return c; }
        if (s.t - this.liftT >= m.hover_start) { this.setPhase('leg'); this.ev('Heading for ' + this.destName()); }
        c.yawTo = this.trk; return c;
      }
      case 'leg': {
        const { a, e } = this.along(), L = this.L, ah = 60;
        const fl = (q) => Math.max(this.prof(q), this.envMax(q - 10, q + 45) + 6);
        const z0 = fl(clamp(a, 0, L)), z1 = fl(clamp(a + ah, 0, L)), sl = (z1 - z0) / ah;
        let vh = m.v; if (sl > 0) vh = Math.min(vh, m.vup / sl); else if (sl < 0) vh = Math.min(vh, m.vdn / -sl);
        vh = clamp(Math.min(vh, 0.45 * (L - a) + 0.6), 0.6, m.v);
        const deficit = z0 - s.z; if (deficit > 1) vh *= clamp(1 - (deficit - 1) / 6, 0.03, 1);   // below the obstacle line: climb first
        const vz = clamp(vh * sl + 0.8 * (z0 - s.z), -m.vdn, m.vup), vl = clamp(-0.4 * e, -6, 6);
        if (L - a < 1.5 && Math.abs(e) < 3) { this.setPhase('arrive'); this.dwellT = null; }
        return { vx: vh * this.ux + vl * this.uy, vy: vh * this.uy - vl * this.ux, vz, yawTo: this.trk };
      }
      case 'arrive': {
        const tz = this.terrain.at(this.B.x, this.B.y) + 3, c = this.holdAt(this.B.x, this.B.y, tz, 3);
        c.vz = clamp(c.vz, -m.vdn, m.vup); c.yawTo = s.yaw;
        if (Math.abs(s.z - tz) < 0.6 && Math.hypot(this.B.x - s.x, this.B.y - s.y) < 2) this.setPhase('dwell');
        return c;
      }
      case 'dwell': {
        const c = this.holdAt(this.B.x, this.B.y, this.terrain.at(this.B.x, this.B.y) + 3, 2); c.yawTo = s.yaw;
        const hold = this.back ? m.hover_end : m.hover_dest;
        if (s.phaseT >= hold) {
          if (!this.back && this.o.oneWay) this.setPhase('land');
          else if (!this.back) { this.deliver(); this.setLeg(true); this.setPhase('leg'); this.ev('Heading home'); }
          else this.setPhase('land');
        }
        return c;
      }
      case 'land': { const c = this.holdAt(this.B.x, this.B.y, -1e9, 1); c.vz = -1; c.yawTo = s.yaw; this.onLand = () => this.landed(); return c; }
      default: return { vx: 0, vy: 0, vz: 0 };
    }
  }
  destName() { const d = this.world.dests[this.route.dest] || this.world.hubs[this.route.dest]; return d.name; }
  deliver() {
    const s = this.s; if (s.delivered) return; s.delivered = true;
    if (s.payload > 0) this.ev('Delivered ' + (+s.payload.toFixed(2)) + ' kg at ' + this.destName());
    else this.ev('Reached ' + this.destName());
    s.payload = 0;
  }
  landed() {
    const s = this.s;
    if (this.back && Math.hypot(s.x - this.B.x, s.y - this.B.y) < 15) { this.setPhase('done'); this.finish('home', 'Landed back at the ' + this.hub.name); }
    else if (!this.back && Math.hypot(s.x - this.B.x, s.y - this.B.y) < 15 && this.o.oneWay) { this.deliver(); this.setPhase('done'); this.finish('dest', 'Landed at ' + this.destName()); }
  }
  climbGrad() { // steady climb gradient available in wing-borne flight, with a margin
    const p = this.p, sg = this.sig(), W = this.mass() * G;
    return Math.max(0.01, 0.75 * (p.TW * W * Math.pow(sg, 0.8) - W / p.LD) / W);
  }
  zFloor(a) { // altitude the wing-borne autopilot keeps at distance a along the leg
    const gz = this.envMax(a - 20, a + 60);
    const nearEnd = this.L - a < 300;
    const clear = this.p.kind === 'fixedwing' && this.back && nearEnd ? 15 : (this.L - a < 600 && this.p.hover ? 30 : 45);
    let z = Math.max(this.prof(a), gz + clear);
    if (!this.back && this.passOver() && this.L - a < 1500) z = Math.max(z, this.turnZ());
    if (this.back && this.passOver() && a < 400 && this.L - a > 1600) z = Math.max(z, this.turnZ());
    return z;
  }
  passOver() { const p = this.p; return !p.hover || (p.hoverDest === 0 && !this.o.oneWay); }
  turnZ() { // altitude to turn round over the destination: clear of everything within 900 m
    if (this._turnZ) return this._turnZ;
    const r = this.route; let h = -1e9;
    for (let rr = 0; rr <= 450; rr += 75) for (let k = 0; k < 24; k++) { const t = k / 24 * 2 * Math.PI; h = Math.max(h, this.terrain.at(r.x1 + rr * Math.cos(t), r.y1 + rr * Math.sin(t))); }
    return (this._turnZ = h + 60);
  }
  zReq(a) { // lowest altitude now that still lets it climb over everything ahead
    const g = this.climbGrad(); let zr = -1e9;
    for (let d = 0; d <= 4000; d += 50) { const q = Math.min(a + d, this.L); zr = Math.max(zr, this.zFloor(q) - d * g); if (q >= this.L) break; }
    return zr;
  }
  apWing(dt) {
    const s = this.s, p = this.p, m = this.world.model;
    const needHoverAtB = () => p.hover && (this.back || p.hoverDest > 0 || this.o.oneWay);
    switch (s.phase) {
      case 'pre':
        if (s.t > 0.5) {
          if (p.kind === 'fixedwing') { this.setPhase('cruise'); return { launch: true, vz: 0, vx: 0, vy: 0 }; }
          this.setPhase('vto'); this.vtoZ = this.transZ();
        }
        return { vx: 0, vy: 0, vz: 0 };
      case 'vto': {
        const c = this.holdAt(s.x, s.y, this.vtoZ, 2); if (s.mode === 'ground') c.vz = 2;
        c.vz = clamp(c.vz, -p.vdn, s.agl < 10 ? 2 : p.vup); c.yawTo = this.trk;
        if (s.phaseT > 25 && s.z < s.startZ + 5 && !this.back) { this.finish('abort', "Couldn't climb off the pad: not enough lift in this air"); return c; }
        if (s.z >= this.vtoZ - 1 && s.phaseT > 10) { this.setPhase('trans'); s.mode = 'trans'; s.psi = s.yaw; s.Ve = 0; this.ev('Transition to wing-borne flight'); }
        return c;
      }
      case 'trans':
        if (s.mode === 'fw') { this.setPhase('cruise'); return this.apWing(dt); }
        return { psi: this.trk, vz: 0.3 * (this.vtoZ - s.z) };
      case 'cruise': {
        const { a, e } = this.along(), sq = Math.sqrt(this.sig()), TAS = s.Ve / sq;
        if (s.t - this.zreqT > 1) { this.zreqT = s.t; this.zreqV = this.zReq(Math.max(a, 0)); }
        const zr = this.zreqV;
        const endMode = needHoverAtB() ? 'hover' : p.kind === 'fixedwing' && this.back ? 'recover' : 'pass';
        const toB = Math.hypot(this.B.x - s.x, this.B.y - s.y), left = this.L - a;
        if (endMode !== 'pass' && toB < 1600) {
          if (!this.clrT || s.t - this.clrT > 1) { // terrain clearance on the straight line to B
            this.clrT = s.t; let h = -1e9; for (let d = 0; d < toB; d += 60) { const f = d / toB; h = Math.max(h, this.terrain.at(s.x + (this.B.x - s.x) * f, s.y + (this.B.y - s.y) * f)); }
            this.clr = h + 40;
          }
          const az = Math.max(this.approachZ(), this.clr);
          if (!this.spiral && s.z > az + (this.finalApp ? 160 : 70) && toB < 1300) {
            // circle down over a point 700 m short of B on the inbound line, then roll out onto a straight final
            const R = Math.max(180, TAS * TAS / (G * Math.tan(25 * DEG)) + 40);
            let pick = null; // the lowest circle near the inbound line, short of B
            for (const back of [R + 300, R + 650, R + 1000]) for (const side of [0, -1.2, 1.2]) {
              const cx = this.B.x - this.ux * back + this.uy * side * R, cy = this.B.y - this.uy * back - this.ux * side * R;
              let fl = az; for (let k = 0; k < 16; k++) { const t = k / 16 * 2 * Math.PI; fl = Math.max(fl, this.terrain.at(cx + (R + 80) * Math.cos(t), cy + (R + 80) * Math.sin(t)) + 45); }
              if (!pick || fl < pick.fl - 10) pick = { cx, cy, R, fl, dir: this.turnSide() };
            }
            this.spiral = pick; this.ev('Circling down on the wing');
          }
          if (this.spiral) {
            const o = this.spiral, dx = s.x - o.cx, dy = s.y - o.cy, d = Math.hypot(dx, dy) || 1, nx = dx / d, ny = dy / d;
            const k = 0.8 * (d - o.R) / o.R, tx = o.dir * ny - k * nx, ty = -o.dir * nx - k * ny;
            const brg = Math.atan2(this.B.x - s.x, this.B.y - s.y);
            if (s.z <= o.fl + 25 && Math.abs(wrap(s.psi - brg)) < 25 * DEG) { this.spiral = null; this.finalApp = true; }
            else {
              // descend only once on the circle, and never below the ground just ahead
              let ahead = -1e9; for (let d2 = 50; d2 <= 300; d2 += 50) ahead = Math.max(ahead, this.terrain.at(s.x + Math.sin(s.psi) * d2, s.y + Math.cos(s.psi) * d2));
              const tz = Math.max(Math.abs(d - o.R) > 80 ? s.z : o.fl, ahead + 45);
              return { psi: this.airHeading(tx, ty, TAS), vz: clamp(0.3 * (tz - s.z), -5, 6), Ve: p.V0 };
            }
          }
          if (toB < 1200) { // final approach straight at B
            const dx = (this.B.x - s.x) / (toB || 1), dy = (this.B.y - s.y) / (toB || 1);
            const vz = clamp(0.25 * (az - s.z), -5, 9);
            if (endMode === 'hover' && toB < TAS * TAS / 4.4 + 35) { this.setPhase('transback'); s.mode = 'transback'; s.psi = Math.atan2(dx, dy); this.holdZ = s.z; this.ev('Slowing to hover'); }
            if (endMode === 'recover' && (toB < 60 || (this.finalApp && toB > this.lastToB && toB < 150))) { this.setPhase('done'); this.finish('home', 'Caught by the recovery system at the ' + this.hub.name); }
            this.lastToB = toB;
            return { psi: this.airHeading(dx, dy, TAS), vz, Ve: p.V0 };
          }
        }
        if (!this.orbit && s.z < zr - 30 && this.L - a > 600) {
          const R = TAS * TAS / (G * Math.tan(25 * DEG)) + 30, rx = Math.cos(s.psi), ry = -Math.sin(s.psi);
          const hi = (cx, cy) => { let h = -1e9; for (let k = 0; k < 24; k++) { const t = k / 24 * 2 * Math.PI; h = Math.max(h, this.terrain.at(cx + (R + 60) * Math.cos(t), cy + (R + 60) * Math.sin(t))); } return h; };
          // the two circles through the aircraft, plus circles nearby in eight directions; take the lowest
          const cands = [{ cx: s.x + rx * R, cy: s.y + ry * R, R, dir: 1 }, { cx: s.x - rx * R, cy: s.y - ry * R, R, dir: -1 }];
          for (let k = 0; k < 8; k++) { const t = k / 8 * 2 * Math.PI; cands.push({ cx: s.x + 1.3 * R * Math.sin(t), cy: s.y + 1.3 * R * Math.cos(t), R, dir: 1 }); }
          let pick = null, best = 1e9; for (const c of cands) { const h = hi(c.cx, c.cy) + (c === cands[0] || c === cands[1] ? 0 : 15); if (h < best) { best = h; pick = c; } }
          if (best < s.z - 25) { this.orbit = pick; this.ev('Circling to climb before the high ground ahead'); }
        }
        if (this.orbit) {
          const o = this.orbit, dx = s.x - o.cx, dy = s.y - o.cy, d = Math.hypot(dx, dy) || 1, nx = dx / d, ny = dy / d;
          const tx = o.dir * ny - 0.6 * (d - o.R) / o.R * nx, ty = -o.dir * nx - 0.6 * (d - o.R) / o.R * ny;
          if (s.z >= zr + 15 && Math.abs(wrap(s.psi - this.trk)) < 35 * DEG) { this.orbit = null; this.ev('Climb done, back on track'); }
          return { psi: this.airHeading(tx, ty, TAS), vz: 9, Ve: p.V0 };
        }
        // track following (ground track with wind correction)
        const cor = Math.atan(-e / 180), dirx = Math.sin(this.trk + cor), diry = Math.cos(this.trk + cor);
        const zt = Math.max(this.zFloor(clamp(a + 2 * TAS, 0, this.L)), zr);
        const vz = clamp(0.25 * (zt - s.z), -5, 9);
        if (endMode === 'pass' && (left < 15 || a > this.L)) {
          this.deliver(); this.setLeg(true); this.setPhase('turn'); this.ev(p.kind === 'fixedwing' && this.payload0 > 0 ? 'Payload away by parachute; turning home' : 'Turning home');
        }
        return { psi: this.airHeading(dirx, diry, TAS), vz, Ve: p.V0 };
      }
      case 'turn': {
        const sq = Math.sqrt(this.sig()), TAS = s.Ve / sq;
        if (Math.abs(wrap(s.psi - this.trk)) < 20 * DEG) this.setPhase('cruise');
        return { psi: s.psi + (s.turnDir || (s.turnDir = this.turnSide())) * 1.2, vz: clamp(0.25 * (this.turnZ() - s.z), -3, 9), Ve: p.V0 };
      }
      case 'transback':
        if (s.mode === 'hover') { this.setPhase('approach'); return this.apWing(dt); }
        return { psi: Math.atan2(this.B.x - s.x, this.B.y - s.y), vz: 0.3 * (this.holdZ - s.z) };
      case 'approach': {
        const c = this.holdAt(this.B.x, this.B.y, this.holdZ, p.vmax); c.yawTo = s.yaw;
        if (Math.hypot(this.B.x - s.x, this.B.y - s.y) < 2) this.setPhase('descend');
        return c;
      }
      case 'descend': {
        const dest = !this.back && !this.o.oneWay, hh = dest && p.id === 'zp2' ? 60 : 3;
        const tz = this.terrain.at(this.B.x, this.B.y) + hh, c = this.holdAt(this.B.x, this.B.y, tz, 2);
        c.vz = clamp(c.vz, -p.vdn, p.vup); c.yawTo = s.yaw;
        if (Math.abs(s.z - tz) < 0.6) this.setPhase(dest || this.back ? 'dwell' : 'land');
        return c;
      }
      case 'dwell': {
        const dest = !this.back, hh = dest && p.id === 'zp2' ? 60 : 3;
        const c = this.holdAt(this.B.x, this.B.y, this.terrain.at(this.B.x, this.B.y) + hh, 2); c.yawTo = s.yaw;
        const hold = dest ? p.hoverDest : 5;
        if (s.phaseT >= hold) {
          if (dest) { this.deliver(); this.setLeg(true); this.vtoZ = Math.max(s.z, this.transZ()); this.setPhase('vto'); this.ev('Heading home'); }
          else this.setPhase('land');
        }
        return c;
      }
      case 'land': { const c = this.holdAt(this.B.x, this.B.y, -1e9, 1); c.vz = -1; c.yawTo = s.yaw; this.onLand = () => this.landed(); return c; }
      default: return { psi: s.psi, vz: 0, Ve: p.V0 || 0, vx: 0, vy: 0 };
    }
  }
  turnSide() { // turn toward the lower side
    const s = this.s, R = 250, rx = Math.cos(s.psi), ry = -Math.sin(s.psi);
    return this.terrain.at(s.x + rx * R, s.y + ry * R) <= this.terrain.at(s.x - rx * R, s.y - ry * R) ? 1 : -1;
  }
  airHeading(dx, dy, TAS) { // heading to fly so the ground track follows (dx, dy) in the wind
    const wx = this.wm.x, wy = this.wm.y, dw = dx * wx + dy * wy, disc = dw * dw - (wx * wx + wy * wy) + TAS * TAS;
    if (disc <= 0) return Math.atan2(-wx, -wy);
    const gs = dw + Math.sqrt(disc);
    return Math.atan2(gs * dx - wx, gs * dy - wy);
  }
}
function fmtInt(v) { return Math.round(v).toLocaleString('en-US'); }

const SimCore = { Sim, Terrain, params, sigma, isaSigma, densityAlt, tempC, G, DEG, clamp, wrap, RULES };
if (typeof module !== 'undefined' && module.exports) module.exports = SimCore; else root.SimCore = SimCore;
})(typeof self !== 'undefined' ? self : this);
