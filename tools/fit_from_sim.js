// Route-fit matrix from simulated autopilot flights (no wind).
// For each aircraft, route and season: fly it empty, then search for the most cargo that still gets home
// with 25% battery left, within the aircraft's rated lift and published limits. Same for one way.
// Usage: node fit_from_sim.js <worker index> <worker count> > part.json
const fs = require('fs');
const C = require('../public/core.js');
const world = JSON.parse(fs.readFileSync(__dirname + '/../public/data/world.json'));
const PNG = require('pngjs').PNG;
const png = PNG.sync.read(fs.readFileSync(__dirname + '/../public/data/terrain.png'));
const H = new Float32Array(world.grid.rows * world.grid.cols);
for (let i = 0; i < H.length; i++) H[i] = (png.data[i * 4] * 256 + png.data[i * 4 + 1]) / 10 + 1000;
const T = new C.Terrain(world.grid, H); T.addCity(JSON.parse(fs.readFileSync(__dirname + '/../public/data/city.json')));
const RESERVE = 0.25, DT = 0.05;
const HARD = { ceiling: 'above ceiling', da: 'density altitude over limit', hoveralt: 'too high to hover', height: 'above height limit' };

function fly(ac, rt, season, payload, oneWay) {
  const sim = new C.Sim(world, T, { aircraft: ac.id, route: rt.id, season, payload, oneWay, wind: { speed: 0, from: 0, gust: 0 }, seed: 1 });
  const pre = sim.plannedIssue();
  if (pre.length) return { ok: false, reason: /take-off limit/.test(pre[0]) ? 'hub above take-off limit' : 'above height limit', used: 0 };
  const p = sim.p, dest = world.dests[rt.dest] || world.hubs[rt.dest];
  const landsAtDest = p.hover && (oneWay || (p.hoverDest > 0 && ac.id !== 'zp2'));
  if (ac.max_takeoff_alt_m && landsAtDest && oneWay === false && dest.ground > ac.max_takeoff_alt_m) return { ok: false, reason: 'landing site above take-off limit', used: 0 };
  let over = 0;
  while (!sim.s.done && sim.s.t < 4 * 3600) {
    sim.step(DT);
    const s = sim.s;
    if (!s.landed && (s.mode === 'hover' || s.mode === 'trans' || s.mode === 'transback')) over = Math.max(over, sim.mass() / sim.hoverLift());
  }
  const s = sim.s, seen = sim.seen || {}, d = s.done ? s.done.kind : 'timeout';
  const hard = Object.keys(HARD).find((k) => seen[k]);
  const out = { used: s.used, t: s.t, over, payalt: !!seen.payalt, kind: d };
  if (hard) return { ...out, ok: false, reason: HARD[hard] };
  if (d === 'abort') return { ...out, ok: false, reason: 'air too thin' };
  if (over > 1.0005) return { ...out, ok: false, reason: 'thrust' };
  if (d === 'crash' || d === 'offmap' || d === 'timeout') return { ...out, ok: false, reason: 'crash' };
  if (d === 'empty' || s.used > 1 - RESERVE) return { ...out, ok: false, reason: 'battery' };
  return { ...out, ok: d === 'home' || d === 'dest', reason: null };
}
function best(ac, rt, season, oneWay) {
  const e = fly(ac, rt, season, 0, oneWay);
  if (!e.ok) {
    const reason = e.reason === 'thrust' ? 'air too thin' : e.reason;
    return { feasible: 0, payload: 0, limit: reason, used: null, used0: Math.round(100 * e.used), e };
  }
  let cap = Math.min(ac.max_payload_kg, ac.mtow_kg - ac.empty_kg), lim = 'spec';
  if (e.payalt) { cap = 0; lim = 'altitude'; }
  if (cap <= 0) return { feasible: 1, payload: 0, limit: lim, used: Math.round(100 * e.used), used0: Math.round(100 * e.used), e };
  const top = fly(ac, rt, season, cap, oneWay);
  if (top.ok) return { feasible: 1, payload: cap, limit: lim, used: Math.round(100 * top.used), used0: Math.round(100 * e.used), e };
  let lo = 0, hi = cap, loR = e, hiR = top;
  for (let i = 0; i < 11; i++) {
    const mid = 0.5 * (lo + hi), r = fly(ac, rt, season, mid, oneWay);
    if (r.ok) { lo = mid; loR = r; } else { hi = mid; hiR = r; }
  }
  const limit = hiR.reason === 'thrust' ? 'thrust' : hiR.reason === 'battery' ? 'battery' : hiR.reason === 'crash' ? 'terrain' : hiR.reason;
  return { feasible: 1, payload: lo, limit, used: Math.round(100 * loR.used), used0: Math.round(100 * e.used), e };
}
function station(ac, rt, season, used0) {
  const sim = new C.Sim(world, T, { aircraft: ac.id, route: rt.id, season, payload: 0, wind: { speed: 0, from: 0, gust: 0 } });
  const dest = world.dests[rt.dest] || world.hubs[rt.dest], sg = C.sigma(dest.ground, sim.t2320), p = sim.p, spare = 1 - RESERVE - used0 / 100;
  if (spare <= 0) return 0;
  let rate;
  if (p.kind === 'multirotor') rate = p.Pref * Math.pow(p.empty / p.Wref, 1.25) / Math.sqrt(sg) / 3600 / (p.Wh * sim.cap);
  else rate = p.fref * Math.pow(p.empty / p.ref, p.n) * p.V0 / Math.sqrt(sg) / sim.cap;
  return Math.round(spare / rate / 60 * 10) / 10;
}
const [wi, wn] = [+(process.argv[2] || 0), +(process.argv[3] || 1)];
const rows = [];
world.aircraft.forEach((ac, ai) => {
  if (ai % wn !== wi) return;
  const rnd = ac.max_payload_kg >= 5 ? 1 : 2, R = (v) => Math.round(v * 10 ** rnd) / 10 ** rnd;
  for (const rt of world.routes) for (const season of ['summer', 'winter']) {
    const rr = best(ac, rt, season, false);
    const ow = ac.kind === 'fixedwing' ? { feasible: 0, limit: 'no landing away from a recovery system' } : best(ac, rt, season, true);
    rows.push({
      key: `${ac.id}:${rt.id}:${season}`, drone: ac.id, drone_name: ac.name, maker: ac.maker, route_id: rt.id, hub: rt.hub, dest: rt.dest,
      route_label: rt.label, season, feasible: rr.feasible, max_payload_kg: R(rr.payload), payload_pct_of_spec: Math.round(100 * rr.payload / ac.max_payload_kg),
      limit: rr.limit, battery_used_pct: rr.feasible ? rr.used : null, battery_used_empty_pct: rr.used0,
      one_way_payload_kg: ow.feasible ? R(ow.payload) : null, one_way_limit: ow.limit,
      station_min: rr.feasible ? station(ac, rt, season, rr.used0) : 0, flight_min: Math.round(rr.e ? rr.e.t / 6 : 0) / 10,
    });
    process.stderr.write(`${ac.id} ${rt.id} ${season} ${rr.feasible ? R(rr.payload) + ' kg ' + rr.limit + ' ' + rr.used + '%' : 'x ' + rr.limit + ' ' + rr.used0 + '%'} | ow ${ow.feasible ? R(ow.payload) : 'x ' + ow.limit}\n`);
  }
});
process.stdout.write(JSON.stringify(rows));
