// Headless autopilot runs: does the sim agree with the route-fit model?
const fs = require('fs');
const C = require('../public/core.js');
const world = JSON.parse(fs.readFileSync(__dirname + '/../public/data/world.json'));
const PNG = require('pngjs').PNG;
const png = PNG.sync.read(fs.readFileSync(__dirname + '/../public/data/terrain.png'));
const H = new Float32Array(world.grid.rows * world.grid.cols);
for (let i = 0; i < H.length; i++) H[i] = (png.data[i * 4] * 256 + png.data[i * 4 + 1]) / 10 + 1000;
const T = new C.Terrain(world.grid, H); T.addCity(JSON.parse(fs.readFileSync(__dirname + '/../public/data/city.json')));
const args = process.argv.slice(2);
const cases = [];
const acs = args[0] ? args[0].split(',') : world.aircraft.map((a) => a.id);
const rts = args[1] ? args[1].split(',') : world.routes.map((r) => r.id);
const seasons = args[2] ? args[2].split(',') : ['summer'];
const payMode = args[3] || 'model';
for (const a of acs) for (const r of rts) for (const se of seasons) cases.push([a, r, se]);
const out = [];
for (const [a, r, se] of cases) {
  const res = world.results[`${a}:${r}:${se}`];
  const pay = payMode === 'empty' ? 0 : (res[0] ? res[1] : 0);
  const sim = new C.Sim(world, T, { aircraft: a, route: r, season: se, payload: pay, wind: { speed: 0, from: 0, gust: 0 }, seed: 3 });
  const dt = 0.05; let n = 0;
  while (!sim.s.done && sim.s.t < 4 * 3600) { sim.step(dt); n++; }
  const s = sim.s;
  const model = pay === 0 ? res[4] : res[3];
  out.push({ a, r, se, pay, feasible: res[0], model_used: model, sim_used: +(s.used * 100).toFixed(1), outcome: s.done ? s.done.kind : 'timeout',
    text: s.done ? s.done.text : s.phase, min: +(s.t / 60).toFixed(1), maxZ: Math.round(s.maxZ), events: s.events.map((e) => e.text).slice(-6).join(' | ') });
}
for (const o of out) console.log(`${o.a.padEnd(8)} ${o.r.padEnd(17)} ${o.se.padEnd(6)} pay ${String(o.pay).padEnd(5)} fit ${o.feasible} model ${String(o.model_used).padEnd(4)} sim ${String(o.sim_used).padEnd(6)} ${o.outcome.padEnd(6)} ${o.min}min maxZ ${o.maxZ} :: ${o.outcome === 'home' ? '' : o.events}`);
fs.writeFileSync('/tmp/simtest.json', JSON.stringify(out));
