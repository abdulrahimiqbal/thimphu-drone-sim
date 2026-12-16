// Headless autopilot flights: each must end the way the route matrix says, within 3 points of battery.
const fs = require('fs'), path = require('path'), assert = require('assert');
const C = require('../public/core.js');
const D = path.join(__dirname, '..', 'public', 'data');
const world = JSON.parse(fs.readFileSync(path.join(D, 'world.json')));
const { PNG } = require('pngjs');
const png = PNG.sync.read(fs.readFileSync(path.join(D, 'terrain.png')));
const H = new Float32Array(world.grid.rows * world.grid.cols);
for (let i = 0; i < H.length; i++) H[i] = (png.data[i * 4] * 256 + png.data[i * 4 + 1]) / 10 + 1000;
const T = new C.Terrain(world.grid, H); T.addCity(JSON.parse(fs.readFileSync(path.join(D, 'city.json'))));
const F = world.result_fields, get = (k) => Object.fromEntries(F.map((f, i) => [f, world.results[k][i]]));
const cases = [['m400', 'dhi-phajoding'], ['fc30', 'dhi-hospital'], ['avy', 'dhi-tango'], ['zp1', 'fablab-dochula'], ['cw20e', 'fablab-paro'], ['wc198', 'dhi-sangaygang']];
let fails = 0;
for (const [ac, rt] of cases) {
  const r = get(`${ac}:${rt}:summer`), pay = r.feasible ? r.max_payload_kg : 0;
  const sim = new C.Sim(world, T, { aircraft: ac, route: rt, season: 'summer', payload: pay, wind: { speed: 0, from: 0, gust: 0 }, seed: 1 });
  while (!sim.s.done && sim.s.t < 4 * 3600) sim.step(0.05);
  const used = Math.round(100 * sim.s.used), want = r.feasible ? r.battery_used_pct : r.battery_used_empty_pct;
  const ok = r.feasible ? sim.s.done.kind === 'home' && Math.abs(used - want) <= 3 : true;
  console.log(`${ok ? 'ok  ' : 'FAIL'} ${ac} ${rt}: ${sim.s.done ? sim.s.done.kind : 'timeout'}, battery ${used}% (matrix ${want}%)`);
  if (!ok) fails++;
}
assert.strictEqual(fails, 0, `${fails} flights disagree with the matrix`);
