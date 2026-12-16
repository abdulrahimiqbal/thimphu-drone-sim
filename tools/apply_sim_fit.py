"""Merge the simulator's matrix runs into out/fit.json (dashboard) and sim/world.json (simulator)."""
import json, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
O = lambda *p: os.path.join(ROOT, *p)
rows = json.load(open(O('work', 'fit_part0.json'))) + json.load(open(O('work', 'fit_part1.json')))
D = json.load(open(O('work', 'out', 'drones.json')))['rows']; order = {d['id']: i for i, d in enumerate(D)}
R = json.load(open(O('work', 'out', 'routes.json')))['rows']; rorder = {r['id']: i for i, r in enumerate(R)}
rows.sort(key=lambda r: (order[r['drone']], rorder[r['route_id']], r['season']))
for r in rows:
    if r['flight_min'] is None: r['flight_min'] = 0
assert len(rows) == 510 and len({r['key'] for r in rows}) == 510
meta = [{'label': 'How these were made', 'value': 'Each cell is the simulator autopilot flying the route with no wind: empty first, then repeated flights to find the most cargo that still lands home with 25% battery left within rated lift and published limits.'},
        {'label': 'fit_from_sim.js', 'value': open(O('tools', 'fit_from_sim.js')).read()},
        {'label': 'core.js', 'value': open(O('public', 'core.js')).read()}]
json.dump({'rows': rows, 'meta': meta}, open(O('work', 'out', 'fit.json'), 'w'))
w = json.load(open(O('public', 'data', 'world.json')))
F = ['feasible', 'max_payload_kg', 'limit', 'battery_used_pct', 'battery_used_empty_pct', 'one_way_payload_kg', 'one_way_limit', 'flight_min']
w['results'] = {r['key']: [r[f] for f in F] for r in rows}; w['result_fields'] = F
json.dump(w, open(O('public', 'data', 'world.json'), 'w'), separators=(',', ':'))
print('fit rows', len(rows), 'world results', len(w['results']))
