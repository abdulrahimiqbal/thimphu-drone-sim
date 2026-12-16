"""Merge the simulator's matrix runs (work/fit_part*.json) into public/data/world.json,
and into work/out/fit.json for the dashboard when that folder exists."""
import glob, json, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
O = lambda *p: os.path.join(ROOT, *p)
rows = []
for f in sorted(glob.glob(O('work', 'fit_part*.json'))): rows += json.load(open(f))
w = json.load(open(O('public', 'data', 'world.json')))
order = {a['id']: i for i, a in enumerate(w['aircraft'])}; rorder = {r['id']: i for i, r in enumerate(w['routes'])}
rows.sort(key=lambda r: (order[r['drone']], rorder[r['route_id']], r['season']))
for r in rows:
    if r['flight_min'] is None: r['flight_min'] = 0
want = len(w['aircraft']) * len(w['routes']) * len(w['seasons'])
assert len(rows) == want and len({r['key'] for r in rows}) == want, f"expected {want} rows, got {len(rows)}"
F = ['feasible', 'max_payload_kg', 'limit', 'battery_used_pct', 'battery_used_empty_pct', 'one_way_payload_kg', 'one_way_limit', 'flight_min']
w['results'] = {r['key']: [r[f] for f in F] for r in rows}; w['result_fields'] = F
json.dump(w, open(O('public', 'data', 'world.json'), 'w'), separators=(',', ':'))
if os.path.isdir(O('work', 'out')):
    meta = [{'label': 'How these were made', 'value': 'Each cell is the simulator autopilot flying the route with no wind: empty first, then repeated flights to find the most cargo that still lands home with 25% battery left within rated lift and published limits.'},
            {'label': 'fit_from_sim.js', 'value': open(O('tools', 'fit_from_sim.js')).read()}, {'label': 'core.js', 'value': open(O('public', 'core.js')).read()}]
    json.dump({'rows': rows, 'meta': meta}, open(O('work', 'out', 'fit.json'), 'w'))
print('matrix rows', len(rows))
