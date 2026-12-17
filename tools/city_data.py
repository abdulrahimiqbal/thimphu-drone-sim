"""City layer for the simulator: buildings, roads and water from Overture Maps (OpenStreetMap-based),
plus a terrain model with the buildings taken out of the town so the 3D buildings stand on real ground.

Inputs:  dem_crop.npy (Copernicus GLO-30 surface model), dl_osm/{buildings,roads,water}.parquet, dl_s2/raw.png
Outputs: sim/terrain.png (re-encoded heights, town flattened), sim/city.json
Heights: building heights are mostly unknown in the data; storeys are estimated from footprint area
(+1 storey within 1.6 km of the Thimphu clock tower), 3.2 m a storey plus 1.5 m of roof. Where the data
gives storeys, those are used.
"""
import json, math, os
import numpy as np, duckdb, shapely
from shapely.geometry import Polygon, MultiPolygon, LineString
from scipy import ndimage
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
O = lambda *p: os.path.join(ROOT, *p)
dem = np.load(O("work", "dem_crop.npy")).astype(np.float64)
R, C = dem.shape
LAT0, LON0 = 27.64, 89.38
OFFICE = (27.4740, 89.6375)
MY = 110574.0; MX = 111320.0 * math.cos(math.radians(OFFICE[0]))
DX, DY = MX / 3600, MY / 3600
GX0, GY0 = (LON0 - OFFICE[1]) * MX, (LAT0 - OFFICE[0]) * MY
xy = lambda lon, lat: ((lon - OFFICE[1]) * MX, (lat - OFFICE[0]) * MY)
CLOCK = xy(89.6390, 27.4725)
con = duckdb.connect(); con.execute("LOAD spatial")
q = lambda f, cols: con.execute(f"SELECT {cols} FROM '{O('work', 'dl_osm', f)}'").fetchall()

# ---- buildings
blds = []
RELIG = ("dzong", "lhakhang", "goenpa", "gonpa", "gompa", "monastery", "temple", "zangdopelri", "nunnery")
TASHICHHO = xy(89.63500, 27.48972)
for wkb, height, floors, cls, name in q("buildings.parquet", "wkb, height, num_floors, class, name"):
    g = shapely.from_wkb(bytes(wkb))
    polys = list(g.geoms) if isinstance(g, MultiPolygon) else [g]
    for p in polys:
        ring = [xy(x, y) for x, y in p.exterior.coords[:-1]]
        if len(ring) < 3: continue
        pp = Polygon(ring)
        if not pp.is_valid or pp.area < 6: continue
        pp = pp.simplify(0.4)
        if pp.geom_type != "Polygon" or len(pp.exterior.coords) < 4: continue
        nm = (name or "").lower(); cx0, cy0 = pp.centroid.coords[0]
        style = 2 if ("chorten" in nm or "choeten" in nm) and pp.area < 900 else 1 if (cls in ("temple", "monastery") or any(k in nm for k in RELIG) or math.hypot(cx0 - TASHICHHO[0], cy0 - TASHICHHO[1]) < 170) else 0
        blds.append(dict(poly=pp, floors=floors, height=height, cls=cls, style=style))
print("buildings", len(blds))

# ---- flatten the town: the surface model carries the buildings, smeared over 30 m cells
cov = np.zeros((R, C))
for b in blds:
    cx, cy = b["poly"].centroid.coords[0]
    c = (cx - GX0) / DX; r = (GY0 - cy) / DY
    if 0 <= r < R and 0 <= c < C: cov[int(r), int(c)] += b["poly"].area
cov = np.clip(cov / (DX * DY), 0, 1)
w = ndimage.gaussian_filter((ndimage.maximum_filter(cov, 3) > 0.08).astype(float), 1.5)
w = np.clip(w * 1.5, 0, 1)
ground = ndimage.gaussian_filter(ndimage.grey_opening(dem, size=(5, 5)), 1.0)
# at most a storey or three: a 30 m surface model only carries part of a building's height, and deeper cuts
# would shave real ridges that happen to have houses on them
drop = np.minimum(np.clip(dem - ground, 0, None), 4.0 + 10.0 * ndimage.gaussian_filter(cov, 1.0))
dtm = dem - drop * w
print("flattened cells", int((w > 0.05).sum()), "max drop m", round(float((dem - dtm).max()), 1), "mean drop in town", round(float((dem - dtm)[w > 0.5].mean()), 1))
np.save(O("work", "dtm_crop.npy"), dtm.astype(np.float32))
enc = np.clip(np.round((dtm - 1000.0) * 10.0), 0, 65535).astype(np.uint16)
rgb = np.zeros((R, C, 3), np.uint8); rgb[..., 0] = enc >> 8; rgb[..., 1] = enc & 255
Image.fromarray(rgb, "RGB").save(O("public", "data", "terrain.png"), compress_level=9)

def tri_h(x, y):  # height on the rendered mesh (same triangle split as the page)
    c = (x - GX0) / DX; r = (GY0 - y) / DY
    c = min(max(c, 0), C - 1.001); r = min(max(r, 0), R - 1.001)
    c0, r0 = int(c), int(r); fc, fr = c - c0, r - r0
    a, b, cc, d = dtm[r0, c0], dtm[r0, c0 + 1], dtm[r0 + 1, c0], dtm[r0 + 1, c0 + 1]
    if fc + fr <= 1: return a + (b - a) * fc + (cc - a) * fr          # triangle a, c, b
    return d + (cc - d) * (1 - fc) + (b - d) * (1 - fr)              # triangle b, c, d

# roof colours from the satellite picture
sat = np.asarray(Image.open(O("work", "dl_s2", "raw.png"))).astype(np.float32) / 255.0
sat = np.power(np.clip(sat * 1.12, 0, 1), 0.72)
SH, SW = sat.shape[:2]
def sat_rgb(x, y):
    lon = OFFICE[1] + x / MX; lat = OFFICE[0] + y / MY
    px = (lon - 89.38) / 0.42 * SW; py = (27.64 - lat) / 0.28 * SH
    i, j = int(min(max(py, 1), SH - 2)), int(min(max(px, 1), SW - 2))
    return sat[i - 1:i + 2, j - 1:j + 2].reshape(-1, 3).mean(0)

hubs = [xy(89.6375, 27.4740), xy(89.650859, 27.427588)]
out_b = dict(start=[], coords=[], base=[], height=[], color=[], style=[])
for b in blds:
    p = b["poly"]; cx, cy = p.centroid.coords[0]
    if min(math.hypot(cx - hx, cy - hy) for hx, hy in hubs) < 25: continue   # the pads stand there
    area = p.area
    fl = b["floors"] if b["floors"] else (1 if area < 40 else 2 if area < 120 else 3 if area < 300 else 4 if area < 700 else 5)
    if not b["floors"] and math.hypot(cx - CLOCK[0], cy - CLOCK[1]) < 1600 and area >= 60: fl += 1
    h = b["height"] if b["height"] and b["height"] > 4.5 else fl * 3.2 + 1.5
    if b["style"] == 2: h = min(14.0, 4.0 + math.sqrt(area) * 0.9)
    elif b["style"] == 1: h += 3.2
    ring = list(p.exterior.coords[:-1])
    if Polygon(ring).exterior.is_ccw is False: ring = ring[::-1]
    base = min(tri_h(x, y) for x, y in ring + [(cx, cy)]) - 0.5
    rgb = sat_rgb(cx, cy)
    rgb = np.clip(rgb * 1.15 + 0.04, 0, 1)
    out_b["start"].append(len(out_b["coords"]) // 2)
    for x, y in ring: out_b["coords"] += [round(x * 10), round(y * 10)]
    out_b["base"].append(round(base * 10)); out_b["height"].append(round(h * 10))
    out_b["color"].append(int(rgb[0] * 255) << 16 | int(rgb[1] * 255) << 8 | int(rgb[2] * 255))
    out_b["style"].append(b["style"])
print("buildings kept", len(out_b["base"]), "vertices", len(out_b["coords"]) // 2)

# ---- roads and water lines
WIDTH = dict(trunk=9, primary=8, secondary=7, tertiary=6, residential=5, unclassified=5, living_street=4, service=3.5, track=3, path=1.6, footway=1.6, steps=1.6)
def lines(rows, width_of):
    out = dict(start=[], coords=[], width=[], kind=[])
    for wkb, sub, cls in rows:
        g = shapely.from_wkb(bytes(wkb)); wdt, kind = width_of(sub, cls)
        if not wdt: continue
        parts = list(g.geoms) if hasattr(g, "geoms") else [g]
        for ln in parts:
            if ln.geom_type != "LineString": continue
            pts = [xy(x, y) for x, y in ln.coords]
            if len(pts) < 2: continue
            out["start"].append(len(out["coords"]) // 2)
            for x, y in pts: out["coords"] += [round(x * 10), round(y * 10)]
            out["width"].append(wdt); out["kind"].append(kind)
    return out
roads = lines(q("roads.parquet", "wkb, subtype, class"), lambda sub, cls: (WIDTH.get(cls, 0), 0 if cls in WIDTH and WIDTH[cls] >= 3 else 1) if sub == "road" else (0, 0))
water_rows = q("water.parquet", "wkb, subtype, class")
rivers = lines([r for r in water_rows], lambda sub, cls: ({"river": 18, "stream": 3, "canal": 4}.get(sub, 0), 2))
lakes = dict(start=[], coords=[], z=[])
for wkb, sub, cls in water_rows:
    g = shapely.from_wkb(bytes(wkb))
    for p in (list(g.geoms) if hasattr(g, "geoms") else [g]):
        if p.geom_type != "Polygon": continue
        ring = [xy(x, y) for x, y in p.exterior.coords[:-1]]
        if len(ring) < 3 or Polygon(ring).area < 200: continue
        if not Polygon(ring).exterior.is_ccw: ring = ring[::-1]
        lakes["start"].append(len(lakes["coords"]) // 2)
        for x, y in ring: lakes["coords"] += [round(x * 10), round(y * 10)]
        lakes["z"].append(round((min(tri_h(x, y) for x, y in ring) + 0.6) * 10))
print("roads", len(roads["width"]), "river lines", len(rivers["width"]), "lakes", len(lakes["z"]))

# ---- power lines: Overture maps few lines but many towers, so towers are chained into spans
# (minimum spanning tree, spans up to 650 m for transmission towers and 90 m for poles); mapped lines are used as drawn.
# Spans whose sagging wire would pass within 4 m of the ground are dropped as wrong guesses.
infra = q("infra.parquet", "wkb, subtype, class")
pts = {"power_tower": [], "power_pole": []}; lines_ll = []
for wkb, sub, cls in infra:
    if sub != "power": continue
    g = shapely.from_wkb(bytes(wkb))
    if cls in pts and g.geom_type == "Point": pts[cls].append(xy(g.x, g.y))
    if cls in ("power_line", "minor_line") and g.geom_type == "LineString": lines_ll.append([xy(x, y) for x, y in g.coords])
TOWER_H = {"power_tower": 28.0, "power_pole": 9.0}
spans, towers = [], []
def mst(P, maxd):
    n = len(P); parent = list(range(n))
    def find(a):
        while parent[a] != a: parent[a] = parent[parent[a]]; a = parent[a]
        return a
    edges = sorted((math.hypot(P[i][0] - P[j][0], P[i][1] - P[j][1]), i, j) for i in range(n) for j in range(i + 1, n) if abs(P[i][0] - P[j][0]) < maxd and abs(P[i][1] - P[j][1]) < maxd)
    out = []
    for d, i, j in edges:
        if d > maxd: break
        a, b = find(i), find(j)
        if a != b: parent[a] = b; out.append((i, j))
    return out
on_line = set()
for ln in lines_ll:
    for i in range(len(ln) - 1): spans.append((ln[i], ln[i + 1], 24.0))
    for k, (cls, P) in enumerate(pts.items()):
        for t, p in enumerate(P):
            if any(math.hypot(p[0] - x, p[1] - y) < 40 for x, y in ln): on_line.add((cls, t))
for cls, maxd in (("power_tower", 650.0), ("power_pole", 90.0)):
    P = pts[cls]
    for t, p in enumerate(P): towers.append((p, TOWER_H[cls], 0 if cls == "power_tower" else 1))
    for i, j in mst(P, maxd): spans.append((P[i], P[j], TOWER_H[cls]))
# mapped line vertices with no mapped tower nearby get one, so no wire ends in mid-air
for ln in lines_ll:
    for v in ln:
        if not any(math.hypot(v[0] - p[0], v[1] - p[1]) < 40 for p, _, _ in towers): towers.append((v, 24.0, 0))
def clearance(a, b, za, zb):  # lowest gap between the sagging wire (2% of the span) and the ground, away from the towers
    L = math.hypot(b[0] - a[0], b[1] - a[1]); n = max(4, int(L / 15)); low = 1e9
    for i in range(1, n):
        t = i / n; z = za + (zb - za) * t - 4 * 0.02 * L * t * (1 - t)
        low = min(low, z - tri_h(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return low
power = dict(spans=[], towers=[]); dropped = 0
for (a, b, h) in spans:
    za, zb = tri_h(*a) + h, tri_h(*b) + h
    if clearance(a, b, za, zb) < 4: dropped += 1; continue   # a guessed span through a hill: drop it
    power["spans"] += [round(a[0] * 10), round(a[1] * 10), round(za * 10), round(b[0] * 10), round(b[1] * 10), round(zb * 10)]
print("power spans dropped for running into the ground", dropped)
for (p, h, kind) in towers:
    power["towers"] += [round(p[0] * 10), round(p[1] * 10), round(tri_h(*p) * 10), round(h * 10), kind]
print("power spans", len(power["spans"]) // 6, "towers", len(power["towers"]) // 5)
city = dict(units="decimetres east/north of the DHI office; base and lake z are metres above sea level x10",
            source="Overture Maps Foundation 2026-11-18 (OpenStreetMap contributors, ODbL; Microsoft and Google building footprints)",
            buildings=out_b, roads=roads, rivers=rivers, lakes=lakes, power=power)
json.dump(city, open(O("public", "data", "city.json"), "w"), separators=(",", ":"))
print("city.json", os.path.getsize(O("public", "data", "city.json")) // 1024, "KB")
