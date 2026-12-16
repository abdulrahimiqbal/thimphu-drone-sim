"""Pack terrain, routes, aircraft and model results for the browser flight simulator.

Outputs (sim/):
  terrain.png  heights as 16-bit values split over R (high byte) and G (low byte): h = (R*256+G)/10 + 1000 m
  ground.jpg   ground texture (shaded relief fallback until satellite imagery is added)
  world.json   projection, hubs, destinations, routes with planned profiles, aircraft, model results
"""
import json, math, os
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
O = lambda *p: os.path.join(ROOT, *p)
dem = np.load(O("work", "dem_crop.npy")).astype(np.float64)
R, C = dem.shape
LAT0, LON0 = 27.64, 89.38
OFFICE = (27.4740, 89.6375)
MY = 110574.0
MX = 111320.0 * math.cos(math.radians(OFFICE[0]))
def to_xy(lat, lon): return (lon - OFFICE[1]) * MX, (lat - OFFICE[0]) * MY

# --- heights
enc = np.clip(np.round((dem - 1000.0) * 10.0), 0, 65535).astype(np.uint16)
rgb = np.zeros((R, C, 3), np.uint8)
rgb[..., 0] = enc >> 8; rgb[..., 1] = enc & 255
Image.fromarray(rgb, "RGB").save(O("public", "data", "terrain.png"), compress_level=9)
back = (rgb[..., 0].astype(np.int32) * 256 + rgb[..., 1]) / 10.0 + 1000.0
assert np.abs(back - dem).max() <= 0.051

# --- fallback ground texture: forest-and-rock tint with hillshade, 2x DEM resolution
up = np.array(Image.fromarray(dem.astype(np.float32), "F").resize((C * 2, R * 2), Image.BICUBIC))
dy, dx = 30.715 / 2, MX / 3600 / 2
gy, gx = np.gradient(up, dy, dx)
az, alt = math.radians(315), math.radians(40)
slope = np.arctan(np.hypot(gx, gy)); aspect = np.arctan2(-gx, gy)
shade = np.sin(alt) * np.cos(slope) + np.cos(alt) * np.sin(slope) * np.cos(az - aspect)
shade = np.clip(0.35 + 0.75 * shade, 0.2, 1.15)
stops = [(1800, (150, 140, 110)), (2250, (128, 130, 92)), (2500, (70, 96, 58)), (3300, (52, 82, 48)),
         (3900, (82, 96, 66)), (4300, (128, 122, 104)), (4800, (170, 168, 162)), (5200, (236, 238, 242))]
xs = np.array([s[0] for s in stops], float); cs = np.array([s[1] for s in stops], float)
tint = np.stack([np.interp(up, xs, cs[:, k]) for k in range(3)], -1)
flat = np.exp(-np.degrees(slope) / 7.0)[..., None] * (up < 2700)[..., None]   # valley floors: fields and town
tint = tint * (1 - 0.45 * flat) + np.array([176, 160, 128]) * 0.45 * flat
img = np.clip(tint * shade[..., None], 0, 255).astype(np.uint8)
Image.fromarray(img).save(O("public", "data", "ground.jpg"), quality=84, optimize=False)

# --- world
summary = json.load(open(O("work", "out", "summary.json")))["rows"]
routes = json.load(open(O("work", "out", "routes.json")))["rows"]
profiles = json.load(open(O("work", "out", "profiles.json")))["rows"]
drones = json.load(open(O("work", "out", "drones.json")))["rows"]
fit = json.load(open(O("work", "out", "fit.json")))["rows"]
DESTS = [
    ("hospital", "National Referral Hospital", (27.46472, 89.63722)),
    ("sangaygang", "Sangaygang BBS tower", (27.483283, 89.62368)),
    ("simtokha", "Simtokha", (27.43806, 89.66944)),
    ("phajoding", "Phajoding Monastery", (27.4892026, 89.5723566)),
    ("tango", "Tango Monastery", (27.5930528, 89.6387750)),
    ("dochula", "Dochula Pass", (27.49000, 89.75028)),
    ("paro", "Paro Airport", (27.4032, 89.4246)),
]
def ground(lat, lon):
    r = (LAT0 - lat) * 3600; c = (lon - LON0) * 3600
    r0, c0 = int(r), int(c); fr, fc = r - r0, c - c0
    return float(dem[r0, c0] * (1 - fr) * (1 - fc) + dem[r0, c0 + 1] * (1 - fr) * fc + dem[r0 + 1, c0] * fr * (1 - fc) + dem[r0 + 1, c0 + 1] * fr * fc)

hubs = {}
for s in summary:
    if s["name"] and s.get("lat") and s.get("pad_m") is not None and s.get("ground_m"):
        hid = "dhi" if "DHI" in s["name"] else "fablab"
        x, y = to_xy(s["lat"], s["lon"])
        hubs[hid] = dict(id=hid, name=s["name"], lat=s["lat"], lon=s["lon"], x=round(x, 1), y=round(y, 1),
                         ground=s["ground_m"], pad=s["pad_m"], antenna=s["antenna_m"])
dests = {}
for did, name, (la, lo) in DESTS:
    x, y = to_xy(la, lo)
    dests[did] = dict(id=did, name=name, lat=la, lon=lo, x=round(x, 1), y=round(y, 1), ground=round(ground(la, lo), 1))
rts = []
for r in routes:
    pr = [p for p in profiles if p["id"] == r["id"]]
    dest_id = r["dest"]
    end = dests[dest_id] if dest_id in dests else hubs[dest_id]
    rts.append(dict(id=r["id"], hub=r["hub"], dest=dest_id, label=r["label"], km=r["distance_km"], cruise=r["cruise_alt_m"],
                    x0=hubs[r["hub"]]["x"], y0=hubs[r["hub"]]["y"], x1=end["x"], y1=end["y"],
                    prof=[[p["km"], round(p["path_m"], 1)] for p in pr]))
KEEP = ["id", "name", "maker", "group", "type", "availability", "role", "kind", "empty_kg", "max_payload_kg", "mtow_kg", "battery_wh",
        "hover_min", "hover_kg", "cruise_factor", "p_ref_w", "thrust_k", "max_alt_m", "rel_alt_m", "payload_alt_m", "da_max_m",
        "max_takeoff_alt_m", "hover_max_alt_m", "range_km", "ref_kg", "n_c", "cruise_ms", "f_ref", "hover_dest_s", "wind_ms", "note", "url"]
acs = [{k: d.get(k) for k in KEEP} for d in drones]
for d in acs:   # drones.json rounds floats to 3 places; rebuild the per-metre energy constant at full precision
    if d["kind"] != "multirotor":
        t_ref = 0 if d["kind"] == "fixedwing" else (170 if d["id"] == "zp2" else 80)
        d["f_ref"] = (0.8 if d["id"] == "zp2" else 1.0) / (d["range_km"] * 1000.0 + 6.0 * d["cruise_ms"] * t_ref)
res = {f["key"]: [f["feasible"], f["max_payload_kg"], f["limit"], f["battery_used_pct"], f["battery_used_empty_pct"],
                  f["one_way_payload_kg"]] for f in fit}
world = dict(
    grid=dict(rows=R, cols=C, lat0=LAT0, lon0=LON0, dx=MX / 3600, dy=MY / 3600,
              x0=round((LON0 - OFFICE[1]) * MX, 2), y0=round((LAT0 - OFFICE[0]) * MY, 2), enc="h=(R*256+G)/10+1000"),
    origin=dict(lat=OFFICE[0], lon=OFFICE[1], mx=MX, my=MY),
    seasons=dict(summer=dict(t2320=26.0, cap=1.0, label="Summer afternoon, 26 °C"),
                 winter=dict(t2320=-2.0, cap=0.9, label="Winter morning, −2 °C")),
    hubs=hubs, dests=dests, routes=rts, aircraft=acs, results=res,
    result_fields=["feasible", "max_payload_kg", "limit", "battery_used_pct", "battery_used_empty_pct", "one_way_payload_kg"],
    model=dict(reserve=0.25, hover_start=30, hover_dest=60, hover_end=30, v=15, vup=4, vdn=3, n_exp=1.25, eta_climb=0.6,
               ld_eff=10, hover_ratio=6))
json.dump(world, open(O("public", "data", "world.json"), "w"), separators=(",", ":"))
for f in ["terrain.png", "ground.jpg", "world.json"]:
    print(f, os.path.getsize(O("public", "data", f)) // 1024, "KB")
print(hubs); print(world["grid"])
