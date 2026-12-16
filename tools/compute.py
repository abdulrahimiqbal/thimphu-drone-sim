"""Thimphu drone routes from two DHI hubs (DHI office, JNW Super FabLab): terrain profiles,
cruise altitudes, radio line-of-sight, air density and detailed-capture area.

Input: Copernicus GLO-30 DSM tile N27 E089 (1 arc-second, pixel-is-point), cropped to
27.36-27.64 N, 89.38-89.80 E. DHI office position is approximate (central Norzin Lam);
FabLab position is its plus code CMH2+28Q (Thimphu TechPark, Babesa).
"""
import json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "work", "out")
os.makedirs(OUT, exist_ok=True)
SRC = open(os.path.abspath(__file__)).read()

dem = np.load(os.path.join(os.path.dirname(HERE), "work", "dem_crop.npy"))
R, C = dem.shape
LAT0, LON0 = 27.64, 89.38            # row 0 / col 0 (pixel centres)
LAT1, LON1 = LAT0 - (R - 1) / 3600, LON0 + (C - 1) / 3600

def rc(lat, lon):
    return (LAT0 - lat) * 3600.0, (lon - LON0) * 3600.0

def samp(lat, lon):
    r, c = rc(np.asarray(lat, float), np.asarray(lon, float))
    r = np.clip(r, 0, R - 1.001); c = np.clip(c, 0, C - 1.001)
    r0 = r.astype(int); c0 = c.astype(int); fr = r - r0; fc = c - c0
    a = dem[r0, c0]; b = dem[r0, c0 + 1]; d = dem[r0 + 1, c0]; e = dem[r0 + 1, c0 + 1]
    return (a * (1 - fc) + b * fc) * (1 - fr) + (d * (1 - fc) + e * fc) * fr

# hubs: id, name, (lat, lon), pad height above ground, antenna height above ground, position note
HUBS = [
    ("dhi", "DHI office", (27.4740, 89.6375), 20.0, 25.0, "Approximate: central Norzin Lam, +-300 m (Bank of Bhutan building, 5th floor)"),
    ("fablab", "Super FabLab", (27.427588, 89.650859), 8.0, 13.0, "Plus code CMH2+28Q, Thimphu TechPark, Babesa"),
]
OFFICE = HUBS[0][2]           # local projection origin
MY = 110574.0
MX = 111320.0 * math.cos(math.radians(OFFICE[0]))
def to_ll(x, y):  # metres east/north of origin -> lat, lon
    return OFFICE[0] + y / MY, OFFICE[1] + x / MX
def to_xy(lat, lon):
    return (lon - OFFICE[1]) * MX, (lat - OFFICE[0]) * MY

def ground_at(lat, lon):
    """10th percentile of DSM within 60 m (DSM includes roofs)."""
    cx, cy = to_xy(lat, lon)
    gx, gy = np.meshgrid(np.arange(-60, 61, 10), np.arange(-60, 61, 10))
    m = gx**2 + gy**2 <= 3600
    la, lo = to_ll(cx + gx[m], cy + gy[m])
    return float(np.percentile(samp(la, lo), 10))
HUB = {}
for hid, hname, ll, pad, ant, note in HUBS:
    g0 = ground_at(*ll)
    HUB[hid] = dict(name=hname, ll=ll, xy=to_xy(*ll), ground=g0, roof=g0 + pad, ant=g0 + ant, note=note)

DESTS = [
    ("hospital", "National Referral Hospital", (27.46472, 89.63722), "Medical: samples, blood, drugs"),
    ("sangaygang", "Sangaygang BBS tower", (27.483283, 89.62368), "Mast inspection"),
    ("simtokha", "Simtokha", (27.43806, 89.66944), "Down-valley hop"),
    ("phajoding", "Phajoding Monastery", (27.4892026, 89.5723566), "Mountain resupply"),
    ("tango", "Tango Monastery", (27.5930528, 89.6387750), "Up-valley, medium range"),
    ("dochula", "Dochula Pass", (27.49000, 89.75028), "Ridge crossing toward Punakha"),
    ("paro", "Paro Airport", (27.4032, 89.4246), "Long range over the ridge"),
]
TASHICHHO = (27.48972, 89.63500)

STEP = 15.0          # m along track
HALF_W = 100.0       # corridor half-width for obstacle envelope
CLEAR = 60.0         # clearance above corridor envelope
V, VUP, VDN = 15.0, 4.0, 3.0   # m/s horizontal, climb, descent
DETAIL_AGL = 150.0   # below this height above ground, capture in detail
KR = 4.0 / 3.0 * 6371000.0

g, Rg, L_, T0, P0 = 9.80665, 287.053, 0.0065, 288.15, 101325.0
def rho(h, t_c):
    p = P0 * (1 - L_ * h / T0) ** (g / (Rg * L_))
    return p / (Rg * (t_c + 273.15))
def rho_ratio(h, t_at_2320):
    return rho(h, t_at_2320 - 6.5 * (h - 2320) / 1000) / 1.225

def los_clear(hub, px, py, pz):
    """Ray from a hub's antenna to point; True if no DSM sample (+ bulge) rises above it.
    The first 150 m are skipped (mast clears neighbouring roofs)."""
    hx, hy = HUB[hub]["xy"]; az = HUB[hub]["ant"]
    dx, dy = px - hx, py - hy
    Dm = math.hypot(dx, dy)
    if Dm < 150: return True
    n = int(Dm / 20) + 1
    t = np.arange(1, n) / n
    d = t * Dm
    keep = d >= 150
    t, d = t[keep], d[keep]
    la, lo = to_ll(hx + t * dx, hy + t * dy)
    ray = az + t * (pz - az)
    return bool(np.all(samp(la, lo) + d * (Dm - d) / (2 * KR) <= ray))

routes, profiles = [], []
mask_pts = []   # (x, y, radius) discs for detailed-capture union
LEGS = [(h, d) for h in ("dhi", "fablab") for d in DESTS]
LEGS.append(("dhi", ("fablab", "Super FabLab", HUB["fablab"]["ll"], "Hub-to-hub transfer")))
for hub, (did, name, (dl, dn), purpose) in LEGS:
    H0 = HUB[hub]; ROOF = H0["roof"]
    rid = f"{hub}-{did}"
    hx, hy = H0["xy"]
    ex, ey = to_xy(dl, dn)
    Lm = math.hypot(ex - hx, ey - hy)
    n = int(Lm / STEP) + 1
    s = np.linspace(0, Lm, n)
    ux, uy = (ex - hx) / Lm, (ey - hy) / Lm
    xs, ys = hx + s * ux, hy + s * uy
    la, lo = to_ll(xs, ys)
    terr = samp(la, lo)
    env = terr.copy()
    for off in np.arange(-HALF_W, HALF_W + 1, 25.0):
        la2, lo2 = to_ll(xs - uy * off, ys + ux * off)
        env = np.maximum(env, samp(la2, lo2))
    dest_ground = float(terr[-1])
    ramp = np.clip(np.minimum(s, Lm - s) / 250.0, 0, 1)
    req = env + CLEAR * ramp
    req[0] = max(req[0], ROOF)
    cruise = float(req.max())
    line = np.minimum.reduce([np.full(n, cruise), ROOF + (VUP / V) * s, dest_ground + (VDN / V) * (Lm - s)])
    path = np.maximum(line, req)
    path[0] = ROOF; path[-1] = dest_ground
    agl = path - terr
    # time: horizontal at V unless vertical rate limits
    dz = np.diff(path); ds = np.diff(s)
    tseg = np.maximum.reduce([ds / V, np.where(dz > 0, dz / VUP, 0), np.where(dz < 0, -dz / VDN, 0)])
    t_min = float(tseg.sum() / 60)
    climb = float(dz[dz > 0].sum())
    # radio line of sight every ~60 m
    idx = np.unique(np.r_[np.arange(0, n, 4), n - 1])
    los = np.array([los_clear(hub, xs[i], ys[i], path[i]) for i in idx])
    other = "fablab" if hub == "dhi" else "dhi"
    los_o = np.array([los_clear(other, xs[i], ys[i], path[i]) for i in idx])
    los_full = np.interp(s, s[idx], los.astype(float)) > 0.5
    los_any = np.interp(s, s[idx], (los | los_o).astype(float)) > 0.5
    first_loss = float(s[idx][~los][0] / 1000) if (~los).any() else None
    # detailed capture where low over ground
    low = agl < DETAIL_AGL
    for i in np.where(low)[0][::4]:
        mask_pts.append((xs[i], ys[i], 150.0))
    mask_pts.append((ex, ey, 300.0))   # landing site disc
    # nearest approach to Tashichho Dzong
    tx, ty = to_xy(*TASHICHHO)
    tproj = np.clip(((tx - hx) * ux + (ty - hy) * uy), 0, Lm)
    d_tash = math.hypot(tx - (hx + tproj * ux), ty - (hy + tproj * uy))
    brg = (math.degrees(math.atan2(ex - hx, ey - hy)) + 360) % 360
    hi = float(path.max())
    routes.append({
        "id": rid, "hub": hub, "from": H0["name"], "dest": did, "route": name, "label": f"{H0['name']} to {name}", "purpose": purpose,
        "distance_km": round(Lm / 1000, 2), "bearing_deg": round(brg),
        "dest_elev_m": round(dest_ground), "hub_ground_m": round(H0["ground"]),
        "max_terrain_m": round(float(env.max())), "cruise_alt_m": round(cruise),
        "highest_point_m": round(hi), "total_climb_m": round(climb),
        "flight_time_min": round(t_min, 1),
        "air_density_summer_pct": round(100 * rho_ratio(hi, 26.0)),
        "air_density_winter_pct": round(100 * rho_ratio(hi, -2.0)),
        "los_pct": round(100 * float(los_full.mean())),
        "los_either_pct": round(100 * float(los_any.mean())),
        "first_los_loss_km": None if first_loss is None else round(first_loss, 2),
        "over_120m_agl_pct": round(100 * float((agl > 120).mean())),
        "detail_km": round(float(low.mean()) * Lm / 1000, 2),
        "tashichho_m": round(d_tash),
        "dest_fx": round((dn - LON0) / (LON1 - LON0), 5), "dest_fy": round((LAT0 - dl) / (LAT0 - LAT1), 5),
        "hub_fx": round((H0["ll"][1] - LON0) / (LON1 - LON0), 5), "hub_fy": round((LAT0 - H0["ll"][0]) / (LAT0 - LAT1), 5),
    })
    keep = np.unique(np.r_[np.linspace(0, n - 1, 160).astype(int)])
    for i in keep:
        profiles.append({"id": rid, "km": round(float(s[i]) / 1000, 3),
                         "terrain_m": round(float(terr[i]), 1), "corridor_max_m": round(float(env[i]), 1),
                         "path_m": round(float(path[i]), 1), "agl_m": round(float(agl[i]), 1),
                         "radio_los": int(los_full[i])})

# union area of detailed capture: take-off disc 500 m at each hub + low segments (300 m wide) + landing discs
for h in HUB.values():
    mask_pts.append((h["xy"][0], h["xy"][1], 500.0))
xs_all = [p[0] for p in mask_pts]; ys_all = [p[1] for p in mask_pts]
x0, x1 = min(xs_all) - 600, max(xs_all) + 600; y0, y1 = min(ys_all) - 600, max(ys_all) + 600
res = 10.0
gxv = np.arange(x0, x1, res); gyv = np.arange(y0, y1, res)
grid = np.zeros((len(gyv), len(gxv)), bool)
for (px, py, rad) in mask_pts:
    i0 = max(0, int((py - rad - y0) / res)); i1 = min(len(gyv), int((py + rad - y0) / res) + 2)
    j0 = max(0, int((px - rad - x0) / res)); j1 = min(len(gxv), int((px + rad - x0) / res) + 2)
    yy, xx = np.meshgrid(gyv[i0:i1], gxv[j0:j1], indexing="ij")
    grid[i0:i1, j0:j1] |= (xx - px) ** 2 + (yy - py) ** 2 <= rad * rad
detail_km2 = float(grid.sum() * res * res / 1e6)

# viewshed at 100 m above ground, every 3rd cell, from each hub's antenna
dem.astype(np.float32).tofile("/tmp/dem.f32")
vs_bin = os.path.join(HERE, "viewshed")
VS, near = {}, {}
for hid, h in HUB.items():
    ar, ac = rc(*h["ll"])
    outp = subprocess.run([vs_bin, "/tmp/dem.f32", str(R), str(C), str(LAT0), str(LON0), f"{ar:.3f}", f"{ac:.3f}",
                           f"{h['ant']:.2f}", "100", "3", "150", f"/tmp/vs_{hid}.u8"], capture_output=True, text=True, check=True).stdout.split()
    TR, TC = int(outp[0]), int(outp[1])
    VS[hid] = np.fromfile(f"/tmp/vs_{hid}.u8", np.uint8).reshape(TR, TC).astype(bool)
    rr, cc = np.meshgrid(np.arange(TR) * 3, np.arange(TC) * 3, indexing="ij")
    near[hid] = np.hypot((rr - ar) * MY / 3600, (cc - ac) * MX / 3600) <= 10000
np.save(os.path.join(os.path.dirname(HERE), "work", "viewshed_dhi.npy"), VS["dhi"])
np.save(os.path.join(os.path.dirname(HERE), "work", "viewshed_fablab.npy"), VS["fablab"])
both_vs = VS["dhi"] | VS["fablab"]
both_near = near["dhi"] | near["fablab"]

summary = []
for hid, h in HUB.items():
    summary.append({
        "hub": hid, "name": h["name"], "lat": round(h["ll"][0], 6), "lon": round(h["ll"][1], 6), "position": h["note"],
        "ground_m": round(h["ground"]), "pad_m": round(h["roof"]), "antenna_m": round(h["ant"]),
        "fx": round((h["ll"][1] - LON0) / (LON1 - LON0), 5), "fy": round((LAT0 - h["ll"][0]) / (LAT0 - LAT1), 5),
        "coverage_10km_pct": round(100 * float(VS[hid][near[hid]].mean())),
        "detail_capture_km2": None, "routes": sum(1 for r in routes if r["hub"] == hid)})
summary.append({
    "hub": "both", "name": "Both hubs", "lat": None, "lon": None, "position": "Union of both antennas' coverage, over ground within 10 km of either hub",
    "ground_m": None, "pad_m": None, "antenna_m": None, "fx": None, "fy": None,
    "coverage_10km_pct": round(100 * float(both_vs[both_near].mean())),
    "detail_capture_km2": round(detail_km2, 1), "routes": len(routes)})

meta = [
    {"label": "compute.py", "value": SRC, "type": "code", "lang": "python"},
    {"label": "viewshed.c", "value": open(os.path.join(HERE, "viewshed.c")).read(), "type": "code", "lang": "c"},
    {"label": "Input", "value": "Copernicus DEM GLO-30 (DSM) tile N27 E089, cropped 27.36-27.64 N, 89.38-89.80 E"},
    {"label": "Hub positions", "value": "DHI office approximate: central Norzin Lam (27.4740 N, 89.6375 E), +-300 m. Super FabLab: plus code CMH2+28Q (27.4276 N, 89.6509 E)."},
    {"label": "Assumptions", "value": "Straight-line routes; 60 m clearance over the highest surface within 100 m of track; climb 4 m/s, descend 3 m/s, cruise 15 m/s; no wind; antennas 25 m (DHI office) and 13 m (FabLab) above ground; pads 20 m and 8 m; density at the route's highest point, 26 C (summer afternoon) or -2 C (winter morning) at 2,320 m with a 6.5 C/km lapse rate"},
]
for fname, rows in (("routes.json", routes), ("profiles.json", profiles), ("summary.json", summary)):
    json.dump({"rows": rows, "meta": meta}, open(os.path.join(OUT, fname), "w"))
print(json.dumps(summary, indent=1))
for r in routes:
    print({k: r[k] for k in ("id", "los_either_pct", "distance_km", "max_terrain_m", "cruise_alt_m", "total_climb_m", "flight_time_min",
                             "air_density_summer_pct", "los_pct", "first_los_loss_km", "over_120m_agl_pct", "detail_km", "tashichho_m", "dest_elev_m")})
