"""Altitude-aware performance model for DJI flagships and long-range VTOL / delivery drones on the Thimphu routes.

Multirotors (DJI, Matternet) use the hover-power model below. Fixed-wing VTOL and fixed-wing aircraft
use energy per km from their published range (constant per km with altitude, since true airspeed rises
as air thins), climb costed as height x effective lift-to-drag (10), and hover phases at take-off,
destination and landing costed at 6x cruise power, rising as 1/sqrt(sigma).
Altitude ratings without a stated weight are taken to apply at 80% of max take-off weight, as DJI's
Matrice 350 spec states (5,000 m at 7.4 of 9.2 kg). Hard limits (take-off altitude, ceiling, hover-mode
altitude, density altitude) fail a route outright.

For each drone the model is calibrated to DJI's own sea-level figures (hover endurance at a
stated take-off weight, battery energy, flight-time/hover-time ratio) and to DJI's published
altitude limits, then flown over each route's terrain-cleared path (profiles.json):
out with payload, 60 s at the destination, back empty, landing with a 25% battery reserve.

Power:   P = P_ref * (W / W_ref)^n / sqrt(sigma) * (r_cruise when moving)
         n = 1.25 (fitted to FlyCart 30's two published hover points), P_ref = E / t_hover.
Climb:   extra energy m g dh / 0.6.
Thrust:  take-off weight at density ratio sigma is capped at K * sigma, where K comes from
         published altitude limits (FlyCart 100 3,000 m derate, FlyCart 30 Everest flights,
         Matrice 4T payload ceiling; otherwise 80% of MTOW at the rated take-off altitude).
Checked against DJI's FlyCart 30 Everest round trip (15 kg, 2.7 km, +700 m, 43% left).
"""
import json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "work", "out")
SRC = open(os.path.abspath(__file__)).read()

g, Rg, L_, T0, P0 = 9.80665, 287.053, 0.0065, 288.15, 101325.0
def sigma(h, t_c):
    p = P0 * (1 - L_ * h / T0) ** (g / (Rg * L_))
    return p / (Rg * (t_c + 273.15)) / 1.225
def isa_sigma(h):
    return sigma(h, 15 - 6.5 * h / 1000)
SEASONS = {"summer": (26.0, 1.0), "winter": (-2.0, 0.9)}   # temp at 2,320 m; battery capacity factor
def temp(h, t2320): return t2320 - 6.5 * (h - 2320) / 1000
def density_alt(sig):
    return T0 / L_ * (1 - sig ** (1 / (g / (Rg * L_) - 1)))
LD_EFF, HOVER_RATIO = 10.0, 6.0
def k80(mtow, alt, empty=0.0, payload=0.0):
    """Thrust ceiling (kg at sigma=1) from an altitude rating with no stated weight: the rating is taken
    to hold at the larger of 80% of MTOW and empty weight plus half the rated payload."""
    return max(0.8 * mtow, empty + 0.5 * payload) / isa_sigma(alt)

N_EXP, ETA_CLIMB, RESERVE = 1.25, 0.6, 0.25
V, VUP, VDN = 15.0, 4.0, 3.0
HOVER_START, HOVER_DEST, HOVER_END = 30.0, 60.0, 30.0

# empty_kg includes batteries and propellers; ref = (hover minutes, take-off kg) from DJI specs
DRONES = [
    dict(id="fc100", name="FlyCart 100 (dual battery)", role="Heavy delivery", empty_kg=84.6, max_payload_kg=85.0, mtow_kg=170.0,
         battery_wh=2 * 41 * 52, hover_min=12.0, hover_kg=149.9, cruise_factor=12 / 14,
         thrust_k=134.6 / isa_sigma(3000), max_alt_m=6000, rel_alt_m=1500, payload_alt_m=None, wind_ms=12, temp="-20 to 40 °C",
         url="https://www.dji.com/flycart-100/specs",
         note="Endurance 12 min hover / 14 min flight at 149.9 kg; thrust ceiling from 65 kg at sea level falling to 50 kg at 3,000 m (dual battery); max 1,500 m above take-off."),
    dict(id="fc30", name="FlyCart 30 (dual battery)", role="Delivery", empty_kg=65.0, max_payload_kg=30.0, mtow_kg=95.0,
         battery_wh=2 * 38 * 52.2, hover_min=29.0, hover_kg=65.0, cruise_factor=0.97,
         thrust_k=80.0 / sigma(6000, -10), max_alt_m=6000, rel_alt_m=None, payload_alt_m=None, wind_ms=12, temp="-20 to 45 °C",
         url="https://www.dji.com/flycart-30/specs",
         note="Hover 29 min empty, 18 min with 30 kg; flight 28 km empty and 16 km full at 15 m/s; thrust ceiling from 80 kg take-off at 6,000 m on Everest."),
    dict(id="m400", name="Matrice 400", role="Inspection, mapping, light lift", empty_kg=9.74, max_payload_kg=6.0, mtow_kg=15.8,
         battery_wh=977, hover_min=53.0, hover_kg=10.67, cruise_factor=1.045,
         thrust_k=k80(15.8, 7000, 9.74, 6.0), max_alt_m=7000, rel_alt_m=None, payload_alt_m=None, wind_ms=12, temp="-20 to 50 °C",
         url="https://enterprise.dji.com/matrice-400/specs",
         note="Hover 53 min and flight 59 min at 10 m/s with H30T (10.67 kg); 49 km at 17 m/s; 7,000 m take-off limit taken to apply at 80% of max take-off weight."),
    dict(id="m4t", name="Matrice 4T", role="Compact inspection", empty_kg=1.219, max_payload_kg=0.2, mtow_kg=1.42,
         battery_wh=99, hover_min=42.0, hover_kg=1.219, cruise_factor=1.0,
         thrust_k=1.42 / isa_sigma(4000), max_alt_m=6000, rel_alt_m=None, payload_alt_m=4000, wind_ms=12, temp="-10 to 40 °C",
         url="https://enterprise.dji.com/matrice-4-series/specs",
         note="Hover 42 min, flight 49 min at ~9 m/s; accessories allowed only below 4,000 m; cruise factor at 15 m/s assumed equal to the Matrice 4TD's."),
    dict(id="m4td", name="Matrice 4TD (Dock 3)", role="Automated inspection from a dock", empty_kg=1.85, max_payload_kg=0.24, mtow_kg=2.09,
         battery_wh=149.9, hover_min=47.0, hover_kg=1.85, cruise_factor=1.004,
         thrust_k=k80(2.09, 6500, 1.85, 0.24), max_alt_m=6500, rel_alt_m=None, payload_alt_m=None, wind_ms=12, temp="-20 to 50 °C (dock -30 to 50 °C)",
         url="https://enterprise.dji.com/dock-3/specs",
         note="Hover 47 min; flight 54 min at 12 m/s and 43 km at 16 m/s; Dock 3 rated to 4,500 m, so it can sit at either hub."),
]
for d in DRONES:
    d.update(kind="multirotor", maker="DJI", type="Multirotor", availability="For sale")
DRONES[4]["type"] = "Multirotor, docked"
# Matternet multirotors: battery energy not published, estimated from Matrice 400 power scaled by weight
def est_wh(kg, minutes): return 1106 * (kg / 10.67) ** N_EXP * minutes / 60
DRONES += [
    dict(id="mtm2", name="Matternet M2", maker="Matternet", role="Medical delivery (trialled in Bhutan)", kind="multirotor", type="Multirotor", availability="For sale / service",
         empty_kg=9.5, max_payload_kg=2.0, mtow_kg=11.5, battery_wh=round(est_wh(10.5, 30)), hover_min=30.0, hover_kg=10.5, cruise_factor=1.0,
         thrust_k=None, max_alt_m=None, rel_alt_m=None, payload_alt_m=None, da_max_m=2712, wind_ms=10, temp="not published",
         url="https://www.post.ch/companycars/-/media/post/ueber-uns/medienmitteilungen/2017/drohnen/spezifikationen-matternet-m2.pdf?la=en",
         note="20 km with 1 kg at 10 m/s (2017 spec); battery energy estimated; density-altitude limit of 2,712 m taken from Matternet's current aircraft page (assumed for M2)."),
    dict(id="mtm3", name="Matternet M3 (from 2027)", maker="Matternet", role="Delivery", kind="multirotor", type="Multirotor", availability="Announced, service from 2027",
         empty_kg=16.0, max_payload_kg=5.0, mtow_kg=21.0, battery_wh=round(est_wh(21.0, 24)), hover_min=24.0, hover_kg=21.0, cruise_factor=1.05,
         thrust_k=None, max_alt_m=None, rel_alt_m=None, payload_alt_m=None, da_max_m=2712, wind_ms=10, temp="-20 to 50 °C",
         url="https://www.matternet.com/our-system-aircraft",
         note="5 kg, 21 kg max take-off, 32 km at 72 km/h; max density altitude 2,712 m; battery energy estimated."),
]
VTOL = [
    dict(id="wc198", name="Wingcopter 198", maker="Wingcopter", role="Delivery", kind="vtol", type="Tilt-rotor VTOL", availability="For sale",
         empty_kg=20.0, max_payload_kg=4.7, mtow_kg=25.0, range_km=110, ref_kg=20.0, n_c=1.46, cruise_ms=27.8, battery_wh=1628,
         max_takeoff_alt_m=None, max_alt_m=5000, hover_max_alt_m=3000, da_max_m=None, hover_dest_s=60, wind_ms=15, temp="not published",
         url="https://wingcopter.com/wingcopter-198",
         note="110 km empty, 85 km with 3 kg, 75 km with 6 kg; hover-mode limit 3,000 m and cruise limit 5,000 m taken from the Wingcopter 178 spec (none published for the 198)."),
    dict(id="zp1", name="Zipline P1", maker="Zipline", role="Medical delivery (parachute drop)", kind="fixedwing", type="Fixed-wing, catapult", availability="Service only",
         empty_kg=23.2, max_payload_kg=1.8, mtow_kg=25.0, range_km=193, ref_kg=25.0, n_c=1.0, cruise_ms=27.0, battery_wh=None,
         max_takeoff_alt_m=None, max_alt_m=None, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=None, temp="not published",
         url="https://www.faa.gov/uas/advanced_operations/nepa_and_drones/Zipline_Pea_Ridge_AR_Reevaluation_20260220_Signed.pdf",
         note="About 1.8 kg, under 25 kg take-off, 120+ miles round trip at 60 mph; launched and recovered by a rail system at a hub; no altitude limit published, so not checked."),
    dict(id="zp2", name="Zipline P2", maker="Zipline", role="Home delivery (tethered droid)", kind="vtol", type="Hybrid VTOL", availability="Service only",
         empty_kg=21.4, max_payload_kg=3.6, mtow_kg=25.0, range_km=32.2, ref_kg=25.0, n_c=1.3, cruise_ms=31.0, battery_wh=None,
         max_takeoff_alt_m=None, max_alt_m=None, hover_max_alt_m=None, da_max_m=None, hover_dest_s=90, wind_ms=None, temp="not published",
         url="https://www.businesswire.com/news/home/20230315005438/en",
         note="10-mile service radius with 6-8 lb out and back; weight not published (25 kg assumed); that delivery round trip taken to use 80% of battery; low confidence."),
    dict(id="qtrin", name="Quantum Trinity Pro", maker="Quantum Systems", role="Mapping", kind="vtol", type="Fixed-wing VTOL", availability="For sale",
         empty_kg=4.75, max_payload_kg=1.0, mtow_kg=5.75, range_km=100, ref_kg=5.75, n_c=1.3, cruise_ms=17.0, battery_wh=None,
         max_takeoff_alt_m=4800, max_alt_m=5500, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=12.8, temp="-12 to 50 °C",
         url="https://quantum-systems.com/wp-content/uploads/2023/12/QS_TPro_TechSheet_A4_BS3mm_231211_Screen.pdf",
         note="5.75 kg max take-off, 1 kg sensor, 90 min / 100 km at 17 m/s; take-off to 4,800 m, flight to 5,500 m."),
    dict(id="wray", name="WingtraRAY (high-altitude)", maker="Wingtra", role="Mapping", kind="vtol", type="Tailsitter VTOL", availability="For sale",
         empty_kg=3.95, max_payload_kg=1.25, mtow_kg=5.2, range_km=67, ref_kg=5.2, n_c=1.3, cruise_ms=19.0, battery_wh=198,
         max_takeoff_alt_m=4800, max_alt_m=5000, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=12, temp="-10 to 40 °C",
         url="https://gtt.com.sa/wp-content/uploads/2025/08/WingtraRay.pdf",
         note="5.2 kg max take-off, 1.25 kg payload, 59 min at 16-22 m/s; high-altitude drivetrain: take-off to 4,800 m, flight to 5,000 m."),
    dict(id="wraystd", name="WingtraRAY (standard drivetrain)", maker="Wingtra", role="Mapping", kind="vtol", type="Tailsitter VTOL", availability="For sale",
         empty_kg=3.95, max_payload_kg=1.25, mtow_kg=5.2, range_km=67, ref_kg=5.2, n_c=1.3, cruise_ms=19.0, battery_wh=198,
         max_takeoff_alt_m=2000, max_alt_m=2000, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=12, temp="-10 to 40 °C",
         url="https://gtt.com.sa/wp-content/uploads/2025/08/WingtraRay.pdf",
         note="Standard drivetrain is rated to 2,000 m above sea level, below both hubs."),
    dict(id="cw20e", name="JOUAV CW-20E", maker="JOUAV", role="Mapping, surveillance, light cargo", kind="vtol", type="Fixed-wing VTOL", availability="For sale",
         empty_kg=19.9, max_payload_kg=5.0, mtow_kg=24.9, range_km=175, ref_kg=24.9, n_c=1.3, cruise_ms=20.0, battery_wh=None,
         max_takeoff_alt_m=4000, max_alt_m=6500, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=10.7, temp="not published",
         url="https://www.jouav.com/flightSystem/cw-25e.html",
         note="24.9 kg max take-off, 5 kg payload, 150 min at 72 km/h; take-off to 4,000 m, ceiling 6,500 m."),
    dict(id="cw25", name="JOUAV CW-25 (petrol hybrid)", maker="JOUAV", role="Long-endurance mapping, surveillance", kind="vtol", type="Hybrid VTOL (petrol)", availability="For sale",
         empty_kg=23.5, max_payload_kg=6.0, mtow_kg=29.5, range_km=550, ref_kg=29.5, n_c=1.3, cruise_ms=27.8, battery_wh=None,
         max_takeoff_alt_m=4500, max_alt_m=7000, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=13.9, temp="not published",
         url="https://www.jouav.com/products/cw-25.html",
         note="29.5 kg max take-off, 6 kg payload, 330-360 min at 100 km/h; take-off to 4,500 m, ceiling 7,000 m; fuel treated like battery, so engine power loss with altitude isn't modelled."),
    dict(id="dqevo", name="DeltaQuad Evo (dual battery)", maker="DeltaQuad", role="Mapping, surveillance", kind="vtol", type="Fixed-wing VTOL", availability="For sale",
         empty_kg=9.0, max_payload_kg=1.0, mtow_kg=10.0, range_km=270, ref_kg=10.0, n_c=1.3, cruise_ms=16.5, battery_wh=None,
         max_takeoff_alt_m=4000, max_alt_m=4000, hover_max_alt_m=None, da_max_m=None, hover_dest_s=0, wind_ms=12.5, temp="-20 to 45 °C",
         url="https://deltaquad.com/resources/technical-specifications",
         note="10 kg max take-off, 1 kg with dual batteries, 272 min / 270 km at 16.5 m/s; docs give 4,000 m max flight altitude (website says 5,500 m), 4,000 m used."),
    dict(id="avy", name="Avy Aera", maker="Avy", role="Medical delivery, response", kind="vtol", type="Fixed-wing VTOL", availability="For sale",
         empty_kg=16.5, max_payload_kg=3.0, mtow_kg=19.5, range_km=115, ref_kg=19.5, n_c=1.3, cruise_ms=23.0, battery_wh=1000,
         max_takeoff_alt_m=None, max_alt_m=None, hover_max_alt_m=None, da_max_m=None, hover_dest_s=60, wind_ms=15, temp="not published",
         url="https://avy.eu/product/aera",
         note="19.5 kg max take-off, 3 kg payload, 115 km at max take-off weight, 23 m/s; no altitude limit published, so not checked."),
]
for d in DRONES:
    d.setdefault("da_max_m", None)
    d["p_ref_w"] = d["battery_wh"] / (d["hover_min"] / 60)
    d["hover_dest_s"] = 60
for v in VTOL:
    v["thrust_k"] = k80(v["mtow_kg"], v["max_takeoff_alt_m"], v["empty_kg"], v["max_payload_kg"]) if v["max_takeoff_alt_m"] else None
    # published range is taken to include the standard take-off and landing hovers (and, for Zipline P2,
    # its delivery hover with an 80% battery budget)
    t_ref = 0 if v["kind"] == "fixedwing" else (170 if v["id"] == "zp2" else 80)
    target = 0.8 if v["id"] == "zp2" else 1.0
    v["f_ref"] = target / (v["range_km"] * 1000.0 + HOVER_RATIO * v["cruise_ms"] * t_ref)
    v["rel_alt_m"] = None; v["payload_alt_m"] = None
DRONES += VTOL

def power(d, W, sig, moving):
    p = d["p_ref_w"] * (W / d["hover_kg"]) ** N_EXP / math.sqrt(sig)
    return p * (d["cruise_factor"] if moving else 1.0)

def leg_energy(d, km, z, W, t2320):
    """Energy (Wh) to fly a profile (km, z arrays in flight direction) at weight W."""
    s = np.asarray(km) * 1000.0; z = np.asarray(z)
    E = 0.0
    for i in range(len(s) - 1):
        ds, dz = s[i + 1] - s[i], z[i + 1] - z[i]
        if ds <= 0 and dz == 0: continue
        t = max(ds / V, dz / VUP if dz > 0 else 0, -dz / VDN if dz < 0 else 0)
        hm = 0.5 * (z[i] + z[i + 1])
        E += power(d, W, sigma(hm, temp(hm, t2320)), ds > 0) * t / 3600
        if dz > 0: E += W * g * dz / ETA_CLIMB / 3600
    return E

def mission(d, km, z, payload, t2320, capf):
    """Battery fraction used for out (with payload) + back (empty) + hovers."""
    Wo, We = d["empty_kg"] + payload, d["empty_kg"]
    s0, s1 = sigma(z[0], temp(z[0], t2320)), sigma(z[-1], temp(z[-1], t2320))
    E = (power(d, Wo, s0, False) * HOVER_START + power(d, Wo, s1, False) * HOVER_DEST) / 3600
    E += leg_energy(d, km, z, Wo, t2320)
    E += leg_energy(d, km[-1] - km[::-1], z[::-1], We, t2320)
    E += power(d, We, s0, False) * HOVER_END / 3600
    return E / (d["battery_wh"] * capf)

def one_way(d, km, z, payload, t2320, capf):
    """Battery fraction for out leg with payload, landing at the destination (needs a charger or swap there)."""
    Wo = d["empty_kg"] + payload
    s0, s1 = sigma(z[0], temp(z[0], t2320)), sigma(z[-1], temp(z[-1], t2320))
    E = (power(d, Wo, s0, False) * HOVER_START + power(d, Wo, s1, False) * HOVER_DEST) / 3600
    E += leg_energy(d, km, z, Wo, t2320)
    return E / (d["battery_wh"] * capf)

def fw_f(d, W):
    """Battery fraction per metre of cruise at weight W (fixed-wing / VTOL)."""
    return d["f_ref"] * (W / d["ref_kg"]) ** d["n_c"]
def fw_hover(d, W, sig, secs):
    if d["kind"] == "fixedwing" or secs <= 0: return 0.0
    return secs * HOVER_RATIO * d["cruise_ms"] * d["f_ref"] * (W / d["ref_kg"]) ** 1.5 / math.sqrt(sig)
def fw_leg(d, km, z, W):
    s = np.asarray(km) * 1000.0; z = np.asarray(z)
    ds = np.diff(s); dz = np.diff(z)
    return float(fw_f(d, W) * (ds.sum() + LD_EFF * dz[dz > 0].sum()))
def fw_mission(d, km, z, payload, t2320, capf, one=False):
    Wo, We = d["empty_kg"] + payload, d["empty_kg"]
    s0, s1 = sigma(z[0], temp(z[0], t2320)), sigma(z[-1], temp(z[-1], t2320))
    dest_s = d["hover_dest_s"] if not one else 40
    E = fw_hover(d, Wo, s0, 40) + fw_hover(d, Wo, s1, dest_s) + fw_leg(d, km, z, Wo)
    if not one:
        E += fw_leg(d, km[-1] - km[::-1], z[::-1], We) + fw_hover(d, We, s0, 40)
    return E / capf
def fw_one(d, km, z, payload, t2320, capf): return fw_mission(d, km, z, payload, t2320, capf, one=True)

def best_payload(fn, d, km, z, cap, t2320, capf):
    if fn(d, km, z, 0.0, t2320, capf) > 1 - RESERVE: return None
    if fn(d, km, z, cap, t2320, capf) <= 1 - RESERVE: return cap
    lo, hi = 0.0, cap
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if fn(d, km, z, mid, t2320, capf) <= 1 - RESERVE: lo = mid
        else: hi = mid
    return lo

prof = json.load(open(os.path.join(OUT, "profiles.json")))["rows"]
routes = json.load(open(os.path.join(OUT, "routes.json")))["rows"]
P = {}
for r in prof: P.setdefault(r["id"], []).append((r["km"], r["path_m"]))

fit = []
def evaluate(d, km, z, t2320, capf, one):
    """(feasible, best payload, limit) for a round trip (one=False) or one-way trip."""
    mr = d["kind"] == "multirotor"
    sigs = [sigma(h, temp(h, t2320)) for h in z]
    sig_min, s0, s1 = min(sigs), sigs[0], sigs[-1]
    lands = one or d.get("hover_dest_s", 0) > 0 or mr
    sig_lift = sig_min if mr else (min(s0, s1) if lands else s0)
    caps = {"spec": d["max_payload_kg"], "mtow": d["mtow_kg"] - d["empty_kg"]}
    if d["thrust_k"]: caps["thrust"] = d["thrust_k"] * sig_lift - d["empty_kg"]
    if d["payload_alt_m"] and z.max() > d["payload_alt_m"]: caps["altitude"] = 0.0
    limit = min(caps, key=caps.get); cap = max(caps[limit], 0.0)
    if limit == "mtow": limit = "spec"
    fn = (one_way if one else mission) if mr else (fw_one if one else fw_mission)
    reason = None
    if d.get("max_takeoff_alt_m") and z[0] > d["max_takeoff_alt_m"]: reason = "hub above take-off limit"
    elif d.get("max_takeoff_alt_m") and lands and not mr and z[-1] > d["max_takeoff_alt_m"]: reason = "landing site above take-off limit"
    elif d["max_alt_m"] and z.max() > d["max_alt_m"]: reason = "above ceiling"
    elif d.get("hover_max_alt_m") and max(z[0], z[-1] if lands else 0) + 30 > d["hover_max_alt_m"]: reason = "too high to hover"
    elif d.get("da_max_m") and density_alt(sig_min) > d["da_max_m"]: reason = "density altitude over limit"
    elif d["rel_alt_m"] and z.max() - z[0] > d["rel_alt_m"]: reason = "above height limit"
    elif d["thrust_k"] and d["empty_kg"] > d["thrust_k"] * sig_lift: reason = "air too thin"
    elif fn(d, km, z, 0.0, t2320, capf) > 1 - RESERVE: reason = "battery"
    if reason: return 0, 0.0, reason, fn
    if fn(d, km, z, cap, t2320, capf) <= 1 - RESERVE: return 1, cap, limit, fn
    lo, hi = 0.0, cap
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if fn(d, km, z, mid, t2320, capf) <= 1 - RESERVE: lo = mid
        else: hi = mid
    return 1, lo, "battery", fn

for d in DRONES:
    rnd = 1 if d["max_payload_kg"] >= 5 else 2
    for rt in routes:
        km = np.array([p[0] for p in P[rt["id"]]]); z = np.array([p[1] for p in P[rt["id"]]])
        for season, (t2320, capf) in SEASONS.items():
            feas, best, lim, fn = evaluate(d, km, z, t2320, capf, False)
            ofeas, obest, olim, _ = evaluate(d, km, z, t2320, capf, True)
            used0 = fn(d, km, z, 0.0, t2320, capf)
            s1 = sigma(z[-1], temp(z[-1], t2320))
            if not feas: station = 0.0
            elif d["kind"] == "multirotor":
                station = max(0.0, (1 - RESERVE - used0) * d["battery_wh"] * capf / power(d, d["empty_kg"], s1, False) * 60)
            else:   # loiter in cruise over the site
                station = max(0.0, (1 - RESERVE - used0) * capf / (fw_f(d, d["empty_kg"]) * d["cruise_ms"]) / 60)
            fit.append({
                "key": f"{d['id']}:{rt['id']}:{season}", "drone": d["id"], "drone_name": d["name"], "maker": d["maker"], "route_id": rt["id"],
                "hub": rt["hub"], "dest": rt["dest"], "route_label": rt["label"], "season": season,
                "feasible": feas, "max_payload_kg": round(best, rnd),
                "payload_pct_of_spec": round(100 * best / d["max_payload_kg"]),
                "limit": lim, "battery_used_pct": round(100 * fn(d, km, z, best, t2320, capf)) if feas else None,
                "battery_used_empty_pct": round(100 * used0),
                "one_way_payload_kg": round(obest, rnd) if ofeas else None, "one_way_limit": olim,
                "station_min": round(station, 1)})

# validation: FlyCart 30 Everest round trip (15 kg both ways, 2.7 km, 5,300 -> 6,000 m, about -5 C)
fc30 = DRONES[1]
kmv = np.linspace(0, 2.7, 60); zv = 5300 + 700 * np.minimum(1, kmv / 2.7 * (2.7 * 1000 / V * VUP / 700))
zv = np.minimum(zv, 6000)
def everest(d):
    t2320 = -5 + 6.5 * (5650 - 2320) / 1000   # ~-5 C at 5,650 m
    Wo = d["empty_kg"] + 15
    s0, s1 = sigma(5300, temp(5300, t2320)), sigma(6000, temp(6000, t2320))
    E = (power(d, Wo, s0, False) * HOVER_START + power(d, Wo, s1, False) * HOVER_DEST + power(d, Wo, s0, False) * HOVER_END) / 3600
    E += leg_energy(d, kmv, zv, Wo, t2320) + leg_energy(d, kmv[-1] - kmv[::-1], zv[::-1], Wo, t2320)
    return E / d["battery_wh"]
val = [{"case": "FlyCart 30, Everest Base Camp to Camp 1 and back, 15 kg both ways", "reported_remaining_pct": 43,
        "model_remaining_pct": round(100 * (1 - everest(fc30))),
        "source": "https://enterprise-insights.dji.com/blog/delivery-drones-on-mount-everest"}]

GROUPS = {"DJI": "DJI multirotors", "Matternet": "Delivery multirotors"}
DELIV = {"wc198", "zp1", "zp2", "avy"}
for d in DRONES:
    d["group"] = GROUPS.get(d["maker"]) or ("Delivery VTOL and fixed-wing" if d["id"] in DELIV else "Mapping and surveillance VTOL")
ORDER = ["DJI multirotors", "Delivery multirotors", "Delivery VTOL and fixed-wing", "Mapping and surveillance VTOL"]
DRONES.sort(key=lambda d: ORDER.index(d["group"]))
for d in DRONES:
    d["endurance"] = (f"{d['hover_min']:g} min hover" if d["kind"] == "multirotor" else f"{d['range_km']:g} km range")
drones_rows = [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()} for d in DRONES]
meta = [{"label": "performance.py", "value": SRC, "type": "code", "lang": "python"},
        {"label": "Input", "value": "profiles.json and routes.json from compute.py; DJI spec pages listed in drones.json"},
        {"label": "Assumptions", "value": "Out with payload, 60 s at destination, back empty, 30 s hover at each end; 15 m/s, climb 4 m/s, descend 3 m/s; land with 25% battery; no wind; winter battery capacity x0.9; power exponent 1.25; climb efficiency 0.6"}]
for fname, rows in (("drones.json", drones_rows), ("fit.json", fit), ("validation.json", val)):
    json.dump({"rows": rows, "meta": meta}, open(os.path.join(OUT, fname), "w"))
print(val)
for d in DRONES:
    print(d["id"], "K", None if d["thrust_k"] is None else round(d["thrust_k"], 1))
for season in SEASONS:
    print("==", season)
    for d in DRONES:
        row = [f for f in fit if f["drone"] == d["id"] and f["season"] == season]
        print(d["id"].ljust(6), " ".join(f"{f['route_id'].replace('fablab','F').replace('dhi','D')[:10]:>10}:{f['max_payload_kg']:>5}/{f['battery_used_empty_pct']:>3}%/{f['station_min']:>4}m" for f in row))
