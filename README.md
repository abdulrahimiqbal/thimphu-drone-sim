# Thimphu drone flight simulator

A 3D flight simulator over the real terrain of the Thimphu valley, Bhutan, for choosing which drones to invest in.
Pick a multirotor or VTOL aircraft, a route from the DHI office or the Super FabLab, a season, cargo and wind, then
watch the autopilot fly it or take the controls. Lift, power and battery use follow the thin air second by second.

## Run it

```bash
npm install
npm start            # http://localhost:3000
npm test             # headless autopilot flights + the page's own code in jsdom
```

Railway deploys it as a plain Node service: `npm start`, health check at `/api/health`.

## How it's built

| Path | What it is |
|---|---|
| `server.js` | Express server: the page, its data, and three.js from `node_modules` |
| `public/index.html` | The simulator page: three.js scene, cockpit readouts, controls, mission and debrief |
| `public/core.js` | Physics and autopilot, shared by the page, the tests and the matrix (plain script, also a Node module) |
| `public/data/` | `world.json` (routes, aircraft, route matrix), `terrain.png`, `ground.jpg`, `city.json` |
| `tools/` | The pipeline that made `public/data` (see below) |
| `test/` | `core.test.js` flies six routes headless; `page.test.mjs` runs the page in jsdom with real three.js |

### Physics in one paragraph

Air density comes from the altitude and a seasonal temperature (26 °C summer afternoon, −2 °C winter morning at
2,320 m, lapse 6.5 °C/km). Multirotor hover power scales with weight^1.25 / √(density), calibrated to each
aircraft's published endurance and battery; rated lift scales with density and is taken as 80% of full thrust.
Fixed-wing and VTOL aircraft use energy per kilometre from their published range; climbing costs ten times the
height in cruise distance, and hovering costs six times cruise power. The autopilot flies each route's planned
profile, circles to climb before high ground, and circles down before landing. Buildings are obstacles.

Wind (optional; the route matrix is flown in calm air): valley winds blow along rivers traced from the terrain,
up-valley on summer afternoons (7 m/s) and down-valley on winter mornings (2.5 m/s), strongest in the lower half of
the valley and fading toward the ridge tops; slope winds run in a thin layer up or down the hillsides; a chosen wind
above the ridges is sheltered in the valleys, lifts on slopes facing it, sinks behind them and is gusty in their lee.

Graphics: Sentinel-2 imagery on the 30 m terrain with sun shading and shadows near the aircraft; buildings with
whitewashed, windowed walls, painted cornice bands and hip roofs coloured from the imagery; conifer and broadleaf
trees where the imagery shows forest; wind streaks and windsocks. Dzongs and temples get red-ochre bands and gilded
roofs, chortens are modelled as chortens, prayer flags fly at the passes, ridges and temples, and cars drive on the
left on the main roads. Power lines and towers are drawn and can be hit. Weather: clear, fair-weather cumulus or a
monsoon cloud deck (base 3,150 m) that whites out the view inside it. Water reflects the sky. Rotor sound is optional.
Close up, the ground takes grass, soil, rock or paving texture according to the satellite colour; every building
has whitewashed walls with timber windows, painted lintels and trefoil-arched panes, shopfronts on the ground floor of
taller blocks, a top-floor rabsel on many, a painted cornice and a raised roof over an open gap, as Bhutan's
traditional architecture guidelines require. Near the pads there are pavements and kerbs, centre lines, street lights
and parked cars. The DHI pad is an 18 m deck with markings, edge lights and a safety net on a generic office block;
the FabLab pad is a concrete pad on levelled ground. "On the pad" is an eye-level camera there; H hides the panels.
The lighter terrain setting also uses lighter materials, for phones and older laptops. Aircraft shapes follow each type's configuration
and approximate size (rotor layout, wing, booms, tail, tilt-rotor or tailsitter); they are not replicas.

### Data and credits

- Terrain: Copernicus DEM GLO-30, tile N27E089 (© DLR e.V. 2010–2014 and © Airbus Defence and Space GmbH
  2014–2018, provided under COPERNICUS by the European Union and ESA). The town is flattened by up to 9 m so the
  3D buildings stand on the ground.
- Imagery: Copernicus Sentinel-2 L2A scene S2C_45RYL_20261025 (contains modified Copernicus Sentinel data 2026),
  via Element 84 Earth Search.
- Buildings, roads, rivers: Overture Maps Foundation release 2026-11-18, © OpenStreetMap contributors (ODbL), with
  Microsoft and Google building footprints. Building heights are mostly estimated from footprint size. Power lines
  are chained from mapped towers and poles (few lines are mapped), so some spans are guesses; spans that would run
  into the ground are dropped.
- Close-up surface textures: Poly Haven and ambientCG, CC0 (public domain); fetched by `tools/textures.py` into
  `public/data/tex/` (list in `public/data/tex/CREDITS.txt`).
- Aircraft specs: manufacturers' published figures; the assumptions are written next to each aircraft in
  `public/data/world.json` (`note`).

Operations: the drone rules (90 m above ground, the pilot's line of sight, 3 miles from Paro airport, under 6 kg,
as reported from the BCAA conditions) are checked before take-off, warned about in flight and scored in the
debrief; "Fly to the drone rules" caps the route at 85 m above ground. The radio link from each hub antenna uses
free-space loss plus single knife-edge diffraction over terrain and roofs, with typical 2.4 GHz or 900 MHz figures,
not a specific product. Mobile (4G) coverage isn't modelled: there is no public mast data. The debrief's fleet
section turns a flight into deliveries a day, battery sets and cost per delivery from your own prices.

## Regenerating the data

Inputs go in `work/` (ignored by git). Python 3 with numpy, scipy, pillow, tifffile, imagecodecs, rasterio,
duckdb and shapely; gcc for the viewshed. If you're behind a TLS-intercepting proxy, set `CA_BUNDLE`.

1. `python3 tools/fetch_dem.py` → `work/dem_crop.npy`
2. `gcc -O3 -o tools/viewshed tools/viewshed.c -lm && python3 tools/compute.py` → routes, profiles, coverage in `work/out/`
3. `python3 tools/performance.py` → aircraft specs (`work/out/drones.json`)
4. `python3 tools/sim_data.py` → `public/data/world.json`
5. `python3 tools/sat_texture.py` → `public/data/ground.jpg`
6. `python3 tools/overture_fetch.py && python3 tools/city_data.py` → `public/data/city.json`, town-flattened `terrain.png`
7. `python3 tools/textures.py` → close-up textures in `public/data/tex/`
8. `npm run matrix` → the route matrix in `world.json` (every aircraft × route × season flown by the autopilot)

## Ideas for next steps

- Save and compare flights (needs a small database)
- Real battery discharge curves and temperature effects per aircraft
- High-resolution imagery or a drone photogrammetry survey of the take-off zones
