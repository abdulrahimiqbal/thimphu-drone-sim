"""Fetch Overture Maps buildings, road segments and water for the Thimphu crop (OSM-based, ODbL / CDLA).
Writes work/dl_osm/buildings.parquet, roads.parquet, water.parquet, infra.parquet (power towers, poles and lines)."""
import duckdb, os, sys, time
WORK = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "work", "dl_osm"); os.makedirs(WORK, exist_ok=True); os.chdir(WORK)
REL = "2026-11-18.0"
B = dict(x0=89.38, x1=89.80, y0=27.36, y1=27.64)
con = duckdb.connect()
CA = os.environ.get("CA_BUNDLE")  # set when behind a TLS-intercepting proxy
for q in ["INSTALL httpfs", "LOAD httpfs", "INSTALL spatial", "LOAD spatial", "SET s3_region='us-west-2'", "SET threads=4"] + ([f"SET ca_cert_file='{CA}'"] if CA else []):
    con.execute(q)
where = f"bbox.xmin < {B['x1']} AND bbox.xmax > {B['x0']} AND bbox.ymin < {B['y1']} AND bbox.ymax > {B['y0']}"
jobs = {
  "buildings": f"SELECT id, height, num_floors, class, roof_shape, roof_color, ST_AsWKB(geometry) AS wkb, names.primary AS name FROM read_parquet('s3://overturemaps-us-west-2/release/{REL}/theme=buildings/type=building/*', hive_partitioning=1) WHERE {where}",
  "roads": f"SELECT id, subtype, class, ST_AsWKB(geometry) AS wkb, names.primary AS name FROM read_parquet('s3://overturemaps-us-west-2/release/{REL}/theme=transportation/type=segment/*', hive_partitioning=1) WHERE {where}",
  "water": f"SELECT id, subtype, class, ST_AsWKB(geometry) AS wkb, names.primary AS name FROM read_parquet('s3://overturemaps-us-west-2/release/{REL}/theme=base/type=water/*', hive_partitioning=1) WHERE {where}",
  "infra": f"SELECT id, subtype, class, ST_AsWKB(geometry) AS wkb, names.primary AS name FROM read_parquet('s3://overturemaps-us-west-2/release/{REL}/theme=base/type=infrastructure/*', hive_partitioning=1) WHERE {where}",
}
for name in (sys.argv[1:] or jobs):
    t = time.time()
    con.execute(f"COPY ({jobs[name]}) TO '{name}.parquet' (FORMAT PARQUET)")
    n = con.execute(f"SELECT count(*) FROM '{name}.parquet'").fetchone()[0]
    print(name, n, f"{time.time()-t:.0f}s", flush=True)
