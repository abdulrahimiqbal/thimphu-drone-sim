"""Scanned surface materials for the close-up view, all CC0 (public domain): Poly Haven and ambientCG.
Writes public/data/tex/<name>_<map>.jpg at web sizes: diff (colour), nor (OpenGL normal), rough (roughness).
Run: python3 tools/textures.py   (needs pillow; set CA_BUNDLE if behind a TLS-intercepting proxy)"""
import io, json, os, ssl, urllib.request, zipfile
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "public", "data", "tex")
CTX = ssl.create_default_context(cafile=os.environ.get("CA_BUNDLE") or None)

# name used by the page: (library, asset id, maps, size)
SET = {
    "concrete": ("polyhaven", "concrete_floor_worn_001", ("diff", "nor", "rough"), 1024),
    "asphalt": ("polyhaven", "asphalt_02", ("diff", "nor", "rough"), 1024),
    "paving": ("polyhaven", "pavement_02", ("diff", "nor"), 1024),
    "plaster": ("polyhaven", "white_plaster_02", ("diff", "nor"), 1024),
    "roofmetal": ("polyhaven", "corrugated_iron", ("diff", "nor", "rough"), 512),
    "wood": ("polyhaven", "weathered_brown_planks", ("diff", "nor"), 512),
    "soil": ("polyhaven", "brown_mud_dry", ("diff",), 1024),
    "rock": ("polyhaven", "rocky_terrain_02", ("diff",), 1024),
    "grass": ("ambientcg", "Grass004", ("diff", "nor"), 1024),
}
PH_KEY = {"diff": "Diffuse", "nor": "nor_gl", "rough": "Rough"}
ACG_SUFFIX = {"diff": "_Color.jpg", "nor": "_NormalGL.jpg", "rough": "_Roughness.jpg"}

def get(url):
    req = urllib.request.Request(url, headers={"User-Agent": "thimphu-drone-sim/1.0"})
    with urllib.request.urlopen(req, context=CTX, timeout=120) as r:
        return r.read()

def save(img, name, m, size):
    img = img.convert("L" if m == "rough" else "RGB").resize((size, size), Image.LANCZOS)
    img.save(os.path.join(OUT, f"{name}_{m}.jpg"), quality=82, optimize=False)

os.makedirs(OUT, exist_ok=True)
credits = []
for name, (lib, aid, maps, size) in SET.items():
    if lib == "polyhaven":
        files = json.loads(get(f"https://api.polyhaven.com/files/{aid}"))
        for m in maps:
            save(Image.open(io.BytesIO(get(files[PH_KEY[m]]["1k"]["jpg"]["url"]))), name, m, size)
        credits.append(f"{name}: Poly Haven '{aid}' (CC0)")
    else:
        z = zipfile.ZipFile(io.BytesIO(get(f"https://ambientcg.com/get?file={aid}_1K-JPG.zip")))
        for m in maps:
            fn = next(n for n in z.namelist() if n.endswith(ACG_SUFFIX[m]))
            save(Image.open(z.open(fn)), name, m, size)
        credits.append(f"{name}: ambientCG '{aid}' (CC0)")
    print("ok", name)
open(os.path.join(OUT, "CREDITS.txt"), "w").write("Surface textures, all CC0 1.0 (public domain):\n" + "\n".join(credits) + "\n")
print("total KB", sum(os.path.getsize(os.path.join(OUT, f)) for f in os.listdir(OUT)) // 1024)
