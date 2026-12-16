"""Drape a cloud-free Sentinel-2 true-colour scene (10 m) over the simulator's terrain grid.
Scene: S2C_45RYL_20261025_0_L2A (25 Oct 2026, cloud 0.00005%), Copernicus Sentinel data via Element 84 Earth Search.
Output: sim/ground.jpg, 4096 px wide, plate carree over lon 89.38-89.80, lat 27.36-27.64 (the DEM crop)."""
import os, sys
import numpy as np, rasterio
from rasterio.warp import reproject, Resampling
from rasterio.transform import from_bounds
from PIL import Image, ImageEnhance, ImageFilter
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); WORK = os.path.join(ROOT, "work"); os.makedirs(os.path.join(WORK, "dl_s2"), exist_ok=True)
CA = os.environ.get("CA_BUNDLE")  # set when behind a TLS-intercepting proxy
if CA: os.environ.setdefault("CURL_CA_BUNDLE", CA)
os.environ.setdefault("GDAL_HTTP_MULTIRANGE", "YES"); os.environ.setdefault("GDAL_DISABLE_READDIR_ON_OPEN", "EMPTY_DIR")
href = "https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/45/R/YL/2026/10/S2C_45RYL_20261025_0_L2A/TCI.tif"
W, Hh = 4096, 2731
dst_t = from_bounds(89.38, 27.36, 89.80, 27.64, W, Hh)
out = np.zeros((3, Hh, W), np.uint8)
with rasterio.Env(GDAL_HTTP_MAX_RETRY=3, CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif", **({"CURL_CA_BUNDLE": CA, "GDAL_CURL_CA_BUNDLE": CA} if CA else {})):
    with rasterio.open("/vsicurl/" + href) as src:
        print(src.crs, src.width, src.height, src.overviews(1))
        from rasterio.warp import transform_bounds
        l, b, r, t = transform_bounds("EPSG:4326", src.crs, 89.37, 27.35, 89.81, 27.65)
        win = src.window(l, b, r, t).round_offsets().round_lengths()
        data = src.read(window=win); wt = src.window_transform(win)
        print("window", win, data.shape)
        np.save(os.path.join(WORK, "dl_s2", "tci_window.npy"), data)
        for k in range(3):
            reproject(data[k], out[k], src_transform=wt, src_crs=src.crs, dst_transform=dst_t, dst_crs="EPSG:4326", resampling=Resampling.lanczos)
img = Image.fromarray(np.moveaxis(out, 0, -1))
img.save(os.path.join(WORK, "dl_s2", "raw.png"))
print("zero px", float((out.sum(0) == 0).mean()))

# --- tone: lift shadows of the deep valleys, keep colour natural
a = np.asarray(Image.open(os.path.join(WORK, "dl_s2", "raw.png"))).astype(np.float32) / 255.0
a = np.power(np.clip(a * 1.12, 0, 1), 0.72)
img = Image.fromarray((a * 255 + 0.5).astype(np.uint8))
img = ImageEnhance.Color(img).enhance(1.12)
img = ImageEnhance.Contrast(img).enhance(1.05)
img = img.filter(ImageFilter.UnsharpMask(radius=1.6, percent=70, threshold=2))
img.save(os.path.join(ROOT, "public", "data", "ground.jpg"), quality=88, optimize=False, progressive=True)
