"""Download the Copernicus GLO-30 surface model tile N27 E089 and crop it to the simulator's area.
Writes work/dem_crop.npy: 1009 x 1513 heights in metres, row 0 = 27.64 N, col 0 = 89.38 E, 1 arc-second spacing
(pixel-is-point). Copernicus DEM (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH 2014-2018,
provided under COPERNICUS by the European Union and ESA; all rights reserved."""
import os, urllib.request
import numpy as np, tifffile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); WORK = os.path.join(ROOT, "work"); os.makedirs(WORK, exist_ok=True)
URL = "https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N27_00_E089_00_DEM/Copernicus_DSM_COG_10_N27_00_E089_00_DEM.tif"
tif = os.path.join(WORK, "N27E089.tif")
if not os.path.exists(tif): urllib.request.urlretrieve(URL, tif)
dem = tifffile.imread(tif)                       # needs imagecodecs for the floating-point predictor
r0, c0 = round((28 - 27.64) * 3600), round((89.38 - 89) * 3600)
crop = dem[r0:r0 + 1009, c0:c0 + 1513].astype(np.float32)
assert crop.shape == (1009, 1513)
np.save(os.path.join(WORK, "dem_crop.npy"), crop)
print("work/dem_crop.npy", crop.shape, float(crop.min()), float(crop.max()))
