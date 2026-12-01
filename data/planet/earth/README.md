# Earth elevation data for Chrono::Planet

Elevation models used by the Earth preset (`chrono_planet/planets/earth/ChEarth.h`), selected by name from the
preset's catalog, in code or in a terrain file such as `mdrs.json` here.

| Name | File | Resolution | Extent | Shipped |
|---|---|---|---|---|
| `mdrs` | `mdrs_3dep_10m.tif` | 1/3 arc-second (about 10 m) | 110.857 W to 110.727 W, 38.357 N to 38.457 N: 11 km around the Mars Desert Research Station near Hanksville, Utah | yes (3 MB) |

`mdrs_3dep_10m.tif` is a crop of the USGS 3D Elevation Program 1/3 arc-second tile `USGS_13_n39w111.tif` (U.S.
Geological Survey, public domain): float32 heights in meters (NAVD88) on NAD83 longitude and latitude, nodata
-999999. It was cut with

    gdal_translate -projwin -110.857 38.4565 -110.727 38.3565 -co COMPRESS=DEFLATE -co PREDICTOR=3 -co TILED=YES \
        /vsicurl/https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current/n39w111/USGS_13_n39w111.tif \
        mdrs_3dep_10m.tif

`mdrs_naip_3m.jpg` (3 MB) is an aerial image of the same rectangle, 4000 x 3077 pixels (about 3 m), north up and
evenly spaced in longitude and latitude: National Agriculture Imagery Program orthoimagery (USDA and USGS, public
domain), exported from The National Map's `USGSNAIPImagery` image service with the rectangle above as `bbox`,
`bboxSR=4326`, `imageSR=4326`, `size=4000,3077`, `bandIds=0,1,2` and `format=jpg`. `mdrs.json` names it under
"Imagery", for a renderer to drape over the terrain.

The module models Earth as a sphere of its mean radius and reads the heights as heights above that sphere, so
positions are right to the few hundred meters by which the sphere and the ellipsoid differ in latitude, and the
shape of the ground is unaffected.

`mdrs.json` describes the site as a terrain: this model, level ground beyond its edge, and procedural relief finer
than the model holds. The level ground is at 1300 m, the model's lowest height, and not at its mean (1389 m): with
level ground above the station (1373 m) beyond the model, the VSG view from the station showed a sheet of ground
over the sky. That is a fault in the drawing, not in the data, and is not yet understood. For another place, cut the tile that covers it from 3DEP (United States) or use SRTM or
Copernicus (worldwide), and pass the raster to `ChEarth::CreateSurface` or name it in a terrain file.
