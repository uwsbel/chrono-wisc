# Earth elevation data for Chrono::Planet

`ChEarth::MdrsDem` (`chrono_planet/planets/earth/ChEarth.h`) is `mdrs_3dep_10m.tif`: 1/3 arc-second (about 10 m) per
pixel, 110.857 W to 110.727 W and 38.357 N to 38.457 N, 11 km around the Mars Desert Research Station near Hanksville,
Utah (4 MB).

The file is not in the repository. It is cut, when first used, out of the USGS 3D Elevation Program's 1/3 arc-second tile
`USGS_13_n39w111.tif` (U.S. Geological Survey, public domain): float32 heights in meters (NAVD88) on NAD83 longitude and
latitude, nodata -999999.

`mdrs_naip_3m.jpg` (3 MB) is an aerial image of the same rectangle, 4000 x 3077 pixels (about 3 m), north up and
evenly spaced in longitude and latitude: National Agriculture Imagery Program orthoimagery (USDA and USGS, public
domain), exported from The National Map's `USGSNAIPImagery` image service with the rectangle above as `bbox`,
`bboxSR=4326`, `imageSR=4326`, `size=4000,3077`, `bandIds=0,1,2` and `format=jpg`. `ChEarth::CreateMdrsPainter`
drapes it over the ground.

The module models Earth as a sphere of its mean radius and reads the heights as heights above that sphere, so
positions are right to the few hundred meters by which the sphere and the ellipsoid differ in latitude, and the
shape of the ground is unaffected.

For another place, cut the tile that covers it from 3DEP (United States) or use SRTM or Copernicus (worldwide), and give
the raster to `ChEarth::CreateSurface`.
