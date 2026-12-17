# Moon elevation data for Chrono::Planet

Elevation models used by the Moon preset (`chrono_planet/planets/moon/ChMoon.h`),
selected by name from the preset's catalog (the `ChMoon::DEM_...` constants), in code or in a terrain file such as
`apollo17.json` and `mons_mouton.json` here. The files are not in the repository: the preset downloads one here, or to
this directory's copy in a build or install tree, when it is first used. `ChDemCatalog::Fetch` does it ahead of time.

| Name | File | Resolution | Role | Download |
|---|---|---|---|---|
| `global_low_res` | `ldem_4_global.tif` | 4 px/deg (~7.6 km), global | base | 2 MB |
| `global_medium_res` | `ldem_16_global.tif` | 16 px/deg (~1.9 km), global | base | 28 MB |
| `global` | `ldem_64_fixed.tif` | 64 px/deg (~474 m), global | base | 531 MB |
| `apollo17_sldem2015` | `sldem2015_apollo17.tif` | 512 px/deg (~59 m), 4 x 4 deg around the Apollo 17 site | overlay | 6 MB |
| `apollo17_nac_dtm` | `NAC_DTM_APOLLO17.TIF` | 5 m/px, Taurus-Littrow (19.39-21.30 N, 29.91-31.66 E), equirectangular | overlay | 463 MB |
| `south_pole` | `lola_south_pole_320m.tif` | 320 m/px, 80 S to the pole, polar stereographic | overlay | 13 MB |
| `mons_mouton` | `lola_mons_mouton_20m.tif` | 20 m/px, 40 x 40 km near the south pole, polar stereographic | overlay | 13 MB |

All are public domain, in meters above the 1737.4 km reference sphere. `planets/moon/ChMoon.cpp` has the addresses
and what is done to each:

- The global models are the LOLA grids (LRO's Lunar Orbiter Laser Altimeter) of NASA's
  [CGI Moon Kit](https://svs.gsfc.nasa.gov/4720).
- `apollo17_sldem2015` is a window of SLDEM2015 (LOLA and SELENE Terrain Camera, Barker et al. 2016), which the USGS
  has as one file for 60 S to 60 N. LOLA's own grids are as fine, but near the equator its tracks lie up to a
  kilometer apart and the ground between them is interpolated: under a low Sun it is striped.
- `apollo17_nac_dtm` is the LROC NAC stereo DTM of the site, as released.
- The polar models are windows of LOLA's south polar grid at 20 m/px ([PGDA product
  90](https://pgda.gsfc.nasa.gov/products/90); Barker et al., 2023, Planet. Sci. J. 4, 183,
  https://doi.org/10.3847/PSJ/acf3e1). Toward the pole LOLA's tracks draw together, and these grids are as fine as
  their pixels say: over Mons Mouton the product's own map of effective resolution has a median of 21 m.

`mons_mouton.json` is a level spot near the top of Mons Mouton, the mountain NASA chose for the VIPER rover, at
35.765 E, 84.976 S and 6.5 km up. Planet demos take it as their argument. The Sun stands at most 6.6 degrees over that
horizon, which the demos that draw with VSG keep to.

## Elsewhere on the Moon

Away from these sites there is only the global model. Craters and swells too small for it are made up (`ChMoon`'s
filters), and none that it shows already: each model says how fine it is, and the filters go by that at every place. To
work at another site:

- Within 60 degrees of the equator (SLDEM2015, about 59 m) or south of 80 S (LOLA, 20 m), add a window around the
  site to the catalog, here around Tycho and Shackleton:

      ChMoon moon;
      moon.GetDems().Add(ChMoon::SiteDem("tycho", -11.4, -43.3));
      moon.GetDems().Add(ChMoon::SiteDem("shackleton", 129.8, -89.67, 0.7));
      auto surface = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_SOUTH_POLE, "shackleton"});

- Elsewhere, give an entry of your own a `download` (`ChDemEntry`): a `ChRasterDownload` cuts a window from any raster on
  the web, with the options of `gdal_translate`. The module places a value at its pixel's corner, so an area-registered
  raster wants its window moved half a pixel right and down with `-a_ullr`.
- If a grid was interpolated between measurements farther apart than its pixels, as LOLA's are near the equator, give
  the true spacing (`ChGeoTiffSource::resolution_m`, or `"Resolution"` in a terrain file). Otherwise its pixels are taken
  at their word, and craters it does not have are left out.

## Artemis II

`artemis2_flyby.csv` is Orion's path past the Moon on 6 April 2026, every five
minutes, with the place under the Sun, for `demo_PLANET_ArtemisFlyby`. It comes
from [JPL Horizons](https://ssd.jpl.nasa.gov/horizons/): an observer table of the
Moon (301) seen from the spacecraft (-1024), with the sub-observer point, the
sub-solar point and the range.

## Color

`lroc_color.jpg` is the ground image of the Moon preset (`ChMoon::GetGroundImage`):
the color of the whole Moon, from 180 deg W to 180 deg E and 90 deg N to 90 deg S.
`make_lroc_color.py` makes it from `lroc_color_poles_4k.tif` of the
[CGI Moon Kit](https://svs.gsfc.nasa.gov/4720) (NASA's Scientific Visualization
Studio, from LROC Wide Angle Camera mosaics, public domain), with the maria
lightened and the colors toned down:

    python3 make_lroc_color.py lroc_color_poles_4k.tif lroc_color.jpg
