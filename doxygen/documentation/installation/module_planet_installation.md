Install the PLANET module {#module_planet_installation}
==========================

[TOC]

Chrono::Planet is an optional module that provides planetary terrain for any
body from GeoTIFF digital elevation models: a stack of DEMs sampled at any
longitude, latitude and level of detail, procedural crater, rock and roughness
layers below the DEM resolution, and a quadtree of terrain tiles that streams
around a moving viewpoint. Nothing in the core is tied to a particular body;
a preset for the Moon lives under `chrono_planet/planets`.
Chrono::Vehicle builds two terrain models on it: `PlanetTerrain` (a rigid
collision patch that follows the vehicle) and `PlanetSCMTerrain` (the SCM soil
model over the unbounded surface).

For how to set up a body, its DEMs and its relief, read the
[reference manual](@ref manual_planet).


## Features

- Any spherical body (`chrono::planet::ChPlanetBody`): radius, gravity and the
  geographic coordinate system its DEMs are read in.
- Any raster GDAL can open, geographic or projected, with per-file zoom range,
  band, value scale and offset, radius-to-height conversion and nodata
  handling (`chrono::planet::ChGeoTiffStack`). Several DEMs blend by zoom range
  and feather where one overlays another.
- A deterministic surface (`chrono::planet::ChPlanetSurface`) shared by physics
  and rendering, so wheels and pixels ride one height field.
- Filter chains that transform the sampled heights: procedural relief layers
  (craters, boulders and micro-roughness with configurable size
  distributions), scale, clamp, function and regional filters, preset chains
  per body, and user-defined filters and samplers.
- A local east-north-up frame at a landing site (`chrono::planet::ChSiteFrame`).
- A quadtree of tiles (`chrono::planet::ChPlanetQuadtree`) with a prefetch
  worker and a tile mesh builder, ready for a rendering back end.


## Requirements

- To **build** this module you need:
    - the [GDAL](https://gdal.org) library and headers (any 3.x)
    - optionally OpenMP, which the grid loops use when Chrono is built with it

- To **run** applications based on this module you need:
    - the GDAL shared library
    - optionally, GeoTIFF elevation models. Without any, a surface is its
      procedural relief alone, which is enough for the demos.

Projects that link against an installed Chrono::Planet need the GDAL library
but not its headers: the public headers do not include GDAL.


## Building instructions

1. Install GDAL (on Ubuntu, `libgdal-dev`).

2. Repeat the instructions for the [full installation](@ref tutorial_install_chrono)

3. During CMake configuration, set `CH_ENABLE_MODULE_PLANET` to 'on'.
   CMake's own FindGDAL locates the library; set `GDAL_DIR` or `GDAL_ROOT`
   if it is not in a default location.

4. Optional settings:
    - `CH_PLANET_SIMD` selects the instruction set for the terrain grid loops
      (`off`, the default, the compiler's baseline; `avx2`, on x86-64 only; or
      `native`). Contraction is always off so every build produces the same
      heights.

5. Press 'Generate' and build as usual.

To use the vehicle terrains, also enable `CH_ENABLE_MODULE_VEHICLE`.

To draw the quadtree terrain, also enable `CH_ENABLE_MODULE_VSG`: this adds
the `Chrono_planet_vsg` library with `ChPlanetVisualizationVSG`, a plugin for
`ChVisualSystemVSG` that streams the tiles around the camera, and the
visual demos.


## TerrainGen (optional)

To put [TerrainGen](https://github.com/alexmaietta/terraingen) terrains under a
planet surface, download a TerrainGen release for your platform (or build and
install it), and configure Chrono with

- `CH_PLANET_ENABLE_TERRAINGEN=ON`
- `terraingen_DIR=<TerrainGen>/lib/cmake/terraingen`

This builds the `Chrono_planet_terraingen` library and its unit tests, and lets
the planet demos read terrain files that name a TerrainGen terrain. The
adapters are written against TerrainGen 0.3.0, whose API is not yet stable.

## Elevation data

Elevation models are not part of the Chrono repository. The Moon and Earth presets
know where theirs come from, and download one to the data directory (of the build or
install tree) when it is first used, a few megabytes for most. This needs a GDAL
built with curl, as its packages usually are, and permission to write to that directory.

For a machine that will be offline, run a demo or call `ChDemCatalog::Fetch` while it is online,
or copy the files from another machine:

~~~{.cpp}
ChMoon().GetDems().Fetch(ChMoon::DEM_MONS_MOUTON);
~~~

To share them among build trees, keep them in `data/planet` of the source tree, where
git ignores them and CMake copies them to each build. See `data/planet/moon/README.md`
for the models. Any other DEM can be passed on a demo's command line instead.


## Using it from your own project

Build and install Chrono with the module enabled, then in your project's
`CMakeLists.txt` request the component, as in `template_project`:

~~~{.cmake}
find_package(Chrono COMPONENTS Planet Vehicle CONFIG)
target_link_libraries(myapp ${CHRONO_TARGETS})
~~~

`Chrono_DIR` can point to either the Chrono build tree or the install tree.
Your own body presets belong in your project; `planets/moon/ChMoon.cpp` is the
template to copy.


## How to use it

- Read the [reference manual](@ref manual_planet).
- Look at the [API section](group__planet__module.html) of this module for documentation about classes and functions.
- Look at the C++ source of [demos](@ref tutorial_root) to learn how to use the functions of this module.

All demos run on the Moon preset. GeoTIFF paths on the command line form the
DEM stack for both physics and rendering. With none, they use the models
`GLOBAL_LOW_RES` and `APOLLO17_SLDEM2015`. A terrain file
takes a demo to another site: `data/planet/moon/mons_mouton.json` to a mountain
near the Moon's south pole.

Headless (only `CH_ENABLE_MODULE_PLANET` and `CH_ENABLE_MODULE_VEHICLE`):

- `demo_VEH_PlanetTerrain`: a rigid body settles on a `PlanetTerrain` patch
  that follows it, then a wheel sinks into a `PlanetSCMTerrain`.
- `demo_PLANET_Surface`: a survey of the surface around a landing site. It
  breaks the elevation into its DEM and relief-layer terms across levels of
  detail, samples an elevation grid in the site frame (relief and slope
  statistics, written as CSV and as a Wavefront OBJ), lists the procedural
  boulders by size class, checks the site frame, and streams the quadtree to
  the site to show that its finest mesh and the physics surface agree.

With `CH_ENABLE_MODULE_VSG` (all in `src/demos/planet`). Each shows a "Planet
terrain" panel with a wireframe checkbox and tile counts:

- `demo_PLANET_TerrainVSG`: the minimal setup, a ball dropped onto a
  `PlanetTerrain` patch with the quadtree tiles streamed around the camera.
- `demo_PLANET_Flyover`: a scripted camera descends from a few kilometers up
  onto the site and circles it, with an overlay of the quadtree state. Pass
  `--wireframe` to watch the level of detail change.
- `demo_PLANET_ArtemisFlyby`: the Moon's far south as the crew of Artemis II saw
  it on 6 April 2026, along Orion's path and under the Sun of that day. It stops
  at three of their photographs, named in the overlay, with the same lens and
  aim; `--photo 1` to `--photo 3` stays at one. Orion saw no farther than about
  80 degrees south. It uses the 64 px/deg global model if that is in the data directory.
- `demo_PLANET_Viper_Rigid`: the VIPER rover drives an S-curve over a
  `PlanetTerrain` patch that is rebuilt as it moves, through a field of
  procedural boulders spawned around it as fixed collision bodies. The overlay
  shows the rover's longitude, latitude and elevation on the planet.
- `demo_PLANET_Viper_SCM`: the same rover on `PlanetSCMTerrain`, with its ruts
  drawn in the terrain tiles through a `ChDeformationFilter` and colored by
  depth, the SCM
  prefetch worker fed the rover's heading, per-wheel sinkage and soil forces in
  the overlay and in a CSV file, and a periodic rut summary. Pass
  `--bulldozing` to enable soil displacement.
- `demo_PLANET_Mars_Curiosity`: the Curiosity rover on the Mars preset's
  cratered, rocky ground under Mars gravity, on a rigid patch that follows it.
  Pass a JSON terrain file or elevation rasters to drive on real terrain.
- `demo_PLANET_Earth_HMMWV` (also needs `CH_ENABLE_MODULE_VEHICLE_MODELS`): an
  HMMWV at the Mars Desert Research Station in Utah, on the USGS
  elevation model of the site under an aerial image of it, as the terrain file
  `data/planet/earth/mdrs.json` describes. It drives itself on a slow weave;
  `--keyboard` hands it to you, and `--procedural` uses the Earth preset's
  rolling country instead.
- `demo_PLANET_WheeledVehicle` (also needs `CH_ENABLE_MODULE_VEHICLE_MODELS`):
  an HMMWV with rigid tires driven from the keyboard under lunar gravity, using
  the standard Chrono::Vehicle visual system with the terrain plugin attached.
  This shows a `PlanetTerrain` used like any other `ChTerrain`.

The rover and vehicle demos put the surface's rocks in front of the wheels with
`ChRockBodies`, which makes Chrono bodies of them as the vehicle comes near.
