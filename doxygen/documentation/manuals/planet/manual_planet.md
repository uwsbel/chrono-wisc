Chrono::Planet Reference Manual {#manual_planet}
=================================

[TOC]

* [Install and build Chrono::Planet](@ref module_planet_installation)
* [API reference](group__planet__module.html)

Chrono::Planet turns elevation data and procedural relief into terrain on a
spherical body, for physics (through Chrono::Vehicle's `PlanetTerrain` and
`PlanetSCMTerrain`) and for rendering (through a level-of-detail quadtree).
The module has no built-in body. You describe the body, point it at your
DEMs and choose its relief; a preset for the Moon is provided as a
ready-made example of doing exactly that.


# Concepts {#planet_concepts}

| Class | Role |
|---|---|
| `ChPlanetBody` | Name, reference radius, surface gravity and geographic coordinate system of a body. |
| `ChPlanetPreset` | A ready-made planet: body, fallback, relief and a catalog of elevation models. `ChMoon` is one. |
| `ChPlanetSurface` | The terrain: a sampler, a fallback where it has no data, and a filter chain. |
| `ChElevationSampler` | A sampler: anything that answers height at a longitude and latitude, as sampled at a spacing. |
| `ChGeoTiffStack` | The usual sampler: GDAL rasters, base rasters with overlays laid over them. |
| `ChSamplerChain` | Several samplers in order; the first with data answers. |
| `ChSurfaceFilter` | A filter: maps the height so far at a point to a new height. |
| `ChFilterChain` | Filters applied in order; itself a filter, so chains nest. |
| `ChReliefLayer` | Procedural relief (craters, rocks, roughness): a filter that adds height. |
| `ChDeformationFilter` | Height changes set at run time, such as soil ruts, reported to the renderer. |
| `ChLevelOfDetail` | What a zoom means: root tile size and vertex spacing per zoom. |
| `ChSiteFrame` | Local east-north-up Cartesian frame at a site, for a Chrono system. |
| `ChPlanetQuadtree` | Streams terrain tiles from a surface around a moving camera. |

Every height in the module is in meters above the body's reference sphere, and
every longitude and latitude is on that sphere. The height at a point is

    height = filter chain( sampler height, or the fallback's where the sampler has no data )

All of these are pure functions of longitude, latitude and level of detail.
That is what lets a physics terrain and a renderer built on the same surface
agree to the millimeter, at the same zoom, without sharing any state.

**Zoom and spacing.** A *zoom* is a quadtree level: 0 is a root tile (15
degrees by default), and each level halves the tile. The root tile size must
divide 180 degrees, so that whole tiles cover the body (`ChLevelOfDetail`
throws otherwise). Filters see a *spacing*: relief features too small
to be resolved at that ground spacing fade out, so a coarse tile and a fine
tile show consistent terrain. Physics queries use the surface's fixed zoom
(`SetZoom`, 15 by default, about 0.2 m on the Moon), whose spacing equals the
vertex spacing of the renderer's mesh at that level. A mesh drawn at a finer
zoom than that shows relief the physics terrain does not have: to make the two
agree under a rover, set the surface's zoom to the quadtree's finest
(`ChPlanetQuadtree::SetMaxZoom`).


# Setting up a body {#planet_new_body}

The steps below build a surface for any body. The Moon preset,
`chrono_planet/planets/moon/ChMoon.cpp`, follows the same steps and is the
template to copy for a body of your own, in your own project.

**1. Describe the body.**

~~~{.cpp}
using namespace chrono::planet;
ChPlanetBody body("Europa", 1560800.0, 1.315);  // name, mean radius (m), gravity (m/s^2)
~~~

Bodies are spheres. For a flattened body such as Mars or the Earth, use the
mean radius; elevations referenced to an ellipsoid or a geoid then differ from
heights above the sphere by up to a few kilometers, which `ChGeoTiffSource::offset`
can absorb for a local site.

Projected DEMs are transformed into the body's geographic coordinate system.
By default it is a sphere of the body's radius, which suits most planetary
products. Set another with `SetGeographicSRS`, which takes WKT, a PROJ string
or an authority code such as `IAU_2015:30100` when your PROJ database has it.

**2. Add elevation data.**

~~~{.cpp}
auto rasters = chrono_types::make_shared<ChGeoTiffStack>(body);
rasters->AddSource({"europa_global.tif"});        // base: the ground itself, here a whole-body DEM
rasters->AddSource({"europa_site.tif", true});    // overlay: a regional DEM laid over the base
auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
surface->SetSampler(rasters);
~~~

A raster is a *base* unless it says otherwise: the ground itself. With several
bases, the spacing a query samples at picks one: the coarsest whose pixels are
no larger than that spacing, or the finest if none is that fine, so a coarse
global model serves distant tiles and a finer one the nearer. A raster with
`overlay` set is an *overlay*: wherever a query meets it, it is laid over the base, in
the order the overlays were added (add the coarser first), and it fades into
what is under it over `ChGeoTiffSource::feather_m` of ground (500 m by
default) at its edges and holes. Which overlays a point gets depends on where it
is and not on the spacing asked, so coarse and fine tiles meet on one ground.
`AddSource` throws `std::runtime_error` with the reason if a file cannot be
used. A height map held in memory (`ChRasterData`: a grid of values and where
its pixels are) is added the same way and blends like a file.

Rasters are read through GDAL, so GeoTIFF, PDS, ISIS cubes and the other GDAL
formats all work. `ChGeoTiffSource` describes how to read the values:

| Field | Default | Use |
|---|---|---|
| `path` | | File, absolute or relative to the working directory. |
| `overlay` | false | A base raster, or an overlay laid over the base. |
| `feather_m` | 500 | Ground distance over which an overlay fades at its edges and holes. |
| `band` | 1 | Band holding the elevations. |
| `scale`, `offset` | 1, 0 | Convert stored values to meters, for example `scale = 1000` for kilometers. |
| `values_are_radii` | false | Values are distances from the body center; the radius is subtracted. |
| `use_band_scale_offset` | true | Apply the band's own scale/offset metadata first. |
| `nodata` | from file | Override the band's nodata value. |
| `min_valid` | -30000 | Heights below this are treated as nodata. |

Longitudes may run from -180 to 180 or from 0 to 360. A raster with no
coordinate system is read as longitude/latitude on the body. A raster whose
datum radius differs from the body's by more than 1% prints a warning, since
that usually means data from another body or values in the wrong units.

To combine a GeoTIFF stack with samplers of your own, put them in a
`ChSamplerChain` and install it with `ChPlanetSurface::SetSampler`: the first
sampler with data at a point answers.

**3. Choose a fallback.** Where the sampler has no data, the surface uses its
fallback, or 0 m if none is set. `ChNoiseElevation` adds gentle noise so the
ground is never perfectly flat; `ChElevationFunction` wraps any function of
longitude and latitude.

~~~{.cpp}
surface->SetFallback(chrono_types::make_shared<ChNoiseElevation>(1.0, 0.1));  // 1 m, 0.1 cells/degree
~~~

**4. Build the filter chain.** The sampled height passes through the
surface's filter chain, first filter to last. DEMs rarely resolve the
meter-scale features a wheel feels, so the usual chain starts with relief
layers, which add them procedurally. Every layer's default parameters describe
*no* relief, so nothing appears until you configure it:

~~~{.cpp}
ChCraterLayer::Params craters = ChMoon::CraterParams();  // start from a calibrated set
craters.complex_diameter_km = 15.0 * ChMoon::kGravity / body.GetSurfaceGravity();  // ~1/g scaling
surface->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, craters));

ChRockLayer::Params rocks;
rocks.coverage = 0.03;  // Golombek-Rapp k: fraction of the ground covered by rocks
surface->AddFilter(chrono_types::make_shared<ChRockLayer>(body, rocks));
~~~

| Layer | What it adds | Key parameters |
|---|---|---|
| `ChBaseReliefLayer` | Broad swell over the whole body | `frequency`, `amplitude` |
| `ChCraterLayer` | Impact craters with rims, ejecta and central peaks | size classes with densities or a size-frequency distribution, depth and rim laws, simple-to-complex transition, central peak ratios |
| `ChRockLayer` | The regolith beds boulders sit in; `Query` returns the boulders | `coverage` (k), Golombek-Rapp `qa`, `qb`, size bins, bed size, `min_bury`, `max_tilt` |
| `ChRoughnessLayer` | Multi-octave micro-roughness, clods and pits | `slope_rms`, `fine_boost`, wavelengths |

Other filters reshape the terrain:

| Filter | Effect |
|---|---|
| `ChScaleFilter` | `height * scale + offset`: vertical exaggeration or a datum shift |
| `ChClampFilter` | Clamp heights to a range |
| `ChFunctionFilter` | Any function of longitude, latitude, spacing and height |
| `ChRegionFilter` | Apply another filter only inside a longitude/latitude box, feathered at its edges |
| `ChFilterChain` | A sub-chain, for example a preset chain inside your own |

~~~{.cpp}
// Start from the Moon's calibrated chain, then flatten a landing pad and exaggerate the result.
auto chain = ChMoon().CreateFilterChain();
auto flat = chrono_types::make_shared<ChFunctionFilter>([](double, double, double, double) { return -2230.0; });
chain->AddFilter(chrono_types::make_shared<ChRegionFilter>(flat, 30.74, 20.18, 30.76, 20.20, 0.005));
chain->AddFilter(chrono_types::make_shared<ChScaleFilter>(2.0));
surface->SetFilterChain(chain);
~~~

`GetFilterChain()` returns the surface's chain for editing in place
(`AddFilter`, `InsertFilter`, `RemoveFilter`), and `FindFilter<T>()` finds a
filter by type, searching nested chains.

Sizes are in meters and kilometers, not degrees, so the same parameters give
features of the same physical size on any body. Each layer has a `seed` that
varies its realization without changing its statistics. Layer parameters are
validated on construction and throw `std::invalid_argument` if inconsistent.

**5. Place a site and build the terrain.**

~~~{.cpp}
ChSiteFrame site = surface->MakeSiteFrame(lon, lat);  // origin on the surface
sys.SetGravitationalAcceleration(ChVector3d(0, 0, -body.GetSurfaceGravity()));
vehicle::PlanetTerrain terrain(&sys, surface, site);
terrain.Initialize();

auto quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface, 10);
auto vis_planet = chrono_types::make_shared<ChPlanetVisualizationVSG>(quadtree, site);  // with a "Planet terrain" panel
~~~

Configure the surface fully before sharing it: queries are thread-safe,
configuration is not.

A site frame is flat: positions are meters east and north of the origin on a
plane, and gravity is constant along -z. That suits the few kilometers a
surface simulation covers, and no more. The plane leaves the sphere by
d^2 / 2R at a distance d from the origin: on the Moon 0.3 m at 1 km and 7 m at
5 km. The planet is large in what is drawn, not in what the dynamics see.

When a tile splits into finer ones, and when those merge back, is decided by a
`ChLodCriterion` set with `ChPlanetQuadtree::SetLodCriterion`:

| Rule | A tile splits when |
|---|---|
| `ChScreenSpaceLod` | its vertices would be more than a number of pixels apart on screen (the default: 20) |
| `ChDistanceLod` | the camera comes within a number of tile widths of it |
| `ChReliefLod` | the relief it holds would cover more than a number of pixels on screen |
| `ChRegionLod` | it overlaps a longitude/latitude rectangle, down to a level, wherever the camera is |
| `ChMultiViewLod` | another rule would split it as seen from the camera or from any of several other viewpoints |
| `ChAnyLod`, `ChAllLod` | any, or all, of several rules would split it |

~~~{.cpp}
// What the camera needs, and the landing site kept at zoom 14 from wherever it is seen.
quadtree->SetLodCriterion(chrono_types::make_shared<ChAnyLod>(std::vector<std::shared_ptr<const ChLodCriterion>>{
    chrono_types::make_shared<ChScreenSpaceLod>(fov, window_height, 20.0),
    chrono_types::make_shared<ChRegionLod>(30.74, 20.18, 30.76, 20.20, 14)}));
~~~

The default rule counts pixels of a 1080-pixel-tall view with a 45 degree
field of view until a renderer says otherwise with
`ChPlanetQuadtree::SetViewport`. `ChPlanetVisualizationVSG` does, from its
window and camera, each time they change, so the detail on screen holds when
the window is resized; `SetLodPixels` on the plugin sets the pixel count, and
`SetLodFromWindow(false)` stops it. A rule set with `SetLodCriterion` is never
replaced. Derive from `ChLodCriterion` for a rule of your own: it is told the
tile's level, extent, vertex spacing, elevation range and distance from the
viewpoint. Whatever the rule, the quadtree does not refine tiles below the
camera's horizon, nor past its maximum zoom. Call `Update` with the camera position
whenever the view should follow it; splits are complete when it returns.


# Run-time deformation {#planet_deformation}

Filters are normally fixed for the whole run, so physics and rendering can
evaluate them independently. A `ChDeformationFilter` is the exception: it holds
height changes on a grid in a site frame, set while the simulation runs, and it
reports each change so the quadtree rebuilds the tiles fine enough to show it.
Coarse tiles never see it: the changes fade out between two and four grid
spacings of mesh resolution (`SetFadeSpacings`).

Keep it out of the surface physics samples. A soil model takes its undisturbed
ground from the surface, and would count its own ruts twice. Instead, draw a
*view* of the surface: `CreateView` returns a surface that shares the physics
surface's samplers and runs its chain followed by extra filters.

~~~{.cpp}
vehicle::PlanetSCMTerrain terrain(&sys, surface, site);          // SCM samples the undisturbed surface
terrain.Initialize(params, wheels);
auto ruts = terrain.MakeDeformationFilter();                       // site frame and grid of the SCM terrain
auto quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface->CreateView(ruts), 10);

while (vis->Run()) {
    terrain.PublishDeformation();  // copy the current sinkage into the filter
    vis->Render();                 // the quadtree rebuilds the tiles the ruts touch
    ...
}
~~~

Ruts are usually only a few centimeters deep, which uniform shading hardly
shows. `ChPlanetVisualizationVSG::SetDeformationColoring(ruts, 0.05)` colors
the drawn terrain by depth, like SCM's sinkage plot, and adds a checkbox for it
to the plugin's panel.

Any filter can take part: override `ChSurfaceFilter::GetChanges` to report the
region a change touched. `ChPlanetQuadtree::Invalidate` rebuilds a region on
demand for changes made outside the chain.


# CRM soil under a rover {#planet_crm}

With Chrono::FSI, `vehicle::PlanetCRMWindow` runs CRM soil (SPH continuum
soil) in a window of the site that follows a rover, over the terrain the rest
of the scene draws. The window is seeded from the ground's heights
(`vehicle::PlanetCRMTerrain::ConstructFromHeight`); when the rover nears its
edge, a new window is seeded ahead of it, and the soil of the old one where the
two overlap is carried over as it is, particles with their stress, so the rover
does not sink into fresh soil. The wheels, added with `AddWheel`, stamp their
footprints as ruts into a `ChDeformationFilter`, and `Publish` writes them, with
the berms of soil the wheels push up beside them, so the drawn terrain and the
sensors see them. `MeasureEjecta` reports the soil thrown into free flight at
each wheel, for a `vehicle::ChDustField`.

~~~{.cpp}
PlanetCRMWindow soil(sys, surface, site, ruts, spacing, [&](PlanetCRMTerrain& crm) {
    crm.SetCrmSPH(soil_properties);
    crm.SetSPHParameters(sph_parameters);
    for (auto& wheel : wheels)
        crm.AddRigidBody(wheel, wheel_geometry, true);
    crm.SetActiveDomain(ChVector3d(0.5, 0.5, 0.5));
});
soil.SetWindow(5.0, 3.5, 0.25, 1.3);  // length, width, depth, margin (m)
for (auto& wheel : wheels)
    soil.AddWheel(wheel, wheel_radius, wheel_width);
soil.Initialize(chassis);

while (...) {
    soil.Advance(step);           // moves the window when the rover nears its edge
    if (render)
        soil.Publish();           // ruts and berms into the deformation filter
}
~~~

Where other ground takes over part of the site, `ChPlanetVisualMesh::AddHole`,
`ChPlanetVisualizationVSG::AddHole` and `vehicle::PlanetTerrain::AddHole` leave
a rectangle out of the drawn tiles and the collision patch, cutting the faces
that cross its edges along them.

See `demo_PLANET_Viper_CRM` (VSG), and, through Chrono::Sensor with the Hapke
BRDF, `demo_PLANET_Viper_CRM_Sensor`, `demo_PLANET_Viper_CRM_HillClimb` (up a
slope, until the wheels slip and dig in) and
`demo_PLANET_Viper_CRM_CraterFording` (through a small crater). CRM soil is far
slower than real time: at 0.03 m spacing with two cameras, about 0.05x.


# Module layout {#planet_layout}

Each folder of `src/chrono_planet` holds one concern:

| Folder | Concern |
|---|---|
| `core/` | Internal helpers: one header of shared math and lattice hashing, and Perlin noise |
| `samplers/` | The sampler interface and generic samplers |
| `dem/` | GeoTIFF stacks (GDAL stays inside this folder's sources) |
| `filters/` | The filter interface, filter chains, general filters, deformation |
| (top level) | The body, site frame, level-of-detail schedule, geographic grid, and the surface |
| `procedural/` | Relief layers and their internal field helpers |
| `geometry/` | Rock shape meshes, for rendering and collision |
| `lod/` | The quadtree and tile mesh building; `ChPlanetQuadtree.h` and `ChTileMesh.h` are its public face |
| `planets/` | Preset planets, built only on the public API: the base class `ChPlanetPreset` and the Moon (`moon/ChMoon.h`) |
| `visualization/` | The VSG plugins (terrain, and meshes that change from frame to frame), in their own library |

`core/` depends on nothing else in the module. `samplers/` and `filters/` hold
interfaces, with the body, site frame and grid of the top level as their
vocabulary; `dem/` implements a sampler. The surface, at the top level, puts
them together: it includes `samplers/` and `filters/` and names no
implementation of either. `procedural/` and `geometry/` implement filters and never
include the surface; `lod/`, `planets/` and `visualization/` are built on it.

The terrain model never includes rendering code: the surface knows zoom
levels only through `ChLevelOfDetail`.

Only public headers are installed. `core/`, the tile building behind
`ChPlanetQuadtree`, `GeoTIFFLoader.h` and `FieldGrid.h` are internal to the
library.

Physics terrains built on a surface (`PlanetTerrain`, `PlanetSCMTerrain`,
`PlanetCRMWindow`) live in Chrono::Vehicle, next to the terrains they derive
from, as `CRMTerrain` does for Chrono::FSI. The VSG plugins live here, in
`Chrono_planet_vsg`.


## Following an elevation query

For developers changing this repository, start in `ChPlanetSurface.cpp`:

1. `GetElevation` reads the sampler at the spacing asked, uses the fallback if data is
   missing, then applies the filter chain.
2. `GetElevationGrid` follows the same sequence. `SampleElevationGrid` fills
   the grid from the sampler and fills its holes from the fallback;
   `ApplyFilters` then runs the chain, handling longitude wrapping.
3. The renderer can cache `GetStaticElevationGrid` and later call
   `ApplyDynamicFilters`. This is an optimization of the same calculation:
   the split is immediately before the first dynamic filter, and all filters
   after it run again in their original order.

For DEM sampling, `ChGeoTiffStack.cpp` owns source selection, raster
reconstruction and blending. `GetHeight` samples a one-point grid through
`GetHeightGrid`, so both use the same reconstruction. Its private `Impl`
holds GDAL resources; `GeoTIFFLoader` handles reading raster files.
`reconstructGrid` follows three steps: `mapToRaster` converts geographic
coordinates to pixel coordinates, `prepareAxisSamples` prepares the four
cubic B-spline taps for each axis, and `interpolateHeights` runs horizontal
and vertical passes. `AxisSamples` groups pixel indices, weights and validity.
A failed mapping returns `nullopt`; a mapped sample without usable data has
zero blend weight. Only the final public height grid represents missing data
as NaN.

`TileMeshBuilder` samples mesh heights (`elevationGrid` in
`lod/TileMeshBuilder.cpp`) before conversion to planet-centered Cartesian
positions, including the optional cache of static heights.

Users linking Chrono from an external project need only the public surface
and sampler APIs above; the caching and GDAL implementation stay internal.


## On-demand sampling

Tiles are built when `ChPlanetQuadtree::Update` needs them; there is no
background prefetch queue or camera extrapolation. A split is fully built
before the update returns. This simplifies ownership and shutdown, but
entering detailed terrain can make an update take longer. SCM likewise samples
previously unseen nodes on demand and retains its height cache.


# Extending the module {#planet_extending}

**Your own sampler.** Derive from `ChElevationSampler` and implement
`GetHeight(lon, lat, spacing)`, returning `std::nullopt` where you have no data.
The spacing is the angle on the body, in degrees, the query samples at: use it to pick among resolutions if you
hold several, and ignore it otherwise. A sampler never sees a quadtree zoom.
Override `GetHeightGrid` if you can evaluate a whole grid faster than point by
point; it marks samples with no data as NaN. Install it with `ChPlanetSurface::SetSampler`, add it to a
`ChSamplerChain`, or use it as the fallback.

**Your own filter.** Derive from `ChSurfaceFilter` and implement
`Apply(lon, lat, spacing, height)`, returning the new height. It must be
deterministic and thread-safe. Override `ApplyGrid` for speed; it must match
`Apply` to rounding. For a filter that only adds height, derive from
`ChReliefLayer` instead.

**Your own relief layer.** Derive from `ChReliefLayer` and implement
`GetHeight(lon, lat, spacing)`. It must be deterministic and thread-safe, and
should fade out features smaller than a few `spacing`s. Override `AddToGrid`
for speed; it must match `GetHeight` to rounding.

**Finding filters.** `ChPlanetSurface::FindFilter<T>()` returns the first
filter of a type, looking inside chains and filters that wrap others (a filter
of your own that wraps others lists them in `GetChildren`). Ask for an
interface where there is one: `FindFilter<ChRockField>()` finds whatever places
rocks, the module's `ChRockLayer` or a field of your own.

**Your own rocks.** Derive from `ChRockField` to place rocks your own way, and
add shapes to a `ChRockShapeLibrary` (start from a copy of
`ChRockShapeLibrary::GetDefault()`, or from an empty one) to give them meshes of
your own. Derive from `ChRockEnrichment` to make a `ChRockLayer` rockier where
you say, and list it in `ChRockLayer::Params::enrichment`.


# Presets and terrain files {#planet_presets}

**Preset planets.** A preset is an object derived from `ChPlanetPreset`: it
gives the planet's body, the ground where no data covers it, the relief to add,
and a catalog of elevation models by name. `CreateSurface` builds an ordinary
surface from those. Code that should run on any planet takes a
`const ChPlanetPreset&`.

`ChMoon` is the module's preset: radius 1737.4 km, gravity 1.62 m/s^2, crater
classes from 80 km down to 1.25 m with the Pike (1977) lunar depth and rim
laws, a 2% boulder cover, regolith roughness, and meter-scale fallback noise.
Its catalog holds LOLA elevation models, looked up in `data/planet/moon` (see
the README there):

| Name | Model | Role | Shipped |
|---|---|---|---|
| `ChMoon::DEM_GLOBAL_LOW_RES` | global, 4 px/deg (~7.6 km) | base | yes |
| `ChMoon::DEM_GLOBAL` | global, 64 px/deg (~474 m) | base | no, 480 MB |
| `ChMoon::DEM_APOLLO17_LANDING_SITE` | Apollo 17 region, 1024 px/deg (~30 m) | overlay | yes |
| `ChMoon::DEM_APOLLO17_SLDEM2015` | SLDEM2015 around Apollo 17, 512 px/deg (~59 m) | overlay | no, 100 MB |
| `ChMoon::DEM_APOLLO17_NAC_DTM` | LROC NAC DTM of Taurus-Littrow, 5 m/px | overlay | no, 463 MB |

~~~{.cpp}
ChMoon moon;
auto surface = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_LANDING_SITE});
auto no_data = moon.CreateSurface();                                    // fallback and relief only
auto my_data = moon.CreateSurface({ChGeoTiffSource{"my_site.tif"}});         // rasters of your own
moon.AddDem({"my_site", "my_site.tif", true, "a site of mine"});        // or add them to the catalog, here as an overlay
~~~

**Crater counts from the literature.** A crater layer takes either a density
per size class or a `ChSizeFrequency`: the number of craters at least a given
diameter across on a square meter of ground, the form crater counts are
published in. The module has a power law (`ChPowerLawSizeFrequency`; the lunar
equilibrium of Trask is coefficient 10^-1.1 and slope 2), the lunar production
function and chronology of Neukum, Ivanov and Hartmann (2001) for a surface of
a given age (`ChNeukumSizeFrequency`), and the lesser of two
(`ChMinimumSizeFrequency`), which with those two is a surface as it is found.
Derive from `ChSizeFrequency` for another.

~~~{.cpp}
ChCraterLayer::Params craters = ChMoon::CraterParams();
craters.densities.clear();
craters.distribution = chrono_types::make_shared<ChMinimumSizeFrequency>(
    chrono_types::make_shared<ChNeukumSizeFrequency>(3.5),                         // a mare 3.5 Gyr old
    chrono_types::make_shared<ChPowerLawSizeFrequency>(std::pow(10.0, -1.1), 2.0));  // held to equilibrium
~~~

In a terrain file the same is `"Distribution": {"Type": "Minimum",
"Distributions": [{"Type": "Neukum", "Age": 3.5}, {"Type": "Power Law",
"Coefficient": 0.0794, "Slope": 2}]}` in a `Craters` entry. The Moon preset
keeps its own densities.

`ChMars` and `ChEarth` are presets too, with procedural ground. Mars ships no
elevation model. Earth ships one site: `ChEarth::DEM_MDRS`, USGS 3DEP at about
10 m over 11 km around the Mars Desert Research Station in Utah, with the
terrain file `data/planet/earth/mdrs.json`. For other places pass rasters of
your own to `CreateSurface`, or add them with `AddDem`:

| Preset | Body | Ground |
|---|---|---|
| `ChMars` | radius 3389.5 km, gravity 3.721 m/s^2 | craters with Martian depth and rim laws, simple under 7 km; a patchy 8% cover of rocks; regolith roughness |
| `ChEarth` | radius 6371.0 km, gravity 9.80665 m/s^2 | rolling country: swells, hills from 1 km down to 8 m, ground roughness, a scatter of stones; no craters |

The Mars numbers are sourced in `ChMars.cpp`. The Earth relief is not
measured from terrain: its numbers were chosen to give hills a vehicle can
drive.

**A planet of your own.** Derive from `ChPlanetPreset`: implement `GetBody`,
override `CreateFallback` and `CreateFilterChain`, and call `AddDem` in the
constructor for each elevation model. `ChMoon.h` is the example. Register it
with `ChPlanetPreset::Register("Name", ...)` to make it available to terrain
files by name.

**Terrain files.** `ReadSurfaceJSON` (in `ChPlanetTerrainFile.h`) builds a
surface from a JSON file, so a terrain can be changed without recompiling:

~~~{.json}
{
    "Preset": "Moon",
    "Zoom": 15,
    "Sampler": {"Type": "Rasters", "Sources": [{"Dem": "global_low_res"}, {"File": "my_site.tif", "Overlay": true}]},
    "Filters": [{"Type": "Preset"}, {"Type": "Roughness", "Slope RMS": 0.03}]
}
~~~

A file names a preset or gives a `"Body"` (name, radius, gravity). With a
preset, `"Fallback"` and `"Filters"` default to the preset's; giving
`"Filters"` replaces its chain, and `{"Type": "Preset"}` puts that chain back
at that place in the list. File paths are relative to the terrain file. The
module's sampler types are `Rasters`, `Noise`, `Constant` and `Chain`; its
filter types are `Preset`, `Chain`, `Base Relief`, `Craters`, `Rocks`,
`Roughness`, `Scale`, `Clamp` and `Region`. Each takes the parameters of its
class under the same names, capitalized and spaced. A misspelled entry or an
unknown type is an error that names it. `data/planet/moon/apollo17.json` is an
example, and the planet demos take a terrain file as their one argument.

A terrain file can also name an image of the ground from above, for a
renderer to drape over the terrain inside the rectangle it covers:

~~~{.json}
"Imagery": {"File": "site.jpg", "Min Longitude": -110.857, "Min Latitude": 38.3565, "Max Longitude": -110.727, "Max Latitude": 38.4565}
~~~

`ReadGroundImageJSON` reads it into a `ChGroundImage`, and
`ChPlanetVisualizationVSG::SetGroundImage` draws it. The image is north up
with pixels evenly spaced in longitude and latitude, and is one texture over
the whole rectangle, so it is sharp from a distance and soft under the wheels.
It plays no part in the surface or the physics.

To make a type of your own usable in files, register a function that builds it
from its entry:

~~~{.cpp}
ChPlanetTerrainFactory::RegisterFilter("Dunes", [](const rapidjson::Value& entry, const ChPlanetTerrainFactory::Context& context) {
    ChPlanetTerrainFactory::CheckMembers(entry, "filter \"Dunes\"", {"Height"});
    return chrono_types::make_shared<MyDuneLayer>(context.body, entry["Height"].GetDouble());
});
~~~


# TerrainGen terrains {#planet_terraingen}

[TerrainGen](https://github.com/alexmaietta/terraingen) is a separate terrain
generation library (craters with ages and degradation, boulders, dunes, strata,
upscaling of elevation models). Configured with `CH_PLANET_ENABLE_TERRAINGEN`,
the module builds a small library, `Chrono_planet_terraingen`, that puts a
TerrainGen terrain under a planet surface:

| Class | What it is |
|---|---|
| `ChTerrainGenSampler` | A TerrainGen terrain as a `ChElevationSampler`: its source and all its layers are the ground. |
| `ChTerrainGenRocks` | Its boulders as a `ChRockField`, for code that makes bodies of rocks. |
| `RegisterTerrainGenTypes()` | Makes `"Sampler": {"Type": "TerrainGen", "Config": "file.json"}` usable in terrain files. |

~~~{.cpp}
ChMoon moon;
auto surface = chrono_types::make_shared<ChPlanetSurface>(moon.GetBody());
surface->SetSampler(chrono_types::make_shared<ChTerrainGenSampler>(moon.GetBody(), "site_terraingen.json"));
~~~

The TerrainGen configuration must put its terrain on a sphere of the body's
radius (`"body": {"type": "sphere", "radius_m": 1737400}`). Chrono's filters
still apply after it, so a `ChDeformationFilter` gives ruts as on any surface;
leave out relief layers that would double what the terrain already has.
`data/planet/moon/terraingen.json` is a terrain file that does this, and the
planet demos take it as their argument.

Two things differ from the module's own layers. Heights come back in single
precision. And with TerrainGen 0.3.0 a grid of a terrain with craters and the
points of that grid differ, by up to 9 mm on small grids and 3 cm on a
quadtree's tiles, so what is drawn and what a wheel stands on agree to that and
not to the bit. TerrainGen's API is not yet stable; the adapters are written
against 0.3.0.


# Known limitations {#planet_limitations}

- Bodies are spheres; there is no ellipsoid.
- Tiles are laid out in longitude and latitude, and narrow toward the poles
  (they are split north and south only where that keeps them near square, and
  not at all within 0.1 degree of a pole). Craters and rocks are not: they are
  scattered in the cells of a cube around the body, and are as many to the
  square kilometer at every latitude. Their shapes are still measured east and
  north on a flat patch about each sample, so within a few of a crater's
  diameters of a pole they are distorted. The roughness layer's noise is laid
  out in longitude and latitude and is finer east to west toward the poles.
- The swell (`ChBaseReliefLayer`) is single-precision noise: good to some
  0.02 mm in 700 m, and too coarse for wavelengths under a few kilometers on a
  body the size of Earth.
- A raster is read whole into memory, as 8 bytes a pixel: a 64 px/deg global
  model takes about 2 GB.
- Each raster pixel's value is placed at the pixel's geotransform corner,
  regardless of the file's `AREA_OR_POINT` registration. Area-registered
  rasters, the GeoTIFF default, therefore read half a pixel to the north-west.
- A global raster is not bridged across its own wrap edge, so its last pixel
  column before that edge reads as no data (and takes the fallback).
- `vehicle::PlanetCRMWindow` reseeds its whole window when it moves: the soil
  model restarts from the particles of the overlap, and the soil left behind
  keeps only the ruts and berms written into the deformation filter.
- The quadtree's tile skirt depths are fixed in meters and were tuned on the
  Moon. On a much larger body, cracks between tiles of different levels may
  show at coarse levels.
