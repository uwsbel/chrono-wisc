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
| `resolution_m` | 0 | Spacing of samples that would hold all the raster truly shows, if that is more than its pixel: a grid interpolated between sparse measurements. 0: its pixel size. |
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

To put a GeoTIFF stack over a sampler of your own, install the stack with
`ChPlanetSurface::SetSampler` and your sampler as the fallback of the next step.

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

Elevation data is not equally fine everywhere, and what it shows should not be
added to it a second time. Give `ChBaseReliefLayer` and `ChCraterLayer` the
sampler they go over, as their last argument, and they fill in only what it is
too coarse to show at each place (`ChElevationSampler::GetResolution`): every
crater where there is no data, those under some 30 km on a global model with
7.6 km pixels, those under some 240 m on a site model with 59 m pixels. A
crater is judged at its center, so none is cut off at a model's edge. The
presets do this for the rasters given to `CreateSurface`, and a terrain file for
its sampler. Without the sampler a layer adds all it has.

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
auto chain = ChMoon().CreateFilterChain(surface->GetSampler());
auto flat = chrono_types::make_shared<ChFunctionFilter>([](double, double, double, double) { return -2230.0; });
chain->AddFilter(chrono_types::make_shared<ChRegionFilter>(flat, 30.74, 20.18, 30.76, 20.20, 0.005));
chain->AddFilter(chrono_types::make_shared<ChScaleFilter>(2.0));
surface->SetFilterChain(chain);
~~~

`GetFilterChain()` returns the surface's chain, to append to in place with
`AddFilter`, and `FindFilter<T>()` finds a filter by type, searching nested
chains.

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

`ChPlanetVisualizationVSG` draws the planet round, with its horizon and its night
side. Each frame it rolls the planet along under the camera, so that the round
ground touches the flat one there (`ChTilePlacement::RollTo`). What stands on the
ground near the camera is drawn standing on it, and the difference farther away,
d^2 / 2R again but from the camera, stays under a pixel for the first kilometers.

A system that leaves the ground behind, such as one of a lander on its way down
from orbit, has no use for a flat frame. Construct the plugin with
`ChTilePlacement::Shape::SPHERE` and the planet stays put and round in that
system: the frame is still east, north and up at the site, but a straight line in
it is straight in space, and gravity is for you to point at the center, which
`ChTilePlacement::ToPlanet` gives positions from. `PlanetTerrain` puts contact
under the last meters, where the two frames agree to better than a tenth of a
millimeter.

When a tile splits into finer ones, and when those merge back, is decided by a
`ChLodCriterion` set with `ChPlanetQuadtree::SetLodCriterion`:

| Rule | A tile splits when |
|---|---|
| `ChScreenSpaceLod` | its vertices would be more than a number of pixels apart on screen (the default: 7) |
| `ChDistanceLod` | the camera comes within a number of tile widths of it |

Rules that count pixels count those of the view given with
`ChPlanetQuadtree::SetViewport`, 1080 pixels tall with a 45 degree field of
view until it is called. `ChPlanetVisualizationVSG` calls it from its window
and camera every frame, so the detail on screen holds when the window is
resized; `SetLodFromWindow(false)` on the plugin stops it. It also gives the cone
the view covers (`ChPlanetQuadtree::SetViewCone`): with a lens longer than a 45
degree field of view, only the tiles in or near the picture are refined for it.
To draw finer or coarser ground, set a `ChScreenSpaceLod` with another pixel
count.

The change of detail is not meant to be seen. `ChPlanetVisualizationVSG` moves
the vertices of a tile to the shape of its parent as they near the distance at
which the parent splits, so a tile looks the same as what it replaces, and the
same along an edge as a coarser neighbor. That takes a rule by which all the
tiles of a level split at one distance, `ChLodCriterion::GetSplitDistance`, as
both rules above do, and tiles that split at least two of their widths away: 10
pixels or fewer between vertices at 1080 pixels and 45 degrees. With a coarser
setting some edges between levels show. A renderer of your own gets the
distances from `ChPlanetQuadtree::GetMorphRange`, and the parent's shape from
each `ChTileVertex`.

A mesh only shows a crater once several of its vertices fall in it, when the
crater is already tens of pixels across. The VSG plugin therefore shades every
tile with a normal map of the surface four times finer than its vertices
(`ChTileNormalsVSG`), so craters come into sight a few pixels across. Its
coarser levels are the map of the parent tile, which keeps the change between
levels unseen here too.

The terrain casts shadows once the Sun is fixed in the planet's sky with
`ChPlanetVisualizationVSG::SetSunDirection`, a planet-centered direction. The
share of the Sun's disk each texel of those maps sees over the terrain around it
is worked out when its tile is built (`ChTileSunlight`), so it costs nothing per
frame, reaches as far as the horizon, and puts the night side in the dark.
Objects neither cast nor receive these shadows; those are
`ChVisualSystemVSG::EnableShadows`, out to 500 m.

The plugin builds tiles on a thread of its own and draws the coarser ones until
they are ready, so a frame never waits for terrain. Where every picture must show
the full detail however long it takes, as for a video, call
`ChPlanetVisualizationVSG::SetLoadInBackground(false)`.

Derive from `ChLodCriterion` for a rule of your own: it is told the
tile's level, extent, vertex spacing, elevation range and distance from the
viewpoint, and the resolution of the view. Whatever the rule, the quadtree does not refine tiles below the
camera's horizon, nor past its maximum zoom. Call `Update` with the camera position
whenever the view should follow it; splits are complete when it returns.

The finest tiles, zoom 19 unless `SetMaxZoom` says otherwise, have cells of about
1.5 cm on the Moon and 5 cm on the Earth. Below that the VSG plugin draws detail
per pixel: small relief that catches the light, and variation of the ground's
color. `ChPlanetVisualizationVSG::SetGroundDetail` takes a `ChGroundDetail` with
its strength, sizes and the color of patches of other ground, such as bare soil
in grass. It is for looks alone: neither physics nor `ChPlanetSurface` has it.
Where a `ChDeformationFilter` has the ground compacted, its relief is pressed flat
along with the mesh's (`SetFlattenDepth`, `SetFlattenStrength`).

`SetGroundImage` drapes an image over the ground. `ChPlanetPreset::GetGroundImage`
returns the one a preset has of its whole body: on the Moon a color map with the
maria, the highlands and the rays of young craters, which is what is seen of it
from orbit. On a body without an atmosphere also turn the ambient light down
(`ChVisualSystemVSG::SetAmbientLightFraction`), or its night side glows.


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

A filter of your own can take part: derive it from `ChDynamicFilter` and
implement `GetChanges` to report the region a change touched. A filter built on
others must list them in `GetChildren`, which is how the surface finds a
dynamic one inside it. `ChPlanetQuadtree::Invalidate` rebuilds a region on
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
| `dem/` | GeoTIFF stacks, and the catalog of elevation models with their download (GDAL stays inside this folder's sources) |
| `filters/` | The filter interface, filter chains, general filters, deformation |
| (top level) | The body, site frame, level-of-detail schedule, geographic grid, and the surface; rocks as bodies (`ChRockBodies.h`); and what renderers share: placing tiles in a site's frame (`ChTilePlacement.h`), marking compacted ground, cutting holes |
| `procedural/` | Relief layers and their internal field helpers |
| `geometry/` | Rock shape meshes, for rendering and collision |
| `lod/` | The quadtree and tile mesh building; `ChPlanetQuadtree.h` and `ChTileMesh.h` are its public face |
| `painters/` | What decides how the ground looks, for any renderer: the painter interface, images, deformation coloring |
| `terrain_file/` | Terrain files in JSON, and the registry of the types they can name |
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
`ChPlanetQuadtree` and a few helpers next to what uses them (those without the
`Ch` prefix) are internal to the library.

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
reconstruction and blending. `GetHeight` and `GetHeightGrid` pick their
rasters with the same `selectBase` and blend them with the same `layOver`;
a point goes through `sampleAt`, a grid through the faster two-pass
`reconstructGrid`, with the same spline and weights, so the two agree to
rounding. Its private `Impl` holds GDAL resources; `GeoTIFFLoader` handles
reading raster files.
`reconstructGrid` follows three steps: `mapToRaster` converts geographic
coordinates to pixel coordinates, `prepareAxisSamples` prepares the four
cubic B-spline taps for each axis, and `interpolateHeights` runs horizontal
and vertical passes. `AxisSamples` groups pixel indices, weights and validity.
A failed mapping returns `nullopt`; a mapped sample without usable data has
zero blend weight. Only the final public heights represent missing data as NaN
(`ChElevationSampler::kNoData`).

`TileMeshBuilder` samples mesh heights (`elevationGrid` in
`lod/TileMeshBuilder.cpp`) before conversion to planet-centered Cartesian
positions, including the optional cache of static heights.

Users linking Chrono from an external project need only the public surface
and sampler APIs above; the caching and GDAL implementation stay internal.


## On-demand sampling

Tiles are built when `ChPlanetQuadtree::Update` needs them, and a split is
fully built before the update returns; nothing is fetched ahead of the camera.
Entering detailed terrain can therefore make an update take longer, which is why
the VSG plugin calls it on a thread of its own. SCM likewise samples
previously unseen nodes on demand and retains its height cache.


# Extending the module {#planet_extending}

Every layer has a place for code of your own, kept in your own project. The
module's own types use the same places and no others.

| To change | Derive from, or give | Plug it in with |
|---|---|---|
| where heights come from | `ChElevationSampler` | `ChPlanetSurface::SetSampler`, `SetFallback`, `ChPlanetPreset::CreateSurface` |
| what is done to them | `ChSurfaceFilter`; `ChReliefLayer` if it only adds | `ChPlanetSurface::AddFilter` |
| ground that changes during a run | `ChDynamicFilter` | `ChPlanetSurface::CreateView`, `AddFilter` |
| how many craters or rocks of each size | `ChSizeFrequency` | `ChCraterLayer::Params`, `ChRockLayer::Params` |
| where rocks lie | `ChRockField` | `AddFilter` if it is also a filter, `ChRockBodies::SetRockField` |
| what shapes rocks have | `ChRockShape` | `ChRockShapeLibrary::AddShape` |
| what body a rock becomes | `ChRockBodies` | override `CreateBody` |
| where detail goes | `ChLodCriterion` | `ChPlanetQuadtree::SetLodCriterion` |
| how the ground looks | `ChTilePainter` | `ChPlanetVisualizationVSG::AddPainter`, `ChPlanetVisualMesh::AddPainter` |
| how an elevation model is obtained | a function that makes the file | `ChDemEntry::download`, `ChDemCatalog::Add` |
| which planets there are | `ChPlanetPreset` | `ChPlanetPreset::Register` |
| what a terrain file can name | a function that reads its entry | `ChPlanetTerrainFactory::RegisterSampler`, `RegisterFilter`, `RegisterDistribution` |
| what draws the planet | nothing: read `ChPlanetQuadtree::GetMeshes` | `ChTilePlacement::BuildMesh` makes triangle meshes of the tiles |

`src/tests/unit_tests/planet/utest_PLANET_extension.cpp` does most of these in a
few lines each. What is fixed: bodies are spheres, tiles are laid out in longitude and
latitude, and the detail the VSG plugin draws below the mesh has settings
(`ChGroundDetail`) but no code of yours.

**Samplers** implement `GetHeight(lon, lat, spacing)`, returning `kNoData` (NaN)
where they have no data. The spacing is the angle on the body, in degrees, the
query samples at: use it to pick among resolutions if you hold several, and ignore
it otherwise. A sampler never sees a quadtree zoom. Override `GetHeightGrid` if you
can evaluate a whole grid faster than point by point, and `GetResolution` to say how
fine your data is at a place, so that relief layers do not double what it shows; by
default it makes no claim and they add everything.

**Filters** implement `Apply(lon, lat, spacing, height)`, returning the new height;
relief layers implement `GetHeight(lon, lat, spacing)`, the height they add. Both
must be deterministic and thread-safe, and should fade out features smaller than a
few `spacing`s. Override `ApplyGrid` or `AddToGrid` for speed; they must match the
function for one point to rounding.

**Dynamic filters** are filters that also say what they changed (`GetChanges`). The
quadtree rebuilds the tiles that shows on, and tells renderers how far each vertex
has moved (`ChTileMesh::changes`). Override `GetFlattening` where the ground is left
smooth, so that no fine detail is drawn on it. The quadtree may ask from another
thread than the one that changes the filter, so guard its state with a mutex.

**Painters** are to a renderer what filters are to a surface: each tile starts with
the terrain's material, and each painter in turn changes the material, the texture
coordinates or the vertex colors. This one shows where it is steep:

~~~{.cpp}
class SlopePainter : public ChTilePainter {
    void Paint(const ChTileMesh& tile, ChTileLook& look) const override {
        look.colors.clear();
        for (const ChTileVertex& vertex : tile.vertices)
            look.colors.push_back(std::hypot(vertex.slope[0], vertex.slope[1]) > 0.3 ? ChColor(1, 0, 0) : ChColor(1, 1, 1));
    }
};
vis_planet->AddPainter(chrono_types::make_shared<SlopePainter>());
~~~

A painter whose colors change during a run goes with a dynamic filter that leaves the
heights alone and reports where to paint again.

**Finding filters.** `ChPlanetSurface::FindFilter<T>()` returns the first
filter of a type, looking inside chains and filters that wrap others (a filter
of your own that wraps others lists them in `GetChildren`). Ask for an
interface where there is one: `FindFilter<ChRockField>()` finds whatever places
rocks, the module's `ChRockLayer` or a field of your own.


# Presets and terrain files {#planet_presets}

**Preset planets.** A preset is an object derived from `ChPlanetPreset`: it
gives the planet's body, the ground where no data covers it, the relief to add,
and a catalog of elevation models by name. `CreateSurface` builds an ordinary
surface from those. Code that should run on any planet takes a
`const ChPlanetPreset&`.

`ChMoon` is the module's preset: radius 1737.4 km, gravity 1.62 m/s^2, crater
classes from 80 km down to 1.25 m with the Pike (1977) lunar depth and rim
laws, a 2% boulder cover, regolith roughness, and meter-scale fallback noise.
Its catalog holds elevation models. Those not yet in `data/planet/moon` under the
Chrono data directory are downloaded there when they are first used, from NASA and
the USGS (see the README there). `ChDemCatalog::Fetch` does that ahead of time, for a machine
that will be offline. An entry of your own can name its source in the same way
(`ChDemEntry::download`, usually a `ChRasterDownload`), and `ChMoon::SiteDem` makes one for any site within 60 degrees
of the equator or south of 80 S:

| Name | Model | Role | Download |
|---|---|---|---|
| `ChMoon::DEM_GLOBAL_LOW_RES` | global, 4 px/deg (~7.6 km) | base | 2 MB |
| `ChMoon::DEM_GLOBAL_MEDIUM_RES` | global, 16 px/deg (~1.9 km) | base | 28 MB |
| `ChMoon::DEM_GLOBAL` | global, 64 px/deg (~474 m) | base | 531 MB |
| `ChMoon::DEM_APOLLO17_SLDEM2015` | SLDEM2015 around Apollo 17, 512 px/deg (~59 m) | overlay | 6 MB |
| `ChMoon::DEM_APOLLO17_NAC_DTM` | LROC NAC DTM of Taurus-Littrow, 5 m/px | overlay | 463 MB |
| `ChMoon::DEM_SOUTH_POLE` | LOLA, 80 degrees south to the pole, 320 m/px | overlay | 13 MB |
| `ChMoon::DEM_MONS_MOUTON` | LOLA, 40 x 40 km of Mons Mouton, 150 km from the south pole, 20 m/px | overlay | 13 MB |

~~~{.cpp}
ChMoon moon;
auto surface = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_SLDEM2015});
auto no_data = moon.CreateSurface();                                    // fallback and relief only
auto my_data = moon.CreateSurface({ChGeoTiffSource{"my_site.tif"}});         // rasters of your own
moon.GetDems().Add({"my_site", "my_site.tif", true, "a site of mine"});  // or add them to the catalog, here as an overlay
moon.GetDems().Add(ChMoon::SiteDem("tycho", -11.4, -43.3));              // SLDEM2015 around a site, by longitude and latitude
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
override `CreateFallback` and `CreateFilterChain`, and add its elevation models to
`GetDems` in the constructor. `ChMoon.h` is the example. Register it
with `ChPlanetPreset::Register("Name", ...)` to make it available to terrain
files by name.

**Terrain files.** A `ChPlanetTerrainFile` describes a terrain in JSON, so that it
can be changed without recompiling. `CreateSurface` builds the surface:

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
module's sampler types are `Rasters`, `Noise` and `Constant`; its
filter types are `Preset`, `Chain`, `Base Relief`, `Craters`, `Rocks`,
`Roughness`, `Scale`, `Clamp` and `Region`; its distributions of crater sizes are
`Power Law`, `Neukum` and `Minimum`. Each takes the parameters of its
class under the same names, capitalized and spaced. A misspelled entry or an
unknown type is an error that names it. `data/planet/moon/apollo17.json` and
`mons_mouton.json`, near the Moon's south pole, are examples, and the planet
demos take a terrain file as their one argument.

A terrain file can name the place it is about, which `GetSite` returns. The
demos put their site frame there:

~~~{.json}
"Site": {"Longitude": 35.765, "Latitude": -84.976}
~~~

A terrain file can also name an image of the ground from above, for a
renderer to drape over the terrain inside the rectangle it covers:

~~~{.json}
"Imagery": {"File": "site.jpg", "Min Longitude": -110.857, "Min Latitude": 38.3565, "Max Longitude": -110.727, "Max Latitude": 38.4565}
~~~

`GetGroundImage` returns it as a `ChGroundImage`, and
`ChPlanetVisualizationVSG::SetGroundImage` draws it. The image is north up
with pixels evenly spaced in longitude and latitude, and is one texture over
the whole rectangle, so it is sharp from a distance and soft under the wheels.
It plays no part in the surface or the physics.

To make a sampler, filter or distribution of your own usable in files, register a
function that builds it from its entry. A member it does not ask for is an error:

~~~{.cpp}
ChPlanetTerrainFactory::RegisterFilter("Dunes", [](ChTerrainFileEntry& entry, const ChPlanetTerrainFactory::Context& context) {
    return chrono_types::make_shared<MyDuneLayer>(context.body, entry.Required<double>("Height"));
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
planet demos take it as their argument. Its configuration, `terraingen_config.json`
beside it, makes an old highland surface: hills, craters from 0.4 m to 60 km,
roughness and boulders.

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
  out in bands of latitude, each joined to the next, and is true to scale east
  to west within 12%.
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
