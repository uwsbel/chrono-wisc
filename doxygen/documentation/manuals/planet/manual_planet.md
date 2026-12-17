Chrono::Planet Reference Manual {#manual_planet}
=================================

[TOC]

* [Install and build Chrono::Planet](@ref module_planet_installation)
* [API reference](group__planet__module.html)

Chrono::Planet turns elevation data and procedural relief into terrain on a spherical body, for physics (through
Chrono::Vehicle's `PlanetTerrain`, `PlanetSCMTerrain` and `PlanetCRMWindow`) and for rendering (through a quadtree of
tiles). The Moon, Mars and the Earth come ready-made, and are built on nothing but the public API.


# Concepts {#planet_concepts}

| Class | Role |
|---|---|
| `ChPlanetBody` | A body: its name, radius and surface gravity. |
| `ChPlanetSurface` | The terrain: a sampler, and the filters its heights go through. |
| `ChElevationSampler` | Where heights come from. `ChGeoTiffStack` reads them from rasters. |
| `ChSurfaceFilter` | A step that changes the heights: `ChCraterLayer`, `ChRockLayer`, `ChRoughnessLayer`. |
| `ChDynamicFilter` | A filter that changes during a run: `ChDeformationFilter` holds ruts. |
| `ChSiteFrame` | The east-north-up frame of a site, for a Chrono system. |
| `ChPlanetQuadtree` | The surface as tiles, finer near the camera. |
| `ChPlanetVisualizationVSG` | Draws a quadtree in a VSG window. |
| `ChPlanetVisualMesh` | Gives a quadtree to other renderers, such as Chrono::Sensor, as visual shapes. |
| `ChTilePainter` | Decides how the ground looks. |

Heights are in meters above the body's reference sphere, and longitudes and latitudes are on that sphere.

A height depends only on the longitude, the latitude and the *spacing* it is sampled at, in degrees. Detail too small to
show at a spacing fades out, so coarse and fine tiles show one terrain. A *zoom* is a level of the quadtree: tiles are
15 degrees wide at zoom 0, each zoom halves them, and `ChPlanetSurface::GetSampleSpacingAtZoom` is the spacing of their
vertices. Physics samples at one zoom, the last argument of `ChPlanetSurface` and of `CreateSurface` (15 by default,
about 0.2 m on the Moon). A mesh drawn at a finer zoom shows relief that physics does not have. To make the two agree
under a wheel, give the surface the finest zoom of the quadtree (`ChPlanetQuadtree::SetMaxZoom`, 19 by default).


# Terrain at a site {#planet_site}

~~~{.cpp}
using namespace chrono::planet;

auto surface = ChMoon::CreateSurface({ChMoon::GlobalDem(), ChMoon::Apollo17Dem()});
ChSiteFrame site = surface->MakeSiteFrame(30.75, 20.19);  // longitude, latitude

sys.SetGravitationalAcceleration(ChVector3d(0, 0, -surface->GetBody().GetSurfaceGravity()));
vehicle::PlanetTerrain terrain(&sys, surface, site);  // a collision patch; move it with UpdatePatch
terrain.Initialize();

auto quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface);
auto vis_planet = chrono_types::make_shared<ChPlanetVisualizationVSG>(quadtree, site);
vis->AttachPlugin(vis_planet);
~~~

Elevation models are downloaded when first used, see `data/planet/moon/README.md`. `ChMoon::SiteDem` makes one for a place
of your choice. With none, the terrain is procedural alone.

A surface may be read from several threads, but add its filters before sharing it.

**The site frame is flat.** Positions are meters east and north of the origin on a plane, and gravity is constant along
-z. The plane leaves the sphere by d^2 / 2R at a distance d from the origin: on the Moon 0.3 m at 1 km and 7 m at 5 km.
`ChPlanetVisualizationVSG` still draws the planet round, with its horizon. It rolls the planet along under the camera,
so that the round ground touches the flat one there.

**Orbits and landings** need a round planet instead. Give the plugin `ChTilePlacement::Shape::SPHERE`, and the planet
stays put. The frame is still east, north and up at the site, but a straight line in it is straight in space, and it is
for you to point gravity at the center. `ChTilePlacement::ToPlanet` gives planet-centered positions. `PlanetTerrain` can
put contact under the last meters, where the two shapes agree to better than a tenth of a millimeter.


# Another body {#planet_new_body}

~~~{.cpp}
ChPlanetBody body("Europa", 1560800.0, 1.315);  // name, mean radius (m), gravity (m/s^2)

ChGeoTiffSource global{"europa_global.tif"};      // a base: the ground itself
ChGeoTiffSource region{"europa_site.tif", true};  // an overlay, laid over the base
auto data = chrono_types::make_shared<ChGeoTiffStack>(body, std::vector<ChGeoTiffSource>{global, region});
auto surface = chrono_types::make_shared<ChPlanetSurface>(body, data);

auto craters = ChMoon::CraterParams();  // start from a calibrated set
craters.complex_diameter_km = 15.0 * ChMoon::kGravity / body.GetSurfaceGravity();
surface->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, craters, data));

ChRockLayer::Params rocks;
rocks.coverage = 0.03;  // share of the ground covered by rocks
surface->AddFilter(chrono_types::make_shared<ChRockLayer>(body, rocks));
~~~

**Rasters** are read with GDAL: GeoTIFF, PDS, ISIS cubes and others, in any projection, or in longitude and latitude if
they name none. Their first band holds meters above the sphere. `gdal_translate` converts others, for example
`-a_offset -1737400` for distances from the Moon's center.

With several bases, the sampling spacing picks one: the coarsest whose pixels are no larger than it, else the finest.
Every overlay that covers a point is laid over the base in the order given, whatever the spacing, and fades out over
`ChGeoTiffSource::feather_m` of ground at its edges and holes. Where no raster has data the ground is level, at 0 or
at `ChPlanetSurface::SetNoDataElevation`.

**Relief layers** add what an elevation model is too coarse to show. Their default parameters add nothing.

| Layer | What it adds |
|---|---|
| `ChCraterLayer` | Impact craters with rims, ejecta and, in large ones, flat floors and central peaks |
| `ChRockLayer` | The mounds of regolith that boulders sit in. `ChRockBodies` makes bodies of the boulders |
| `ChRoughnessLayer` | Uneven ground, from hills down to clods and pits |

Sizes are in meters, so the same parameters give features of the same size on any body, and a `seed` gives another
realization of the same statistics. Give `ChCraterLayer` the data it goes over, as above, and it leaves out the craters
that the data shows already (`ChElevationSampler::GetResolution`).


# Ruts {#planet_deformation}

A `ChDeformationFilter` holds height changes on a grid in a site frame, set while the simulation runs. The quadtree
rebuilds the tiles that a change touches. Keep it out of the surface that physics samples, or a soil model counts its own
ruts twice. Draw a *view* of that surface instead:

~~~{.cpp}
vehicle::PlanetSCMTerrain terrain(&sys, surface, site);  // samples the undisturbed surface
terrain.Initialize(params, wheels);
auto ruts = terrain.MakeDeformationFilter();
auto quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface->CreateView(ruts));
auto vis_planet = chrono_types::make_shared<ChPlanetVisualizationVSG>(quadtree, site);
vis_planet->SetDeformationColoring(ruts);  // optional: colors by depth

while (vis->Run()) {
    terrain.PublishDeformation();  // copies the sinkage into the filter
    vis->Render();
    ...
}
~~~

Relief finer than the grid is pressed flat where the ground was lowered (`SetFlattenStrength`).


# CRM soil under a rover {#planet_crm}

With Chrono::FSI, `vehicle::PlanetCRMWindow` runs CRM soil (SPH continuum soil) in a window of the site that follows a
rover. The window is seeded from the heights of the ground. When the rover nears its edge a new one is seeded ahead, and
takes over the particles of the old one where the two overlap, with their stress, so the rover does not sink into fresh
soil. The wheels leave ruts and berms in a `ChDeformationFilter`.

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
    soil.Advance(step);  // moves the window when the rover nears its edge
    if (render)
        soil.Publish();  // ruts and berms into the deformation filter
}
~~~

CRM soil is far slower than real time: about 0.05x at a spacing of 0.03 m with two cameras. See `demo_PLANET_Viper_CRM`.


# Drawing {#planet_drawing}

**Level of detail.** A tile splits when its vertices would be more than 7 pixels apart on screen. For finer or coarser
ground give `ChPlanetQuadtree::SetLodCriterion` a `ChScreenSpaceLod` with another number; above 10 pixels, seams between
levels start to show. The plugin tells the quadtree the size and the field of view of its window. A renderer of your own
does so with `SetViewport`.

A tile takes the shape of its parent as it nears the distance at which the parent takes its place, so the change is not
seen. The plugin also shades each tile with a normal map four times finer than its vertices, which shows craters too
small for the mesh. Tiles are built on a thread of their own, and coarser ones are drawn until they are ready.

**Light.** `ChPlanetVisualizationVSG::SetSunDirection` fixes the Sun in the planet's sky. The terrain then casts shadows
on itself, out to the horizon, at no cost per frame. Objects take no part in these: theirs are
`ChVisualSystemVSG::EnableShadows`. Without an atmosphere, also turn down `SetAmbientLightFraction`, or the night side
glows.

**Close up**, below the 1.5 cm cells of the finest tiles, the plugin draws relief and tones per pixel
(`SetGroundDetail`). They are for looks alone: physics does not have them.

**Color.** Painters change the look of tiles: `ChImagePainter` drapes an image over a region, and
`ChMoon::CreateColorPainter` gives the colors of the whole Moon, with its maria and rays.

**Other renderers.** `ChPlanetVisualMesh` keeps the tiles around a viewpoint as triangle-mesh shapes on a fixed body,
which is how Chrono::Sensor cameras see the terrain. Anything else can draw `ChPlanetQuadtree::GetMeshes`, placed with
`ChTilePlacement`.


# Extending the module {#planet_extending}

Derive from one of these in your own project. The module's own types use the same places.

| To change | Derive from | Plug it in with |
|---|---|---|
| where heights come from | `ChElevationSampler` | the constructor of `ChPlanetSurface` |
| what is done to them | `ChSurfaceFilter` | `ChPlanetSurface::AddFilter` |
| ground that changes during a run | `ChDynamicFilter` | `ChPlanetSurface::CreateView` |
| where rocks lie | `ChRockField` | `AddFilter` if it is also a filter, or the constructor of `ChRockBodies` |
| what body a rock becomes | `ChRockBodies` | override `CreateBody` |
| where detail goes | `ChLodCriterion` | `ChPlanetQuadtree::SetLodCriterion` |
| how the ground looks | `ChTilePainter` | `AddPainter` |

For a planet, write a function that returns a `ChPlanetSurface`, as `ChMoon.cpp` does.

Samplers, filters and painters are called from several threads at once. Samplers and filters must depend only on the
point, the spacing and, for filters, the incoming height: physics and rendering evaluate them apart and have to agree. A
dynamic filter guards its state with a mutex, since the quadtree may ask from another thread than the one that changes it.

Each header has a short example. `src/tests/unit_tests/planet/utest_PLANET_extension.cpp` runs most of them.


# TerrainGen terrains {#planet_terraingen}

[TerrainGen](https://github.com/alexmaietta/terraingen) is a separate library that generates terrain: craters with ages
and degradation, boulders, dunes, strata. Configured with `CH_PLANET_ENABLE_TERRAINGEN`, the module also builds the
library `Chrono_planet_terraingen`:

~~~{.cpp}
auto ground = chrono_types::make_shared<ChTerrainGenSampler>(ChMoon::GetBody(), GetChronoDataFile("planet/moon/terraingen_config.json"));
auto surface = chrono_types::make_shared<ChPlanetSurface>(ChMoon::GetBody(), ground);
auto boulders = chrono_types::make_shared<ChTerrainGenRocks>(ChMoon::GetBody(), ground->GetTerrain());  // for ChRockBodies
~~~

The configuration must put its terrain on a sphere of the body's radius. The one above makes an old highland surface.
Leave out Chrono's own layers where they would double what the terrain has.

With TerrainGen 0.3.0, which the module is written against, the heights of a grid and of its single points differ by up to
3 cm on a terrain with craters. What is drawn and what a wheel stands on agree to that only.


# For developers of the module {#planet_layout}

| Folder | Concern |
|---|---|
| (top level) | The body, site frame and surface; rocks as bodies; tiles as visual shapes |
| `samplers/`, `filters/` | The interfaces of both, and the deformation filter |
| `dem/` | Rasters and their download. GDAL stays inside this folder |
| `procedural/`, `geometry/` | The relief layers, and the shapes of rocks |
| `lod/` | The quadtree and its tiles |
| `painters/` | How the ground looks, for any renderer |
| `planets/` | The Moon, Mars and the Earth |
| `visualization/` | The VSG plugin, in its own library |
| `terraingen/` | The TerrainGen adapters, in their own library |

Headers without the `Ch` prefix are internal. The terrain never includes rendering code, and physics
terrains live in Chrono::Vehicle.

`ChPlanetSurface::GetElevationGrid` reads the sampler and applies the filters in order. The quadtree calls the same two
steps apart, to cache what comes before the first dynamic filter.


# Known limitations {#planet_limitations}

- Bodies are spheres. Heights above an ellipsoid or a geoid are read as heights above the sphere.
- A raster is read whole into memory, at 4 bytes a pixel: the Moon at 64 pixels per degree takes about 1 GB.
- A raster's value is taken to be at the corner of its pixel. One registered by area, the GeoTIFF default, reads half a
  pixel to the north-west; move its window with `gdal_translate -a_ullr`.
- Craters and rocks are measured east and north on a flat patch, so they are distorted within a few of their
  diameters of a pole.
- `PlanetCRMWindow` keeps only ruts and berms of the soil it leaves behind.
- The depth of the skirts that hide cracks between tiles is in meters and was tuned on the Moon.
