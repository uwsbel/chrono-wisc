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
| `ChElevationSampler` | Where heights come from. `ChGeoTiffStack` reads them from rasters. `ChCachedSampler` keeps those of a slow one in a file. |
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
| `ChRockLayer` | The mounds of regolith that boulders sit in. `ChRockBodies` makes bodies of the boulders. Their sizes follow the exponential law of Golombek and Rapp (1997), fitted on Mars, or with `exponent` a power law, as counts on the Moon do: `ChMoon::RockParams` has that of the Surveyor sites |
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

The soil works under bodies that are not wheels too, such as the pads of a lander: give `Initialize` a
`PlanetSCMTerrain::Footprint` for each, with the box around its collision shapes. For a body that comes to rest, set
`elastic_shear` in the parameters (`SCMTerrain::EnableElasticShear`). The standard shear formula aims its stress against
the sliding velocity, which changes sign with every step under a body that stands, so the body creeps downhill. With
elastic shear the soil holds it, and a wheel that slips one way meets the same stress as before.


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
seen. The plugin also shades each tile with a normal map of four texels to each step between its vertices, which shows
craters too small for the mesh. The map reaches four texels past the tile on every side, where it holds what the maps of
the tiles beside it hold, so shading goes on across the borders of tiles.

Tiles are built on a thread of their own, and coarser ones are drawn until they are ready. They come a few at a time, as
many as build in about a tenth of a second: those that the view holds first, and of them the coarsest and nearest. After
a jump of the camera, the ground it looks at grows finer in steps from the next frames on, and the ground beside and
behind it follows. A renderer of your own gets the same from `ChPlanetQuadtree::Update` with a number of splits.

A tile that is ready only after the camera has come nearer than that distance would show its detail from one frame to
the next. It starts in the shape and shading of the coarser tile instead and eases to its own over half a second
(`ChPlanetVisualizationVSG::SetEaseTime`). After a jump of the camera over several levels, each level eases in from
the one before as it comes.

A tile that merges keeps the tiles it had split into, up to 512 over the whole body
(`ChPlanetQuadtree::SetMaxKeptTiles`), which takes up to about 350 MB with their normal maps. If it splits again, as under a
camera that sways or circles, they come back without being built: in a few milliseconds instead of tens.

A camera can pass over ground faster than its tiles are built, as when a flight is shown with its clock running fast.
`ChPlanetVisualizationVSG::SetWaitForTiles` then holds each frame until the ground of the view before it is loaded:
frames take as long as their tiles, and none shows ground that is still coarse.

**Light.** `ChPlanetVisualizationVSG::SetSunDirection` fixes the Sun in the planet's sky. The terrain then casts shadows
on itself, out to the horizon, at no cost per frame. They are found for every other texel of a tile's normal map each
way, which is where most of the time to build a tile goes. Objects cast none of these: theirs are
`ChVisualSystemVSG::EnableShadows`, which reach a kilometer from the camera and fall on the ground from objects that are
out of view as well. Without an atmosphere, also turn down `SetAmbientLightFraction`, or the night side glows.

The terrain's shadows fall on objects too: a rock on the floor of a crater is as dark as the floor, and a mast that
stands in the shadow of a rim is lit from the height where the Sun clears the rim. For this the plugin keeps a map of how
high the shadows reach (`ChTerrainShadowsVSG`), half a meter to a texel, over the 512 m of ground about the point that
the camera looks at. It is found in the background and follows that point once it rests, so objects take their shadows
a moment after the ground does, and a camera that sweeps over the ground from orbit costs no maps. Beyond the map, and
within some 15 km of a pole, objects stay lit. Attach the plugin before
`ChVisualSystemVSG::Initialize`: shapes that the system has bound by then do not read the map.

**Close up**, the plugin draws fine relief, small pits, clods with their shadows, and tones per pixel
(`SetGroundDetail`). They are for looks alone: physics does not have them. Clods and pits cost some GPU time within a few
meters of the ground; `ChGroundDetail::clod_sizes` and `pit_sizes` of 0 leave them out.

**Color.** Painters change the look of tiles: `ChImagePainter` drapes an image over a region, and
`ChMoon::CreateColorPainter` gives the colors of the whole Moon, with its maria and rays. A painter decides a color at
each vertex of a tile. What is smaller than that, such as the bright ejecta of a crater a few meters wide, is a
`ChGroundBrightness`, given to the plugin with `SetGroundBrightness`: it is asked how bright the ground is at every
other texel of a tile's normal map each way, and that multiplies the painters' color.

**Regolith** throws light back toward the Sun, so the ground is brightest around the viewer's own shadow and the full Moon
is as bright at its edge as in the middle. Materials with `BSDFType::HAPKE` are drawn that way, by Hapke's model. Their
color is the brightness with the Sun at 30 degrees from the vertical, seen from above, as in maps of the Moon. The
painter of `ChMoon` uses it; `ChMoon::SetRegolithScattering` gives it to any other material, such as that of rocks.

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

A configuration without a source goes on heights that Chrono has, such as a stack of elevation models. That is how
TerrainGen's boulders come onto a surface made of Chrono's own data and layers:

~~~{.cpp}
auto data = chrono_types::make_shared<ChGeoTiffStack>(ChMoon::GetBody(), std::vector<ChGeoTiffSource>{ChMoon::GlobalDem(), ChMoon::Apollo17Dem()});
ChTerrainGenSampler placed(ChMoon::GetBody(), GetChronoDataFile("planet/moon/terraingen_boulders.json"), data);
auto boulders = chrono_types::make_shared<ChTerrainGenRocks>(ChMoon::GetBody(), placed.GetTerrain());  // for ChRockBodies
~~~

That file has the boulders of the lunar surface design model (NASA SP-8023, the nominal curve between craters) in
richer and poorer patches and in clusters, all of them as models: about 26 of 0.1 m and more, and 0.2 of 1 m and
more, on 100 m2. `ChTerrainGenRocks` lists every boulder of the rectangle asked, whatever the smallest radius, which
takes a second or so for a square 800 m wide.

Layers that change the heights, such as craters, go on Chrono's data the same way, with the sampler as the ground of
the surface. Their craters leave out those that the data shows already.

**Time.** A crater layer takes about 2 microseconds for a sample on one thread, whatever the spacing: 5 million
samples a second on 12 threads, against 50 times that for elevation models alone. Close to the ground that is enough.
A view from orbit that passes over hundreds of kilometers a second asks for 20 million. Three things help:

~~~{.cpp}
auto ground = chrono_types::make_shared<ChTerrainGenSampler>(ChMoon::GetBody(), config_file, data);
ground->SetUseGpu(true);
auto kept = chrono_types::make_shared<ChCachedSampler>(ground, "ground.heights", config_text);
auto surface = chrono_types::make_shared<ChPlanetSurface>(ChMoon::GetBody(), kept);
~~~

- `SetUseGpu` has TerrainGen work out grids on a graphics card if it finds one it can use. A large grid then takes a
  fifth to a tenth of the time. With the threads of a tile loader sharing the one card, that is half as many samples
  again.
- `ChCachedSampler` keeps the grids in a file, 4 bytes a sample, so that each is worked out once: the next time the
  camera comes the same way, the heights are read. Its last argument tells what the heights are of; a file kept for
  another text is emptied. A flight from lunar orbit to the ground fills 3.7 GB.
- `ChPlanetVisualizationVSG::SetWaitForTiles` holds the frames while the file is first filled, so that the view is
  not left with coarse ground. Once it is filled, tiles load as fast as from elevation models.

With TerrainGen 0.3.0, which the module is written against, the heights of a grid and of its single points differ by up to
3 cm on a terrain with craters. What is drawn and what a wheel stands on agree to that only.

**Albedo.** A configuration may also describe how bright the ground is: the bright material of fresh craters, the
splotches that small impacts leave, rock that is brighter than regolith. `ChTerrainGenAlbedo` brings it to the ground
about a site, as a `ChGroundBrightness`:

~~~{.cpp}
auto albedo = chrono_types::make_shared<ChTerrainGenAlbedo>(ChMoon::GetBody(), config_file, ground->GetTerrain(),
                                                            ChTerrainGenAlbedo::Site{lon, lat}, "ground.albedo");
vis_planet->SetGroundBrightness(albedo);
~~~

TerrainGen takes a second or more to start on a grid of albedo, however small, and a minute with the rays of craters, so
tiles cannot ask it as they are built. The albedo is worked out once instead, as rasters about the site of 1024 pixels a
side, each four times as wide as the one before: by default from pixels of 5 cm out to 26 km from the site, which is six
rasters. That takes half a minute for craters, splotches and rock, and seven minutes with rays; the file named last
keeps the rasters, 25 MB, for the next time. Past the widest raster the ground is as bright as its painters make it. The
brightness is the albedo over its mean, so the painters still decide the tone of the ground and TerrainGen how it varies.

Leave the albedo's `rocks` layer out where the boulders are bodies (`ChTerrainGenRocks`): it brightens the ground that
each stands on, which shows around the body as a white patch.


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
