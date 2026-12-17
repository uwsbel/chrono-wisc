// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
//
// The level-of-detail quadtree: its root tiles cover the body once, and its
// meshes carry the heights the surface gives at their zoom.
//
// =============================================================================
// Extending the module without changing it: a planet of one's own, a terrain read from a file, and filter, rock and
// shape types the module has never heard of.
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemNSC.h"

#include "chrono_planet/ChPlanetVisualMesh.h"
#include "chrono_planet/ChRockBodies.h"
#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChImagePainter.h"
#include "chrono_planet/painters/ChTilePainter.h"
#include "chrono_planet/terrain_file/ChPlanetTerrainFile.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/planets/mars/ChMars.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/procedural/ChPowerLawSizeFrequency.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/filters/ChScaleFilter.h"
#include "chrono_planet/filters/ChFunctionFilter.h"
#include "chrono_planet/filters/ChRegionFilter.h"
#include "chrono_planet/samplers/ChElevationFunction.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

// A planet the module does not ship: a small body with a swell and one elevation model in its catalog.
class Pebble : public ChPlanetPreset {
  public:
    Pebble() { GetDems().Add({"survey", "pebble_survey.tif", false, "a survey nobody flew"}); }
    virtual ChPlanetBody GetBody() const override { return ChPlanetBody("Pebble", 5000.0, 0.01); }
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain(std::shared_ptr<const ChElevationSampler>) const override {
        auto chain = chrono_types::make_shared<ChFilterChain>();
        chain->AddFilter(chrono_types::make_shared<ChScaleFilter>(1.0, 7.0));
        return chain;
    }
};

// A rock field that is not the module's layer: one rock, wherever it is asked.
class OneRock : public ChSurfaceFilter, public ChRockField {
  public:
    virtual double Apply(double, double, double, double height) const override { return height; }
    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double, double, double) const override {
        ChRockInstance rock;
        rock.lon = min_lon;
        rock.lat = min_lat;
        rock.radius = 1.0f;
        return {rock};
    }
    virtual double GetMaxRadius() const override { return 1.0; }
};

std::string WriteFile(const std::string& name, const std::string& text) {
    const std::string path = ::testing::TempDir() + name;
    std::ofstream(path) << text;
    return path;
}

}  // namespace

// A preset planet is an object: code takes "a planet", and a new one needs no change to the module.
TEST(PlanetExtension, PresetOfOnesOwn) {
    const Pebble pebble;
    const ChPlanetPreset& planet = pebble;
    const auto surface = planet.CreateSurface();
    EXPECT_EQ(surface->GetBody().GetName(), "Pebble");
    EXPECT_DOUBLE_EQ(surface->GetElevation(10.0, 20.0), 7.0);

    EXPECT_EQ(planet.GetDems().GetEntries().size(), 1u);
    EXPECT_FALSE(planet.GetDems().IsAvailable("survey"));
    EXPECT_THROW(planet.GetDems().GetEntry("no such model"), std::invalid_argument);
    EXPECT_THROW(planet.CreateSurface(std::vector<std::string>{"survey"}), std::runtime_error);

    EXPECT_TRUE(ChPlanetPreset::Register("Pebble", [] { return chrono_types::make_shared<Pebble>(); }));
    EXPECT_FALSE(ChPlanetPreset::Register("Pebble", [] { return chrono_types::make_shared<Pebble>(); }));
    ASSERT_TRUE(ChPlanetPreset::Create("Pebble"));
    EXPECT_TRUE(ChPlanetPreset::Create("Moon"));
    EXPECT_FALSE(ChPlanetPreset::Create("Nowhere"));
}

// The shipped terrain file gives the surface the preset builds in code from the same elevation models.
TEST(PlanetExtension, TerrainFileMatchesCode) {
    const ChMoon moon;
    if (!moon.GetDems().IsAvailable(ChMoon::DEM_GLOBAL_LOW_RES) || !moon.GetDems().IsAvailable(ChMoon::DEM_APOLLO17_SLDEM2015))
        GTEST_SKIP() << "not downloaded to " << moon.GetDems().GetDirectory();
    const auto from_file = ChPlanetTerrainFile(GetChronoDataFile("planet/moon/apollo17.json")).CreateSurface();
    const auto from_code = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_SLDEM2015});
    const ChGeoGrid grid{30.70, 20.15, 1e-3, 1e-3, 48, 1e-3};
    std::vector<double> a, b;
    from_file->GetElevationGrid(grid, a);
    from_code->GetElevationGrid(grid, b);
    ASSERT_EQ(a.size(), b.size());
    for (size_t k = 0; k < a.size(); ++k)
        ASSERT_DOUBLE_EQ(a[k], b[k]) << "sample " << k;
}

// A file gives a body of its own and names the module's types; a misspelled entry or an unknown type is reported.
TEST(PlanetExtension, TerrainFileOfOnesOwn) {
    const auto surface = ChPlanetTerrainFile(WriteFile("vesta.json", R"({
        "Body": {"Name": "Vesta", "Radius": 262700, "Gravity": 0.25},
        "Zoom": 12,
        "Sampler": {"Type": "Constant", "Height": 100},
        "Filters": [{"Type": "Scale", "Scale": 2, "Offset": 1},
                    {"Type": "Region", "Filter": {"Type": "Clamp", "Min": 0, "Max": 50},
                     "Min Longitude": 0, "Min Latitude": 0, "Max Longitude": 10, "Max Latitude": 10}]
    })")).CreateSurface();
    EXPECT_EQ(surface->GetBody().GetName(), "Vesta");
    EXPECT_DOUBLE_EQ(surface->GetBody().GetSurfaceGravity(), 0.25);
    EXPECT_EQ(surface->GetZoom(), 12);
    EXPECT_DOUBLE_EQ(surface->GetElevation(-50.0, -20.0), 201.0);  // outside the region
    EXPECT_DOUBLE_EQ(surface->GetElevation(5.0, 5.0), 50.0);       // inside it, clamped

    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("typo.json", R"({"Preset": "Moon", "Filters": [{"Type": "Roughness", "Slope RSM": 0.02}]})")).CreateSurface(), std::invalid_argument);
    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("type.json", R"({"Preset": "Moon", "Filters": [{"Type": "Dunes"}]})")).CreateSurface(), std::invalid_argument);
    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("planet.json", R"({"Zoom": 12})")).CreateSurface(), std::invalid_argument);
    EXPECT_THROW(ChPlanetTerrainFile(::testing::TempDir() + "no_such_file.json").CreateSurface(), std::runtime_error);
}

// A filter type registered by the user is named in a file like the module's own, next to a preset's chain.
TEST(PlanetExtension, RegisteredFilterType) {
    EXPECT_TRUE(ChPlanetTerrainFactory::RegisterFilter("Terrace", [](ChTerrainFileEntry& entry, const ChPlanetTerrainFactory::Context&) {
        const double step = entry.Required<double>("Step");
        return chrono_types::make_shared<ChFunctionFilter>([step](double, double, double, double h) { return step * std::floor(h / step); });
    }));
    EXPECT_FALSE(ChPlanetTerrainFactory::RegisterFilter("Scale", nullptr));  // the module's own are not replaced

    const auto terraced = ChPlanetTerrainFile(WriteFile("terraced.json", R"({"Preset": "Moon", "Filters": [{"Type": "Preset"}, {"Type": "Terrace", "Step": 5}]})")).CreateSurface();
    const auto plain = ChMoon().CreateSurface();
    for (double lon : {-100.0, 0.0, 30.75}) {
        const double h = plain->GetElevation(lon, 20.19);
        EXPECT_DOUBLE_EQ(terraced->GetElevation(lon, 20.19), 5.0 * std::floor(h / 5.0));
    }
}

// So is a distribution of crater sizes.
TEST(PlanetExtension, RegisteredDistributionType) {
    struct Sparse : public ChSizeFrequency {
        explicit Sparse(double per_m2) : per_m2(per_m2) {}
        virtual double GetCumulative(double diameter) const override { return per_m2 / diameter; }
        double per_m2;
    };
    EXPECT_TRUE(ChPlanetTerrainFactory::RegisterDistribution("Sparse", [](ChTerrainFileEntry& entry, const ChPlanetTerrainFactory::Context&) {
        return chrono_types::make_shared<Sparse>(entry.Required<double>("Number"));
    }));
    const auto craters = [](const std::string& distribution) {
        return R"({"Preset": "Moon", "Filters": [{"Type": "Craters", "Diameters": [0.1], "Simple Depth Ratio": 0.2, "Distribution": )" + distribution + "}]}";
    };
    const ChPlanetTerrainFile file(WriteFile("sparse.json", craters(R"({"Type": "Minimum", "Distributions": [{"Type": "Sparse", "Number": 1e-4}, {"Type": "Neukum", "Age": 3.5}]})")));
    EXPECT_TRUE(file.CreateSurface()->FindFilter<ChCraterLayer>());
    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("wrong.json", craters(R"({"Type": "Sparse", "Nunber": 1})"))).CreateSurface(), std::invalid_argument);
}

// Elevation models of other sites join a catalog like the module's own.
TEST(PlanetExtension, MoonSiteDem) {
    ChMoon moon;
    moon.GetDems().Add(ChMoon::SiteDem("tycho", -11.4, -43.3));
    EXPECT_TRUE(moon.GetDems().GetSource("tycho").overlay);
    EXPECT_TRUE(moon.GetDems().GetEntry("tycho").download);
    EXPECT_TRUE(ChMoon::SiteDem("south", 0, -89).download);
    EXPECT_THROW(ChMoon::SiteDem("north", 0, 89), std::invalid_argument);
    EXPECT_THROW(ChMoon::SiteDem("between", 0, -70), std::invalid_argument);
}

// Code that wants rocks asks for a rock field, not for the module's layer, and finds it inside a wrapping filter.
TEST(PlanetExtension, RockFieldsAndShapes) {
    ChPlanetSurface surface(ChMoon().GetBody());
    EXPECT_FALSE(surface.FindFilter<ChRockField>());
    surface.AddFilter(chrono_types::make_shared<ChRegionFilter>(chrono_types::make_shared<OneRock>(), 0.0, 0.0, 10.0, 10.0));
    const auto field = surface.FindFilter<ChRockField>();
    ASSERT_TRUE(field);
    ASSERT_EQ(field->Query(1.0, 2.0, 3.0, 4.0, 0.0).size(), 1u);

    // The module's layer is found the same way
    const auto moon = ChMoon().CreateSurface();
    EXPECT_TRUE(moon->FindFilter<ChRockField>());
    EXPECT_EQ(moon->FindFilter<ChRockField>().get(), static_cast<ChRockField*>(moon->FindFilter<ChRockLayer>().get()));

    // A library with a shape of one's own after the module's
    ChRockShapeLibrary library = *ChRockShapeLibrary::GetDefault();
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    library.AddShape(chrono_types::make_shared<ChRockShape>(mesh, std::vector<ChVector3d>{{1, 0, 0}, {-1, 0, 0}, {0, 0.5, 0}, {0, 0, 0.25}, {0, 0, -0.25}}));
    EXPECT_EQ(library.GetNumShapes(), 13u);
    double below, height;
    library.GetShape(12).GetVerticalExtents(QUNIT, below, height);
    EXPECT_DOUBLE_EQ(below, 0.25);
    EXPECT_DOUBLE_EQ(height, 0.5);
    EXPECT_THROW(ChRockShapeLibrary().GetShape(0), std::out_of_range);
}

// Rock abundance varies from place to place within the spread asked for, and not at all without one.
TEST(PlanetExtension, RockCoverageIsPatchy) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChRockLayer::Params params = ChMoon::RockParams();
    const ChRockLayer even(body, params);
    params.coverage_spread = 4;
    const ChRockLayer patchy(body, params);
    double poorest = 1, richest = 0;
    for (int k = 0; k < 200; ++k) {
        const double lon = 30.0 + 0.01 * k, lat = 20.0 - 0.007 * k;
        EXPECT_DOUBLE_EQ(even.GetCoverage(lon, lat), params.coverage);
        poorest = std::min(poorest, patchy.GetCoverage(lon, lat));
        richest = std::max(richest, patchy.GetCoverage(lon, lat));
    }
    EXPECT_GE(poorest, params.coverage / 4 - 1e-12);
    EXPECT_LE(richest, params.coverage * 4 + 1e-12);
    EXPECT_GT(richest, 4 * poorest);
}

// Height maps made in memory join a raster stack as files do: an overlay fades into the base at its edges.
TEST(PlanetExtension, RastersInMemory) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChGeoTiffStack stack(body);

    ChRasterData base;  // the whole body at 2 degrees, level
    base.width = 181;
    base.height = 91;
    base.values.assign(static_cast<size_t>(base.width) * base.height, 0.0);
    base.geo_transform = {-180.0, 2.0, 0.0, 90.0, 0.0, -2.0};
    ChGeoTiffSource base_options;
    base_options.path = "level ground";
    stack.AddSource(base, base_options);

    ChRasterData plateau;  // 2 x 2 degrees at 0.01 degrees, 100 m up
    plateau.width = 201;
    plateau.height = 201;
    plateau.values.assign(static_cast<size_t>(plateau.width) * plateau.height, 100.0);
    plateau.geo_transform = {10.0, 0.01, 0.0, 12.0, 0.0, -0.01};
    ChGeoTiffSource plateau_options;
    plateau_options.path = "plateau";
    plateau_options.overlay = true;
    plateau_options.feather_m = 3000;
    stack.AddSource(plateau, plateau_options);
    EXPECT_EQ(stack.GetNumSources(), 2);

    EXPECT_NEAR(stack.GetHeight(11.0, 11.0, 5.0), 100.0, 1e-9);  // well inside the overlay, at any spacing
    EXPECT_NEAR(stack.GetHeight(40.0, -30.0, 1e-3), 0.0, 1e-9);   // far from it
    const double ramp = stack.GetHeight(10.05, 11.0, 1e-3);       // 5 pixels in from its west edge
    EXPECT_GT(ramp, 1.0);
    EXPECT_LT(ramp, 99.0);

    ChRasterData wrong = plateau;
    wrong.values.pop_back();
    EXPECT_THROW(stack.AddSource(wrong, plateau_options), std::runtime_error);
}

// A raster with a bowl in it, n x n pixels, for the sampling tests.
static ChRasterData Bowl(int n, std::array<double, 6> geo_transform, const std::string& srs = "") {
    ChRasterData raster;
    raster.width = raster.height = n;
    for (int row = 0; row < n; ++row)
        for (int column = 0; column < n; ++column)
            raster.values.push_back(0.1 * (column - 0.4 * n) * (column - 0.4 * n) + 0.07 * (row - 0.6 * n) * (row - 0.6 * n));
    raster.geo_transform = geo_transform;
    raster.srs = srs;
    return raster;
}

// A point of a raster stack is the sample a grid has there: inside an overlay, across its feathered edge, where there
// is no data, over a projected raster and across the dateline.
TEST(PlanetExtension, RasterPointsMatchGrids) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChGeoTiffStack stack(body);
    ChGeoTiffSource options;
    stack.AddSource(Bowl(121, {10.0, 0.05, 0.0, 14.0, 0.0, -0.05}), options);  // 10 to 16 east, 8 to 14 north
    stack.AddSource(Bowl(81, {179.0, 0.05, 0.0, 2.0, 0.0, -0.05}), options);   // across the dateline
    options.overlay = true;
    options.feather_m = 8000;
    stack.AddSource(Bowl(101, {12.0, 0.01, 0.0, 12.0, 0.0, -0.01}), options);
    const std::string polar = "+proj=stere +lat_0=90 +lon_0=0 +k=1 +R=1737400 +units=m +no_defs";
    stack.AddSource(Bowl(101, {-50000.0, 1000.0, 0.0, 50000.0, 0.0, -1000.0}, polar), options);

    int with_data = 0, without = 0;
    for (const ChGeoGrid& grid : {ChGeoGrid{11.8, 10.8, 0.031, 0.029, 48, 0.03}, ChGeoGrid{9.5, 7.5, 0.17, 0.17, 41, 0.2}, ChGeoGrid{178.7, -2.2, 0.11, 0.1, 43, 0.1},
                                  ChGeoGrid{-180.9, -1.0, 0.04, 0.04, 40, 0.04}, ChGeoGrid{0.0, 88.2, 3.1, 0.04, 44, 0.04}}) {
        std::vector<double> heights;
        stack.GetHeightGrid(grid, heights);
        for (int j = 0; j < grid.n; ++j)
            for (int i = 0; i < grid.n; ++i) {
                const double h = heights[static_cast<size_t>(j) * grid.n + i];
                const double lon = grid.lon0 + i * grid.step_lon, lat = grid.lat0 + j * grid.step_lat;
                const double point = stack.GetHeight(lon, lat, grid.spacing);
                ASSERT_EQ(std::isnan(h), std::isnan(point)) << "at (" << lon << ", " << lat << ")";
                if (std::isnan(h)) {
                    ++without;
                } else {
                    ++with_data;
                    EXPECT_NEAR(point, h, 1e-6) << "at (" << lon << ", " << lat << ")";
                }
            }
    }
    EXPECT_GT(with_data, 3000);
    EXPECT_GT(without, 500);
}

// A polar stereographic raster is read wherever it lies: over the pole itself, beside it, where its edge comes nearer
// the pole than its corners, and across the dateline.
TEST(PlanetExtension, PolarRasters) {
    const ChPlanetBody body = ChMoon().GetBody();
    const std::string polar = "+proj=stere +lat_0=-90 +lon_0=0 +k=1 +R=1737400 +units=m +no_defs";
    // A plane in the projection, 100 km across from its upper left corner
    const auto plane = [&](double left, double top) {
        ChRasterData raster;
        raster.width = raster.height = 101;
        raster.geo_transform = {left, 1000.0, 0.0, top, 0.0, -1000.0};
        raster.srs = polar;
        for (int row = 0; row < raster.height; ++row)
            for (int column = 0; column < raster.width; ++column)
                raster.values.push_back(1e-3 * (left + 1000.0 * column) + 2e-3 * (top - 1000.0 * row));
        return raster;
    };
    for (const auto& [left, top] : {std::pair{-50000.0, 50000.0}, std::pair{-50000.0, 160000.0}, std::pair{-50000.0, -60000.0}, std::pair{60000.0, 50000.0}}) {
        ChGeoTiffStack stack(body);
        stack.AddSource(plane(left, top), ChGeoTiffSource());
        for (double x = left + 5000; x < left + 95000; x += 7500)
            for (double y = top - 5000; y > top - 95000; y -= 7500) {
                const double lon = CH_RAD_TO_DEG * std::atan2(x, y);
                const double lat = -90.0 + CH_RAD_TO_DEG * 2 * std::atan(std::hypot(x, y) / (2 * body.GetRadius()));
                EXPECT_NEAR(stack.GetHeight(lon, lat, 1e-3), 1e-3 * x + 2e-3 * y, 1e-3) << "at (" << lon << ", " << lat << ")";
            }
    }
}

// The planets the module ships are presets like any other: each builds a surface with its own body and relief, by
// class or by name, and a grid of it equals its points.
TEST(PlanetExtension, ShippedPlanets) {
    for (const char* name : {"Earth", "Mars", "Moon"}) {
        const auto planet = ChPlanetPreset::Create(name);
        ASSERT_TRUE(planet) << name;
        const auto surface = planet->CreateSurface();
        EXPECT_EQ(surface->GetBody().GetName(), name);
        EXPECT_GT(surface->GetBody().GetSurfaceGravity(), 1.0);
        EXPECT_GT(surface->GetFilterChain()->GetNumFilters(), 0u);

        // Relief at the scale a vehicle feels: not level, and the same from a grid as from points
        const double step = 2.0 / surface->GetBody().GetMetersPerDegree();
        const ChGeoGrid grid{12.3, -4.5, step, step, 32, step};
        std::vector<double> heights;
        surface->GetElevationGrid(grid, heights);
        double lowest = 1e30, highest = -1e30, worst = 0;
        for (int j = 0; j < grid.n; ++j)
            for (int i = 0; i < grid.n; ++i) {
                const double h = heights[static_cast<size_t>(j) * grid.n + i];
                ASSERT_TRUE(std::isfinite(h)) << name;
                lowest = std::min(lowest, h);
                highest = std::max(highest, h);
                worst = std::max(worst, std::abs(h - surface->GetElevation(grid.lon0 + i * step, grid.lat0 + j * step, step)));
            }
        EXPECT_GT(highest - lowest, 0.05) << name;
        EXPECT_LT(worst, 1e-6) << name;
    }
    EXPECT_DOUBLE_EQ(ChEarth().GetBody().GetRadius(), ChEarth::kRadius);
    EXPECT_DOUBLE_EQ(ChMars().GetBody().GetSurfaceGravity(), ChMars::kGravity);
    EXPECT_TRUE(ChMars().GetDems().GetEntries().empty());  // Mars has no elevation models
    EXPECT_FALSE(ChEarth().CreateSurface()->FindFilter<ChCraterLayer>());
    EXPECT_TRUE(ChMars().CreateSurface()->FindFilter<ChCraterLayer>());
}

// The shipped site on Earth: the terrain file of the Mars Desert Research Station stands on its elevation model, at
// the station's height, with only fine relief added.
TEST(PlanetExtension, MarsDesertResearchStation) {
    const ChEarth earth;
    if (!earth.GetDems().IsAvailable(ChEarth::DEM_MDRS))
        GTEST_SKIP() << "not downloaded to " << earth.GetDems().GetDirectory();
    const auto site = ChPlanetTerrainFile(GetChronoDataFile("planet/earth/mdrs.json")).CreateSurface();
    EXPECT_EQ(site->GetBody().GetName(), "Earth");
    const double lon = -110.7919, lat = 38.4064;
    const double data = site->GetDataElevation(lon, lat);
    EXPECT_NEAR(data, 1373.0, 3.0);                            // the model's height at the station
    EXPECT_NEAR(site->GetElevation(lon, lat), data, 5.0);     // the filters add meters, not hills
    EXPECT_TRUE(std::isnan(site->GetDataElevation(lon + 1.0, lat)));  // off the model: the level fallback
    EXPECT_NEAR(site->GetElevation(lon + 1.0, lat), 1389.0, 5.0);
}

// The shipped site near the Moon's south pole: its terrain file stands on both polar models, and the relief added is
// what they are too coarse for.
TEST(PlanetExtension, MonsMouton) {
    const ChMoon moon;
    if (!moon.GetDems().IsAvailable(ChMoon::DEM_SOUTH_POLE) || !moon.GetDems().IsAvailable(ChMoon::DEM_MONS_MOUTON))
        GTEST_SKIP() << "not downloaded to " << moon.GetDems().GetDirectory();
    const ChPlanetTerrainFile file(GetChronoDataFile("planet/moon/mons_mouton.json"));
    const auto surface = file.CreateSurface();
    ASSERT_TRUE(file.GetSite());
    const double lon = file.GetSite()->x(), lat = file.GetSite()->y();
    const double data = surface->GetDataElevation(lon, lat);
    EXPECT_NEAR(data, 6469.0, 5.0);
    EXPECT_NEAR(surface->GetElevation(lon, lat), data, 10.0);
    // Shackleton: 21 km across with its rim through the pole, and more than 3 km deep
    EXPECT_GT(surface->GetDataElevation(0.0, -90.0) - surface->GetDataElevation(129.8, -89.67), 3000.0);
}

// A terrain file can name the place it is about.
TEST(PlanetExtension, SiteInATerrainFile) {
    EXPECT_FALSE(ChPlanetTerrainFile(WriteFile("nowhere.json", R"({"Preset": "Moon"})")).GetSite());
    const ChPlanetTerrainFile file(WriteFile("somewhere.json", R"({"Preset": "Moon", "Site": {"Longitude": 31.5, "Latitude": -85.25}})"));
    ASSERT_TRUE(file.GetSite());
    EXPECT_EQ(file.GetSite()->x(), 31.5);
    EXPECT_EQ(file.GetSite()->y(), -85.25);
    EXPECT_TRUE(file.CreateSurface());
    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("off.json", R"({"Preset": "Moon", "Site": {"Longitude": 0, "Latitude": 91}})")), std::invalid_argument);
}

// A terrain file can name an image of the ground for a renderer; the surface is the same with or without it.
TEST(PlanetExtension, GroundImageInATerrainFile) {
    EXPECT_TRUE(ChPlanetTerrainFile(WriteFile("plain.json", R"({"Preset": "Moon"})")).GetGroundImage().IsEmpty());
    const ChPlanetTerrainFile file(WriteFile("pictured.json", R"({"Preset": "Moon",
        "Imagery": {"File": "site.jpg", "Min Longitude": 30, "Min Latitude": 20, "Max Longitude": 31, "Max Latitude": 20.5}})"));
    const ChGroundImage& image = file.GetGroundImage();
    EXPECT_EQ(image.file, ::testing::TempDir() + "site.jpg");  // beside the terrain file
    EXPECT_TRUE(image.Contains(30.75, 20.19));
    EXPECT_FALSE(image.Contains(31.5, 20.19));
    EXPECT_TRUE(file.CreateSurface());
    EXPECT_THROW(ChPlanetTerrainFile(WriteFile("upside.json", R"({"Preset": "Moon",
        "Imagery": {"File": "site.jpg", "Min Longitude": 31, "Min Latitude": 20, "Max Longitude": 30, "Max Latitude": 20.5}})")), std::invalid_argument);
}

// A preset may have an image of its whole body. The Moon's is shipped, and a preset that says nothing has none.
TEST(PlanetExtension, GroundImageOfAPreset) {
    EXPECT_TRUE(Pebble().GetGroundImage().IsEmpty());
    const ChMoon moon;
    const ChGroundImage image = moon.GetGroundImage();
    ASSERT_FALSE(image.IsEmpty());
    EXPECT_TRUE(image.Contains(-180, -90));
    EXPECT_TRUE(image.Contains(180, 90));
    if (!moon.GetDems().IsAvailable(ChMoon::DEM_GLOBAL_LOW_RES))
        GTEST_SKIP() << "not downloaded to " << moon.GetDems().GetDirectory();
    EXPECT_TRUE(std::ifstream(image.file).good()) << image.file;
}

// A preset goes over elevation data of any kind, not only rasters.
TEST(PlanetExtension, PresetOnSamplerOfOnesOwn) {
    const Pebble pebble;
    const auto surface = pebble.CreateSurface(chrono_types::make_shared<ChElevationFunction>([](double lon, double) { return lon; }));
    EXPECT_DOUBLE_EQ(surface->GetElevation(10.0, 20.0), 17.0);  // the data, then the preset's filters
}

// A model's file can come from anywhere, and one that could not be made whole is not left behind.
TEST(PlanetExtension, DownloadOfOnesOwn) {
    const std::filesystem::path directory = std::filesystem::path(::testing::TempDir()) / "dem_catalog_of_ones_own";
    std::filesystem::remove_all(directory);
    int made = 0;
    ChDemEntry good{"good", "good.tif"}, broken{"broken", "broken.tif"};
    good.download = [&made](const std::string& path) { std::ofstream(path) << "raster " << ++made; };
    broken.download = [](const std::string& path) {
        std::ofstream(path) << "half a ras";
        throw std::runtime_error("the line went dead");
    };
    ChDemCatalog dems;
    dems.SetDirectory(directory.string());
    dems.Add(good);
    dems.Add(broken);
    EXPECT_FALSE(dems.IsAvailable("good"));
    EXPECT_TRUE(std::filesystem::exists(dems.Fetch("good").path));
    dems.Fetch("good");
    EXPECT_EQ(made, 1);
    EXPECT_THROW(dems.Fetch("broken"), std::runtime_error);
    EXPECT_FALSE(dems.IsAvailable("broken"));
    EXPECT_EQ(std::distance(std::filesystem::directory_iterator(directory), std::filesystem::directory_iterator()), 1);
    std::filesystem::remove_all(directory);
}

namespace {

// Ground that a blast lowers by a meter over a square degree, and leaves smooth.
class Blast : public ChDynamicFilter {
  public:
    void Fire() { m_version = NextVersion(); }
    virtual double Apply(double lon, double lat, double, double height) const override { return m_version && Hits(lon, lat) ? height - 1 : height; }
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override {
        if (m_version > since)
            region.Include(ChGeoRegion{0, 0, 1, 1});
        return m_version;
    }
    virtual double GetFlattening(double lon, double lat, double) const override { return m_version && Hits(lon, lat) ? 1 : 0; }

  private:
    static bool Hits(double lon, double lat) { return lon >= 0 && lon <= 1 && lat >= 0 && lat <= 1; }
    std::uint64_t m_version = 0;
};

// Every tile in the color of its level.
class LevelPainter : public ChTilePainter {
  public:
    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override { look.colors.assign(tile.vertices.size(), ChColor(0.1f * tile.level, 0, 0)); }
};

}  // namespace

// A renderer learns from a tile what a filter the module does not know changed there.
TEST(PlanetExtension, DynamicFilterOfOnesOwn) {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Moon", 1737400.0));
    auto blast = chrono_types::make_shared<Blast>();
    surface->AddFilter(blast);
    ChPlanetQuadtree quadtree(surface, 1);
    quadtree.SetMaxZoom(6);
    const ChVector3d camera = surface->GetBody().ToCartesian(0.5, 0.5, 5000);
    quadtree.Update(camera);
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        EXPECT_TRUE(tile->changes.empty());

    blast->Fire();
    quadtree.Update(camera);
    size_t lowered = 0, untouched = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        if (tile->changes.empty()) {
            ++untouched;
            continue;
        }
        ASSERT_EQ(tile->changes.size(), tile->vertices.size());
        for (size_t k = 0; k < tile->vertices.size(); ++k) {
            const ChVector2d at = tile->GetLonLat(tile->vertices[k]);
            const double expected = at.x() >= 0 && at.x() <= 1 && at.y() >= 0 && at.y() <= 1 ? -1 : 0;
            if (std::min({std::abs(at.x()), std::abs(at.x() - 1), std::abs(at.y()), std::abs(at.y() - 1)}) < 1e-4)
                continue;  // on the edge, either will do
            ASSERT_NEAR(tile->changes[k].own, expected, 1e-6);
            lowered += expected < 0;
        }
    }
    EXPECT_GT(lowered, 1000u);
    EXPECT_GT(untouched, 0u);
}

// Painters decide how the ground looks, one after the other.
TEST(PlanetExtension, PainterOfOnesOwn) {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Moon", 1737400.0));
    const ChSiteFrame site = surface->MakeSiteFrame(0.5, 0.5);
    ChSystemNSC sys;
    auto quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface, 1);
    ChPlanetVisualMesh terrain(&sys, quadtree, site);
    terrain.SetMaxDistance(1e6);
    const std::string whole = WriteFile("whole.jpg", ""), part = WriteFile("part.jpg", "");
    terrain.AddPainter(chrono_types::make_shared<ChImagePainter>(ChGroundImage{whole, -180, -90, 180, 90}));
    terrain.AddPainter(chrono_types::make_shared<ChImagePainter>(ChGroundImage{part, 0.4, 0.4, 0.6, 0.6}));
    EXPECT_THROW(ChImagePainter(ChGroundImage{"no such image.jpg", 0, 0, 1, 1}), std::runtime_error);
    terrain.AddPainter(chrono_types::make_shared<LevelPainter>());
    terrain.Update(ChVector3d(0, 0, 2000), 0);

    std::set<std::shared_ptr<ChVisualMaterial>> materials;
    std::set<std::string> images;
    for (const auto& instance : terrain.GetBody()->GetVisualModel()->GetShapeInstances()) {
        const auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(instance.shape);
        ASSERT_TRUE(shape);
        EXPECT_EQ(shape->GetMesh()->GetCoordsColors().size(), shape->GetMesh()->GetNumVertices());
        for (const ChVector2d& uv : shape->GetMesh()->GetCoordsUV())
            ASSERT_TRUE(uv.x() >= 0 && uv.x() <= 1 && uv.y() >= 0 && uv.y() <= 1);
        materials.insert(shape->GetMaterial(0));
        images.insert(shape->GetMaterial(0)->GetKdTexture());
    }
    EXPECT_EQ(images, (std::set<std::string>{whole, part}));
    EXPECT_EQ(materials.size(), 2u);  // shared by the tiles alike, not one to a tile
}

// Rocks take their sizes from any distribution, as craters do.
TEST(PlanetExtension, RockSizesOfOnesOwn) {
    ChRockLayer::Params p;
    p.distribution = chrono_types::make_shared<ChPowerLawSizeFrequency>(0.001, 2.0);  // 0.001 D^-2 to the square meter
    p.bin_edges_m = {0.5, 1.0, 2.0};
    const ChPlanetBody moon("Moon", 1737400.0);
    const ChRockLayer rocks(moon, p);
    const double side = 0.05, side_m = side * moon.GetMetersPerDegree();
    const double expected = (0.001 / 0.25 - 0.001 / 4) * side_m * side_m;
    EXPECT_NEAR(rocks.Query(0, 0, side, side, 0).size() / expected, 1.0, 0.05);

    p.coverage = 0.02;
    EXPECT_THROW(ChRockLayer(moon, p), std::invalid_argument);
    EXPECT_TRUE(ChPlanetTerrainFile(WriteFile("rocks.json", R"({"Preset": "Moon", "Filters": [{"Type": "Rocks", "Distribution": {"Type": "Power Law", "Coefficient": 0.001, "Slope": 2}}]})"))
                    .CreateSurface()
                    ->FindFilter<ChRockField>());
}

// The rocks of any field become bodies, of a kind of one's own.
TEST(PlanetExtension, RockBodiesOfOnesOwn) {
    struct LooseRocks : public ChRockBodies {
        using ChRockBodies::ChRockBodies;
        virtual std::shared_ptr<ChBody> CreateBody(const ChRockInstance& rock, const ChRockShape& shape, const ChFrame<>& frame) const override {
            auto body = ChRockBodies::CreateBody(rock, shape, frame);
            body->SetFixed(false);
            body->SetMass(100);
            return body;
        }
    };
    struct RockAtOrigin : public OneRock {
        virtual std::vector<ChRockInstance> Query(double, double, double, double, double) const override { return OneRock::Query(0, 0, 0, 0, 0); }
    };
    auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Moon", 1737400.0));
    surface->AddFilter(chrono_types::make_shared<RockAtOrigin>());
    const ChSiteFrame site = surface->MakeSiteFrame(0, 0);
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    LooseRocks rocks(&sys, surface, site, ChContactMaterial::DefaultMaterial(ChContactMethod::NSC), 0.6);
    EXPECT_EQ(rocks.Update(ChVector3d(0, 0, 0), 100), 1);
    EXPECT_EQ(rocks.Update(ChVector3d(0, 0, 0), 100), 0);
    ASSERT_EQ(sys.GetBodies().size(), 1u);
    EXPECT_FALSE(sys.GetBodies()[0]->IsFixed());
}
