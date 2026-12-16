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
#include <fstream>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChDataPath.h"

#include "chrono_planet/ChPlanetTerrainFile.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/planets/mars/ChMars.h"
#include "chrono_planet/planets/moon/ChMoon.h"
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
    Pebble() { AddDem({"survey", "pebble_survey.tif", false, "a survey nobody flew"}); }
    virtual ChPlanetBody GetBody() const override { return ChPlanetBody("Pebble", 5000.0, 0.01); }
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain() const override {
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
        rock.lonDeg = min_lon;
        rock.latDeg = min_lat;
        rock.radiusM = 1.0f;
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

    EXPECT_EQ(planet.GetDems().size(), 1u);
    EXPECT_FALSE(planet.IsDemAvailable("survey"));
    EXPECT_THROW(planet.GetDem("no such model"), std::invalid_argument);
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
    if (!moon.IsDemAvailable(ChMoon::DEM_GLOBAL_LOW_RES) || !moon.IsDemAvailable(ChMoon::DEM_APOLLO17_LANDING_SITE))
        GTEST_SKIP() << "the shipped Moon DEMs are not in " << moon.GetDataDir();
    const auto from_file = ReadSurfaceJSON(GetChronoDataFile("planet/moon/apollo17.json"));
    const auto from_code = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_LANDING_SITE});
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
    const auto surface = ReadSurfaceJSON(WriteFile("vesta.json", R"({
        "Body": {"Name": "Vesta", "Radius": 262700, "Gravity": 0.25},
        "Zoom": 12,
        "Sampler": {"Type": "Constant", "Height": 100},
        "Filters": [{"Type": "Scale", "Scale": 2, "Offset": 1},
                    {"Type": "Region", "Filter": {"Type": "Clamp", "Min": 0, "Max": 50},
                     "Min Longitude": 0, "Min Latitude": 0, "Max Longitude": 10, "Max Latitude": 10}]
    })"));
    EXPECT_EQ(surface->GetBody().GetName(), "Vesta");
    EXPECT_DOUBLE_EQ(surface->GetBody().GetSurfaceGravity(), 0.25);
    EXPECT_EQ(surface->GetZoom(), 12);
    EXPECT_DOUBLE_EQ(surface->GetElevation(-50.0, -20.0), 201.0);  // outside the region
    EXPECT_DOUBLE_EQ(surface->GetElevation(5.0, 5.0), 50.0);       // inside it, clamped

    EXPECT_THROW(ReadSurfaceJSON(WriteFile("typo.json", R"({"Preset": "Moon", "Filters": [{"Type": "Roughness", "Slope RSM": 0.02}]})")), std::invalid_argument);
    EXPECT_THROW(ReadSurfaceJSON(WriteFile("type.json", R"({"Preset": "Moon", "Filters": [{"Type": "Dunes"}]})")), std::invalid_argument);
    EXPECT_THROW(ReadSurfaceJSON(WriteFile("planet.json", R"({"Zoom": 12})")), std::invalid_argument);
    EXPECT_THROW(ReadSurfaceJSON(::testing::TempDir() + "no_such_file.json"), std::runtime_error);
}

// A filter type registered by the user is named in a file like the module's own, next to a preset's chain.
TEST(PlanetExtension, RegisteredFilterType) {
    EXPECT_TRUE(ChPlanetTerrainFactory::RegisterFilter("Terrace", [](const rapidjson::Value& entry, const ChPlanetTerrainFactory::Context&) {
        ChPlanetTerrainFactory::CheckMembers(entry, "filter \"Terrace\"", {"Step"});
        const double step = entry["Step"].GetDouble();
        return chrono_types::make_shared<ChFunctionFilter>([step](double, double, double, double h) { return step * std::floor(h / step); });
    }));
    EXPECT_FALSE(ChPlanetTerrainFactory::RegisterFilter("Scale", nullptr));  // the module's own are not replaced

    const auto terraced = ReadSurfaceJSON(WriteFile("terraced.json", R"({"Preset": "Moon", "Filters": [{"Type": "Preset"}, {"Type": "Terrace", "Step": 5}]})"));
    const auto plain = ChMoon().CreateSurface();
    for (double lon : {-100.0, 0.0, 30.75}) {
        const double h = plain->GetElevation(lon, 20.19);
        EXPECT_DOUBLE_EQ(terraced->GetElevation(lon, 20.19), 5.0 * std::floor(h / 5.0));
    }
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
    EXPECT_TRUE(ChMars().GetDems().empty());  // no elevation model is shipped for Mars
    EXPECT_FALSE(ChEarth().CreateSurface()->FindFilter<ChCraterLayer>());
    EXPECT_TRUE(ChMars().CreateSurface()->FindFilter<ChCraterLayer>());
}

// The shipped site on Earth: the terrain file of the Mars Desert Research Station stands on its elevation model, at
// the station's height, with only fine relief added.
TEST(PlanetExtension, MarsDesertResearchStation) {
    const ChEarth earth;
    if (!earth.IsDemAvailable(ChEarth::DEM_MDRS))
        GTEST_SKIP() << "the shipped Earth DEM is not in " << earth.GetDataDir();
    const auto site = ReadSurfaceJSON(earth.GetDataDir() + "mdrs.json");
    EXPECT_EQ(site->GetBody().GetName(), "Earth");
    const double lon = -110.7919, lat = 38.4064;
    const double data = site->GetDataElevation(lon, lat);
    EXPECT_NEAR(data, 1373.0, 3.0);                            // the model's height at the station
    EXPECT_NEAR(site->GetElevation(lon, lat), data, 5.0);     // the filters add meters, not hills
    EXPECT_TRUE(std::isnan(site->GetDataElevation(lon + 1.0, lat)));  // off the model: the level fallback
    EXPECT_NEAR(site->GetElevation(lon + 1.0, lat), 1389.0, 5.0);
}

// A terrain file can name an image of the ground for a renderer; the surface is the same with or without it.
TEST(PlanetExtension, GroundImageInATerrainFile) {
    ChGroundImage image;
    EXPECT_FALSE(ReadGroundImageJSON(WriteFile("plain.json", R"({"Preset": "Moon"})"), image));
    const std::string path = WriteFile("pictured.json", R"({"Preset": "Moon",
        "Imagery": {"File": "site.jpg", "Min Longitude": 30, "Min Latitude": 20, "Max Longitude": 31, "Max Latitude": 20.5}})");
    ASSERT_TRUE(ReadGroundImageJSON(path, image));
    EXPECT_EQ(image.file, ::testing::TempDir() + "site.jpg");  // beside the terrain file
    EXPECT_TRUE(image.Contains(30.75, 20.19));
    EXPECT_FALSE(image.Contains(31.5, 20.19));
    EXPECT_TRUE(ReadSurfaceJSON(path));
    EXPECT_THROW(ReadGroundImageJSON(WriteFile("upside.json", R"({"Preset": "Moon",
        "Imagery": {"File": "site.jpg", "Min Longitude": 31, "Min Latitude": 20, "Max Longitude": 30, "Max Latitude": 20.5}})"), image), std::invalid_argument);
}
