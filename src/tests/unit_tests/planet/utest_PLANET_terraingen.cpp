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
// A TerrainGen terrain as the ground of a planet surface: built only where the adapters are
// (CH_PLANET_ENABLE_TERRAINGEN).
//
// =============================================================================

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

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/terraingen/ChTerrainGenAlbedo.h"
#include "chrono_planet/terraingen/ChTerrainGenRocks.h"
#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

std::string ConfigFile() {
    return GetChronoDataFile("planet/moon/terraingen_config.json");
}

// Boulders, all of them models, without a source of their own.
std::string BouldersFile() {
    return GetChronoDataFile("planet/moon/terraingen_boulders.json");
}

// A configuration, written here, of layers that change the heights and have no source of their own: craters up to 4 km,
// roughness, and boulders that are all models.
std::string LayersFile() {
    const std::string file = (std::filesystem::temp_directory_path() / "utest_PLANET_terraingen_layers.json").string();
    std::ofstream(file) << R"({
        "schema_version": 1,
        "body": {"type": "sphere", "radius_m": 1737400},
        "layers": [
            {"type": "craters", "min_diameter_m": 2.5, "max_diameter_m": 4000},
            {"type": "craters", "seed": 2, "density": {"type": "hartmann"}, "ages": {"type": "freshness"}, "degradation": {"type": "freshness"},
             "min_diameter_m": 0.4, "max_diameter_m": 2.5},
            {"type": "roughness", "rms_slope": 0.08, "hurst": 0.8, "max_wavelength_m": 8, "min_wavelength_m": 0.03},
            {"type": "boulders", "min_diameter_m": 0.1, "model_threshold": {"min_diameter_m": 0.1}}
        ]
    })";
    return file;
}

// The layers of LayersFile with an albedo: craters' bright material, without rays, which take a minute, and splotches.
std::string AlbedoFile() {
    const std::string file = (std::filesystem::temp_directory_path() / "utest_PLANET_terraingen_albedo.json").string();
    std::string config;
    std::getline(std::ifstream(LayersFile()), config, '\0');
    config.erase(config.rfind('}'));
    std::ofstream(file) << config << R"(, "albedo": {"source": {"type": "synthetic"}, "layers": [{"type": "craters", "rays": {"enabled": false}}, {"type": "splotches"}]}})";
    return file;
}

// Smooth hills that stand for an elevation model with a sample every 100 m.
class Hills : public ChElevationSampler {
  public:
    explicit Hills(const ChPlanetBody& body) : m_resolution(100.0 / body.GetMetersPerDegree()) {}
    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override {
        grid.ForEach([&](size_t k, double lon, double lat) { heights[k] = 800.0 * std::sin(3 * lon * CH_DEG_TO_RAD) * std::cos(2 * lat * CH_DEG_TO_RAD); });
    }
    virtual double GetResolution(double, double) const override { return m_resolution; }

  private:
    double m_resolution;
};

}  // namespace

// The terrain answers as a sampler: with relief, and the same from a grid as from points, which is what lets
// physics and a renderer share it. To the centimeter, not the bit: with TerrainGen 0.3.0 a grid of its crater layer
// and the points of that grid differ by up to 9 mm (its source and its boulders agree to single precision).
TEST(PlanetTerrainGen, GridMatchesPoints) {
    const ChPlanetBody body = ChMoon::GetBody();
    const ChPlanetSurface surface(body, chrono_types::make_shared<ChTerrainGenSampler>(body, ConfigFile()));
    for (double lat : {0.0, 20.19, -45.0})
        for (double step : {1e-2, 1e-4, 1e-6}) {
            const ChGeoGrid grid{30.75, lat, step, step, 24, 24, step};
            std::vector<double> heights;
            surface.GetElevationGrid(grid, heights);
            const auto [lowest, highest] = std::minmax_element(heights.begin(), heights.end());
            EXPECT_GT(*highest - *lowest, 1e-4) << "latitude " << lat << ", step " << step;
            EXPECT_LT(GridPointDifference(surface, grid), 2e-2) << "latitude " << lat << ", step " << step;
        }
}

// The boulders that the terrain leaves for models come as a rock field, and a point's height does not depend on what was
// asked before it.
TEST(PlanetTerrainGen, RocksAndErrors) {
    const ChPlanetBody body = ChMoon::GetBody();
    const ChTerrainGenSampler sampler(body, ConfigFile());
    const ChTerrainGenRocks rocks(body, sampler.GetTerrain());
    const double span = 100.0 / body.GetMetersPerDegree();
    for (const auto& rock : rocks.Query(30.75, 20.19, 30.75 + span, 20.19 + span, 0.0)) {
        EXPECT_GE(rock.lon, 30.75);
        EXPECT_LT(rock.lon, 30.75 + span);
        EXPECT_GT(rock.radius, 0.0f);
        EXPECT_LE(rock.radius, rocks.GetMaxRadius());
    }

    const double first = sampler.GetHeight(30.7512, 20.1934, 1e-5);
    for (int k = 0; k < 200; ++k)
        sampler.GetHeight(30.75 + 1e-4 * k, 20.19 - 3e-5 * k, 1e-5);
    EXPECT_DOUBLE_EQ(sampler.GetHeight(30.7512, 20.1934, 1e-5), first);

    EXPECT_THROW(ChTerrainGenSampler(ChPlanetBody("Mars", 3389500.0), ConfigFile()), std::invalid_argument);
    EXPECT_THROW(ChTerrainGenSampler(body, "no_such_config.json"), std::runtime_error);
}

// The layers of a configuration go on heights that Chrono has. A grid too coarse to show any of them is those heights
// and no more, and takes no longer for the boulders; a fine one has the layers' relief, the same from a grid as from
// points.
TEST(PlanetTerrainGen, LayersOnChronoHeights) {
    const ChPlanetBody body = ChMoon::GetBody();
    const auto hills = chrono_types::make_shared<Hills>(body);
    const auto ground = chrono_types::make_shared<ChTerrainGenSampler>(body, LayersFile(), hills);
    const ChPlanetSurface surface(body, ground);
    const ChPlanetSurface bare(body, hills);
    const double meter = 1.0 / body.GetMetersPerDegree();

    for (double step : {20000 * meter, 2000 * meter}) {  // the first is 1300 km wide
        const ChGeoGrid grid{20.0, -30.0, step, step, 65, 65, step};
        std::vector<double> with_layers, without;
        surface.GetElevationGrid(grid, with_layers);
        bare.GetElevationGrid(grid, without);
        for (size_t k = 0; k < without.size(); ++k)
            ASSERT_NEAR(with_layers[k], without[k], 1e-3) << "step " << step / meter << " m, sample " << k;  // (single precision)
    }

    for (double step : {5 * meter, 0.25 * meter}) {
        const ChGeoGrid grid{30.75, -30.0, step, step, 48, 48, step};
        std::vector<double> with_layers, without;
        surface.GetElevationGrid(grid, with_layers);
        bare.GetElevationGrid(grid, without);
        double largest = 0;
        for (size_t k = 0; k < without.size(); ++k)
            largest = std::max(largest, std::abs(with_layers[k] - without[k]));
        EXPECT_GT(largest, 0.02) << "step " << step / meter << " m";
        EXPECT_LT(GridPointDifference(surface, grid), 2e-2) << "step " << step / meter << " m";
    }

    // A configuration with a source of its own cannot go on other heights
    EXPECT_THROW(ChTerrainGenSampler(body, ConfigFile(), hills), std::runtime_error);
}

// A grid worked out on a graphics card is the processor's, to the precision of a float at these heights. Where
// TerrainGen finds no card it can use, both are the processor's.
TEST(PlanetTerrainGen, GpuGridsMatchTheProcessors) {
    const ChPlanetBody body = ChMoon::GetBody();
    const auto hills = chrono_types::make_shared<Hills>(body);
    ChTerrainGenSampler ground(body, LayersFile(), hills);
    const double meter = 1.0 / body.GetMetersPerDegree();

    for (double step : {200 * meter, 5 * meter, 0.25 * meter}) {
        const ChGeoGrid grid{30.75, -30.0, step, step, 48, 48, step};
        std::vector<double> processor(grid.GetNumSamples()), card(grid.GetNumSamples());
        ground.SetUseGpu(false);
        ground.GetHeightGrid(grid, processor);
        ground.SetUseGpu(true);
        ground.GetHeightGrid(grid, card);
        for (size_t k = 0; k < card.size(); ++k)
            ASSERT_NEAR(card[k], processor[k], 2e-3) << "step " << step / meter << " m, sample " << k;
    }
}

// The boulders that are models come as rocks, the same ones whatever the rectangle asked: a query is cut into cells
// that are listed apart.
TEST(PlanetTerrainGen, RocksDoNotDependOnTheQuery) {
    const ChPlanetBody body = ChMoon::GetBody();
    const auto ground = chrono_types::make_shared<ChTerrainGenSampler>(body, BouldersFile(), chrono_types::make_shared<Hills>(body));
    const ChTerrainGenRocks rocks(body, ground->GetTerrain());
    const double lon = 30.75, lat = -30.0;
    const double span_lat = 250.0 / body.GetMetersPerDegree(), span_lon = span_lat / std::cos(lat * CH_DEG_TO_RAD);

    const std::vector<ChRockInstance> all = rocks.Query(lon, lat, lon + span_lon, lat + span_lat, 0.0);  // 3 x 3 cells
    ASSERT_GT(all.size(), 1000u);
    std::set<std::uint64_t> ids;
    size_t large = 0;
    for (const ChRockInstance& rock : all) {
        EXPECT_TRUE(ids.insert(rock.id).second);  // each once
        EXPECT_GE(rock.lon, lon);
        EXPECT_LT(rock.lon, lon + span_lon);
        EXPECT_GE(rock.lat, lat);
        EXPECT_LT(rock.lat, lat + span_lat);
        EXPECT_GE(rock.radius, 0.05f);  // the smallest of the configuration is 0.1 m across
        EXPECT_LE(rock.radius, rocks.GetMaxRadius());
        large += rock.radius >= 0.25f;
    }
    EXPECT_GT(large, 0u);
    EXPECT_EQ(rocks.Query(lon, lat, lon + span_lon, lat + span_lat, 0.25).size(), large);

    // Four rectangles of other sizes that make up the same ground, each a single cell
    std::set<std::uint64_t> pieces;
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j) {
            const double lon0 = i == 0 ? lon : lon + 0.37 * span_lon, lon1 = i == 0 ? lon + 0.37 * span_lon : lon + span_lon;
            const double lat0 = j == 0 ? lat : lat + 0.39 * span_lat, lat1 = j == 0 ? lat + 0.39 * span_lat : lat + span_lat;
            for (const ChRockInstance& rock : rocks.Query(lon0, lat0, lon1, lat1, 0.0))
                EXPECT_TRUE(pieces.insert(rock.id).second);
        }
    EXPECT_EQ(pieces, ids);
}

// The albedo of a configuration comes as the brightness of the ground about a site: about 1, with the splotches and the
// craters' bright material in it, the same from a grid as from points, without a step where a raster ends, and 1 past
// the last. Kept in a file, it is read from there the next time, unless the file was kept for another site.
TEST(PlanetTerrainGen, AlbedoAsBrightness) {
    const ChPlanetBody body = ChMoon::GetBody();
    const auto ground = chrono_types::make_shared<ChTerrainGenSampler>(body, AlbedoFile(), chrono_types::make_shared<Hills>(body));
    const double lon = 30.75, lat = -30.0, meter = 1.0 / body.GetMetersPerDegree();
    const std::string kept = (std::filesystem::temp_directory_path() / "utest_PLANET_terraingen.albedo").string();
    std::filesystem::remove(kept);

    // Pixels of 0.5 m: a raster 512 m wide, and one of 2048 m that reaches 400 m and more from the site
    const ChTerrainGenAlbedo::Site site{lon, lat, 400, 0.5};
    const ChTerrainGenAlbedo albedo(body, AlbedoFile(), ground->GetTerrain(), site, kept);
    ASSERT_EQ(albedo.GetNumRasters(), 2u);

    const ChGeoGrid near_site{lon - 100 * meter, lat - 100 * meter, 2 * meter, 2 * meter, 100, 100, 0.5 * meter};
    std::vector<float> brightness;
    albedo.GetBrightness(near_site, brightness);
    double sum = 0, lowest = 1e9, highest = 0;
    near_site.ForEach([&](size_t k, double at_lon, double at_lat) {
        ASSERT_EQ(brightness[k], albedo.GetBrightness(at_lon, at_lat, 0.5));
        sum += brightness[k];
        lowest = std::min<double>(lowest, brightness[k]);
        highest = std::max<double>(highest, brightness[k]);
    });
    EXPECT_NEAR(sum / brightness.size(), 1.0, 0.05);
    EXPECT_LT(lowest, 0.98);  // a dark splotch
    EXPECT_GT(highest, 1.02);

    // Across the side of the finer raster, 256 m north of the site, and that of the wider one
    for (double north : {256.0, 1024.0})
        for (double east : {-90.0, 0.0, 37.0}) {
            const double at_lon = lon + east * meter, at_lat = lat + north * meter;
            EXPECT_NEAR(albedo.GetBrightness(at_lon, at_lat - 0.01 * meter, 0.5), albedo.GetBrightness(at_lon, at_lat + 0.01 * meter, 0.5), 1e-3);
        }
    EXPECT_EQ(albedo.GetBrightness(lon, lat + 1100 * meter, 0.5), 1.0f);
    EXPECT_EQ(albedo.GetBrightness(lon + 180, -lat, 0.5), 1.0f);

    // Looked at coarsely, the ground is read from the wider raster, which has less in it
    EXPECT_NE(albedo.GetBrightness(lon + 20 * meter, lat + 20 * meter, 0.5), albedo.GetBrightness(lon + 20 * meter, lat + 20 * meter, 8.0));

    // The file is what the next one is made of: with every value of it changed to 2, so is the brightness
    const auto size = std::filesystem::file_size(kept);
    const size_t values = 2 * static_cast<size_t>(ChTerrainGenAlbedo::kPixels) * ChTerrainGenAlbedo::kPixels;
    ASSERT_GT(size, values * sizeof(float));
    {
        std::fstream file(kept, std::ios::binary | std::ios::in | std::ios::out);
        file.seekp(size - values * sizeof(float));
        const std::vector<float> twos(values, 2.0f);
        file.write(reinterpret_cast<const char*>(twos.data()), values * sizeof(float));
    }
    EXPECT_EQ(ChTerrainGenAlbedo(body, AlbedoFile(), ground->GetTerrain(), site, kept).GetBrightness(lon, lat, 0.5), 2.0f);
    // ... but not of one for another site, which is worked out and takes the file's place
    const ChTerrainGenAlbedo::Site other{lon, lat, 100, 0.5};
    const ChTerrainGenAlbedo moved(body, AlbedoFile(), ground->GetTerrain(), other, kept);
    EXPECT_EQ(moved.GetNumRasters(), 1u);
    EXPECT_NEAR(moved.GetBrightness(lon, lat, 0.5), albedo.GetBrightness(lon, lat, 0.5), 0.05);  // over another mean
    EXPECT_LT(std::filesystem::file_size(kept), size);
    std::filesystem::remove(kept);

    // A configuration without an albedo
    const auto bare = chrono_types::make_shared<ChTerrainGenSampler>(body, LayersFile(), chrono_types::make_shared<Hills>(body));
    EXPECT_THROW(ChTerrainGenAlbedo(body, LayersFile(), bare->GetTerrain(), site), std::runtime_error);
}
