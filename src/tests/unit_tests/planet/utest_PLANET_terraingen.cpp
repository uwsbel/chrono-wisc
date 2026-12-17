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
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChDataPath.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/terraingen/ChTerrainGenRocks.h"
#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

std::string ConfigFile() {
    return GetChronoDataFile("planet/moon/terraingen_config.json");
}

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
