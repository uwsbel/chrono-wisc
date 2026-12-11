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
// A TerrainGen terrain as the ground of a planet surface: built only where the adapters are
// (CH_PLANET_ENABLE_TERRAINGEN).
//
// =============================================================================

#include <cmath>
#include <fstream>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChDataPath.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChPlanetTerrainFile.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/terraingen/ChTerrainGenFile.h"
#include "chrono_planet/terraingen/ChTerrainGenRocks.h"
#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

std::string ConfigFile() {
    return GetChronoDataFile("planet/moon/terraingen_config.json");
}

}  // namespace

// The terrain answers as a sampler: with relief, and the same from a grid as from points, which is what lets
// physics and a renderer share it. To the centimeter, not the bit: with TerrainGen 0.3.0 a grid of its crater layer
// and the points of that grid differ by up to 9 mm, and a quadtree's tiles by up to 3 cm (its source and its
// boulders agree to single precision).
TEST(PlanetTerrainGen, GridMatchesPoints) {
    const ChPlanetBody body = ChMoon().GetBody();
    const auto sampler = chrono_types::make_shared<ChTerrainGenSampler>(body, ConfigFile());
    ChPlanetSurface surface(body);
    surface.SetSampler(sampler);
    for (double lat : {0.0, 20.19, -45.0}) {
        for (double step : {1e-2, 1e-4, 1e-6}) {
            const ChGeoGrid grid{30.75, lat, step, step, 24, step};
            std::vector<double> heights;
            surface.GetElevationGrid(grid, heights);
            double lowest = 1e30, highest = -1e30, worst = 0;
            for (int j = 0; j < grid.n; ++j)
                for (int i = 0; i < grid.n; ++i) {
                    const double h = heights[static_cast<size_t>(j) * grid.n + i];
                    ASSERT_TRUE(std::isfinite(h));
                    lowest = std::min(lowest, h);
                    highest = std::max(highest, h);
                    worst = std::max(worst, std::abs(h - surface.GetElevation(grid.lon0 + i * step, grid.lat0 + j * step, step)));
                }
            EXPECT_GT(highest - lowest, 1e-4) << "latitude " << lat << ", step " << step;
            EXPECT_LT(worst, 2e-2) << "latitude " << lat << ", step " << step;
        }
    }
}

// A quadtree on the surface draws what a physics query finds.
TEST(PlanetTerrainGen, MeshCarriesTheSurface) {
    const ChPlanetBody body = ChMoon().GetBody();
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
    surface->SetSampler(chrono_types::make_shared<ChTerrainGenSampler>(body, ConfigFile()));
    const double lon = 30.75, lat = 20.19;
    ChPlanetQuadtree quadtree(surface, 2);
    quadtree.SetMaxZoom(12);
    quadtree.Update(body.ToCartesian(lon, lat, surface->GetElevation(lon, lat) + 2.0));
    int checked = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        if (tile->level < 9)
            continue;
        const double lon0 = tile->uvMin[0] * 360.0 - 180.0, lat0 = tile->uvMin[1] * 180.0 - 90.0, width = tile->uvSize[0] * 360.0, height = tile->uvSize[1] * 180.0;
        const int divisions = ChLevelOfDetail::GetDivisions(tile->level), side = divisions + 1;
        for (int j = 0; j < side; j += 9)
            for (int i = 0; i < side; i += 9) {
                const float* v = &tile->vertexData[(static_cast<size_t>(j) * side + i) * ChTileMesh::kFloatsPerVertex];
                const double drawn = ChVector3d(tile->centerX + v[0], tile->centerY + v[1], tile->centerZ + v[2]).Length() - body.GetRadius();
                EXPECT_NEAR(drawn, surface->GetElevationAtZoom(lon0 + width * i / divisions, lat0 + height * j / divisions, tile->level), 5e-2);
                ++checked;
            }
    }
    EXPECT_GT(checked, 500);
}

// The terrain's boulders come as a rock field, and a terrain file names the terrain.
TEST(PlanetTerrainGen, RocksAndTerrainFile) {
    const ChPlanetBody body = ChMoon().GetBody();
    const ChTerrainGenSampler sampler(body, ConfigFile());
    ChTerrainGenRocks rocks(body, sampler.GetTerrain());
    rocks.SetModelsOnly(false);
    const double span = 100.0 / body.GetMetersPerDegree();
    const auto all = rocks.Query(30.75, 20.19, 30.75 + span, 20.19 + span, 0.0);
    EXPECT_GT(all.size(), 0u);
    for (const auto& rock : all) {
        EXPECT_GE(rock.lonDeg, 30.75);
        EXPECT_LT(rock.lonDeg, 30.75 + span);
        EXPECT_GT(rock.radiusM, 0.0f);
    }
    EXPECT_LE(rocks.Query(30.75, 20.19, 30.75 + span, 20.19 + span, 0.5).size(), all.size());
    ChRockField& field = rocks;
    EXPECT_GT(field.GetMaxRadius(), 0.0);

    // A body the terrain does not lie on is refused
    EXPECT_THROW(ChTerrainGenSampler(ChPlanetBody("Mars", 3389500.0), ConfigFile()), std::invalid_argument);
    EXPECT_THROW(ChTerrainGenSampler(body, "no_such_config.json"), std::runtime_error);

    RegisterTerrainGenTypes();
    RegisterTerrainGenTypes();  // again does no harm
    const auto surface = ReadSurfaceJSON(GetChronoDataFile("planet/moon/terraingen.json"));
    EXPECT_EQ(surface->GetBody().GetName(), "Moon");
    EXPECT_DOUBLE_EQ(surface->GetElevation(30.75, 20.19, 1e-5), *sampler.GetHeight(30.75, 20.19, 1e-5));

    // A point's height does not depend on what was asked before it
    const double first = *sampler.GetHeight(30.7512, 20.1934, 1e-5);
    for (int k = 0; k < 200; ++k)
        sampler.GetHeight(30.75 + 1e-4 * k, 20.19 - 3e-5 * k, 1e-5);
    EXPECT_DOUBLE_EQ(*sampler.GetHeight(30.7512, 20.1934, 1e-5), first);
}
