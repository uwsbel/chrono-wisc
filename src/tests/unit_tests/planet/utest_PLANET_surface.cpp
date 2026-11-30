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
// The planet surface as one height function: a grid evaluation agrees with a
// point evaluation, the cached static stage plus the dynamic filters agrees
// with the whole chain, and the DEM stack gives one ground at every zoom.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChRotation.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/planets/moon/ChMoonDem.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

// Largest difference between a grid evaluation and point evaluations of the same samples.
double GridPointDifference(const ChPlanetSurface& surface, const ChGeoGrid& grid, int zoom) {
    std::vector<double> heights;
    surface.GetElevationGrid(grid, zoom, heights);
    double worst = 0;
    for (int j = 0; j < grid.n; ++j)
        for (int i = 0; i < grid.n; ++i) {
            const double point = surface.GetElevationAtZoom(grid.lon0 + i * grid.step_lon, grid.lat0 + j * grid.step_lat, zoom, grid.spacing);
            worst = std::max(worst, std::abs(point - heights[static_cast<size_t>(j) * grid.n + i]));
        }
    return worst;
}

}  // namespace

// The Moon's preset chain (swell, craters, rocks, roughness) on grids from the equator to near a pole, at a spacing
// that resolves kilometer craters and one that resolves boulders. Toward the poles a crater spans more of the
// longitude lattice it is scattered on, which both evaluations must follow.
TEST(PlanetSurface, GridMatchesPoints) {
    const auto surface = moon::CreateSurface();
    for (double lat : {0.0, 20.19, -45.0, 70.0, -85.0, 89.0}) {
        const double cos_lat = std::cos(lat * CH_DEG_TO_RAD);
        for (double step : {1e-2, 1e-5}) {
            const ChGeoGrid grid{30.75, lat, step / cos_lat, step, 24, step};
            EXPECT_LT(GridPointDifference(*surface, grid, 10), 1e-6) << "latitude " << lat << ", step " << step << " degrees";
        }
    }
}

// A grid that crosses the dateline is evaluated sample by sample, to the same heights.
TEST(PlanetSurface, GridAcrossDateline) {
    const auto surface = moon::CreateSurface();
    const ChGeoGrid grid{179.9, 10.0, 0.01, 0.01, 24, 0.01};
    EXPECT_LT(GridPointDifference(*surface, grid, 8), 1e-6);
}

// The renderer caches the static stage of a tile and re-runs only the dynamic filters when ruts change.
TEST(PlanetSurface, StaticPlusDynamicIsWhole) {
    const auto ground = moon::CreateSurface();
    const double lon = 30.75, lat = 20.19;
    const ChSiteFrame site = ground->MakeSiteFrame(lon, lat);
    auto ruts = chrono_types::make_shared<ChDeformationFilter>(site, 0.05);
    std::vector<std::pair<ChVector2i, double>> deltas;
    for (int i = -20; i <= 20; ++i)
        deltas.push_back({ChVector2i(i, 0), -0.03});
    ASSERT_EQ(ruts->SetDeltas(deltas), deltas.size());
    const auto drawn = ground->CreateView(ruts);
    ASSERT_TRUE(drawn->HasDynamicFilters());
    ASSERT_FALSE(ground->HasDynamicFilters());

    const double step = 0.02 / ground->GetBody().GetMetersPerDegree();
    const ChGeoGrid grid{lon - 16 * step, lat - 16 * step, step, step, 33, step};
    std::vector<double> whole, staged, undisturbed;
    drawn->GetElevationGrid(grid, 15, whole);
    drawn->GetStaticElevationGrid(grid, 15, staged);
    ground->GetElevationGrid(grid, 15, undisturbed);
    ASSERT_EQ(staged, undisturbed);
    drawn->ApplyDynamicFilters(grid, staged);
    EXPECT_EQ(staged, whole);

    // The ruts are in the drawn surface and not in the one physics samples.
    double deepest = 0;
    for (size_t k = 0; k < whole.size(); ++k)
        deepest = std::min(deepest, whole[k] - undisturbed[k]);
    EXPECT_NEAR(deepest, -0.03, 1e-3);
}

// A raster laid over a base is read wherever a query meets it, whatever the zoom asked, so a coarse tile and a
// fine one that meet inside it stand on the same ground.
TEST(PlanetSurface, DemStackIsOneGroundAtEveryZoom) {
    if (!moon::IsDemAvailable(moon::Dem::GLOBAL_LOW_RES) || !moon::IsDemAvailable(moon::Dem::APOLLO17_LANDING_SITE))
        GTEST_SKIP() << "the shipped Moon DEMs are not in " << moon::DataDir();
    ChPlanetSurface surface(moon::Body());
    moon::AddDem(surface, moon::Dem::GLOBAL_LOW_RES);
    moon::AddDem(surface, moon::Dem::APOLLO17_LANDING_SITE);
    const double lon = 30.75, lat = 20.19;
    const auto reference = surface.GetDataElevation(lon, lat, 15);
    ASSERT_TRUE(reference.has_value());
    for (int zoom : {0, 2, 3, 5, 9, 17}) {
        const auto height = surface.GetDataElevation(lon, lat, zoom);
        ASSERT_TRUE(height.has_value()) << "zoom " << zoom;
        EXPECT_DOUBLE_EQ(*height, *reference) << "zoom " << zoom;
    }
    // Far from the site only the global model answers.
    EXPECT_TRUE(surface.GetDataElevation(-120.0, -40.0, 15).has_value());
}

// The level-of-detail schedule only accepts root tiles that cover the body in whole tiles.
TEST(PlanetSurface, RootTilesMustCoverTheBody) {
    EXPECT_THROW(ChLevelOfDetail(16.0), std::invalid_argument);
    EXPECT_THROW(ChLevelOfDetail(0.0), std::invalid_argument);
    EXPECT_NO_THROW(ChLevelOfDetail(15.0));
    EXPECT_NO_THROW(ChLevelOfDetail(22.5));
    EXPECT_NO_THROW(ChLevelOfDetail(180.0));
}

// Each rock shape has unit radius, so a rock's radius is its scale, and its hull and vertical extents describe the
// mesh that is drawn.
TEST(PlanetSurface, RockShapesAreUnitSized) {
    for (int id = 0; id < ChRockShape::kCount; ++id) {
        const ChRockShape& shape = ChRockShape::Get(id);
        EXPECT_EQ(&shape, &ChRockShape::Get(id + ChRockShape::kCount));

        const auto& vertices = shape.GetMesh()->GetCoordsVertices();
        ASSERT_FALSE(vertices.empty());
        EXPECT_EQ(shape.GetMesh()->GetIndicesVertices().size() * 3, vertices.size());
        double below, height;
        shape.GetVerticalExtents(QUNIT, below, height);
        double radius = 0;
        for (const ChVector3d& v : vertices) {
            radius = std::max(radius, v.Length());
            EXPECT_GT(v.z(), -below - 0.05) << "shape " << id;
            EXPECT_LT(v.z(), height - below + 0.05) << "shape " << id;
        }
        EXPECT_NEAR(radius, 1.0, 1e-9) << "shape " << id;

        EXPECT_GE(shape.GetHullPoints().size(), 12u);
        for (const ChVector3d& p : shape.GetHullPoints())
            EXPECT_LE(p.Length(), 1.0 + 1e-9) << "shape " << id;

        // Turned upside down, the shape reaches as far below as it rose above
        double below_flipped, height_flipped;
        shape.GetVerticalExtents(QuatFromAngleX(CH_PI), below_flipped, height_flipped);
        EXPECT_NEAR(height_flipped, height, 1e-9);
        EXPECT_NEAR(below_flipped, height - below, 1e-9);
    }
}
