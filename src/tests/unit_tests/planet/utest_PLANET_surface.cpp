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
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChRotation.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/procedural/ChRockLayer.h"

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
    const auto surface = ChMoon().CreateSurface();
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
    const auto surface = ChMoon().CreateSurface();
    const ChGeoGrid grid{179.9, 10.0, 0.01, 0.01, 24, 0.01};
    EXPECT_LT(GridPointDifference(*surface, grid, 8), 1e-6);
}

// The renderer caches the static stage of a tile and re-runs only the dynamic filters when ruts change.
TEST(PlanetSurface, StaticPlusDynamicIsWhole) {
    const auto ground = ChMoon().CreateSurface();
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
    const ChMoon moon;
    if (!moon.IsDemAvailable(ChMoon::DEM_GLOBAL_LOW_RES) || !moon.IsDemAvailable(ChMoon::DEM_APOLLO17_LANDING_SITE))
        GTEST_SKIP() << "the shipped Moon DEMs are not in " << moon.GetDataDir();
    auto stack = chrono_types::make_shared<ChGeoTiffStack>(moon.GetBody());
    stack->AddSource(moon.GetDemSource(ChMoon::DEM_GLOBAL_LOW_RES));
    stack->AddSource(moon.GetDemSource(ChMoon::DEM_APOLLO17_LANDING_SITE));
    ChPlanetSurface surface(moon.GetBody());
    surface.SetSampler(stack);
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
    const auto library = ChRockShapeLibrary::GetDefault();
    const int count = static_cast<int>(library->GetNumShapes());
    EXPECT_EQ(count, 12);
    for (int id = 0; id < count; ++id) {
        const ChRockShape& shape = library->GetShape(id);
        EXPECT_EQ(&shape, &library->GetShape(id + count));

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

// Ruts fade out of queries too coarse to carry them, between spacings the filter lets the caller set.
TEST(PlanetSurface, RutFadeSpacingsCanBeSet) {
    const ChPlanetBody body = ChMoon().GetBody();
    const ChSiteFrame site(body, 30.75, 20.19, 0.0);
    ChDeformationFilter ruts(site, 0.02);
    ruts.SetDeltas({{ChVector2i(0, 0), -0.03}});
    const double node_deg = 0.02 / body.GetMetersPerDegree();

    // A query 3 node spacings apart is halfway through the default fade, from 2 to 4 node spacings
    const double halfway = ruts.Apply(30.75, 20.19, 3 * node_deg, 0.0);
    EXPECT_LT(halfway, -0.001);
    EXPECT_GT(halfway, -0.029);

    ruts.SetFadeSpacings(4.0, 8.0);
    EXPECT_NEAR(ruts.Apply(30.75, 20.19, 3 * node_deg, 0.0), -0.03, 1e-9);  // now applied in full

    EXPECT_THROW(ruts.SetFadeSpacings(4.0, 4.0), std::invalid_argument);
    EXPECT_THROW(ruts.SetFadeSpacings(0.0, 4.0), std::invalid_argument);
}

// The rock layer's bed and burial parameters are checked, and the burial depth follows min_bury.
TEST(PlanetSurface, RockLayerParameters) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChRockLayer::Params params;
    params.coverage = 0.03;
    ChRockInstance rock;
    rock.radiusM = 0.5f;
    rock.buryFrac = 0.0f;
    EXPECT_NEAR(ChRockLayer(body, params).GetCenterRise(rock, 0.4, 0.8), 0.4 - 0.10, 1e-12);
    params.min_bury = 0.25;
    EXPECT_NEAR(ChRockLayer(body, params).GetCenterRise(rock, 0.4, 0.8), 0.4 - 0.25, 1e-12);

    params.bed_radius = 2.0;  // past what the layer's neighbor search covers
    EXPECT_THROW(ChRockLayer(body, params), std::invalid_argument);
}
