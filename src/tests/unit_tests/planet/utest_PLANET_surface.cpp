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
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/filters/ChScaleFilter.h"
#include "chrono_planet/filters/ChRegionFilter.h"
#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChMinimumSizeFrequency.h"
#include "chrono_planet/procedural/ChNeukumSizeFrequency.h"
#include "chrono_planet/procedural/ChPowerLawSizeFrequency.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/procedural/SphereLattice.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

// Largest difference between a grid evaluation and point evaluations of the same samples.
double GridPointDifference(const ChPlanetSurface& surface, const ChGeoGrid& grid) {
    std::vector<double> heights;
    surface.GetElevationGrid(grid, heights);
    double worst = 0;
    for (int j = 0; j < grid.n; ++j)
        for (int i = 0; i < grid.n; ++i) {
            const double point = surface.GetElevation(grid.lon0 + i * grid.step_lon, grid.lat0 + j * grid.step_lat, grid.spacing);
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
            EXPECT_LT(GridPointDifference(*surface, grid), 1e-6) << "latitude " << lat << ", step " << step << " degrees";
        }
    }
}

// A grid that crosses the dateline is evaluated sample by sample, to the same heights.
TEST(PlanetSurface, GridAcrossDateline) {
    const auto surface = ChMoon().CreateSurface();
    const ChGeoGrid grid{179.9, 10.0, 0.01, 0.01, 24, 0.01};
    EXPECT_LT(GridPointDifference(*surface, grid), 1e-6);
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
    ChGeoRegion changed, unchanged;
    EXPECT_GT(drawn->GetChanges(0, changed), 0u);
    EXPECT_FALSE(changed.IsEmpty());
    EXPECT_EQ(ground->GetChanges(0, unchanged), 0u);
    EXPECT_TRUE(unchanged.IsEmpty());

    const double step = 0.02 / ground->GetBody().GetMetersPerDegree();
    const ChGeoGrid grid{lon - 16 * step, lat - 16 * step, step, step, 33, step};
    std::vector<double> whole, staged, undisturbed;
    drawn->GetElevationGrid(grid, whole);
    drawn->GetStaticElevationGrid(grid, staged);
    ground->GetElevationGrid(grid, undisturbed);
    ASSERT_EQ(staged, undisturbed);
    drawn->ApplyDynamicFilters(grid, staged);
    EXPECT_EQ(staged, whole);

    // The ruts are in the drawn surface and not in the one physics samples.
    double deepest = 0;
    for (size_t k = 0; k < whole.size(); ++k)
        deepest = std::min(deepest, whole[k] - undisturbed[k]);
    EXPECT_NEAR(deepest, -0.03, 1e-3);
}

// A filter that changes at run time is found inside the filters built on it: here a tide, in a region, in a chain.
TEST(PlanetSurface, DynamicFilterInsideOthers) {
    class Tide : public ChDynamicFilter {
      public:
        void Set(double level) {
            m_level = level;
            m_version = NextVersion();
        }
        virtual double Apply(double, double, double, double height) const override { return std::max(height, m_level); }
        virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override {
            if (m_version > since) {
                region.Include(-180, -90);
                region.Include(180, 90);
            }
            return m_version;
        }

      private:
        double m_level = -1e9;
        std::uint64_t m_version = 0;
    };
    ChPlanetSurface surface(ChPlanetBody("Ball", 1737400.0));
    const auto tide = chrono_types::make_shared<Tide>();
    const auto chain = chrono_types::make_shared<ChFilterChain>();
    chain->AddFilter(chrono_types::make_shared<ChScaleFilter>(1.0, 3.0));
    chain->AddFilter(chrono_types::make_shared<ChRegionFilter>(tide, 10.0, 10.0, 11.0, 11.0));
    surface.AddFilter(chain);

    const ChGeoGrid grid{9.95, 10.4, 0.01, 0.01, 12, 0.01};  // over the region's west edge
    std::vector<double> fixed, staged, whole;
    surface.GetStaticElevationGrid(grid, fixed);
    EXPECT_EQ(fixed, std::vector<double>(fixed.size(), 3.0));

    ChGeoRegion changed;
    const std::uint64_t before = surface.GetChanges(0, changed);
    EXPECT_TRUE(changed.IsEmpty());
    tide->Set(8.0);
    const std::uint64_t after = surface.GetChanges(before, changed);
    EXPECT_GT(after, before);
    EXPECT_FALSE(changed.IsEmpty());
    ChGeoRegion seen;
    EXPECT_EQ(surface.GetChanges(after, seen), after);
    EXPECT_TRUE(seen.IsEmpty());

    staged = fixed;
    surface.ApplyDynamicFilters(grid, staged);
    surface.GetElevationGrid(grid, whole);
    EXPECT_EQ(staged, whole);
    EXPECT_DOUBLE_EQ(whole.front(), 3.0);
    EXPECT_DOUBLE_EQ(whole.back(), 8.0);
}

// A raster laid over a base is read wherever a query meets it, whatever the spacing asked, so a coarse tile and a
// fine one that meet inside it stand on the same ground.
TEST(PlanetSurface, DemStackIsOneGroundAtEverySpacing) {
    const ChMoon moon;
    if (!moon.IsDemAvailable(ChMoon::DEM_GLOBAL_LOW_RES) || !moon.IsDemAvailable(ChMoon::DEM_APOLLO17_LANDING_SITE))
        GTEST_SKIP() << "the shipped Moon DEMs are not in " << moon.GetDataDir();
    auto stack = chrono_types::make_shared<ChGeoTiffStack>(moon.GetBody());
    stack->AddSource(moon.GetDemSource(ChMoon::DEM_GLOBAL_LOW_RES));
    stack->AddSource(moon.GetDemSource(ChMoon::DEM_APOLLO17_LANDING_SITE));
    ChPlanetSurface surface(moon.GetBody());
    surface.SetSampler(stack);
    const double lon = 30.75, lat = 20.19;
    const double reference = surface.GetDataElevation(lon, lat);
    ASSERT_FALSE(std::isnan(reference));
    for (double spacing : {5.0, 0.5, 0.05, 1e-3, 1e-6}) {
        EXPECT_DOUBLE_EQ(surface.GetDataElevation(lon, lat, spacing), reference) << "spacing " << spacing;
    }
    // Far from the site only the global model answers.
    EXPECT_FALSE(std::isnan(surface.GetDataElevation(-120.0, -40.0)));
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

// With several base rasters, the spacing asked picks one: the coarsest that is still as fine as the spacing, and the
// finest when none is. A sampler is asked by spacing alone, so physics and a renderer asking alike get one ground.
TEST(PlanetSurface, BaseRasterBySpacing) {
    ChGeoTiffStack stack(ChMoon().GetBody());
    auto level = [](double pixel_deg, double height) {
        ChRasterData raster;
        raster.width = static_cast<int>(360.0 / pixel_deg) + 1;
        raster.height = static_cast<int>(180.0 / pixel_deg) + 1;
        raster.values.assign(static_cast<size_t>(raster.width) * raster.height, height);
        raster.geo_transform = {-180.0, pixel_deg, 0.0, 90.0, 0.0, -pixel_deg};
        return raster;
    };
    ChGeoTiffSource options;
    options.path = "coarse";
    stack.AddSource(level(4.0, 100.0), options);  // 4 degree pixels
    options.path = "fine";
    stack.AddSource(level(0.5, 200.0), options);  // half degree pixels
    EXPECT_DOUBLE_EQ(stack.GetHeight(10.0, 10.0, 8.0), 100.0);   // the coarse one holds all a sampling this coarse shows
    EXPECT_DOUBLE_EQ(stack.GetHeight(10.0, 10.0, 1.0), 200.0);   // only the fine one is fine enough
    EXPECT_DOUBLE_EQ(stack.GetHeight(10.0, 10.0, 0.01), 200.0);  // neither is: the finest
    EXPECT_DOUBLE_EQ(stack.GetHeight(10.0, 10.0, 0.0), 200.0);   // no spacing asked: the finest
}

// The published distributions give the published numbers.
TEST(PlanetSurface, SizeFrequencyDistributions) {
    // Neukum, Ivanov and Hartmann (2001): 8.38e-4 craters of 1 km or more per km^2 on a surface 1 Gyr old
    const ChNeukumSizeFrequency one_gyr(1.0);
    EXPECT_NEAR(one_gyr.GetCumulative(1000.0) * 1e6, 5.44e-14 * (std::exp(6.93) - 1.0) + 8.38e-4, 1e-12);
    // Far more on older ground (about 21 times as many at 3.8 Gyr), and more small craters than large at any age
    EXPECT_NEAR(ChNeukumSizeFrequency(3.8).GetCumulative(1000.0) * 1e6, 5.44e-14 * (std::exp(6.93 * 3.8) - 1.0) + 8.38e-4 * 3.8, 1e-10);
    EXPECT_GT(ChNeukumSizeFrequency(3.8).GetCumulative(1000.0), 20.0 * one_gyr.GetCumulative(1000.0));
    double last = 1e30;
    for (double diameter = 1.0; diameter < 1e6; diameter *= 1.5) {
        const double n = one_gyr.GetCumulative(diameter);
        EXPECT_LT(n, last) << "at " << diameter << " m";  // also past both ends of the fit
        last = n;
    }
    // Trask's equilibrium, and the lesser of the two: production for large craters, equilibrium for small
    const auto equilibrium = chrono_types::make_shared<ChPowerLawSizeFrequency>(std::pow(10.0, -1.1), 2.0);
    EXPECT_NEAR(equilibrium->GetCumulative(10.0), 7.943e-4, 1e-6);
    const ChMinimumSizeFrequency found(chrono_types::make_shared<ChNeukumSizeFrequency>(3.5), equilibrium);
    EXPECT_DOUBLE_EQ(found.GetCumulative(5.0), equilibrium->GetCumulative(5.0));
    EXPECT_DOUBLE_EQ(found.GetCumulative(50000.0), ChNeukumSizeFrequency(3.5).GetCumulative(50000.0));
    EXPECT_THROW(ChNeukumSizeFrequency(5.0), std::invalid_argument);
    EXPECT_THROW(ChPowerLawSizeFrequency(1.0, 0.0), std::invalid_argument);
}

// A crater layer given a distribution lays down craters in its numbers: counted over a stretch of ground, the
// craters at least each class's diameter across are as many as the distribution says, within what chance allows.
TEST(PlanetSurface, CratersFollowTheirDistribution) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChCraterLayer::Params params = ChMoon::CraterParams();
    params.densities.clear();
    params.diameters_km = {1.6, 0.8, 0.4, 0.2, 0.1};
    params.distribution = chrono_types::make_shared<ChPowerLawSizeFrequency>(0.02, 2.0);  // a quarter of equilibrium
    const ChCraterLayer layer(body, params);
    ASSERT_EQ(layer.GetNumClasses(), 5);
    EXPECT_GT(layer.GetClassDensity(0), 0.0);
    EXPECT_LT(layer.GetClassDensity(0), 1.0);  // within what the lattice holds, so nothing is capped

    // Three degrees a side on the equator, where the layer's cells are square
    const double side_deg = 3.0, side_m = side_deg * body.GetMetersPerDegree();
    const auto craters = layer.Query(10.0, -1.5, 10.0 + side_deg, 1.5, 0.0);
    for (double diameter : {1600.0, 800.0, 400.0, 200.0, 100.0}) {
        int counted = 0;
        for (const auto& crater : craters)
            counted += crater.diameterM >= 0.5 * diameter ? 1 : 0;  // the class of this diameter and all above it
        // None larger than the largest class are laid down
        const double expected = (params.distribution->GetCumulative(0.5 * diameter) - params.distribution->GetCumulative(1600.0)) * side_m * side_m;
        EXPECT_NEAR(counted, expected, 4.0 * std::sqrt(expected) + 0.02 * expected) << "craters of " << 0.5 * diameter << " m or more";
    }

    // A distribution and densities together are refused
    params.densities.assign(5, 0.2);
    EXPECT_THROW(ChCraterLayer(body, params), std::invalid_argument);
}

// The cells features are scattered in cover the sphere, and the cells a cap is given hold every point of it: a
// feature within reach of a query is always found, on a face, across an edge and at a corner of the cube.
TEST(PlanetSurface, SphereLatticeFindsEveryCellOfACap) {
    for (int n : {1, 7, 64}) {
        const field::SphereLattice lattice(CH_PI_2 / n);
        ASSERT_EQ(lattice.cellsPerSide(), n);
        unsigned state = 12345u;
        auto random = [&]() {
            state = state * 1664525u + 1013904223u;
            return (state >> 8) / 16777216.0;
        };
        for (int trial = 0; trial < 400; ++trial) {
            // A point of the lattice by its cell, and a cap around a point at most `radius` from it
            const int face = static_cast<int>(random() * 6) % 6, i = static_cast<int>(random() * n) % n, j = static_cast<int>(random() * n) % n;
            // Corners and edges of the cube often: the first trials sit on them
            const double u = trial < 60 ? (trial % 2 ? n - 1e-9 : 1e-9) : i + random(), v = trial < 30 ? (trial % 3 ? n - 1e-9 : 1e-9) : j + random();
            const ChVector3d point = lattice.direction(face, u, v);
            EXPECT_NEAR(point.Length(), 1.0, 1e-12);
            const double radius = lattice.cellAngle() * (0.05 + 3.0 * random());
            // A center within the radius of the point: turned from it by a part of the radius about a random axis
            ChVector3d axis = Vcross(point, ChVector3d(random() - 0.5, random() - 0.5, random() - 0.5));
            axis.Normalize();
            const ChVector3d center = QuatFromAngleAxis(0.98 * radius * random(), axis).Rotate(point);
            bool found = false;
            lattice.forEachCellInCap(center, radius, [&](int f, int ci, int cj) {
                EXPECT_TRUE(ci >= 0 && ci < n && cj >= 0 && cj < n);
                found = found || (f == face && ci == std::min(static_cast<int>(u), n - 1) && cj == std::min(static_cast<int>(v), n - 1));
            });
            EXPECT_TRUE(found) << "n " << n << ", face " << face << ", (" << u << ", " << v << "), radius " << radius;
        }
        // Cells are largest at the middle of a face
        EXPECT_NEAR(lattice.relativeArea(0.5 * n, 0.5 * n), 1.0, 1e-12);
        EXPECT_NEAR(lattice.relativeArea(0.0, 0.5 * n), std::sqrt(0.5), 1e-12);
    }
}

// Craters are as many to the square kilometer at every latitude: scattered in cells of nearly equal size over the
// sphere, not in cells of longitude and latitude that crowd toward the poles.
TEST(PlanetSurface, CratersAreEquallyDenseAtEveryLatitude) {
    const ChPlanetBody body = ChMoon().GetBody();
    ChCraterLayer::Params params = ChMoon::CraterParams();
    params.diameters_km = {0.8, 0.4, 0.2};
    params.densities = {0.3, 0.3, 0.3};
    const ChCraterLayer layer(body, params);
    const double side_m = 60000.0, side_lat = side_m / body.GetMetersPerDegree();
    const double per_cell = 0.3 * side_m * side_m;  // craters expected of a class whose cells are 1 m across
    const double expected = per_cell * (1 / (2000.0 * 2000.0) + 1 / (1000.0 * 1000.0) + 1 / (500.0 * 500.0));
    for (double lat : {0.0, 35.26, 60.0, 80.0, -85.0}) {  // 35.26: by a corner of the cube, at longitude 45
        for (double lon : {45.0, 0.0, 170.0}) {
            const double side_lon = side_lat / std::cos(lat * CH_DEG_TO_RAD);  // the same ground at every latitude
            const size_t counted = layer.Query(lon - 0.5 * side_lon, lat - 0.5 * side_lat, lon + 0.5 * side_lon, lat + 0.5 * side_lat, 0.0).size();
            EXPECT_NEAR(static_cast<double>(counted), expected, 5.0 * std::sqrt(expected) + 0.03 * expected) << "at (" << lon << ", " << lat << ")";
        }
    }
}

// Craters and rocks are scattered in the cells of a cube around the body. Where two of its faces meet, and where
// three do, the ground is as whole as anywhere: a grid over an edge or a corner equals its points, and no rock is
// given twice or dropped.
TEST(PlanetSurface, WholeAcrossTheCubesEdgesAndCorners) {
    // The Moon's craters, rocks and roughness. Its swell is left out: it is single-precision noise, good to some
    // 0.02 mm of its 700 m, which a row of samples on latitude -0 against +0 is enough to show.
    const ChMoon moon;
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(moon.GetBody());
    surface->AddFilter(chrono_types::make_shared<ChCraterLayer>(moon.GetBody(), ChMoon::CraterParams()));
    surface->AddFilter(chrono_types::make_shared<ChRockLayer>(moon.GetBody(), ChMoon::RockParams()));
    surface->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(moon.GetBody(), ChMoon::RoughnessParams()));
    const double corner_lat = std::atan(std::sqrt(0.5)) * CH_RAD_TO_DEG;  // 35.26: where three faces meet, at longitude 45
    for (const auto& [lon, lat] : std::vector<std::pair<double, double>>{{45.0, 0.0}, {0.0, 45.0}, {45.0, corner_lat}, {-135.0, -corner_lat}, {135.0, 10.0}, {90.0, 45.0}}) {
        for (double step : {2e-2, 2e-4, 2e-6}) {
            const ChGeoGrid grid{lon - 12 * step, lat - 12 * step, step, step, 24, step};
            EXPECT_LT(GridPointDifference(*surface, grid), 1e-6) << "at (" << lon << ", " << lat << "), step " << step << " degrees";
        }
        // Rocks of four quarters of a square are those of the square, each once
        const auto rocks = surface->FindFilter<ChRockLayer>();
        const double half = 2e-4;
        size_t quarters = 0;
        for (double dx : {-half, 0.0})
            for (double dy : {-half, 0.0})
                quarters += rocks->Query(lon + dx, lat + dy, lon + dx + half, lat + dy + half, 0.0).size();
        EXPECT_EQ(quarters, rocks->Query(lon - half, lat - half, lon + half, lat + half, 0.0).size()) << "at (" << lon << ", " << lat << ")";
        EXPECT_GT(quarters, 10u);
    }
}

// Rocks are as many to the square meter at every latitude.
TEST(PlanetSurface, RocksAreEquallyDenseAtEveryLatitude) {
    const ChPlanetBody body = ChMoon().GetBody();
    const ChRockLayer layer(body, ChMoon::RockParams());
    const double side_m = 150.0, side_lat = side_m / body.GetMetersPerDegree();
    std::vector<double> counts;
    for (double lat : {0.0, 35.26, 60.0, 80.0, -85.0})
        for (double lon : {45.0, 0.0, 170.0}) {
            const double side_lon = side_lat / std::cos(lat * CH_DEG_TO_RAD);
            counts.push_back(static_cast<double>(layer.Query(lon - 0.5 * side_lon, lat - 0.5 * side_lat, lon + 0.5 * side_lon, lat + 0.5 * side_lat, 0.0).size()));
        }
    double mean = 0;
    for (double c : counts)
        mean += c / counts.size();
    EXPECT_GT(mean, 500.0);
    for (size_t k = 0; k < counts.size(); ++k)
        EXPECT_NEAR(counts[k], mean, 5.0 * std::sqrt(mean) + 0.03 * mean) << "square " << k;
}
