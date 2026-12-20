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
// Planet surfaces: a grid evaluation is the point evaluation, the layers of relief are the same kind of ground all over
// the body and fill in what the elevation data lacks, and ruts lie on top.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChRotation.h"

#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/planets/mars/ChMars.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/procedural/SphereLattice.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

// The planets the module ships, on grids from the equator to near a pole, over the dateline, and over an edge and a corner
// of the cube that features are scattered on, at spacings that show kilometer craters, boulders and clods.
TEST(PlanetSurface, GridMatchesPoints) {
    const double corner = std::atan(std::sqrt(0.5)) * CH_RAD_TO_DEG;
    for (const auto& surface : {ChMoon::CreateSurface(), ChMars::CreateSurface(), ChEarth::CreateSurface()}) {
        for (const auto& [lon, lat] : std::vector<std::pair<double, double>>{{30.75, 20.19}, {12, -85}, {-70, 89}, {180, 10}, {45, 0}, {45, corner}, {-135, -corner}}) {
            for (double step : {2e-2, 2e-4, 2e-6}) {
                const double step_lon = step / std::cos(lat * CH_DEG_TO_RAD);
                const ChGeoGrid grid{lon - 12 * step_lon, lat - 12 * step, step_lon, step, 24, 20, step};
                EXPECT_LT(GridPointDifference(*surface, grid), 1e-6) << surface->GetBody().GetName() << " at (" << lon << ", " << lat << "), step " << step << " degrees";
            }
        }
    }
}

// Relief is as steep along the parallels as along the meridians, and as rough, at every latitude.
TEST(PlanetSurface, ReliefIsTheSameAtEveryLatitude) {
    // Craters small enough for a grid to hold many, so that no one wall sets the slopes
    ChCraterLayer::Params small = ChMoon::CraterParams();
    const auto first = std::lower_bound(small.diameters_km.begin(), small.diameters_km.end(), 0.08, std::greater<double>()) - small.diameters_km.begin();
    small.diameters_km.erase(small.diameters_km.begin(), small.diameters_km.begin() + first);
    small.densities.erase(small.densities.begin(), small.densities.begin() + first);
    const ChCraterLayer craters(Ball(), small);
    const ChRoughnessLayer roughness(Ball(), ChMoon::RoughnessParams());

    // RMS slopes east and north over grids of samples `step` m apart
    const auto slopes = [](const ChSurfaceFilter& layer, double lat, double step) {
        const double step_lat = step / Ball().GetMetersPerDegree(), step_lon = step_lat / std::cos(lat * CH_DEG_TO_RAD);
        const int n = 160;
        double east = 0, north = 0;
        for (double lon : {-150.0, 31.0, 77.0}) {
            const ChGeoGrid grid{lon, lat, step_lon, step_lat, n, n, step_lat};
            std::vector<double> heights(grid.GetNumSamples(), 0.0);
            layer.ApplyGrid(grid, heights);
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    const size_t k = static_cast<size_t>(j) * n + i;
                    east += std::pow((heights[k + 1] - heights[k]) / step, 2);
                    north += std::pow((heights[k + n] - heights[k]) / step, 2);
                }
        }
        return std::pair(std::sqrt(east), std::sqrt(north));
    };
    const double level = slopes(roughness, 0.0, 0.05).first;
    for (double lat : {0.0, 20.19, 27.0, -45.0, 66.0, -85.0, 87.5, -89.5}) {
        const auto [east, north] = slopes(roughness, lat, 0.05);
        EXPECT_NEAR(east / north, 1.0, 0.25) << "roughness at latitude " << lat;
        EXPECT_NEAR(north / level, 1.0, 0.25) << "roughness at latitude " << lat;
        const auto [crater_east, crater_north] = slopes(craters, lat, 5.0);
        EXPECT_NEAR(crater_east / crater_north, 1.0, 0.25) << "craters at latitude " << lat;
    }
}

// Roughness is drawn in pieces, which meet without a step: from band to band of latitude and across the dateline.
TEST(PlanetSurface, RoughnessHasNoSeams) {
    const ChRoughnessLayer roughness(Ball(), ChMoon::RoughnessParams());
    const double step = 0.01 / Ball().GetMetersPerDegree();  // 1 cm
    for (double lat : {0.0, 20.0, -60.0, -84.976})
        for (double east = -2; east < 2; east += 0.17) {
            const double north = lat + 37 * east * step;
            EXPECT_NEAR(roughness.Apply(180.0 + east * step, north, step, 0), roughness.Apply(-180.0 + east * step, north, step, 0), 1e-6);
        }
    // Steps of 1 cm at places all along a meridian: none steeper than the roughness itself ever is
    double steepest = 0;
    for (double lat = 0; lat > -89.9; lat -= 0.0137)
        steepest = std::max(steepest, std::abs(roughness.Apply(12.0, lat, step, 0) - roughness.Apply(12.0, lat + step, step, 0)) / 0.01);
    EXPECT_LT(steepest, 1.5);
}

// Craters are added where the elevation data is too coarse to show them: all without data, none on data finer than the
// smallest, and on data in between the small ones alone.
TEST(PlanetSurface, CratersFillInWhatTheDataLacks) {
    const double step = 0.01;  // 300 m
    const ChGeoGrid grid{20, 10, step, step, 128, 128, step};
    const auto relief = [&](double resolution) {
        const auto data = chrono_types::make_shared<FunctionSampler>([](double, double) { return 0.0; }, resolution);
        std::vector<double> heights(grid.GetNumSamples(), 0.0);
        ChCraterLayer(Ball(), ChMoon::CraterParams(), data).ApplyGrid(grid, heights);
        double sum = 0;
        for (double h : heights)
            sum += h * h;
        return std::sqrt(sum / heights.size());
    };
    std::vector<double> everything(grid.GetNumSamples(), 0.0), no_data = everything;
    ChCraterLayer(Ball(), ChMoon::CraterParams()).ApplyGrid(grid, everything);
    ChCraterLayer(Ball(), ChMoon::CraterParams(), chrono_types::make_shared<FunctionSampler>([](double, double) { return ChElevationSampler::kNoData; }, std::numeric_limits<double>::infinity()))
        .ApplyGrid(grid, no_data);
    EXPECT_EQ(everything, no_data);
    EXPECT_EQ(relief(1e-6), 0.0);
    EXPECT_GT(relief(0.05), 0.0);
    EXPECT_GT(relief(1.0), relief(0.05));
}

// The cells features are scattered in cover the sphere, and the cells a cap is given hold every point of it: a
// feature within reach of a query is always found, on a face, across an edge and at a corner of the cube.
TEST(PlanetSurface, SphereLatticeFindsEveryCellOfACap) {
    for (int n : {1, 7, 64}) {
        const field::SphereLattice lattice(CH_PI_2 / n);
        unsigned state = 12345u;
        auto random = [&]() {
            state = state * 1664525u + 1013904223u;
            return (state >> 8) / 16777216.0;
        };
        for (int trial = 0; trial < 400; ++trial) {
            // A point of the lattice by its cell, the first at corners and edges of the cube, and a cap that holds it
            const int face = static_cast<int>(random() * 6) % 6, i = static_cast<int>(random() * n) % n, j = static_cast<int>(random() * n) % n;
            const double u = trial < 60 ? (trial % 2 ? n - 1e-9 : 1e-9) : i + random(), v = trial < 30 ? (trial % 3 ? n - 1e-9 : 1e-9) : j + random();
            const ChVector3d point = lattice.direction(face, u, v);
            EXPECT_NEAR(point.Length(), 1.0, 1e-12);
            const double radius = CH_PI_2 / n * (0.05 + 3.0 * random());
            const ChVector3d axis = Vcross(point, ChVector3d(random() - 0.5, random() - 0.5, random() - 0.5)).GetNormalized();
            const ChVector3d center = QuatFromAngleAxis(0.98 * radius * random(), axis).Rotate(point);
            bool found = false;
            lattice.forEachCellInCap(center, radius, [&](int f, int ci, int cj) {
                EXPECT_TRUE(ci >= 0 && ci < n && cj >= 0 && cj < n);
                found = found || (f == face && ci == std::min(static_cast<int>(u), n - 1) && cj == std::min(static_cast<int>(v), n - 1));
            });
            EXPECT_TRUE(found) << "n " << n << ", face " << face << ", (" << u << ", " << v << "), radius " << radius;
        }
    }
}

// Rocks are as many to the square meter at every latitude, and a query split in four gives each of them once.
TEST(PlanetSurface, RocksAreEquallyDenseAndGivenOnce) {
    ChRockLayer::Params params = ChMoon::RockParams();
    params.coverage_spread = 1;
    const ChRockLayer layer(Ball(), params);
    const double side_lat = 150.0 / Ball().GetMetersPerDegree();
    std::vector<double> counts;
    double mean = 0;
    for (double lat : {0.0, 35.26, 60.0, 80.0, -85.0})
        for (double lon : {45.0, 0.0, 170.0}) {
            const double half_lat = 0.5 * side_lat, half_lon = half_lat / std::cos(lat * CH_DEG_TO_RAD);
            counts.push_back(static_cast<double>(layer.Query(lon - half_lon, lat - half_lat, lon + half_lon, lat + half_lat, 0.0).size()));
            mean += counts.back() / 15;
            size_t quarters = 0;
            for (double west : {lon - half_lon, lon})
                for (double south : {lat - half_lat, lat})
                    quarters += layer.Query(west, south, west == lon ? lon + half_lon : lon, south == lat ? lat + half_lat : lat, 0.0).size();
            EXPECT_EQ(quarters, counts.back()) << "at (" << lon << ", " << lat << ")";
        }
    EXPECT_GT(mean, 500.0);
    for (double count : counts)
        EXPECT_NEAR(count, mean, 5.0 * std::sqrt(mean) + 0.03 * mean);
}

// Rock abundance varies from place to place when asked to, about the same mean.
TEST(PlanetSurface, RockCoverageIsPatchy) {
    const double side = 20.0 / Ball().GetMetersPerDegree();
    const auto poorest_and_richest = [&](double spread) {
        ChRockLayer::Params params = ChMoon::RockParams();
        params.coverage_spread = spread;
        const ChRockLayer layer(Ball(), params);
        size_t poorest = 1000000, richest = 0;
        for (int k = 0; k < 200; ++k) {
            const size_t count = layer.Query(30 + 0.01 * k, 2, 30 + 0.01 * k + side, 2 + side, 0.0).size();
            poorest = std::min(poorest, count), richest = std::max(richest, count);
        }
        return std::pair<double, double>(poorest, richest);
    };
    const auto even = poorest_and_richest(1), patchy = poorest_and_richest(4);
    EXPECT_LT(patchy.first, even.first);
    EXPECT_GT(patchy.second, 1.5 * even.second);

    ChRockLayer::Params wrong = ChMoon::RockParams();
    wrong.coverage_spread = 0.5;
    EXPECT_THROW(ChRockLayer(Ball(), wrong), std::invalid_argument);
}

// With an exponent there are C D^exponent rocks of diameter D or larger, a diameter being what shows of a rock from above,
// and they cover the share of the ground that was asked for.
TEST(PlanetSurface, RockSizesFollowThePowerLaw) {
    ChRockLayer::Params params;
    params.coverage = 0.01;
    params.exponent = -2.5;
    params.bin_edges_m = {0.0625, 0.125, 0.25, 0.5, 1.0, 2.0};
    params.diameter_is_width = true;
    params.slab_share = 0.1;
    params.min_bury = 0.05;
    params.max_bury = 0.25;
    const ChRockLayer layer(Ball(), params);
    const double half = 150.0 / Ball().GetMetersPerDegree(), area = 300.0 * 300.0;
    const auto rocks = layer.Query(20 - half, 10 - half / std::cos(10 * CH_DEG_TO_RAD), 20 + half, 10 + half / std::cos(10 * CH_DEG_TO_RAD), 0.0);

    // C from the area under rocks of 6.25 cm to 2 m: the integral of pi / 4 D^2 dN
    const double c = 0.01 * 4 * 0.5 / (CH_PI * 2.5 * (std::pow(0.0625, -0.5) - std::pow(2.0, -0.5)));
    double covered = 0, slabs = 0;
    std::vector<double> diameters;
    for (const ChRockInstance& rock : rocks) {
        const ChRockShape& shape = ChRockShape::Get(rock.shape_index);
        diameters.push_back(rock.radius * shape.GetWidth());
        covered += CH_PI / 4 * diameters.back() * diameters.back() / area;
        slabs += ChRockShape::IsSlab(rock.shape_index) / static_cast<double>(rocks.size());
        EXPECT_GE(diameters.back(), 0.0625 * 0.999);
        EXPECT_LE(diameters.back(), 2.0 * 1.001);
        EXPECT_GE(rock.bury_fraction, 0.05f);
        EXPECT_LE(rock.bury_fraction, 0.25f);
        EXPECT_LE(rock.radius, layer.GetMaxRadius());
    }
    for (double d : {0.0625, 0.1, 0.25, 0.5}) {
        const double expected = c * (std::pow(d, -2.5) - std::pow(2.0, -2.5)) * area;
        const double found = static_cast<double>(std::count_if(diameters.begin(), diameters.end(), [d](double v) { return v >= d; }));
        EXPECT_NEAR(found, expected, 4.0 * std::sqrt(expected) + 0.03 * expected) << "of " << d << " m or more";
    }
    EXPECT_NEAR(covered, 0.01, 0.002);
    EXPECT_NEAR(slabs, 0.1, 0.01);

    params.exponent = 1;
    EXPECT_THROW(ChRockLayer(Ball(), params), std::invalid_argument);
}

// Each rock shape has unit radius, so that a rock's radius is its scale, and its extents are those of its mesh.
TEST(PlanetSurface, RockShapesAreUnitSized) {
    for (int id = 0; id < ChRockShape::kNumShapes; ++id) {
        const ChRockShape& shape = ChRockShape::Get(id);
        EXPECT_EQ(&shape, &ChRockShape::Get(id + ChRockShape::kNumShapes));
        double below, height, radius = 0;
        shape.GetVerticalExtents(QUNIT, below, height);
        ASSERT_FALSE(shape.GetMesh()->GetCoordsVertices().empty());
        for (const ChVector3d& v : shape.GetMesh()->GetCoordsVertices()) {
            radius = std::max(radius, v.Length());
            EXPECT_GT(v.z(), -below - 0.05) << "shape " << id;
            EXPECT_LT(v.z(), height - below + 0.05) << "shape " << id;
        }
        EXPECT_NEAR(radius, 1.0, 1e-9) << "shape " << id;
        for (const ChVector3d& p : shape.GetHullPoints())
            EXPECT_LE(p.Length(), 1.0 + 1e-9) << "shape " << id;

        // Turned upside down, the shape reaches as far below as it rose above
        double below_flipped, height_flipped;
        shape.GetVerticalExtents(QuatFromAngleX(CH_PI), below_flipped, height_flipped);
        EXPECT_NEAR(height_flipped, height, 1e-9);
        EXPECT_NEAR(below_flipped, height - below, 1e-9);
    }
}

// The renderer caches the ground without its ruts and adds them when they change; physics does not see them.
TEST(PlanetSurface, StaticPlusDynamicIsWhole) {
    const auto ground = ChMoon::CreateSurface();
    const double lon = 30.75, lat = 20.19;
    auto ruts = chrono_types::make_shared<ChDeformationFilter>(ground->MakeSiteFrame(lon, lat), 0.05);
    std::vector<ChDeformationFilter::Node> nodes;
    for (int i = -20; i <= 20; ++i)
        nodes.push_back({ChVector2i(i, 0), -0.03});
    const auto drawn = ground->CreateView(ruts);
    ChGeoRegion changed;
    EXPECT_EQ(drawn->GetChanges(0, changed), 0u);
    EXPECT_TRUE(changed.IsEmpty());
    EXPECT_EQ(ruts->SetNodes(nodes), nodes.size());
    EXPECT_EQ(ruts->SetNodes(nodes), 0u);  // nothing new
    const auto version = drawn->GetChanges(0, changed);
    EXPECT_GT(version, 0u);
    EXPECT_FALSE(changed.IsEmpty());
    ChGeoRegion later;
    EXPECT_EQ(drawn->GetChanges(version, later), version);
    EXPECT_TRUE(later.IsEmpty());

    const double step = 0.02 / Ball().GetMetersPerDegree();
    const ChGeoGrid grid{lon - 16 * step, lat - 16 * step, step, step, 33, 33, step};
    std::vector<double> whole, staged, undisturbed;
    drawn->GetElevationGrid(grid, whole);
    drawn->GetStaticElevationGrid(grid, staged);
    ground->GetElevationGrid(grid, undisturbed);
    ASSERT_EQ(staged, undisturbed);
    drawn->ApplyDynamicFilters(grid, staged);
    EXPECT_EQ(staged, whole);
    double deepest = 0;
    for (size_t k = 0; k < whole.size(); ++k)
        deepest = std::min(deepest, whole[k] - undisturbed[k]);
    EXPECT_NEAR(deepest, -0.03, 1e-3);
}

// Ruts fade out of meshes too coarse to carry them, and press flat what a renderer adds to the ground they lowered.
TEST(PlanetSurface, RutsFadeAndFlatten) {
    const ChSiteFrame site(Ball(), 30.75, 20.19, 0.0);
    ChDeformationFilter ruts(site, 0.02);
    const double node = 0.02 / Ball().GetMetersPerDegree();  // degrees
    EXPECT_EQ(ruts.GetFlattening(30.75, 20.19, 0.0), 0.0);
    ruts.SetNodes({{ChVector2i(0, 0), -0.03}, {ChVector2i(50, 0), 0.03}});
    EXPECT_NEAR(ruts.Apply(30.75, 20.19, node, 100.0), 99.97, 1e-9);
    EXPECT_NEAR(ruts.GetFlattening(30.75, 20.19, node), 1.0, 1e-9);
    for (double value : {-ruts.Apply(30.75, 20.19, 3 * node, 0.0) / 0.03, ruts.GetFlattening(30.75, 20.19, 3 * node)}) {
        EXPECT_GT(value, 0.0);
        EXPECT_LT(value, 1.0);
    }
    EXPECT_EQ(ruts.Apply(30.75, 20.19, 5 * node, 0.0), 0.0);
    EXPECT_EQ(ruts.GetFlattening(30.75, 20.19, 5 * node), 0.0);

    double lon, lat;
    site.ToLonLat(1.0, 0.0, lon, lat);
    EXPECT_EQ(ruts.GetFlattening(lon, lat, node), 0.0);  // thrown up, so loose
    ruts.SetFlattenStrength(0.25);
    EXPECT_NEAR(ruts.GetFlattening(30.75, 20.19, node), 0.25, 1e-9);
}
