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
// Elevation data from rasters: which of a stack is read where, in any projection, and the models the module ships with
// where they have been downloaded.
//
// =============================================================================

#include <array>
#include <cmath>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/planets/moon/ChMoon.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

const std::string kPolar = "+proj=stere +lat_0=-90 +lon_0=0 +k=1 +R=1737400 +units=m +no_defs";

// A raster file of n x n pixels with its upper left corner at (left, top), and a height for each (x, y) of its projection.
std::string WriteRaster(const std::string& name, int n, double left, double top, double pixel, const std::function<float(double x, double y)>& height, const std::string& srs = "") {
    const std::string path = ::testing::TempDir() + name + ".vrt";
    std::ofstream values(::testing::TempDir() + name + ".bin", std::ios::binary);
    for (int row = 0; row < n; ++row)
        for (int column = 0; column < n; ++column) {
            const float h = height(left + column * pixel, top - row * pixel);
            values.write(reinterpret_cast<const char*>(&h), sizeof(h));
        }
    std::ofstream(path) << "<VRTDataset rasterXSize=\"" << n << "\" rasterYSize=\"" << n << "\">" << (srs.empty() ? "" : "<SRS>" + srs + "</SRS>") << "<GeoTransform>" << left << ", " << pixel << ", 0, " << top
                        << ", 0, " << -pixel << "</GeoTransform><VRTRasterBand dataType=\"Float32\" band=\"1\" subClass=\"VRTRawRasterBand\"><SourceFilename relativeToVRT=\"1\">" << name
                        << ".bin</SourceFilename><PixelOffset>4</PixelOffset><LineOffset>" << 4 * n << "</LineOffset></VRTRasterBand></VRTDataset>";
    return path;
}

std::function<float(double, double)> Level(float height) {
    return [height](double, double) { return height; };
}

bool AreAvailable(const std::vector<ChGeoTiffSource>& dems) {
    return std::all_of(dems.begin(), dems.end(), [](const ChGeoTiffSource& dem) { return dem.IsAvailable(); });
}

}  // namespace

// With several base rasters, the spacing picks the coarsest that is still as fine as it, and the finest when none is.
TEST(PlanetDem, BaseRasterBySpacing) {
    const ChGeoTiffStack stack(Ball(), {{WriteRaster("coarse", 91, -180, 180, 4.0, Level(100))}, {WriteRaster("fine", 721, -180, 180, 0.5, Level(200))}});
    EXPECT_DOUBLE_EQ(stack.GetHeight(10, 10, 8.0), 100.0);
    EXPECT_DOUBLE_EQ(stack.GetHeight(10, 10, 1.0), 200.0);
    EXPECT_DOUBLE_EQ(stack.GetHeight(10, 10, 0.01), 200.0);
    EXPECT_DOUBLE_EQ(stack.GetResolution(10, 10), 0.5);
}

// An overlay is read at any spacing, so that coarse and fine tiles meet on one ground, and fades into the base, as does the
// resolution. Where no raster is, there is no data.
TEST(PlanetDem, OverlayFadesIntoTheBase) {
    const ChGeoTiffStack stack(Ball(), {{WriteRaster("base", 41, 0, 20, 1.0, Level(0))}, {WriteRaster("plateau", 201, 10, 12, 0.01, Level(100)), true, 3000}});
    for (double spacing : {5.0, 0.05, 1e-6})
        EXPECT_NEAR(stack.GetHeight(11, 11, spacing), 100.0, 1e-9);
    EXPECT_NEAR(stack.GetHeight(30, 5, 1e-3), 0.0, 1e-9);
    EXPECT_TRUE(std::isnan(stack.GetHeight(-50, 0, 1e-3)));
    EXPECT_TRUE(std::isinf(stack.GetResolution(-50, 0)));
    double height = 0, resolution = 1.0;
    for (double lon = 9.99; lon < 10.3; lon += 0.002) {
        const double next_height = stack.GetHeight(lon, 11, 1e-3), next_resolution = stack.GetResolution(lon, 11);
        EXPECT_GE(next_height, height - 1e-9);
        EXPECT_LT(next_height, height + 5) << "at " << lon;
        EXPECT_LE(next_resolution, resolution + 1e-12);
        height = next_height, resolution = next_resolution;
    }
    EXPECT_NEAR(height, 100.0, 1e-9);
    EXPECT_NEAR(resolution, 0.01, 1e-12);
}

// A point is the sample a grid has there: inside an overlay, across its edge, where there is no data, over a projected
// raster and across the dateline.
TEST(PlanetDem, PointsMatchGrids) {
    const auto bowl = [](double cx, double cy, double scale) {
        return [=](double x, double y) { return static_cast<float>(scale * ((x - cx) * (x - cx) + 0.7 * (y - cy) * (y - cy))); };
    };
    const auto stack = chrono_types::make_shared<ChGeoTiffStack>(
        Ball(), std::vector<ChGeoTiffSource>{{WriteRaster("west", 121, 10, 14, 0.05, bowl(12, 11, 40))},
                                             {WriteRaster("dateline", 81, 179, 2, 0.05, bowl(181, 0, 40))},
                                             {WriteRaster("inner", 101, 12, 12, 0.01, bowl(12.4, 11.4, 1000)), true, 8000},
                                             {WriteRaster("pole", 101, -50000, 50000, 1000, bowl(-10000, 10000, 1e-7), kPolar), true, 8000}});
    ChPlanetSurface surface(Ball(), stack);
    surface.SetNoDataElevation(-5000);
    for (const ChGeoGrid& grid : {ChGeoGrid{11.8, 10.8, 0.031, 0.029, 48, 40, 0.03}, ChGeoGrid{9.5, 7.5, 0.17, 0.17, 41, 41, 0.2}, ChGeoGrid{178.7, -2.2, 0.11, 0.1, 43, 43, 0.1},
                                  ChGeoGrid{-180.9, -1.0, 0.04, 0.04, 40, 40, 0.04}, ChGeoGrid{0.0, -89.9, 3.1, 0.04, 44, 44, 0.04}})
        EXPECT_LT(GridPointDifference(surface, grid), 1e-6) << "from (" << grid.lon0 << ", " << grid.lat0 << ")";
    EXPECT_DOUBLE_EQ(surface.GetElevation(60, 0), -5000);
}

// A polar stereographic raster is read wherever it lies: over the pole itself, beside it, where its edge comes nearer
// the pole than its corners, and across the dateline.
TEST(PlanetDem, PolarRasters) {
    for (const auto& [left, top] : {std::pair{-50000.0, 50000.0}, std::pair{-50000.0, 160000.0}, std::pair{-50000.0, -60000.0}, std::pair{60000.0, 50000.0}}) {
        const auto plane = [](double x, double y) { return static_cast<float>(1e-3 * x + 2e-3 * y); };
        const ChGeoTiffStack stack(Ball(), {{WriteRaster("plane", 101, left, top, 1000, plane, kPolar)}});
        for (double x = left + 5000; x < left + 95000; x += 7500)
            for (double y = top - 5000; y > top - 95000; y -= 7500) {
                const double lon = CH_RAD_TO_DEG * std::atan2(x, y);
                const double lat = -90.0 + CH_RAD_TO_DEG * 2 * std::atan(std::hypot(x, y) / (2 * Ball().GetRadius()));
                EXPECT_NEAR(stack.GetHeight(lon, lat, 1e-3), plane(x, y), 1e-3) << "at (" << lon << ", " << lat << ")";
            }
    }
}

// A file that is missing, or is no raster, is reported, and so is a site that no survey covers.
TEST(PlanetDem, WrongSourcesAreReported) {
    EXPECT_THROW(ChGeoTiffStack(Ball(), {{"no_such_file.tif"}}), std::runtime_error);
    const std::string text = ::testing::TempDir() + "text.tif";
    std::ofstream(text) << "not a raster";
    EXPECT_THROW(ChGeoTiffStack(Ball(), {{text}}), std::runtime_error);

    EXPECT_FALSE(ChMoon::SiteDem("tycho", -11.4, -43.3).url.empty());
    EXPECT_FALSE(ChMoon::SiteDem("shackleton", 129.8, -89.67, 0.7).url.empty());
    EXPECT_THROW(ChMoon::SiteDem("north", 0, 89), std::invalid_argument);
    EXPECT_THROW(ChMoon::SiteDem("between", 0, -70), std::invalid_argument);
}

// The shipped sites stand at their own heights, with relief of meters added.
TEST(PlanetDem, MonsMouton) {
    const std::vector<ChGeoTiffSource> dems = {ChMoon::GlobalDem(4), ChMoon::SouthPoleDem(), ChMoon::MonsMoutonDem()};
    if (!AreAvailable(dems))
        GTEST_SKIP() << "not downloaded";
    const auto surface = ChMoon::CreateSurface(dems);
    const double data = surface->GetDataElevation(35.765, -84.976);
    EXPECT_NEAR(data, 6469.0, 5.0);
    EXPECT_NEAR(surface->GetElevation(35.765, -84.976), data, 10.0);
    // Shackleton: 21 km across with its rim through the pole, and more than 3 km deep
    EXPECT_GT(surface->GetDataElevation(0.0, -90.0) - surface->GetDataElevation(129.8, -89.67), 3000.0);
}

TEST(PlanetDem, MarsDesertResearchStation) {
    if (!ChEarth::MdrsDem().IsAvailable())
        GTEST_SKIP() << "not downloaded";
    const auto surface = ChEarth::CreateSurface({ChEarth::MdrsDem()});
    const double lon = -110.7919, lat = 38.4064, data = surface->GetDataElevation(lon, lat);
    EXPECT_NEAR(data, 1373.0, 3.0);
    EXPECT_NEAR(surface->GetElevation(lon, lat), data, 5.0);
    EXPECT_TRUE(std::isnan(surface->GetDataElevation(lon + 1.0, lat)));
}
