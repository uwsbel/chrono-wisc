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

#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

// Longitude and latitude extent of a tile, degrees, from its extent in global UV.
struct Extent {
    double lon0, lat0, width, height;
    bool Contains(double lon, double lat) const {
        const double d = lon - lon0 - 360.0 * std::floor((lon - lon0) / 360.0);
        return d > 0 && d < width && lat > lat0 && lat < lat0 + height;
    }
};

Extent ExtentOf(const ChTileMesh& tile) {
    return {tile.uvMin[0] * 360.0 - 180.0, tile.uvMin[1] * 180.0 - 90.0, tile.uvSize[0] * 360.0, tile.uvSize[1] * 180.0};
}

}  // namespace

// Wherever the camera stands, the ground under it is drawn by exactly one leaf tile: also west of the prime
// meridian, across the dateline and at the poles.
TEST(PlanetQuadtree, RootTilesCoverTheBodyOnce) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Ball", 1737400.0));
    for (double root : {15.0, 22.5}) {
        surface->SetLevelOfDetail(ChLevelOfDetail(root));
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetMaxZoom(2);
        for (const auto& [lon, lat] : std::vector<std::pair<double, double>>{{30.75, 20.19}, {4.0, 0.5}, {-4.0, 0.5}, {-12.0, 0.5}, {-100.0, -33.0},
                                                                              {179.5, 10.0}, {-179.5, 10.0}, {1.0, 88.0}, {-91.0, -88.0}}) {
            quadtree.Update(surface->GetBody().ToCartesian(lon, lat, 2000.0));
            int covering = 0;
            for (const ChTileMesh* tile : quadtree.GetMeshes())
                covering += ExtentOf(*tile).Contains(lon, lat) ? 1 : 0;
            EXPECT_EQ(covering, 1) << "at (" << lon << ", " << lat << ") with " << root << " degree root tiles";
            EXPECT_TRUE(quadtree.GetElevation(lon, lat).has_value()) << "at (" << lon << ", " << lat << ")";

            // Near a pole, the ground on the far side of it is a short way off and must be drawn too.
            if (std::abs(lat) > 85.0) {
                covering = 0;
                for (const ChTileMesh* tile : quadtree.GetMeshes())
                    covering += ExtentOf(*tile).Contains(lon + 180.0, lat) ? 1 : 0;
                EXPECT_EQ(covering, 1) << "across the pole from (" << lon << ", " << lat << ")";
            }
        }
    }
}

// The vertices of a tile at zoom z lie on the surface as a physics query at zoom z gives it: what is drawn is what
// a wheel on a terrain sampled at that zoom stands on.
TEST(PlanetQuadtree, MeshCarriesTheSurfaceAtItsZoom) {
    const auto surface = ChMoon().CreateSurface();
    const ChPlanetBody& body = surface->GetBody();
    const double lon = 30.75, lat = 20.19;
    ChPlanetQuadtree quadtree(surface, 2);
    quadtree.SetMaxZoom(12);
    quadtree.Update(body.ToCartesian(lon, lat, surface->GetElevation(lon, lat) + 2.0));

    int checked = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        // Vertices are single precision about the tile center: millimeters from tiles a few kilometers wide.
        if (tile->level < 9)
            continue;
        const Extent extent = ExtentOf(*tile);
        const int divisions = ChLevelOfDetail::GetDivisions(tile->level), side = divisions + 1;
        for (int j = 0; j < side; j += 7)
            for (int i = 0; i < side; i += 7) {
                const float* v = &tile->vertexData[(static_cast<size_t>(j) * side + i) * ChTileMesh::kFloatsPerVertex];
                const ChVector3d position(tile->centerX + v[0], tile->centerY + v[1], tile->centerZ + v[2]);
                const double drawn = position.Length() - body.GetRadius();
                const double sampled = surface->GetElevationAtZoom(extent.lon0 + extent.width * i / divisions,
                                                                  extent.lat0 + extent.height * j / divisions, tile->level);
                EXPECT_NEAR(drawn, sampled, 2e-3) << "zoom " << tile->level << ", vertex (" << i << ", " << j << ")";
                ++checked;
            }
    }
    EXPECT_GT(checked, 1000);
}
