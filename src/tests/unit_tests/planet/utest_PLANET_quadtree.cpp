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

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/samplers/ChElevationFunction.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/ChPlanetVisualMesh.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/lod/ChDistanceLod.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"
#include "chrono_planet/lod/ChReliefLod.h"
#include "chrono_planet/lod/ChRegionLod.h"
#include "chrono_planet/lod/ChMultiViewLod.h"
#include "chrono_planet/lod/ChAnyLod.h"
#include "chrono_planet/lod/ChAllLod.h"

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

namespace {

// A rule of one's own: split every tile down to a level, wherever the camera is.
class ToLevel : public ChLodCriterion {
  public:
    explicit ToLevel(int level) : m_level(level) {}
    virtual bool ShouldSplit(const ChLodTile& tile) const override { return tile.level < m_level; }

  private:
    int m_level;
};

size_t CountLeaves(ChPlanetQuadtree& quadtree, int level) {
    size_t count = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        count += tile->level == level ? 1 : 0;
    return count;
}

int FinestLevel(ChPlanetQuadtree& quadtree) {
    int finest = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        finest = std::max(finest, tile->level);
    return finest;
}

}  // namespace

// The rule by which tiles split is the caller's to set: the quadtree follows a rule it has never heard of, and the
// module's own rules refine more when asked for more.
TEST(PlanetQuadtree, SplitCriterionIsPluggable) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Ball", 1737400.0));
    const ChVector3d camera = surface->GetBody().ToCartesian(30.75, 20.19, 500.0);

    // A rule of one's own: nothing finer than the level it names, and every tile above the horizon split to it
    for (int level : {0, 2}) {
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level));
        for (int i = 0; i < 4; ++i)
            quadtree.Update(camera);
        EXPECT_EQ(FinestLevel(quadtree), level);
        EXPECT_GT(CountLeaves(quadtree, level), 0u);
    }

    // The default is by size on screen, and a taller view of the same field refines further
    ChPlanetQuadtree by_default(surface, 2);
    EXPECT_TRUE(std::dynamic_pointer_cast<const ChScreenSpaceLod>(by_default.GetLodCriterion()));
    auto finest_on_screen = [&](int viewport_height) {
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetLodCriterion(chrono_types::make_shared<ChScreenSpaceLod>(CH_PI_4, viewport_height, 20.0));
        for (int i = 0; i < 20; ++i)
            quadtree.Update(camera);
        return FinestLevel(quadtree);
    };
    EXPECT_GT(finest_on_screen(2160), finest_on_screen(540));

    // By distance: a tile splits further out when asked to
    auto finest_by_distance = [&](double tile_widths) {
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetLodCriterion(chrono_types::make_shared<ChDistanceLod>(tile_widths));
        for (int i = 0; i < 20; ++i)
            quadtree.Update(camera);
        return FinestLevel(quadtree);
    };
    EXPECT_GT(finest_by_distance(4.0), finest_by_distance(1.0));

    EXPECT_THROW(by_default.SetLodCriterion(nullptr), std::invalid_argument);
    EXPECT_THROW(ChDistanceLod(0.0), std::invalid_argument);
    EXPECT_THROW(ChScreenSpaceLod(4.0, 1080, 20.0), std::invalid_argument);
}

// The screen-space rule alone: a tile splits where its vertices are too far apart on screen, and merges back only
// once they are well within the limit.
TEST(PlanetQuadtree, ScreenSpaceRule) {
    const ChScreenSpaceLod rule(CH_PI_2, 1000, 10.0, 2.0);  // 500 pixels per radian at the center of the view
    ChLodTile tile;
    tile.spacing = 1.0;
    tile.distance = 25.0;  // 20 pixels
    EXPECT_NEAR(rule.GetPixels(tile), 20.0, 1e-9);
    EXPECT_TRUE(rule.ShouldSplit(tile));
    EXPECT_FALSE(rule.ShouldMerge(tile));
    tile.distance = 75.0;  // 6.7 pixels: between the two limits, the tile keeps the state it has
    EXPECT_FALSE(rule.ShouldSplit(tile));
    EXPECT_FALSE(rule.ShouldMerge(tile));
    tile.distance = 200.0;  // 2.5 pixels
    EXPECT_FALSE(rule.ShouldSplit(tile));
    EXPECT_TRUE(rule.ShouldMerge(tile));
}

// The other rules of the module: by relief, by place, from several viewpoints, and combined.
TEST(PlanetQuadtree, MoreRules) {
    ChLodTile tile;
    tile.level = 3;
    tile.center_lon = 179.0;
    tile.center_lat = 10.0;
    tile.half_width = 2.0;
    tile.half_height = 2.0;
    tile.body_radius = 1737400.0;
    tile.spacing = 100.0;
    tile.distance = 5000.0;

    // Place: a rectangle across the dateline, and one elsewhere
    EXPECT_TRUE(tile.Overlaps(175.0, 5.0, -175.0, 15.0));
    EXPECT_TRUE(tile.Overlaps(-179.5, 11.0, -170.0, 30.0));
    EXPECT_FALSE(tile.Overlaps(-170.0, 5.0, -160.0, 15.0));
    EXPECT_FALSE(tile.Overlaps(175.0, 20.0, -175.0, 30.0));
    const ChRegionLod site(175.0, 5.0, -175.0, 15.0, 6), elsewhere(0.0, 0.0, 10.0, 10.0, 6);
    EXPECT_TRUE(site.ShouldSplit(tile));
    EXPECT_FALSE(elsewhere.ShouldSplit(tile));
    tile.level = 6;
    EXPECT_FALSE(site.ShouldSplit(tile));  // down to its level and no further
    EXPECT_TRUE(site.ShouldMerge(tile));
    tile.level = 3;

    // Relief: level ground stays coarse, rugged ground splits
    const ChReliefLod relief(CH_PI_2, 1000, 10.0);  // 500 pixels per radian
    tile.min_elevation = 0.0;
    tile.max_elevation = 10.0;  // 1 pixel
    EXPECT_FALSE(relief.ShouldSplit(tile));
    tile.max_elevation = 500.0;  // 50 pixels
    EXPECT_TRUE(relief.ShouldSplit(tile));

    // Combined: any of, and all of
    const auto near = chrono_types::make_shared<ChDistanceLod>(1.0);
    tile.width = 1000.0;  // the viewpoint is 5 widths away: not near
    const auto rugged = chrono_types::make_shared<ChReliefLod>(CH_PI_2, 1000, 10.0);
    EXPECT_TRUE(ChAnyLod({near, rugged}).ShouldSplit(tile));
    EXPECT_FALSE(ChAllLod({near, rugged}).ShouldSplit(tile));
    EXPECT_FALSE(ChAnyLod({near, rugged}).ShouldMerge(tile));  // the relief still wants it
    EXPECT_TRUE(ChAllLod({near, rugged}).ShouldMerge(tile));
    EXPECT_THROW(ChAnyLod({}), std::invalid_argument);

    // Several viewpoints: a tile far from the camera splits for a sensor that stands on it
    const ChPlanetBody body("Ball", tile.body_radius);
    const ChVector3d on_tile = body.ToCartesian(179.0, 10.0, 600.0);
    EXPECT_NEAR(tile.DistanceTo(on_tile), 100.0, 1e-6);  // 100 m over its highest point
    ChMultiViewLod views(near);
    EXPECT_FALSE(views.ShouldSplit(tile));
    views.SetViewpoints({on_tile});
    EXPECT_TRUE(views.ShouldSplit(tile));
    EXPECT_FALSE(views.ShouldMerge(tile));
}

// A renderer tells the quadtree its view, and the default rule follows it until the caller sets a rule.
TEST(PlanetQuadtree, ViewportDrivesTheDefaultRule) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Ball", 1737400.0));
    const ChVector3d camera = surface->GetBody().ToCartesian(30.75, 20.19, 500.0);
    auto finest = [&](int viewport_height) {
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetViewport(CH_PI_4, viewport_height);
        EXPECT_TRUE(quadtree.HasDefaultLodCriterion());
        for (int i = 0; i < 20; ++i)
            quadtree.Update(camera);
        return FinestLevel(quadtree);
    };
    EXPECT_GT(finest(2160), finest(540));

    ChPlanetQuadtree quadtree(surface, 2);
    const auto mine = chrono_types::make_shared<ChDistanceLod>(1.0);
    quadtree.SetLodCriterion(mine);
    quadtree.SetViewport(CH_PI_4, 2160);
    EXPECT_FALSE(quadtree.HasDefaultLodCriterion());
    EXPECT_EQ(quadtree.GetLodCriterion(), mine);  // left alone
    EXPECT_THROW(ChPlanetQuadtree(surface, 2).SetViewport(0.0, 1080), std::invalid_argument);
}

// A tile on the far side of the body, across the meridian opposite a site, cannot be drawn in the site's flat frame:
// its triangles would run from one end of the map to the other, over the site. It is left out, and every triangle
// that is drawn stays on one side.
TEST(PlanetQuadtree, FarSideTilesStayOutOfTheSiteFrame) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Ball", 1737400.0));
    surface->SetFallback(chrono_types::make_shared<ChElevationFunction>([](double, double) { return 250.0; }));
    const double lon = 30.75, lat = 20.19;
    const ChSiteFrame site(surface->GetBody(), lon, lat, 0.0);  // the ground everywhere is 250 m above the site's origin
    ChPlanetQuadtree quadtree(surface, 12);                     // a ring of root tiles right round the body
    quadtree.Update(surface->GetBody().ToCartesian(lon, lat, 252.0));
    int dropped = 0, drawn = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        ChTriangleMeshConnected mesh;
        ChPlanetVisualMesh::AppendTile(*tile, site, mesh);
        dropped += mesh.GetIndicesVertices().empty() ? 1 : 0;
        drawn += mesh.GetIndicesVertices().empty() ? 0 : 1;
        for (const ChVector3i& face : mesh.GetIndicesVertices()) {
            const auto& v = mesh.GetCoordsVertices();
            const double span = std::max({v[face.x()].x(), v[face.y()].x(), v[face.z()].x()}) - std::min({v[face.x()].x(), v[face.y()].x(), v[face.z()].x()});
            ASSERT_LT(span, 0.5 * CH_PI * 1737400.0) << "a triangle runs across the site's map";
        }
    }
    EXPECT_GT(dropped, 0);
    EXPECT_GT(drawn, 10 * dropped);
}
