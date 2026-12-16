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
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/ChCompaction.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/lod/ChDistanceLod.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"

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
                const double drawn = tile->GetPosition(tile->vertices[static_cast<size_t>(j) * side + i]).Length() - body.GetRadius();
                const double sampled = surface->GetElevation(extent.lon0 + extent.width * i / divisions, extent.lat0 + extent.height * j / divisions,
                                                             surface->GetSampleSpacingAtZoom(tile->level));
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

    // The default is by size on screen, and asking for fewer pixels between vertices refines further
    ChPlanetQuadtree by_default(surface, 2);
    EXPECT_TRUE(std::dynamic_pointer_cast<const ChScreenSpaceLod>(by_default.GetLodCriterion()));
    auto finest_on_screen = [&](double max_pixels) {
        ChPlanetQuadtree quadtree(surface, 2);
        quadtree.SetLodCriterion(chrono_types::make_shared<ChScreenSpaceLod>(max_pixels));
        for (int i = 0; i < 20; ++i)
            quadtree.Update(camera);
        return FinestLevel(quadtree);
    };
    EXPECT_GT(finest_on_screen(10.0), finest_on_screen(40.0));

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
    EXPECT_THROW(ChScreenSpaceLod(0.0), std::invalid_argument);
    EXPECT_THROW(ChScreenSpaceLod(20.0, 0.5), std::invalid_argument);
}

// The screen-space rule alone: a tile splits where its vertices are too far apart on screen, and merges back only
// once they are well within the limit.
TEST(PlanetQuadtree, ScreenSpaceRule) {
    const ChScreenSpaceLod rule(10.0, 2.0);
    ChLodTile tile;
    tile.pixels_per_radian = 500.0;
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

// A renderer tells the quadtree its view, and every rule that counts pixels follows it, the caller's too.
TEST(PlanetQuadtree, RulesFollowTheViewport) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(ChPlanetBody("Ball", 1737400.0));
    const ChVector3d camera = surface->GetBody().ToCartesian(30.75, 20.19, 500.0);
    auto finest = [&](std::shared_ptr<const ChLodCriterion> rule, double fov, int viewport_height) {
        ChPlanetQuadtree quadtree(surface, 2);
        if (rule)
            quadtree.SetLodCriterion(rule);
        quadtree.SetViewport(fov, viewport_height);
        for (int i = 0; i < 20; ++i)
            quadtree.Update(camera);
        return FinestLevel(quadtree);
    };
    const auto mine = chrono_types::make_shared<ChScreenSpaceLod>(15.0);
    EXPECT_GT(finest(nullptr, CH_PI_4, 2160), finest(nullptr, CH_PI_4, 540));
    EXPECT_GT(finest(mine, CH_PI_4, 2160), finest(mine, CH_PI_4, 540));
    EXPECT_GT(finest(mine, CH_PI_4 / 4, 1080), finest(mine, CH_PI_4, 1080));  // a longer lens

    const auto by_distance = chrono_types::make_shared<ChDistanceLod>(1.0);
    EXPECT_EQ(finest(by_distance, CH_PI_4, 2160), finest(by_distance, CH_PI_4, 540));  // counts no pixels

    ChPlanetQuadtree quadtree(surface, 2);
    EXPECT_THROW(quadtree.SetViewport(0.0, 1080), std::invalid_argument);
    EXPECT_THROW(quadtree.SetViewport(4.0, 1080), std::invalid_argument);
    EXPECT_THROW(quadtree.SetViewport(CH_PI_4, 0), std::invalid_argument);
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
    const ChTilePlacement flat(site), round(site, ChTilePlacement::Shape::SPHERE);
    int dropped = 0, drawn = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        EXPECT_GT(round.BuildMesh(*tile)->GetNumTriangles(), 0u) << "a round planet has room for every tile";
        const auto mesh = flat.BuildMesh(*tile);
        dropped += mesh->GetIndicesVertices().empty() ? 1 : 0;
        drawn += mesh->GetIndicesVertices().empty() ? 0 : 1;
        for (const ChVector3i& face : mesh->GetIndicesVertices()) {
            const auto& v = mesh->GetCoordsVertices();
            const double span = std::max({v[face.x()].x(), v[face.y()].x(), v[face.z()].x()}) - std::min({v[face.x()].x(), v[face.y()].x(), v[face.z()].x()});
            ASSERT_LT(span, 0.5 * CH_PI * 1737400.0) << "a triangle runs across the site's map";
        }
    }
    EXPECT_GT(dropped, 0);
    EXPECT_GT(drawn, 10 * dropped);
}

// Marking splits faces along each depth's contour, so a material covers the ground past its depth to the contour and no
// farther, whatever the grid, and the split mesh covers what the whole one did.
TEST(PlanetQuadtree, CompactionFollowsItsContour) {
    const int side = 21;
    ChTriangleMeshConnected mesh;
    std::vector<double> depth;
    for (int j = 0; j < side; ++j)
        for (int i = 0; i < side; ++i) {
            mesh.GetCoordsVertices().push_back(ChVector3d(i, j, 0));
            mesh.GetCoordsNormals().push_back(ChVector3d(0, 0, 1));
            mesh.GetCoordsUV().push_back(ChVector2d(i, j));
            depth.push_back(0.01 * i);  // a ramp, which smoothing leaves alone away from the edges
        }
    for (int j = 0; j + 1 < side; ++j)
        for (int i = 0; i + 1 < side; ++i) {
            const int v = j * side + i;
            mesh.GetIndicesVertices().push_back(ChVector3i(v, v + 1, v + side));
            mesh.GetIndicesVertices().push_back(ChVector3i(v + 1, v + side + 1, v + side));
        }
    const size_t whole = mesh.GetIndicesVertices().size();

    EXPECT_FALSE(MarkCompaction(mesh, depth, {0.5}));
    EXPECT_EQ(mesh.GetIndicesVertices().size(), whole);
    EXPECT_TRUE(mesh.GetIndicesMaterials().empty());

    ASSERT_TRUE(MarkCompaction(mesh, depth, {0.053, 0.117}));
    ASSERT_EQ(mesh.GetIndicesMaterials().size(), mesh.GetIndicesVertices().size());
    double area[3] = {0, 0, 0};
    for (size_t f = 0; f < mesh.GetIndicesVertices().size(); ++f) {
        const ChVector3i& face = mesh.GetIndicesVertices()[f];
        const auto& v = mesh.GetCoordsVertices();
        const double twice = Vcross(v[face[1]] - v[face[0]], v[face[2]] - v[face[0]]).z();
        EXPECT_GE(twice, 0.0) << "face " << f << " was turned over";
        area[mesh.GetIndicesMaterials()[f]] += 0.5 * twice;
    }
    // The contours lie at x = 5.3 and 11.7, but for the rows smoothed against the mesh's edges
    EXPECT_NEAR(area[0], 5.3 * 20, 0.5);
    EXPECT_NEAR(area[1], 6.4 * 20, 0.5);
    EXPECT_NEAR(area[0] + area[1] + area[2], 400.0, 1e-9);
}
