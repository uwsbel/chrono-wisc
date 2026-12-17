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
#include <map>
#include <stdexcept>
#include <utility>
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
#include "chrono_planet/lod/ChTileSunlight.h"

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
    return {tile.west, tile.south, tile.width, tile.height};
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

namespace {

// A grid vertex of a tile, in its own shape and its parent's, planet-centered.
struct GridVertex {
    const ChTileMesh* tile;
    ChVector3d position, parent_position;
    ChVector3d normal, parent_normal;  // east, north, up
};

// The grid vertices of every tile by place, so those of different tiles at one place are found together.
std::map<std::pair<long long, long long>, std::vector<GridVertex>> VerticesByPlace(const ChPlanetQuadtree& quadtree) {
    std::map<std::pair<long long, long long>, std::vector<GridVertex>> places;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        const int divisions = ChLevelOfDetail::GetDivisions(tile->level);
        for (int j = 0; j <= divisions; ++j)
            for (int i = 0; i <= divisions; ++i) {
                const ChTileVertex& v = tile->vertices[static_cast<size_t>(j) * (divisions + 1) + i];
                places[{std::llround((tile->west + tile->width * i / divisions) * 1e10), std::llround((tile->south + tile->height * j / divisions) * 1e10)}].push_back(
                    {tile, tile->GetPosition(v), tile->center + ChVector3d(v.parent_position[0], v.parent_position[1], v.parent_position[2]), ChVector3d(v.slope[0], v.slope[1], 1).GetNormalized(),
                     ChVector3d(v.parent_slope[0], v.parent_slope[1], 1).GetNormalized()});
            }
    }
    return places;
}

double DegreesBetween(const ChVector3d& a, const ChVector3d& b) {
    return std::asin(std::min(1.0, Vcross(a, b).Length())) * CH_RAD_TO_DEG;
}

// Sites where tiles split in four, and where the last split was in two, north and south.
const std::vector<std::pair<double, double>> kMorphSites = {{30.75, 20.19}, {30.75, 58.0}, {-100.0, -58.0}};

}  // namespace

// What a tile blends from is its parent's surface, so a split changes nothing until the tile blends away from it: its
// parent shape passes through the parent's vertices, with their normals.
TEST(PlanetQuadtree, ParentShapeIsTheParentsSurface) {
    const auto surface = ChMoon().CreateSurface();
    surface->SetLevelOfDetail(ChLevelOfDetail(1.0));
    for (const auto& [lon, lat] : kMorphSites) {
        for (int level : {1, 3}) {
            ChPlanetQuadtree quadtree(surface, 2);
            const ChVector3d camera = surface->GetBody().ToCartesian(lon, lat, surface->GetElevation(lon, lat) + 2.0);
            quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level - 1));
            quadtree.Update(camera);
            const auto parents = VerticesByPlace(quadtree);
            quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level));
            quadtree.Update(camera);
            int checked = 0;
            for (const auto& [place, vertices] : VerticesByPlace(quadtree)) {
                const auto parent = parents.find(place);
                // Tiles below the horizon stay coarse
                if (parent == parents.end() || parent->second[0].tile->level != level - 1)
                    continue;
                for (const GridVertex& v : vertices) {
                    if (v.tile->level != level)
                        continue;
                    ASSERT_LT((v.parent_position - parent->second[0].position).Length(), 0.01) << "zoom " << level << " at latitude " << lat;
                    ASSERT_LT(DegreesBetween(v.parent_normal, parent->second[0].normal), 0.01) << "zoom " << level << " at latitude " << lat;
                    ++checked;
                }
            }
            EXPECT_GT(checked, 100);
        }
    }
}

// Where tiles meet, whatever their levels, they put the vertices they share in one place with one normal, so nothing
// shows where one ends and the next begins. The few latitudes at which tiles change from square to twice as wide are
// the exception: neighbors across those differ in their cells along the edge.
TEST(PlanetQuadtree, TilesMeetWithoutASeam) {
    const auto surface = ChMoon().CreateSurface();
    for (const auto& [lon, lat] : kMorphSites) {
        for (double height : {2.0, 3000.0}) {
            ChPlanetQuadtree quadtree(surface, 2);
            const ChVector3d camera = surface->GetBody().ToCartesian(lon, lat, surface->GetElevation(lon, lat) + height);
            quadtree.Update(camera);
            int same_level = 0, across_levels = 0;
            for (const auto& [place, vertices] : VerticesByPlace(quadtree)) {
                // As ChTileDrawsVSG draws them
                std::vector<std::pair<ChVector3d, ChVector3d>> drawn;
                for (const GridVertex& v : vertices) {
                    const ChMorphRange range = quadtree.GetMorphRange(v.tile->level);
                    const double distance = (v.position - camera).Length();
                    const double t = range.end > range.start ? std::clamp((distance - range.start) / (range.end - range.start), 0.0, 1.0) : 0.0;
                    const double morph = t * t * (3 - 2 * t);
                    drawn.push_back({v.position + (v.parent_position - v.position) * morph, (v.normal + (v.parent_normal - v.normal) * morph).GetNormalized()});
                }
                for (size_t k = 1; k < drawn.size(); ++k) {
                    const double distance = (drawn[0].first - camera).Length();
                    // A coarse tile this near was not split because it is below the horizon, out of sight
                    const int coarser = std::min(vertices[0].tile->level, vertices[k].tile->level);
                    if (vertices[0].tile->level != vertices[k].tile->level && distance < quadtree.GetMorphRange(coarser + 1).end)
                        continue;
                    ASSERT_LT((drawn[k].first - drawn[0].first).Length(), 1e-3 + 1e-5 * distance) << "zooms " << vertices[0].tile->level << " and " << vertices[k].tile->level << " at latitude " << lat;
                    ASSERT_LT(DegreesBetween(drawn[k].second, drawn[0].second), 0.1) << "zooms " << vertices[0].tile->level << " and " << vertices[k].tile->level << " at latitude " << lat;
                    ++(vertices[0].tile->level == vertices[k].tile->level ? same_level : across_levels);
                }
            }
            EXPECT_GT(same_level, 1000);
            EXPECT_GT(across_levels, 200);
        }
    }
}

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

// A long lens refines what it looks at as much as ever, and leaves the rest of the body as a 45 degree lens would, so
// its tiles stay few. It keeps them while it sways a little.
TEST(PlanetQuadtree, ALongLensRefinesOnlyWhatItSees) {
    const ChPlanetBody body("Ball", 1737400.0);
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
    const ChVector3d camera = body.ToCartesian(0.0, 0.0, 2.0e6), target = body.ToCartesian(20.0, 10.0, 0.0);
    const double fov = CH_DEG_TO_RAD, half_angle = 0.9 * CH_DEG_TO_RAD;
    auto aim = [&](ChPlanetQuadtree& quadtree, const ChVector3d& at) {
        quadtree.SetViewCone(at - camera, half_angle);
        quadtree.Update(camera);
    };
    auto level_at = [](const ChPlanetQuadtree& quadtree, double lon, double lat) {
        for (const ChTileMesh* tile : quadtree.GetMeshes())
            if (ExtentOf(*tile).Contains(lon, lat))
                return tile->level;
        return -1;
    };
    ChPlanetQuadtree all_round(surface, 12), normal(surface, 12), lens(surface, 12);
    all_round.SetViewport(8 * fov, 1080);  // no cone; a longer lens takes too many tiles
    all_round.Update(camera);
    normal.Update(camera);
    lens.SetViewport(8 * fov, 1080);
    lens.SetViewCone(target - camera, 8 * half_angle);
    lens.Update(camera);
    EXPECT_EQ(level_at(lens, 20.01, 10.01), level_at(all_round, 20.01, 10.01));
    EXPECT_GT(level_at(lens, 20.01, 10.01), level_at(normal, 20.01, 10.01));
    EXPECT_EQ(level_at(lens, -40.01, -20.01), level_at(normal, -40.01, -20.01));
    EXPECT_LT(lens.GetMeshes().size(), all_round.GetMeshes().size() / 2);

    // A lens eight times as long sees an eighth as much each way, and takes about as many tiles
    const auto wide = lens.GetMeshes().size();
    lens.SetViewport(fov, 1080);
    aim(lens, target);
    EXPECT_LT(lens.GetMeshes().size(), 2 * wide);

    // Swaying to and fro by a tenth of the view settles on tiles that serve both ends
    const ChVector3d aside = target + ChVector3d(0, 0, 0.2 * half_angle * (target - camera).Length());
    for (int i = 0; i < 4; ++i)
        aim(lens, i % 2 ? target : aside);
    const auto settled = lens.GetMeshSetVersion();
    for (int i = 0; i < 4; ++i)
        aim(lens, i % 2 ? target : aside);
    EXPECT_EQ(lens.GetMeshSetVersion(), settled);

    // A normal lens is not affected by where it looks
    const auto before = normal.GetMeshSetVersion();
    aim(normal, target);
    EXPECT_EQ(normal.GetMeshSetVersion(), before);

    EXPECT_THROW(lens.SetViewCone(VNULL, half_angle), std::invalid_argument);
    EXPECT_THROW(lens.SetViewCone(target, 0.0), std::invalid_argument);
}

// On a smooth ball the Sun is seen wherever it is above the horizon, half of it at the horizon.
TEST(PlanetQuadtree, SunlightEndsAtTheTerminator) {
    const ChPlanetBody body("Ball", 1737400.0);
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
    const ChTileSunlight sunlight(surface);
    for (double lat : {0.0, -60.0, -88.0}) {
        const double step = 0.02;
        const ChGeoGrid grid{170.0, lat, step / std::cos(lat * CH_DEG_TO_RAD), step, 100, step};
        std::vector<double> heights;
        surface->GetStaticElevationGrid(grid, heights);
        const double middle = grid.lon0 + 49.5 * grid.step_lon;
        // The terminator runs down the middle of the grid
        const ChVector3d to_sun = ChPlanetBody("Sun", 1.0).ToCartesian(middle + 90.0, 0.0, 0.0);
        const auto shares = sunlight.GetShares(grid, heights, to_sun);
        ASSERT_EQ(shares.size(), 98u * 98u);
        for (int row = 0; row < 98; ++row) {
            EXPECT_EQ(shares[row * 98], 0.0f) << lat;
            EXPECT_EQ(shares[row * 98 + 97], 1.0f) << lat;
            EXPECT_NEAR(0.5 * (shares[row * 98 + 48] + shares[row * 98 + 49]), 0.5, 0.1) << lat;
        }
    }
}

// A ridge throws a shadow as long as its height over the tangent of the Sun's elevation, also onto a tile that it is
// not on, and near a pole.
TEST(PlanetQuadtree, RidgesCastShadows) {
    const ChPlanetBody body("Ball", 1737400.0);
    const double meters_per_degree = body.GetRadius() * CH_DEG_TO_RAD, height = 500.0;
    for (double lat : {0.0, -85.0}) {
        // The Sun stands in the north, over a ridge along a parallel: the ground south of it is in the dark
        const double ridge = lat, elevation = 5.0;
        const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
        surface->SetFallback(chrono_types::make_shared<ChElevationFunction>(
            [&](double, double at) { return height * std::clamp(1.4 - std::abs(at - ridge) * meters_per_degree / 1000.0, 0.0, 1.0); }));
        const double end = 400.0 + height / std::tan(elevation * CH_DEG_TO_RAD);  // 6.1 km from the middle of its flat top
        const double step = 100.0 / meters_per_degree, lon = 35.0;
        const double top = ridge - 3000.0 / meters_per_degree;  // the grid starts past the foot of the ridge
        const ChGeoGrid grid{lon, top - 49.5 * step, step / std::cos(lat * CH_DEG_TO_RAD), step, 50, step};
        std::vector<double> heights;
        surface->GetStaticElevationGrid(grid, heights);
        const double middle = (lon + 24.5 * grid.step_lon) * CH_DEG_TO_RAD, tilt = (ridge - elevation) * CH_DEG_TO_RAD;
        const ChVector3d to_sun(-std::sin(tilt) * std::cos(middle), -std::sin(tilt) * std::sin(middle), std::cos(tilt));
        const auto shares = ChTileSunlight(surface).GetShares(grid, heights, to_sun);
        int dark = 0;  // samples from the north, the first at 150 m from the grid's edge
        while (dark < 48 && shares[(47 - dark) * 48 + 24] < 0.5f)
            ++dark;
        EXPECT_EQ(shares[24], 1.0f);  // far from the ridge
        EXPECT_NEAR(3100.0 + 100.0 * dark, end, 200.0) << lat;
    }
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

// A round planet rolled to a camera has the ground about it where the flat site frame, and physics, have it, near the site
// or far from it, and a horizon beyond.
TEST(PlanetQuadtree, RoundPlanetTouchesTheSiteFrameUnderTheCamera) {
    const double radius = 1737400.0;
    const ChSiteFrame site(radius, 30.75, 20.19, -2300.0);
    const ChTilePlacement flat(site), round(site, ChTilePlacement::Shape::SPHERE);
    for (const ChVector3d& camera : {ChVector3d(0, 0, 2), ChVector3d(900, -700, 40), ChVector3d(-20000, 15000, 3000), ChVector3d(400000, -900000, 2e6)}) {
        const ChFrame<> roll = round.RollTo(camera);
        const auto drawn = [&](const ChVector3d& p) {  // where a point of the planet, given in the flat frame, is drawn
            const ChVector3d from_origin = flat.ToPlanet(p) - round.ToPlanet(VNULL);
            return roll.TransformPointLocalToParent(ChVector3d(Vdot(from_origin, round.ToPlanet(VECT_X) - round.ToPlanet(VNULL)),  //
                                                               Vdot(from_origin, round.ToPlanet(VECT_Y) - round.ToPlanet(VNULL)),  //
                                                               Vdot(from_origin, round.ToPlanet(VECT_Z) - round.ToPlanet(VNULL))));
        };
        EXPECT_LT((drawn(camera) - camera).Length(), 1e-2);
        const ChVector3d ground(camera.x(), camera.y(), 0);
        EXPECT_LT((drawn(ground) - ground).Length(), 1e-2);
        for (const ChVector3d& step : {ChVector3d(10, 0, 0), ChVector3d(0, -10, 0), ChVector3d(300, 300, 0)}) {
            const double d = step.Length();
            EXPECT_NEAR(drawn(ground + step).z(), -d * d / (2 * radius), 1e-2 + 1e-3 * d * d / radius);
            // The flat map shears with distance from the site, and its meters are those of the reference sphere, not of
            // the ground above or below it; no placement of a round planet can follow either
            if (ground.Length() < 0.1 * radius)
                EXPECT_LT((drawn(ground + step) - ground - step).Length(), 1e-3 + d * (d + ground.Length() + std::abs(site.GetOriginElevation())) / radius);
        }
    }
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
