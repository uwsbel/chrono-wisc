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
// The quadtree of terrain tiles: its tiles cover the body once, carry the surface that physics samples, meet without a
// seam, and are as fine as the view asks. Their shadows and their place in a visual system's frame.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"
#include "chrono_planet/lod/ChTileSunlight.h"
#include "chrono_planet/planets/moon/ChMoon.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

bool Covers(const ChTileMesh& tile, double lon, double lat) {
    const double east = lon - tile.west - 360.0 * std::floor((lon - tile.west) / 360.0);
    return east > 0 && east < tile.width && lat > tile.south && lat < tile.south + tile.height;
}

// Split the tiles near the camera down to a level.
class ToLevel : public ChLodCriterion {
  public:
    explicit ToLevel(int level) : m_level(level) {}
    virtual double GetSplitDistance(const ChLodTile& tile) const override { return tile.level < m_level ? 2 * tile.width : 0; }

  private:
    int m_level;
};

int FinestLevel(const ChPlanetQuadtree& quadtree) {
    int finest = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        finest = std::max(finest, tile->level);
    return finest;
}

// A grid vertex of a tile, in its own shape and its parent's, planet-centered.
struct GridVertex {
    const ChTileMesh* tile;
    ChVector3d position, parent_position;
    ChVector3d normal, parent_normal;  // east, north, up
};

// The grid vertices of the tiles from a level on by place, so those of different tiles at one place are found together: all,
// or those on the tiles' borders.
std::map<std::pair<long long, long long>, std::vector<GridVertex>> VerticesByPlace(const ChPlanetQuadtree& quadtree, int min_level, bool borders_only) {
    std::map<std::pair<long long, long long>, std::vector<GridVertex>> places;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        if (tile->level < min_level)
            continue;
        const int divisions = ChPlanetSurface::GetTileDivisions(tile->level);
        for (int j = 0; j <= divisions; ++j)
            for (int i = 0; i <= divisions; ++i) {
                if (borders_only && i % divisions && j % divisions)
                    continue;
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

// Wherever the camera stands, one tile draws the ground there and one that on the far side of the body.
TEST(PlanetQuadtree, TilesCoverTheBodyOnce) {
    ChPlanetQuadtree quadtree(chrono_types::make_shared<ChPlanetSurface>(Ball()));
    quadtree.SetMaxZoom(6);
    for (const auto& [lon, lat] : std::vector<std::pair<double, double>>{{30.75, 20.19}, {-4.0, 0.5}, {-100.0, -33.0}, {179.5, 10.0}, {-179.5, 10.0}, {1.0, 88.0}, {-91.0, -88.0}}) {
        quadtree.Update(Ball().ToCartesian(lon, lat, 2000.0));
        int here = 0, across = 0;
        for (const ChTileMesh* tile : quadtree.GetMeshes()) {
            here += Covers(*tile, lon, lat);
            across += Covers(*tile, lon + 180, -lat);
        }
        EXPECT_EQ(here, 1) << "at (" << lon << ", " << lat << ")";
        EXPECT_EQ(across, 1) << "opposite (" << lon << ", " << lat << ")";
    }
}

// The vertices of a tile lie on the surface as a physics query at its zoom gives it.
TEST(PlanetQuadtree, MeshCarriesTheSurfaceAtItsZoom) {
    const auto surface = ChMoon::CreateSurface();
    ChPlanetQuadtree quadtree(surface);
    quadtree.SetMaxZoom(12);
    quadtree.Update(surface->GetBody().ToCartesian(30.75, 20.19, surface->GetElevation(30.75, 20.19) + 2.0));
    int checked = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        // Vertices are single precision about the tile center: millimeters from tiles a few kilometers wide
        if (tile->level < 9)
            continue;
        const int side = ChPlanetSurface::GetTileDivisions(tile->level) + 1;
        for (int k = 0; k < side * side; k += 37) {
            const ChTileVertex& vertex = tile->vertices[k];
            const ChVector2d at = tile->GetLonLat(vertex);
            EXPECT_NEAR(tile->GetPosition(vertex).Length() - surface->GetBody().GetRadius(), surface->GetElevation(at.x(), at.y(), tile->GetSpacing()), 2e-3) << "zoom " << tile->level;
            ++checked;
        }
    }
    EXPECT_GT(checked, 1000);
}

// What a tile blends from is its parent's surface, so a split changes nothing until the tile blends away from it: its
// parent shape passes through the parent's vertices, with their normals.
TEST(PlanetQuadtree, ParentShapeIsTheParentsSurface) {
    const auto surface = ChMoon::CreateSurface();
    for (const auto& [lon, lat] : kMorphSites) {
        for (int level : {5, 7}) {
            const ChVector3d camera = surface->GetBody().ToCartesian(lon, lat, surface->GetElevation(lon, lat) + 2.0);
            ChPlanetQuadtree quadtree(surface);
            quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level - 1));
            quadtree.Update(camera);
            const auto parents = VerticesByPlace(quadtree, level - 1, false);
            quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level));
            quadtree.Update(camera);
            int checked = 0;
            for (const auto& [place, vertices] : VerticesByPlace(quadtree, level, false)) {
                const auto parent = parents.find(place);
                if (parent == parents.end())
                    continue;
                for (const GridVertex& v : vertices) {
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
    const auto surface = ChMoon::CreateSurface();
    for (const auto& [lon, lat] : kMorphSites) {
        for (double height : {2.0, 3000.0}) {
            ChPlanetQuadtree quadtree(surface);
            const ChVector3d camera = surface->GetBody().ToCartesian(lon, lat, surface->GetElevation(lon, lat) + height);
            quadtree.Update(camera);
            int same_level = 0, across_levels = 0;
            for (const auto& [place, vertices] : VerticesByPlace(quadtree, 0, true)) {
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

// The rule by which tiles split is the caller's to set, and one that counts pixels follows the view.
TEST(PlanetQuadtree, SplitsFollowTheCriterionAndTheView) {
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    const auto finest = [&](std::shared_ptr<const ChLodCriterion> criterion, double fov = CH_PI_4, int viewport_height = 1080) {
        ChPlanetQuadtree quadtree(surface);
        if (criterion)
            quadtree.SetLodCriterion(criterion);
        quadtree.SetViewport(fov, viewport_height);
        quadtree.Update(Ball().ToCartesian(30.75, 20.19, 500.0));
        return FinestLevel(quadtree);
    };
    EXPECT_EQ(finest(chrono_types::make_shared<ToLevel>(0)), 0);
    EXPECT_EQ(finest(chrono_types::make_shared<ToLevel>(5)), 5);

    const auto by_pixels = chrono_types::make_shared<ChScreenSpaceLod>(15.0);
    EXPECT_GT(finest(chrono_types::make_shared<ChScreenSpaceLod>(5.0)), finest(by_pixels));
    EXPECT_GT(finest(nullptr, CH_PI_4, 2160), finest(nullptr, CH_PI_4, 540));
    EXPECT_GT(finest(by_pixels, CH_PI_4 / 4), finest(by_pixels));  // a longer lens
}

// A long lens refines what it looks at as much as ever, and leaves the rest of the body as a 45 degree lens would, so
// its tiles stay few. It keeps them while it sways a little.
TEST(PlanetQuadtree, ALongLensRefinesOnlyWhatItSees) {
    const ChPlanetBody body = Ball();
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
    const ChVector3d camera = body.ToCartesian(0.0, 0.0, 2.0e6), target = body.ToCartesian(20.0, 10.0, 0.0);
    const double fov = CH_DEG_TO_RAD, half_angle = 0.9 * CH_DEG_TO_RAD;
    auto aim = [&](ChPlanetQuadtree& quadtree, const ChVector3d& at) {
        quadtree.SetViewCone(at - camera, half_angle);
        quadtree.Update(camera);
    };
    auto level_at = [](const ChPlanetQuadtree& quadtree, double lon, double lat) {
        for (const ChTileMesh* tile : quadtree.GetMeshes())
            if (Covers(*tile, lon, lat))
                return tile->level;
        return -1;
    };
    ChPlanetQuadtree all_round(surface), normal(surface), lens(surface);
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
}

// On a smooth ball the Sun is seen wherever it is above the horizon, half of it at the horizon.
TEST(PlanetQuadtree, SunlightEndsAtTheTerminator) {
        const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    const ChTileSunlight sunlight(surface);
    for (double lat : {0.0, -60.0, -88.0}) {
        const double step = 0.02;
        const ChGeoGrid grid{170.0, lat, step / std::cos(lat * CH_DEG_TO_RAD), step, 100, 100, step};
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
    const double meters_per_degree = Ball().GetMetersPerDegree(), height = 500.0;
    for (double lat : {0.0, -85.0}) {
        // The Sun stands in the north, over a ridge along a parallel: the ground south of it is in the dark
        const double ridge = lat, elevation = 5.0;
        const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball(), chrono_types::make_shared<FunctionSampler>([&](double, double at) {
            return height * std::clamp(1.4 - std::abs(at - ridge) * meters_per_degree / 1000.0, 0.0, 1.0);
        }));
        const double end = 400.0 + height / std::tan(elevation * CH_DEG_TO_RAD);  // 6.1 km from the middle of its flat top
        const double step = 100.0 / meters_per_degree, lon = 35.0;
        const double top = ridge - 3000.0 / meters_per_degree;  // the grid starts past the foot of the ridge
        const ChGeoGrid grid{lon, top - 49.5 * step, step / std::cos(lat * CH_DEG_TO_RAD), step, 50, 50, step};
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

// Both shapes of the planet have the ground at a site where the flat site frame, and physics, have it. The one for a site
// keeps it so under a viewpoint that goes away from it.
TEST(PlanetQuadtree, RoundPlanetTouchesTheSiteFrameUnderTheCamera) {
    const ChSiteFrame site(Ball(), 30.75, 20.19, -2300.0);
    const double radius = site.GetRadius();
    for (const auto shape : {ChTilePlacement::Shape::SITE, ChTilePlacement::Shape::SPHERE}) {
        const ChTilePlacement placement(site, shape);
        for (const ChVector3d& camera : {ChVector3d(0, 0, 2), ChVector3d(900, -700, 40), ChVector3d(-20000, 15000, 3000), ChVector3d(400000, -900000, 2e6)}) {
            if (shape == ChTilePlacement::Shape::SPHERE && camera.x() != 0)
                continue;
            const ChFrame<> frame = placement.GetFrame(camera);
            const auto drawn = [&](const ChVector3d& p) {  // where the ground at a point of the flat frame is drawn
                double lon, lat;
                site.ToLonLat(p.x(), p.y(), lon, lat);
                const ChVector3d on_planet = Ball().ToCartesian(lon, lat, site.GetOriginElevation() + p.z());
                return frame.TransformPointLocalToParent(placement.FromPlanetDirection(on_planet - placement.ToPlanet(VNULL)));
            };
            EXPECT_LT((drawn(camera) - camera).Length(), 1e-2);
            const ChVector3d ground(camera.x(), camera.y(), 0);
            for (double d : {10.0, 300.0}) {
                const ChVector3d there = drawn(ground + ChVector3d(0, d, 0));
                EXPECT_NEAR(there.z(), -d * d / (2 * radius), 1e-2 + 1e-3 * d * d / radius);  // and a horizon beyond
                // The flat map shears with distance from the site, and its meters are those of the reference sphere
                if (ground.Length() < 0.1 * radius)
                    EXPECT_LT((there - ground - ChVector3d(0, d, 0)).Length(), 1e-3 + d * (d + ground.Length() + std::abs(site.GetOriginElevation())) / radius);
            }
        }
    }
}
