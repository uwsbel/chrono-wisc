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
#include <atomic>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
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

// The level of the tile that draws the ground at a place.
int LevelAt(const ChPlanetQuadtree& quadtree, double lon, double lat) {
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        if (Covers(*tile, lon, lat))
            return tile->level;
    return -1;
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
    ChPlanetQuadtree all_round(surface), normal(surface), lens(surface);
    all_round.SetViewport(8 * fov, 1080);  // no cone; a longer lens takes too many tiles
    all_round.Update(camera);
    normal.Update(camera);
    lens.SetViewport(8 * fov, 1080);
    lens.SetViewCone(target - camera, 8 * half_angle);
    lens.Update(camera);
    EXPECT_EQ(LevelAt(lens, 20.01, 10.01), LevelAt(all_round, 20.01, 10.01));
    EXPECT_GT(LevelAt(lens, 20.01, 10.01), LevelAt(normal, 20.01, 10.01));
    EXPECT_EQ(LevelAt(lens, -40.01, -20.01), LevelAt(normal, -40.01, -20.01));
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

// With a few splits to an Update the tiles come to the same as with all of them in one, over more Updates, and the ground
// that the view holds is as fine as it gets before the ground behind the camera is.
TEST(PlanetQuadtree, AFewSplitsAtATimeRefineTheViewFirst) {
    const ChPlanetBody body = Ball();
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(body);
    // From 2 km up, down at the ground 2 km to the east. The ground as far to the west is behind the camera
    const double lon = 30.75, lat = 20.19, east = 2000.0 / (body.GetMetersPerDegree() * std::cos(lat * CH_DEG_TO_RAD));
    const ChVector3d camera = body.ToCartesian(lon, lat, 2000.0);
    auto places = [](const ChPlanetQuadtree& quadtree) {
        std::set<std::tuple<int, double, double>> places;
        for (const ChTileMesh* tile : quadtree.GetMeshes())
            places.insert({tile->level, tile->west, tile->south});
        return places;
    };

    ChPlanetQuadtree whole(surface), stepped(surface);
    for (ChPlanetQuadtree* quadtree : {&whole, &stepped}) {
        quadtree->SetMaxZoom(12);
        quadtree->SetViewCone(body.ToCartesian(lon + east, lat, 0.0) - camera, 0.4);
    }
    whole.Update(camera);
    const int ahead = LevelAt(whole, lon + east, lat), behind = LevelAt(whole, lon - east, lat);
    ASSERT_GT(ahead, 8);
    ASSERT_GT(behind, 8);

    const int splits = 8;
    stepped.Update(camera, 0);
    EXPECT_EQ(LevelAt(stepped, lon + east, lat), 0);
    int updates = 0, ahead_done = 0, behind_done = 0;
    for (unsigned long long version = 0; stepped.GetMeshSetVersion() != version && updates < 10000; ++updates) {
        version = stepped.GetMeshSetVersion();
        const size_t tiles = stepped.GetMeshes().size();
        stepped.Update(camera, splits);
        EXPECT_LE(stepped.GetMeshes().size(), tiles + 3 * splits);  // a split puts four tiles in the place of one, at the most
        if (!ahead_done && LevelAt(stepped, lon + east, lat) == ahead)
            ahead_done = updates + 1;
        if (!behind_done && LevelAt(stepped, lon - east, lat) == behind)
            behind_done = updates + 1;
    }
    EXPECT_EQ(places(stepped), places(whole));
    EXPECT_GT(updates, 10);
    EXPECT_LT(ahead_done, behind_done);
}

// The heights that the surface has for the samples of a grid and the ground towards the Sun.
std::vector<double> HeightsFor(const ChPlanetSurface& surface, const ChGeoGrid& samples, const ChVector3d& to_sun) {
    std::vector<double> heights;
    surface.GetStaticElevationGrid(ChTileSunlight::GetHeightGrid(samples, to_sun), heights);
    return heights;
}

// The shares of the Sun seen at the samples of a grid.
std::vector<float> SharesOf(const ChTileSunlight& sunlight, const ChPlanetSurface& surface, const ChGeoGrid& samples, const ChVector3d& to_sun) {
    return sunlight.GetShares(samples, HeightsFor(surface, samples, to_sun), to_sun);
}

// On a smooth ball the Sun is seen wherever it is above the horizon, half of it at the horizon.
TEST(PlanetQuadtree, SunlightEndsAtTheTerminator) {
        const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    const ChTileSunlight sunlight(surface);
    for (double lat : {0.0, -60.0, -88.0}) {
        const double step = 0.02;
        const ChGeoGrid samples{170.0, lat, step / std::cos(lat * CH_DEG_TO_RAD), step, 98, 98, step};
        const double middle = samples.lon0 + 48.5 * samples.step_lon;
        // The terminator runs down the middle of the grid
        const ChVector3d to_sun = ChPlanetBody("Sun", 1.0).ToCartesian(middle + 90.0, 0.0, 0.0);
        const auto shares = SharesOf(sunlight, *surface, samples, to_sun);
        ASSERT_EQ(shares.size(), 98u * 98u);
        for (int row = 0; row < 98; ++row) {
            EXPECT_EQ(shares[row * 98], 0.0f) << lat;
            EXPECT_EQ(shares[row * 98 + 97], 1.0f) << lat;
            EXPECT_NEAR(0.5 * (shares[row * 98 + 48] + shares[row * 98 + 49]), 0.5, 0.1) << lat;
        }
        // Past the terminator the shadow of the ball is as high as the ball falls away under the line that touches it
        const auto tops = sunlight.GetShadowTops(samples, HeightsFor(*surface, samples, to_sun), to_sun);
        const double past = 48.5 * step * CH_DEG_TO_RAD;
        EXPECT_NEAR(tops[0].height, Ball().GetRadius() * (1 / std::cos(past) - 1), 25.0) << lat;
        EXPECT_LT(tops[97].height, 0.0f) << lat;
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
        const ChGeoGrid samples{lon, top - 48.5 * step, step / std::cos(lat * CH_DEG_TO_RAD), step, 48, 48, step};
        const double middle = (lon + 23.5 * samples.step_lon) * CH_DEG_TO_RAD, tilt = (ridge - elevation) * CH_DEG_TO_RAD;
        const ChVector3d to_sun(-std::sin(tilt) * std::cos(middle), -std::sin(tilt) * std::sin(middle), std::cos(tilt));
        const auto shares = SharesOf(ChTileSunlight(surface), *surface, samples, to_sun);
        int dark = 0;  // samples from the north, the first at 150 m from the grid's edge
        while (dark < 48 && shares[(47 - dark) * 48 + 24] < 0.5f)
            ++dark;
        EXPECT_EQ(shares[24], 1.0f);  // far from the ridge
        EXPECT_NEAR(3100.0 + 100.0 * dark, end, 200.0) << lat;

        // The shadow reaches up to the line from the edge of the ridge's top to the middle of the Sun. A thing that rises
        // through it sees the Sun come out over the height that the Sun's disk spans there, as the ground does along it
        const auto tops = ChTileSunlight(surface).GetShadowTops(samples, HeightsFor(*surface, samples, to_sun), to_sun);
        ASSERT_EQ(tops.size(), shares.size());
        for (int row = 0; row < 48; ++row) {
            const auto& top = tops[row * 48 + 24];
            const double from_edge = 3150.0 + 100.0 * (47 - row) - 400.0, line = height - from_edge * std::tan(elevation * CH_DEG_TO_RAD);
            if (line > 20.0) {
                EXPECT_NEAR(top.height, line, 20.0) << lat << " " << row;
                EXPECT_NEAR(top.blur, from_edge * 0.00465, 10.0) << lat << " " << row;
            }
            EXPECT_NEAR(std::clamp(0.5 - 0.5 * top.height / top.blur, 0.0, 1.0), shares[row * 48 + 24], 0.25) << lat << " " << row;
        }
    }
}

// Far terrain is kept from one grid to the next. That changes no shadow, whatever came before, also next to the dateline.
TEST(PlanetQuadtree, SunlightDoesNotDependOnOtherGrids) {
    // The same hills everywhere, every 9 degrees of longitude
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball(), chrono_types::make_shared<FunctionSampler>([](double lon, double lat) {
        return 3000.0 * std::sin(40.0 * lon * CH_DEG_TO_RAD) * std::cos(50.0 * lat * CH_DEG_TO_RAD);
    }));
    const ChTileSunlight sunlight(surface);
    auto shares_at = [&](const ChTileSunlight& from, double west, double sun_lon) {
        const double step = 0.9375 / 32;
        const ChGeoGrid samples{west + 0.5 * step, 15.0 + 0.5 * step, step, step, 32, 32, step};
        return SharesOf(from, *surface, samples, ChPlanetBody("Sun", 1.0).ToCartesian(sun_lon, 8.0, 0.0));
    };
    int shaded = 0;
    for (double west : {-180.0, 179.0625, -179.0625, 178.125, -180.0}) {
        const auto shares = shares_at(sunlight, west, -90.0);
        EXPECT_EQ(shares, shares_at(ChTileSunlight(surface), west, -90.0)) << west;
        const auto far_from_dateline = shares_at(sunlight, west < 0 ? west + 180.0 : west - 180.0, 90.0);
        for (size_t k = 0; k < shares.size(); ++k)
            ASSERT_NEAR(shares[k], far_from_dateline[k], 1e-3) << west;
        shaded += static_cast<int>(std::count_if(shares.begin(), shares.end(), [](float share) { return share < 0.5f; }));
    }
    EXPECT_GT(shaded, 100);
    EXPECT_LT(shaded, 5 * 32 * 32 - 100);
}

// Tiles are built on several threads. What a sampler throws there comes out of Update, and leaves tiles that can be drawn
// and refined later.
TEST(PlanetQuadtree, ErrorsWhileBuildingLeaveWholeTiles) {
    auto fails = std::make_shared<std::atomic<bool>>(true);
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball(), chrono_types::make_shared<FunctionSampler>([fails](double, double) {
        if (*fails)
            throw std::runtime_error("no data");
        return 0.0;
    }));
    ChPlanetQuadtree quadtree(surface);
    const auto criterion = [](int level) { return chrono_types::make_shared<ToLevel>(level); };
    quadtree.SetLodCriterion(criterion(0));
    const ChVector3d camera = Ball().ToCartesian(30.75, 20.19, 2000.0);
    EXPECT_THROW(quadtree.Update(camera), std::runtime_error);
    EXPECT_TRUE(quadtree.GetMeshes().empty());

    *fails = false;
    quadtree.Update(camera);
    const size_t roots = quadtree.GetMeshes().size();
    EXPECT_EQ(roots, 24u * 12u);

    *fails = true;
    quadtree.SetLodCriterion(criterion(4));
    EXPECT_THROW(quadtree.Update(camera), std::runtime_error);
    EXPECT_EQ(quadtree.GetMeshes().size(), roots);
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        EXPECT_FALSE(tile->vertices.empty());

    *fails = false;
    quadtree.Update(camera);
    EXPECT_EQ(FinestLevel(quadtree), 4);
}

// A tile that merges keeps the tiles it had split into, and has them back as they were, with nothing asked of the surface,
// if it splits again. Tiles past the number that may be kept are not, nor are those where the surface changed since.
TEST(PlanetQuadtree, MergedTilesComeBackWhenTheirTileSplitsAgain) {
    const double lon = 30.75, lat = 20.19;
    auto samples = std::make_shared<std::atomic<long long>>(0);
    const auto ground = chrono_types::make_shared<ChPlanetSurface>(Ball(), chrono_types::make_shared<FunctionSampler>([samples](double at_lon, double at_lat) {
        ++*samples;
        return 30.0 * std::sin(40 * at_lon * CH_DEG_TO_RAD) * std::cos(40 * at_lat * CH_DEG_TO_RAD);
    }));
    const auto ruts = chrono_types::make_shared<ChDeformationFilter>(ground->MakeSiteFrame(lon, lat), 0.1);
    ChPlanetQuadtree quadtree(ground->CreateView(ruts));
    const ChVector3d camera = Ball().ToCartesian(lon, lat, 500.0);
    auto refine_to = [&](int level) {
        quadtree.SetLodCriterion(chrono_types::make_shared<ToLevel>(level));
        quadtree.Update(camera);
    };
    using Place = std::pair<double, double>;
    auto finest = [&] {
        std::map<Place, std::uint64_t> ids;
        for (const ChTileMesh* tile : quadtree.GetMeshes())
            if (tile->level == 6)
                ids[{tile->west, tile->south}] = tile->id;
        return ids;
    };

    refine_to(6);
    const auto first = finest();
    ASSERT_GT(first.size(), 8u);
    EXPECT_TRUE(quadtree.GetKeptMeshes().empty());

    // Merged, they are kept under the ids they had
    refine_to(5);
    EXPECT_EQ(FinestLevel(quadtree), 5);
    EXPECT_EQ(quadtree.GetKeptMeshes().size(), first.size());
    for (const ChTileMesh* kept : quadtree.GetKeptMeshes())
        EXPECT_EQ(kept->id, first.at({kept->west, kept->south}));

    // They come back to the same places under new ids, and none is built
    *samples = 0;
    const auto version = quadtree.GetMeshSetVersion();
    refine_to(6);
    EXPECT_EQ(*samples, 0);
    EXPECT_GT(quadtree.GetMeshSetVersion(), version);
    EXPECT_TRUE(quadtree.GetKeptMeshes().empty());
    const auto second = finest();
    EXPECT_EQ(second.size(), first.size());
    for (const auto& tile : second) {
        ASSERT_EQ(first.count(tile.first), 1u);
        EXPECT_GT(tile.second, first.rbegin()->second);
    }
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        EXPECT_FALSE(tile->vertices.empty());

    // No more are kept than may be, and the others are built again
    quadtree.SetMaxKeptTiles(8);
    refine_to(5);
    EXPECT_GT(quadtree.GetKeptMeshes().size(), 0u);
    EXPECT_LE(quadtree.GetKeptMeshes().size(), 8u);
    refine_to(6);
    EXPECT_GT(*samples, 0);
    EXPECT_EQ(finest().size(), first.size());

    // A change of the surface leaves only those kept that it does not reach
    quadtree.SetMaxKeptTiles(1000);
    refine_to(5);
    EXPECT_EQ(quadtree.GetKeptMeshes().size(), first.size());
    ruts->SetNodes({{ChVector2i(0, 0), -0.05}});
    quadtree.Update(camera);
    const auto kept = quadtree.GetKeptMeshes();
    EXPECT_GT(kept.size(), 0u);
    EXPECT_LT(kept.size(), first.size());
    for (const ChTileMesh* tile : kept)
        EXPECT_FALSE(Covers(*tile, lon, lat));

    // None is kept if none may be
    quadtree.SetMaxKeptTiles(0);
    refine_to(6);
    refine_to(5);
    EXPECT_TRUE(quadtree.GetKeptMeshes().empty());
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

// A placement names the place on the planet of a point of the scene, and the point of a place.
TEST(PlanetQuadtree, PlacementsNameThePlacesOfScenePoints) {
    const ChSiteFrame site(Ball(), 30.75, 20.19, -2300.0);
    for (const auto shape : {ChTilePlacement::Shape::SITE, ChTilePlacement::Shape::SPHERE}) {
        const ChTilePlacement placement(site, shape);
        double lon, lat;
        placement.ToLonLat(VNULL, lon, lat);
        EXPECT_NEAR(lon, 30.75, 1e-9);
        EXPECT_NEAR(lat, 20.19, 1e-9);
        for (const ChVector3d& point : {ChVector3d(900, -700, 40), ChVector3d(-20000, 15000, 3000)}) {
            placement.ToLonLat(point, lon, lat);
            EXPECT_NEAR(lat, 20.19 + point.y() / Ball().GetMetersPerDegree(), 3e-3);  // a plane and a ball part with distance
            const double elevation = shape == ChTilePlacement::Shape::SITE ? site.GetOriginElevation() + point.z() : placement.ToPlanet(point).Length() - Ball().GetRadius();
            EXPECT_LT((placement.FromLonLat(lon, lat, elevation) - point).Length(), 1e-6);
        }
    }
}
