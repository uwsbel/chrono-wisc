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
// What the VSG plugin of Chrono::Planet draws tiles with, as far as it needs no window.
//
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

#include "gtest/gtest.h"

#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/lod/ChTileSunlight.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/visualization/BackgroundThread.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"
#include "chrono_planet/visualization/ChTerrainShadowsVSG.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

constexpr int size = ChTileNormalsVSG::kSize, border = ChTileNormalsVSG::kBorder, texels = ChTileNormalsVSG::kTexels;

ChVector3d NormalOf(uint32_t texel) {
    auto component = [texel](int shift) { return (texel >> shift & 1023u) / 511.5 - 1.0; };
    return ChVector3d(component(0), component(10), component(20));
}

// Ground that is brighter and darker in waves a few hundred meters long.
class Waves : public ChGroundBrightness {
  public:
    static float At(double lon, double lat) { return static_cast<float>(1.5 + std::sin(4000 * lon * CH_DEG_TO_RAD) * std::cos(4000 * lat * CH_DEG_TO_RAD)); }
    virtual void GetBrightness(const ChGeoGrid& grid, std::vector<float>& brightness) const override {
        brightness.resize(grid.GetNumSamples());
        grid.ForEach([&](size_t k, double lon, double lat) { brightness[k] = At(lon, lat); });
    }
};

// The procedural Moon.
struct Scene {
    std::shared_ptr<ChPlanetSurface> surface = ChMoon::CreateSurface();
    ChSiteFrame site = surface->MakeSiteFrame(30.75, 20.19);
    ChTilePlacement placement{site, ChTilePlacement::Shape::SPHERE};
    std::shared_ptr<ChPlanetQuadtree> quadtree = chrono_types::make_shared<ChPlanetQuadtree>(surface);
    ChTileNormalsVSG normals{surface, placement};
    Scene() { quadtree->SetMaxZoom(12); }
    ChTileLoaderVSG::View GetView(const ChVector3d& camera) const { return {placement.ToPlanet(camera), 0, 0, VNULL, 0}; }
};

}  // namespace

// The second level of a tile's normal map is its quarter of its parent's, so that the two can change places unseen.
TEST(PlanetVSG, NormalMapsGoOnInTheParents) {
    Scene scene;
    scene.quadtree->Update(scene.placement.ToPlanet(ChVector3d(0, 0, 100)));
    int checked = 0;
    for (const ChTileMesh* tile : scene.quadtree->GetMeshes()) {
        if (tile->level < 11)
            continue;
        ASSERT_NE(tile->parent, nullptr);
        ASSERT_LT(tile->width, tile->parent->width);  // split both ways, this far from the poles
        const auto maps = scene.normals.Get({tile, tile->parent});
        const auto own = maps[0], parents = maps[1];
        EXPECT_EQ(own->parent, parents);  // not built again
        const uint32_t* second_level = own->texels->data() + size * size;
        // The parent's texels over the tile, and half the border, which is as wide in the parent's
        const int column = border / 2 + (tile->west - tile->parent->west > 0.25 * tile->parent->width ? texels / 2 : 0);
        const int row = border / 2 + (tile->south - tile->parent->south > 0.25 * tile->parent->height ? texels / 2 : 0);
        int different = 0;
        for (int j = 0; j < size / 2; ++j)
            for (int i = 0; i < size / 2; ++i)
                different += second_level[j * size / 2 + i] != parents->texels->data()[(row + j) * size + column + i];
        EXPECT_EQ(different, 0);
        ++checked;
    }
    EXPECT_GT(checked, 4);
}

// A map goes on past its tile over the next ones, with what their own maps hold there: nothing shows at the border.
TEST(PlanetVSG, NormalMapsAgreeAcrossBorders) {
    Scene scene;
    scene.quadtree->Update(scene.placement.ToPlanet(ChVector3d(0, 0, 100)));
    const auto meshes = scene.quadtree->GetMeshes();
    int checked = 0;
    for (const ChTileMesh* tile : meshes) {
        for (const ChTileMesh* east : meshes) {
            const bool beside = east->level == tile->level && east->south == tile->south && std::abs(east->west - tile->west - tile->width) < 1e-9 * tile->width;
            if (!beside || tile->level < 11)
                continue;
            const auto maps = scene.normals.Get({tile, east});
            // The last columns of the one are the first of the other, the border's among them
            int different = 0;
            for (int j = 0; j < size; ++j)
                for (int i = 0; i < 2 * border; ++i)
                    different += maps[0]->texels->data()[j * size + texels + i] != maps[1]->texels->data()[j * size + i];
            EXPECT_EQ(different, 0);
            ++checked;
        }
    }
    EXPECT_GT(checked, 2);
    EXPECT_DOUBLE_EQ(ChTileNormalsVSG::GetMapCoord(0.0) * size, border);
    EXPECT_DOUBLE_EQ(ChTileNormalsVSG::GetMapCoord(1.0) * size, size - border);
}

// How bright the ground is comes as a second map, laid out as the normals are with a texel for each square of theirs: it
// holds the brightness at its texels, goes on past the tile with what the next tile holds, and its second level is the
// parent's. Without a brightness, all tiles share a single texel of 1.
TEST(PlanetVSG, BrightnessMapsAreLaidOutAsTheNormals) {
    Scene scene;
    scene.quadtree->Update(scene.placement.ToPlanet(ChVector3d(0, 0, 100)));
    const auto meshes = scene.quadtree->GetMeshes();
    auto brightness_of = [](uint16_t texel) { return texel / 65535.0 * ChTileNormalsVSG::kMaxBrightness; };
    const int size = ChTileNormalsVSG::kBrightnessSize, border = ChTileNormalsVSG::kBrightnessBorder, texels = ChTileNormalsVSG::kBrightnessTexels;
    EXPECT_EQ(size * ChTileNormalsVSG::kSquare, ChTileNormalsVSG::kSize);

    const auto even = scene.normals.Get({meshes.front(), meshes.back()});
    EXPECT_EQ(even[0]->brightness, even[1]->brightness);
    ASSERT_EQ(even[0]->brightness->valueCount(), 1u);
    EXPECT_NEAR(brightness_of(even[0]->brightness->data()[0]), 1.0, 1e-4);

    scene.normals.SetBrightness(chrono_types::make_shared<Waves>());
    int checked = 0, beside = 0;
    for (const ChTileMesh* tile : meshes) {
        if (tile->level < 11)
            continue;
        const auto maps = scene.normals.Get({tile, tile->parent});
        const uint16_t *own = maps[0]->brightness->data(), *parents = maps[1]->brightness->data();
        ASSERT_EQ(maps[0]->brightness->width(), static_cast<uint32_t>(size));

        // Texels are at the middles of the squares: the first is past the tile by all of the border but half a texel
        for (int j = 0; j < size; j += 9)
            for (int i = 0; i < size; i += 7) {
                const double lon = tile->west + (i - border + 0.5) * tile->width / texels, lat = tile->south + (j - border + 0.5) * tile->height / texels;
                ASSERT_NEAR(brightness_of(own[j * size + i]), Waves::At(lon, lat), 1e-4);
            }

        const int column = border / 2 + (tile->west - tile->parent->west > 0.25 * tile->parent->width ? texels / 2 : 0);
        const int row = border / 2 + (tile->south - tile->parent->south > 0.25 * tile->parent->height ? texels / 2 : 0);
        int different = 0;
        for (int j = 0; j < size / 2; ++j)
            for (int i = 0; i < size / 2; ++i)
                different += own[size * size + j * size / 2 + i] != parents[(row + j) * size + column + i];
        EXPECT_EQ(different, 0);
        ++checked;

        for (const ChTileMesh* east : meshes) {
            if (east->level != tile->level || east->south != tile->south || std::abs(east->west - tile->west - tile->width) > 1e-9 * tile->width)
                continue;
            const auto east_map = scene.normals.Get({east}).front();
            const uint16_t* easts = east_map->brightness->data();
            for (int j = 0; j < size; ++j)
                for (int i = 0; i < 2 * border; ++i)
                    ASSERT_NEAR(own[j * size + texels + i], easts[j * size + i], 1);  // of 65535: the same places, to rounding
            ++beside;
        }
    }
    EXPECT_GT(checked, 4);
    EXPECT_GT(beside, 2);
}

// A map holds the slopes of the surface: here under the site, where the tiles' frame is east, north and up.
TEST(PlanetVSG, NormalMapHoldsTheSlopes) {
    Scene scene;
    scene.quadtree->Update(scene.placement.ToPlanet(ChVector3d(0, 0, 100)));
    for (const ChTileMesh* tile : scene.quadtree->GetMeshes()) {
        const double column = (30.75 - tile->west) / tile->width * texels, row = (20.19 - tile->south) / tile->height * texels;
        if (column < 0 || column >= texels || row < 0 || row >= texels)
            continue;
        const auto map = scene.normals.Get({tile}).front();
        const ChVector3d normal = NormalOf(map->texels->data()[(border + static_cast<int>(row)) * size + border + static_cast<int>(column)]);
        EXPECT_NEAR(normal.Length(), 1.0, 0.003);

        const double step = tile->height / texels;
        const double lon = tile->west + (std::floor(column) + 0.5) / texels * tile->width;
        const double lat = tile->south + (std::floor(row) + 0.5) / texels * tile->height;
        const double run = 2 * step * scene.surface->GetBody().GetMetersPerDegree();
        const double north = (scene.surface->GetElevation(lon, lat + step, step) - scene.surface->GetElevation(lon, lat - step, step)) / run;
        EXPECT_NEAR(-normal.y() / normal.z(), north, 0.01);
        return;
    }
    FAIL() << "no tile holds the site";
}

// The share of the Sun that a map holds beside its normals is found for squares of texels, at their middles, and spread
// between them: a texel lies among the four squares nearest to it.
TEST(PlanetVSG, SunlightIsFoundForSquaresOfTexels) {
    Scene scene;
    // The Sun five degrees over the horizon in the east
    const ChVector3d to_sun = ChPlanetBody("Sun", 1.0).ToCartesian(30.75 + 85.0, 20.19 * std::cos(85.0 * CH_DEG_TO_RAD), 0.0);
    scene.normals.SetSunDirection(to_sun);
    scene.quadtree->Update(scene.placement.ToPlanet(ChVector3d(0, 0, 100)));
    const ChTileSunlight sunlight(scene.surface);
    const int square = ChTileNormalsVSG::kSquare, squares = ChTileNormalsVSG::kBrightnessSize;
    auto quarters = [](double share) { return static_cast<int>(std::lround(3.0 * share)); };

    int lit = 0, dark = 0, between = 0;
    for (const ChTileMesh* tile : scene.quadtree->GetMeshes()) {
        if (tile->level != 9)
            continue;
        const double step_lon = square * tile->width / texels, step_lat = square * tile->height / texels, past = border / square - 0.5;
        const ChGeoGrid middles{tile->west - past * step_lon, tile->south - past * step_lat, step_lon, step_lat, squares, squares, step_lat};
        std::vector<double> heights;
        scene.surface->GetStaticElevationGrid(ChTileSunlight::GetHeightGrid(middles, to_sun), heights);
        const std::vector<float> shares = sunlight.GetShares(middles, heights, to_sun);

        const auto map = scene.normals.Get({tile}).front();
        for (int j = 1; j < size - 1; ++j) {
            for (int i = 1; i < size - 1; ++i) {
                // The squares on either side of the texel, along a row and along a column
                const float* south = &shares[(j - 1) / square * squares + (i - 1) / square];
                const float* north = south + squares;
                const auto [least, most] = std::minmax({south[0], south[1], north[0], north[1]});
                const int held = static_cast<int>(map->texels->data()[j * size + i] >> 30);
                ASSERT_GE(held, quarters(least));
                ASSERT_LE(held, quarters(most));
                lit += least == 1.0f, dark += most == 0.0f, between += least < most;
            }
        }
    }
    EXPECT_GT(lit, 1000);
    EXPECT_GT(dark, 1000);
    EXPECT_GT(between, 100);
}

// The changes that a loader hands over add up to the tiles that the quadtree has for the last view.
TEST(PlanetVSG, LoadedChangesAddUp) {
    Scene scene;
    ChTileLoaderVSG loader(scene.quadtree, scene.placement);
    std::unordered_set<std::uint64_t> drawn;
    for (const ChVector3d& camera : {ChVector3d(0, 0, 20000), ChVector3d(3000, 0, 2000), ChVector3d(0, 0, 100)}) {
        const auto change = loader.Start(scene.GetView(camera), true).get();
        EXPECT_EQ(change.all, drawn.empty());
        EXPECT_EQ(change.geometry.size(), change.added.size());
        for (const std::uint64_t id : change.dropped)
            EXPECT_EQ(drawn.erase(id), 1u);
        for (const std::uint64_t id : change.added)
            EXPECT_TRUE(drawn.insert(id).second);
    }
    const auto meshes = scene.quadtree->GetMeshes();
    EXPECT_EQ(drawn.size(), meshes.size());
    for (const ChTileMesh* mesh : meshes)
        EXPECT_EQ(drawn.count(mesh->id), 1u);

    // Nothing changes while the camera stays, and everything when the settings do
    auto change = loader.Start(scene.GetView(ChVector3d(0, 0, 100)), true).get();
    EXPECT_TRUE(change.added.empty() && change.dropped.empty() && !change.all);
    loader.Reset(ChTileLoaderVSG::Settings());
    change = loader.Start(scene.GetView(ChVector3d(0, 0, 100)), true).get();
    EXPECT_TRUE(change.all && change.dropped.empty());
    EXPECT_EQ(change.added.size(), meshes.size());
}

// Loaded a few at a time, the tiles for a view come in several changes, which add up to the same tiles as all at once.
TEST(PlanetVSG, TilesLoadedAFewAtATimeAddUpToTheSame) {
    Scene whole, stepped;
    ChTileLoaderVSG whole_loader(whole.quadtree, whole.placement), stepped_loader(stepped.quadtree, stepped.placement);
    const ChVector3d high(0, 0, 20000), low(0, 0, 100);
    whole_loader.Start(whole.GetView(high), true).get();
    const auto first = stepped_loader.Start(stepped.GetView(high), true).get();
    std::unordered_set<std::uint64_t> drawn(first.added.begin(), first.added.end());

    const size_t num_at_once = whole_loader.Start(whole.GetView(low), true).get().added.size();
    int num_changes = 0;
    for (;; ++num_changes) {
        ASSERT_LT(num_changes, 1000);
        const auto change = stepped_loader.Start(stepped.GetView(low), false).get();
        if (change.added.empty() && change.dropped.empty())
            break;
        EXPECT_FALSE(change.all);
        EXPECT_LT(change.added.size(), num_at_once);
        for (const std::uint64_t id : change.dropped)
            EXPECT_EQ(drawn.erase(id), 1u);
        for (const std::uint64_t id : change.added)
            EXPECT_TRUE(drawn.insert(id).second);
    }
    EXPECT_GT(num_changes, 1);

    auto places = [](const Scene& scene) {
        std::set<std::tuple<int, double, double>> places;
        for (const ChTileMesh* mesh : scene.quadtree->GetMeshes())
            places.insert({mesh->level, mesh->west, mesh->south});
        return places;
    };
    EXPECT_EQ(places(stepped), places(whole));
    EXPECT_EQ(drawn.size(), stepped.quadtree->GetMeshes().size());
}

// Tiles that take the place of a coarser tile ease in, as one group for each change that has any. The first tiles do not,
// nor those that take the place of finer ones. Tiles that come back after they merged have the normal maps they had.
TEST(PlanetVSG, TilesInPlaceOfCoarserOnesEaseIn) {
    Scene scene;
    ChTileLoaderVSG loader(scene.quadtree, scene.placement);
    // The group that a tile's geometry eases in with: with the normals of its parent's shape
    auto group_of = [](const ChTileDrawsVSG::Geometry& geometry) { return static_cast<unsigned int>(geometry.draw->arrays[5]->data.cast<vsg::vec4Array>()->at(0).w); };
    using Place = std::tuple<int, double, double>;
    std::unordered_set<std::uint64_t> drawn;
    std::map<Place, vsg::ref_ptr<vsg::uintArray2D>> maps;
    unsigned int num_groups = 0;
    size_t num_same_maps = 0;

    // Load the tiles for a camera so high (m), check which of them ease in, and return how many do
    auto load = [&](double height) {
        const auto change = loader.Start(scene.GetView(ChVector3d(0, 0, height)), true).get();
        std::unordered_map<std::uint64_t, const ChTileMesh*> meshes;
        for (const ChTileMesh* mesh : scene.quadtree->GetMeshes())
            meshes[mesh->id] = mesh;
        size_t num_eased = 0;
        num_same_maps = 0;
        for (size_t k = 0; k < change.added.size(); ++k) {
            const ChTileMesh* mesh = meshes.at(change.added[k]);
            bool refines = false;
            for (const ChTileMesh* above = mesh->parent; above && !refines; above = above->parent)
                refines = drawn.count(above->id) > 0;
            EXPECT_EQ(group_of(change.geometry[k]), refines ? change.ease_group : 0u);
            num_eased += refines;
            auto& map = maps[Place(mesh->level, mesh->west, mesh->south)];
            num_same_maps += map == change.geometry[k].normal_map;
            map = change.geometry[k].normal_map;
        }
        EXPECT_EQ(change.ease_group, num_eased > 0 ? ++num_groups : 0u);
        for (const std::uint64_t id : change.dropped)
            drawn.erase(id);
        drawn.insert(change.added.begin(), change.added.end());
        return std::make_pair(num_eased, change.added.size());
    };

    EXPECT_EQ(load(20000).first, 0u);
    EXPECT_GT(load(100).first, 100u);
    // Farther again, the tiles under the camera take the place of finer ones, which are kept
    const auto up = load(20000);
    EXPECT_LT(up.first, up.second);
    EXPECT_GT(scene.quadtree->GetKeptMeshes().size(), 0u);
    // They come back with their maps, and ease in as any other
    EXPECT_GT(load(100).first, 100u);
    EXPECT_GT(num_same_maps, 0u);
    EXPECT_GE(num_groups, 2u);
}

// Painters of one's own decide what a tile is drawn with, and what they throw reaches whoever takes the tiles.
TEST(PlanetVSG, LoadedTilesArePainted) {
    struct Painter : public ChTilePainter {
        std::shared_ptr<ChVisualMaterial> fine = chrono_types::make_shared<ChVisualMaterial>();
        bool fail = false;
        virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override {
            if (fail)
                throw std::runtime_error("out of paint");
            if (tile.level >= 12)
                look.material = fine;
        }
    };
    Scene scene;
    ChTileLoaderVSG loader(scene.quadtree, scene.placement);
    auto painter = chrono_types::make_shared<Painter>();
    ChTileLoaderVSG::Settings settings;
    settings.painters = {painter};
    loader.Reset(settings);
    const auto change = loader.Start(scene.GetView(ChVector3d(0, 0, 100)), true).get();
    size_t fine = 0;
    for (const auto& tile : change.geometry) {
        EXPECT_TRUE(tile.draw);
        fine += tile.material == painter->fine;
    }
    EXPECT_GT(fine, 0u);
    EXPECT_LT(fine, change.geometry.size());

    painter->fail = true;
    loader.Reset(settings);
    EXPECT_THROW(loader.Start(scene.GetView(ChVector3d(0, 0, 100)), true).get(), std::runtime_error);
}

// What stands behind a ridge is in its shadow up to the line from the ridge's top to the Sun, wherever the map of the
// shadows' heights has come to lie.
TEST(PlanetVSG, TerrainShadowsReachUpBehindARidge) {
    // A ridge 30 m high along a parallel, 300 m north of the site, and the Sun 5 degrees up in the north
    const double lon = 35.0, lat = 10.0, height = 30.0, elevation = 5.0 * CH_DEG_TO_RAD, meters_per_degree = Ball().GetMetersPerDegree();
    const double ridge = lat + 300.0 / meters_per_degree;
    const auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball(), chrono_types::make_shared<FunctionSampler>([&](double, double at) {
        return height * std::clamp(1.4 - std::abs(at - ridge) * meters_per_degree / 20.0, 0.0, 1.0);  // flat for 8 m each way
    }));
    const double tilt = ridge * CH_DEG_TO_RAD - elevation;
    const ChVector3d to_sun(-std::sin(tilt) * std::cos(lon * CH_DEG_TO_RAD), -std::sin(tilt) * std::sin(lon * CH_DEG_TO_RAD), std::cos(tilt));

    const int map_size = 256;
    const auto heights = vsg3d::ChShadowHeightsVSG::create(map_size);
    ChTerrainShadowsVSG shadows(surface, ChTilePlacement(ChSiteFrame(Ball(), lon, lat, 0.0), ChTilePlacement::Shape::SITE), heights, 512.0);

    // The height of the shadow over a point of the scene, read as a shader does. None while the map is on its way.
    auto top_over = [&](double x, double y) -> std::optional<double> {
        heights->SetView(vsg::dmat4());
        const vsg::vec4 place = heights->GetFrame()->data.cast<vsg::mat4Value>()->value() * vsg::vec4(static_cast<float>(x), static_cast<float>(y), 0.0f, 1.0f);
        if (std::min(place.x, place.y) < 0 || std::max(place.x, place.y) >= 1)
            return std::nullopt;
        const float top = heights->GetMap()->imageView->image->data.cast<vsg::vec2Array2D>()->at(static_cast<int>(place.x * map_size), static_cast<int>(place.y * map_size)).x;
        return top > -1e5f ? std::optional<double>(top) : std::nullopt;
    };
    auto follow_until = [&](const ChVector3d& point, double x, double y) {
        for (int tries = 0; tries < 3000 && !top_over(x, y); ++tries) {
            shadows.Follow(point, to_sun);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return top_over(x, y);
    };

    // A point that passes by gets no map
    for (int k = 0; k < 100; ++k) {
        shadows.Follow(ChVector3d(100.0 * k, 0, 0), to_sun);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        EXPECT_FALSE(top_over(100.0 * k, 0.0)) << k;
    }

    // One that stays does. 200 m south of the ridge's middle the line from its edge has come down by 192 m times the tangent
    const auto behind = follow_until(VNULL, 3.0, 100.0);
    ASSERT_TRUE(behind);
    EXPECT_NEAR(*behind, height - 192.0 * std::tan(elevation), 2.0);
    const auto past = top_over(3.0, -150.0);  // the shadow ends 351 m from the middle
    ASSERT_TRUE(past);
    EXPECT_LT(*past, 0.0);
    EXPECT_FALSE(top_over(400.0, 100.0));

    // The map follows the point, and tells the same of the same place
    const auto moved = follow_until(ChVector3d(200.0, 0, 0), 400.0, 100.0);
    ASSERT_TRUE(moved);
    EXPECT_NEAR(*moved, *behind, 0.5);
    const auto again = top_over(3.0, 100.0);
    ASSERT_TRUE(again);
    EXPECT_NEAR(*again, *behind, 1e-3);
}

TEST(PlanetVSG, BackgroundThreadPassesErrorsOn) {
    BackgroundThread thread;
    EXPECT_THROW(thread.Start([] { throw std::runtime_error("expected"); }).get(), std::runtime_error);
    EXPECT_EQ(thread.Start([] { return 1; }).get(), 1);
}
