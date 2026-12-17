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
//
// What the VSG plugin of Chrono::Planet draws tiles with, as far as it needs no window.
//
// =============================================================================

#include <cmath>
#include <stdexcept>
#include <unordered_set>

#include "gtest/gtest.h"

#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/visualization/BackgroundThread.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

constexpr int size = ChTileNormalsVSG::kSize;

ChVector3d NormalOf(uint32_t texel) {
    auto component = [texel](int shift) { return (texel >> shift & 1023u) / 511.5 - 1.0; };
    return ChVector3d(component(0), component(10), component(20));
}

// The procedural Moon, split down to a camera 100 m above the site.
struct Scene {
    std::shared_ptr<ChPlanetSurface> surface = ChMoon().CreateSurface();
    ChSiteFrame site = surface->MakeSiteFrame(30.75, 20.19);
    ChTilePlacement placement{site, ChTilePlacement::Shape::SPHERE};
    ChPlanetQuadtree quadtree{surface, 10};
    ChTileNormalsVSG normals{surface, placement};
    Scene() {
        quadtree.SetMaxZoom(12);
        quadtree.Update(placement.ToPlanet(ChVector3d(0, 0, 100)));
    }
};

}  // namespace

// The second level of a tile's normal map is its quarter of its parent's, so that the two can change places unseen.
TEST(PlanetVSG, NormalMapsGoOnInTheParents) {
    Scene scene;
    int checked = 0;
    for (const ChTileMesh* tile : scene.quadtree.GetMeshes()) {
        if (tile->level < 11)
            continue;
        ASSERT_NE(tile->parent, nullptr);
        const auto maps = scene.normals.Get({tile, tile->parent});
        const auto own = maps[0], parents = maps[1];
        EXPECT_EQ(own->parent, parents);  // not built again
        const uint32_t* second_level = own->texels->data() + size * size;
        const int column = tile->west - tile->parent->west > 0.25 * tile->parent->width ? size / 2 : 0;
        const int row = tile->south - tile->parent->south > 0.25 * tile->parent->height ? size / 2 : 0;
        int different = 0;
        for (int j = 0; j < size / 2; ++j)
            for (int i = 0; i < size / 2; ++i)
                different += second_level[j * size / 2 + i] != parents->texels->data()[(row + j) * size + column + i];
        EXPECT_EQ(different, 0);
        ++checked;
    }
    EXPECT_GT(checked, 4);
}

// A map holds the slopes of the surface: here under the site, where the tiles' frame is east, north and up.
TEST(PlanetVSG, NormalMapHoldsTheSlopes) {
    Scene scene;
    for (const ChTileMesh* tile : scene.quadtree.GetMeshes()) {
        const double column = (30.75 - tile->west) / tile->width * size, row = (20.19 - tile->south) / tile->height * size;
        if (column < 0 || column >= size || row < 0 || row >= size)
            continue;
        const auto map = scene.normals.Get({tile}).front();
        const ChVector3d normal = NormalOf(map->texels->data()[static_cast<int>(row) * size + static_cast<int>(column)]);
        EXPECT_NEAR(normal.Length(), 1.0, 0.003);

        const double step = tile->height / size;
        const double lon = tile->west + (std::floor(column) + 0.5) / size * tile->width;
        const double lat = tile->south + (std::floor(row) + 0.5) / size * tile->height;
        const double run = 2 * step * scene.surface->GetBody().GetMetersPerDegree();
        const double north = (scene.surface->GetElevation(lon, lat + step, step) - scene.surface->GetElevation(lon, lat - step, step)) / run;
        EXPECT_NEAR(-normal.y() / normal.z(), north, 0.01);
        return;
    }
    FAIL() << "no tile holds the site";
}

// The changes that a loader hands over add up to the tiles that the quadtree has for the last view.
TEST(PlanetVSG, LoadedChangesAddUp) {
    Scene scene;
    auto quadtree = std::make_shared<ChPlanetQuadtree>(scene.surface, 10);
    quadtree->SetMaxZoom(12);
    ChTileLoaderVSG loader(quadtree, scene.placement);
    EXPECT_TRUE(loader.IsIdle());
    EXPECT_FALSE(loader.Take(true));

    std::unordered_set<std::uint64_t> drawn;
    for (const ChVector3d& camera : {ChVector3d(0, 0, 20000), ChVector3d(3000, 0, 2000), ChVector3d(0, 0, 100)}) {
        loader.Start({scene.placement.ToPlanet(camera), std::nullopt});
        EXPECT_FALSE(loader.IsIdle());
        const auto change = loader.Take(true);
        ASSERT_TRUE(change);
        EXPECT_TRUE(loader.IsIdle());
        EXPECT_EQ(change->all, drawn.empty());
        for (const std::uint64_t id : change->dropped)
            EXPECT_EQ(drawn.erase(id), 1u);
        for (const auto& tile : change->added) {
            EXPECT_TRUE(tile.geometry);
            EXPECT_TRUE(drawn.insert(tile.id).second);
        }
    }

    const auto meshes = quadtree->GetMeshes();
    EXPECT_EQ(drawn.size(), meshes.size());
    for (const ChTileMesh* mesh : meshes)
        EXPECT_EQ(drawn.count(mesh->id), 1u);

    // Nothing changes while the camera stays, and everything when the settings do
    loader.Start({scene.placement.ToPlanet(ChVector3d(0, 0, 100)), std::nullopt});
    auto change = loader.Take(true);
    EXPECT_TRUE(change->added.empty() && change->dropped.empty() && !change->all);
    loader.Reset(ChTileLoaderVSG::Settings());
    loader.Start({scene.placement.ToPlanet(ChVector3d(0, 0, 100)), std::nullopt});
    change = loader.Take(true);
    EXPECT_TRUE(change->all);
    EXPECT_TRUE(change->dropped.empty());
    EXPECT_EQ(change->added.size(), meshes.size());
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
    auto quadtree = std::make_shared<ChPlanetQuadtree>(scene.surface, 10);
    quadtree->SetMaxZoom(12);
    ChTileLoaderVSG loader(quadtree, scene.placement);
    auto painter = chrono_types::make_shared<Painter>();
    ChTileLoaderVSG::Settings settings;
    settings.painters = {painter};
    const ChTileLoaderVSG::View view{scene.placement.ToPlanet(ChVector3d(0, 0, 100)), std::nullopt};
    loader.Reset(settings);
    loader.Start(view);
    const auto change = loader.Take(true);
    size_t fine = 0;
    for (const auto& tile : change->added) {
        EXPECT_TRUE(tile.material == painter->fine || tile.material == settings.material);
        fine += tile.material == painter->fine;
    }
    EXPECT_GT(fine, 0u);
    EXPECT_LT(fine, change->added.size());

    painter->fail = true;
    loader.Reset(settings);
    loader.Start(view);
    EXPECT_THROW(loader.Take(true), std::runtime_error);
}

TEST(PlanetVSG, BackgroundThreadPassesErrorsOn) {
    BackgroundThread thread;
    int done = 0;
    thread.Start([] { throw std::runtime_error("expected"); });
    EXPECT_THROW(thread.Finish(), std::runtime_error);
    thread.Start([&] { done = 1; });
    EXPECT_NO_THROW(thread.Finish());
    EXPECT_EQ(done, 1);
    EXPECT_FALSE(thread.IsBusy());
}
