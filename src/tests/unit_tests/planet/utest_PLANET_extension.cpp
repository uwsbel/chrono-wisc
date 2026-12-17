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
// Extending the module without changing it: elevation data, filters, painters and rocks of kinds it has never heard of.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"

#include "chrono_planet/ChPlanetVisualMesh.h"
#include "chrono_planet/ChRockBodies.h"
#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChImagePainter.h"
#include "chrono_planet/painters/ChTilePainter.h"

#include "PlanetTestUtils.h"

using namespace chrono;
using namespace chrono::planet;

namespace {

// Ground in steps.
class Terraces : public ChSurfaceFilter {
  public:
    virtual void ApplyGrid(const ChGeoGrid&, std::vector<double>& heights) const override {
        for (double& h : heights)
            h = 5 * std::floor(h / 5);
    }
};

// Ground that a blast lowers by a meter over a square degree.
class Blast : public ChDynamicFilter {
  public:
    static bool Hits(double lon, double lat) { return lon >= 0 && lon <= 1 && lat >= 0 && lat <= 1; }
    void Fire() { m_version = NextVersion(); }
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override {
        grid.ForEach([&](size_t k, double lon, double lat) { heights[k] -= m_version && Hits(lon, lat); });
    }
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override {
        if (m_version > since)
            region.Include(ChGeoRegion{0, 0, 1, 1});
        return m_version;
    }

  private:
    std::uint64_t m_version = 0;
};

// Every tile in the color of its level.
class LevelPainter : public ChTilePainter {
  public:
    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override { look.colors.assign(tile.vertices.size(), ChColor(0.1f * tile.level, 0, 0)); }
};

// One rock, at the origin of longitude and latitude.
class OneRock : public ChRockField {
  public:
    virtual std::vector<ChRockInstance> Query(double, double, double, double, double) const override {
        ChRockInstance rock;
        rock.radius = 1.0f;
        return {rock};
    }
    virtual double GetMaxRadius() const override { return 1.0; }
};

// Rocks that a wheel can push.
class LooseRocks : public ChRockBodies {
  public:
    using ChRockBodies::ChRockBodies;

  protected:
    virtual std::shared_ptr<ChBody> CreateBody(const ChRockInstance& rock, const ChRockShape& shape, const ChFrame<>& frame) const override {
        auto body = ChRockBodies::CreateBody(rock, shape, frame);
        body->SetFixed(false);
        return body;
    }
};

}  // namespace

// A planet of one's own is a body, elevation data of any kind and filters.
TEST(PlanetExtension, PlanetOfOnesOwn) {
    ChPlanetSurface surface(ChPlanetBody("Pebble", 5000.0, 0.01), chrono_types::make_shared<FunctionSampler>([](double lon, double) { return lon; }));
    surface.AddFilter(chrono_types::make_shared<Terraces>());
    EXPECT_DOUBLE_EQ(surface.GetDataElevation(13, 20), 13);
    EXPECT_DOUBLE_EQ(surface.GetElevation(13, 20), 10);
    EXPECT_TRUE(surface.FindFilter<Terraces>());
    EXPECT_FALSE(surface.FindFilter<ChDynamicFilter>());
}

// A renderer learns from a tile what a dynamic filter changed there, and the other tiles stay.
TEST(PlanetExtension, DynamicFilterOfOnesOwn) {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    auto blast = chrono_types::make_shared<Blast>();
    surface->AddFilter(blast);
    ChPlanetQuadtree quadtree(surface);
    quadtree.SetMaxZoom(6);
    const ChVector3d camera = Ball().ToCartesian(0.5, 0.5, 5000);
    quadtree.Update(camera);
    for (const ChTileMesh* tile : quadtree.GetMeshes())
        EXPECT_TRUE(tile->changes.empty());

    blast->Fire();
    quadtree.Update(camera);
    size_t lowered = 0, untouched = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        untouched += tile->changes.empty();
        for (size_t k = 0; k < tile->changes.size(); ++k) {
            const ChVector2d at = tile->GetLonLat(tile->vertices[k]);
            if (std::min({std::abs(at.x()), std::abs(at.x() - 1), std::abs(at.y()), std::abs(at.y() - 1)}) < 1e-4)
                continue;  // on the edge, either will do
            ASSERT_NEAR(tile->changes[k].own, Blast::Hits(at.x(), at.y()) ? -1 : 0, 1e-6);
            lowered += tile->changes[k].own < 0;
        }
    }
    EXPECT_GT(lowered, 1000u);
    EXPECT_GT(untouched, 0u);
}

// Painters decide how the ground looks, one after the other.
TEST(PlanetExtension, PainterOfOnesOwn) {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    ChSystemNSC sys;
    ChPlanetVisualMesh terrain(&sys, chrono_types::make_shared<ChPlanetQuadtree>(surface), surface->MakeSiteFrame(0.5, 0.5));
    terrain.SetMaxDistance(1e6);
    const std::string whole = ::testing::TempDir() + "whole.jpg", part = ::testing::TempDir() + "part.jpg";
    std::ofstream(whole).close();
    std::ofstream(part).close();
    terrain.AddPainter(chrono_types::make_shared<ChImagePainter>(whole, ChGeoRegion{-180, -90, 180, 90}));
    terrain.AddPainter(chrono_types::make_shared<ChImagePainter>(part, ChGeoRegion{0.4, 0.4, 0.6, 0.6}));
    EXPECT_THROW(ChImagePainter("no such image.jpg", ChGeoRegion{0, 0, 1, 1}), std::runtime_error);
    terrain.AddPainter(chrono_types::make_shared<LevelPainter>());
    terrain.Update(ChVector3d(0, 0, 2000), 0);

    std::set<std::shared_ptr<ChVisualMaterial>> materials;
    std::set<std::string> images;
    for (const auto& instance : terrain.GetBody()->GetVisualModel()->GetShapeInstances()) {
        const auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(instance.shape);
        ASSERT_TRUE(shape);
        EXPECT_EQ(shape->GetMesh()->GetCoordsColors().size(), shape->GetMesh()->GetNumVertices());
        for (const ChVector2d& uv : shape->GetMesh()->GetCoordsUV())
            ASSERT_TRUE(uv.x() >= 0 && uv.x() <= 1 && uv.y() >= 0 && uv.y() <= 1);
        materials.insert(shape->GetMaterial(0));
        images.insert(shape->GetMaterial(0)->GetKdTexture());
    }
    EXPECT_EQ(images, (std::set<std::string>{whole, part}));
    EXPECT_EQ(materials.size(), 2u);  // shared by the tiles alike, not one to a tile
}

// Ground pressed down is drawn with a material of its depth.
TEST(PlanetExtension, CompactedGroundHasItsOwnMaterials) {
    const auto ground = chrono_types::make_shared<ChPlanetSurface>(Ball());
    const ChSiteFrame site = ground->MakeSiteFrame(0.5, 0.5);
    const auto ruts = chrono_types::make_shared<ChDeformationFilter>(site, 0.1);
    std::vector<ChDeformationFilter::Node> nodes;
    for (int i = -20; i <= 20; ++i)
        for (int j = -5; j <= 5; ++j)
            nodes.push_back({ChVector2i(i, j), i < 0 ? -0.02 : -0.08});
    ruts->SetNodes(nodes);
    ChSystemNSC sys;
    ChPlanetVisualMesh terrain(&sys, chrono_types::make_shared<ChPlanetQuadtree>(ground->CreateView(ruts)), site);
    terrain.SetCompaction(ruts, {{0.01, chrono_types::make_shared<ChVisualMaterial>()}, {0.05, chrono_types::make_shared<ChVisualMaterial>()}});
    terrain.Update(ChVector3d(0, 0, 2), 0);
    double area[3] = {0, 0, 0};  // loose, shallow and deep, seen from above, in the tiles that have any
    for (const auto& instance : terrain.GetBody()->GetVisualModel()->GetShapeInstances()) {
        const auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(instance.shape)->GetMesh();
        for (size_t f = 0; f < mesh->GetIndicesMaterials().size(); ++f) {
            const ChVector3i& face = mesh->GetIndicesVertices()[f];
            const auto& v = mesh->GetCoordsVertices();
            area[mesh->GetIndicesMaterials()[f]] += 0.5 * Vcross(v[face[1]] - v[face[0]], v[face[2]] - v[face[0]]).z();
        }
    }
    EXPECT_GT(area[0], 1.0);
    EXPECT_NEAR(area[1], 2.0, 0.5);
    EXPECT_NEAR(area[2], 2.0, 0.5);
}

// The rocks of any field become bodies, of a kind of one's own.
TEST(PlanetExtension, RocksOfOnesOwn) {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(Ball());
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    LooseRocks rocks(&sys, surface, surface->MakeSiteFrame(0, 0), ChContactMaterial::DefaultMaterial(ChContactMethod::NSC), 0.6, chrono_types::make_shared<OneRock>());
    EXPECT_EQ(rocks.Update(VNULL, 100), 1);
    EXPECT_EQ(rocks.Update(VNULL, 100), 0);
    ASSERT_EQ(sys.GetBodies().size(), 1u);
    EXPECT_FALSE(sys.GetBodies()[0]->IsFixed());
}
