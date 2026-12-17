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
// Authors: bgwitt
// =============================================================================

#include "chrono_planet/ChPlanetVisualMesh.h"
#include "chrono_planet/ChCompaction.h"
#include "chrono_planet/ChSiteHoles.h"

#include <algorithm>
#include <unordered_map>

#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

namespace {

double Ease(double s) {
    return util::smoothstep01(std::clamp(s, 0.0, 1.0));
}

}  // namespace

ChPlanetVisualMesh::ChPlanetVisualMesh(ChSystem* sys, std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site)
    : m_quadtree(std::move(quadtree)), m_site(site), m_placement(site), m_max_distance(5000.0), m_mesh_version(~0ull), m_num_tiles(0), m_num_triangles(0), m_num_rebuilds(0) {
    m_material = chrono_types::make_shared<ChVisualMaterial>();
    m_material->SetDiffuseColor(ChColor(0.42f, 0.41f, 0.39f));
    m_material->SetRoughness(0.95f);
    m_material->SetMetallic(0.0f);

    m_body = chrono_types::make_shared<ChBody>();
    m_body->SetFixed(true);
    m_body->EnableCollision(false);
    m_body->AddVisualModel(chrono_types::make_shared<ChVisualModel>());
    sys->AddBody(m_body);
}

ChPlanetVisualMesh::~ChPlanetVisualMesh() {}

void ChPlanetVisualMesh::SetMaterial(std::shared_ptr<ChVisualMaterial> material) {
    for (auto& tile : m_tiles)
        for (auto& used : tile.second->GetMaterials())
            if (used == m_material)
                used = material;
    m_material = std::move(material);
}

void ChPlanetVisualMesh::SetCompaction(std::shared_ptr<ChDeformationFilter> filter, std::shared_ptr<ChVisualMaterial> material, double min_depth) {
    std::vector<CompactionLevel> levels;
    if (material)
        levels.push_back({min_depth, std::move(material)});
    SetCompaction(std::move(filter), std::move(levels));
}

void ChPlanetVisualMesh::SetCompaction(std::shared_ptr<ChDeformationFilter> filter, std::vector<CompactionLevel> levels) {
    m_compaction = std::move(filter);
    std::sort(levels.begin(), levels.end(), [](const CompactionLevel& a, const CompactionLevel& b) { return a.min_depth < b.min_depth; });
    m_compaction_levels = std::move(levels);
}

void ChPlanetVisualMesh::AddHole(const ChSiteRegion& hole) {
    m_holes.push_back(hole);
    m_tiles.clear();
    m_mesh_version = ~0ull;
}

bool ChPlanetVisualMesh::Update(const ChVector3d& viewpoint, double time) {
    // The viewpoint on the planet, for the LOD
    const ChVector3d viewpoint_planet = m_placement.ToPlanet(viewpoint);
    m_quadtree->Update(viewpoint_planet);

    // Tiles easing in change shape every update until they are done.
    const auto version = m_quadtree->GetMeshSetVersion();
    if (version == m_mesh_version && m_morphs.empty())
        return false;
    m_mesh_version = version;
    Rebuild(viewpoint_planet, time);
    return true;
}

void ChPlanetVisualMesh::Rebuild(const ChVector3d& viewpoint_planet, double time) {
    // A tile keeps its mesh id until rebuilt, so only tiles new since the last rebuild, and those easing in,
    // get a new shape; the rest keep theirs, and tiles no longer in the quadtree are dropped. A tile eases in
    // if a split built it after every tile drawn so far: not a parent coming back after a merge, which was
    // drawn before, nor any tile of the first update.
    std::unordered_map<std::uint64_t, std::shared_ptr<ChVisualShapeTriangleMesh>> tiles;
    auto model = m_body->GetVisualModel();
    model->Clear();
    m_num_triangles = 0;
    std::uint64_t last_id = m_last_id;
    for (const ChTileMesh* tile : m_quadtree->GetMeshes()) {
        if ((tile->center - viewpoint_planet).Length() - tile->radius > m_max_distance)
            continue;
        last_id = std::max(last_id, tile->id);

        auto morphing = m_morphs.find(tile->id);
        if (morphing == m_morphs.end() && m_morph_time > 0 && m_num_rebuilds > 0 && tile->from_split && tile->id > m_last_id)
            morphing = m_morphs.emplace(tile->id, time).first;
        double morph = 1;
        if (morphing != m_morphs.end()) {
            morph = Ease((time - morphing->second) / m_morph_time);
            if (morph >= 1)
                m_morphs.erase(morphing);  // this last shape is final
        }

        auto cached = m_tiles.find(tile->id);
        std::shared_ptr<ChVisualShapeTriangleMesh> shape;
        if (cached != m_tiles.end() && morphing == m_morphs.end()) {
            shape = cached->second;
        } else {
            shape = BuildShape(*tile, morph);
        }
        // A tile wholly in a hole keeps its (empty) shape cached but is not drawn
        if (shape->GetMesh()->GetNumTriangles() > 0)
            model->AddShape(shape);
        m_num_triangles += shape->GetMesh()->GetNumTriangles();
        tiles.emplace(tile->id, std::move(shape));
    }
    m_tiles = std::move(tiles);
    m_num_tiles = m_tiles.size();
    m_last_id = last_id;
    for (auto it = m_morphs.begin(); it != m_morphs.end();)
        it = m_tiles.count(it->first) ? std::next(it) : m_morphs.erase(it);
    ++m_num_rebuilds;
}

std::shared_ptr<ChVisualShapeTriangleMesh> ChPlanetVisualMesh::BuildShape(const ChTileMesh& tile, double morph) const {
    ChTileLook look{m_material, {}, {}};
    for (const auto& painter : m_painters)
        painter->Paint(tile, look);

    const auto mesh = m_placement.BuildMesh(tile, morph);
    if (!look.uvs.empty())
        mesh->GetCoordsUV() = std::move(look.uvs);
    mesh->GetCoordsColors() = std::move(look.colors);
    auto shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    shape->SetMesh(mesh);
    shape->SetMutable(false);  // never edited: a changed tile comes back as a new tile
    shape->AddMaterial(look.material);

    // A tile with no compacted ground keeps a single material, like any other.
    if (m_compaction && mesh->GetNumTriangles() > 0) {
        std::vector<double> min_depths;
        for (const auto& level : m_compaction_levels)
            min_depths.push_back(level.min_depth);
        if (MarkCompaction(*mesh, GetTileDepths(tile, *m_compaction), min_depths))
            for (const auto& level : m_compaction_levels)
                shape->AddMaterial(level.material);
    }
    CutSiteHoles(*mesh, m_holes);
    return shape;
}

}  // namespace planet
}  // namespace chrono
