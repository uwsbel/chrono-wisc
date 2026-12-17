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

#include <algorithm>

#include "chrono_planet/ChPlanetVisualMesh.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

ChPlanetVisualMesh::ChPlanetVisualMesh(ChSystem* sys, std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site, ChTilePlacement::Shape shape)
    : m_quadtree(std::move(quadtree)), m_placement(site, shape), m_body(chrono_types::make_shared<ChBody>()), m_material(chrono_types::make_shared<ChVisualMaterial>()) {
    m_material->SetDiffuseColor(ChColor(0.42f, 0.41f, 0.39f));
    m_material->SetRoughness(0.95f);
    m_material->SetMetallic(0.0f);

    m_body->SetFixed(true);
    m_body->EnableCollision(false);
    m_body->AddVisualModel(chrono_types::make_shared<ChVisualModel>());
    sys->AddBody(m_body);
}

bool ChPlanetVisualMesh::Update(const ChVector3d& viewpoint, double time) {
    const ChFrame<> frame = m_placement.GetFrame(viewpoint);
    m_body->SetPos(frame.GetPos());
    m_body->SetRot(frame.GetRot());
    const ChVector3d camera = m_placement.ToPlanet(frame.TransformPointParentToLocal(viewpoint));
    m_quadtree->Update(camera);
    if (m_quadtree->GetMeshSetVersion() == m_mesh_version && m_morphs.empty())
        return false;
    m_mesh_version = m_quadtree->GetMeshSetVersion();

    // Tiles new since the last time and those easing in get a new shape, the others keep theirs. A tile eases in if a split
    // built it after every tile drawn so far: not a parent that comes back, nor any tile of the first update
    auto model = m_body->GetVisualModel();
    model->Clear();
    m_num_triangles = 0;
    auto known = std::exchange(m_tiles, {});
    const auto morphs = std::exchange(m_morphs, {});
    const std::uint64_t last_id = m_last_id;
    for (const ChTileMesh* tile : m_quadtree->GetMeshes()) {
        if ((tile->center - camera).Length() - tile->radius > m_max_distance)
            continue;
        m_last_id = std::max(m_last_id, tile->id);

        double start = time - m_morph_time;
        const auto morphing = morphs.find(tile->id);
        if (morphing != morphs.end())
            start = morphing->second;
        else if (m_num_rebuilds > 0 && tile->from_split && tile->id > last_id)
            start = time;
        const bool done = time - start >= m_morph_time;
        if (!done)
            m_morphs[tile->id] = start;

        auto& shape = m_tiles[tile->id];
        const auto it = known.find(tile->id);
        if (it != known.end() && morphing == morphs.end())
            shape = it->second;
        else
            shape = BuildShape(*tile, done ? 1.0 : util::smoothstep01((time - start) / m_morph_time));
        model->AddShape(shape);
        m_num_triangles += shape->GetMesh()->GetNumTriangles();
    }
    ++m_num_rebuilds;
    return true;
}

std::shared_ptr<ChVisualShapeTriangleMesh> ChPlanetVisualMesh::BuildShape(const ChTileMesh& tile, double morph) const {
    ChTileLook look{m_material, {}, {}};
    for (const auto& painter : m_painters)
        painter->Paint(tile, look);

    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (const ChTileVertex& vertex : tile.vertices) {
        const auto [position, normal] = m_placement.Place(tile, vertex, morph);
        mesh->GetCoordsVertices().push_back(position);
        mesh->GetCoordsNormals().push_back(normal);
        if (look.uvs.empty())
            mesh->GetCoordsUV().push_back(ChVector2d(vertex.uv[0], vertex.uv[1]));
    }
    if (!look.uvs.empty())
        mesh->GetCoordsUV() = std::move(look.uvs);
    mesh->GetCoordsColors() = std::move(look.colors);
    const auto& indices = ChTileMesh::GetIndices(tile.level);
    auto& faces = mesh->GetIndicesVertices();
    for (size_t i = 0; i < indices.size(); i += 3)
        faces.push_back(ChVector3i(static_cast<int>(indices[i]), static_cast<int>(indices[i + 1]), static_cast<int>(indices[i + 2])));
    mesh->GetIndicesNormals() = faces;
    mesh->GetIndicesUV() = faces;

    auto shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    shape->SetMesh(mesh);
    shape->SetMutable(false);
    shape->AddMaterial(look.material);
    if (!m_compaction)
        return shape;

    std::vector<double> depths;
    for (const ChTileVertex& vertex : tile.vertices) {
        const ChVector2d at = tile.GetLonLat(vertex);
        depths.push_back(-m_compaction->GetDelta(at.x(), at.y(), tile.GetSpacing()));
    }
    std::vector<int> materials;
    for (const ChVector3i& face : faces) {
        const double depth = (depths[face[0]] + depths[face[1]] + depths[face[2]]) / 3;
        const auto deeper = std::find_if(m_compaction_levels.begin(), m_compaction_levels.end(), [depth](const CompactionLevel& level) { return level.min_depth > depth; });
        materials.push_back(static_cast<int>(deeper - m_compaction_levels.begin()));
    }
    if (*std::max_element(materials.begin(), materials.end()) > 0) {
        mesh->GetIndicesMaterials() = std::move(materials);
        for (const auto& level : m_compaction_levels)
            shape->AddMaterial(level.material);
    }
    return shape;
}

}  // namespace planet
}  // namespace chrono
