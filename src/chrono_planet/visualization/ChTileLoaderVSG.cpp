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
#include <exception>
#include <limits>
#include <utility>

#include "chrono/utils/ChOpenMP.h"

#include "chrono_vsg/utils/ChShaderUtilsVSG.h"

#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"

namespace chrono {
namespace planet {

ChTileLoaderVSG::ChTileLoaderVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChTilePlacement& placement)
    : m_quadtree(std::move(quadtree)), m_placement(placement), m_normals(m_quadtree->GetSurface(), placement) {
    // Half of the processors are left to the simulation and to drawing
    m_thread.Start([] { ChOMP::SetNumThreads(std::max(1, ChOMP::GetNumProcs() / 2)); });
}

void ChTileLoaderVSG::Reset(const Settings& settings) {
    if (settings.to_sun && (!m_settings.to_sun || !settings.to_sun->Equals(*m_settings.to_sun)))
        m_normals.SetSunDirection(*settings.to_sun);
    m_settings = settings;
    m_reset = true;
}

std::future<ChTileLoaderVSG::Change> ChTileLoaderVSG::Start(const View& view) {
    return m_thread.Start([this, view] { return Load(view); });
}

ChTileLoaderVSG::Change ChTileLoaderVSG::Load(const View& view) {
    if (view.height > 0) {
        m_quadtree->SetViewport(view.fov, view.height);
        m_quadtree->SetViewCone(view.axis, view.half_angle);
    }
    m_quadtree->Update(view.camera);

    Change change;
    for (int level = 0; level < vsg3d::kMaxMorphRanges; ++level)
        change.morph_ranges.push_back(m_quadtree->GetMorphRange(level));

    const auto version = m_quadtree->GetMeshSetVersion();
    if (m_reset || version != m_mesh_version) {
        m_mesh_version = version;
        change.all = std::exchange(m_reset, false);
        // Maps of tiles that go are kept until those of the tiles that take their place are found
        auto known = std::exchange(m_tiles, {});
        std::vector<const ChTileMesh*> added;
        m_lowest = std::numeric_limits<double>::max();
        m_highest = std::numeric_limits<double>::lowest();
        for (const ChTileMesh* mesh : m_quadtree->GetMeshes()) {
            m_lowest = std::min(m_lowest, mesh->min_elevation);
            m_highest = std::max(m_highest, mesh->max_elevation);
            const auto it = known.find(mesh->id);
            if (change.all || it == known.end()) {
                added.push_back(mesh);
                change.added.push_back(mesh->id);
            } else {
                m_tiles.insert(*it);
                known.erase(it);
            }
        }
        if (!change.all)
            for (const auto& tile : known)
                change.dropped.push_back(tile.first);

        const auto normals = m_normals.Get(added);
        const int count = static_cast<int>(added.size());
        change.geometry.resize(count);
        std::exception_ptr error;  // of a painter, say: none may leave the parallel loop
#pragma omp parallel for schedule(dynamic)
        for (int k = 0; k < count; ++k) {
            try {
                change.geometry[k] = Build(*added[k], *normals[k]);
            } catch (...) {
#pragma omp critical(ChTileLoaderVSG_error)
                error = std::current_exception();
            }
        }
        if (error)
            std::rethrow_exception(error);
        for (int k = 0; k < count; ++k)
            m_tiles.emplace(added[k]->id, normals[k]);
    }
    change.lowest = m_lowest;
    change.highest = m_highest;
    return change;
}

ChTileDrawsVSG::Geometry ChTileLoaderVSG::Build(const ChTileMesh& tile, const ChTileNormalsVSG::Map& normals) const {
    ChTileLook look{m_settings.material, {}, {}};
    for (const auto& painter : m_settings.painters)
        painter->Paint(tile, look);

    // Most tiles are too coarse to show a change, or lie clear of them all
    std::vector<ChTileDrawsVSG::Flattening> flattening;
    if (!tile.changes.empty()) {
        flattening.resize(tile.vertices.size());
        for (const auto& filter : m_quadtree->GetSurface()->GetFilters()) {
            const auto dynamic = std::dynamic_pointer_cast<ChDynamicFilter>(filter);
            for (size_t k = 0; dynamic && k < flattening.size(); ++k) {
                const ChVector2d at = tile.GetLonLat(tile.vertices[k]);
                flattening[k].x() = std::max(flattening[k].x(), dynamic->GetFlattening(at.x(), at.y(), tile.GetSpacing()));
                flattening[k].y() = std::max(flattening[k].y(), dynamic->GetFlattening(at.x(), at.y(), 2 * tile.GetSpacing()));
            }
        }
    }
    return ChTileDrawsVSG::MakeGeometry(tile, m_placement, look, flattening, normals.texels);
}

}  // namespace planet
}  // namespace chrono
