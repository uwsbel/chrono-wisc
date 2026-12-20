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
#include <chrono>
#include <limits>
#include <utility>

#include "chrono/utils/ChOpenMP.h"

#include "chrono_vsg/utils/ChShaderUtilsVSG.h"

#include "chrono_planet/core/ParallelFor.h"
#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"

namespace chrono {
namespace planet {

namespace {

// A load that takes a few tiles at a time splits as many as load in about this long (s), going by the last loads: ground
// that the surface must first work out takes many times longer than ground it has kept. But it splits so many at least,
// which keep the processors busy, and so many at most.
constexpr double kLoadTime = 0.1;
constexpr int kFewestSplits = 4, kMostSplits = 24;
// Tiles that one makes when it splits, most of the time.
constexpr int kTilesPerSplit = 4;

}  // namespace

ChTileLoaderVSG::ChTileLoaderVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChTilePlacement& placement)
    : m_quadtree(std::move(quadtree)), m_placement(placement), m_normals(m_quadtree->GetSurface(), placement) {
    // Half of the processors are left to the simulation and to drawing
    m_thread.Start([] { ChOMP::SetNumThreads(std::max(1, ChOMP::GetNumProcs() / 2)); });
}

void ChTileLoaderVSG::Reset(const Settings& settings) {
    if (settings.to_sun && (!m_settings.to_sun || !settings.to_sun->Equals(*m_settings.to_sun)))
        m_normals.SetSunDirection(*settings.to_sun);
    if (settings.brightness != m_settings.brightness)
        m_normals.SetBrightness(settings.brightness);
    m_settings = settings;
    m_reset = true;
    m_kept.clear();
}

std::future<ChTileLoaderVSG::Change> ChTileLoaderVSG::Start(const View& view, bool all) {
    return m_thread.Start([this, view, all] { return Load(view, all); });
}

int ChTileLoaderVSG::GetMaxSplits(bool all) const {
    if (all)
        return std::numeric_limits<int>::max();
    if (m_tile_time <= 0)
        return kFewestSplits;
    return std::clamp(static_cast<int>(kLoadTime / (kTilesPerSplit * m_tile_time)), kFewestSplits, kMostSplits);
}

ChTileLoaderVSG::Change ChTileLoaderVSG::Load(const View& view, bool all) {
    const auto start = std::chrono::steady_clock::now();
    const long long maps_before = m_normals.GetNumBuilt();
    if (view.height > 0) {
        m_quadtree->SetViewport(view.fov, view.height);
        m_quadtree->SetViewCone(view.axis, view.half_angle);
    }
    m_quadtree->Update(view.camera, GetMaxSplits(all));

    Change change;
    for (int level = 0; level < vsg3d::kMaxMorphRanges; ++level)
        change.morph_ranges.push_back(m_quadtree->GetMorphRange(level));

    const auto version = m_quadtree->GetMeshSetVersion();
    if (m_reset || version != m_mesh_version) {
        m_mesh_version = version;
        change.all = std::exchange(m_reset, false);
        // Maps of tiles that go are kept until those of the tiles that take their place are found
        auto known = std::exchange(m_tiles, {});
        const auto kept = std::exchange(m_kept, {});
        std::vector<const ChTileMesh*> added;
        std::vector<bool> eased;
        m_lowest = std::numeric_limits<double>::max();
        m_highest = std::numeric_limits<double>::lowest();
        for (const ChTileMesh* mesh : m_quadtree->GetMeshes()) {
            m_lowest = std::min(m_lowest, mesh->min_elevation);
            m_highest = std::max(m_highest, mesh->max_elevation);
            const auto it = known.find(mesh->id);
            if (change.all || it == known.end()) {
                added.push_back(mesh);
                change.added.push_back(mesh->id);
                // In place of a coarser tile that was drawn until now, it eases in
                bool refines = false;
                for (const ChTileMesh* above = mesh->parent; above && !change.all && !refines; above = above->parent)
                    refines = known.count(above->id) > 0;
                eased.push_back(refines);
            } else {
                m_tiles.insert(*it);
                known.erase(it);
            }
        }
        if (!change.all)
            for (const auto& tile : known)
                change.dropped.push_back(tile.first);
        // Tiles that the quadtree keeps since they merged keep their maps, for when they are drawn again
        known.insert(kept.begin(), kept.end());
        for (const ChTileMesh* mesh : m_quadtree->GetKeptMeshes()) {
            const auto held = known.find(mesh->id);
            if (held != known.end())
                m_kept.insert(*held);
        }
        if (std::find(eased.begin(), eased.end(), true) != eased.end())
            change.ease_group = ++m_num_ease_groups;

        const auto normals = m_normals.Get(added);
        const int count = static_cast<int>(added.size());
        change.geometry.resize(count);
        ParallelFor(count, [&](int k) { change.geometry[k] = Build(*added[k], *normals[k], eased[k] ? change.ease_group : 0); });
        for (int k = 0; k < count; ++k)
            m_tiles.emplace(added[k]->id, normals[k]);
    }
    change.lowest = m_lowest;
    change.highest = m_highest;

    // What a tile took, as far as its map was new: one that is drawn again with the map it had takes next to nothing
    const long long maps = m_normals.GetNumBuilt() - maps_before;
    if (maps > 0) {
        const double tile_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / maps;
        m_tile_time = m_tile_time > 0 ? 0.5 * (m_tile_time + tile_time) : tile_time;
    }
    return change;
}

ChTileDrawsVSG::Geometry ChTileLoaderVSG::Build(const ChTileMesh& tile, const ChTileNormalsVSG::Map& normals, unsigned int ease_group) const {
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
    return ChTileDrawsVSG::MakeGeometry(tile, m_placement, look, flattening, normals.texels, normals.brightness, ease_group);
}

}  // namespace planet
}  // namespace chrono
