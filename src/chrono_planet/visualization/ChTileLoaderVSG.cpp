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

#include "chrono_planet/visualization/ChTileLoaderVSG.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <unordered_set>
#include <utility>

#include "chrono/utils/ChOpenMP.h"

#include "chrono_vsg/utils/ChShaderUtilsVSG.h"

#include "chrono_planet/ChCompaction.h"
#include "chrono_planet/ChSiteHoles.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

ChTileLoaderVSG::ChTileLoaderVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChTilePlacement& placement)
    : m_quadtree(std::move(quadtree)), m_placement(placement), m_normals(m_quadtree->GetSurface(), placement) {
    // Half of the processors are left to the simulation and to drawing
    m_thread.Start([] { ChOMP::SetNumThreads(std::max(1, ChOMP::GetNumProcs() / 2)); });
    m_thread.Finish();
}

void ChTileLoaderVSG::Reset(const Settings& settings) {
    if (settings.to_sun && (!m_settings.to_sun || !settings.to_sun->Equals(*m_settings.to_sun)))
        m_normals.SetSunDirection(*settings.to_sun);
    m_settings = settings;
    m_reset = true;
}

void ChTileLoaderVSG::Start(const View& view) {
    m_thread.Start([this, view] { m_change = Load(view); });
    m_started = true;
}

std::optional<ChTileLoaderVSG::Change> ChTileLoaderVSG::Take(bool wait) {
    if (!m_started || (!wait && m_thread.IsBusy()))
        return std::nullopt;
    m_started = false;
    m_thread.Finish();
    return std::move(m_change);
}

ChTileLoaderVSG::Change ChTileLoaderVSG::Load(const View& view) {
    if (view.window) {
        m_quadtree->SetViewport(view.window->fov, view.window->height);
        m_quadtree->SetViewCone(view.window->axis, view.window->half_angle);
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

        // A rebuilt tile comes back with a new id, so tiles are matched by mesh id alone
        std::vector<const ChTileMesh*> added;
        m_lowest = m_highest = m_quadtree->GetCameraElevation();
        for (const ChTileMesh* mesh : m_quadtree->GetMeshes()) {
            m_lowest = std::min(m_lowest, mesh->min_elevation);
            m_highest = std::max(m_highest, mesh->max_elevation);
            const auto it = known.find(mesh->id);
            if (change.all || it == known.end()) {
                added.push_back(mesh);
            } else {
                m_tiles.insert(*it);
                known.erase(it);
            }
        }
        if (!change.all)
            for (const auto& tile : known)
                change.dropped.push_back(tile.first);

        const auto normals = m_normals.Get(added);
        change.added.resize(added.size());
        const int count = static_cast<int>(added.size());
        std::exception_ptr error;  // of a painter, say: none may leave the parallel loop
#pragma omp parallel for schedule(dynamic)
        for (int k = 0; k < count; ++k) {
            try {
                change.added[k] = Build(*added[k], *normals[k]);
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

ChTileLoaderVSG::Tile ChTileLoaderVSG::Build(const ChTileMesh& tile, const ChTileNormalsVSG::Map& normals) const {
    ChTileLook look{m_settings.material, {}, {}};
    for (const auto& painter : m_settings.painters)
        painter->Paint(tile, look);

    Tile result{tile.id, look.material, std::nullopt};
    const auto mesh = m_placement.BuildMesh(tile), parent_shape = m_placement.BuildMesh(tile, 0.0);
    mesh->GetCoordsUV() = std::move(look.uvs);
    mesh->GetIndicesUV() = mesh->GetCoordsUV().empty() ? std::vector<ChVector3i>() : mesh->GetIndicesVertices();
    mesh->GetCoordsColors() = std::move(look.colors);
    CutSiteHoles(*mesh, m_settings.holes, parent_shape.get());
    if (mesh->GetNumTriangles() > 0)
        result.geometry = ChTileDrawsVSG::MakeGeometry(*mesh, *parent_shape, GroundAt(tile, *mesh), normals.texels, tile.level);
    return result;
}

std::vector<ChTileDrawsVSG::Ground> ChTileLoaderVSG::GroundAt(const ChTileMesh& tile, const ChTriangleMeshConnected& mesh) const {
    // Most tiles are too coarse to show a change, or lie clear of them all
    std::vector<const ChDynamicFilter*> filters;
    if (!tile.changes.empty())
        filters = ChDynamicFilter::FindAll(*m_quadtree->GetSurface()->GetFilterChain());
    auto flattening = [&filters](const util::LonLat& at, double spacing) {
        double most = 0;
        for (const ChDynamicFilter* filter : filters)
            most = std::max(most, filter->GetFlattening(at.lon, at.lat, spacing));
        return most;
    };
    // Any change of a couple of millimeters has its own shape
    auto disturbed = [](double change) { return std::min(1.0, std::abs(change) / 0.002); };

    std::vector<ChTileDrawsVSG::Ground> ground;
    ground.reserve(mesh.GetCoordsVertices().size());
    for (const ChVector3d& vertex : mesh.GetCoordsVertices()) {
        const ChVector3d p = m_placement.ToPlanet(vertex);
        const util::LonLat at = util::lonLatOf(p.x(), p.y(), p.z());
        ChTileDrawsVSG::Ground g;
        // A vertex on the 180 degree meridian, on the tile's own side of it
        g.place = ChVector2d(0.5 + util::wrapLongitude(at.lon - tile.west - 0.5 * tile.width) / tile.width, (at.lat - tile.south) / tile.height);
        if (!tile.changes.empty()) {
            const ChTileMesh::Change change = tile.GetChange(g.place);
            g.disturbed = ChVector2d(disturbed(change.own), disturbed(change.parent));
            g.flattening = ChVector2d(flattening(at, tile.GetSpacing()), flattening(at, 2 * tile.GetSpacing()));
        }
        ground.push_back(g);
    }
    return ground;
}

}  // namespace planet
}  // namespace chrono
