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
//
// Gets the terrain tiles for a view ready to draw, on a thread of its own.
//
// =============================================================================

#ifndef CH_TILE_LOADER_VSG_H
#define CH_TILE_LOADER_VSG_H

#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChTilePainter.h"
#include "chrono_planet/visualization/BackgroundThread.h"
#include "chrono_planet/visualization/ChTileDrawsVSG.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Steps a quadtree for one view after the other and builds what its new tiles are drawn with, on a thread of its own, so
/// that the frames drawn meanwhile do not wait for it. It has the quadtree to itself while it loads.
/// Start, then Take what it took to get from the tiles of the view before to those of this one.
class CH_PLANET_API ChTileLoaderVSG {
  public:
    /// What is built into the tiles.
    struct Settings {
        std::vector<ChSiteRegion> holes;   ///< rectangles of site x/y left out
        std::optional<ChVector3d> to_sun;  ///< planet-centered, for the shadows terrain casts; none without
        std::shared_ptr<ChVisualMaterial> material = chrono_types::make_shared<ChVisualMaterial>();  ///< of the ground
        std::vector<std::shared_ptr<const ChTilePainter>> painters;                                  ///< what changes its look, in order
    };

    /// Where the tiles are seen from, planet-centered (m).
    struct View {
        /// The window's part, for rules that count its pixels (see ChPlanetQuadtree::SetViewport and SetViewCone).
        struct Window {
            double fov;
            int height;
            ChVector3d axis;
            double half_angle;
        };
        ChVector3d camera;
        std::optional<Window> window;  ///< if none, the quadtree keeps what it has
    };

    /// A tile to draw. Nothing may be left of it, in a hole.
    struct Tile {
        std::uint64_t id;
        std::shared_ptr<ChVisualMaterial> material;
        std::optional<ChTileDrawsVSG::Geometry> geometry;
    };

    /// What changes from one view to the next.
    struct Change {
        bool all = false;                    ///< every tile drawn so far goes
        std::vector<std::uint64_t> dropped;  ///< else these do
        std::vector<Tile> added;
        std::vector<ChMorphRange> morph_ranges;  ///< of each level (see ChPlanetQuadtree::GetMorphRange)
        double lowest = 0, highest = 0;          ///< elevations among all the tiles
    };

    /// Load tiles of a quadtree, placed as ChTilePlacement::Shape::SPHERE.
    ChTileLoaderVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChTilePlacement& placement);

    /// Build every tile anew, from the next start on. Not while it loads.
    void Reset(const Settings& settings);

    /// Load the tiles for a view. What was loaded before must have been taken.
    void Start(const View& view);

    /// True if it has nothing to do and nothing to take.
    bool IsIdle() const { return !m_started; }

    /// What was loaded since the last start, once that is done, or after waiting for it. Throws what went wrong.
    std::optional<Change> Take(bool wait);

  private:
    Change Load(const View& view);
    Tile Build(const ChTileMesh& tile, const ChTileNormalsVSG::Map& normals) const;

    /// The ground at each vertex of a tile's mesh: its place in the tile, and what the surface's dynamic filters do to it.
    std::vector<ChTileDrawsVSG::Ground> GroundAt(const ChTileMesh& tile, const ChTriangleMeshConnected& mesh) const;

    std::shared_ptr<ChPlanetQuadtree> m_quadtree;
    ChTilePlacement m_placement;
    Settings m_settings;
    ChTileNormalsVSG m_normals;
    bool m_reset = true;                 ///< the tiles loaded so far are no longer good
    unsigned long long m_mesh_version = 0;  ///< of the quadtree, at the last load
    double m_lowest = 0, m_highest = 0;
    /// Tiles loaded so far, by mesh id, with the normal maps that they keep for the next tiles in their place.
    std::unordered_map<std::uint64_t, std::shared_ptr<const ChTileNormalsVSG::Map>> m_tiles;

    bool m_started = false;  ///< and not taken
    Change m_change;         ///< the thread's while it is busy
    BackgroundThread m_thread;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
