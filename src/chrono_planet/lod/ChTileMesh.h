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
// Terrain tile meshes as the quadtree hands them to a rendering back end.
//
// =============================================================================

#ifndef CH_TILE_MESH_H
#define CH_TILE_MESH_H

#include <cstdint>
#include <memory>
#include <vector>

#include "chrono/core/ChVector2.h"
#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChTileVertex.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One tile's renderable geometry: a vertex grid plus skirts, relative to the tile center.
/// Triangles come from GetIndices(level),
/// counter-clockwise seen from outside (up for the grid, outward for the skirts).
struct CH_PLANET_API ChTileMesh {
    /// What the surface's dynamic filters (ChDynamicFilter) add to the height at a vertex (m).
    struct Change {
        float own;     ///< in the tile's own shape
        float parent;  ///< in its parent's
    };

    /// Triangle indices (grid plus skirts) shared by every tile of a level. Thread-safe.
    static const std::vector<unsigned int>& GetIndices(int level);

    static std::uint64_t NextId();
    std::uint64_t id = NextId();  ///< process-unique, in build order; a rebuilt tile gets a new id
    std::vector<ChTileVertex> vertices;  ///< the grid by rows from the south, each from the west, then the skirts
    std::vector<Change> changes;         ///< one per vertex, or empty if those filters change nothing here
    int level = 0;                            ///< quadtree level (zoom)
    double west = 0, south = 0;           ///< longitude and latitude of the tile's southwest corner (degrees)
    double width = 0, height = 0;         ///< extent in longitude and latitude (degrees)
    ChVector3d center;                    ///< center of the bounding sphere, planet-centered (m)
    double radius = 0;                    ///< radius of the bounding sphere, skirts included (m)
    double min_elevation = 0;             ///< lowest height above the reference sphere (m)
    double max_elevation = 0;             ///< highest height (m)
    const ChTileMesh* parent = nullptr;  ///< the tile this one was split from, null for a root tile; valid as long as this mesh is in the quadtree
    bool from_split = false;  ///< built when its parent split (not a root tile, nor a rebuild after a change)

    /// Distance between neighboring vertices of the grid in latitude (degrees): the spacing its relief is filtered to.
    double GetSpacing() const;
    /// Longitude (x) and latitude (y) of a vertex (degrees). The longitudes of a tile run on past 180.
    ChVector2d GetLonLat(const ChTileVertex& v) const { return ChVector2d(west + v.uv[0] * width, south + v.uv[1] * height); }
    /// The change between the vertices, at a place in the tile from its southwest corner (0, 0) to its northeast one (1, 1).
    Change GetChange(const ChVector2d& place) const;
    /// Planet-centered position of a vertex (m).
    ChVector3d GetPosition(const ChTileVertex& v) const { return center + ChVector3d(v.position[0], v.position[1], v.position[2]); }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
