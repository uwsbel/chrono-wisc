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
// The mesh of one terrain tile.
//
// =============================================================================

#ifndef CH_TILE_MESH_H
#define CH_TILE_MESH_H

#include <cstdint>
#include <vector>

#include "chrono/core/ChVector2.h"
#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChPlanetSurface.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One vertex of a ChTileMesh. Positions are relative to the tile's center (m); slopes are the normal's east and north
/// components over its up component. The parent's shape is the one a tile eases in from.
struct ChTileVertex {
    float position[3];
    float slope[2];
    float uv[2];  ///< over the tile, from its southwest corner
    float parent_position[3];
    float parent_slope[2];
};

/// One tile's geometry: a vertex grid, and skirts that hang from its borders to hide gaps to the next tiles.
struct CH_PLANET_API ChTileMesh {
    /// What the surface's dynamic filters (ChDynamicFilter) add to the height at a vertex (m).
    struct Change {
        float own;     ///< in the tile's own shape
        float parent;  ///< in its parent's
    };

    std::uint64_t id = 0;                ///< unique, in build order; a tile rebuilt or brought back gets a new id
    int level = 0;                       ///< quadtree level (zoom)
    double west = 0, south = 0;          ///< longitude and latitude of the tile's southwest corner (degrees)
    double width = 0, height = 0;        ///< extent in longitude and latitude (degrees)
    const ChTileMesh* parent = nullptr;  ///< the tile this one was split from, null for a root tile
    bool from_split = false;             ///< there since its parent split, not built again for a change

    std::vector<ChTileVertex> vertices;  ///< the grid by rows from the south, each from the west, then the skirts
    std::vector<Change> changes;         ///< one per vertex, or empty if there are none
    ChVector3d center;                   ///< center of the bounding sphere, planet-centered (m)
    double radius = 0;                   ///< radius of the bounding sphere, skirts included (m)
    double min_elevation = 0;            ///< lowest height above the reference sphere (m)
    double max_elevation = 0;            ///< highest height (m)

    /// Triangle indices (grid plus skirts) shared by every tile of a level, counter-clockwise seen from outside.
    static const std::vector<unsigned int>& GetIndices(int level);

    /// Spacing in latitude of the vertices (degrees), which the relief is filtered to.
    double GetSpacing() const { return height / ChPlanetSurface::GetTileDivisions(level); }
    /// Longitude (x) and latitude (y) of a vertex (degrees).
    ChVector2d GetLonLat(const ChTileVertex& v) const { return ChVector2d(west + v.uv[0] * width, south + v.uv[1] * height); }
    /// Planet-centered position of a vertex (m).
    ChVector3d GetPosition(const ChTileVertex& v) const { return center + ChVector3d(v.position[0], v.position[1], v.position[2]); }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
