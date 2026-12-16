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
// One vertex of a terrain tile mesh.
//
// =============================================================================

#ifndef CH_TILE_VERTEX_H
#define CH_TILE_VERTEX_H

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One vertex of a ChTileMesh. Positions are relative to the tile's center (m); slopes are the normal's east and
/// north components over its up component. The parent's shape at the vertex is what a tile eases in from.
struct ChTileVertex {
    float position[3];
    float slope[2];
    float uv[2];  ///< over the tile, from its southwest corner
    float parent_position[3];
    float parent_slope[2];
};
static_assert(sizeof(ChTileVertex) == 12 * sizeof(float), "tile vertices are packed, so a vertex buffer can be uploaded as it is");

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
