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
// Samples a surface into the mesh of a tile.
//
// =============================================================================

#ifndef CH_TILE_MESH_BUILDER_H
#define CH_TILE_MESH_BUILDER_H

#include <vector>

#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

// The heights of a tile's samples and of its parent's there, before dynamic filters. Kept for a tile that is built again
// because one of those changed.
struct TileHeights {
    std::vector<double> own, parent;
};

// Fill in the mesh of a tile whose place, level and parent are set. Heights that are missing are filled in. Of the parent,
// only the place is read, so it may be built at the same time.
void BuildTileMesh(const ChPlanetSurface& surface, ChTileMesh& tile, TileHeights& heights);

}  // namespace planet
}  // namespace chrono

#endif
