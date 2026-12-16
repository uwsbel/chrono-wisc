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
// Marking of compacted ground in terrain meshes.
//
// =============================================================================

#ifndef CH_COMPACTION_H
#define CH_COMPACTION_H

#include <vector>

#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// How far (m) a deformation filter has lowered the ground at each vertex of a tile, as seen at a relief spacing
/// (degrees), normally that of the tile's level.
CH_PLANET_API std::vector<double> GetTileDepths(const ChTileMesh& tile, const ChDeformationFilter& filter, double spacing_deg);

/// Give the faces of a mesh lowered past one or more depths (m, ascending) a material of their own: a face takes the
/// index, counted from 1, of the deepest one it lies beyond, or 0. Faces are first split along each depth's contour, so
/// the boundaries follow the outline of a rut rather than the mesh's grid. `depth` holds a value for each vertex, and
/// each face must index vertices, normals and UVs alike. Returns false, leaving the mesh as it is, if no ground lies
/// past any of the depths.
CH_PLANET_API bool MarkCompaction(ChTriangleMeshConnected& mesh, std::vector<double> depth, const std::vector<double>& min_depths);

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
