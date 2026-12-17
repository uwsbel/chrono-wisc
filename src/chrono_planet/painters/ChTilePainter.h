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

#ifndef CH_TILE_PAINTER_H
#define CH_TILE_PAINTER_H

#include <memory>
#include <vector>

#include "chrono/assets/ChColor.h"
#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/core/ChVector2.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// What a tile of ground is drawn with.
struct CH_PLANET_API ChTileLook {
    std::shared_ptr<ChVisualMaterial> material;
    std::vector<ChVector2d> uvs;  ///< where each of the tile's vertices is in the material's textures. Empty: they are not drawn
    std::vector<ChColor> colors;  ///< of each of the tile's vertices, multiplied with the material's. Empty: the material's alone
};

/// Base class for what decides how the ground looks. Painters are to a renderer what filters (ChSurfaceFilter) are to a
/// surface: each tile starts with the terrain's material and goes through them in order, and each changes what it likes of
/// what the ones before it made of the tile. The module has an image draped over the ground (ChImagePainter) and the depth
/// of ruts in color (ChDeformationPainter). Derive from this class for one of your own, such as slopes or a map of
/// hazards, and add it to a renderer (ChPlanetVisualizationVSG::AddPainter, ChPlanetVisualMesh::AddPainter):
/// \code
/// class SlopePainter : public ChTilePainter {
///     void Paint(const ChTileMesh& tile, ChTileLook& look) const override {
///         look.colors.clear();
///         for (const ChTileVertex& vertex : tile.vertices)
///             look.colors.push_back(std::hypot(vertex.slope[0], vertex.slope[1]) > 0.3 ? ChColor(1, 0, 0) : ChColor(1, 1, 1));
///     }
/// };
/// \endcode
///
/// A tile is painted once, when it is built; one whose surface changes at run time is built, and painted, again.
class CH_PLANET_API ChTilePainter {
  public:
    virtual ~ChTilePainter() {}

    /// Change the look of a tile. Called from several threads at once. Tiles that look alike should share one material
    /// object, since a renderer makes state for each (see ChMaterialVariants).
    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
