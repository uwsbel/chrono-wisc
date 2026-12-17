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
// How near tiles of the quadtree split into finer ones.
//
// =============================================================================

#ifndef CH_LOD_CRITERION_H
#define CH_LOD_CRITERION_H

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// What a criterion is told about the tiles of a level and the view.
struct CH_PLANET_API ChLodTile {
    int level;                 ///< zoom: 0 for a root tile
    double width;              ///< ground width at the equator (m)
    double spacing;            ///< distance between the tile's vertices (m)
    double pixels_per_radian;  ///< resolution of the view (ChPlanetQuadtree::SetViewport)
};

/// Base class for the rule by which a ChPlanetQuadtree refines, see ChPlanetQuadtree::SetLodCriterion.
class CH_PLANET_API ChLodCriterion {
  public:
    virtual ~ChLodCriterion() {}

    /// The distance (m) from the viewpoint within which tiles of a level are split. From two of a tile's widths on, tiles
    /// of different levels meet without a seam.
    virtual double GetSplitDistance(const ChLodTile& tile) const = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
