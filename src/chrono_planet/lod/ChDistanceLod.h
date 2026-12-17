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
// Split tiles by distance from the viewpoint.
//
// =============================================================================

#ifndef CH_DISTANCE_LOD_H
#define CH_DISTANCE_LOD_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split by distance: a tile splits when the viewpoint comes within `tile_widths` of its own width of it, and merges
/// back when it retreats to `merge_ratio` times that. Smaller tile_widths keep fewer, coarser tiles; each tile has up
/// to 64 x 64 cells, so at 2 a tile's vertices are about 1/128 radian apart as seen from where it splits. The coarsest
/// tiles have fewer cells and split by their width all the same, so from far away the ground is drawn coarser than
/// it is near; ChScreenSpaceLod does not have that.
class CH_PLANET_API ChDistanceLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument unless tile_widths is positive and merge_ratio at least 1.
    explicit ChDistanceLod(double tile_widths = 2.0, double merge_ratio = 1.1);

    double GetTileWidths() const { return m_tile_widths; }
    double GetMergeRatio() const { return m_merge_ratio; }

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;
    virtual double GetSplitDistance(const ChLodTile& tile) const override;

  private:
    double m_tile_widths, m_merge_ratio;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
