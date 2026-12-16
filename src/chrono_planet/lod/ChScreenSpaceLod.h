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
// Split tiles by the size of their cells on screen.
//
// =============================================================================

#ifndef CH_SCREEN_SPACE_LOD_H
#define CH_SCREEN_SPACE_LOD_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split by size on screen: a tile splits when the distance between its vertices, seen from the viewpoint, would
/// cover more than `max_pixels` pixels of the view the quadtree is drawn in (ChPlanetQuadtree::SetViewport), and
/// merges back when that falls under `max_pixels / merge_ratio`. The drawn detail is then the same at every distance,
/// and holds when the view changes size or zoom.
///
/// This is the quadtree's default, at 20 pixels. Close to the ground, in the quadtree's default view of 1080 pixels
/// and 45 degrees, that is the detail of ChDistanceLod at one tile width.
class CH_PLANET_API ChScreenSpaceLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument if max_pixels is not positive or merge_ratio is under 1.
    explicit ChScreenSpaceLod(double max_pixels = 20, double merge_ratio = 1.5);

    /// Pixels covered by the distance between the tile's vertices, seen from the viewpoint.
    double GetPixels(const ChLodTile& tile) const;

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;

  private:
    double m_max_pixels, m_merge_ratio;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
