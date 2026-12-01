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
/// cover more than `max_pixels` pixels of a view `viewport_height` pixels tall with a vertical field of view of
/// `fov` (radians). It merges back when that falls under `max_pixels / merge_ratio`. The drawn detail is then the same
/// at every distance, and construct it with a camera's own numbers to hold it steady across cameras of different
/// resolution or zoom.
///
/// This is the quadtree's default, with the defaults below: 20 pixels of a view 1080 pixels tall with a 45 degree
/// field of view. Close to the ground that is the detail of ChDistanceLod at one tile width.
class CH_PLANET_API ChScreenSpaceLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument on a field of view outside (0, pi), or a size or ratio that is not positive
    /// (a merge_ratio under 1).
    explicit ChScreenSpaceLod(double fov = CH_PI_4, int viewport_height = 1080, double max_pixels = 20, double merge_ratio = 1.5);

    /// Pixels covered by the distance between the tile's vertices, seen from the viewpoint.
    double GetPixels(const ChLodTile& tile) const;

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;

  private:
    double m_pixels_per_radian, m_max_pixels, m_merge_ratio;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
