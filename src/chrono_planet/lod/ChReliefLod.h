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
// Split tiles by the size of their relief on screen.
//
// =============================================================================

#ifndef CH_RELIEF_LOD_H
#define CH_RELIEF_LOD_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split by relief on screen: a tile splits when the relief it holds, its highest point less its lowest, would cover
/// more than `max_pixels` pixels of the view, and merges back under `max_pixels / merge_ratio`. Level ground stays
/// coarse however near it is, and rugged ground is refined from far away. A tile only knows the relief its own mesh
/// shows, so detail finer than its vertices does not count: combine this rule with another (ChAllLod to refine only
/// rugged ground that is also near, ChAnyLod to add rugged ground far away) unless that is what you want.
class CH_PLANET_API ChReliefLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument as ChScreenSpaceLod does.
    explicit ChReliefLod(double fov = CH_PI_4, int viewport_height = 1080, double max_pixels = 20, double merge_ratio = 1.5);

    /// Pixels covered by the tile's relief, seen from the viewpoint.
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
