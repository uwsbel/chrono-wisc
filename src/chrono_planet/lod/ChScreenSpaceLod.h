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

#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split a tile when the distance between its vertices would cover more than so many pixels of the view. The detail drawn
/// is then the same at every distance, and when the view changes size or zoom. Keep to 10 pixels or fewer, for tiles of
/// different levels to meet without a seam; the number of tiles goes up by about half from 10 to 7, and again to 5.
class CH_PLANET_API ChScreenSpaceLod : public ChLodCriterion {
  public:
    explicit ChScreenSpaceLod(double max_pixels = 7) : m_max_pixels(max_pixels) {}

    virtual double GetSplitDistance(const ChLodTile& tile) const override { return tile.pixels_per_radian * tile.spacing / m_max_pixels; }

  private:
    double m_max_pixels;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
