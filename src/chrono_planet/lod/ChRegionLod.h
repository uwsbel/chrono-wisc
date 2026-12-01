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
// Split the tiles of a longitude/latitude rectangle down to a level.
//
// =============================================================================

#ifndef CH_REGION_LOD_H
#define CH_REGION_LOD_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split by place: tiles that overlap a longitude/latitude rectangle (degrees) split down to `level`, wherever the
/// viewpoint is, and merge back when they no longer should. Use it to keep a site in full detail: a landing pad the
/// camera has not reached, the ground under a rover that a distant camera watches. The rectangle may cross the
/// dateline (min_lon > max_lon). Alone it refines nothing else, so it usually goes in a ChAnyLod with a view rule.
class CH_PLANET_API ChRegionLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument if the latitudes are out of order or the level is negative.
    ChRegionLod(double min_lon, double min_lat, double max_lon, double max_lat, int level);

    virtual bool ShouldSplit(const ChLodTile& tile) const override;

  private:
    double m_min_lon, m_min_lat, m_max_lon, m_max_lat;
    int m_level;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
