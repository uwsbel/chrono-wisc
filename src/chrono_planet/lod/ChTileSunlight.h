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
// The shadows terrain casts on a tile.
//
// =============================================================================

#ifndef CH_TILE_SUNLIGHT_H
#define CH_TILE_SUNLIGHT_H

#include <memory>
#include <vector>

#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/ChPlanetSurface.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// How much of the Sun's disk the ground sees over the terrain around it, and over the curve of the body, which puts the
/// night side in the dark. The line to the Sun is followed over the surface without its dynamic filters, in steps and
/// over heights that grow coarser with the distance.
class CH_PLANET_API ChTileSunlight {
  public:
    ChTileSunlight(std::shared_ptr<const ChPlanetSurface> surface) : m_surface(std::move(surface)) {}

    /// The share of the Sun seen, from 0 to 1, at the samples of a square grid that are not on its border, in their order.
    /// `heights` are those of the grid's samples (m, see ChPlanetSurface::GetStaticElevationGrid), and `to_sun` is the
    /// planet-centered unit vector toward the Sun.
    std::vector<float> GetShares(const ChGeoGrid& grid, const std::vector<double>& heights, const ChVector3d& to_sun) const;

  private:
    std::shared_ptr<const ChPlanetSurface> m_surface;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
