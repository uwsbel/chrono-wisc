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
// Earth, as open rolling country.
//
// =============================================================================

#ifndef CH_EARTH_H
#define CH_EARTH_H

#include <memory>
#include <vector>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/painters/ChImagePainter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Earth, as open rolling country: hills a wheeled vehicle can drive, rough ground and a scatter of stones. The relief is
/// procedural and stands for no particular place; its numbers were chosen for such slopes, not measured.
class CH_PLANET_API ChEarth {
  public:
    static constexpr double kRadius = 6371008.8;  ///< mean radius (m)
    static constexpr double kGravity = 9.80665;   ///< standard gravity (m/s^2)

    static ChPlanetBody GetBody() { return ChPlanetBody("Earth", kRadius, kGravity); }

    /// Without elevation models, hills from 33 km to 8 m long. On models (3DEP, SRTM, Copernicus, ...), which are taken to
    /// show the ground down to some 16 m, only what is finer.
    static std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<ChGeoTiffSource>& dems = {}, int zoom = 15);

    /// USGS 3DEP (about 10 m per pixel), 11 km around the Mars Desert Research Station near Hanksville, Utah (38.4064 N,
    /// 110.7919 W). Downloaded when first used (4 MB), see data/planet/earth/README.md.
    static ChGeoTiffSource MdrsDem();
    /// An aerial image of the same ground, about 3 m per pixel.
    static std::shared_ptr<ChImagePainter> CreateMdrsPainter();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
