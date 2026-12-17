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
// Mars: procedural relief with Martian craters and rocks.
//
// =============================================================================

#ifndef CH_MARS_H
#define CH_MARS_H

#include <memory>
#include <vector>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Mars. The module has no elevation models of it: pass your own (MOLA, HRSC, CTX, HiRISE, ...). The source file says
/// where the numbers of each parameter set are from.
class CH_PLANET_API ChMars {
  public:
    static constexpr double kRadius = 3389500.0;  ///< mean radius (m), the reference sphere of MOLA products
    static constexpr double kGravity = 3.721;     ///< surface gravity (m/s^2)

    static ChPlanetBody GetBody() { return ChPlanetBody("Mars", kRadius, kGravity); }

    /// The surface of Mars on elevation models, with craters too small for them to show, rocks and regolith (that of
    /// ChMoon::RoughnessParams).
    static std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<ChGeoTiffSource>& dems = {}, int zoom = 15);

    /// Craters from 80 km down to 10 m, simple under 7 km and complex over it.
    static ChCraterLayer::Params CraterParams();
    /// Rocks over 8% of the ground on average, in patches from about 3% to 24%.
    static ChRockLayer::Params RockParams();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
