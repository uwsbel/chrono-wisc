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
// Mars as a preset planet: body constants and calibrated craters, rocks and
// roughness. It knows no elevation models.
//
// =============================================================================

#ifndef CH_MARS_H
#define CH_MARS_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/planets/ChPlanetPreset.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Mars: craters with Martian depth and rim laws, a patchy cover of rocks, and regolith roughness. Sources for the
/// numbers are given with each parameter set in the source file.
///
/// The catalog of elevation models is empty: add your own to it (GetDems), or pass rasters to
/// CreateSurface (MOLA, HRSC, CTX or HiRISE terrain models, or any raster GDAL opens).
class CH_PLANET_API ChMars : public ChPlanetPreset {
  public:
    static constexpr double kRadius = 3389500.0;  ///< mean radius (m), the IAU reference sphere of MOLA products
    static constexpr double kGravity = 3.721;     ///< surface gravity (m/s^2)

    ChMars();

    virtual ChPlanetBody GetBody() const override;
    /// Gentle noise, so the ground is never perfectly level.
    virtual std::shared_ptr<ChElevationSampler> CreateFallback() const override;
    /// The crater, rock and roughness layers, in that order, with the parameter sets below.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const override;

    /// Craters from 80 km down to 10 m, simple under 7 km and complex over it.
    static ChCraterLayer::Params CraterParams();
    /// Rocks over 8% of the ground on average, in patches from about 3% to 24%.
    static ChRockLayer::Params RockParams();
    /// Regolith roughness, 4 m down to 3 cm wavelengths.
    static ChRoughnessLayer::Params RoughnessParams();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
