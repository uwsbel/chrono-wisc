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
// The Moon as a preset planet: body constants, calibrated relief and the
// catalog of lunar elevation models.
//
// =============================================================================

#ifndef CH_MOON_H
#define CH_MOON_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/planets/ChPlanetPreset.h"
#include "chrono_planet/procedural/ChBaseReliefLayer.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Earth's Moon. It is built from the generic Chrono::Planet API alone, so it is also the example to follow for
/// another planet: derive from ChPlanetPreset, give the body, the fallback and the filter chain, and list the
/// elevation models.
///
/// The parameter sets of its layers are public, so a variant is a few lines: derive from ChMoon and override
/// CreateFilterChain, or take a set, change a value and build the layer yourself.
class CH_PLANET_API ChMoon : public ChPlanetPreset {
  public:
    static constexpr double kRadius = 1737400.0;  ///< mean radius (m), the IAU reference sphere of LOLA products
    static constexpr double kGravity = 1.62;      ///< surface gravity (m/s^2)

    /// The elevation models of the catalog (see data/planet/moon/README.md). The shipped ones are in the Chrono
    /// data directory; the others are looked up there too once downloaded.
    static constexpr const char* DEM_GLOBAL_LOW_RES = "global_low_res";  ///< LOLA global, 4 px/deg (~7.6 km). Shipped
    static constexpr const char* DEM_GLOBAL = "global";                  ///< LOLA global, 64 px/deg (~474 m). 480 MB
    /// LOLA Apollo 17 region (Taurus-Littrow), 1024 px/deg (~30 m). Shipped.
    static constexpr const char* DEM_APOLLO17_LANDING_SITE = "apollo17_landing_site";
    /// SLDEM2015 (LOLA and SELENE Terrain Camera), 512 px/deg (~59 m), 10 x 10 degrees around the Apollo 17 site.
    /// 100 MB, cut with make_sldem2015_crop.py. Unlike the LOLA site grid, free of the stripes of LOLA's tracks.
    static constexpr const char* DEM_APOLLO17_SLDEM2015 = "apollo17_sldem2015";
    /// LROC NAC stereo DTM of Taurus-Littrow, 5 m/px, about 58 x 51 km around the Apollo 17 site. 463 MB. Over
    /// DEM_APOLLO17_SLDEM2015, it replaces DEM_APOLLO17_LANDING_SITE.
    static constexpr const char* DEM_APOLLO17_NAC_DTM = "apollo17_nac_dtm";

    /// The Moon, with its catalog looked up in planet/moon/ under the Chrono data directory.
    ChMoon();

    /// Radius, gravity, and a spherical geographic system of that radius.
    virtual ChPlanetBody GetBody() const override;
    /// Meter-scale noise.
    virtual std::shared_ptr<ChElevationSampler> CreateFallback() const override;
    /// The swell, crater, rock and roughness layers, in that order, with the parameter sets below.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain() const override;

    /// Low-frequency swell, about 700 m peak over roughly 545 km wavelengths.
    static ChBaseReliefLayer::Params BaseReliefParams();
    /// Crater population from 80 km down to 1.25 m, near the lunar equilibrium density at small sizes,
    /// with the Pike (1977) lunar depth and rim laws and a 15 km simple-to-complex transition.
    static ChCraterLayer::Params CraterParams();
    /// Boulders from 6 cm to 4 m covering 2% of the ground (Golombek-Rapp k = 0.02).
    static ChRockLayer::Params RockParams();
    /// Regolith micro-roughness, 4 m down to 3 cm wavelengths.
    static ChRoughnessLayer::Params RoughnessParams();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
