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

    /// The elevation models of the catalog (see data/planet/moon/README.md). They are downloaded when first used, a few
    /// megabytes each unless noted.
    static constexpr const char* DEM_GLOBAL_LOW_RES = "global_low_res";        ///< LOLA global, 4 px/deg (~7.6 km)
    static constexpr const char* DEM_GLOBAL_MEDIUM_RES = "global_medium_res";  ///< LOLA global, 16 px/deg (~1.9 km). 28 MB
    static constexpr const char* DEM_GLOBAL = "global";                        ///< LOLA global, 64 px/deg (~474 m). 531 MB
    /// SLDEM2015 (LOLA and SELENE Terrain Camera), 512 px/deg (~59 m), 4 x 4 degrees around the Apollo 17 site. SiteDem
    /// gives the like for other sites.
    static constexpr const char* DEM_APOLLO17_SLDEM2015 = "apollo17_sldem2015";
    /// LROC NAC stereo DTM of Taurus-Littrow, 5 m/px, about 58 x 51 km around the Apollo 17 site. 463 MB. Goes
    /// over DEM_APOLLO17_SLDEM2015.
    static constexpr const char* DEM_APOLLO17_NAC_DTM = "apollo17_nac_dtm";
    /// LOLA from 80 degrees south to the pole, 320 m/px.
    static constexpr const char* DEM_SOUTH_POLE = "south_pole";
    /// LOLA over 40 x 40 km of Mons Mouton, some 150 km from the south pole, 20 m/px. Goes over DEM_SOUTH_POLE.
    /// mons_mouton.json is a terrain file of a site there.
    static constexpr const char* DEM_MONS_MOUTON = "mons_mouton";

    /// An entry to add to the catalog (GetDems): an overlay within `half_width` (degrees of latitude) of a site. Within 60
    /// degrees of the equator it is SLDEM2015, 512 px/deg (~59 m). South of 80 S it is LOLA, 20 m/px, and a half width of
    /// 0.7 is 40 x 40 km, as DEM_MONS_MOUTON. Elsewhere it throws std::invalid_argument. The file is named after the entry,
    /// so a window of another place needs another name.
    static ChDemEntry SiteDem(const std::string& name, double lon, double lat, double half_width = 2);

    /// The Moon, with its catalog looked up in planet/moon/ under the Chrono data directory.
    ChMoon();

    /// Radius, gravity, and a spherical geographic system of that radius.
    virtual ChPlanetBody GetBody() const override;
    /// Meter-scale noise.
    virtual std::shared_ptr<ChElevationSampler> CreateFallback() const override;
    /// The swell, crater, rock and roughness layers, in that order, with the parameter sets below. The swell and the
    /// craters fill in what `data` is too coarse to show where it is asked: on the low resolution global model craters
    /// under some 30 km, on the Apollo 17 one those under 240 m.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const override;

    /// The Moon's color from the LROC Wide Angle Camera, 4096 x 2048 pixels (2.7 km at the equator): its dark maria,
    /// bright highlands and the rays of young craters.
    virtual ChGroundImage GetGroundImage() const override;

    /// Low-frequency swell, about 700 m peak over roughly 545 km wavelengths.
    static ChBaseReliefLayer::Params BaseReliefParams();
    /// Crater population from 80 km down to 1.25 m, with the Pike (1977) lunar depth and rim laws and a 15 km
    /// simple-to-complex transition. Under a few hundred meters there are from a third to two thirds as many as in
    /// the lunar equilibrium (Trask, 1966), and above that fewer.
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
