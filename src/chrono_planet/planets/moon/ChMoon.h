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
// The Moon: its elevation models, color and procedural relief.
//
// =============================================================================

#ifndef CH_MOON_H
#define CH_MOON_H

#include <memory>
#include <string>
#include <vector>

#include "chrono/assets/ChVisualMaterial.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/painters/ChImagePainter.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Earth's Moon. It uses only the public API, so it is also the example to follow for another planet.
class CH_PLANET_API ChMoon {
  public:
    static constexpr double kRadius = 1737400.0;  ///< mean radius (m), the reference sphere of LOLA products
    static constexpr double kGravity = 1.62;      ///< surface gravity (m/s^2)

    static ChPlanetBody GetBody() { return ChPlanetBody("Moon", kRadius, kGravity); }

    /// The Moon's surface on elevation models, with craters too small for them to show, rocks and regolith.
    static std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<ChGeoTiffSource>& dems = {}, int zoom = 15);

    /// The Moon's color from the LROC Wide Angle Camera (2.7 km per pixel): maria, highlands and the rays of young craters.
    /// Its ground scatters light as regolith does (see SetRegolithScattering).
    static std::shared_ptr<ChImagePainter> CreateColorPainter();

    /// Make a material scatter light as lunar regolith does, by Hapke's model: back toward the Sun more than elsewhere, and
    /// without the darkening of other matte things at a low angle. It keeps its color. For dust-covered rocks as well.
    static void SetRegolithScattering(ChVisualMaterial& material);

    // Elevation models, kept in planet/moon/ under the Chrono data directory and downloaded when first used.

    /// LOLA over the whole Moon, with 4 (7.6 km, 2 MB), 16 (1.9 km, 28 MB) or 64 (474 m, 531 MB) pixels per degree.
    static ChGeoTiffSource GlobalDem(int pixels_per_degree = 4);
    /// The ground within `half_width` (degrees of latitude) of a site, to lay over the global model. Within 60 degrees of
    /// the equator it is SLDEM2015 (59 m per pixel). South of 80 S it is LOLA, 20 m per pixel, and a half width of 0.7 is
    /// 40 x 40 km. Elsewhere it throws std::invalid_argument. The file is named after `name`, so another place needs
    /// another name.
    static ChGeoTiffSource SiteDem(const std::string& name, double lon, double lat, double half_width = 2);
    /// SLDEM2015 around the Apollo 17 site.
    static ChGeoTiffSource Apollo17Dem() { return SiteDem("apollo17", 30.75, 20.19); }
    /// LROC NAC stereo model of Taurus-Littrow, 5 m per pixel (463 MB). Goes over Apollo17Dem.
    static ChGeoTiffSource Apollo17NacDem();
    /// LOLA from 80 degrees south to the pole, 320 m per pixel.
    static ChGeoTiffSource SouthPoleDem();
    /// LOLA around Mons Mouton, some 150 km from the south pole, 20 m per pixel. Goes over SouthPoleDem.
    static ChGeoTiffSource MonsMoutonDem() { return SiteDem("mons_mouton", 31.7437, -85.4262, 0.6596); }

    /// Craters from 80 km down to 1.25 m, with the depths and rims of Pike (1977). Under a few hundred meters there are
    /// from a third to two thirds as many as in the lunar equilibrium (Trask, 1966), and above that fewer.
    static ChCraterLayer::Params CraterParams();
    /// Rocks from 6 cm to 2 m, as many of each size as at the Surveyor sites on the maria, over 0.9% of the ground.
    static ChRockLayer::Params RockParams();
    /// Regolith roughness, 4 m down to 3 cm wavelengths.
    static ChRoughnessLayer::Params RoughnessParams();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
