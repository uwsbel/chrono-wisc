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
// Earth as a preset planet: body constants, a rolling-country relief for
// ground vehicles, and a catalog of elevation models.
//
// =============================================================================

#ifndef CH_EARTH_H
#define CH_EARTH_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/planets/ChPlanetPreset.h"
#include "chrono_planet/procedural/ChBaseReliefLayer.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Earth, as open rolling country: broad swells, hills from a kilometer down to a few meters, a little fine
/// roughness and a scatter of stones. There are no craters. The relief is procedural and stands for no particular
/// place: its numbers were chosen to give hills a wheeled vehicle can drive (slopes of a few degrees RMS), not
/// measured from terrain data.
///
/// The catalog holds one elevation model, downloaded when first used (see data/planet/earth/README.md);
/// the terrain file mdrs.json there describes that site in full. For other places add your own to it (GetDems), or pass
/// rasters to CreateSurface (3DEP, SRTM, Copernicus or any raster GDAL opens; the body is a sphere of Earth's mean
/// radius).
class CH_PLANET_API ChEarth : public ChPlanetPreset {
  public:
    static constexpr double kRadius = 6371008.8;  ///< mean radius (m)
    static constexpr double kGravity = 9.80665;   ///< standard gravity (m/s^2)

    /// USGS 3DEP, 1/3 arc-second (about 10 m), 11 km around the Mars Desert Research Station near Hanksville, Utah
    /// (38.4064 N, 110.7919 W). 4 MB.
    static constexpr const char* DEM_MDRS = "mdrs";

    ChEarth();

    virtual ChPlanetBody GetBody() const override;
    /// Gentle noise, so the ground is never perfectly level.
    virtual std::shared_ptr<ChElevationSampler> CreateFallback() const override;
    /// Swells, hills, fine roughness and stones, in that order, with the parameter sets below.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const override;

    /// Broad swells: about 400 m over 300 km, 120 m over 30 km and 60 m over 8 km.
    static std::vector<ChBaseReliefLayer::Params> SwellParams();
    /// Hills from 1 km down to 8 m wavelengths, gentler toward the fine end.
    static ChRoughnessLayer::Params HillParams();
    /// Ground roughness, 4 m down to 12 cm wavelengths.
    static ChRoughnessLayer::Params RoughnessParams();
    /// A scatter of stones from 12 cm to 1 m, over one percent of the ground. Nearly all are under 30 cm.
    static ChRockLayer::Params RockParams();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
