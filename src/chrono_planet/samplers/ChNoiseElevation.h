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
// An elevation sampler of smooth noise, defined everywhere.
//
// =============================================================================

#ifndef CH_NOISE_ELEVATION_H
#define CH_NOISE_ELEVATION_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Smooth 2D Perlin noise in longitude and latitude, defined everywhere.
/// Useful as a fallback where no DEM covers the ground, so terrain is never perfectly flat.
class CH_PLANET_API ChNoiseElevation : public ChElevationSampler {
  public:
    /// Noise of the given amplitude (m) with `frequency` lattice cells per degree.
    ChNoiseElevation(double amplitude, double frequency);

    virtual std::optional<double> GetHeight(double lon_deg, double lat_deg, double spacing_deg) const override;

  private:
    double m_amplitude;
    double m_frequency;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
