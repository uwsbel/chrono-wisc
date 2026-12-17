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
// Hills and micro-roughness, as octaves of noise.
//
// =============================================================================

#ifndef CH_ROUGHNESS_LAYER_H
#define CH_ROUGHNESS_LAYER_H

#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Uneven ground: octaves of noise, each half the wavelength of the one before, from hills down to the regolith under a
/// wheel. Octaves under `clod_below` are scattered clods and pits over a gentler bed of noise.
///
/// The default parameters describe a smooth surface (zero slope).
class CH_PLANET_API ChRoughnessLayer : public ChSurfaceFilter {
  public:
    struct Params {
        double coarsest_wavelength = 4.0;   ///< wavelength of the first octave (m)
        int octaves = 8;                    ///< number of octaves
        double slope_rms = 0;               ///< RMS slope (rise/run) of the first octave
        double fine_boost = 1.4;            ///< slope of each octave to that of the one before
        double clod_below = 0.4;            ///< wavelength (m) under which octaves are clods and pits
        double clod_variance_share = 0.25;  ///< share of such an octave's slope variance that clods carry, not the bed
        int seed = 0;                       ///< varies the realization
    };

    ChRoughnessLayer(const ChPlanetBody& body, const Params& params);

    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    struct Octave {
        double wavelength;                             // degrees
        double noise_amplitude, clod_amplitude;  // m
        bool clods;
    };
    void AddBand(int band, const ChGeoGrid& flat_grid, std::vector<double>& heights) const;

    std::vector<Octave> m_octaves;
    int m_seed;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
