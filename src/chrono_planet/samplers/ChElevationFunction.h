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
// An elevation sampler from a user function.
//
// =============================================================================

#ifndef CH_ELEVATION_FUNCTION_H
#define CH_ELEVATION_FUNCTION_H

#include <functional>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Elevation from a user function of longitude and latitude (degrees), defined everywhere.
/// For example, a constant datum: ChElevationFunction([](double, double) { return -1500.0; }).
class CH_PLANET_API ChElevationFunction : public ChElevationSampler {
  public:
    using Function = std::function<double(double lon_deg, double lat_deg)>;

    explicit ChElevationFunction(Function f);

    virtual std::optional<double> GetHeight(double lon_deg, double lat_deg, double spacing_deg) const override;

  private:
    Function m_function;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
