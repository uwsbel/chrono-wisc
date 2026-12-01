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
// A surface filter that clamps heights to a range.
//
// =============================================================================

#ifndef CH_CLAMP_FILTER_H
#define CH_CLAMP_FILTER_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Clamp heights to [min, max], for example to flatten a basin floor or cap peaks.
class CH_PLANET_API ChClampFilter : public ChSurfaceFilter {
  public:
    ChClampFilter(double min_height, double max_height);
    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const override;

  private:
    double m_min;
    double m_max;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
