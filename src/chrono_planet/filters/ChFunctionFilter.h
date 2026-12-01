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
// A surface filter from a user function.
//
// =============================================================================

#ifndef CH_FUNCTION_FILTER_H
#define CH_FUNCTION_FILTER_H

#include <functional>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A filter from a user function (lon_deg, lat_deg, spacing_deg, height) -> height.
/// The function must be deterministic and safe to call from several threads.
class CH_PLANET_API ChFunctionFilter : public ChSurfaceFilter {
  public:
    using Function = std::function<double(double lon_deg, double lat_deg, double spacing_deg, double height)>;
    explicit ChFunctionFilter(Function f);
    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const override;

  private:
    Function m_function;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
