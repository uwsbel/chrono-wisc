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
// A surface filter that scales and offsets heights.
//
// =============================================================================

#ifndef CH_SCALE_FILTER_H
#define CH_SCALE_FILTER_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Scale and offset: height * scale + offset. Use it for vertical exaggeration or a datum shift.
class CH_PLANET_API ChScaleFilter : public ChSurfaceFilter {
  public:
    explicit ChScaleFilter(double scale, double offset = 0);
    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const override;

  private:
    double m_scale;
    double m_offset;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
