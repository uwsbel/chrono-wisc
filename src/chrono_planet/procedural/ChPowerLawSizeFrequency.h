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
// A power-law size-frequency distribution.
//
// =============================================================================

#ifndef CH_POWER_LAW_SIZE_FREQUENCY_H
#define CH_POWER_LAW_SIZE_FREQUENCY_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/procedural/ChSizeFrequency.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A power law: N(>= D) = coefficient * D^-slope per square meter, D in meters.
///
/// Ground that has been cratered long enough holds as many small craters as it can, each new one erasing old ones:
/// the lunar equilibrium of Trask (1966) is the power law of coefficient 10^-1.1 (0.0794) and slope 2, about 5% of
/// the closest packing.
class CH_PLANET_API ChPowerLawSizeFrequency : public ChSizeFrequency {
  public:
    /// Throws std::invalid_argument unless the coefficient is not negative and the slope positive.
    ChPowerLawSizeFrequency(double coefficient, double slope);

    double GetCoefficient() const { return m_coefficient; }
    double GetSlope() const { return m_slope; }

    virtual double GetCumulative(double diameter) const override;

  private:
    double m_coefficient, m_slope;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
