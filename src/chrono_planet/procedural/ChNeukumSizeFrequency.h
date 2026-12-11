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
// The lunar crater production function of Neukum, Ivanov and Hartmann (2001).
//
// =============================================================================

#ifndef CH_NEUKUM_SIZE_FREQUENCY_H
#define CH_NEUKUM_SIZE_FREQUENCY_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/procedural/ChSizeFrequency.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Craters made on a lunar surface of a given age, with none yet erased: the production function and chronology of
/// Neukum, Ivanov and Hartmann, "Cratering records in the inner solar system in relation to the lunar reference
/// system", Space Science Reviews 96, 2001 (their equation 2 with the "new" coefficients of table 1, and
/// N(>= 1 km) = 5.44e-14 (exp(6.93 T) - 1) + 8.38e-4 T per km^2 for an age of T Gyr).
///
/// The function is fitted from 10 m to 300 km. Outside that range it is continued as the power law that meets it
/// with its own slope there, which is this class's choice and not the paper's. Old ground holds fewer small craters
/// than were made, since they erase each other: take the lesser of this and an equilibrium (ChMinimumSizeFrequency
/// with a ChPowerLawSizeFrequency) for a surface as it is found.
class CH_PLANET_API ChNeukumSizeFrequency : public ChSizeFrequency {
  public:
    /// Throws std::invalid_argument unless the age (Gyr) lies in [0, 4.6].
    explicit ChNeukumSizeFrequency(double age_gyr);

    double GetAge() const { return m_age; }

    virtual double GetCumulative(double diameter) const override;

  private:
    double m_age;
    double m_count_1km;  // craters of 1 km or more per km^2 at this age
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
