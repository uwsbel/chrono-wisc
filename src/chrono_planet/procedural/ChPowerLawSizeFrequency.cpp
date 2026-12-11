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

#include <cmath>
#include <stdexcept>

#include "chrono_planet/procedural/ChPowerLawSizeFrequency.h"

namespace chrono {
namespace planet {

ChPowerLawSizeFrequency::ChPowerLawSizeFrequency(double coefficient, double slope) : m_coefficient(coefficient), m_slope(slope) {
    if (!(coefficient >= 0) || !(slope > 0))
        throw std::invalid_argument("ChPowerLawSizeFrequency: the coefficient must not be negative and the slope be positive");
}

double ChPowerLawSizeFrequency::GetCumulative(double diameter) const {
    return m_coefficient * std::pow(diameter, -m_slope);
}

}  // namespace planet
}  // namespace chrono
