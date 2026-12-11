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

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "chrono_planet/procedural/ChNeukumSizeFrequency.h"

namespace chrono {
namespace planet {

namespace {

// log10 N(>= D) = sum a_j (log10 D)^j, D in km and N per km^2 per Gyr at the present flux. The first coefficient is
// that of N(>= 1 km) for 1 Gyr at that flux, log10 of 8.38e-4, and is replaced by the chronology's count below.
constexpr double kShape[] = {0.0, -3.557528, 0.781027, 1.021521, -0.156012, -0.444058, 0.019977, 0.086850, -0.005874, -0.006809, 8.25e-4, 5.54e-5};
constexpr double kMinKm = 0.01, kMaxKm = 300.0;

// The polynomial less its first coefficient, and its slope, at x = log10 of the diameter in km.
void Shape(double x, double& value, double& slope) {
    value = 0.0;
    slope = 0.0;
    for (int j = 11; j >= 1; --j) {
        slope = slope * x + value;
        value = value * x + kShape[j];
    }
    slope = slope * x + value;
    value *= x;
}

}  // namespace

ChNeukumSizeFrequency::ChNeukumSizeFrequency(double age_gyr) : m_age(age_gyr), m_count_1km(0) {
    if (!(age_gyr >= 0 && age_gyr <= 4.6))
        throw std::invalid_argument("ChNeukumSizeFrequency: the age must lie between 0 and 4.6 Gyr");
    m_count_1km = 5.44e-14 * (std::exp(6.93 * age_gyr) - 1.0) + 8.38e-4 * age_gyr;
}

double ChNeukumSizeFrequency::GetCumulative(double diameter) const {
    const double x = std::log10(diameter / 1000.0);
    const double lo = std::log10(kMinKm), hi = std::log10(kMaxKm);
    const double inside = std::min(std::max(x, lo), hi);
    double value, slope;
    Shape(inside, value, slope);
    // Past either end of the fit, the power law of its slope there
    const double log_count = value + slope * (x - inside);
    return m_count_1km * std::pow(10.0, log_count) * 1e-6;  // per km^2 to per m^2
}

}  // namespace planet
}  // namespace chrono
