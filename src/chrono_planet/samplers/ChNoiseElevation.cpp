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

#include "chrono_planet/core/Perlin.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"

namespace chrono {
namespace planet {

ChNoiseElevation::ChNoiseElevation(double amplitude, double frequency)
    : m_amplitude(amplitude), m_frequency(frequency) {}

std::optional<double> ChNoiseElevation::GetHeight(double lon_deg, double lat_deg, double) const {
    return m_amplitude * Perlin::noise(static_cast<float>(lat_deg * m_frequency),
                                       static_cast<float>(lon_deg * m_frequency));
}

}  // namespace planet
}  // namespace chrono
