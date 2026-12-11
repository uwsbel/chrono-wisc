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

#include <stdexcept>

#include "chrono_planet/samplers/ChElevationFunction.h"

namespace chrono {
namespace planet {

ChElevationFunction::ChElevationFunction(Function f) : m_function(std::move(f)) {
    if (!m_function)
        throw std::invalid_argument("ChElevationFunction: empty function");
}

std::optional<double> ChElevationFunction::GetHeight(double lon_deg, double lat_deg, double) const {
    return m_function(lon_deg, lat_deg);
}

}  // namespace planet
}  // namespace chrono
