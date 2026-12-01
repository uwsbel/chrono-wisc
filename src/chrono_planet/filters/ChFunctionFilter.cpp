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

#include "chrono_planet/filters/ChFunctionFilter.h"

namespace chrono {
namespace planet {

ChFunctionFilter::ChFunctionFilter(Function f) : m_function(std::move(f)) {
    if (!m_function)
        throw std::invalid_argument("ChFunctionFilter: empty function");
}

double ChFunctionFilter::Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const {
    return m_function(lon_deg, lat_deg, spacing_deg, height);
}

}  // namespace planet
}  // namespace chrono
