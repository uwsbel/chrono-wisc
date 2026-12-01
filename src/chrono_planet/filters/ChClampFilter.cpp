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
#include <stdexcept>

#include "chrono_planet/filters/ChClampFilter.h"

namespace chrono {
namespace planet {

ChClampFilter::ChClampFilter(double min_height, double max_height) : m_min(min_height), m_max(max_height) {
    if (!(min_height <= max_height))
        throw std::invalid_argument("ChClampFilter: min_height exceeds max_height");
}

double ChClampFilter::Apply(double, double, double, double height) const {
    return std::clamp(height, m_min, m_max);
}

}  // namespace planet
}  // namespace chrono
