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

#include "chrono_planet/procedural/ChMinimumSizeFrequency.h"

namespace chrono {
namespace planet {

ChMinimumSizeFrequency::ChMinimumSizeFrequency(std::shared_ptr<const ChSizeFrequency> first, std::shared_ptr<const ChSizeFrequency> second)
    : m_first(std::move(first)), m_second(std::move(second)) {
    if (!m_first || !m_second)
        throw std::invalid_argument("ChMinimumSizeFrequency: null distribution");
}

double ChMinimumSizeFrequency::GetCumulative(double diameter) const {
    return std::min(m_first->GetCumulative(diameter), m_second->GetCumulative(diameter));
}

}  // namespace planet
}  // namespace chrono
