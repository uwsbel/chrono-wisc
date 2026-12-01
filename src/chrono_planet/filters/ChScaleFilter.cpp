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

#include "chrono_planet/filters/ChScaleFilter.h"

namespace chrono {
namespace planet {

ChScaleFilter::ChScaleFilter(double scale, double offset) : m_scale(scale), m_offset(offset) {}

double ChScaleFilter::Apply(double, double, double, double height) const {
    return height * m_scale + m_offset;
}

}  // namespace planet
}  // namespace chrono
