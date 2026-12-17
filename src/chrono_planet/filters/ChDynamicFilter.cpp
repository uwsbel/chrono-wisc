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

#include <atomic>

#include "chrono_planet/filters/ChDynamicFilter.h"

namespace chrono {
namespace planet {

std::uint64_t ChDynamicFilter::NextVersion() {
    static std::atomic<std::uint64_t> version{0};
    return ++version;
}

}  // namespace planet
}  // namespace chrono
