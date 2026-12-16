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
#include <memory>

#include "chrono_planet/filters/ChDynamicFilter.h"

namespace chrono {
namespace planet {

std::uint64_t ChDynamicFilter::NextVersion() {
    static std::atomic<std::uint64_t> counter{0};
    return ++counter;
}

std::vector<const ChDynamicFilter*> ChDynamicFilter::FindAll(const ChSurfaceFilter& filter) {
    std::vector<const ChDynamicFilter*> found;
    if (const auto* dynamic = dynamic_cast<const ChDynamicFilter*>(&filter))
        found.push_back(dynamic);
    std::vector<std::shared_ptr<ChSurfaceFilter>> children;
    filter.GetChildren(children);
    for (const auto& child : children) {
        const auto inner = FindAll(*child);
        found.insert(found.end(), inner.begin(), inner.end());
    }
    return found;
}

}  // namespace planet
}  // namespace chrono
