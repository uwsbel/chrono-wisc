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

#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

ChFilterChain::ChFilterChain(std::vector<std::shared_ptr<ChSurfaceFilter>> filters) {
    for (auto& f : filters)
        AddFilter(std::move(f));
}

void ChFilterChain::AddFilter(std::shared_ptr<ChSurfaceFilter> filter) {
    if (!filter)
        throw std::invalid_argument("ChFilterChain: null filter");
    if (filter.get() == this)
        throw std::invalid_argument("ChFilterChain: a chain cannot contain itself");
    m_filters.push_back(std::move(filter));
}

double ChFilterChain::Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const {
    for (const auto& f : m_filters)
        height = f->Apply(lon_deg, lat_deg, spacing_deg, height);
    return height;
}

void ChFilterChain::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    for (const auto& f : m_filters)
        f->ApplyGrid(grid, heights);
}

void ChFilterChain::GetChildren(std::vector<std::shared_ptr<ChSurfaceFilter>>& children) const {
    children.insert(children.end(), m_filters.begin(), m_filters.end());
}

std::vector<const ChSurfaceFilter*> ChFilterChain::Flatten() const {
    std::vector<const ChSurfaceFilter*> flat;
    for (const auto& f : m_filters) {
        if (const auto* chain = dynamic_cast<const ChFilterChain*>(f.get())) {
            const auto nested = chain->Flatten();
            flat.insert(flat.end(), nested.begin(), nested.end());
        } else {
            flat.push_back(f.get());
        }
    }
    return flat;
}

}  // namespace planet
}  // namespace chrono
