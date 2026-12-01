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

#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

ChFilterChain::ChFilterChain(std::vector<std::shared_ptr<ChSurfaceFilter>> filters) {
    for (auto& f : filters)
        AddFilter(std::move(f));
}

void ChFilterChain::AddFilter(std::shared_ptr<ChSurfaceFilter> filter) {
    InsertFilter(m_filters.size(), std::move(filter));
}

void ChFilterChain::InsertFilter(size_t index, std::shared_ptr<ChSurfaceFilter> filter) {
    if (!filter)
        throw std::invalid_argument("ChFilterChain: null filter");
    if (filter.get() == this)
        throw std::invalid_argument("ChFilterChain: a chain cannot contain itself");
    m_filters.insert(m_filters.begin() + std::min(index, m_filters.size()), std::move(filter));
}

bool ChFilterChain::RemoveFilter(const std::shared_ptr<ChSurfaceFilter>& filter) {
    const auto it = std::find(m_filters.begin(), m_filters.end(), filter);
    if (it == m_filters.end())
        return false;
    m_filters.erase(it);
    return true;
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

std::uint64_t ChFilterChain::GetChanges(std::uint64_t since, ChGeoRegion& region) const {
    std::uint64_t latest = 0;
    for (const auto& f : m_filters)
        latest = std::max(latest, f->GetChanges(since, region));
    return latest;
}

bool ChFilterChain::IsDynamic() const {
    for (const auto& f : m_filters)
        if (f->IsDynamic())
            return true;
    return false;
}

void ChFilterChain::GetChildren(std::vector<std::shared_ptr<ChSurfaceFilter>>& children) const {
    children.insert(children.end(), m_filters.begin(), m_filters.end());
}

void ChFilterChain::Flatten(std::vector<const ChSurfaceFilter*>& out) const {
    for (const auto& f : m_filters)
        f->Flatten(out);
}

}  // namespace planet
}  // namespace chrono
