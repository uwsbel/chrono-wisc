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
#include <cmath>
#include <limits>
#include <stdexcept>

#include "chrono_planet/samplers/ChSamplerChain.h"

namespace chrono {
namespace planet {

namespace {
constexpr double kNoData = std::numeric_limits<double>::quiet_NaN();
}  // namespace

ChSamplerChain::ChSamplerChain(std::vector<std::shared_ptr<ChElevationSampler>> samplers) {
    for (auto& s : samplers)
        AddSampler(std::move(s));
}

void ChSamplerChain::AddSampler(std::shared_ptr<ChElevationSampler> sampler) {
    if (!sampler)
        throw std::invalid_argument("ChSamplerChain::AddSampler: null sampler");
    m_samplers.push_back(std::move(sampler));
}

std::optional<double> ChSamplerChain::GetHeight(double lon_deg, double lat_deg, double spacing_deg) const {
    for (const auto& s : m_samplers)
        if (auto h = s->GetHeight(lon_deg, lat_deg, spacing_deg))
            return h;
    return std::nullopt;
}

void ChSamplerChain::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    heights.assign(static_cast<size_t>(grid.n) * grid.n, kNoData);
    std::vector<double> next;
    for (const auto& s : m_samplers) {
        if (std::none_of(heights.begin(), heights.end(), [](double h) { return std::isnan(h); }))
            break;
        // Fill what is still missing from this sampler; the rest stays missing.
        s->GetHeightGrid(grid, next);
        for (size_t v = 0; v < heights.size(); ++v)
            if (std::isnan(heights[v]))
                heights[v] = next[v];
    }
}

}  // namespace planet
}  // namespace chrono
