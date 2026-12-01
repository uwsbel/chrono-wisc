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
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/filters/ChRegionFilter.h"

namespace chrono {
namespace planet {

ChRegionFilter::ChRegionFilter(std::shared_ptr<ChSurfaceFilter> filter,
                               double min_lon,
                               double min_lat,
                               double max_lon,
                               double max_lat,
                               double feather_deg)
    : m_filter(std::move(filter)), m_min_lat(min_lat), m_max_lat(max_lat), m_feather(feather_deg) {
    if (!m_filter)
        throw std::invalid_argument("ChRegionFilter: null filter");
    if (!(min_lat <= max_lat) || feather_deg < 0)
        throw std::invalid_argument("ChRegionFilter: need min_lat <= max_lat and a non-negative feather");
    // Longitude span, going east from min_lon, so a rectangle across the dateline works.
    double span = max_lon - min_lon;
    if (span < 0)
        span += 360.0;
    m_half_lon = 0.5 * span;
    m_center_lon = util::wrapLongitude(min_lon + m_half_lon);
}

double ChRegionFilter::GetWeight(double lon_deg, double lat_deg) const {
    const double dlon = std::max(0.0, std::abs(util::wrapLongitude(lon_deg - m_center_lon)) - m_half_lon);
    const double dlat = std::max({0.0, m_min_lat - lat_deg, lat_deg - m_max_lat});
    const double d = std::max(dlon, dlat);  // degrees outside the rectangle
    if (d <= 0)
        return 1.0;
    if (d >= m_feather)
        return 0.0;
    return util::smoothstep01(1.0 - d / m_feather);
}

double ChRegionFilter::Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const {
    const double w = GetWeight(lon_deg, lat_deg);
    if (w <= 0)
        return height;
    const double filtered = m_filter->Apply(lon_deg, lat_deg, spacing_deg, height);
    return w >= 1 ? filtered : height + w * (filtered - height);
}

std::uint64_t ChRegionFilter::GetChanges(std::uint64_t since, ChGeoRegion& region) const {
    // A change of the inner filter only shows inside the rectangle and its feather.
    ChGeoRegion inner;
    const std::uint64_t latest = m_filter->GetChanges(since, inner);
    if (!inner.IsEmpty()) {
        ChGeoRegion clipped = inner;
        const double lon0 = m_center_lon - m_half_lon - m_feather, lon1 = m_center_lon + m_half_lon + m_feather;
        clipped.min_lon = std::max(inner.min_lon, lon0);
        clipped.max_lon = std::min(inner.max_lon, lon1);
        clipped.min_lat = std::max(inner.min_lat, m_min_lat - m_feather);
        clipped.max_lat = std::min(inner.max_lat, m_max_lat + m_feather);
        region.Include(clipped);
    }
    return latest;
}

void ChRegionFilter::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const int n = grid.n;
    const size_t count = static_cast<size_t>(n) * n;
    std::vector<double> weights(count);
    bool any = false, all = true;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const double w = GetWeight(grid.lon0 + i * grid.step_lon, grid.lat0 + j * grid.step_lat);
            weights[static_cast<size_t>(j) * n + i] = w;
            any = any || w > 0;
            all = all && w >= 1;
        }
    if (!any)
        return;
    if (all) {
        m_filter->ApplyGrid(grid, heights);
        return;
    }
    std::vector<double> filtered = heights;
    m_filter->ApplyGrid(grid, filtered);
    for (size_t v = 0; v < count; ++v) {
        const double w = weights[v];
        if (w >= 1)
            heights[v] = filtered[v];
        else if (w > 0)
            heights[v] += w * (filtered[v] - heights[v]);
    }
}

}  // namespace planet
}  // namespace chrono
