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
#include <mutex>
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/filters/ChDeformationFilter.h"

namespace chrono {
namespace planet {

namespace {

// Mesh spacings, in node spacings, up to which the changes are in full and from which they are gone.
constexpr double kFullSpacings = 2.0, kGoneSpacings = 4.0;
// Lowering (m) at which finer relief is pressed flat.
constexpr double kFlattenDepth = 0.01;
// Changes kept apart for GetChanges; older ones are merged.
constexpr size_t kMaxLog = 1024;

std::int64_t Key(int i, int j) {
    return (static_cast<std::int64_t>(i) << 32) | static_cast<std::uint32_t>(j);
}

}  // namespace

ChDeformationFilter::ChDeformationFilter(const ChSiteFrame& site, double spacing) : m_site(site), m_spacing(spacing) {
    if (!(spacing > 0))
        throw std::invalid_argument("ChDeformationFilter: spacing must be positive");
}

const ChDeformationFilter::Value* ChDeformationFilter::Find(int i, int j) const {
    const auto it = m_nodes.find(Key(i, j));
    return it == m_nodes.end() ? nullptr : &it->second;
}

template <class F>
double ChDeformationFilter::Interpolate(double x, double y, F&& value) const {
    const double fx = x / m_spacing, fy = y / m_spacing;
    const int i = static_cast<int>(std::floor(fx)), j = static_cast<int>(std::floor(fy));
    const double south = util::lerp(value(Find(i, j)), value(Find(i + 1, j)), fx - i);
    const double north = util::lerp(value(Find(i, j + 1)), value(Find(i + 1, j + 1)), fx - i);
    return util::lerp(south, north, fy - j);
}

double ChDeformationFilter::DeltaAt(double x, double y) const {
    return m_extent.Contains(x, y) ? Interpolate(x, y, [](const Value* node) { return node ? node->delta : 0.0; }) : 0.0;
}

double ChDeformationFilter::GetVisibility(double spacing_deg) const {
    const double spacings = spacing_deg * util::metersPerDegree(m_site.GetRadius()) / m_spacing;
    return util::smoothstep01(std::clamp((kGoneSpacings - spacings) / (kGoneSpacings - kFullSpacings), 0.0, 1.0));
}

double ChDeformationFilter::GetFlatteningBy(double visible_delta, double visibility) const {
    return visibility * m_flatten_strength * util::smoothstep01(std::clamp(-visible_delta / kFlattenDepth, 0.0, 1.0));
}

size_t ChDeformationFilter::GetNumNodes() const {
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    return m_nodes.size();
}

double ChDeformationFilter::GetDelta(const ChVector2i& node) const {
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    const Value* value = Find(node.x(), node.y());
    return value ? value->delta : 0.0;
}

double ChDeformationFilter::GetDelta(double lon_deg, double lat_deg, double spacing_deg) const {
    const ChVector3d p = m_site.ToLocal(lon_deg, lat_deg, 0.0);
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    return GetVisibility(spacing_deg) * DeltaAt(p.x(), p.y());
}

double ChDeformationFilter::GetFlattening(double lon_deg, double lat_deg, double spacing_deg) const {
    return GetFlatteningBy(GetDelta(lon_deg, lat_deg, spacing_deg), GetVisibility(spacing_deg));
}

void ChDeformationFilter::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const double visibility = GetVisibility(grid.spacing);
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    if (visibility <= 0 || m_nodes.empty())
        return;
    // Most tiles lie far from any change
    ChSiteRegion box(1e300, 1e300, -1e300, -1e300);
    for (int corner = 0; corner < 4; ++corner) {
        const ChVector3d p = m_site.ToLocal(grid.GetLon(corner & 1 ? grid.nx - 1 : 0), grid.GetLat(corner & 2 ? grid.ny - 1 : 0), 0.0);
        box.min_x = std::min(box.min_x, p.x()), box.max_x = std::max(box.max_x, p.x());
        box.min_y = std::min(box.min_y, p.y()), box.max_y = std::max(box.max_y, p.y());
    }
    if (box.max_x < m_extent.min_x || box.min_x > m_extent.max_x || box.max_y < m_extent.min_y || box.min_y > m_extent.max_y)
        return;
    grid.ForEach([&](size_t k, double lon, double lat) {
        const ChVector3d p = m_site.ToLocal(lon, lat, 0.0);
        const double delta = visibility * DeltaAt(p.x(), p.y());
        const double moved = heights[k] + delta, flattening = GetFlatteningBy(delta, visibility);
        heights[k] = moved;
        if (flattening > 0) {
            // A node of unknown height stands in with the moved terrain, so that the blend has no edge
            const double pressed = Interpolate(p.x(), p.y(), [&](const Value* node) { return node && !std::isnan(node->height) ? node->height : moved; });
            heights[k] = util::lerp(moved, pressed, flattening);
        }
    });
}

size_t ChDeformationFilter::SetNodes(const std::vector<Node>& nodes, double tolerance) {
    std::unique_lock<std::shared_mutex> lock(m_mutex);
    size_t changed = 0;
    ChSiteRegion extent(1e300, 1e300, -1e300, -1e300);
    for (const Node& node : nodes) {
        const int i = node.index.x(), j = node.index.y();
        const Value* old = Find(i, j);
        if (std::abs(node.delta - (old ? old->delta : 0.0)) <= tolerance)
            continue;
        m_nodes[Key(i, j)] = {node.delta, node.height};
        ++changed;
        extent.min_x = std::min(extent.min_x, (i - 1) * m_spacing), extent.max_x = std::max(extent.max_x, (i + 1) * m_spacing);
        extent.min_y = std::min(extent.min_y, (j - 1) * m_spacing), extent.max_y = std::max(extent.max_y, (j + 1) * m_spacing);
    }
    if (changed == 0)
        return 0;
    m_extent = m_extent.IsEmpty() ? extent
                                   : ChSiteRegion(std::min(m_extent.min_x, extent.min_x), std::min(m_extent.min_y, extent.min_y),  //
                                                  std::max(m_extent.max_x, extent.max_x), std::max(m_extent.max_y, extent.max_y));

    Change change{NextVersion(), {}};
    for (double x : {extent.min_x, extent.max_x})
        for (double y : {extent.min_y, extent.max_y}) {
            double lon, lat;
            m_site.ToLonLat(x, y, lon, lat);
            change.region.Include(lon, lat);
        }
    change.region.max_spacing = kGoneSpacings * m_spacing / util::metersPerDegree(m_site.GetRadius());
    m_log.push_back(change);
    if (m_log.size() > kMaxLog) {
        m_log[1].region.Include(m_log[0].region);
        m_log.pop_front();
    }
    return changed;
}

std::uint64_t ChDeformationFilter::GetChanges(std::uint64_t since, ChGeoRegion& region) const {
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    for (auto it = m_log.rbegin(); it != m_log.rend() && it->version > since; ++it)
        region.Include(it->region);
    return m_log.empty() ? 0 : m_log.back().version;
}

}  // namespace planet
}  // namespace chrono
