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

#include "chrono/core/ChTypes.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/filters/ChDynamicFilter.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

ChPlanetSurface::ChPlanetSurface(const ChPlanetBody& body, int zoom)
    : m_body(body),
      m_filters(chrono_types::make_shared<ChFilterChain>()),
      m_zoom(zoom) {}

ChPlanetSurface::~ChPlanetSurface() = default;

void ChPlanetSurface::SetFilterChain(std::shared_ptr<ChFilterChain> chain) {
    m_filters = chain ? std::move(chain) : chrono_types::make_shared<ChFilterChain>();
}

double ChPlanetSurface::Fallback(double lon_deg, double lat_deg, double spacing_deg) const {
    const double h = m_fallback ? m_fallback->GetHeight(lon_deg, lat_deg, spacing_deg) : ChElevationSampler::kNoData;
    return std::isnan(h) ? 0.0 : h;
}

double ChPlanetSurface::GetDataElevation(double lon_deg, double lat_deg, double spacing_deg) const {
    return m_sampler ? m_sampler->GetHeight(util::wrapLongitude(lon_deg), lat_deg, spacing_deg) : ChElevationSampler::kNoData;
}

double ChPlanetSurface::GetElevation(double lon_deg, double lat_deg, double spacing_deg) const {
    lon_deg = util::wrapLongitude(lon_deg);
    if (!(spacing_deg > 0))
        spacing_deg = GetSampleSpacing();
    double h = GetDataElevation(lon_deg, lat_deg, spacing_deg);
    if (std::isnan(h))
        h = Fallback(lon_deg, lat_deg, spacing_deg);
    return m_filters->Apply(lon_deg, lat_deg, spacing_deg, h);
}

void ChPlanetSurface::SplitFilters(std::vector<const ChSurfaceFilter*>& statics,
                                   std::vector<const ChSurfaceFilter*>& dynamics) const {
    const auto all = m_filters->Flatten();
    const auto split = std::find_if(all.begin(), all.end(), [](const ChSurfaceFilter* f) { return !ChDynamicFilter::FindAll(*f).empty(); });
    statics.assign(all.begin(), split);
    dynamics.assign(split, all.end());
}

std::uint64_t ChPlanetSurface::GetChanges(std::uint64_t since, ChGeoRegion& region) const {
    std::uint64_t latest = 0;
    for (const ChDynamicFilter* f : ChDynamicFilter::FindAll(*m_filters))
        latest = std::max(latest, f->GetChanges(since, region));
    return latest;
}

void ChPlanetSurface::ApplyFilters(const std::vector<const ChSurfaceFilter*>& filters,
                                   const ChGeoGrid& grid,
                                   std::vector<double>& out) const {
    if (filters.empty())
        return;
    const int n = grid.n;
    const double startLon = util::wrapLongitude(grid.lon0);
    // Filters take a grid that does not cross the dateline; one that does is evaluated per sample.
    if (util::wrapLongitude(startLon + (n - 1) * grid.step_lon) >= startLon) {
        const ChGeoGrid wrapped{startLon, grid.lat0, grid.step_lon, grid.step_lat, n, grid.spacing};
        for (const ChSurfaceFilter* f : filters)
            f->ApplyGrid(wrapped, out);
    } else {
#pragma omp parallel for schedule(dynamic, 64) if (static_cast<size_t>(n) * n >= util::kParallelMinSamples)
        for (int j = 0; j < n; ++j) {
            const double lat = grid.lat0 + j * grid.step_lat;
            for (int i = 0; i < n; ++i) {
                const double lon = util::wrapLongitude(startLon + i * grid.step_lon);
                double& h = out[static_cast<size_t>(j) * n + i];
                for (const ChSurfaceFilter* f : filters)
                    h = f->Apply(lon, lat, grid.spacing, h);
            }
        }
    }
}

void ChPlanetSurface::SampleElevationGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    const int n = grid.n;
    if (n <= 0)
        throw std::invalid_argument("ChPlanetSurface::GetElevationGrid: n must be positive");

    // Elevation data on the grid as given, the fallback where it has none.
    if (m_sampler)
        m_sampler->GetHeightGrid(grid, out);
    else
        out.assign(static_cast<size_t>(n) * n, ChElevationSampler::kNoData);
    const double startLon = util::wrapLongitude(grid.lon0);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            double& h = out[static_cast<size_t>(j) * n + i];
            if (std::isnan(h))
                h = Fallback(util::wrapLongitude(startLon + i * grid.step_lon), grid.lat0 + j * grid.step_lat, grid.spacing);
        }
}

void ChPlanetSurface::GetElevationGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    SampleElevationGrid(grid, out);
    ApplyFilters({m_filters.get()}, grid, out);
}

void ChPlanetSurface::GetStaticElevationGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    SampleElevationGrid(grid, out);
    std::vector<const ChSurfaceFilter*> statics, dynamics;
    SplitFilters(statics, dynamics);
    ApplyFilters(statics, grid, out);
}

void ChPlanetSurface::ApplyDynamicFilters(const ChGeoGrid& grid, std::vector<double>& heights) const {
    std::vector<const ChSurfaceFilter*> statics, dynamics;
    SplitFilters(statics, dynamics);
    ApplyFilters(dynamics, grid, heights);
}

std::shared_ptr<ChPlanetSurface> ChPlanetSurface::CreateView(std::shared_ptr<ChSurfaceFilter> extra) const {
    auto view = chrono_types::make_shared<ChPlanetSurface>(m_body, m_zoom);
    view->m_sampler = m_sampler;
    view->m_fallback = m_fallback;
    view->m_lod = m_lod;
    view->m_filters = chrono_types::make_shared<ChFilterChain>();
    view->m_filters->AddFilter(m_filters);
    if (extra)
        view->m_filters->AddFilter(std::move(extra));
    return view;
}

ChSiteFrame ChPlanetSurface::MakeSiteFrame(double lon_deg, double lat_deg) const {
    return ChSiteFrame(m_body, lon_deg, lat_deg, GetElevation(lon_deg, lat_deg));
}

}  // namespace planet
}  // namespace chrono
