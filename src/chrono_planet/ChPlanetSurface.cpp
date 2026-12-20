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
#include "chrono_planet/core/ParallelFor.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/filters/ChDynamicFilter.h"

namespace chrono {
namespace planet {

namespace {

// Grids of fewer samples are evaluated whole: spreading smaller ones over threads costs more than it saves.
constexpr size_t kMinParallelSamples = 256 * 256;
constexpr int kBlockRows = 16;
// Steps this many times the spacing leave most features unsampled, and a layer walks all of a block: take points.
constexpr double kSparseSteps = 8;

}  // namespace

ChPlanetSurface::ChPlanetSurface(const ChPlanetBody& body, std::shared_ptr<ChElevationSampler> data, int zoom) : m_body(body), m_sampler(std::move(data)), m_zoom(zoom) {}

std::shared_ptr<ChPlanetSurface> ChPlanetSurface::CreateView(std::shared_ptr<ChSurfaceFilter> extra) const {
    auto view = chrono_types::make_shared<ChPlanetSurface>(*this);
    view->AddFilter(std::move(extra));
    return view;
}

int ChPlanetSurface::GetTileDivisions(int zoom) {
    return zoom < 5 ? 1 << (zoom + 1) : kMaxTileDivisions;
}

double ChPlanetSurface::GetSampleSpacingAtZoom(int zoom) {
    return std::ldexp(kRootTileSize, -zoom) / GetTileDivisions(zoom);
}

// Splits a grid where it crosses the dateline, and a large one into bands of rows evaluated in parallel.
void ChPlanetSurface::EvaluateInBlocks(const ChGeoGrid& grid, std::vector<double>& heights, const Evaluation& evaluate) const {
    if (grid.nx <= 0 || grid.ny <= 0)
        throw std::invalid_argument("ChPlanetSurface: a grid needs samples");
    heights.resize(grid.GetNumSamples());
    ChGeoGrid whole = grid;
    whole.lon0 = util::wrapLongitude(grid.lon0);
    const double widest = std::cos(util::deg2rad(std::min(std::abs(grid.lat0), std::abs(grid.GetLat(grid.ny - 1)))));
    const bool sparse = grid.GetNumSamples() > 1 && std::max(grid.step_lat, grid.step_lon * widest) > kSparseSteps * grid.spacing;
    const int rows = sparse ? 1 : grid.GetNumSamples() < kMinParallelSamples ? grid.ny : kBlockRows;
    if (!sparse && rows == grid.ny && whole.GetLon(grid.nx - 1) < 180.0) {
        evaluate(whole, heights);
        return;
    }

    auto evaluate_block = [&](int i0, int j0, int nx, int ny) {
        const ChGeoGrid block{util::wrapLongitude(whole.GetLon(i0)), whole.GetLat(j0), grid.step_lon, grid.step_lat, nx, ny, grid.spacing};
        std::vector<double> values(block.GetNumSamples());
        for (int j = 0; j < ny; ++j)
            std::copy_n(&heights[static_cast<size_t>(j0 + j) * grid.nx + i0], nx, &values[static_cast<size_t>(j) * nx]);
        evaluate(block, values);
        for (int j = 0; j < ny; ++j)
            std::copy_n(&values[static_cast<size_t>(j) * nx], nx, &heights[static_cast<size_t>(j0 + j) * grid.nx + i0]);
    };
    const int num_bands = (grid.ny + rows - 1) / rows;
    auto evaluate_band = [&](int band) {
        const int j0 = band * rows, ny = std::min(rows, grid.ny - j0);
        for (int i = 0, nx; i < grid.nx; i += nx) {
            const double to_dateline = 180.0 - util::wrapLongitude(whole.GetLon(i));
            nx = sparse ? 1 : static_cast<int>(std::clamp(std::ceil(to_dateline / grid.step_lon), 1.0, double(grid.nx - i)));
            evaluate_block(i, j0, nx, ny);
        }
    };
    ParallelFor(num_bands, evaluate_band, sparse || grid.GetNumSamples() >= kMinParallelSamples);
}

void ChPlanetSurface::SampleData(const ChGeoGrid& grid, std::vector<double>& heights) const {
    if (!m_sampler) {
        std::fill(heights.begin(), heights.end(), m_no_data_elevation);
        return;
    }
    m_sampler->GetHeightGrid(grid, heights);
    for (double& height : heights)
        if (std::isnan(height))
            height = m_no_data_elevation;
}

size_t ChPlanetSurface::FindFirstDynamicFilter() const {
    size_t i = 0;
    while (i < m_filters.size() && !std::dynamic_pointer_cast<ChDynamicFilter>(m_filters[i]))
        ++i;
    return i;
}

void ChPlanetSurface::GetElevationGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    EvaluateInBlocks(grid, heights, [this](const ChGeoGrid& block, std::vector<double>& values) {
        SampleData(block, values);
        for (const auto& filter : m_filters)
            filter->ApplyGrid(block, values);
    });
}

void ChPlanetSurface::GetStaticElevationGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const size_t end = FindFirstDynamicFilter();
    EvaluateInBlocks(grid, heights, [&](const ChGeoGrid& block, std::vector<double>& values) {
        SampleData(block, values);
        for (size_t i = 0; i < end; ++i)
            m_filters[i]->ApplyGrid(block, values);
    });
}

void ChPlanetSurface::ApplyDynamicFilters(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const size_t begin = FindFirstDynamicFilter();
    if (begin == m_filters.size())
        return;
    EvaluateInBlocks(grid, heights, [&](const ChGeoGrid& block, std::vector<double>& values) {
        for (size_t i = begin; i < m_filters.size(); ++i)
            m_filters[i]->ApplyGrid(block, values);
    });
}

double ChPlanetSurface::GetElevation(double lon_deg, double lat_deg, double spacing_deg) const {
    std::vector<double> height(1);
    GetElevationGrid(ChGeoGrid::Point(lon_deg, lat_deg, spacing_deg > 0 ? spacing_deg : GetSampleSpacing()), height);
    return height[0];
}

double ChPlanetSurface::GetDataElevation(double lon_deg, double lat_deg, double spacing_deg) const {
    return m_sampler ? m_sampler->GetHeight(util::wrapLongitude(lon_deg), lat_deg, spacing_deg > 0 ? spacing_deg : GetSampleSpacing()) : ChElevationSampler::kNoData;
}

std::uint64_t ChPlanetSurface::GetChanges(std::uint64_t since, ChGeoRegion& region) const {
    std::uint64_t latest = 0;
    for (const auto& filter : m_filters)
        if (const auto dynamic = std::dynamic_pointer_cast<ChDynamicFilter>(filter))
            latest = std::max(latest, dynamic->GetChanges(since, region));
    return latest;
}

ChSiteFrame ChPlanetSurface::MakeSiteFrame(double lon_deg, double lat_deg) const {
    return ChSiteFrame(m_body, lon_deg, lat_deg, GetElevation(lon_deg, lat_deg));
}

}  // namespace planet
}  // namespace chrono
