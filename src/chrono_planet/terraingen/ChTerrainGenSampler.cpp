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

#include <cmath>
#include <limits>
#include <stdexcept>

#include "terraingen/terraingen.h"

#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

namespace chrono {
namespace planet {

namespace {

std::shared_ptr<const terraingen::Terrain> LoadTerrain(const std::string& config_file) {
    try {
        return std::make_shared<const terraingen::Terrain>(terraingen::BuildTerrain(terraingen::LoadConfig(config_file)));
    } catch (const std::exception& e) {
        throw std::runtime_error("ChTerrainGenSampler: cannot use TerrainGen configuration '" + config_file + "': " + e.what());
    }
}

}  // namespace

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file, double default_spacing)
    : ChTerrainGenSampler(body, LoadTerrain(config_file), default_spacing) {}

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain, double default_spacing)
    : m_terrain(std::move(terrain)), m_meters_per_degree(body.GetMetersPerDegree()), m_default_spacing(default_spacing) {
    if (!m_terrain)
        throw std::invalid_argument("ChTerrainGenSampler: null terrain");
    if (!(default_spacing > 0))
        throw std::invalid_argument("ChTerrainGenSampler: default_spacing must be positive");
    const terraingen::Surface& surface = m_terrain->Surface();
    if (!surface.IsSphere() || std::abs(surface.Radius() - body.GetRadius()) > 1e-6 * body.GetRadius())
        throw std::invalid_argument("ChTerrainGenSampler: the terrain must lie on a sphere of the radius of " + body.GetName() + " (" + std::to_string(body.GetRadius()) + " m)");
}

ChTerrainGenSampler::~ChTerrainGenSampler() {}

std::optional<double> ChTerrainGenSampler::GetHeight(double lon_deg, double lat_deg, double spacing_deg) const {
    const double spacing = spacing_deg > 0 ? spacing_deg * m_meters_per_degree : m_default_spacing;
    const float h = m_terrain->HeightAt(lon_deg, lat_deg, spacing);
    if (std::isnan(h))
        return std::nullopt;
    return static_cast<double>(h);
}

void ChTerrainGenSampler::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const size_t n = static_cast<size_t>(grid.n);
    // Chrono's samples are the centers of TerrainGen's cells: a north-up raster whose first row is Chrono's last
    terraingen::RasterGrid raster;
    raster.width = n;
    raster.height = n;
    raster.transform.originX = grid.lon0 - 0.5 * grid.step_lon;
    raster.transform.pixelWidth = grid.step_lon;
    raster.transform.originY = grid.lat0 + (grid.n - 0.5) * grid.step_lat;
    raster.transform.pixelHeight = -grid.step_lat;
    terraingen::EvaluationOptions options;
    options.spacing = grid.spacing > 0 ? grid.spacing * m_meters_per_degree : 0.0;
    options.threads = 1;  // the caller is already one of several threads
    options.backend = terraingen::Backend::Cpu;
    std::vector<float> values(n * n);
    m_terrain->Fill(raster, terraingen::Span<float>(values.data(), values.size()), options);
    heights.resize(n * n);
    for (size_t j = 0; j < n; ++j) {
        const float* row = &values[(n - 1 - j) * n];
        for (size_t i = 0; i < n; ++i)
            heights[j * n + i] = std::isnan(row[i]) ? std::numeric_limits<double>::quiet_NaN() : static_cast<double>(row[i]);
    }
}

}  // namespace planet
}  // namespace chrono
