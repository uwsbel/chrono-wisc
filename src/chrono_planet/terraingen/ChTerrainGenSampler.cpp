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

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file) : ChTerrainGenSampler(body, LoadTerrain(config_file)) {}

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain)
    : m_terrain(std::move(terrain)), m_meters_per_degree(body.GetMetersPerDegree()) {
    const terraingen::Surface& surface = m_terrain->Surface();
    if (!surface.IsSphere() || std::abs(surface.Radius() - body.GetRadius()) > 1e-6 * body.GetRadius())
        throw std::invalid_argument("ChTerrainGenSampler: the terrain must lie on a sphere of the radius of " + body.GetName() + " (" + std::to_string(body.GetRadius()) + " m)");
}

void ChTerrainGenSampler::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    if (heights.size() == 1) {  // a raster of one cell has no cell size to go by
        heights[0] = m_terrain->HeightAt(grid.lon0, grid.lat0, grid.spacing * m_meters_per_degree);
        return;
    }
    // Chrono's samples are the centers of TerrainGen's cells: a north-up raster whose first row is Chrono's last
    const size_t columns = grid.nx, rows = grid.ny;
    terraingen::RasterGrid raster;
    raster.width = columns;
    raster.height = rows;
    raster.transform.originX = grid.lon0 - 0.5 * grid.step_lon;
    raster.transform.pixelWidth = grid.step_lon;
    raster.transform.originY = grid.lat0 + (rows - 0.5) * grid.step_lat;
    raster.transform.pixelHeight = -grid.step_lat;
    terraingen::EvaluationOptions options;
    options.spacing = grid.spacing * m_meters_per_degree;
    options.threads = 1;  // the caller is already one of several threads
    options.backend = terraingen::Backend::Cpu;
    std::vector<float> values(columns * rows);
    m_terrain->Fill(raster, terraingen::Span<float>(values.data(), values.size()), options);
    for (size_t j = 0; j < rows; ++j)
        std::copy_n(&values[(rows - 1 - j) * columns], columns, &heights[j * columns]);
}

}  // namespace planet
}  // namespace chrono
