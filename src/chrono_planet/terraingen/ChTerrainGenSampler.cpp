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
#include <utility>
#include <vector>

#include "terraingen/terraingen.h"

#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

namespace chrono {
namespace planet {

namespace {

// Heights that Chrono has, as the source of a TerrainGen terrain on the body: x is longitude and y latitude, in degrees.
class SamplerSource : public terraingen::Source {
  public:
    SamplerSource(std::shared_ptr<const ChElevationSampler> data, double radius) : m_data(std::move(data)), m_radius(radius) {}

    terraingen::RasterGrid Grid() const override { return {}; }  // without bounds
    terraingen::GeoKeys Keys() const override { return terraingen::GeographicSphereKeys(m_radius); }
    double ResolutionAt(double x, double y) const override {
        Wrap(x, y);
        return m_data->GetResolution(x, y);
    }
    double PostSpacingAt(double x, double y) const override { return ResolutionAt(x, y); }

  protected:
    void FillSamples(terraingen::SampleBlock& samples, double spacing, unsigned /*threads*/) const override {
        terraingen::Raster<float>* raster = samples.Grid();
        if (raster && raster->Grid().width > 0 && raster->Grid().height > 0) {
            const terraingen::RasterGrid& cells = raster->Grid();
            const terraingen::GeoTransform& to_world = cells.transform;
            const terraingen::Bounds2d box = cells.Bounds();
            if (!to_world.IsRotated() && to_world.pixelWidth > 0 && to_world.pixelHeight != 0 && box.minX >= -180 && box.maxX <= 180 && box.minY >= -90 && box.maxY <= 90) {
                // Chrono's rows run north from the first; TerrainGen's first row is the one that its transform starts at
                const bool north_up = to_world.pixelHeight < 0;
                ChGeoGrid grid;
                grid.nx = static_cast<int>(cells.width);
                grid.ny = static_cast<int>(cells.height);
                grid.step_lon = to_world.pixelWidth;
                grid.step_lat = std::abs(to_world.pixelHeight);
                grid.lon0 = to_world.originX + 0.5 * to_world.pixelWidth;
                grid.lat0 = to_world.originY + (north_up ? cells.height - 0.5 : 0.5) * to_world.pixelHeight;
                grid.spacing = spacing;
                std::vector<double> heights(grid.GetNumSamples());
                m_data->GetHeightGrid(grid, heights);
                const terraingen::Span<float> values = raster->Values();
                for (std::size_t row = 0; row < cells.height; ++row) {
                    const double* from = &heights[(north_up ? cells.height - 1 - row : row) * cells.width];
                    std::transform(from, from + cells.width, &values[row * cells.width], [](double height) { return static_cast<float>(height); });
                }
                return;
            }
        }
        // Points, and grids that go over a pole or the date line
        for (std::size_t i = 0; i < samples.Size(); ++i) {
            terraingen::Vec2d point = samples.Position(i);
            Wrap(point.x, point.y);
            samples.Height(i) = static_cast<float>(m_data->GetHeight(point.x, point.y, spacing));
        }
    }

  private:
    // The same point with its latitude in [-90, 90] and its longitude in [-180, 180).
    static void Wrap(double& lon, double& lat) {
        lat = std::remainder(lat, 360.0);
        if (std::abs(lat) > 90) {
            lat = std::copysign(180.0, lat) - lat;
            lon += 180;
        }
        lon -= 360 * std::floor((lon + 180) / 360);
    }

    std::shared_ptr<const ChElevationSampler> m_data;
    double m_radius;
};

// Whether a boulder layer leaves the heights as they are: each of its boulders is a model, and nothing is drawn for those.
bool LeavesHeights(const terraingen::BoulderLayer& layer) {
    const terraingen::BoulderLayerOptions& options = layer.Options();
    const terraingen::BoulderModelThreshold& models = options.rendering.modelThreshold;
    return options.manual.empty() && !options.fragmentation && options.fillet.heightShare == 0 && !options.rendering.reliefRange.includeModels &&
           models.minDiameter && *models.minDiameter <= options.sizes.minDiameter && !models.maxDiameter && !models.maxPixels;
}

std::shared_ptr<const terraingen::Terrain> LoadTerrain(const std::string& config_file, std::shared_ptr<const terraingen::Source> source = nullptr) {
    try {
        const terraingen::TerrainGenConfig config = terraingen::LoadConfig(config_file);
        return std::make_shared<const terraingen::Terrain>(source ? terraingen::BuildTerrain(config, std::move(source)) : terraingen::BuildTerrain(config));
    } catch (const std::exception& e) {
        throw std::runtime_error("ChTerrainGenSampler: cannot use TerrainGen configuration '" + config_file + "': " + e.what());
    }
}

}  // namespace

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file) : ChTerrainGenSampler(body, LoadTerrain(config_file)) {}

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file, std::shared_ptr<const ChElevationSampler> data)
    : ChTerrainGenSampler(body, LoadTerrain(config_file, std::make_shared<SamplerSource>(std::move(data), body.GetRadius()))) {}

ChTerrainGenSampler::ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain)
    : m_terrain(std::move(terrain)), m_bare(m_terrain), m_bare_spacing(std::numeric_limits<double>::infinity()), m_meters_per_degree(body.GetMetersPerDegree()) {
    const terraingen::Surface& surface = m_terrain->Surface();
    if (!surface.IsSphere() || std::abs(surface.Radius() - body.GetRadius()) > 1e-6 * body.GetRadius())
        throw std::invalid_argument("ChTerrainGenSampler: the terrain must lie on a sphere of the radius of " + body.GetName() + " (" + std::to_string(body.GetRadius()) + " m)");

    // The boulder layers that nothing comes after. One whose boulders are all models never shows in the heights. Of
    // another, a boulder is absent from samples that it is no more than `startSamples` across; twice that leaves room
    // for what is piled against it.
    const std::vector<terraingen::LayerPtr>& layers = m_terrain->Layers();
    std::size_t kept = layers.size();
    double bare_spacing = 0;
    while (kept > 0) {
        const auto* boulders = dynamic_cast<const terraingen::BoulderLayer*>(layers[kept - 1].get());
        if (!boulders)
            break;
        if (!LeavesHeights(*boulders)) {
            if (!(boulders->Options().fade.startSamples > 0))
                break;
            bare_spacing = std::max(bare_spacing, 2 * boulders->MaxFeatureDiameter() / boulders->Options().fade.startSamples);
        }
        --kept;
    }
    if (kept < layers.size()) {
        m_bare = std::make_shared<const terraingen::Terrain>(m_terrain->Beneath(kept));
        m_bare_spacing = bare_spacing;
    }
}

void ChTerrainGenSampler::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const double spacing = grid.spacing * m_meters_per_degree;
    const terraingen::Terrain& terrain = spacing >= m_bare_spacing ? *m_bare : *m_terrain;
    if (heights.size() == 1) {  // a raster of one cell has no cell size to go by
        heights[0] = terrain.HeightAt(grid.lon0, grid.lat0, spacing);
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
    options.spacing = spacing;
    options.threads = 1;  // the caller is already one of several threads
    options.backend = m_use_gpu ? terraingen::Backend::Auto : terraingen::Backend::Cpu;
    std::vector<float> values(columns * rows);
    terrain.Fill(raster, terraingen::Span<float>(values.data(), values.size()), options);
    for (size_t j = 0; j < rows; ++j)
        std::copy_n(&values[(rows - 1 - j) * columns], columns, &heights[j * columns]);
}

}  // namespace planet
}  // namespace chrono
